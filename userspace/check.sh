#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Run uswap and libuswap.so over loopback against a tcp donor, so one Linux
# machine without a fabric can check the whole stack. Stops at the first
# failing step and prints its output.
set -u

# Plugins loaded by the plugin steps. tee wraps the transport and can keep a
# second copy of every page.
PLUGIN=${PLUGIN:-$PWD/plugins/xor.so}
TEE=${TEE:-$PWD/plugins/tee.so}

# USWAP=./uswap-tsan runs the matrix under ThreadSanitizer (make check-tsan).
USWAP=${USWAP:-./uswap}

PAGES=16384
RES=4096
port=$((20000 + $$ % 20000))
tmp=$(mktemp -d)
trap 'kill $dpid $dpid2 2>/dev/null; rm -rf "$tmp"' EXIT
dpid= dpid2=

# uswap runs on -cpu, its evictor on the CPU below and, without -sigbus, its
# handler thread on the CPU above. With two CPUs the handler runs evict
# inline (-reserve 0); with one, every run uses -sigbus and evicts inline.
ncpu=$(getconf _NPROCESSORS_ONLN)
if [ "$ncpu" -ge 3 ]; then
	handler="-cpu 1" sigbus="-cpu 1" libcpu=1
elif [ "$ncpu" -eq 2 ]; then
	handler="-cpu 0 -reserve 0" sigbus="-cpu 1" libcpu=1
else
	handler="-sigbus -cpu 0 -reserve 0" sigbus="-cpu 0 -reserve 0" libcpu=0
	export USWAP_RESERVE=0
fi
export USWAP_CPU=$libcpu

fail() {
	echo "FAIL: $1"
	cat "$tmp/out" "$tmp"/donor.* 2>/dev/null
	exit 1
}

# The transport under test: tcp over loopback, or rdma over the host's own
# IPoIB/RoCE address (RDMA_ADDR), which loops back through the HCA.
dtr=-tcp dbind= chost=127.0.0.1

# donor_up PAGES: start a donor on a fresh port and wait until it listens.
donor_up() {
	port=$((port + 1))
	$USWAP -donor $dtr $dbind$port -pages $1 -cpu 0 -t 60 >"$tmp/donor.$port" 2>&1 &
	dpid=$!
	for i in $(seq 100); do
		grep -q listening "$tmp/donor.$port" && return
		sleep 0.1
	done
	fail "donor did not start"
}

# donor2_up PAGES: start a second donor (port2, dpid2), then the first.
donor2_up() {
	donor_up $1
	port2=$port dpid2=$dpid
}

# donor_done NAME: the client has quit, so the donors must exit cleanly.
donor_done() {
	wait $dpid || fail "$1: the donor failed"
	dpid=
	if [ -n "$dpid2" ]; then
		wait $dpid2 || fail "$1: the second donor failed"
		dpid2=
	fi
	echo "ok: $1"
}

# client NAME handler|sigbus ARGS...: run a uswap client on a fresh donor.
client() {
	name=$1
	if [ "$2" = handler ]; then cpus=$handler; else cpus=$sigbus; fi
	shift 2
	donor_up 4096
	$USWAP -client $dtr $chost:$port -pages 4096 -resident 1024 \
		$cpus -ops 100000 -verify "$@" >"$tmp/out" 2>&1 || fail "$name"
	donor_done "$name"
}

client "uswap random -verify" handler
client "uswap -seq -ahead 16 -verify" handler -seq -ahead 16
client "uswap -sigbus -forward -store -writes 100 -verify" sigbus \
	-sigbus -forward -store -writes 100
client "uswap -sigbus -plugin -verify" sigbus -sigbus -writes 100 \
	-plugin "$PLUGIN"

# The .prom file must show faults and fetches while the client runs and be
# gone once it quits.
donor_up 4096
$USWAP -client -tcp 127.0.0.1:$port -pages 4096 -resident 1024 $sigbus \
	-sigbus -ops 1000000 -stats "$tmp" -stats-sec 1 -plugin "$TEE" >"$tmp/out" 2>&1 &
cpid=$!
prom=$tmp/uswap-$cpid.prom
seen=
for i in $(seq 150); do
	if grep -q '^uswap_faults_total{[^}]*} [1-9]' "$prom" 2>/dev/null &&
	   grep -q '^uswap_tee_puts_total{pid="'$cpid'"} [1-9]' "$prom" &&
	   grep -q '^uswap_pages_fetched_total{[^}]*} [1-9]' "$prom"; then
		seen=1
		break
	fi
	sleep 0.2
done
[ -n "$seen" ] || fail "uswap -stats: no .prom file with nonzero counters"
wait $cpid || fail "uswap -stats: the client failed"
[ ! -e "$prom" ] || fail "uswap -stats: $prom left behind"
donor_done "uswap -sigbus -stats"

# Several threads fetch at once, one slot each, over the one stream. -seq
# cannot take -threads, so the sequential run has one thread.
for t in 1 2 3; do
	[ "$ncpu" -ge $((t + 1)) ] || continue
	for a in 1 8; do
		client "uswap -sigbus -threads $t -ahead $a -verify" sigbus -sigbus \
			-threads $t -ahead $a -store -writes 50
	done
done
if [ "$ncpu" -ge 4 ]; then
	client "uswap -sigbus -threads 3 -forward -verify" sigbus -sigbus \
		-threads 3 -forward -store -writes 100
	client "uswap -sigbus -threads 3 -plugin xor -verify" sigbus -sigbus \
		-threads 3 -ahead 8 -store -writes 100 -plugin "$PLUGIN"
	client "uswap -sigbus -threads 3 -slots 1 -verify" sigbus -sigbus \
		-threads 3 -slots 1 -store -writes 50
fi
client "uswap -sigbus -seq -ahead 8 -verify" sigbus -sigbus -seq -ahead 8

client "uswap -sigbus -plugin tee (wrap, one donor) -verify" sigbus -sigbus \
	-writes 100 -plugin "$TEE"

# Two plugins; tee wraps the transport and keeps a copy on a second donor.
donor2_up 4096
TEE_DONOR=tcp:127.0.0.1:$port2
export TEE_DONOR
client "uswap -sigbus -plugin xor -plugin tee, two donors -verify" sigbus \
	-sigbus -writes 100 -plugin "$PLUGIN" -plugin "$TEE"

# Fetching from the first donor, with every put also on the second.
donor2_up 4096
TEE_DONOR=tcp:127.0.0.1:$port2
client "uswap -sigbus -plugin tee, fetch from the first donor -verify" sigbus \
	-sigbus -store -writes 100 -plugin "$TEE"

# The same, fetching from the second donor: -verify checks that it holds
# every page the client put.
donor2_up 4096
TEE_DONOR=tcp:127.0.0.1:$port2
TEE_READ=second
export TEE_READ
client "uswap -sigbus -plugin tee, fetch from the second donor -verify" sigbus \
	-sigbus -store -writes 100 -plugin "$TEE"
unset TEE_READ

# A donor that stops answering is lost after about -lost-ms: exit 1, no hang.
donor_up 4096
$USWAP -client -tcp 127.0.0.1:$port -pages 4096 -resident 1024 $sigbus \
	-sigbus -ops 100000000 -lost-ms 200 >"$tmp/out" 2>&1 &
cpid=$!
sleep 1
kill -0 $cpid 2>/dev/null || fail "SIGSTOP: the client ended early"
kill -STOP $dpid
t0=$(date +%s%N)
wait $cpid
rc=$?
ms=$((($(date +%s%N) - t0) / 1000000))
kill -CONT $dpid
kill $dpid
wait $dpid 2>/dev/null
dpid=
[ $rc -eq 1 ] && [ $ms -lt 1000 ] && grep -q "donor lost" "$tmp/out" ||
	fail "SIGSTOP: client exit $rc after $ms ms"
echo "ok: SIGSTOPped donor lost after $ms ms"

# A donor killed under several threads: exit 1 within lost-ms, no hang.
if [ "$ncpu" -ge 4 ]; then
	donor_up 4096
	$USWAP -client -tcp 127.0.0.1:$port -pages 4096 -resident 1024 $sigbus \
		-sigbus -threads 3 -ahead 8 -ops 100000000 -lost-ms 200 >"$tmp/out" 2>&1 &
	cpid=$!
	sleep 1
	kill -0 $cpid 2>/dev/null || fail "kill, 3 threads: the client ended early"
	kill -KILL $dpid
	t0=$(date +%s%N)
	wait $cpid
	rc=$?
	ms=$((($(date +%s%N) - t0) / 1000000))
	wait $dpid 2>/dev/null
	dpid=
	[ $rc -eq 1 ] && [ $ms -lt 1000 ] && grep -q "donor lost" "$tmp/out" ||
		fail "kill, 3 threads: client exit $rc after $ms ms"
	echo "ok: donor killed under 3 threads, client exit after $ms ms"
fi

# With -backup a donor that is killed or stopped is not the end: the client
# carries on from the file, exit 0, no bad pages, one "continuing from" line.
# The file must be on a local disk, so not under /tmp when that is tmpfs.
bk=${BACKUP_DIR:-$PWD}

# survive NAME SIGNAL CPUS ARGS...: a client of the donor on $port with -backup;
# a second after the start the donor $victim gets SIGNAL.
survive() {
	name=$1 sig=$2 cpus=$3
	shift 3
	$USWAP -client $dtr $chost:$port -pages 4096 -resident 1024 $cpus -ops 600000 \
		-verify -backup "$bk" "$@" >"$tmp/out" 2>&1 &
	cpid=$!
	# Every page must have a disk copy first: the benchmark starts with all
	# pages on the donor, and a page never put has nothing to fall back on.
	for i in $(seq 300); do
		grep -q "backup: every page written once" "$tmp/out" && break
		kill -0 $cpid 2>/dev/null || break
		sleep 0.1
	done
	kill -0 $cpid 2>/dev/null || fail "$name: the client ended before every page was written once"
	kill -$sig $victim
	wait $cpid
	rc=$?
	[ $rc -eq 0 ] || fail "$name: client exit $rc"
	[ "$(grep -c 'continuing from' "$tmp/out")" = 1 ] || fail "$name: not exactly one 'continuing from' line"
	# bad covers the end state too: the final compare of the whole region
	# against the shadow (uswap.c, workload) is what sees a stale page under
	# -threads, where the per-fault check is only the page tag.
	awk '$1 == "mode" { seen = 1; for (i = 1; i <= NF; i++) if ($i == "bad") b = i; getline; bad = $b != 0; exit }
	     END { exit !seen || bad }' "$tmp/out" || fail "$name: bad pages, or no result line"
	nread=$(sed -n 's/^uswap: backup: \([0-9]*\) pages read from.*/\1/p' "$tmp/out")
	[ "${nread:-0}" -gt 1000 ] || fail "$name: only ${nread:-0} pages read from the file"
	kill -CONT $victim 2>/dev/null
	kill $dpid $dpid2 2>/dev/null
	wait $dpid $dpid2 2>/dev/null
	dpid= dpid2=
	echo "ok: $name ($nread pages read from the file)"
}

donor_up 4096
victim=$dpid
survive "backup: donor killed, -sigbus -verify" KILL "$sigbus" -sigbus -store -writes 50
donor_up 4096
victim=$dpid
survive "backup: donor killed, handler thread -verify" KILL "$handler" -store -writes 50
if [ "$ncpu" -ge 4 ]; then
	donor_up 4096
	victim=$dpid
	survive "backup: donor killed, -threads 3" KILL "$sigbus" -sigbus -threads 3 -ahead 8 -store -writes 50
fi
donor_up 4096
victim=$dpid
survive "backup: donor killed, -seq -ahead 16" KILL "$handler" -seq -ahead 16 -store -writes 50
donor_up 4096
victim=$dpid
survive "backup: donor SIGSTOPped, -lost-ms 200" STOP "$sigbus" -sigbus -lost-ms 200 -store -writes 50
donor_up 4096
victim=$dpid
survive "backup: donor killed, -plugin xor" KILL "$sigbus" -sigbus -plugin "$PLUGIN" -store -writes 50

# tee keeps a second donor; either one failing takes the client to the file.
donor2_up 4096
victim=$dpid2
donor_up 4096
TEE_DONOR=tcp:127.0.0.1:$port2
export TEE_DONOR
survive "backup: tee, the second donor killed" KILL "$sigbus" -sigbus -plugin "$TEE" -store -writes 50

# libuswap: a donor killed under kv gives the plain run's checksum.
./apps kv -mb 16 -ops 20000000 -check >"$tmp/out" 2>&1 || fail "libuswap backup kv: plain run"
want=$(awk '$1 == "kv" {print $8}' "$tmp/out")
donor_up $PAGES
env LD_PRELOAD=$PWD/libuswap.so USWAP_DONOR=127.0.0.1:$port USWAP_PAGES=$PAGES \
	USWAP_RESIDENT=$RES USWAP_THREADS=2 USWAP_BACKUP="$bk" \
	./apps kv -mb 16 -ops 20000000 -check >"$tmp/out" 2>&1 &
cpid=$!
sleep 1
kill -0 $cpid 2>/dev/null || fail "libuswap backup kv: ended before the kill"
kill -KILL $dpid
wait $cpid || fail "libuswap backup kv: exit $?"
wait $dpid 2>/dev/null
dpid=
got=$(awk '$1 == "kv" {print $8}' "$tmp/out")
[ -n "$want" ] && [ "$got" = "$want" ] || fail "libuswap backup kv: checksum $got, plain $want"
[ "$(grep -c 'continuing from' "$tmp/out")" = 1 ] || fail "libuswap backup kv: not exactly one 'continuing from' line"
nread=$(sed -n 's/^uswap: backup: \([0-9]*\) pages read from.*/\1/p' "$tmp/out")
[ "${nread:-0}" -gt 1000 ] || fail "libuswap backup kv: only ${nread:-0} pages read from the file"
echo "ok: backup: libuswap kv, donor killed, checksum equal to the plain run ($nread pages read from the file)"

# Refused before any connect: tmpfs (it is RAM), and a file over ulimit -f.
if [ "$(stat -f -c %T /dev/shm 2>/dev/null)" = tmpfs ]; then
	$USWAP -client -tcp 127.0.0.1:1 -pages 4096 -backup /dev/shm >"$tmp/out" 2>&1 && fail "backup on tmpfs was accepted"
	grep -q "tmpfs is not a local disk" "$tmp/out" || fail "backup on tmpfs: wrong message"
	echo "ok: backup on tmpfs is refused"
fi
(ulimit -f 1000 && $USWAP -client -tcp 127.0.0.1:1 -pages 4096 -backup "$bk" >"$tmp/out" 2>&1) && fail "backup over ulimit -f was accepted"
grep -q "over ulimit -f" "$tmp/out" || fail "backup over ulimit -f: wrong message"
echo "ok: backup over ulimit -f is refused"

# RDMA: only where an adapter exists and uswap was built with it (make passes
# RDMA=1 then). Loopback through the HCA, with -verify, then a killed donor.
rdma_addr() {
	for d in /sys/class/infiniband/*; do
		for n in "$d"/device/net/*; do
			[ -e "$n" ] || continue
			a=$(ip -4 -o addr show dev "${n##*/}" scope global 2>/dev/null |
				awk '{sub("/.*", "", $4); print $4; exit}')
			[ -n "$a" ] && { echo "$a"; return; }
		done
	done
}
if [ "${RDMA:-0}" != 1 ]; then
	echo "skip: rdma (built without RDMA)"
elif [ -z "$(ls /sys/class/infiniband 2>/dev/null)" ]; then
	echo "skip: rdma (no RDMA device in /sys/class/infiniband)"
elif [ -z "${RDMA_ADDR:-$(rdma_addr)}" ]; then
	echo "skip: rdma (no IP address on an RDMA device's netdev; set RDMA_ADDR)"
else
	RDMA_ADDR=${RDMA_ADDR:-$(rdma_addr)}
	dtr=-rdma dbind=$RDMA_ADDR: chost=$RDMA_ADDR
	client "uswap -sigbus -rdma $RDMA_ADDR -verify" sigbus -sigbus -store -writes 50
	if [ "$ncpu" -ge 4 ]; then
		client "uswap -sigbus -rdma -threads 3 -ahead 8 -verify" sigbus -sigbus \
			-threads 3 -ahead 8 -store -writes 50
		donor_up 4096
		$USWAP -client $dtr $chost:$port -pages 4096 -resident 1024 $sigbus \
			-sigbus -threads 3 -ahead 8 -ops 100000000 -lost-ms 200 >"$tmp/out" 2>&1 &
		cpid=$!
		sleep 1
		kill -0 $cpid 2>/dev/null || fail "rdma kill: the client ended early"
		kill -KILL $dpid
		t0=$(date +%s%N)
		wait $cpid
		rc=$?
		ms=$((($(date +%s%N) - t0) / 1000000))
		{ wait $dpid; } 2>/dev/null
		dpid=
		[ $rc -eq 1 ] && [ $ms -lt 1000 ] && grep -q "donor lost" "$tmp/out" ||
			fail "rdma kill: client exit $rc after $ms ms"
		echo "ok: rdma donor killed under 3 threads, client exit after $ms ms"
	fi
	dtr=-tcp dbind= chost=127.0.0.1
fi

# preload NAME ARGS...: run an apps kernel under libuswap.so, with $plugin if
# set, and compare its checksum with a plain run.
plugin=
mkdir "$tmp/lib"
preload() {
	name=$1
	shift
	./apps "$@" >"$tmp/out" 2>&1 || fail "$name: plain run"
	want=$(awk '$1 == "kv" || $1 == "io" {print $8}' "$tmp/out")
	donor_up $PAGES
	env LD_PRELOAD=$PWD/libuswap.so USWAP_DONOR=127.0.0.1:$port \
		USWAP_PAGES=$PAGES USWAP_RESIDENT=$RES USWAP_THREADS=2 \
		${plugin:+USWAP_PLUGIN=$plugin} USWAP_STATS=$tmp/lib USWAP_STATS_SEC=1 \
		./apps "$@" >"$tmp/out" 2>&1 || fail "$name"
	got=$(awk '$1 == "kv" || $1 == "io" {print $8}' "$tmp/out")
	[ -n "$want" ] && [ "$got" = "$want" ] ||
		fail "$name: checksum $got, plain $want"
	[ -z "$(ls "$tmp/lib")" ] || fail "$name: the .prom file is left behind"
	donor_done "$name"
}

preload "libuswap kv" kv -mb 16 -ops 500000 -check
preload "libuswap io" io -mb 16 -check
plugin=$PLUGIN
preload "libuswap kv, plugin" kv -mb 16 -ops 500000 -check
donor2_up $PAGES
TEE_DONOR=tcp:127.0.0.1:$port2
plugin=$PLUGIN:$TEE
preload "libuswap kv, plugin:tee, two donors" kv -mb 16 -ops 500000 -check
echo "all checks passed"
