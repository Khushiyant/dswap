#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Checks of several NTB connections from one client, which need two hosts on
# a fabric, so check.sh cannot run them. Builds nothing: run it after
# `make` in $REMOTE_DIR on both, and hold the testbed lock (see run.sh).
#
#   CLIENT=a CLIENT_NODE=4 DONOR=b DONOR_NODE=8 ./check-ntb.sh
#
#   REMOTE_DIR  build directory on both hosts (default dswap-userspace)
#   SSH_OPTS    extra ssh options, e.g. -o ControlMaster=auto -o ControlPath=...%n
#   PAGES       donor size in pages (default 16384, 64 MiB; two donors must
#               fit the host's segment pool)
#   BIG_PAGES   pages of the ring donor larger than the segment pool (default
#               65536, 256 MiB, which the pool of the testbed does not hold)
#
# Stops at the first failure and prints its output.
set -uo pipefail

: "${CLIENT:?} ${CLIENT_NODE:?} ${DONOR:?} ${DONOR_NODE:?}"
REMOTE_DIR=${REMOTE_DIR:-dswap-userspace} PAGES=${PAGES:-16384} BIG_PAGES=${BIG_PAGES:-65536}
RING= # -ring while the ring cases run: every donor and client then takes it
OUT='$HOME/'$REMOTE_DIR/.check-ntb
tmp=$(mktemp -d)
trap 'kill_all; rm -rf "$tmp"' EXIT

remote() { ssh ${SSH_OPTS:-} -o BatchMode=yes -o ConnectTimeout=15 -o ServerAliveInterval=5 -o ServerAliveCountMax=3 "$@"; }
# killmine HOST SIGNAL [NAME]: signal the processes this script started on HOST
# (or just NAME), by the PIDs start recorded. Shared testbeds run other jobs, so
# nothing is matched by name, and a PID counts only if it still runs in $REMOTE_DIR.
killmine() {
	remote "$1" "cd \$HOME/$REMOTE_DIR/.check-ntb 2>/dev/null || exit 0; for f in ${3:-*}.pid; do [ -f \$f ] || continue; p=\$(cat \$f); [ \"\$(readlink /proc/\$p/cwd)\" = \"\$HOME/$REMOTE_DIR\" ] && kill -$2 \$p; done; true" >/dev/null 2>&1
}
kill_all() {
	killmine "$CLIENT" TERM
	killmine "$DONOR" KILL
}
fail() {
	echo "FAIL: $1"
	cat "$tmp"/* 2>/dev/null
	exit 1
}

# start HOST NAME CMD: run CMD in the build directory, detached; NAME.out,
# NAME.err, NAME.pid and NAME.rc land in $OUT on HOST. Only the group is put in
# the background, and its output redirected, so that ssh does not wait for it.
start() {
	remote "$1" "mkdir -p $OUT; rm -f $OUT/$2.*; { cd \$HOME/$REMOTE_DIR && nohup bash -c '$3 >$OUT/$2.out 2>$OUT/$2.err & echo \$! >$OUT/$2.pid; wait \$!; echo \$? >$OUT/$2.rc'; } </dev/null >/dev/null 2>&1 &" ||
		fail "cannot start $2 on $1"
}

# finish HOST NAME SECONDS: wait for NAME to end, copy its output to $tmp/NAME
# and set rc.
finish() {
	local n=$((($3 + 2) / 3))
	while [ $n -gt 0 ] && ! remote "$1" "test -f $OUT/$2.rc"; do
		sleep 3
		n=$((n - 1))
	done
	remote "$1" "cat $OUT/$2.out $OUT/$2.err; echo rc=\$(cat $OUT/$2.rc 2>/dev/null)" >"$tmp/$2" 2>&1
	rc=$(sed -n 's/^rc=//p' "$tmp/$2" | tail -1)
}

# waitfor HOST FILE TEXT SECONDS: wait until FILE on HOST contains TEXT.
waitfor() {
	local n=$((($4 + 2) / 3))
	while [ $n -gt 0 ] && ! remote "$1" "grep -q '$3' $OUT/$2"; do
		sleep 3
		n=$((n - 1))
	done
	[ $n -gt 0 ]
}

# Each donor on a CPU of its own: a ring donor never idles for long, and two
# spinning on one CPU starve each other.
donor() { # NAME INST [PAGES]: a donor for instance INST of the client's node
	start "$DONOR" "$1" "./uswap -donor -rn $CLIENT_NODE:$2 -pages ${3:-$PAGES} -t 60 -cpu $((2 + $2)) $RING"
}
D="$DONOR_NODE"
probe() { # NAME SCENARIO: ntbprobe against instance 0
	start "$CLIENT" "$1" "./ntbprobe $2 $D:0 $PAGES"
	finish "$CLIENT" "$1" 60
}
# donor_ok NAME: the donor exited 0 with a clean shutdown.
donor_ok() {
	finish "$DONOR" "$1" 60
	[ "$rc" = 0 ] && grep -q "clean shutdown" "$tmp/$1" || fail "$2: the donor did not exit clean (rc $rc)"
}

kill_all

# 1. A donor that is not there: NULL, no exit.
probe absent absent
[ "$rc" = 0 ] || fail "absent donor: rc $rc"
echo "ok: try_open of an absent donor returns NULL"

# 2. A size mismatch is refused without costing the donor its client: a
# correct open of the same instance then works.
donor d0 0
sleep 1
probe mismatch mismatch
[ "$rc" = 0 ] || fail "size mismatch: rc $rc"
donor_ok d0 "size mismatch"
echo "ok: try_open of a donor of another size returns NULL; the right size then opens"

# 3. A try that gives up before the donor answers leaves no quit behind that
# stops the next. If the donor connects in the instant between our landing
# segment becoming available and the failed try quitting, it honours the quit
# and exits, and the next try fails; so is the donor that connects just before
# a real failure. That window is a millisecond against the donor's 100 ms poll:
# run the scenario again, with a new donor, up to three times.
ok=
for attempt in 1 2 3; do
	donor d0 0
	sleep 1
	probe retry retry
	if [ "$rc" = 0 ]; then
		donor_ok d0 retry
		ok=1
		break
	fi
	kill_all
	finish "$DONOR" d0 30
done
[ -n "$ok" ] || fail "retry: rc $rc after $attempt tries"
echo "ok: a try that timed out does not stop the next one"

# 4. A landing segment that cannot be removed keeps the instance stuck, and the
# instance opens again once what held it lets go. The probe holds it by a
# connection of its own; the donor, told to quit, exits.
remote "$CLIENT" "mkdir -p $OUT; rm -f $OUT/s.*"
donor d0 0
sleep 1
start "$CLIENT" p "./ntbprobe stuck $D:0 $PAGES \$HOME/$REMOTE_DIR/.check-ntb/s"
waitfor "$CLIENT" p.out "stuck\|skip" 90 || { finish "$CLIENT" p 5; fail "stuck: no report"; }
finish "$DONOR" d0 60
[ "$rc" = 0 ] || fail "stuck: the first donor did not exit clean (rc $rc)"
donor d1 0
sleep 4
remote "$CLIENT" "touch $OUT/s.go"
finish "$CLIENT" p 90
if [ "$rc" = 77 ]; then
	kill_all
	echo "skip: stuck (the SISCI driver removed a segment that was held)"
else
	[ "$rc" = 0 ] || fail "stuck: the instance did not recover (rc $rc)"
	donor_ok d1 "stuck"
	echo "ok: a landing segment that could not be removed keeps its instance stuck, which opens again once removable"
fi

# tee_client NAME ENV ARGS...: uswap through tee, donors on instances 0 and 1.
tee_client() {
	local n=$1 env=$2
	shift 2
	start "$CLIENT" "$n" "env TEE_DONOR=ntb:$D:1 $env timeout 120 ./uswap -client -rn $D:0 -pages $PAGES -resident 4096 \
-sigbus -cpu 1 -verify -store -writes 50 -plugin \$HOME/$REMOTE_DIR/plugins/tee.so $RING $*"
}

# 4. Two donors at once, fetching from each.
for src in first second; do
	donor d0 0
	donor d1 1
	sleep 1
	tee_client c "TEE_READ=$src" -ops 300000
	finish "$CLIENT" c 120
	[ "$rc" = 0 ] && awk '$1 == "mode" { for (i = 1; i <= NF; i++) if ($i == "bad") b = i; getline; exit $b != 0 }' "$tmp/c" ||
		fail "two donors, fetching from the $src: rc $rc or bad pages"
	donor_ok d0 "two donors"
	donor_ok d1 "two donors"
	echo "ok: two NTB donors through tee, fetching from the $src, -verify"
done

# 5. The same instance twice is refused, clearly.
donor d0 0
sleep 1
start "$CLIENT" c "env TEE_DONOR=ntb:$D:0 timeout 60 ./uswap -client -rn $D:0 -pages $PAGES -plugin \$HOME/$REMOTE_DIR/plugins/tee.so -ops 1000"
finish "$CLIENT" c 90
[ "$rc" = 1 ] && grep -q "already connected, or the instance is in use" "$tmp/c" || fail "same instance twice: rc $rc"
kill_all
finish "$DONOR" d0 70
echo "ok: a second connection to one donor instance is refused"

# kill_donor SECONDS INST: kill donor d<INST> that long from now, and fail
# unless the client is still running then, so the kill happens under load.
kill_donor() {
	sleep "$1"
	remote "$CLIENT" "test ! -f $OUT/c.rc" || fail "the client ended before donor $2 was killed"
	killmine "$DONOR" KILL "d$2"
}

# 6. A replica that dies is only written to, never read, and is found out all
# the same: its next put or flush fails, and the client exits 1, donor lost.
# Before ABI 4's segment events and the dead check in put, the client finished
# as if nothing had happened. A killed donor's segment goes with it, and the
# event reaches the client (6-9 ms on the testbed), so the output must say so.
replica_killed() {
	donor d0 0
	donor d1 1
	sleep 1
	tee_client c "" -ops 100000000 -lost-ms 3000
	kill_donor 12 1
	finish "$CLIENT" c 90
	[ "$rc" = 1 ] && grep -q "donor lost" "$tmp/c" || fail "$1: replica killed: rc $rc"
	grep -q "ntb $D:1: segment event" "$tmp/c" || fail "$1: replica killed: no segment event for $D:1"
	kill_all
	finish "$DONOR" d0 70
	finish "$DONOR" d1 70
	echo "ok: $1: a replica killed under tee is found by its next put (rc 1, donor lost), by segment event"
	grep "^uswap: ntb $D:1" "$tmp/c" | head -3
}
replica_killed direct

# replica_stopped MODE: a replica that is stopped, not killed, keeps its segment
# and so sends no event: only the timeout finds it, within about -lost-ms. Only
# ring mode has a put that waits on the donor; a direct put is posted and never
# looks back, so the direct client does not notice a stopped replica.
replica_stopped() {
	donor d0 0
	donor d1 1
	sleep 1
	tee_client c "" -ops 100000000 -lost-ms 3000
	sleep 12
	remote "$CLIENT" "test ! -f $OUT/c.rc" || fail "the client ended before donor 1 was stopped"
	killmine "$DONOR" STOP d1
	finish "$CLIENT" c 15
	killmine "$DONOR" CONT d1
	[ "$rc" = 1 ] && grep -q "donor lost" "$tmp/c" || fail "$1: replica stopped: rc $rc"
	grep -q "segment event" "$tmp/c" && fail "$1: replica stopped: a segment event for a segment that stayed"
	kill_all
	finish "$DONOR" d0 70
	finish "$DONOR" d1 70
	echo "ok: $1: a replica stopped under tee is found by the timeout (rc 1, donor lost), with no segment event"
}

# 7. A donor that dies while it is read is lost: exit 1 within lost-ms.
for victim in 0 1; do
	donor d0 0
	donor d1 1
	sleep 1
	tee_client c "$([ $victim = 1 ] && echo TEE_READ=second)" -ops 100000000 -lost-ms 500
	kill_donor 12 $victim
	finish "$CLIENT" c 90
	[ "$rc" = 1 ] && grep -q "donor lost" "$tmp/c" || fail "donor $victim killed: rc $rc"
	grep -q "ntb $D:$victim: segment event" "$tmp/c" || fail "donor $victim killed: no segment event"
	kill_all
	finish "$DONOR" d0 70
	finish "$DONOR" d1 70
	echo "ok: the read donor ($victim) killed: the client exits 1, donor lost"
done

# Ring mode: the donor keeps its pages in private memory and takes puts through
# a ring. Every donor and client below takes -ring.
RING=-ring

# ring_ok NAME DESC: the client ended 0 with no bad pages, and its donor clean.
ring_ok() {
	[ "$rc" = 0 ] && awk '$1 == "mode" { for (i = 1; i <= NF; i++) if ($i == "bad") b = i; getline; exit $b != 0 }' "$tmp/$1" ||
		fail "$2: rc $rc or bad pages"
}

# 8. One ring donor, -verify, across threads and readahead.
for cfg in "1 1" "3 8" "1 8" "3 1"; do
	set -- $cfg
	donor d0 0
	sleep 1
	start "$CLIENT" c "timeout 120 ./uswap -client -rn $D:0 -pages $PAGES -resident 4096 -sigbus -cpu 1 -verify \
-threads $1 -ahead $2 -ops 1000000 -ring"
	finish "$CLIENT" c 120
	ring_ok c "ring, threads $1 ahead $2"
	grep -q "^# ring $D:0: [1-9]" "$tmp/c" || fail "ring, threads $1 ahead $2: no puts went through the ring"
	donor_ok d0 "ring, threads $1 ahead $2"
	echo "ok: a ring donor, -verify, threads $1 ahead $2"
done

# 9. A private region larger than the segment pool. First the control: a direct
# donor of that size has to put its pages in a segment, and cannot.
RING=
donor d0 0 $BIG_PAGES
finish "$DONOR" d0 30
[ "$rc" != 0 ] && grep -qi "out of local resources" "$tmp/d0" || fail "a direct donor of $BIG_PAGES pages: rc $rc, expected no segment (BIG_PAGES must exceed the pool)"
RING=-ring
echo "ok: a direct donor of $BIG_PAGES pages cannot create its segment"
donor d0 0 $BIG_PAGES
sleep 1
start "$CLIENT" c "timeout 180 ./uswap -client -rn $D:0 -pages $BIG_PAGES -resident 8192 -sigbus -cpu 1 -verify \
-threads 2 -ops 1000000 -ring"
finish "$CLIENT" c 180
ring_ok c "a ring donor of $BIG_PAGES pages"
donor_ok d0 "a ring donor of $BIG_PAGES pages"
echo "ok: a ring donor of $BIG_PAGES pages ($((BIG_PAGES / 256)) MiB), more than the segment pool, -verify"

# 10. The two modes are refused against each other, whichever way round.
donor d0 0
sleep 1
start "$CLIENT" c "timeout 60 ./uswap -client -rn $D:0 -pages $PAGES -ops 1000"
finish "$CLIENT" c 90
[ "$rc" = 1 ] && grep -q "different -pages, or runs with -ring" "$tmp/c" || fail "direct client, ring donor: rc $rc"
kill_all
finish "$DONOR" d0 70
RING=
donor d0 0
RING=-ring
sleep 1
start "$CLIENT" c "timeout 60 ./uswap -client -rn $D:0 -pages $PAGES -ops 1000 -ring"
finish "$CLIENT" c 90
[ "$rc" = 1 ] && grep -q "different -pages, or runs without -ring" "$tmp/c" || fail "ring client, direct donor: rc $rc"
kill_all
finish "$DONOR" d0 70
echo "ok: a ring client and a direct donor, and the reverse, are refused"

# 11. -ring with -forward or -fetch dma is refused before anything connects.
for bad in "-forward" "-fetch dma"; do
	start "$CLIENT" c "./uswap -client -rn $D:0 -pages $PAGES -sigbus -ring $bad"
	finish "$CLIENT" c 20
	[ "$rc" = 1 ] && grep -q "ring cannot" "$tmp/c" || fail "-ring $bad: rc $rc"
done
echo "ok: -ring with -forward or -fetch dma is refused"

# 12. A ring replica that dies, only written to, and the read donor that dies.
replica_killed ring
replica_stopped ring
for victim in 0 1; do
	donor d0 0
	donor d1 1
	sleep 1
	tee_client c "$([ $victim = 1 ] && echo TEE_READ=second)" -ops 100000000 -lost-ms 500
	kill_donor 12 $victim
	finish "$CLIENT" c 90
	[ "$rc" = 1 ] && grep -q "donor lost" "$tmp/c" || fail "ring donor $victim killed: rc $rc"
	grep -q "ntb $D:$victim: segment event" "$tmp/c" || fail "ring donor $victim killed: no segment event"
	kill_all
	finish "$DONOR" d0 70
	finish "$DONOR" d1 70
	echo "ok: ring: the read donor ($victim) killed: the client exits 1, donor lost"
done
RING=
echo "all NTB checks passed"
