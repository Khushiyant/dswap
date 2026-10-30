#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build a tool on two hosts, run its donor on one and its client on the other,
# and save the output under results/. Fails if either side fails or a tool
# process outlives the run.
#
#   CLIENT=a CLIENT_NODE=4 DONOR=b DONOR_NODE=8 ./run.sh <label> [client args]
#
#   BIN         tool to run: pagebench (default), uswap, or a -asan build
#   PAGES       donor size in pages (default 8192)
#   DONOR=none  run uswap -local on the client alone
#   DONOR_ARGS  extra donor arguments, such as "-idle 0"
#   APP         run `apps $APP` on the client with libuswap.so preloaded
#               (USWAP_* and OMP_* variables are passed on) and `uswap -donor`
#               on the donor; with DONOR=none, plain `apps` runs
#   APP_BIN     client binary to run instead of $REMOTE_DIR/apps
#   TIMEOUT     seconds each side may run (default 900)
#   WRAP        prefix for the client command, such as systemd-run
#   REMOTE_DIR  build directory on the hosts (default dswap-userspace)
#   DIS         Dolphin installation on the hosts (default /opt/DIS)
#   RESULTS     output directory (default results)
#
# No set -e: both sides must finish so their exit codes are reported.
set -uo pipefail
cd "$(dirname "$0")" || exit 1

: "${CLIENT:?} ${CLIENT_NODE:?} ${DONOR:?}"
BIN=${BIN:-pagebench} PAGES=${PAGES:-8192} WRAP=${WRAP:-} DONOR_ARGS=${DONOR_ARGS:-}
REMOTE_DIR=${REMOTE_DIR:-dswap-userspace} DIS=${DIS:-/opt/DIS} RESULTS=${RESULTS:-results}
APP=${APP:-}
[ -n "$APP" ] && BIN=uswap # the donor
label=${1:?usage: run.sh <label> [client args...]}
shift
timeout=${TIMEOUT:-900} # seconds, for each side

# Keepalives make a dead connection exit 255 instead of hanging.
remote() { ssh -o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=15 -o ServerAliveCountMax=4 "$@"; }

if [ "$DONOR" = none ]; then
	case $BIN in
	uswap*) ;;
	*) echo "DONOR=none runs uswap -local; set BIN=uswap" >&2; exit 2 ;;
	esac
	donor_host= hosts=$CLIENT role=-local
else
	: "${DONOR_NODE:?}"
	donor_host=$DONOR hosts="$CLIENT $DONOR" role="-client -rn $DONOR_NODE"
fi

# One run at a time per host: the tools use fixed segment IDs. Lock hosts in
# sorted order. A lock over 20 minutes old outlived the run timeout, so it is
# stale.
lock=/tmp/dswap-testbed.lock
locked=
trap 'for h in $locked; do remote "$h" "rm -rf $lock"; done' EXIT
for h in $(printf '%s\n' $hosts | sort); do
	waited=0
	until remote "$h" "mkdir $lock 2>/dev/null"; do
		[ $? = 255 ] && { echo "FAIL: cannot reach $h"; exit 1; }
		remote "$h" "find $lock -maxdepth 0 -mmin +20 -exec rm -rf {} +"
		[ "$waited" -ge 600 ] && { echo "FAIL: $h busy for 10 minutes ($lock)"; exit 1; }
		sleep 5
		waited=$((waited + 5))
	done
	locked="$locked $h"
done

for h in $hosts; do
	targets=$BIN
	[ -n "$APP" ] && [ "$h" = "$CLIENT" ] && targets="$BIN apps libuswap.so"
	rsync -a ./*.c ./*.h Makefile "$h:$REMOTE_DIR/" &&
		remote "$h" "make -s -C $REMOTE_DIR DIS=$DIS $targets" || exit 1
done

mkdir -p "$RESULTS"
out=$RESULTS/$(date +%Y%m%d-%H%M%S)-$label.txt
{
	echo "# $label  $(date -Iseconds)  rev $(git describe --always --dirty 2>/dev/null || echo none)"
	echo "# client $CLIENT (node $CLIENT_NODE)  donor $DONOR${DONOR_NODE:+ (node $DONOR_NODE)}  bin $BIN  pages $PAGES  wrap '$WRAP'  args: ${APP:+app $APP }$*"
	remote "$CLIENT" "uname -r; cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null; $DIS/bin/query | grep 'SISCI Driver' | cut -d: -f2-" |
		paste -sd ' ' - | sed 's/^/# /'
} > "$out"

donor_rc=0
if [ -n "$donor_host" ]; then
	remote "$DONOR" "timeout $timeout $REMOTE_DIR/$BIN -donor -rn $CLIENT_NODE -pages $PAGES -t $timeout $DONOR_ARGS" > "$out.donor" 2>&1 &
	donor_pid=$!
fi
args= # printf with no arguments would make an empty one
[ $# -gt 0 ] && printf -v args '%q ' "$@"
cmd="$REMOTE_DIR/$BIN $role -pages $PAGES $args"
if [ -n "$APP" ]; then
	cmd="${APP_BIN:-$REMOTE_DIR/apps} $APP $args"
	uenv=
	for v in $(compgen -v OMP_) $([ -n "$donor_host" ] && compgen -v USWAP_); do printf -v kv '%s=%q ' "$v" "${!v}"; uenv+=$kv; done
	if [ -n "$donor_host" ]; then
		cmd="env LD_PRELOAD=\$HOME/$REMOTE_DIR/libuswap.so $uenv USWAP_NODE=$DONOR_NODE USWAP_PAGES=$PAGES $cmd"
	else
		cmd="env $uenv $cmd"
	fi
fi
remote "$CLIENT" "timeout $timeout $WRAP $cmd" >> "$out" 2>&1
client_rc=$?
if [ -n "$donor_host" ]; then
	# A dead client never tells the donor to quit; skip its timeout.
	for _ in $(seq 15); do kill -0 "$donor_pid" 2>/dev/null || break; sleep 1; done
	remote "$DONOR" "pkill -u \$USER -x $BIN" && echo "# donor killed after client exit" >> "$out"
	wait "$donor_pid"
	donor_rc=$?
	sed 's/^/# donor: /' "$out.donor" >> "$out" && rm "$out.donor"
fi

# [p] and [u] keep pgrep from matching its own remote shell.
leftover=$(for h in $hosts; do
	remote "$h" 'pgrep -u "$USER" -af "([p]agebench|[u]swap)(-asan)? -(donor|client|local)"' | sed "s/^/$h: /"
done)

cat "$out"
status=0
[ "$client_rc" = 0 ] || { echo "FAIL: client exited $client_rc"; status=1; }
[ "$donor_rc" = 0 ] || { echo "FAIL: donor exited $donor_rc"; status=1; }
[ -z "$leftover" ] || { echo "FAIL: leftover processes: $leftover"; status=1; }
[ "$status" = 0 ] && echo "PASS: $out"
exit $status
