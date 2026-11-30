#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Boot a stock Ubuntu kernel in QEMU (TCG, no sudo, no KVM), load dswap.ko,
# swap a 48 MB hog to a uswap donor on this host over TCP.
#   run.sh [ok|kill|all]
# ok:   hog verifies, swapoff reads everything back, rmmod.
# kill: the donor is killed while the hog runs; expect I/O errors, no oops.
set -u
KVER=${KVER:-6.8.0-151-generic}
PORT=${PORT:-7600}
CASES=${1:-all}
[ "$CASES" = all ] && CASES="ok kill"

HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$HERE/../..
W=${WORK:-$HERE/.work}
mkdir -p "$W/dl"
W=$(cd "$W" && pwd)
PIDS=()
trap 'kill "${PIDS[@]}" 2>/dev/null' EXIT

die() { echo "run.sh: $*" >&2; exit 1; }

# kernel image
if [ ! -f "$W/vmlinuz" ]; then
	(cd "$W/dl" &&
	 { apt-get download linux-image-unsigned-$KVER ||
	   apt-get download linux-image-$KVER; }) || die "no kernel package"
	dpkg-deb -x "$W"/dl/linux-image-*.deb "$W/dl/x" || die "dpkg-deb"
	cp "$W/dl/x/boot/vmlinuz-$KVER" "$W/vmlinuz" || die "no vmlinuz"
fi

make -C "$HERE/.." KDIR=/lib/modules/$KVER/build >/dev/null || die "module build"
make -C "$ROOT/userspace" SISCI=0 uswap >/dev/null || die "uswap build"
gcc -static -O2 -Wall -o "$W/hog" "$HERE/hog.c" || die "hog build"

# initramfs
rm -rf "$W/rd"
mkdir -p "$W/rd/bin"
cp /usr/bin/busybox "$W/rd/bin/busybox"
cp "$HERE/../dswap.ko" "$W/hog" "$W/rd/"
cp "$HERE/init" "$W/rd/init"
chmod +x "$W/rd/init"
(cd "$W/rd" && find . | cpio -o -H newc --owner=0:0 --quiet | gzip -1) \
	> "$W/initrd" || die "cpio"

run_case() {
	local c=$1 port=$2 log=$W/serial-$1.log donor qemu t0=$SECONDS
	"$ROOT/userspace/uswap" -donor -tcp :$port -pages 16384 -t 3600 \
		> "$W/donor-$c.log" 2>&1 &
	donor=$!
	PIDS+=($donor)
	for _ in $(seq 50); do
		grep -q listening "$W/donor-$c.log" && break
		sleep 0.1
	done
	: > "$log"
	timeout 600 qemu-system-x86_64 -accel tcg -smp 2 -m 256 -nographic \
		-no-reboot -kernel "$W/vmlinuz" -initrd "$W/initrd" \
		-append "console=ttyS0 panic=-1 dswap_port=$port dswap_case=$c" \
		-netdev user,id=n -device virtio-net-pci,netdev=n \
		> "$log" 2>&1 &
	qemu=$!
	PIDS+=($qemu)
	if [ "$c" = kill ]; then
		# kill the donor once the hog has filled and verified
		while kill -0 $qemu 2>/dev/null && ! grep -q "HOG LOOP" "$log"; do
			sleep 1
		done
		sleep 2
		kill $donor 2>/dev/null
		echo "case kill: donor killed"
	fi
	wait $qemu
	kill $donor 2>/dev/null
	local res bad
	res=$(grep -a "DSWAP_RESULT" "$log" | tr -d '\r' | tail -1)
	bad=$(grep -aE "Oops|BUG:|WARNING:|Call Trace|Kernel panic|general protection" "$log")
	if [ -n "$bad" ]; then
		echo "case $c: FAIL (kernel complained)"; echo "$bad" | head
		return 1
	fi
	echo "case $c: ${res:-FAIL (no result line)} [$((SECONDS - t0)) s]"
	case $res in *PASS*) return 0 ;; *) return 1 ;; esac
}

rc=0
for c in $CASES; do
	run_case "$c" $PORT || rc=1
	PORT=$((PORT + 1))
done
exit $rc
