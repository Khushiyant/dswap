#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Boot a stock Ubuntu kernel in QEMU (TCG, no sudo, no KVM), load dswap.ko,
# swap a 48 MB hog to a uswap donor on this host over TCP.
#   run.sh [ok|kill|rdma|rdma-ok|rdma-kill|rdma-timeout|rdma-remove|rdma-race|rdma-sync|md-ok|md-kill|md-stop|all]
# ok:   hog verifies, swapoff reads everything back, rmmod.
# kill: the donor is killed while the hog runs; expect I/O errors, no oops.
# The rdma cases (not in all) bring up soft-RoCE (rdma_rxe on eth0) and talk
# to the guest's own address. They need a few more debs.
# rdma:      rping and ib_read_lat.
# rdma-ok:   as ok, with transport=rdma. The donor (uswap -donor -rdma) runs
#            in the guest, started before any memory pressure.
# rdma-kill: as kill; the guest kills its own donor.
# rdma-timeout: the queue's io_timeout drops to 1 ms in the hog's verify loop,
#            so a request in flight times out: the device must fail, with
#            no hang, and rmmod must work.
# rdma-remove: soft-RoCE's device is deleted ("rdma link delete rxe0") while
#            the hog runs: expect "donor lost (device removed)", I/O errors,
#            no oops and no hung task, then swapoff, rmmod dswap_rdma dswap
#            and rmmod rdma_rxe must all work.
# rdma-race: with the device idle, rmmod dswap_rdma races "rdma link delete"
#            three times (each order, and at once): no oops, no hang.
# rdma-sync: as rdma-ok with sync=1: swap readahead must stay off while
#            pswpin rises, and the queue must have no I/O scheduler.
# The md cases (not in all) put md RAID1 over /dev/dswap0 (--failfast) and a
# virtio disk (--write-mostly, write-behind, internal bitmap, --assume-clean)
# and swap on /dev/md0, over the tcp transport. They need raid1.ko and mdadm.
# md-ok:     the hog verifies through md, swapoff reads everything back.
# md-kill:   the donor is killed while the hog verifies: the dswap leg must
#            go Faulty, the hog must go on and verify, swapoff must work.
# md-stop:   as md-kill, with the donor SIGSTOPped instead of killed.
# SMP and QUEUES set the guest's CPUs and the module's queues (0: one per CPU).
set -u
KVER=${KVER:-6.8.0-151-generic}
PORT=${PORT:-7600}
SMP=${SMP:-2}
QUEUES=${QUEUES:-0}
CASES=${*:-all}
[ "$CASES" = all ] && CASES="ok kill"

HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$HERE/../..
W=${WORK:-$HERE/.work}
mkdir -p "$W/dl"
W=$(cd "$W" && pwd)
PIDS=()
cleanup() {
	local p
	for p in ${PIDS[@]+"${PIDS[@]}"}; do kill -CONT $p; kill $p; done 2>/dev/null
	rm -f "$W"/disk-*.img
}
trap cleanup EXIT

die() { echo "run.sh: $*" >&2; exit 1; }

# kernel image
if [ ! -f "$W/vmlinuz" ]; then
	(cd "$W/dl" &&
	 { apt-get download linux-image-unsigned-$KVER ||
	   apt-get download linux-image-$KVER; }) || die "no kernel package"
	dpkg-deb -x "$W"/dl/linux-image-*.deb "$W/dl/x" || die "dpkg-deb"
	cp "$W/dl/x/boot/vmlinuz-$KVER" "$W/vmlinuz" || die "no vmlinuz"
fi

make -C "$HERE/.." KDIR=/lib/modules/$KVER/build >/dev/null ||
	die "module build"
make -C "$ROOT/userspace" SISCI=0 uswap >/dev/null || die "uswap build"
gcc -static -O2 -Wall -o "$W/hog" "$HERE/hog.c" || die "hog build"

# insmod does not resolve dependencies: copy .ko files in load order
# (MODX: the extracted modules deb, MODOUT: where they and "mods" go)
modorder() {
	local f d
	case " $seen " in *" $1 "*) return ;; esac
	seen="$seen $1"
	f=$(find "$MODX/lib/modules" -name "$1.ko")
	[ -n "$f" ] || return 0	# built in
	for d in $(modinfo -F depends "$f" | tr , ' '); do modorder $d; done
	cp "$f" "$MODOUT/"
	echo $1 >> "$MODOUT/mods"
}

# md cases: raid1.ko (unless built in) and mdadm, with the libs ldd finds
stage_md() {
	local x=$W/md/x f l
	if [ ! -d "$x" ]; then
		mkdir -p "$W/md" && (cd "$W/md" &&
		 apt-get download linux-modules-$KVER &&
		 for d in *.deb; do dpkg-deb -x "$d" x || exit 1; done) ||
			{ rm -rf "$x"; die "md packages"; }
	fi
	mkdir -p "$W/rd/md"
	: > "$W/rd/md/mods"
	MODX=$x MODOUT=$W/rd/md seen=
	modorder raid1
	f=$(command -v mdadm) || die "no mdadm on this host"
	for l in "$f" $(ldd "$f" | tr -s ' \t' '\n\n' | grep '^/'); do
		mkdir -p "$W/rd$(dirname "$l")"
		cp -L "$l" "$W/rd$l"
	done
}

# rdma cases: Ubuntu modules + verbs userspace, never the host's OFED
stage_rdma() {
	local x=$W/rdma/x m
	if [ ! -d "$x" ]; then
		mkdir -p "$W/rdma" && (cd "$W/rdma" &&
		 apt-get download linux-modules-$KVER linux-modules-extra-$KVER \
		  libibverbs1=39.0-1 ibverbs-providers=39.0-1 librdmacm1=39.0-1 \
		  libibverbs-dev=39.0-1 librdmacm-dev=39.0-1 \
		  rdmacm-utils=39.0-1 libibumad3=39.0-1 perftest=4.4+0.37-1 \
		  libnl-3-200=3.5.0-0.1 libnl-route-3-200=3.5.0-0.1 \
		  iproute2=5.15.0-1ubuntu2.2 &&
		 for d in *.deb; do dpkg-deb -x "$d" x || exit 1; done) ||
			{ rm -rf "$x"; die "rdma packages"; }
	fi
	mkdir -p "$W/rd/rdma"
	MODX=$x MODOUT=$W/rd/rdma seen=
	# crc32_generic: rxe's ICRC wants the crypto algo, no depends entry
	for m in rdma_rxe rdma_ucm ib_uverbs crc32_generic; do modorder $m; done
	# uswap, for the donor, built against the debs' headers and libs. It
	# is built in a copy so the host build of userspace/uswap is left alone.
	rm -rf "$W/us" && mkdir "$W/us" && cp "$ROOT"/userspace/*.[ch] \
		"$ROOT"/userspace/Makefile "$W/us/" &&
	cp -r "$ROOT/userspace/plugins" "$W/us/" || die "uswap copy"
	make -C "$W/us" SISCI=0 RDMA=1 CPPFLAGS="-I$x/usr/include" \
		LDFLAGS="-L$x/usr/lib/x86_64-linux-gnu -Wl,-rpath-link,$x/usr/lib/x86_64-linux-gnu:$x/lib/x86_64-linux-gnu" \
		uswap >/dev/null || die "uswap build against the rdma debs"
	cp "$W/us/uswap" "$x/uswap"
	# binaries and the libs ldd finds, at their guest paths; the debs' libs
	# win over the host's
	local XL=$x/usr/lib/x86_64-linux-gnu:$x/lib/x86_64-linux-gnu f l
	for f in usr/bin/rdma usr/bin/rping usr/bin/ib_read_lat uswap \
	    usr/lib/x86_64-linux-gnu/libibverbs/librxe-rdmav34.so \
	    usr/lib/x86_64-linux-gnu/librdmacm.so.1; do
		for l in "$x/$f" $(LD_LIBRARY_PATH=$XL ldd "$x/$f" |
		    tr -s ' \t' '\n\n' | grep '^/'); do
			mkdir -p "$W/rd$(dirname "${l#$x}")"
			cp -L "$l" "$W/rd${l#$x}"
		done
	done
	mv "$W/rd/uswap" "$W/rd/bin/uswap-rdma"
	# libgcc_s: pthread_exit dlopens it, ldd misses it
	cp -L /lib/x86_64-linux-gnu/libgcc_s.so.1 "$W/rd/lib/x86_64-linux-gnu/"
	mkdir -p "$W/rd/etc/libibverbs.d"
	cp "$x/etc/libibverbs.d/rxe.driver" "$W/rd/etc/libibverbs.d/"
}

# initramfs
rm -rf "$W/rd"
mkdir -p "$W/rd/bin"
cp /usr/bin/busybox "$W/rd/bin/busybox"
case " $CASES " in *" rdma"*) stage_rdma ;; esac
case " $CASES " in *" md-"*) stage_md ;; esac
# dswap.ko needs no rdma; dswap_rdma.ko goes in only for the rdma cases
cp "$HERE/../dswap.ko" "$W/hog" "$W/rd/"
case " $CASES " in *" rdma"*) cp "$HERE/../dswap_rdma.ko" "$W/rd/" ;; esac
cp "$HERE/init" "$W/rd/init"
chmod +x "$W/rd/init"
(cd "$W/rd" && find . | cpio -o -H newc --owner=0:0 --quiet | gzip -1) \
	> "$W/initrd" || die "cpio"

run_case() {
	local c=$1 port=$2 log=$W/serial-$1.log donor= qemu t0=$SECONDS
	if [ "${c#rdma}" = "$c" ]; then
		"$ROOT/userspace/uswap" -donor -tcp :$port -pages 16384 -t 3600 \
			> "$W/donor-$c.log" 2>&1 &
		donor=$!
		PIDS+=($donor)
		for _ in $(seq 50); do
			grep -q listening "$W/donor-$c.log" && break
			sleep 0.1
		done
	fi
	: > "$log"
	local disk=() killed=
	case $c in md-*)
		rm -f "$W/disk-$c.img"
		truncate -s 256M "$W/disk-$c.img"
		disk=(-drive "file=$W/disk-$c.img,format=raw,if=virtio") ;;
	esac
	timeout 600 qemu-system-x86_64 -accel tcg -smp $SMP -m 256 -nographic \
		-no-reboot -kernel "$W/vmlinuz" -initrd "$W/initrd" \
		-append "console=ttyS0 panic=-1 dswap_port=$port dswap_case=$c dswap_queues=$QUEUES" \
		-netdev user,id=n -device virtio-net-pci,netdev=n "${disk[@]}" \
		> "$log" 2>&1 &
	qemu=$!
	PIDS+=($qemu)
	if [ "$c" = kill ] || [ "$c" = md-kill ] || [ "$c" = md-stop ]; then
		# kill the donor once the hog has filled and verified
		while kill -0 $qemu 2>/dev/null && ! grep -q "HOG LOOP" "$log"; do
			sleep 1
		done
		sleep 2
		killed=$(date +%s)
		if [ "$c" = md-stop ]; then
			kill -STOP $donor
			echo "case $c: donor stopped at $killed"
		else
			kill $donor 2>/dev/null
			echo "case $c: donor killed at $killed"
		fi
	fi
	wait $qemu
	[ -n "$donor" ] && { kill -CONT $donor; kill $donor; } 2>/dev/null
	rm -f "$W/disk-$c.img"
	local res bad
	res=$(grep -a "DSWAP_RESULT" "$log" | tr -d '\r' | tail -1)
	bad=$(grep -aE "Oops|BUG:|WARNING:|Call Trace|Kernel panic|general protection|blocked for more than|soft lockup|self-detected stall" "$log")
	if [ -n "$bad" ]; then
		echo "case $c: FAIL (kernel complained)"; echo "$bad" | head
		return 1
	fi
	if [ -n "$killed" ] && [ "${c#md-}" != "$c" ]; then
		# the guest's clock is the host's (qemu's default rtc), to 1 s
		local f
		f=$(grep -a "^MD FAULTY" "$log" | tr -d '\r' | sed 's/.* at //')
		if [ -z "$f" ] || [ "$f" -lt "$killed" ]; then
			echo "case $c: FAIL (Faulty at ${f:-never}, not after the kill at $killed)"
			return 1
		fi
		echo "case $c: kill to Faulty: $((f - killed)) s (+-1)"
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
