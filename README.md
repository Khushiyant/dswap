# dSwap

dSwap lets a Linux program use memory on another machine as a tier between
local DRAM and storage. When the program's working set does not fit in local
memory, cold pages go to a donor machine over a PCIe fabric instead of to a
swap device, and come back on a page fault.

PCIe between machines is not cache-coherent. A write to remote memory is
posted and cheap, but a CPU read stalls until the data comes back, and a page
fault waits on exactly that read. So by default the client does not read pages
across the fabric: it asks the donor to write the page into local memory. On
Dolphin PXH810 adapters that takes about 2 µs per 4 KiB page, where a CPU read
takes 170 µs.

Programs run unmodified. `libuswap.so`, loaded with `LD_PRELOAD`, places a
program's large allocations in a region backed by the donor and serves its
page faults with userfaultfd and SIGBUS. With the same local memory as Linux
swapping to an NVMe drive, Redis serves 6.2 times as many GETs.

## Requirements

- Two x86-64 nodes running Linux 6.8 or later (for `UFFDIO_MOVE`), connected
  by Dolphin PCIe adapters with eXpressWare and the SISCI development package.
- Access to `/dev/SISCI` for the user running the tools.
- gcc and make. `pagebench` needs AVX2.

Without the adapters, `make SISCI=0` builds a TCP transport. It is useful for
trying dSwap out, but over 1 GbE it is slower than swapping to an NVMe drive.

## Build

    make
    sudo make install
    make SISCI=0 check    # loopback test, no fabric needed

`DIS` points at eXpressWare (default `/opt/DIS`), `PREFIX` sets the install
prefix (default `/usr/local`) and `DESTDIR` stages for packaging. `make
install` puts `uswap`, `pagebench`, `libuswap.so`, the plugin headers under
`include/dswap/` and a systemd unit for the donor under `$PREFIX`.

## Running

Start a donor on one node and the program on the other. `-rn` and
`USWAP_NODE` name the other side by its SISCI node ID (`/opt/DIS/bin/query`
shows it), and both sides must agree on the number of pages.

    node8$ uswap -donor -rn 4 -pages 16384
    node4$ LD_PRELOAD=libuswap.so USWAP_NODE=8 USWAP_PAGES=16384 \
               USWAP_RESIDENT=4096 redis-server

A donor serves one client and exits. A host can run several donors, or
several clients, at once: add an instance number, `-rn 4:1` on the donor and
`USWAP_NODE=8:1` on the client (0 to 127, default 0). Each donor/client pair
uses its own instance on both hosts. To keep one running, put its options in
`/etc/uswap/NAME.conf` and enable the unit:

    # /etc/uswap/node8.conf
    USWAP_DONOR_ARGS="-rn 4 -pages 16384"

    sudo systemctl enable --now uswap-donor@node8

Over TCP the donor takes `-tcp :PORT` and the client sets
`USWAP_DONOR=host:port`. Over RDMA (InfiniBand or RoCE, built when libibverbs
and librdmacm are installed, `make RDMA=0` to skip) the donor takes `-rdma
[ADDR:]PORT` and the client `USWAP_RDMA=host:port`. It needs no root, but
`ulimit -l` must cover the region. The donor trusts its network: anyone who can
reach the port can read and write the region.

If the donor stops answering for `USWAP_LOST_MS` (default 1000), the program
exits with `uswap: donor lost` rather than hang or use a page it never got
back.

With `USWAP_BACKUP=DIR` (`-backup DIR` for `uswap -client`) every evicted page
is also written to an unnamed file in DIR, and a lost donor no longer ends the
program: it prints `continuing from DIR` and fetches from the file. DIR must be
on a local disk with room for the whole region and 10% to spare; network
filesystems, FUSE and tmpfs are refused. Write forwarding is off with a backup.

`-ring` on the donor and on the client (`USWAP_RING=1`; NTB only) keeps the
donor's pages in ordinary memory, so a donor can exceed the host's SISCI segment
pool. The client then puts each evicted page to a ring that the donor copies out
and acknowledges. It does not combine with `-forward` or `-fetch dma`.

`uswap -donor -tcp :PORT -bw MBIT` limits a TCP donor to MBIT Mbit/s
(0 means no limit; an NTB donor ignores it).

`uswap -client` runs a synthetic workload against a donor, `pagebench`
compares the ways SISCI can move a page, `uffdbench` times a page fault with
each way of catching it, and `make apps` builds the test workloads. `run.sh`
runs any of them on two hosts over SSH; its settings are at the top of the
script.

## Settings

| Variable | Default | |
|---|---|---|
| `USWAP_NODE` | | donor's node ID |
| `USWAP_DONOR` | | `host:port` of a TCP donor, instead of `USWAP_NODE` |
| `USWAP_PAGES` | 16384 | region size in pages |
| `USWAP_RESIDENT` | pages / 4 | pages kept in local memory |
| `USWAP_FETCH` | `push` | `push` or `dma` |
| `USWAP_AHEAD` | 1 | largest readahead window |
| `USWAP_RESERVE` | 16 | free pages the evictor keeps |
| `USWAP_POLICY` | `ghost` | `ghost` or `fifo` |
| `USWAP_SIGBUS` | 1 | serve faults by SIGBUS (1) or a handler thread (0) |
| `USWAP_FORWARD` | `USWAP_SIGBUS` | send plain stores to the donor instead of fetching the page |
| `USWAP_CPU` | 2 | CPU of the main thread; the evictor runs on the one below |
| `USWAP_APP_CPUS` | | `rest` lets threads use every CPU but the evictor's |
| `USWAP_THREADS` | 1 | threads that may make guarded system calls at once |
| `USWAP_FETCH_SLOTS` | CPUs, at most 8 | faults fetched at once (SIGBUS mode only; 1 with a handler thread) |
| `USWAP_LOST_MS` | 1000 | silence after which the donor counts as lost |
| `USWAP_BACKUP` | | directory for a disk copy of evicted pages, used if the donor is lost |
| `USWAP_MIN` | 1 MiB | smallest `malloc` placed in the region |
| `USWAP_MMAP_MIN` | 64 KiB | smallest anonymous `mmap` placed in the region |
| `USWAP_IO_CHUNK` | 64 | pages per piece of a guarded system call |
| `USWAP_STATS` | | directory for the metrics file |
| `USWAP_STATS_SEC` | 10 | seconds between metrics writes |
| `USWAP_PLUGIN` | | plugins to load, `a.so:b.so` |

## Metrics

With `USWAP_STATS=DIR`, each process writes `DIR/uswap-PID.prom` for
node_exporter's textfile collector: faults, fetches, evictions, forwarded
stores and resident pages.

## Plugins

A plugin is a shared object that includes `<dswap/plugin.h>` and can
transform pages on their way to and from the donor, or wrap the transport to
see every fetch and put. `plugins/xor.c` and `plugins/tee.c` are examples.
`page_in` and `page_out` run in the SIGBUS handler, so they must not allocate
or take locks, and may run on several threads at once, one per fetch slot.

## Kernel module

`kernel/` holds `dswap.ko`, a block device (`/dev/dswap0`) that Linux swaps to,
backed by a donor's memory over TCP or RDMA. It speaks the same protocol as
`uswap -donor -tcp` and `-rdma`, so the donor is unchanged.

    make -C kernel
    sudo insmod kernel/dswap.ko donor=10.0.0.2 port=7600 pages=16384
    sudo mkswap /dev/dswap0 && sudo swapon /dev/dswap0

`pages` must match the donor's `-pages`; `lost_ms` (default 1000) is how
long a silent donor is waited for. Over TCP that is per call. Over RDMA it is
per request, counted from when blk-mq starts the request, so time spent queued
behind other I/O counts too. If the donor is lost the device fails all I/O.

`dswap.ko` is the core and the TCP transport and needs nothing but the kernel.
`transport=rdma` connects to a `uswap -donor -rdma [ADDR:]PORT` donor and
swaps with one-sided RDMA reads and writes, over one connection per hardware
queue (`queues=N`, default one per CPU, at most 8). It is a second module,
`dswap_rdma.ko`, which needs `ib_core` and `rdma_cm`. Load `dswap.ko` first;
the device appears when `dswap_rdma.ko` loads:

    sudo insmod kernel/dswap.ko transport=rdma donor=10.0.0.2 port=7600 pages=16384
    sudo insmod kernel/dswap_rdma.ko

(Use `modprobe` where the modules are installed; `insmod` needs the rdma
modules loaded first.) `rmmod dswap_rdma` removes the device, once no swap is
on it. If the RDMA device goes away under it (`rdma link delete`, a provider
unload) the device fails all I/O and lets go of the RDMA device.
`make -C kernel OFED=/usr/src/ofa_kernel/default` builds `dswap_rdma.ko`
against MLNX_OFED. `sync=1` (RDMA only) swaps in without the swap cache and
without an I/O scheduler, which suits a fast transport.

`kernel/test/run.sh` boots a stock Ubuntu kernel in QEMU, without root or
KVM, and swaps a 48 MB process to a local donor; the `rdma-*` cases do the
same over soft-RoCE. The `md-*` cases (`md-ok`, `md-kill`, `md-stop`) put md
RAID1 over `/dev/dswap0` and a virtio disk, as below.

### Backing the device with a local disk

md RAID1 needs no module change. The disk is a write-mostly leg, which makes
md read from the donor and only write to the disk, and the donor leg is
failfast, so md marks it Faulty on its first error:

    mdadm --create /dev/md0 --run --level=1 --raid-devices=2 --metadata=1.2 \
        --assume-clean --bitmap=internal --bitmap-chunk=16384 --write-behind=4096 \
        --failfast /dev/dswap0 --write-mostly /dev/DISK
    echo -failfast > /sys/block/md0/md/dev-DISK/state
    mkswap /dev/md0 && swapon /dev/md0

mdadm's `--failfast` and `--write-mostly` stick to every device after them
and `--nofailfast` is not valid in create mode, so the disk comes out failfast
and the `echo` clears it. `--assume-clean` is safe here only because swap never
reads a block it has not written.

`run.sh md-ok md-kill md-stop` checks, in QEMU over the tcp transport:

- `md-ok`: the hog verifies through md, md reads `dswap0` and (almost) not the
  disk, swapoff reads everything back, and neither leg is Faulty.
- `md-kill`, `md-stop`: the donor is killed or SIGSTOPped while `dswap0` is
  in_sync. md marks it Faulty after the kill (0 s after a kill, 2 s after a
  stop with `lost_ms=2000`, to 1 s), the hog completes two more verify passes
  that start after the fault with swap-in served from the disk, and swapoff
  works.

A returned donor is not re-attached: the device stays dead until the module is
reloaded and re-added, with a full rebuild from the disk (not tested).

## Security

The donor can read and modify every page it holds. Run it only between hosts
that trust each other. Report vulnerabilities privately through GitHub's
security advisories.

## License

Apache-2.0, except `kernel/`, which is GPL-2.0. Sign off your commits
(`git commit -s`) to certify the
[Developer Certificate of Origin](https://developercertificate.org/).
