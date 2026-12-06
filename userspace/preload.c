// SPDX-License-Identifier: Apache-2.0
/*
 * libuswap: LD_PRELOAD library that puts a program's large allocations in a
 * uswap region (see swap.c), so an unmodified program swaps to a donor's
 * memory. Active only when USWAP_NODE is set. Start the donor with
 * `uswap -donor -rn <client node> -pages $USWAP_PAGES`.
 *
 *   USWAP_NODE      the donor's node ID (required)
 *   USWAP_PAGES     region size in 4 KiB pages (default 16384)
 *   USWAP_RESIDENT  pages that may be resident (default PAGES / 4)
 *   USWAP_FETCH     push (default) or dma
 *   USWAP_AHEAD     pages fetched per fault (default 1)
 *   USWAP_RESERVE   pages the evictor keeps free (default as uswap)
 *   USWAP_POLICY    ghost (default) or fifo, as uswap -policy
 *   USWAP_SIGBUS    1 (default): the faulting thread serves its fault;
 *                   0: handler thread
 *   USWAP_FORWARD   1: a pure store to a donor page goes to the donor's
 *                   write log instead of fetching it (needs USWAP_SIGBUS=1;
 *                   default USWAP_SIGBUS, and 0 with USWAP_RING)
 *   USWAP_RING      1 (NTB only): as uswap -ring; the donor needs -ring too
 *   USWAP_CPU       as uswap -cpu (default 2): the main thread runs there,
 *                   the evictor on CPU - 1 and the handler on CPU + 1
 *   USWAP_APP_CPUS  "rest": after start-up, run on every online CPU except
 *                   the evictor's (if USWAP_RESERVE is not 0) and the
 *                   handler's (if USWAP_SIGBUS=0). Default: stay on
 *                   USWAP_CPU
 *   USWAP_MIN       smallest malloc, in bytes, taken from the region
 *                   (default 1 MiB)
 *   USWAP_MMAP_MIN  smallest anonymous mmap taken from the region
 *                   (default 64 KiB)
 *   USWAP_THREADS   threads that may make system calls on region buffers at
 *                   once (default 1)
 *   USWAP_IO_CHUNK  pages of a buffer one system call may cover (default 64)
 *   USWAP_STATS     directory for uswap-PID.prom, a node_exporter textfile
 *                   collector file (see prom.c), removed at exit
 *   USWAP_STATS_SEC seconds between writes (default 10)
 *
 * Allocations of at least USWAP_MIN bytes get page-aligned blocks from the
 * region; everything else, and everything before the constructor finishes,
 * goes to glibc. Region pages start as zero pages (zero_start), so calloc
 * needs no clearing.
 *
 * A fault inside a system call returns EFAULT instead of being served, so
 * the library also interposes mmap, munmap, madvise, mremap and mprotect
 * (so jemalloc-style mmap users land in the region) and the calls that take
 * buffers: read, write, send, recv and variants, fread, fwrite, epoll_wait.
 * See "System calls" below and pin.c. Other calls on region memory are not
 * guarded.
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <limits.h>
#include <signal.h>
#include <sched.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/epoll.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <sys/uio.h>
#include <unistd.h>

#ifndef NO_SISCI
#include "fabric.h"
#endif
#include "swap.h"

#define EXPORT __attribute__((visibility("default")))

/* glibc's own entry points, which skip the interposed ones. */
extern void *__libc_malloc(size_t);
extern void *__libc_calloc(size_t, size_t);
extern void *__libc_realloc(void *, size_t);
extern void __libc_free(void *);
extern void *__libc_memalign(size_t, size_t);
extern void *__libc_valloc(size_t);
extern void *__libc_pvalloc(size_t);

static int active;
static size_t min_size = 1 << 20;
static size_t (*libc_usable_size)(void *);
/*
 * Block sizes live outside the region, indexed by first page. The bump
 * pointer never goes back, so free() only forgets a block.
 */
static size_t *blk;
static uint64_t next_page, live, peak;

static int in_region(const void *p)
{
	return region && (uintptr_t)p - (uintptr_t)region < (size_t)PAGE * npages;
}

static void *region_try(size_t size)
{
	uint64_t pages = ((uint64_t)size + PAGE - 1) / PAGE, first, l, pk;

	if (size > (size_t)PAGE * npages)
		return NULL;
	first = __atomic_load_n(&next_page, __ATOMIC_RELAXED);
	do {
		if (first + pages > npages)
			return NULL;
	} while (!__atomic_compare_exchange_n(&next_page, &first, first + pages, 1,
					      __ATOMIC_RELAXED, __ATOMIC_RELAXED));
	blk[first] = size;
	l = __atomic_add_fetch(&live, size, __ATOMIC_RELAXED);
	pk = __atomic_load_n(&peak, __ATOMIC_RELAXED);
	while (l > pk && !__atomic_compare_exchange_n(&peak, &pk, l, 0, __ATOMIC_RELAXED, __ATOMIC_RELAXED))
		;
	return region + (size_t)PAGE * first;
}

static void *region_alloc(size_t size)
{
	void *q = region_try(size);

	if (!q)
		errx(1, "out of region space: %zu bytes requested, %llu bytes left (USWAP_PAGES=%u)",
		     size, (unsigned long long)(npages - next_page) * PAGE, npages);
	return q;
}

static size_t *block_of(const void *p)
{
	return &blk[((uintptr_t)p - (uintptr_t)region) / PAGE];
}

EXPORT void *malloc(size_t n)
{
	return active && n >= min_size ? region_alloc(n) : __libc_malloc(n);
}

EXPORT void *calloc(size_t a, size_t b)
{
	size_t n;

	if (!active || __builtin_mul_overflow(a, b, &n) || n < min_size)
		return __libc_calloc(a, b);
	return region_alloc(n); /* never reused, so still zero */
}

EXPORT void free(void *p)
{
	size_t *b;

	if (!in_region(p)) {
		__libc_free(p);
		return;
	}
	b = block_of(p);
	if (*b) {
		__atomic_sub_fetch(&live, *b, __ATOMIC_RELAXED);
		*b = 0;
	}
}

EXPORT void *realloc(void *p, size_t n)
{
	void *q;
	size_t old;

	if (!in_region(p))
		return __libc_realloc(p, n);
	old = *block_of(p);
	if (!n) {
		free(p);
		return NULL;
	}
	if (n <= old) {
		return p;
	}
	q = region_alloc(n);
	memcpy(q, p, old);
	free(p);
	return q;
}

EXPORT size_t malloc_usable_size(void *p)
{
	if (in_region(p))
		return *block_of(p);
	return libc_usable_size ? libc_usable_size(p) : 0;
}

/* Alignments above a page, and everything small, are glibc's. */
EXPORT int posix_memalign(void **out, size_t align, size_t n)
{
	if (align % sizeof(void *) || (align & (align - 1)) || !align)
		return EINVAL;
	if (active && n >= min_size && align <= PAGE) {
		*out = region_alloc(n);
		return 0;
	}
	*out = __libc_memalign(align, n);
	return *out ? 0 : ENOMEM;
}

EXPORT void *memalign(size_t align, size_t n)
{
	return active && n >= min_size && align <= PAGE && !(align & (align - 1)) ?
		       region_alloc(n) : __libc_memalign(align, n);
}

EXPORT void *aligned_alloc(size_t align, size_t n)
{
	return memalign(align, n);
}

EXPORT void *valloc(size_t n)
{
	return active && n >= min_size ? region_alloc(n) : __libc_valloc(n);
}

EXPORT void *pvalloc(size_t n)
{
	return active && n >= min_size ? region_alloc(n) : __libc_pvalloc(n);
}

/* ---- mmap and friends ---- */

static size_t mmap_min = 64 << 10;

/* [p, p+n) intersects the region; never while inactive. */
static int overlaps(const void *p, size_t n)
{
	uintptr_t a = (uintptr_t)p, r = (uintptr_t)region, e = r + (size_t)PAGE * npages;

	return active && n && a < e && (a >= r || r - a < n);
}

static int inside(const void *p, size_t n)
{
	uintptr_t a = (uintptr_t)p, r = (uintptr_t)region, e = r + (size_t)PAGE * npages;

	return a >= r && a <= e && n <= e - a;
}

static void unsupported(const char *what, int err_no)
{
	dprintf(2, "uswap: %s on region memory is not supported\n", what);
	errno = err_no;
}

/* syscall() is not interposed, so these reach the kernel. */
static void *raw_mmap(void *a, size_t n, int prot, int fl, int fd, off_t off)
{
	long r = syscall(SYS_mmap, a, n, prot, fl, fd, off);

	return r == -1 ? MAP_FAILED : (void *)r;
}

/*
 * A private anonymous read-write mapping with no address hint and at least
 * USWAP_MMAP_MIN bytes comes from the region. Smaller ones (stacks, small
 * buffers) churn too much for never-reused region space. SISCI maps device
 * files and the library's own mappings happen while inactive, so neither is
 * captured.
 */
EXPORT void *mmap(void *a, size_t n, int prot, int fl, int fd, off_t off)
{
	if (active) {
		if ((fl & MAP_FIXED) && overlaps(a, n)) {
			unsupported("mmap(MAP_FIXED)", ENOTSUP);
			return MAP_FAILED;
		}
		if (!a && n && n >= mmap_min && prot == (PROT_READ | PROT_WRITE) &&
		    (fl & ~MAP_NORESERVE) == (MAP_PRIVATE | MAP_ANONYMOUS)) {
			void *p = region_try(n);

			if (!p) {
				dprintf(2, "uswap: out of region space: mmap of %zu bytes (USWAP_PAGES=%u)\n", n, npages);
				errno = ENOMEM;
			}
			return p ? p : MAP_FAILED;
		}
	}
	return raw_mmap(a, n, prot, fl, fd, off);
}

EXPORT int munmap(void *a, size_t n)
{
	if (overlaps(a, n)) {
		if ((uintptr_t)a % PAGE) {
			errno = EINVAL;
			return -1;
		}
		if (!inside(a, n)) {
			unsupported("munmap across the region's end", ENOTSUP);
			return -1;
		}
		/* Region space is never reused: forget the range, keep the pages. */
		return 0;
	}
	return syscall(SYS_munmap, a, n);
}

/*
 * MADV_DONTNEED must leave the range zero (jemalloc relies on it), so memset
 * it from user mode. That faults in non-resident pages. MADV_FREE and the
 * pure hints are ignored; anything else fails.
 */
EXPORT int madvise(void *a, size_t n, int advice)
{
	if (!overlaps(a, n))
		return syscall(SYS_madvise, a, n, advice);
	if ((uintptr_t)a % PAGE) {
		errno = EINVAL;
		return -1;
	}
	n = (n + PAGE - 1) & ~(size_t)(PAGE - 1);
	if (!inside(a, n)) {
		errno = ENOMEM;
		return -1;
	}
	switch (advice) {
	case MADV_DONTNEED:
		memset(a, 0, n);
		return 0;
	case MADV_NORMAL: case MADV_RANDOM: case MADV_SEQUENTIAL: case MADV_WILLNEED:
	case MADV_FREE: case MADV_HUGEPAGE: case MADV_NOHUGEPAGE: case MADV_DONTDUMP: case MADV_DODUMP:
		return 0;
	default:
		dprintf(2, "uswap: madvise advice %d on region memory is not supported\n", advice);
		errno = ENOTSUP;
		return -1;
	}
}

/*
 * The region stays read-write: asking for that is a no-op, anything else
 * fails (a PROT_NONE page would also break UFFDIO_MOVE).
 */
EXPORT int mprotect(void *a, size_t n, int prot)
{
	if (!overlaps(a, n))
		return syscall(SYS_mprotect, a, n, prot);
	if (prot == (PROT_READ | PROT_WRITE) && inside(a, n))
		return 0;
	unsupported("mprotect to anything but read-write", ENOTSUP);
	return -1;
}

/*
 * The kernel cannot remap region memory (the uffd registration would not
 * follow). Shrinking keeps the address; growing with MREMAP_MAYMOVE copies
 * to a new block, and without it fails as if there were no room.
 */
EXPORT void *mremap(void *old, size_t os, size_t ns, int flags, ...)
{
	void *na = NULL;
	long r;
	void *q;
	va_list ap;

	va_start(ap, flags);
	if (flags & MREMAP_FIXED)
		na = va_arg(ap, void *);
	va_end(ap);
	if (!overlaps(old, os)) {
		r = syscall(SYS_mremap, old, os, ns, flags, na);
		return r == -1 ? MAP_FAILED : (void *)r;
	}
	if ((uintptr_t)old % PAGE || !ns) {
		errno = EINVAL;
		return MAP_FAILED;
	}
	if ((flags & ~MREMAP_MAYMOVE) || !inside(old, os)) {
		unsupported("mremap with MREMAP_FIXED or MREMAP_DONTUNMAP", ENOTSUP);
		return MAP_FAILED;
	}
	if (ns <= os)
		return old;
	if (!(flags & MREMAP_MAYMOVE)) {
		errno = ENOMEM;
		return MAP_FAILED;
	}
	q = region_try(ns);
	if (!q) {
		dprintf(2, "uswap: out of region space: mremap to %zu bytes (USWAP_PAGES=%u)\n", ns, npages);
		errno = ENOMEM;
		return MAP_FAILED;
	}
	memcpy(q, old, os);
	return q;
}

/* ---- System calls ---- */

/*
 * A call whose buffer intersects the region pins those pages (pin.c),
 * touches them, checks they are resident, makes the call and unpins.
 * A buffer over io_chunk pages goes in pieces: a read-like call returns a
 * short read, a write-like call loops. A datagram send cannot be split (each
 * piece would be a message), so it fails with EMSGSIZE. Vectored calls take
 * as many iovecs as fit in a chunk and PIN_RANGES ranges. An EFAULT that
 * still happens is counted and retried once; the count should stay 0.
 */
static unsigned io_chunk = 64;
static uint64_t guarded, efaults;

struct guard {
	struct page_range r[PIN_RANGES];
	unsigned n;
};

/*
 * Add the region part of [p, p+n) to g, cut to the *left pages that remain
 * (and reduce it). Returns how many of the n bytes that covers.
 */
static size_t take(struct guard *g, const void *p, size_t n, unsigned *left)
{
	uintptr_t a = (uintptr_t)p, r = (uintptr_t)region, e = r + (size_t)PAGE * npages, lo, hi;
	size_t room;

	if (!overlaps(p, n))
		return n;
	lo = a > r ? a : r;
	hi = n > e - a ? e : a + n; /* a < e, as it overlaps */
	room = *left ? (size_t)*left * PAGE - (lo - r) % PAGE : 0;
	if (hi - lo > room) {
		hi = lo + room;
		n = hi - a;
	}
	if (hi > lo) {
		g->r[g->n].first = (lo - r) / PAGE;
		g->r[g->n].end = (hi - r + PAGE - 1) / PAGE;
		*left -= g->r[g->n].end - g->r[g->n].first;
		g->n++;
	}
	return n;
}

/* Touch every pinned page: a read, or an add of 0 if the kernel will write. */
static void touch(const struct guard *g, int kernel_writes)
{
	for (unsigned i = 0; i < g->n; i++)
		for (uint32_t pg = g->r[i].first; pg < g->r[i].end; pg++) {
			uint8_t *a = page_addr(pg);

			if (kernel_writes)
				__atomic_fetch_add(a, 0, __ATOMIC_RELAXED);
			else
				(void)*(volatile uint8_t *)a;
		}
}

static void guard_enter(const struct guard *g, int kernel_writes)
{
	swap_pin(g->r, g->n);
	for (unsigned tries = 0;; tries++) {
		touch(g, kernel_writes);
		if (swap_resident(g->r, g->n))
			return;
		if (tries == 1000000)
			errx(1, "cannot make a system call's buffer resident (USWAP_RESIDENT too small?)");
	}
}

/* r = call, guarded: EFAULT is counted and retried once. */
#define GUARDED(g, kernel_writes, r, call)                                              \
	do {                                                                            \
		for (int try_ = 0;; try_++) {                                           \
			int e_;                                                         \
                                                                                        \
			guard_enter(g, kernel_writes);                                  \
			r = (call);                                                     \
			e_ = errno;                                                     \
			swap_unpin();                                                   \
			if (r < 0 && e_ == EFAULT && !try_) {                           \
				__atomic_fetch_add(&efaults, 1, __ATOMIC_RELAXED);      \
				continue;                                               \
			}                                                               \
			errno = e_;                                                     \
			break;                                                          \
		}                                                                       \
	} while (0)

enum { RD, WR, PRD, PWR, RECV, SEND, RDV, WRV, RECVMSG, SENDMSG };

static int write_like(int op)
{
	return op == WR || op == PWR || op == SEND || op == WRV || op == SENDMSG;
}

static int chunkable(int fd)
{
	int type;
	socklen_t l = sizeof(type);

	return getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &l) || type == SOCK_STREAM;
}

struct io {
	int op, fd, flags;
	off_t off;
	const struct sockaddr *to;
	socklen_t tolen;
	struct sockaddr *from;
	socklen_t *fromlen;
};

static ssize_t call1(const struct io *c, void *p, size_t n, size_t done)
{
	switch (c->op) {
	case RD:
		return syscall(SYS_read, c->fd, p, n);
	case WR:
		return syscall(SYS_write, c->fd, p, n);
	case PRD:
		return syscall(SYS_pread64, c->fd, p, n, c->off + done);
	case PWR:
		return syscall(SYS_pwrite64, c->fd, p, n, c->off + done);
	case RECV:
		return syscall(SYS_recvfrom, c->fd, p, n, c->flags, c->from, c->fromlen);
	default:
		return syscall(SYS_sendto, c->fd, p, n, c->flags, c->to, c->tolen);
	}
}

static ssize_t io_buf(const struct io *c, void *p, size_t n)
{
	int wr = write_like(c->op);
	size_t done = 0;

	if (!overlaps(p, n))
		return call1(c, p, n, 0);
	__atomic_fetch_add(&guarded, 1, __ATOMIC_RELAXED);
	while (done < n) {
		struct guard g = { .n = 0 };
		unsigned left = io_chunk;
		size_t m = take(&g, (char *)p + done, n - done, &left);
		ssize_t r;

		if (m < n - done && wr && !chunkable(c->fd)) {
			errno = EMSGSIZE;
			return done ? (ssize_t)done : -1;
		}
		GUARDED(&g, !wr, r, call1(c, (char *)p + done, m, done));
		if (r < 0)
			return done ? (ssize_t)done : -1;
		done += r;
		if (!wr || (size_t)r < m)
			break;
	}
	return done;
}

/* One call, with iov in place of m's array; recvmsg outputs go back to m. */
static ssize_t vcall(const struct io *c, struct msghdr *m, const struct iovec *iov, int cnt)
{
	struct msghdr mm;
	ssize_t r;

	switch (c->op) {
	case RDV:
		return syscall(SYS_readv, c->fd, iov, cnt);
	case WRV:
		return syscall(SYS_writev, c->fd, iov, cnt);
	}
	mm = *m;
	mm.msg_iov = (struct iovec *)iov;
	mm.msg_iovlen = cnt;
	r = syscall(c->op == RECVMSG ? SYS_recvmsg : SYS_sendmsg, c->fd, &mm, c->flags);
	if (c->op == RECVMSG) {
		m->msg_flags = mm.msg_flags;
		m->msg_namelen = mm.msg_namelen;
		m->msg_controllen = mm.msg_controllen;
	}
	return r;
}

/* io_buf for the vectored calls; m is the msghdr for recvmsg, sendmsg. */
static ssize_t io_vec(const struct io *c, struct msghdr *m, const struct iovec *iov, int cnt)
{
	int wr = write_like(c->op), hit = 0, j = 0;
	size_t jo = 0, done = 0;
	struct iovec tmp[IOV_MAX];

	for (int k = 0; k < cnt && cnt <= IOV_MAX; k++)
		hit |= overlaps(iov[k].iov_base, iov[k].iov_len);
	if (!hit)
		return vcall(c, m, iov, cnt);
	__atomic_fetch_add(&guarded, 1, __ATOMIC_RELAXED);
	do {
		struct guard g = { .n = 0 };
		unsigned left = io_chunk;
		int nt = 0;
		size_t total = 0;
		ssize_t r;

		while (j < cnt && nt < IOV_MAX) {
			char *b = (char *)iov[j].iov_base + jo;
			size_t len = iov[j].iov_len - jo, k;

			if (!len) {
				j++, jo = 0;
				continue;
			}
			if (overlaps(b, len) && g.n == PIN_RANGES)
				break;
			k = take(&g, b, len, &left);
			if (k) {
				tmp[nt].iov_base = b;
				tmp[nt++].iov_len = k;
				total += k;
			}
			if (k < len) {
				jo += k;
				break;
			}
			j++, jo = 0;
		}
		if (j < cnt && wr && !chunkable(c->fd)) {
			errno = EMSGSIZE;
			return done ? (ssize_t)done : -1;
		}
		GUARDED(&g, !wr, r, vcall(c, m, tmp, nt));
		if (r < 0)
			return done ? (ssize_t)done : -1;
		done += r;
		if (!wr || (size_t)r < total)
			break;
	} while (j < cnt);
	return done;
}

EXPORT ssize_t read(int fd, void *p, size_t n)
{
	return io_buf(&(struct io){ .op = RD, .fd = fd }, p, n);
}

EXPORT ssize_t write(int fd, const void *p, size_t n)
{
	return io_buf(&(struct io){ .op = WR, .fd = fd }, (void *)p, n);
}

EXPORT ssize_t pread(int fd, void *p, size_t n, off_t off)
{
	return io_buf(&(struct io){ .op = PRD, .fd = fd, .off = off }, p, n);
}

EXPORT ssize_t pwrite(int fd, const void *p, size_t n, off_t off)
{
	return io_buf(&(struct io){ .op = PWR, .fd = fd, .off = off }, (void *)p, n);
}

EXPORT ssize_t pread64(int fd, void *p, size_t n, off_t off)
{
	return pread(fd, p, n, off);
}

EXPORT ssize_t pwrite64(int fd, const void *p, size_t n, off_t off)
{
	return pwrite(fd, p, n, off);
}

EXPORT ssize_t recvfrom(int fd, void *p, size_t n, int flags, struct sockaddr *from, socklen_t *fromlen)
{
	return io_buf(&(struct io){ .op = RECV, .fd = fd, .flags = flags, .from = from, .fromlen = fromlen }, p, n);
}

EXPORT ssize_t recv(int fd, void *p, size_t n, int flags)
{
	return recvfrom(fd, p, n, flags, NULL, NULL);
}

EXPORT ssize_t sendto(int fd, const void *p, size_t n, int flags, const struct sockaddr *to, socklen_t tolen)
{
	return io_buf(&(struct io){ .op = SEND, .fd = fd, .flags = flags, .to = to, .tolen = tolen }, (void *)p, n);
}

EXPORT ssize_t send(int fd, const void *p, size_t n, int flags)
{
	return sendto(fd, p, n, flags, NULL, 0);
}

EXPORT ssize_t readv(int fd, const struct iovec *iov, int cnt)
{
	return io_vec(&(struct io){ .op = RDV, .fd = fd }, NULL, iov, cnt);
}

EXPORT ssize_t writev(int fd, const struct iovec *iov, int cnt)
{
	return io_vec(&(struct io){ .op = WRV, .fd = fd }, NULL, iov, cnt);
}

EXPORT ssize_t recvmsg(int fd, struct msghdr *m, int flags)
{
	return io_vec(&(struct io){ .op = RECVMSG, .fd = fd, .flags = flags }, m, m->msg_iov, m->msg_iovlen);
}

EXPORT ssize_t sendmsg(int fd, const struct msghdr *m, int flags)
{
	return io_vec(&(struct io){ .op = SENDMSG, .fd = fd, .flags = flags }, (struct msghdr *)m, m->msg_iov, m->msg_iovlen);
}

/* The kernel fills ev, which may be in the region (Redis does this). */
EXPORT int epoll_wait(int ep, struct epoll_event *ev, int max, int timeout)
{
	struct guard g = { .n = 0 };
	unsigned left = io_chunk;
	long r;

	if (max <= 0 || !overlaps(ev, (size_t)max * sizeof(*ev)))
		return syscall(SYS_epoll_pwait, ep, ev, max, timeout, NULL, 0);
	__atomic_fetch_add(&guarded, 1, __ATOMIC_RELAXED);
	max = take(&g, ev, (size_t)max * sizeof(*ev), &left) / sizeof(*ev);
	GUARDED(&g, 1, r, syscall(SYS_epoll_pwait, ep, ev, max, timeout, NULL, 0));
	return r;
}

/*
 * glibc's stdio moves large requests straight to or from the caller's buffer
 * with an internal read/write that cannot be interposed, so fread and fwrite
 * go in pinned pieces of at most io_chunk pages. Other stdio calls on large
 * buffers (fputs, fgets, ...) are not guarded.
 */
static size_t (*real_fread)(void *, size_t, size_t, FILE *);
static size_t (*real_fwrite)(const void *, size_t, size_t, FILE *);

static void stdio_resolve(void)
{
	if (!real_fread)
		real_fread = dlsym(RTLD_NEXT, "fread");
	if (!real_fwrite)
		real_fwrite = dlsym(RTLD_NEXT, "fwrite");
}

static size_t stdio_io(int wr, void *p, size_t n, FILE *f)
{
	size_t done = 0;

	__atomic_fetch_add(&guarded, 1, __ATOMIC_RELAXED);
	while (done < n) {
		struct guard g = { .n = 0 };
		unsigned left = io_chunk;
		size_t m = take(&g, (char *)p + done, n - done, &left), r;

		guard_enter(&g, !wr);
		errno = 0;
		r = wr ? real_fwrite((char *)p + done, 1, m, f) : real_fread((char *)p + done, 1, m, f);
		if (r < m && errno == EFAULT)
			__atomic_fetch_add(&efaults, 1, __ATOMIC_RELAXED);
		swap_unpin();
		done += r;
		if (r < m)
			break;
	}
	return done;
}

EXPORT size_t fread(void *p, size_t sz, size_t nm, FILE *f)
{
	size_t n;

	stdio_resolve();
	if (__builtin_mul_overflow(sz, nm, &n) || !overlaps(p, n))
		return real_fread(p, sz, nm, f);
	return stdio_io(0, p, n, f) / sz; /* as glibc: partial last item consumed */
}

EXPORT size_t fwrite(const void *p, size_t sz, size_t nm, FILE *f)
{
	size_t n;

	stdio_resolve();
	if (__builtin_mul_overflow(sz, nm, &n) || !overlaps(p, n))
		return real_fwrite(p, sz, nm, f);
	return stdio_io(1, (void *)p, n, f) / sz;
}

/*
 * With USWAP_SIGBUS=1 our SIGBUS handler serves region faults, so a program's
 * own (Redis's crash handler) is accepted and dropped rather than installed.
 */
EXPORT int sigaction(int sig, const struct sigaction *act, struct sigaction *old)
{
	static int (*real)(int, const struct sigaction *, struct sigaction *);

	if (!real)
		real = dlsym(RTLD_NEXT, "sigaction");
	if (active && sigbus && sig == SIGBUS && act) {
		if (old)
			real(sig, NULL, old);
		return 0;
	}
	return real(sig, act, old);
}

static unsigned env_uint(const char *name, unsigned dflt)
{
	const char *s = getenv(name);

	return s ? parse_uint(name, s) : dflt;
}

__attribute__((constructor)) static void uswap_init(void)
{
	const char *node;
	unsigned cpu, forward, ncpu = sysconf(_SC_NPROCESSORS_ONLN), threads;
	const char *s;

	node = getenv("USWAP_NODE");
	if (getenv("USWAP_RDMA")) {
		if (node || getenv("USWAP_DONOR"))
			errx(1, "set one of USWAP_NODE, USWAP_DONOR and USWAP_RDMA");
#ifndef HAVE_RDMA
		errx(1, "built without RDMA; use USWAP_DONOR");
#else
		node = getenv("USWAP_RDMA");
		tr = &rdma;
#endif
	} else if (getenv("USWAP_DONOR")) {
		if (node)
			errx(1, "set USWAP_NODE or USWAP_DONOR, not both");
		node = getenv("USWAP_DONOR");
		tr = &tcp;
	} else if (node) {
#ifdef NO_SISCI
		errx(1, "built without SISCI; use USWAP_DONOR");
#else
		tr = &ntb;
#endif
	}
	if (!node)
		return;
	npages = env_uint("USWAP_PAGES", 16384);
	ahead = env_uint("USWAP_AHEAD", 1);
	cpu = env_uint("USWAP_CPU", 2);
	min_size = env_uint("USWAP_MIN", 1 << 20);
	mmap_min = env_uint("USWAP_MMAP_MIN", 64 << 10);
	io_chunk = env_uint("USWAP_IO_CHUNK", 64);
	threads = env_uint("USWAP_THREADS", 1);
	lost_ms = env_uint("USWAP_LOST_MS", LOST_MS);
	if (npages < MAX_BATCH)
		errx(1, "USWAP_PAGES must be at least %d", MAX_BATCH);
	if (!ahead || ahead > MAX_BATCH)
		errx(1, "USWAP_AHEAD must be 1 to %d", MAX_BATCH);
	max_resident = env_uint("USWAP_RESIDENT", npages / 4);
	reserve = env_uint("USWAP_RESERVE", ahead > 8 ? 2 * ahead : 16);
	if (max_resident < ahead || max_resident > npages)
		errx(1, "USWAP_RESIDENT must be %u to %u", ahead, npages);
	if ((s = getenv("USWAP_FETCH"))) {
		if (strcmp(s, "push") && strcmp(s, "dma"))
			errx(1, "USWAP_FETCH takes push or dma");
		fetch_dma = !strcmp(s, "dma");
	}
	if ((s = getenv("USWAP_POLICY"))) {
		if (strcmp(s, "fifo") && strcmp(s, "ghost"))
			errx(1, "USWAP_POLICY takes fifo or ghost");
		ghost = !strcmp(s, "ghost");
	}
	sigbus = env_uint("USWAP_SIGBUS", 1);
	if (sigbus > 1)
		errx(1, "USWAP_SIGBUS takes 0 or 1");
	if (mmap_min < PAGE)
		errx(1, "USWAP_MMAP_MIN must be at least %d", PAGE);
	if (!io_chunk || !threads)
		errx(1, "USWAP_IO_CHUNK and USWAP_THREADS must be at least 1");
	pin_pages = io_chunk;
	/* Every faulting thread fetches with sigbus; a handler thread alone. */
	fetch_slots = sigbus ? env_uint("USWAP_FETCH_SLOTS", ncpu < FETCH_SLOTS_MAX ? ncpu : FETCH_SLOTS_MAX) : 1;
	swap_check(threads);
	ring_mode = env_uint("USWAP_RING", 0);
	if (ring_mode > 1 || (ring_mode && (strcmp(tr->name, "ntb") || fetch_dma)))
		errx(1, "USWAP_RING takes 0 or 1, and needs USWAP_NODE and USWAP_FETCH=push");
	forward = env_uint("USWAP_FORWARD", sigbus && !ring_mode);
	if (forward > 1 || (forward && !sigbus))
		errx(1, "USWAP_FORWARD takes 0 or 1, and needs USWAP_SIGBUS=1");
	if (forward && ring_mode)
		errx(1, "USWAP_FORWARD and USWAP_RING cannot be combined");
	if (cpu >= ncpu)
		errx(1, "USWAP_CPU must be below %u", ncpu);
	if (reserve && cpu < 1)
		errx(1, "the evictor runs on CPU USWAP_CPU minus 1; use USWAP_CPU 1 or more, or USWAP_RESERVE 0");
	if (!sigbus && cpu + 1 >= ncpu)
		errx(1, "the handler runs on CPU USWAP_CPU plus 1, which does not exist; use a lower USWAP_CPU or USWAP_SIGBUS 1");

	libc_usable_size = dlsym(RTLD_NEXT, "malloc_usable_size");
	blk = mmap(NULL, sizeof(*blk) * npages, PROT_READ | PROT_WRITE,
		   MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
	region = mmap(NULL, (size_t)PAGE * npages, PROT_READ | PROT_WRITE,
		      MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
	if (blk == MAP_FAILED || region == MAP_FAILED)
		err(1, "mmap");
	madvise(region, (size_t)PAGE * npages, MADV_NOHUGEPAGE);
	zero_start = 1;
	pin(cpu);
	if ((s = getenv("USWAP_PLUGIN"))) {
		/* Colon-separated; before the open, since one may wrap the transport. */
		char *list = strdup(s), *save, *p;

		for (p = strtok_r(list, ":", &save); p; p = strtok_r(NULL, ":", &save))
			swap_plugin(p);
		free(list);
	}
	/* A forked child shares the backup file's descriptor and would corrupt the copy; preload has no fork handling. */
	if ((s = getenv("USWAP_BACKUP"))) {
		if (forward && getenv("USWAP_FORWARD"))
			warnx("USWAP_BACKUP: write forwarding is off");
		swap_backup(s); /* after the plugins: outermost */
	}
	tr_conn = tr->open(node, npages);
	swap_forward(forward);
	swap_start(cpu + 1, cpu - 1);
	if ((s = getenv("USWAP_APP_CPUS"))) {
		cpu_set_t set;
		unsigned c;

		if (strcmp(s, "rest"))
			errx(1, "USWAP_APP_CPUS takes rest");
		CPU_ZERO(&set);
		for (c = 0; c < ncpu; c++)
			if (!(reserve && c + 1 == cpu) && !(!sigbus && c == cpu + 1))
				CPU_SET(c, &set);
		if (sched_setaffinity(0, sizeof(set), &set))
			err(1, "sched_setaffinity");
	}
	/* Children must not open the fabric again. */
	unsetenv("LD_PRELOAD");
	/* Before active: the thread's start-up allocations go to glibc. */
	if ((s = getenv("USWAP_STATS")))
		prom_start(s, env_uint("USWAP_STATS_SEC", 10), tr->name);
	active = 1;
}

__attribute__((destructor(101))) static void uswap_fini(void)
{
	struct stats s;
	struct fwd_stats f;

	if (!active)
		return;
	active = 0;
	prom_stop();
	swap_stop();
	tr->close(tr_conn);
	/* Unmap so a later access is fatal, not a silent zero page. */
	munmap(region, (size_t)PAGE * npages);
	s = stats_now();
	f = fwd_stats_now();
	fprintf(stderr, "uswap: faults %llu fetched %llu zero-fills %llu victim-hits %llu inline-evicts %llu waits %llu region-MiB %.2f peak-live-MiB %.2f guarded-calls %llu efaults %llu pin-skips %llu forwarded %llu fb-notwrite %llu fb-decode %llu fb-addr %llu fb-state %llu fb-asleep %llu fb-limit %llu\n",
		(unsigned long long)s.faults, (unsigned long long)s.fetched,
		(unsigned long long)s.zero_fills, (unsigned long long)s.victim_hits,
		(unsigned long long)s.inline_evicts, (unsigned long long)s.waits,
		next_page * PAGE / 1048576.0, peak / 1048576.0,
		(unsigned long long)guarded, (unsigned long long)efaults, (unsigned long long)pin_skips,
		(unsigned long long)f.forwarded, (unsigned long long)f.fb_notwrite,
		(unsigned long long)f.fb_decode, (unsigned long long)f.fb_addr,
		(unsigned long long)f.fb_state, (unsigned long long)f.fb_asleep,
		(unsigned long long)f.fb_limit);
}
