// SPDX-License-Identifier: Apache-2.0
/*
 * uffdbench: what a page fault costs with each way of catching it, with
 * no remote fetch involved.
 *
 * usage: uffdbench [-n PAGES] [-w WARMUP] [-r RUNS] [-cpu CPU]
 *                  [-hcpu CPU] [-v]
 *
 * Each case takes one write fault on every page of a newly mapped
 * anonymous 4 KiB-page region (MADV_NOHUGEPAGE), in random order, from a
 * thread pinned to -cpu. The first -w faults of each run are discarded.
 * Every case of every run executes in its own fork()ed child, so no
 * VMA fragmentation, mm_cpumask bits, signal handlers or uffd of an earlier
 * case reach the next. Cases are interleaved across the -r runs; the table
 * shows the median over runs of each statistic, and var% is the spread of
 * the total's p50 over runs, (max - min) / median.
 *
 *   kernel-touch      the kernel allocates and zeroes the page, and
 *                     allocates the page table every 512th page
 *   kernel-repop      the same after MADV_POPULATE_WRITE + MADV_DONTNEED,
 *                     so the page tables already exist
 *   mprotect-segv     PROT_NONE; SIGSEGV handler mprotects the page back.
 *                     Each mprotect splits a VMA and merges with any
 *                     RW neighbour; one VMA per page is only the worst
 *                     case (-n + -w is capped by it), but the VMA tree
 *                     the later faults walk is larger than in the other
 *                     cases.
 *   uffd-thread-copy  userfaultfd handler thread (pinned to -hcpu),
 *                     UFFDIO_COPY from a local buffer
 *   uffd-sigbus-copy  UFFD_FEATURE_SIGBUS; the SIGBUS handler of the
 *                     faulting thread does UFFDIO_COPY
 *   uffd-sigbus-move  the same with UFFDIO_MOVE of a hot page from a
 *                     small ring of staging pages
 *
 * What matches swap.c: -sigbus mode uses UFFD_FEATURE_SIGBUS with
 * UFFD_USER_MODE_ONLY and O_NONBLOCK, resolves in the SIGBUS handler of the
 * faulting thread, and passes UFFDIO_COPY_MODE_DONTWAKE and
 * UFFDIO_MOVE_MODE_DONTWAKE, as the two sigbus cases here do. In swap.c
 * UFFDIO_MOVE moves a page between the region and a ring of staging slots
 * (move_page, unstage); a miss is filled with UFFDIO_COPY from a landing
 * buffer. The move case here times the MOVE that unstage() does, on a page
 * the CPU just wrote; the handler's lock, state tracking and fetch are not
 * here. The staging page is rewritten before each timed access, outside
 * the stamps, because UFFDIO_MOVE leaves the source unmapped.
 *
 * Time base: the TSC (rdtscp; lfence), calibrated against
 * CLOCK_MONOTONIC_RAW. One stamp pair costs the "tsc overhead" printed at
 * startup; it is inside every total and is not subtracted. The stamps of
 * uffd-thread-copy are taken on two CPUs, so their subtraction relies on
 * synchronized TSCs (constant_tsc and nonstop_tsc, clocksource tsc); the
 * program checks what it can and refuses a negative delta. t1 is taken
 * after the store instruction executes; rdtscp does not wait for the store
 * buffer to drain, so t1 excludes the store's RFO (the line was just
 * zeroed or copied by the kernel and is normally still in cache).
 *
 * Stages of the same-thread cases (mprotect-segv and the sigbus cases):
 * deliver is the stamp before the access to handler entry, resolve is
 * handler entry to the return of the ioctl or mprotect, resume is that to
 * the stamp after the access. They partition each total exactly by
 * construction (the same stamps bound them), so their MEANS add up to the
 * mean total; the table gives the stage means, and
 * percentiles for the total only (percentiles do not add). For
 * mprotect-segv, resume includes the anonymous fault the retried access
 * takes. For uffd-thread-copy the faulting thread is woken inside
 * UFFDIO_COPY and can finish before the handler's next stamp, so only
 * deliver (the wakeup of the handler thread plus the return of read()) and
 * the total are reported; resolve and resume are n/a.
 *
 * Every access is checked: the handler must have run exactly once, and its
 * stamps must lie in order inside the total. The kernel cases must show at
 * least one minor fault per page. With -v, AnonHugePages in
 * /proc/self/smaps_rollup must be 0.
 *
 * For cleaner handler numbers, avoid idle-exit latency on the handler CPU:
 * boot with idle=poll, or hold /dev/cpu_dma_latency open with the value 0
 * while running. The startup lines show the cpuidle state and whether the
 * two CPUs are SMT siblings (refused). The deliver time of
 * uffd-thread-copy can be bimodal: the handler thread may or may not be
 * blocked in read() when the fault arrives, and the stamps assume
 * synchronized TSCs. Needs x86-64 and Linux 6.8 for the move case.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <inttypes.h>
#include <linux/userfaultfd.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "transport.h"

#ifndef __x86_64__
#error "uffdbench times with the x86 TSC"
#endif

#ifndef UFFD_USER_MODE_ONLY
#define UFFD_USER_MODE_ONLY 1
#endif

#ifndef MADV_POPULATE_WRITE
#define MADV_POPULATE_WRITE 23
#endif

#ifdef UFFD_FEATURE_MOVE
#define HAVE_MOVE 1
#endif

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define FILL 0xa5 /* what the copy and move cases install */

enum {
	RING = 4,		/* staging pages of the move case */
	MAX_RUNS = 1024,
	MAX_PAGES = 1 << 24,	/* -n and -w */
};

/* Columns of struct stats. */
enum {
	S_P50, S_P90, S_P99, S_MEAN, S_DLV, S_RSV, S_RSM, S_WALL,
	NSTAT
};

/* Which stages a case reports. */
enum stages { ST_NONE, ST_ALL, ST_DELIVER };

static inline uint64_t tsc(void)
{
	uint32_t lo, hi, aux;

	asm volatile("rdtscp; lfence"
		     : "=a"(lo), "=d"(hi), "=c"(aux) : : "memory");
	return (uint64_t)hi << 32 | lo;
}

static uint64_t raw_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
	return (uint64_t)ts.tv_sec * NSEC_PER_SEC + (uint64_t)ts.tv_nsec;
}

static double tsc_ghz;

/*
 * Fault state shared with the handlers. The stamps are volatile uint64_t:
 * an aligned 64-bit load or store is a single access on x86-64, and
 * volatile keeps the compiler from caching or dropping them. Across
 * threads, the handler thread publishes them with the release store to
 * g_seq and the faulting thread reads them after an acquire load of g_seq.
 * x86-64 does not reorder stores with stores or loads with loads, so that
 * is sufficient (a weaker architecture would need the stamps themselves to
 * be atomics). In the same-thread cases a signal handler and the code it
 * interrupts need only the compiler ordering volatile gives.
 */
enum mode { SEGV, COPY, MOVE };
static volatile uint64_t g_entry, g_done, g_faults, g_retries;
static uint64_t g_seq;
static volatile int g_ready;
static enum mode g_mode;
static int g_uffd, g_verbose;
static uintptr_t g_lo, g_hi;
static uint64_t g_copy_mode;
static uint8_t *g_src;		/* COPY source */
#ifdef HAVE_MOVE
static uint64_t g_move_mode;
static uint8_t *g_stage;	/* MOVE sources, RING hot pages */
static size_t g_slot;		/* the slot the next MOVE takes */
#endif

struct run {
	const char *name;
	enum stages stages;
	uint8_t *base;
	size_t total;		/* faults, including warmup */
	size_t warm;
	const uint32_t *perm;
	void (*prep)(size_t i);	/* before each access, unstamped */
	int64_t *tot, *dlv, *rsv, *rsm;	/* cycles */
	uint64_t wall_ns;	/* measured part, whole loop, with prep */
	long minflt;
	char why[96];		/* why a case was skipped */
};

struct case_def {
	const char *name;
	enum stages stages;
	int moves;		/* report UFFDIO_MOVE retries */
	int (*run)(struct run *r); /* 0, or 1 if skipped */
};

struct stats {
	double v[NSTAT];
	long minflt;
	uint64_t retries;
	uint64_t outliers;	/* totals above 10x the p50 */
};

/* What a child sends its parent. */
struct result {
	int skipped;
	char why[96];
	struct stats s;
};

static int hcpu = -1, cpu = 2;

static void die(const char *msg)
{
	/* Async-signal-safe. */
	ssize_t n = write(2, msg, strlen(msg));

	(void)n;
	_exit(1);
}

static int resolve(uintptr_t a)
{
	switch (g_mode) {
	case SEGV:
		return mprotect((void *)a, PAGE, PROT_READ | PROT_WRITE);
	case COPY: {
		struct uffdio_copy c = {
			.dst = a,
			.src = (uintptr_t)g_src,
			.len = PAGE,
			.mode = g_copy_mode,
		};

		if (ioctl(g_uffd, UFFDIO_COPY, &c))
			return -1;
		return c.copy == PAGE ? 0 : -1;
	}
#ifdef HAVE_MOVE
	case MOVE: {
		struct uffdio_move m = {
			.dst = a,
			.src = (uintptr_t)g_stage + PAGE * g_slot,
			.len = PAGE,
			.mode = g_move_mode,
		};

		/* EAGAIN: the kernel could not lock the page just then. */
		while (ioctl(g_uffd, UFFDIO_MOVE, &m)) {
			if (errno != EAGAIN)
				return -1;
			g_retries++;
		}
		return m.move == PAGE ? 0 : -1;
	}
#endif
	default:
		return -1;
	}
}

/* SIGSEGV and SIGBUS handler of the faulting thread. */
static void fault_handler(int sig, siginfo_t *si, void *uc)
{
	uint64_t t = tsc();
	int saved_errno = errno;
	uintptr_t a = (uintptr_t)si->si_addr & ~(uintptr_t)(PAGE - 1);

	(void)sig;
	(void)uc;
	g_entry = t;
	if (a < g_lo || a >= g_hi || resolve(a))
		die("uffdbench: cannot resolve fault\n");
	g_done = tsc();
	g_faults++;
	errno = saved_errno;
}

static void *handler_thread(void *arg)
{
	const struct run *r = arg;

	pin(hcpu);
	warm_up();
	__atomic_store_n(&g_ready, 1, __ATOMIC_RELEASE);
	for (size_t i = 0; i < r->total; i++) {
		struct uffd_msg msg;
		ssize_t n = read(g_uffd, &msg, sizeof(msg));
		uint64_t t = tsc();

		if (n != sizeof(msg) || msg.event != UFFD_EVENT_PAGEFAULT)
			die("uffdbench: bad uffd message\n");
		g_entry = t;
		if (resolve(msg.arg.pagefault.address &
			    ~(uint64_t)(PAGE - 1)))
			die("uffdbench: UFFDIO_COPY failed\n");
		g_faults++;
		__atomic_store_n(&g_seq, i + 1, __ATOMIC_RELEASE);
	}
	return NULL;
}

/* Zeroed, 4 KiB pages only. */
static void *map_pages(size_t n, int prot)
{
	size_t len = n * PAGE;
	void *p = mmap(NULL, len, prot, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);

	if (p == MAP_FAILED)
		err(1, "mmap");
	/* A huge page would fault in 512 pages at once. EINVAL: no THP. */
	if (madvise(p, len, MADV_NOHUGEPAGE) && errno != EINVAL)
		err(1, "madvise(MADV_NOHUGEPAGE)");
	return p;
}

static void *alloc_bytes(size_t n)
{
	return map_pages((n + PAGE - 1) / PAGE, PROT_READ | PROT_WRITE);
}

static int read_str(const char *path, char *buf, size_t size)
{
	FILE *f = fopen(path, "r");
	size_t n;

	if (!f)
		return -1;
	n = fread(buf, 1, size - 1, f);
	fclose(f);
	while (n && (buf[n - 1] == '\n' || buf[n - 1] == ' '))
		n--;
	buf[n] = 0;
	return 0;
}

/* AnonHugePages of this process in kB, or -1. */
static long anon_huge_kb(void)
{
	char line[128];
	long kb = -1;
	FILE *f = fopen("/proc/self/smaps_rollup", "r");

	if (!f)
		return -1;
	while (fgets(line, sizeof(line), f)) {
		if (sscanf(line, "AnonHugePages: %ld kB", &kb) == 1)
			break;
	}
	fclose(f);
	return kb;
}

static void check_thp(const struct run *r, const char *when)
{
	long kb = g_verbose ? anon_huge_kb() : 0;

	if (kb > 0) {
		errx(1, "%s: %ld kB of AnonHugePages %s despite NOHUGEPAGE",
		     r->name, kb, when);
	}
}

/* The handler ran once and the stamps are in order, or abort. */
static void check_fault(const struct run *r, size_t i, uint64_t t0,
			uint64_t t1, uint64_t e, uint64_t d, uint64_t nf)
{
	if (nf != 1) {
		errx(1, "%s: access %zu ran the handler %" PRIu64 " times",
		     r->name, i, nf);
	}
	if (t1 <= t0)
		errx(1, "%s: access %zu: total <= 0", r->name, i);
	if (e < t0) {
		errx(1, "%s: access %zu: handler entry before the access "
		     "(TSCs not synchronized?)", r->name, i);
	}
	if (r->stages == ST_ALL && (d < e || t1 < d)) {
		errx(1, "%s: access %zu: stamps out of order", r->name, i);
	}
}

/* One timed write fault per page. */
static void touch_loop(struct run *r)
{
	struct rusage ru0, ru1;
	uint64_t w0 = 0, w1;

	getrusage(RUSAGE_SELF, &ru0);
	for (size_t i = 0; i < r->total; i++) {
		volatile uint8_t *p = r->base + (size_t)r->perm[i] * PAGE;
		uint64_t t0, t1, e, d, f0;

		if (r->prep) {
			r->prep(i);
			/* The staging memset must drain before t0. */
			__atomic_thread_fence(__ATOMIC_SEQ_CST);
		}
		/* No stale stamp from the previous fault can survive. */
		g_entry = 0;
		g_done = 0;
		f0 = g_faults;
		if (i == r->warm)
			w0 = raw_ns();
		t0 = tsc();
		*p = 1;
		t1 = tsc();
		if (r->stages == ST_DELIVER) {
			while (__atomic_load_n(&g_seq, __ATOMIC_ACQUIRE) !=
			       i + 1)
				sched_yield();
		}
		e = g_entry;
		d = g_done;
		if (r->stages != ST_NONE)
			check_fault(r, i, t0, t1, e, d, g_faults - f0);
		r->tot[i] = t1 - t0;
		r->dlv[i] = (int64_t)(e - t0);
		r->rsv[i] = r->stages == ST_ALL ? (int64_t)(d - e) : 0;
		r->rsm[i] = r->stages == ST_ALL ? (int64_t)(t1 - d) : 0;
	}
	w1 = raw_ns();
	getrusage(RUSAGE_SELF, &ru1);
	r->wall_ns = w1 - w0;
	r->minflt = ru1.ru_minflt - ru0.ru_minflt;
	check_thp(r, "after the loop");
}

/* Every page must hold what the case installed. */
static void check_pages(const struct run *r, uint8_t fill)
{
	for (size_t p = 0; p < r->total; p++) {
		const uint8_t *b = r->base + p * PAGE;

		if (b[0] != 1)
			errx(1, "page %zu was not written", p);
		for (size_t i = 1; i < PAGE; i++) {
			if (b[i] != fill) {
				errx(1, "page %zu byte %zu is %#x, not %#x",
				     p, i, b[i], fill);
			}
		}
	}
}

/* Every page of a kernel case takes one minor fault, and little else. */
static void check_minflt(const struct run *r)
{
	/* The slack covers faults outside the pages: stack, code, libc. */
	if (r->minflt < (long)r->total || r->minflt > (long)r->total + 256) {
		errx(1, "%s: %ld minor faults for %zu pages", r->name,
		     r->minflt, r->total);
	}
}

static int run_kernel(struct run *r)
{
	r->base = map_pages(r->total, PROT_READ | PROT_WRITE);
	touch_loop(r);
	check_minflt(r);
	check_pages(r, 0);
	munmap(r->base, r->total * PAGE);
	return 0;
}

static int run_repop(struct run *r)
{
	size_t len = r->total * PAGE;

	/* Populate only after NOHUGEPAGE, or THP=always installs 2 MiB
	 * pages and DONTNEED would free their page tables too. */
	r->base = map_pages(r->total, PROT_READ | PROT_WRITE);
	if (madvise(r->base, len, MADV_POPULATE_WRITE)) {
		snprintf(r->why, sizeof(r->why),
			 "MADV_POPULATE_WRITE: %s", strerror(errno));
		return 1;
	}
	check_thp(r, "after populate");
	if (madvise(r->base, len, MADV_DONTNEED))
		err(1, "madvise(MADV_DONTNEED)");
	touch_loop(r);
	check_minflt(r);
	check_pages(r, 0);
	munmap(r->base, len);
	return 0;
}

static void set_range(const struct run *r)
{
	g_lo = (uintptr_t)r->base;
	g_hi = g_lo + r->total * PAGE;
}

static void set_handler(int sig)
{
	struct sigaction sa = {
		.sa_sigaction = fault_handler,
		.sa_flags = SA_SIGINFO,
	};

	if (sigaction(sig, &sa, NULL))
		err(1, "sigaction");
}

static int run_segv(struct run *r)
{
	r->base = map_pages(r->total, PROT_NONE);
	g_mode = SEGV;
	set_range(r);
	set_handler(SIGSEGV);
	touch_loop(r);
	check_pages(r, 0);
	munmap(r->base, r->total * PAGE);
	return 0;
}

/*
 * Opens a uffd covering the region; the ioctls in need must be supported.
 * Returns 1 and sets r->why if the case cannot run.
 */
static int uffd_open(struct run *r, uint64_t features, int flags,
		     uint64_t need)
{
	struct uffdio_api api = { .api = UFFD_API, .features = features };
	struct uffdio_register reg;

	g_uffd = syscall(SYS_userfaultfd,
			 O_CLOEXEC | UFFD_USER_MODE_ONLY | flags);
	if (g_uffd < 0) {
		snprintf(r->why, sizeof(r->why), "userfaultfd: %s",
			 strerror(errno));
		return 1;
	}
	if (ioctl(g_uffd, UFFDIO_API, &api)) {
		snprintf(r->why, sizeof(r->why), "UFFDIO_API: %s",
			 strerror(errno));
		return 1;
	}
	reg = (struct uffdio_register){
		.range = { .start = (uintptr_t)r->base,
			   .len = r->total * PAGE },
		.mode = UFFDIO_REGISTER_MODE_MISSING,
	};
	if (ioctl(g_uffd, UFFDIO_REGISTER, &reg))
		err(1, "UFFDIO_REGISTER");
	if ((reg.ioctls & need) != need) {
		snprintf(r->why, sizeof(r->why),
			 "region lacks ioctls %#" PRIx64 " (has %#" PRIx64 ")",
			 need, (uint64_t)reg.ioctls);
		return 1;
	}
	set_range(r);
	return 0;
}

static int run_uffd_thread(struct run *r)
{
	pthread_t th;

	r->base = map_pages(r->total, PROT_READ | PROT_WRITE);
	if (uffd_open(r, 0, 0, 1ull << _UFFDIO_COPY))
		return 1;
	g_mode = COPY;
	g_copy_mode = 0;
	g_seq = 0;
	if (pthread_create(&th, NULL, handler_thread, r))
		errx(1, "pthread_create");
	/* The handler CPU warms up like this one; wait for it. */
	while (!__atomic_load_n(&g_ready, __ATOMIC_ACQUIRE))
		sched_yield();
	touch_loop(r);
	pthread_join(th, NULL);
	close(g_uffd);
	check_pages(r, FILL);
	munmap(r->base, r->total * PAGE);
	return 0;
}

#ifdef HAVE_MOVE
/* UFFDIO_MOVE leaves its source unmapped: write the next one first. */
static void prep_move(size_t i)
{
	g_slot = i % RING;
	memset(g_stage + PAGE * g_slot, FILL, PAGE);
}
#endif

static int run_sigbus(struct run *r, enum mode m)
{
	uint64_t f = UFFD_FEATURE_SIGBUS;
	uint64_t need = 1ull << _UFFDIO_COPY;

#ifdef HAVE_MOVE
	if (m == MOVE) {
		f |= UFFD_FEATURE_MOVE;
		need |= 1ull << _UFFDIO_MOVE;
	}
#else
	if (m == MOVE) {
		snprintf(r->why, sizeof(r->why), "headers lack UFFDIO_MOVE");
		return 1;
	}
#endif
	r->base = map_pages(r->total, PROT_READ | PROT_WRITE);
	if (uffd_open(r, f, O_NONBLOCK, need))
		return 1;
	g_mode = m;
	/* Nobody sleeps on the fault under UFFD_FEATURE_SIGBUS. */
	g_copy_mode = UFFDIO_COPY_MODE_DONTWAKE;
#ifdef HAVE_MOVE
	g_move_mode = UFFDIO_MOVE_MODE_DONTWAKE;
	if (m == MOVE) {
		g_stage = map_pages(RING, PROT_READ | PROT_WRITE);
		r->prep = prep_move;
	}
#endif
	set_handler(SIGBUS);
	touch_loop(r);
	close(g_uffd);
	check_pages(r, FILL);
	munmap(r->base, r->total * PAGE);
	return 0;
}

static int run_sigbus_copy(struct run *r)
{
	return run_sigbus(r, COPY);
}

/* UFFDIO_MOVE needs Linux 6.8; the probe is the UFFDIO_API call. */
static int run_sigbus_move(struct run *r)
{
	return run_sigbus(r, MOVE);
}

static const struct case_def cases[] = {
	{ "kernel-touch",     ST_NONE,    0, run_kernel },
	{ "kernel-repop",     ST_NONE,    0, run_repop },
	{ "mprotect-segv",    ST_ALL,     0, run_segv },
	{ "uffd-thread-copy", ST_DELIVER, 0, run_uffd_thread },
	{ "uffd-sigbus-copy", ST_ALL,     0, run_sigbus_copy },
	{ "uffd-sigbus-move", ST_ALL,     1, run_sigbus_move },
};

static int cmp_i64(const void *a, const void *b)
{
	int64_t x = *(const int64_t *)a, y = *(const int64_t *)b;

	return (x > y) - (x < y);
}

static int cmp_dbl(const void *a, const void *b)
{
	double x = *(const double *)a, y = *(const double *)b;

	return (x > y) - (x < y);
}

static double ns(double cycles)
{
	return cycles / tsc_ghz;
}

/* The q quantile of sorted v, in ns, interpolated: q = 0.5 is the median. */
static double quant(const int64_t *v, size_t n, double q)
{
	double pos = q * (double)(n - 1);
	size_t lo = (size_t)pos;
	size_t hi = lo + 1 < n ? lo + 1 : lo;

	return ns(v[lo] + (pos - (double)lo) * (double)(v[hi] - v[lo]));
}

static double mean_of(const int64_t *v, size_t n)
{
	double sum = 0;

	for (size_t i = 0; i < n; i++)
		sum += (double)v[i];
	return ns(sum / (double)n);
}

static void summarize(struct run *r, struct stats *s)
{
	size_t n = r->total - r->warm;
	int64_t *tot = r->tot + r->warm;
	double dlv = mean_of(r->dlv + r->warm, n);
	double rsv = mean_of(r->rsv + r->warm, n);
	double rsm = mean_of(r->rsm + r->warm, n);

	s->v[S_MEAN] = mean_of(tot, n);
	qsort(tot, n, sizeof(*tot), cmp_i64);
	s->v[S_P50] = quant(tot, n, 0.5);
	s->v[S_P90] = quant(tot, n, 0.9);
	s->v[S_P99] = quant(tot, n, 0.99);
	for (size_t i = 0; i < n; i++) {
		if (ns((double)tot[i]) > 10 * s->v[S_P50])
			s->outliers++;
	}
	s->v[S_DLV] = dlv;
	s->v[S_RSV] = rsv;
	s->v[S_RSM] = rsm;
	s->v[S_WALL] = (double)r->wall_ns / (double)n;
	s->minflt = r->minflt;
	s->retries = g_retries;
}

/* Proper median: the middle two averaged for an even count. */
static double median(double *v, size_t n)
{
	qsort(v, n, sizeof(*v), cmp_dbl);
	return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
}

static void print_row(const char *name, size_t n, const struct stats *s,
		      enum stages st, double var, int verbose)
{
	printf("%-16s %6zu %8.0f %8.0f %8.0f %8.0f", name, n, s->v[S_P50],
	       s->v[S_P90], s->v[S_P99], s->v[S_MEAN]);
	if (st == ST_ALL) {
		printf(" %8.0f %8.0f %8.0f", s->v[S_DLV], s->v[S_RSV],
		       s->v[S_RSM]);
	} else if (st == ST_DELIVER) {
		printf(" %8.0f %8s %8s", s->v[S_DLV], "n/a", "n/a");
	} else {
		printf(" %8s %8s %8s", "-", "-", "-");
	}
	if (var >= 0)
		printf(" %5.1f", var);
	if (verbose) {
		printf("  wall=%.0f minflt=%ld retries=%" PRIu64
		       " outliers=%" PRIu64, s->v[S_WALL], s->minflt,
		       s->retries, s->outliers);
	}
	putchar('\n');
}

/* TSC cycles per ns, against CLOCK_MONOTONIC_RAW over 200 ms; median of 3. */
static double calibrate(void)
{
	double g[3];

	for (int k = 0; k < 3; k++) {
		uint64_t c0, c1, t0, t1;

		t0 = raw_ns();
		c0 = tsc();
		do {
			t1 = raw_ns();
		} while (t1 - t0 < NSEC_PER_SEC / 5);
		c1 = tsc();
		t1 = raw_ns();
		g[k] = (double)(c1 - c0) / (double)(t1 - t0);
	}
	qsort(g, 3, sizeof(*g), cmp_dbl);
	printf("# tsc: %.6f GHz vs CLOCK_MONOTONIC_RAW "
	       "(3 calibrations differ by %.1f ppm)\n", g[1],
	       (g[2] - g[0]) / g[1] * 1e6);
	return g[1];
}

/* Median cycles of a back-to-back stamp pair. */
static void stamp_overhead(void)
{
	enum { N = 100001 };
	static int64_t d[N];

	for (int i = 0; i < N; i++) {
		uint64_t a = tsc();
		uint64_t b = tsc();

		d[i] = (int64_t)(b - a);
	}
	qsort(d, N, sizeof(*d), cmp_i64);
	printf("# tsc overhead: %ld cycles = %.1f ns per stamp pair, "
	       "not subtracted\n", (long)d[N / 2], ns((double)d[N / 2]));
}

static int has_flag(const char *line, const char *flag)
{
	size_t len = strlen(flag);

	for (const char *p = line; (p = strstr(p, flag)); p += len) {
		if ((p[-1] == ' ' || p[-1] == '\t') &&
		    (p[len] == ' ' || p[len] == '\n' || !p[len]))
			return 1;
	}
	return 0;
}

static void check_timebase(void)
{
	char line[8192], clk[64] = "unknown";
	int ctsc = 0, nstsc = 0;
	FILE *f = fopen("/proc/cpuinfo", "r");

	while (f && fgets(line, sizeof(line), f)) {
		if (strncmp(line, "flags", 5))
			continue;
		ctsc = has_flag(line, "constant_tsc");
		nstsc = has_flag(line, "nonstop_tsc");
		break;
	}
	if (f)
		fclose(f);
	read_str("/sys/devices/system/clocksource/clocksource0/"
		 "current_clocksource", clk, sizeof(clk));
	printf("# timebase: constant_tsc=%d nonstop_tsc=%d clocksource=%s\n",
	       ctsc, nstsc, clk);
	if (!ctsc || !nstsc || strcmp(clk, "tsc")) {
		printf("# warning: TSC not known to be invariant and "
		       "synchronized; cross-CPU stamps (uffd-thread-copy) "
		       "may be wrong\n");
	}
}

static int read_cpu_str(int c, const char *leaf, char *buf, size_t size)
{
	char path[160];

	snprintf(path, sizeof(path), "/sys/devices/system/cpu/cpu%d/%s", c,
		 leaf);
	return read_str(path, buf, size);
}

/* Whether the cpu list "0,2-3" holds c. */
static int list_has(const char *s, int c)
{
	while (*s) {
		char *end;
		long lo = strtol(s, &end, 10);
		long hi = lo;

		if (end == s)
			break;
		if (*end == '-')
			hi = strtol(end + 1, &end, 10);
		if (c >= lo && c <= hi)
			return 1;
		s = *end == ',' ? end + 1 : end;
	}
	return 0;
}

static void check_cpu(int c)
{
	char buf[64], path[64];

	snprintf(path, sizeof(path), "/sys/devices/system/cpu/cpu%d", c);
	if (access(path, F_OK))
		errx(1, "no CPU %d", c);
	/* cpu0 may have no online file. */
	if (!read_cpu_str(c, "online", buf, sizeof(buf)) && buf[0] == '0')
		errx(1, "CPU %d is offline", c);
}

static void show_idle(int c)
{
	char name[64], dis[8], path[64];

	printf("# cpuidle cpu %d:", c);
	for (int s = 0; s < 16; s++) {
		snprintf(path, sizeof(path), "cpuidle/state%d/name", s);
		if (read_cpu_str(c, path, name, sizeof(name)))
			break;
		snprintf(path, sizeof(path), "cpuidle/state%d/disable", s);
		if (read_cpu_str(c, path, dis, sizeof(dis)))
			dis[0] = '0';
		printf(" %s%s", name, dis[0] == '1' ? "(off)" : "");
	}
	putchar('\n');
}

static void check_env(void)
{
	char buf[256], drv[64] = "none", gov[64] = "none";

	if (cpu == hcpu)
		errx(1, "-hcpu must differ from -cpu (%d)", cpu);
	check_cpu(cpu);
	check_cpu(hcpu);
	if (!read_cpu_str(cpu, "topology/thread_siblings_list", buf,
			  sizeof(buf)) && list_has(buf, hcpu)) {
		errx(1, "CPUs %d and %d are SMT siblings (%s): pick -hcpu on "
		     "another core", cpu, hcpu, buf);
	}
	if (read_str("/sys/kernel/mm/transparent_hugepage/enabled", buf,
		     sizeof(buf)))
		strcpy(buf, "unknown");
	printf("# thp enabled: %s (regions use MADV_NOHUGEPAGE)\n", buf);
	check_timebase();
	read_str("/sys/devices/system/cpu/cpuidle/current_driver", drv,
		 sizeof(drv));
	read_str("/sys/devices/system/cpu/cpuidle/current_governor", gov,
		 sizeof(gov));
	printf("# cpuidle: driver %s, governor %s\n", drv, gov);
	show_idle(cpu);
	show_idle(hcpu);
}

/* mprotect-segv can need one VMA per page. */
static void check_map_count(size_t pages)
{
	char buf[32];
	unsigned long max;

	if (read_str("/proc/sys/vm/max_map_count", buf, sizeof(buf)))
		return;
	max = strtoul(buf, NULL, 10);
	if (pages + 1024 > max) {
		errx(1, "mprotect-segv can need %zu VMAs but "
		     "vm.max_map_count is %lu: lower -n or -w", pages, max);
	}
}

static void shuffle(uint32_t *perm, size_t n, uint64_t seed)
{
	for (size_t i = 0; i < n; i++)
		perm[i] = i;
	for (size_t i = n - 1; i > 0; i--) {
		size_t j;
		uint32_t t;

		/* xorshift64* */
		seed ^= seed >> 12;
		seed ^= seed << 25;
		seed ^= seed >> 27;
		j = (seed * 0x2545f4914f6cdd1dull >> 11) % (i + 1);
		t = perm[i];
		perm[i] = perm[j];
		perm[j] = t;
	}
}

static void child_main(struct run *r, const struct case_def *cd, int fd)
{
	struct result res = { 0 };

	r->name = cd->name;
	r->stages = cd->stages;
	/* First-touch faults of the sample arrays must not be timed. */
	memset(r->tot, 0, r->total * sizeof(*r->tot));
	memset(r->dlv, 0, r->total * sizeof(*r->dlv));
	memset(r->rsv, 0, r->total * sizeof(*r->rsv));
	memset(r->rsm, 0, r->total * sizeof(*r->rsm));
	warm_up();
	if (cd->run(r)) {
		res.skipped = 1;
		snprintf(res.why, sizeof(res.why), "%s", r->why);
	} else {
		summarize(r, &res.s);
	}
	if (write(fd, &res, sizeof(res)) != (ssize_t)sizeof(res))
		_exit(1);
	_exit(0);
}

/* Runs one case in a child with a fresh mm and reads back its result. */
static void run_case(struct run *r, const struct case_def *cd,
		     struct result *res)
{
	int fd[2], status;
	ssize_t n;
	pid_t pid;

	if (pipe(fd))
		err(1, "pipe");
	/* The child's exit() would flush a copy of our stdio buffers. */
	fflush(stdout);
	fflush(stderr);
	pid = fork();
	if (pid < 0)
		err(1, "fork");
	if (!pid) {
		close(fd[0]);
		child_main(r, cd, fd[1]);
	}
	close(fd[1]);
	/* Smaller than PIPE_BUF: it arrives whole. */
	n = read(fd[0], res, sizeof(*res));
	close(fd[0]);
	if (waitpid(pid, &status, 0) != pid)
		err(1, "waitpid");
	if (!WIFEXITED(status) || WEXITSTATUS(status) ||
	    n != (ssize_t)sizeof(*res))
		errx(1, "%s failed", cd->name);
}

static void usage(void)
{
	fprintf(stderr, "usage: uffdbench [-n PAGES] [-w WARMUP] [-r RUNS] "
		"[-cpu CPU] [-hcpu CPU] [-v]\n");
	exit(2);
}

int main(int argc, char **argv)
{
	static const struct option opts[] = {
		{ "n",    required_argument, NULL, 'n' },
		{ "w",    required_argument, NULL, 'w' },
		{ "r",    required_argument, NULL, 'r' },
		{ "cpu",  required_argument, NULL, 'c' },
		{ "hcpu", required_argument, NULL, 'h' },
		{ "v",    no_argument,       NULL, 'v' },
		{ 0 }
	};
	static struct stats st[MAX_RUNS][ARRAY_SIZE(cases)];
	static double f[NSTAT][MAX_RUNS];
	static char why[ARRAY_SIZE(cases)][96];
	int skipped[ARRAY_SIZE(cases)] = { 0 };
	unsigned n = 16384, warm = 1024, runs = 5;
	struct run r = { 0 };
	uint32_t *perm;
	int opt;

	while ((opt = getopt_long_only(argc, argv, "", opts, NULL)) != -1) {
		switch (opt) {
		case 'n':
			n = parse_uint("-n", optarg);
			break;
		case 'w':
			warm = parse_uint("-w", optarg);
			break;
		case 'r':
			runs = parse_uint("-r", optarg);
			break;
		case 'c':
			cpu = parse_uint("-cpu", optarg);
			break;
		case 'h':
			hcpu = parse_uint("-hcpu", optarg);
			break;
		case 'v':
			g_verbose = 1;
			break;
		default:
			usage();
		}
	}
	if (optind < argc || n < 2 || !runs)
		usage();
	if (n > MAX_PAGES || warm > MAX_PAGES || runs > MAX_RUNS)
		errx(1, "-n and -w are at most %d, -r at most %d", MAX_PAGES,
		     MAX_RUNS);
	if (hcpu < 0)
		hcpu = cpu + 1;

	r.total = (size_t)n + warm;
	r.warm = warm;
	check_map_count(r.total);
	check_env();
	pin(cpu);
	warm_up();
	tsc_ghz = calibrate();
	stamp_overhead();
	printf("# %u pages + %u warmup per case, %u runs, cpu %d, "
	       "handler thread cpu %d\n", n, warm, runs, cpu, hcpu);

	perm = alloc_bytes(r.total * sizeof(*perm));
	r.tot = alloc_bytes(r.total * sizeof(*r.tot));
	r.dlv = alloc_bytes(r.total * sizeof(*r.dlv));
	r.rsv = alloc_bytes(r.total * sizeof(*r.rsv));
	r.rsm = alloc_bytes(r.total * sizeof(*r.rsm));
	g_src = aligned_alloc(PAGE, PAGE);
	if (!g_src)
		err(1, "aligned_alloc");
	memset(g_src, FILL, PAGE);

	printf("%-16s %6s %8s %8s %8s %8s %8s %8s %8s %5s\n", "case", "n",
	       "p50", "p90", "p99", "mean", "deliver", "resolve", "resume",
	       "var%");
	for (unsigned k = 0; k < runs; k++) {
		shuffle(perm, r.total, 0x9e3779b97f4a7c15ull + k);
		r.perm = perm;
		for (size_t c = 0; c < ARRAY_SIZE(cases); c++) {
			struct result res;

			if (skipped[c])
				continue;
			run_case(&r, &cases[c], &res);
			if (res.skipped) {
				skipped[c] = 1;
				snprintf(why[c], sizeof(why[c]), "%s",
					 res.why);
				continue;
			}
			st[k][c] = res.s;
		}
	}

	for (size_t c = 0; c < ARRAY_SIZE(cases); c++) {
		const struct case_def *cd = &cases[c];
		struct stats m = { .minflt = 0 };
		double lo, hi;

		if (skipped[c]) {
			printf("%-16s skipped: %s\n", cd->name, why[c]);
			continue;
		}
		for (unsigned k = 0; k < runs; k++) {
			for (int i = 0; i < NSTAT; i++)
				f[i][k] = st[k][c].v[i];
			m.retries += st[k][c].retries;
			m.outliers += st[k][c].outliers;
			if (g_verbose) {
				char tag[32];

				snprintf(tag, sizeof(tag), "%s#%u", cd->name,
					 k + 1);
				print_row(tag, n, &st[k][c], cd->stages, -1,
					  1);
			}
		}
		lo = hi = f[S_P50][0];
		for (unsigned k = 0; k < runs; k++) {
			lo = f[S_P50][k] < lo ? f[S_P50][k] : lo;
			hi = f[S_P50][k] > hi ? f[S_P50][k] : hi;
		}
		for (int i = 0; i < NSTAT; i++)
			m.v[i] = median(f[i], runs);
		print_row(cd->name, n, &m, cd->stages,
			  (hi - lo) / m.v[S_P50] * 100, 0);
		printf("# %s: %" PRIu64 " of %" PRIu64
		       " samples above 10x p50\n", cd->name, m.outliers,
		       (uint64_t)n * runs);
		if (cd->moves) {
			printf("# %s: %" PRIu64 " UFFDIO_MOVE EAGAIN retries "
			       "in %u runs\n", cd->name, m.retries, runs);
		}
	}
	printf("# ns. p50/p90/p99 are of the total; deliver, resolve and "
	       "resume are means,\n# to be compared with the mean total, "
	       "which outliers inflate above the p50\n");
	return 0;
}
