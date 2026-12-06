// SPDX-License-Identifier: Apache-2.0
/*
 * The swap core of uswap: page states, the evictor, the fault server and the
 * userfaultfd setup. See swap.h for how to drive it.
 *
 * A fault, served by a handler thread or (-sigbus) by the faulting thread's
 * signal handler, fetches the page and some readahead from the donor. The
 * evictor keeps `reserve` pages of budget free: it moves the oldest resident
 * pages with UFFDIO_MOVE into a ring of staging slots, so that a racing write
 * faults instead of being lost, writes them to the donor, and unmaps the slots
 * in batches. A fault on a staged page moves it back without a fetch. With
 * reserve 0 the faulting thread evicts inline.
 */
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <immintrin.h>
#include <limits.h>
#include <linux/futex.h>
#include <linux/userfaultfd.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <sys/uio.h>
#include <unistd.h>

#include <sys/ucontext.h>

#include "emul.h"
#include "plugin.h"
#include "swap.h"

#define STAGE_SLOTS   64
#define RELEASE_BATCH 16
#define NO_PAGE       UINT32_MAX
#define ZAPPING       (UINT32_MAX - 1)

enum { REMOTE, RESIDENT, STAGED, FETCHING, ZERO, MOVING };
uint8_t *region;
static uint8_t *stage;
unsigned npages = 16384, max_resident, reserve, ahead = 1, idle_us = IDLE_US;
int sigbus, zero_start, swap_timing;
const struct transport *tr;
void *tr_conn;
int ghost = 1; /* eviction policy, see resident_add */
static uint8_t zeros[PAGE] __attribute__((aligned(PAGE)));
static int stop, uffd;
static int forward_on; /* see try_forward */
/* Merged from the plugins by swap_plugin; see plugin.h. */
#define MAX_PLUGINS 4
static struct dswap_hooks hooks;
static void (*donor_lost[MAX_PLUGINS])(const char *);
static void (*stop_hook[MAX_PLUGINS])(void);
static size_t (*metrics_hook[MAX_PLUGINS])(char *, size_t, int);
static unsigned nlost, nstop, nmetrics;
/* With -sigbus no thread sleeps in a fault: ioctls need not wake anyone. */
static uint64_t copy_mode, move_mode;

/* Hot shared words get their own cache line to avoid false sharing. */
struct line {
	uint32_t v;
} __attribute__((aligned(64)));

/*
 * Page state and the pending evictions are protected by lock. A page is:
 * REMOTE (only the donor has it), RESIDENT (mapped), MOVING (off the FIFO,
 * being moved to a staging slot and written to the donor with the lock
 * dropped), STAGED (in its slot and already on the donor), FETCHING, or ZERO
 * (zero_start: never written; a fault maps a zero page, and once evicted it
 * is REMOTE). All but REMOTE and ZERO count against max_resident; MOVING is
 * counted in cnt.staged from the start, so the budget is the same throughout.
 */
static struct {
	uint32_t next, serving;
} __attribute__((aligned(64))) lock;
static uint8_t *state;
/*
 * Resident pages, oldest first, in two rings. Victims come from fifo; with
 * the ghost policy pfifo holds protected pages, refetched soon after their
 * eviction (see resident_add). cnt.resident counts both.
 */
static uint32_t *fifo, *pfifo;
static unsigned nmain, phead, nprot, prot_cap, ghost_d;
/* Eviction count; per page, its value at release (0: never). */
static uint32_t evictions, *stamp;
#define GHOST_K 16 /* every GHOST_Kth eviction first demotes pfifo's oldest */
/* Page in each staging slot, NO_PAGE, or ZAPPING while being unmapped. */
static uint32_t slot_page[STAGE_SLOTS];
static struct line slot_busy; /* bit s: fetch slot s is taken, see slot_get */
/*
 * Written under the lock, but the evictor polls them without it (see
 * free_budget); a separate line from the lock keeps pollers and lock
 * spinners from bouncing it.
 */
static struct {
	unsigned fifo_head, resident, staged, fetching;
} __attribute__((aligned(64))) cnt;

/*
 * Stores to cnt, evictions and state are atomic because pollers read them
 * without the lock; the writers all hold it, so a plain read under the lock
 * is fine. Relaxed unless a store publishes data (see resident_add).
 */
static void cnt_add(unsigned *c, int d)
{
	__atomic_store_n(c, *c + d, __ATOMIC_RELAXED);
}

static void set_state(uint32_t p, uint8_t st)
{
	__atomic_store_n(&state[p], st, __ATOMIC_RELAXED);
}
/*
 * 1 while the evictor sleeps, or is about to, in a futex wait on this word.
 * Only the evictor sets it; a waker clears it first.
 */
static struct line evictor_asleep;
static unsigned stage_head, stage_span; /* slots in use, a ring */

/*
 * Sequential streams for readahead, protected by lock. A fault at or just
 * past a stream's next page continues it and doubles its window up to ahead;
 * any other fault replaces the LRU stream with a window of 1.
 */
#define NSTREAMS     8
#define STREAM_SLACK 4 /* how far past next a fault still continues a stream */
static struct stream {
	uint32_t next, win;
	uint64_t used;
} streams[NSTREAMS];
static uint64_t stream_clock;

/* The stream a fault on REMOTE page p belongs to, window set. Lock held. */
static struct stream *stream_get(uint32_t p)
{
	struct stream *s = streams;

	for (unsigned i = 0; i < NSTREAMS; i++)
		if (streams[i].used && p - streams[i].next < STREAM_SLACK) {
			s = &streams[i];
			s->win = s->win * 2 < ahead ? s->win * 2 : ahead;
			s->used = ++stream_clock;
			return s;
		}
	for (unsigned i = 1; i < NSTREAMS; i++)
		if (streams[i].used < s->used)
			s = &streams[i];
	s->win = 1;
	s->used = ++stream_clock;
	return s;
}

/* Every faulting thread adds to these: own cache lines. */
static struct {
	struct stats v;
} __attribute__((aligned(64))) stats;

static struct rec shared_rec;
static __thread struct rec tl_rec;

struct rec *rec_cur(void)
{
	return sigbus ? &tl_rec : &shared_rec;
}

static void stat_add(uint64_t *counter, uint64_t v)
{
	__atomic_fetch_add(counter, v, __ATOMIC_RELAXED);
}

/* Reads a struct of uint64_t counters. */
static void snapshot(void *dst, const void *src, size_t n)
{
	for (size_t i = 0; i < n / 8; i++)
		((uint64_t *)dst)[i] = __atomic_load_n((const uint64_t *)src + i, __ATOMIC_RELAXED);
}

struct stats stats_now(void)
{
	struct stats s;

	snapshot(&s, &stats.v, sizeof(s));
	return s;
}

struct gauges swap_gauges(void)
{
	return (struct gauges){
		__atomic_load_n(&cnt.resident, __ATOMIC_RELAXED),
		__atomic_load_n(&cnt.staged, __ATOMIC_RELAXED),
		__atomic_load_n(&evictions, __ATOMIC_RELAXED),
	};
}

void stats_reset_max(void)
{
	__atomic_store_n(&stats.v.lock_max_ns, 0, __ATOMIC_RELAXED);
}

/* Zero when timing is off, so the fault path reads no clock. */
static uint64_t tick(void)
{
	return swap_timing ? now_ns() : 0;
}

/* Budget left. Read without the lock by the evictor, so possibly stale. */
static int free_budget(void)
{
	return max_resident - __atomic_load_n(&cnt.resident, __ATOMIC_RELAXED) -
	       __atomic_load_n(&cnt.staged, __ATOMIC_RELAXED) -
	       __atomic_load_n(&cnt.fetching, __ATOMIC_RELAXED);
}

/* If every page may be resident, nothing is ever evicted. */
static int evict_wanted(void)
{
	return max_resident < npages && free_budget() < (int)reserve;
}

static void futex(uint32_t *addr, int op, uint32_t val)
{
	syscall(SYS_futex, addr, op | FUTEX_PRIVATE_FLAG, val, NULL, NULL, 0);
}

/* Donor lost: nothing can be served, so exit. No stdio (signal context). */
static void __attribute__((noreturn)) lost(const char *why)
{
	static int losing;

	/* Several threads can find it at once; one reports, the rest wait. */
	if (__atomic_exchange_n(&losing, 1, __ATOMIC_ACQ_REL))
		for (;;)
			_mm_pause();
	for (unsigned i = 0; i < nlost; i++)
		donor_lost[i](why);
	/* One writev, so that another thread's line does not land in the middle. */
	struct iovec v[3] = { { "uswap: donor lost: ", 19 }, { (void *)why, strlen(why) }, { "\n", 1 } };

	syscall(SYS_writev, 2, v, 3);
	syscall(SYS_exit_group, 1);
	__builtin_unreachable();
}

/* Moves a page between region and slot; a racing write faults. */
static void move_page(uint8_t *dst, uint8_t *src)
{
	struct uffdio_move mv = {
		.dst = (uintptr_t)dst,
		.src = (uintptr_t)src,
		.len = PAGE,
		.mode = move_mode,
	};

	/* EAGAIN: the kernel could not lock the page just then. */
	while (ioctl(uffd, UFFDIO_MOVE, &mv))
		if (errno != EAGAIN)
			err(1, "UFFDIO_MOVE");
}

/* A ticket lock: with a plain spinlock the evictor, retaking it at once,
 * starves the handler. */
static void lock_acquire(void)
{
	uint32_t t = __atomic_fetch_add(&lock.next, 1, __ATOMIC_ACQUIRE);

	if (__atomic_load_n(&lock.serving, __ATOMIC_ACQUIRE) != t) {
		uint64_t t0 = tick(), w, m;

		while (__atomic_load_n(&lock.serving, __ATOMIC_ACQUIRE) != t)
			_mm_pause();
		if (swap_timing) {
			w = now_ns() - t0;
			stat_add(&stats.v.lock_wait_ns, w);
			m = __atomic_load_n(&stats.v.lock_max_ns, __ATOMIC_RELAXED);
			while (w > m && !__atomic_compare_exchange_n(&stats.v.lock_max_ns, &m, w, 0,
								     __ATOMIC_RELAXED,
								     __ATOMIC_RELAXED))
				;
		}
	}
}

static void lock_release(void)
{
	__atomic_store_n(&lock.serving, lock.serving + 1, __ATOMIC_RELEASE);
}

/*
 * Fetch slots: up to fetch_slots fetches run at once, each owning one slot of
 * the transport's request channel and landing buffer from tr->fetch until the
 * pages are mapped. slot_busy is the bitmap; a thread takes the lowest free
 * bit, so one thread alone always uses slot 0. No TLS and no allocation: this
 * runs in the SIGBUS handler. Lock order: never wait for a slot while holding
 * the state lock, nor for the state lock while holding a slot.
 */
static unsigned slot_get(void)
{
	uint32_t mask = (1u << fetch_slots) - 1;
	uint32_t v = __atomic_load_n(&slot_busy.v, __ATOMIC_RELAXED);
	uint64_t t0 = 0;

	for (;;) {
		uint32_t avail = ~v & mask;

		if (avail) {
			unsigned s = __builtin_ctz(avail);

			if (__atomic_compare_exchange_n(&slot_busy.v, &v, v | 1u << s, 0,
							__ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) {
				if (t0)
					stat_add(&stats.v.fetch_wait_ns, now_ns() - t0);
				return s;
			}
			continue; /* v was reloaded */
		}
		if (!t0)
			t0 = tick();
		_mm_pause();
		v = __atomic_load_n(&slot_busy.v, __ATOMIC_RELAXED);
	}
}

static void slot_put(unsigned s)
{
	__atomic_fetch_and(&slot_busy.v, ~(1u << s), __ATOMIC_RELEASE);
}

/* The slot n places after head in a ring; wrap by compare, not divide. */
static unsigned ring_at(unsigned head, unsigned n)
{
	unsigned i = head + n;

	return i >= max_resident ? i - max_resident : i;
}

/* Moves the protected FIFO's oldest page to the main FIFO's tail. */
static void demote(void)
{
	fifo[ring_at(cnt.fifo_head, nmain)] = pfifo[phead];
	nmain++;
	if (++phead == max_resident)
		phead = 0;
	nprot--;
}

/* hot: a victim hit, or refetched within ghost_d evictions of its release. */
static void resident_add(uint32_t p, int hot)
{
	if (ghost && hot) {
		pfifo[ring_at(phead, nprot)] = p;
		nprot++;
		if (nprot > prot_cap)
			demote();
	} else {
		fifo[ring_at(cnt.fifo_head, nmain)] = p;
		nmain++;
	}
	cnt_add(&cnt.resident, 1);
	__atomic_store_n(&state[p], RESIDENT, __ATOMIC_RELEASE);
}

/*
 * Stages the oldest resident page. Called and returns with the lock held, but
 * drops it for the move and write. The page is MOVING meanwhile, so nobody
 * else touches the slot, and a fault on it waits in serve until it is STAGED.
 */
static void stage_oldest(void)
{
	uint32_t v;
	unsigned s = (stage_head + stage_span) % STAGE_SLOTS, tries = 0;
	uint8_t *slot = stage + (size_t)PAGE * s;
	/* Evictions run concurrently: no shared buffer. */
	uint8_t scratch[PAGE];
	const uint8_t *src;

	__atomic_store_n(&evictions, evictions + 1, __ATOMIC_RELAXED);
	if (ghost && evictions % GHOST_K == 0 && nprot)
		demote();
	/*
	 * The victim is the main FIFO's oldest page, or the protected FIFO's
	 * once the main one is exhausted. A pinned page (see pin.c) goes to
	 * its FIFO's tail instead.
	 */
	for (;;) {
		int m = tries < nmain;
		uint32_t *ring = m ? fifo : pfifo;
		unsigned *head = m ? &cnt.fifo_head : &phead, n = m ? nmain : nprot;

		v = ring[*head];
		if (++*head == max_resident)
			*head = 0;
		if (!pin_hit(v)) {
			if (m)
				nmain--;
			else
				nprot--;
			break;
		}
		ring[ring_at(*head, n - 1)] = v;
		if (++tries >= cnt.resident) {
			/* All resident pages are pinned: let them finish. */
			lock_release();
			_mm_pause();
			lock_acquire();
			return;
		}
	}
	cnt_add(&cnt.staged, 1); /* before resident--: free_budget never reads too much */
	cnt_add(&cnt.resident, -1);
	slot_page[s] = v;
	stage_span++;
	set_state(v, MOVING);
	lock_release();
	move_page(slot, page_addr(v));
	src = slot;
	if (hooks.page_out)
		src = hooks.page_out(v, slot, scratch);
	if (tr->put(tr_conn, v, src))
		lost("a put failed");
	lock_acquire();
	__atomic_store_n(&state[v], STAGED, __ATOMIC_RELEASE); /* serve polls it */
}

/* A fault on a staged page: move it back, no fetch. */
static void unstage(uint32_t p)
{
	unsigned s = 0;

	while (slot_page[s] != p)
		s++;
	move_page(page_addr(p), stage + (size_t)PAGE * s);
	slot_page[s] = NO_PAGE;
	cnt_add(&cnt.staged, -1);
	resident_add(p, 1);
}

/*
 * Forgets the oldest staged pages, stopping at one still MOVING, and unmaps
 * their slots. Lock held; dropped for the madvise, and the slots stay
 * unusable (ZAPPING) until unmapped.
 */
static void release(void)
{
	unsigned first = stage_head, n = 0;
	unsigned n1;

	while (n < stage_span && n < RELEASE_BATCH) {
		uint32_t q = slot_page[(first + n) % STAGE_SLOTS];

		if (q != NO_PAGE && state[q] == MOVING)
			break;
		n++;
	}
	if (!n) {
		/* The oldest page is still being moved by another thread. */
		lock_release();
		_mm_pause();
		lock_acquire();
		return;
	}
	n1 = STAGE_SLOTS - first < n ? STAGE_SLOTS - first : n;

	if (tr->flush(tr_conn))
		lost("a flush failed");
	for (unsigned i = 0; i < n; i++) {
		unsigned s = (first + i) % STAGE_SLOTS;

		if (slot_page[s] != NO_PAGE) {
			set_state(slot_page[s], REMOTE);
			if (stamp)
				stamp[slot_page[s]] = evictions;
			cnt_add(&cnt.staged, -1);
		}
		slot_page[s] = ZAPPING;
	}
	stage_head = (first + n) % STAGE_SLOTS;
	stage_span -= n;
	lock_release();
	if (madvise(stage + (size_t)PAGE * first, (size_t)PAGE * n1, MADV_DONTNEED) ||
	    (n > n1 && madvise(stage, (size_t)PAGE * (n - n1), MADV_DONTNEED)))
		err(1, "madvise");
	lock_acquire();
	for (unsigned i = 0; i < n; i++)
		slot_page[(first + i) % STAGE_SLOTS] = NO_PAGE;
}

/* One unit of eviction, lock held: stage a page or release a batch. */
static void evict_step(int inline_evict)
{
	if (!cnt.resident && !stage_span)
		errx(1, "nothing to evict");
	if (stage_span >= RELEASE_BATCH || !cnt.resident) {
		release();
	} else if (slot_page[(stage_head + stage_span) % STAGE_SLOTS] != NO_PAGE) {
		/* Another thread is still unmapping this slot. */
		lock_release();
		_mm_pause();
		lock_acquire();
	} else {
		if (inline_evict)
			stat_add(&stats.v.inline_evicts, 1);
		stage_oldest();
	}
}

/* Maps n consecutive pages from land[slot..] with one UFFDIO_COPY. */
static void map_run(uint32_t p, const uint8_t *land, unsigned slot, unsigned n)
{
	struct uffdio_copy copy = {
		.dst = (uintptr_t)page_addr(p),
		.src = (uintptr_t)(land + (size_t)PAGE * slot),
		.len = (uint64_t)PAGE * n,
		.mode = copy_mode,
	};

	if (ioctl(uffd, UFFDIO_COPY, &copy))
		err(1, "UFFDIO_COPY of pages %u..%u", p, p + n - 1);
	if (copy.copy != (int64_t)copy.len)
		errx(1, "UFFDIO_COPY of pages %u..%u copied only %lld of %llu bytes", p,
		     p + n - 1, (long long)copy.copy, (unsigned long long)copy.len);
}

static void map_zero(uint32_t p)
{
	struct uffdio_copy copy = {
		.dst = (uintptr_t)page_addr(p),
		.src = (uintptr_t)zeros,
		.len = PAGE,
		.mode = copy_mode,
	};

	if (ioctl(uffd, UFFDIO_COPY, &copy))
		err(1, "UFFDIO_COPY of zero page %u", p);
}

static void publish(uint32_t p, uint64_t t0, uint64_t t1, uint64_t t2)
{
	struct rec *rec = rec_cur();

	/* The reader is woken through the kernel, which TSan cannot see. */
	__atomic_store_n(&rec->page, p, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->t_read, t0, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->t_evicted, t1, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->t_fetched, t2, __ATOMIC_RELAXED);
	__atomic_store_n(&rec->seq, rec->seq + 1, __ATOMIC_RELEASE);
}

static void serve(uint32_t p, uint64_t t0)
{
	uint32_t pg[MAX_BATCH];
	const uint8_t *land;
	unsigned k = 0, slot;
	int wake, hot = 0;
	uint64_t t1 = 0, t2 = 0;

	lock_acquire();
	/*
	 * An evictor is moving it with the lock dropped; wait outside the lock
	 * until it is STAGED, then serve a victim hit. Returning to retry the
	 * access would not do: in handler mode nobody would wake the thread.
	 */
	while (state[p] == MOVING) {
		lock_release();
		stat_add(&stats.v.waits, 1);
		while (__atomic_load_n(&state[p], __ATOMIC_ACQUIRE) == MOVING)
			_mm_pause();
		lock_acquire();
	}
	/* Mapped meanwhile (readahead, victim hit): the access retries. */
	if (state[p] == RESIDENT) {
		lock_release();
		return;
	}
	/* Another thread is fetching it: wait outside the lock, then retry. */
	if (state[p] == FETCHING) {
		lock_release();
		stat_add(&stats.v.waits, 1);
		while (__atomic_load_n(&state[p], __ATOMIC_ACQUIRE) == FETCHING)
			_mm_pause();
		return;
	}
	if (state[p] == STAGED) {
		if (swap_timing) {
			t1 = t2 = now_ns();
			publish(p, t0, t1, t2);
		}
		unstage(p);
		lock_release();
		stat_add(&stats.v.victim_hits, 1);
	} else if (state[p] == ZERO) {
		set_state(p, FETCHING);
		cnt_add(&cnt.fetching, 1);
		wake = __atomic_load_n(&evictor_asleep.v, __ATOMIC_RELAXED) && evict_wanted();
		while (free_budget() < 0)
			evict_step(1);
		t1 = tick();
		lock_release();
		if (wake && __atomic_exchange_n(&evictor_asleep.v, 0, __ATOMIC_RELAXED))
			futex(&evictor_asleep.v, FUTEX_WAKE, 1);
		t2 = t1;
		if (swap_timing)
			publish(p, t0, t1, t2);
		map_zero(p);
		lock_acquire();
		resident_add(p, 0);
		cnt_add(&cnt.fetching, -1);
		lock_release();
		stat_add(&stats.v.zero_fills, 1);
	} else {
		struct stream *st = stream_get(p);

		for (uint32_t q = p; k < st->win && q < npages; q++)
			if (state[q] == REMOTE)
				pg[k++] = q;
		st->next = pg[k - 1] + 1;
		/* Only the faulting page can be hot, not its readahead. */
		hot = stamp && stamp[p] && evictions - stamp[p] < ghost_d;
		/* Claim before evicting: evict_step drops the lock. */
		for (unsigned j = 0; j < k; j++)
			set_state(pg[j], FETCHING);
		cnt_add(&cnt.fetching, k);
		/* See evictor_sleep for why this follows the budget change. */
		wake = __atomic_load_n(&evictor_asleep.v, __ATOMIC_RELAXED) && evict_wanted();
		while (free_budget() < 0)
			evict_step(1);
		t1 = tick();
		lock_release();
		if (wake && __atomic_exchange_n(&evictor_asleep.v, 0, __ATOMIC_RELAXED))
			futex(&evictor_asleep.v, FUTEX_WAKE, 1);
		slot = slot_get();
		land = tr->fetch(tr_conn, slot, pg, k);
		if (!land)
			lost("a fetch failed");
		if (hooks.page_in)
			land = hooks.page_in(slot, pg, k, land);
		t2 = tick();
		if (swap_timing)
			publish(p, t0, t1, t2);
		/* Map outside the lock; pages stay FETCHING meanwhile. */
		for (unsigned j = 0, n; j < k; j += n) {
			for (n = 1; j + n < k && pg[j + n] == pg[j] + n; n++)
				;
			map_run(pg[j], land, j, n);
		}
		slot_put(slot);
		lock_acquire();
		for (unsigned j = 0; j < k; j++)
			resident_add(pg[j], !j && hot);
		cnt_add(&cnt.fetching, -(int)k);
		lock_release();
	}

	if (swap_timing) {
		stat_add(&stats.v.evict_ns, t1 - t0);
		stat_add(&stats.v.fetch_ns, t2 - t1);
		stat_add(&stats.v.map_ns, now_ns() - t2);
	}
	stat_add(&stats.v.fetched, k);
	stat_add(&stats.v.faults, 1);
}

/*
 * Write forwarding. A whitelisted store (see emul.h) to a REMOTE page is not
 * served: it is appended to the donor's log, the saved RIP moves past it, and
 * the access does not retry.
 *
 * The donor's copy stays current because the append (tr->forward) happens
 * under the state lock while the page is REMOTE, and a fetch claims the page
 * (REMOTE to FETCHING) under the same lock, so it follows the append. Posted
 * writes reach the donor in order, and the donor applies the log up to the
 * head it reads after the request before copying any page. A DMA fetch does
 * not involve the donor's CPU, so tr->fetch waits for the log to be applied.
 * Once the page is not REMOTE no entry is added, and a write-back only
 * follows a fetch, so no old entry is applied over newer data.
 *
 * fwd_cnt only bounds forwarding per page; it is not needed for correctness.
 */
#define FWD_LIMIT 4 /* stores forwarded per page before a fault fetches it */

static uint8_t *fwd_cnt;
static struct fwd_stats fwd;

void swap_forward(int on)
{
	if (on && !sigbus)
		errx(1, "write forwarding needs -sigbus");
	if (on && !fwd_cnt && !(fwd_cnt = calloc(npages, 1)))
		err(1, "calloc");
	/* Stores cannot be applied to pages a plugin rewrites. */
	forward_on = on && !hooks.no_forward;
}

void swap_plugin(const char *path)
{
	int (*init)(const struct dswap_host *, struct dswap_hooks *);
	struct dswap_host host = { DSWAP_ABI, npages, stats_now, fwd_stats_now, transport_find, lost_ms,
		fetch_slots, slot_get, slot_put };
	struct dswap_hooks h = { 0 };
	void *so = dlopen(path, RTLD_NOW);

	if (!so)
		errx(1, "plugin: %s", dlerror());
	*(void **)&init = dlsym(so, "dswap_plugin_init");
	if (!init)
		errx(1, "plugin %s: no dswap_plugin_init", path);
	if (nlost == MAX_PLUGINS || nstop == MAX_PLUGINS || nmetrics == MAX_PLUGINS)
		errx(1, "plugin %s: at most %d plugins", path, MAX_PLUGINS);
	if (init(&host, &h))
		errx(1, "plugin %s refused to start", path);
	if ((h.page_out || h.page_in) && (hooks.page_out || hooks.page_in))
		errx(1, "plugin %s: another plugin already transforms pages", path);
	if (h.page_out || h.page_in) {
		hooks.page_out = h.page_out;
		hooks.page_in = h.page_in;
	}
	hooks.no_forward |= h.no_forward;
	if (h.donor_lost)
		donor_lost[nlost++] = h.donor_lost;
	if (h.stop)
		stop_hook[nstop++] = h.stop;
	if (h.metrics)
		metrics_hook[nmetrics++] = h.metrics;
	if (h.wrap)
		tr = h.wrap(tr);
}

void swap_backup(const char *dir)
{
	/* A forwarded store would change the donor's copy and not the file's. */
	hooks.no_forward = 1;
	tr = backup_wrap(tr, dir);
}

size_t swap_metrics(char *buf, size_t size, int pid)
{
	size_t n = 0;

	for (unsigned i = 0; i < nmetrics && n < size; i++) {
		size_t k = metrics_hook[i](buf + n, size - n, pid);

		n += k < size - n ? k : size - n;
	}
	return n;
}

struct fwd_stats fwd_stats_now(void)
{
	struct fwd_stats s;

	snapshot(&s, &fwd, sizeof(s));
	return s;
}

/* Forwards the store that faulted at a on page p; 1: access done. */
static int try_forward(void *ctx, uintptr_t a, uint32_t p)
{
	greg_t *g = ((ucontext_t *)ctx)->uc_mcontext.gregs;
	uint64_t r[16], *why = NULL;
	struct store st;
	int fw;

	if (!(g[UC_ERR] & 2)) {
		stat_add(&fwd.fb_notwrite, 1);
		return 0;
	}
	for (unsigned i = 0; i < 16; i++)
		r[i] = g[uc_greg[i]];
	if (!decode_store((const uint8_t *)g[UC_RIP], r, &st)) {
		stat_add(&fwd.fb_decode, 1);
		return 0;
	}
	/* The store must lie within the faulting page. */
	if (st.addr / PAGE != a / PAGE || st.addr % PAGE + st.size > PAGE) {
		stat_add(&fwd.fb_addr, 1);
		return 0;
	}
	lock_acquire();
	if (state[p] != REMOTE) {
		why = &fwd.fb_state;
	} else if (fwd_cnt[p] >= FWD_LIMIT) {
		fwd_cnt[p] = 0;
		why = &fwd.fb_limit;
	} else if ((fw = tr->forward(tr_conn, p, st.addr % PAGE, st.size, st.value)) < 0) {
		lost("a forwarded store failed");
	} else if (!fw) {
		why = &fwd.fb_asleep;
	} else {
		fwd_cnt[p]++;
	}
	lock_release();
	if (why) {
		stat_add(why, 1);
		return 0;
	}
	g[UC_RIP] += st.len;
	stat_add(&fwd.forwarded, 1);
	return 1;
}

/*
 * With DMA fetches this calls the transport library from a signal handler,
 * which is not async-signal-safe. That holds up because the interrupted code
 * is always an access to the region, never the transport or malloc.
 */
static void sigbus_handler(int sig, siginfo_t *si, void *ctx)
{
	uint64_t t0 = tick();
	int saved_errno = errno;
	uintptr_t a = (uintptr_t)si->si_addr;

	(void)sig;
	if (a - (uintptr_t)region >= (size_t)PAGE * npages) {
		/* Not ours: return so the access re-raises and kills us. */
		signal(SIGBUS, SIG_DFL);
		return;
	}
	if (forward_on && try_forward(ctx, a, (a - (uintptr_t)region) / PAGE)) {
		errno = saved_errno;
		return;
	}
	serve((a - (uintptr_t)region) / PAGE, t0);
	errno = saved_errno;
}

/* How long a sleeping handler goes without noticing swap_stop. */
#define STOP_POLL_MS 10

/*
 * Whether a thread has been idle for idle_ns. *since is 0 after work; the
 * first call after that starts the clock, keeping it off the fault path.
 */
static int idle_over(uint64_t *since, uint64_t idle_ns)
{
	uint64_t now;

	if (!idle_ns)
		return 0;
	now = now_ns();
	if (!*since)
		*since = now;
	return now - *since >= idle_ns;
}

static void *handler(void *cpu)
{
	struct uffd_msg msg;
	struct pollfd pfd = { .fd = uffd, .events = POLLIN };
	uint64_t idle_ns = (uint64_t)idle_us * 1000, since = 0;

	pin((int)(intptr_t)cpu);
	while (!__atomic_load_n(&stop, __ATOMIC_RELAXED)) {
		ssize_t n = read(uffd, &msg, sizeof(msg));
		uint64_t t_read;

		if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
			if (idle_over(&since, idle_ns))
				poll(&pfd, 1, STOP_POLL_MS);
			else
				_mm_pause();
			continue;
		}
		if (n < 0)
			err(1, "read from userfaultfd");
		t_read = tick();
		if (n != sizeof(msg) || msg.event != UFFD_EVENT_PAGEFAULT)
			errx(1, "unexpected message from userfaultfd");
		if (msg.arg.pagefault.address - (uintptr_t)stage < (size_t)PAGE * STAGE_SLOTS)
			errx(1, "fault in the staging area");
		serve((msg.arg.pagefault.address - (uintptr_t)region) / PAGE, t_read);
		since = 0;
	}
	return NULL;
}

/*
 * Sleeps until a fault takes budget or swap_stop. Called with nothing held.
 *
 * No lost wake-ups: the sleeper sets evictor_asleep, then takes the lock to
 * check the condition; a waker changes it (cnt.fetching in serve) under the
 * lock, then reads the flag. If the waker's critical section is first, the
 * sleeper sees the change. If the sleeper's is first, its flag store precedes
 * the waker's lock, so the waker sees the flag and wakes it. The lock supplies
 * the fences.
 * The waker clears the flag before FUTEX_WAKE, and FUTEX_WAIT sleeps only
 * while the flag is still 1 (checked by the kernel), so an early wake makes
 * the wait return at once. swap_stop sets stop and then acts as a waker; stop
 * is read here with seq_cst, like the flag.
 */
static void evictor_sleep(void)
{
	int need;

	__atomic_store_n(&evictor_asleep.v, 1, __ATOMIC_SEQ_CST);
	lock_acquire();
	need = evict_wanted();
	lock_release();
	if (!need && !__atomic_load_n(&stop, __ATOMIC_SEQ_CST))
		futex(&evictor_asleep.v, FUTEX_WAIT, 1);
	__atomic_store_n(&evictor_asleep.v, 0, __ATOMIC_RELAXED);
}

static void *evictor(void *cpu)
{
	uint64_t idle_ns = (uint64_t)idle_us * 1000, since = 0;
	unsigned spins = 0;

	pin((int)(intptr_t)cpu);
	while (!__atomic_load_n(&stop, __ATOMIC_RELAXED)) {
		if (!evict_wanted()) {
			if (++spins % 64 == 0 && idle_over(&since, idle_ns)) {
				evictor_sleep();
				since = 0;
			} else {
				_mm_pause();
			}
			continue;
		}
		lock_acquire();
		if (evict_wanted())
			evict_step(0);
		lock_release();
		since = 0;
	}
	return NULL;
}

static void uffd_start(void)
{
	struct uffdio_api api = {
		.api = UFFD_API,
		.features = UFFD_FEATURE_MOVE | (sigbus ? UFFD_FEATURE_SIGBUS : 0),
	};
	struct uffdio_register reg = {
		.range = { (uintptr_t)region, (uint64_t)PAGE * npages },
		.mode = UFFDIO_REGISTER_MODE_MISSING,
	};
	struct uffdio_register stage_reg = {
		.range = { (uintptr_t)stage, (uint64_t)PAGE * STAGE_SLOTS },
		.mode = UFFDIO_REGISTER_MODE_MISSING,
	};

	/* UFFD_USER_MODE_ONLY works with vm.unprivileged_userfaultfd = 0. */
	uffd = syscall(SYS_userfaultfd, O_CLOEXEC | O_NONBLOCK | UFFD_USER_MODE_ONLY);
	if (uffd < 0)
		err(1, "userfaultfd");
	if (ioctl(uffd, UFFDIO_API, &api) || ioctl(uffd, UFFDIO_REGISTER, &reg) ||
	    ioctl(uffd, UFFDIO_REGISTER, &stage_reg))
		err(1, "userfaultfd setup");
	state = calloc(npages, 1);
	fifo = malloc(sizeof(*fifo) * max_resident);
	pfifo = malloc(sizeof(*pfifo) * max_resident);
	if (ghost) {
		ghost_d = max_resident / 2;
		prot_cap = max_resident / 2;
		stamp = calloc(npages, sizeof(*stamp));
	}
	if (!state || !fifo || !pfifo || (ghost && !stamp))
		err(1, "malloc");
	if (zero_start)
		memset(state, ZERO, npages);
	for (unsigned s = 0; s < STAGE_SLOTS; s++)
		slot_page[s] = NO_PAGE;
	if (sigbus) {
		struct sigaction sa = { .sa_sigaction = sigbus_handler, .sa_flags = SA_SIGINFO };

		copy_mode = UFFDIO_COPY_MODE_DONTWAKE;
		move_mode = UFFDIO_MOVE_MODE_DONTWAKE;
		sigemptyset(&sa.sa_mask);
		if (sigaction(SIGBUS, &sa, NULL))
			err(1, "sigaction");
	}
}

/* Whether every page of the ranges is RESIDENT; takes the state lock. */
int swap_resident(const struct page_range *r, unsigned n)
{
	int ok = 1;

	lock_acquire();
	for (unsigned i = 0; ok && i < n; i++)
		for (uint32_t p = r[i].first; p < r[i].end; p++)
			if (state[p] != RESIDENT) {
				ok = 0;
				break;
			}
	lock_release();
	return ok;
}

void swap_check(unsigned nthreads)
{
	/*
	 * Otherwise a fault could find nothing to evict, every page being
	 * staged, fetching or pinned: each thread may fetch ahead pages and
	 * pin pin_pages at once. A thread waiting for a fetch slot already
	 * holds its pages, so slots add nothing.
	 */
	uint64_t need;

	if (!nthreads)
		errx(1, "threads must be at least 1");
	if (!fetch_slots || fetch_slots > FETCH_SLOTS_MAX)
		errx(1, "fetch slots must be 1 to %d", FETCH_SLOTS_MAX);
	need = (uint64_t)reserve + (uint64_t)nthreads * (ahead + pin_pages) + RELEASE_BATCH;
	pin_threads = nthreads;
	if ((uint64_t)max_resident < need)
		errx(1, "resident pages (-resident, USWAP_RESIDENT) must be at least "
		     "reserve %u + threads %u * (ahead %u + %u pinned) + %d = %llu",
		     reserve, nthreads, ahead, pin_pages, RELEASE_BATCH,
		     (unsigned long long)need);
}

static pthread_t handler_thread, evictor_thread;

void swap_start(int handler_cpu, int evictor_cpu)
{
	int rc;

	/* UFFDIO_MOVE needs the slots to be anonymous 4 KiB pages too. */
	stage = mmap(NULL, (size_t)PAGE * STAGE_SLOTS, PROT_READ | PROT_WRITE,
		     MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (stage == MAP_FAILED)
		err(1, "mmap");
	madvise(stage, (size_t)PAGE * STAGE_SLOTS, MADV_NOHUGEPAGE);
	uffd_start();
	rc = sigbus ? 0 : pthread_create(&handler_thread, NULL, handler, (void *)(intptr_t)handler_cpu);
	if (!rc && reserve)
		rc = pthread_create(&evictor_thread, NULL, evictor, (void *)(intptr_t)evictor_cpu);
	if (rc)
		errx(1, "pthread_create: %s", strerror(rc));
}

void swap_stop(void)
{
	__atomic_store_n(&stop, 1, __ATOMIC_SEQ_CST);
	if (!sigbus)
		pthread_join(handler_thread, NULL);
	if (reserve) {
		if (__atomic_exchange_n(&evictor_asleep.v, 0, __ATOMIC_SEQ_CST))
			futex(&evictor_asleep.v, FUTEX_WAKE, 1);
		pthread_join(evictor_thread, NULL);
	}
	close(uffd);
	munmap(stage, (size_t)PAGE * STAGE_SLOTS);
	free(state);
	free(fifo);
	free(pfifo);
	free(stamp);
	for (unsigned i = nstop; i--;)
		stop_hook[i]();
}
