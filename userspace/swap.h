/* SPDX-License-Identifier: Apache-2.0 */
/* The swap core: see swap.c. */
#ifndef SWAP_H
#define SWAP_H

#include "transport.h"

/*
 * Written by the servers, read by the application: accessed atomically.
 * All fields are uint64_t; stats_now treats the struct as an array.
 * The *_ns fields are only kept while swap_timing is set.
 */
struct stats {
	uint64_t faults, fetched, evict_ns, fetch_ns, map_ns, victim_hits,
		inline_evicts, waits, zero_fills;
	/* Contended waits only; lock_max_ns is a maximum, not a sum. */
	uint64_t lock_wait_ns, lock_max_ns, fetch_wait_ns;
};
_Static_assert(sizeof(struct stats) % 8 == 0, "struct stats is all uint64_t");

/*
 * Timestamps of the latest fault, kept only with swap_timing. The server
 * stores them (relaxed atomics) before mapping the page, so the woken
 * application sees them once seq changes; it cannot fault again, and so
 * cannot make the server rewrite them, before it has read them.
 */
struct rec {
	uint64_t seq, page, t_read, t_evicted, t_fetched;
};

/*
 * To swap a region: map it (anonymous, 4 KiB pages), set region, npages,
 * max_resident, ahead, reserve and sigbus, set tr and call tr->open, then
 * swap_start. ahead is the largest readahead window; each sequential stream
 * grows its own from 1. The evictor and handler thread spin for idle_us
 * (0: forever) without work, then sleep.
 */
extern uint8_t *region;
extern unsigned npages, max_resident, reserve, ahead, idle_us;
extern int fetch_dma, sigbus;
/* Before swap_start: 1 (default) is the refault-distance policy, 0 FIFO. */
extern int ghost;
/* Before swap_start: pages start unwritten, zero-filled on first touch. */
extern int zero_start;
/* Before swap_start: time faults (*_ns stats, lock waits, struct rec). */
extern int swap_timing;

/*
 * Exits if max_resident is too small for reserve, ahead, pins and nthreads,
 * or fetch_slots is out of range. Slots add nothing to the budget. Set
 * fetch_slots (transport.h) first: more than 1 only helps with sigbus, where
 * every faulting thread fetches; with a handler thread it is 1.
 */
void swap_check(unsigned nthreads);

/*
 * Pins (pin.c): a thread about to make a system call on region memory pins
 * the ranges it passes, so the evictor leaves them resident until it unpins.
 * pin_pages is the most pages one thread pins at once (0: never pins);
 * swap_check sets pin_threads, the number of threads that may pin.
 */
#define PIN_RANGES 16
struct page_range {
	uint32_t first, end; /* pages [first, end) */
};
extern unsigned pin_pages, pin_threads;
extern uint64_t pin_skips; /* victims skipped because they were pinned */
void swap_pin(const struct page_range *r, unsigned n);
void swap_unpin(void);
int pin_hit(uint32_t page); /* evictor, state lock held: is it pinned? */
int swap_resident(const struct page_range *r, unsigned n); /* all RESIDENT? */
/* Registers the region; starts the handler (unless sigbus) and evictor (if
 * reserve) on these CPUs. */
void swap_start(int handler_cpu, int evictor_cpu);
void swap_stop(void);
/*
 * dlopens a plugin (plugin.h) and runs its init. Call it once per plugin, at
 * most MAX_PLUGINS times, after npages and lost_ms are set and before
 * tr->open (the plugin may wrap tr), swap_forward and swap_start.
 */
#define MAX_PLUGINS 4
void swap_plugin(const char *path);
/*
 * Writes every put also to an unnamed file in dir, and carries on from it if
 * the donor is lost. Call it after every swap_plugin, so that it wraps what
 * they produced, and before tr->open.
 */
void swap_backup(const char *dir);

/*
 * Write forwarding (needs sigbus): a whitelisted store (see emul.h) to a
 * REMOTE page is appended to the donor's log instead of fetching the page.
 * Call swap_forward(1) after tr->open, before the first fault.
 */
struct fwd_stats {
	/* forwarded stores, then normal-path faults by reason */
	uint64_t forwarded, fb_notwrite, fb_decode, fb_addr, fb_state, fb_asleep, fb_limit;
};
_Static_assert(sizeof(struct fwd_stats) % 8 == 0, "struct fwd_stats is all uint64_t");
void swap_forward(int on);
struct fwd_stats fwd_stats_now(void);

static inline uint8_t *page_addr(uint32_t p)
{
	return region + (size_t)PAGE * p;
}

struct rec *rec_cur(void);
struct stats stats_now(void);
void stats_reset_max(void);

/*
 * Page counts for monitoring, read without the state lock: each field is
 * exact but the three may not be from one instant. evictions is 32 bits and
 * wraps.
 */
struct gauges {
	uint64_t resident, staged, evictions;
};
struct gauges swap_gauges(void);

/*
 * Runs the plugins' metrics hooks in turn, each into the rest of buf; returns
 * the bytes written. Called only from prom.c's thread.
 */
size_t swap_metrics(char *buf, size_t size, int pid);

/*
 * prom.c: a thread that writes the counters above to DIR/uswap-PID.prom
 * (node_exporter textfile format) every sec seconds; prom_stop removes the
 * file. transport labels uswap_info. The thread uses raw system calls and
 * takes no lock, so it cannot re-enter libuswap's interposed calls.
 */
void prom_start(const char *dir, unsigned sec, const char *transport);
void prom_stop(void);

#endif
