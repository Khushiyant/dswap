/* SPDX-License-Identifier: Apache-2.0 */
/*
 * plugin.h: the ABI between the swap core and a plugin, a shared object that
 * transforms pages on their way to and from the donor (e.g. encryption) or
 * wraps the transport (e.g. a second copy). Include only this header (it
 * pulls in swap.h and transport.h); build with -shared -fPIC and load with
 * uswap -plugin PATH or USWAP_PLUGIN=PATH.
 *
 * Plugins compose: repeat -plugin, or USWAP_PLUGIN=a.so:b.so. Each init gets
 * a zeroed struct dswap_hooks and the core merges them. At most one plugin
 * may set page_out or page_in; no_forward is OR-ed; donor_lost and stop are
 * all called (stop in reverse order). Each wrap sees the transport produced
 * by the plugins loaded before it.
 *
 * Struct layouts do not change within one DSWAP_ABI. host->abi is the
 * core's; init must return nonzero if it differs from the DSWAP_ABI the
 * plugin was built with. ABI 4: page_in and transport fetch take a slot,
 * and several fetches run at once.
 *
 * Signal safety: with -sigbus (always in libuswap) page_in and page_out run
 * in the SIGBUS handler on the faulting thread's stack. They must not call
 * malloc or free, take a lock, or touch lazily allocated thread-local
 * storage (__thread variables in dlopen'ed objects are). Allocate everything
 * in dswap_plugin_init. page_out and page_in may run on several threads at
 * once; page_in never runs twice at once for one slot.
 */
#ifndef PLUGIN_H
#define PLUGIN_H

#include "swap.h"

#define DSWAP_ABI 4

struct dswap_hooks {
	/*
	 * Evictor or faulting thread, state lock dropped. Returns the 4 KiB to
	 * send: scratch (4 KiB of the caller's stack), or plain if unchanged.
	 * Pages hit again in the stage do not come through here.
	 */
	const uint8_t *(*page_out)(uint32_t pg, const uint8_t *plain, uint8_t *scratch);
	/*
	 * Faulting thread, owning slot (< host->fetch_slots). pg and land are
	 * tr->fetch's: k <= MAX_BATCH consecutive pages. Returns k consecutive
	 * pages to map, valid until the next page_in on the same slot (keep a
	 * buffer per slot). land may be donor-written memory (NTB): never
	 * transform it in place. Pages that never went through page_out (the
	 * donor starts out holding every page) must be passed through unchanged.
	 */
	const uint8_t *(*page_in)(unsigned slot, const uint32_t *pg, unsigned k,
				  const uint8_t *land);
	/*
	 * Donor lost, process about to exit. May be NULL. Called once, on any
	 * thread, without a slot, while other threads may be inside page_in.
	 * Must not call fetch_get: the slot holders never return it.
	 */
	void (*donor_lost)(const char *why);
	/* Called from swap_stop: release what init took. May be NULL. */
	void (*stop)(void);
	/*
	 * Set if applying a store to the bytes page_out sent would corrupt the
	 * page (the donor applies forwarded stores to what it holds). The core
	 * then never forwards.
	 */
	int no_forward;
	/*
	 * Called before the connection is opened. The core uses the returned
	 * transport in place of inner. Its ops follow transport.h; open calls
	 * inner->open (and may open others), and a lost donor makes the core
	 * exit. fetch, put and flush run in the SIGBUS handler under the rules
	 * above. May be NULL.
	 */
	const struct transport *(*wrap)(const struct transport *inner);
	/*
	 * With -stats DIR (USWAP_STATS) only, from the thread that writes the
	 * .prom file, never a handler. Write Prometheus text (HELP, TYPE and
	 * samples) into buf and return the bytes written, at most size. Every
	 * sample must carry pid="<pid>", or the collector rejects the series
	 * as duplicated across files. May be NULL.
	 */
	size_t (*metrics)(char *buf, size_t size, int pid);
};

struct dswap_host {
	unsigned abi, npages;
	struct stats (*stats_now)(void);
	struct fwd_stats (*fwd_stats_now)(void);
	/* A transport by name ("ntb" if built in, "tcp"), or NULL. */
	const struct transport *(*transport)(const char *name);
	unsigned lost_ms; /* a silent donor is lost after this */
	unsigned fetch_slots; /* slots 0 .. fetch_slots - 1 */
	/*
	 * Claim a fetch slot (spins until one is free) for a fetch of your own
	 * outside the core's, and release it. Hold it for nothing else, and
	 * never touch the region meanwhile.
	 */
	unsigned (*fetch_get)(void);
	void (*fetch_put)(unsigned slot);
};

/* The one symbol a plugin exports. Returns 0, or nonzero to refuse to run. */
int dswap_plugin_init(const struct dswap_host *host, struct dswap_hooks *hooks);

#endif
