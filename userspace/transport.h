/* SPDX-License-Identifier: Apache-2.0 */
/*
 * transport: how the swap core reaches the donor's memory, plus helpers
 * (util.c) shared by all programs. Point tr at a transport before swap_start.
 * open returns the connection, passed to the other ops as c; they report a
 * lost donor rather than exit, so the core or a wrapping plugin can decide.
 */
#ifndef TRANSPORT_H
#define TRANSPORT_H

#include <err.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#define PAGE          4096
#define MAX_BATCH     16
#define FETCH_SLOTS_MAX 8 /* fetches in flight, see fetch_slots */
#define DONOR_TIMEOUT 600 /* seconds */
#define NSEC_PER_SEC  1000000000ull
#define IDLE_US       1000 /* spin time before a server thread sleeps */
#define LOST_MS       1000 /* default for lost_ms */

struct transport {
	const char *name;
	/*
	 * donor is transport-specific (NTB: NODE[:INST]). Exits on error. A
	 * process may hold several connections, to different donors; NTB
	 * refuses a second one to the same instance.
	 */
	void *(*open)(const char *donor, unsigned pages);
	/*
	 * Closes c, even if its donor is lost: it releases what it can, warns
	 * of what fails and returns, rather than exit. It does not wait for
	 * other threads: every other call on c must have returned and none may
	 * start (NTB unmaps the donor's memory and frees c). A plugin that drops
	 * a dead donor stops routing to it first.
	 */
	void (*close)(void *c);
	/*
	 * Fetches k <= MAX_BATCH pages, returned as k consecutive pages valid
	 * until the next fetch on the same slot. slot < fetch_slots names one
	 * of the fetches that may be in flight: the caller owns it from the
	 * call until it has used the pages, and never shares it. Different
	 * slots run on different threads at once. NULL: donor lost.
	 */
	const uint8_t *(*fetch)(void *c, unsigned slot, const uint32_t *pg, unsigned k);
	/* Writes one evicted page; any thread, no lock. 0, or -1: lost. */
	int (*put)(void *c, uint32_t pg, const uint8_t *src);
	/* Make every earlier put visible to later fetches. 0, or -1: lost. */
	int (*flush)(void *c);
	/* 1: store appended, ordered before later fetches. 0: declined, caller
	 * fetches instead. -1: lost. */
	int (*forward)(void *c, uint32_t pg, unsigned off, unsigned len, uint64_t value);
	/* The donor's loop: serve client until it is done. */
	int (*serve)(const char *client, unsigned pages, unsigned timeout_s);
	/*
	 * Opens another connection to a donor, or returns NULL on any failure
	 * without exiting. NULL pointer: this transport cannot (rdma). Callable
	 * while the client runs, from a plugin's thread. Never close the result
	 * of a donor that may be live: a tcp or NTB donor takes that as a clean
	 * quit.
	 */
	void *(*try_open)(const char *donor, unsigned pages);
};

extern const struct transport *tr; /* set before swap_start */
extern void *tr_conn; /* what tr->open returned */
extern const struct transport ntb, tcp, rdma; /* ntb needs SISCI, rdma needs RDMA */
extern const struct transport file; /* donor is a directory; no donor to serve */
/* A transport that also writes every put to a file in dir and, once the donor is lost, serves from it. */
const struct transport *backup_wrap(const struct transport *inner, const char *dir);
/* A donor silent this long is lost. Set before tr->open. */
extern unsigned lost_ms;
/*
 * Fetches in flight at once, 1 to FETCH_SLOTS_MAX. Set before tr->open, which
 * sizes its buffers and tells the donor. swap_check only validates it; uswap
 * and libuswap set it.
 */
extern unsigned fetch_slots;
extern unsigned donor_bw_mbit; /* TCP donor limit in Mbit/s; 0 = none */
extern unsigned donor_idle_us; /* NTB donor spins this long, then sleeps */
extern int ring_mode; /* NTB: puts go through a ring the donor applies to private memory (fabric.h) */

const struct transport *transport_find(const char *name); /* NULL if unknown */

uint64_t now_ns(void);
void warm_up(void);
void pin(int cpu);
unsigned parse_uint(const char *opt, const char *s);

uint64_t pattern(uint64_t page, uint64_t word, uint64_t tag);
void fill(volatile void *dst, uint64_t page, uint64_t tag);
int verify(const volatile void *src, uint64_t page, uint64_t tag);
void sort_u64(uint64_t *v, size_t n);
double pct(const uint64_t *sorted_ns, size_t n, double q);
void print_cdf(const char *label, const uint64_t *sorted_ns, size_t n);

#endif
