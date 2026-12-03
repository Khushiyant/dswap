// SPDX-License-Identifier: Apache-2.0
#define _GNU_SOURCE
#include <immintrin.h>
#include <pthread.h>
#include <stdalign.h>
#include <stdarg.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#include "fabric.h"

#define MAX_VEC 16
#define RETRIGGER_NS 20000ull /* a push this slow may have missed the wakeup */
#define DONOR_WAKE_MS 10      /* backstop against a missed wakeup */
/* Waits while connecting; the donor fills its pages before it answers. */
#define OPEN_NS      (30 * NSEC_PER_SEC) /* fabric_open, besides the fill */
#define TRY_OPEN_NS  (5 * NSEC_PER_SEC)  /* fabric_try_open, besides the fill */
#define FILL_BPS     (256ull << 20)      /* a floor for the donor's fill rate */
#define SEQ_WAIT_NS  NSEC_PER_SEC        /* the map's errors to clear */
#define DROP_NS      (5 * NSEC_PER_SEC)  /* a peer to let go of a segment or interrupt */
#define TRY_DROP_NS  NSEC_PER_SEC        /* the same, after a failed open */
#define TOKEN_WAIT_NS NSEC_PER_SEC       /* a client to name its attempt */
#define READY_SPINS  2000                /* polls of the donor's ready before sleeping */
#define RING_BURST   8                   /* ring slots a donor applies between looks at the requests */
#define RING_WAIT_NS NSEC_PER_SEC        /* a slot a request promised, to appear */

_Static_assert(MAX_BATCH <= MAX_VEC, "dma_vec's vector is too short");

__thread sci_error_t sci_err;
unsigned bg_pages;
const struct ring_source *ring_src = &ring_unicast;

/* True once limit_ns has passed; the first sampled check starts the clock. */
static int spin_late(uint64_t *start, unsigned *spins, uint64_t limit_ns)
{
	if (++*spins % 4096 == 0) {
		uint64_t now = now_ns();

		if (!*start)
			*start = now;
		else if (now - *start > limit_ns)
			return 1;
	}
	_mm_pause();
	return 0;
}

static uint64_t lost_ns(void)
{
	return (uint64_t)lost_ms * 1000000;
}

static size_t log_off(unsigned pages)
{
	return roff(pages + bg_pages);
}

static size_t donor_size(unsigned pages)
{
	return log_off(pages) + (size_t)PAGE * LOG_PAGES;
}

static uint64_t log_applied; /* the donor's, for its exit line */

/* What a donor serves: its pages, and the ctrl pages of both sides. */
struct donor {
	volatile uint8_t *mem;  /* exported: ctrl page, then the log, or in ring mode the ring */
	uint8_t *region;        /* page pg at region + pg * PAGE: inside mem, or private in ring mode */
	struct ctrl *mine, *theirs;
	unsigned pages, me;     /* me: this node, which a slot's dst may name */
	struct ring ring;       /* ring.slot is NULL without -ring */
	uint64_t rnext;         /* next ring seq to apply */
	uint64_t consumed;      /* log entries applied */
};

/*
 * Apply the log up to the client's head and publish log_done. Posted writes
 * arrive in order, so once the caller has seen a request word, every entry
 * appended before it is visible here.
 */
static void log_drain(struct donor *d)
{
	uint64_t head = __atomic_load_n(&d->mine->log_head, __ATOMIC_ACQUIRE), consumed = d->consumed;

	if (head == consumed)
		return;
	if (head - consumed > LOG_ENTRIES)
		errx(1, "log overrun: head %llu, consumed %llu", (unsigned long long)head,
		     (unsigned long long)consumed);
	for (; consumed != head; consumed++) {
		volatile uint64_t *e = (volatile uint64_t *)(d->mem + log_off(d->pages) +
							     consumed % LOG_ENTRIES * sizeof(struct log_ent));
		uint64_t w0 = e[0], value = e[1], w2 = e[2];
		uint32_t seq = w0, pg = w0 >> 32;
		unsigned off = w2 & 0xffff, len = w2 >> 16 & 0xffff;

		if (seq != (uint32_t)(consumed + 1) || pg >= d->pages || !len || len > 8 || off + len > PAGE)
			errx(1, "bad log entry %llu: seq %u page %u off %u len %u",
			     (unsigned long long)consumed, seq, pg, off, len);
		memcpy(d->region + (size_t)pg * PAGE + off, &value, len); /* x86 */
	}
	d->consumed = consumed;
	log_applied = consumed;
	d->theirs->log_done = consumed;
	_mm_sfence();
}

/*
 * Applies up to burst ring slots, not past seq upto, and publishes ring_done
 * (the client's put waits on it). Returns how many. The slots were written,
 * sfenced and given their seq by a client whose later writes reach us after
 * them, so a slot a request or the client's flush promises is there once the
 * request word or the tail is seen.
 */
static unsigned ring_apply(struct donor *d, uint64_t upto, unsigned burst)
{
	int n = ring_consume(&d->ring, &d->rnext, upto, burst, d->me, d->region, d->pages);

	if (n < 0)
		errx(1, "ring: %s at seq %llu", n == RING_OVERRUN ?
		     "the client wrote over a slot not yet applied" :
		     "a slot that cannot be applied", (unsigned long long)d->rnext);
	if (n) {
		__atomic_store_n(&d->theirs->ring_done.v, d->rnext - 1, __ATOMIC_RELEASE);
		_mm_sfence();
	}
	return n;
}

/* Applies the ring through seq upto, which a request promises is there. */
static void ring_catch_up(struct donor *d, uint64_t upto)
{
	uint64_t start = 0;
	unsigned spins = 0;

	while (d->rnext <= upto)
		if (!ring_apply(d, upto, RING_SLOTS) && spin_late(&start, &spins, RING_WAIT_NS))
			errx(1, "ring: seq %llu, named by a request, never arrived",
			     (unsigned long long)d->rnext);
}

/*
 * Connects to a segment, retrying for limit_ns. Returns the SISCI error. With
 * a callback, SISCI calls it on a thread of its own for the connection's
 * events, until it returns SCI_CALLBACK_CANCEL.
 */
static sci_error_t connect_try(sci_desc_t sd, sci_remote_segment_t *seg,
			       unsigned node, unsigned id, uint64_t limit_ns,
			       sci_cb_remote_segment_t cb, void *arg)
{
	uint64_t start = now_ns();
	sci_error_t e;

	for (;;) {
		SCIConnectSegment(sd, seg, node, id, ADAPTER, cb, arg,
				  SCI_INFINITE_TIMEOUT, cb ? SCI_FLAG_USE_CALLBACK : 0, &e);
		if (e == SCI_ERR_OK || now_ns() - start > limit_ns)
			return e;
		usleep(100000);
	}
}

void connect_retry(sci_desc_t sd, sci_remote_segment_t *seg,
			  unsigned node, unsigned id)
{
	if (connect_try(sd, seg, node, id, OPEN_NS, NULL, NULL) != SCI_ERR_OK)
		errx(1, "no segment 0x%x on node %u after %u s", id, node,
		     (unsigned)(OPEN_NS / NSEC_PER_SEC));
}

/* This host's node ID: SISCI segment IDs name the peer, see ntbid.h. */
static sci_error_t local_node_try(unsigned *id)
{
	sci_error_t e;

	SCIGetLocalNodeId(ADAPTER, id, 0, &e);
	return e;
}

unsigned local_node(void)
{
	unsigned id = 0;

	SCI(SCIGetLocalNodeId(ADAPTER, &id, 0, &sci_err));
	return id;
}

/*
 * Local segment of size bytes, zeroed, and available if avail. Returns the
 * SISCI error; on one, nothing is left behind.
 */
static sci_error_t segment_try(sci_desc_t sd, sci_local_segment_t *seg, sci_map_t *map,
			       unsigned id, size_t size, unsigned flags, int avail,
			       volatile uint8_t **mem)
{
	sci_error_t e, ignored;
	volatile uint8_t *m;

	SCICreateSegment(sd, seg, id, size, NULL, NULL, flags, &e);
	if (e != SCI_ERR_OK)
		return e;
	m = SCIMapLocalSegment(*seg, map, 0, size, NULL, 0, &e);
	if (e != SCI_ERR_OK)
		goto remove;
	memset((void *)m, 0, size);
	SCIPrepareSegment(*seg, ADAPTER, 0, &e);
	if (e != SCI_ERR_OK)
		goto unmap;
	if (avail) {
		SCISetSegmentAvailable(*seg, ADAPTER, 0, &e);
		if (e != SCI_ERR_OK)
			goto unmap;
	}
	*mem = m;
	return SCI_ERR_OK;
unmap:
	SCIUnmapSegment(*map, 0, &ignored);
remove:
	SCIRemoveSegment(*seg, 0, &ignored);
	return e;
}

volatile uint8_t *segment_create(sci_desc_t sd, sci_local_segment_t *seg,
				 sci_map_t *map, unsigned id, unsigned inst,
				 size_t size, unsigned flags)
{
	volatile uint8_t *mem;
	sci_error_t e = segment_try(sd, seg, map, id, size, flags, 1, &mem);

	if (e == SCI_ERR_SEGMENTID_USED)
		errx(1, "instance %u is in use on this host", inst);
	if (e != SCI_ERR_OK)
		errx(1, "segment 0x%x: %s (0x%x)", id, SCIGetErrorString(e), e);
	return mem;
}

/*
 * Removal fails with BUSY while the peer is connected, and Dolphin 5.25 has no
 * SCIWaitForLocalSegmentEvent, so poll for up to limit_ns. Returns the
 * removal's result, and in *first the first earlier error, if any, which does
 * not stop the removal. An unavailable segment need not be made so.
 */
static sci_error_t segment_drop(sci_local_segment_t seg, sci_map_t map, int avail,
				uint64_t limit_ns, sci_error_t *first)
{
	uint64_t start = now_ns();
	sci_error_t e;

	*first = SCI_ERR_OK;
	if (avail)
		SCISetSegmentUnavailable(seg, ADAPTER, 0, first);
	SCIUnmapSegment(map, 0, &e);
	if (*first == SCI_ERR_OK)
		*first = e;
	for (;;) {
		SCIRemoveSegment(seg, 0, &e);
		if (e != SCI_ERR_BUSY || now_ns() - start > limit_ns)
			return e;
		usleep(10000);
	}
}

void segment_destroy(sci_local_segment_t seg, sci_map_t map)
{
	sci_error_t first, e = segment_drop(seg, map, 1, DROP_NS, &first);

	if (first != SCI_ERR_OK)
		errx(1, "segment: %s (0x%x)", SCIGetErrorString(first), first);
	if (e == SCI_ERR_BUSY)
		errx(1, "segment still in use after %u s", (unsigned)(DROP_NS / NSEC_PER_SEC));
	if (e != SCI_ERR_OK)
		errx(1, "SCIRemoveSegment: %s (0x%x)", SCIGetErrorString(e), e);
}

/* Whether any slot has a request not yet served, or the log or ring has entries. */
static int pending(const struct donor *d, const uint32_t *last, unsigned ns)
{
	for (unsigned s = 0; s < ns; s++)
		if ((__atomic_load_n(&d->mine->slot[s].req, __ATOMIC_ACQUIRE) >> REQ_SEQ_SHIFT) !=
		    last[s])
			return 1;
	return d->mine->log_head != d->consumed || (d->ring.slot && ring_ready(&d->ring, d->rnext));
}

/*
 * Serve one request on slot s. Ordering, for every slot at once: the client's
 * writes are posted and reach us in order. It writes list[s], sfence, req[s],
 * so list[] is visible once we see the request; the log entries it appended
 * (and sfenced) under the swap lock before it claimed the page are visible
 * once we read log_head after the request, so log_drain runs first. In ring
 * mode it writes need[s] and sfences before the request, and every put that
 * could matter to the page is in the ring through need[s]: we apply the ring
 * to it before the copy, so a fetch never reads a page whose put is still in
 * the ring. We copy the pages to the slot's own landing pages, sfence, then
 * write done[s]; the client reads its pages only after it sees done[s]. A slot
 * has one owner at a time (the client's slot bitmap, acquire and release),
 * slots share no word, and the client puts a page before it can be fetched,
 * so the order of requests on different slots does not matter.
 */
static unsigned serve_one(struct donor *d, volatile uint8_t *cmem, unsigned s, uint64_t req)
{
	uint32_t seq = req >> REQ_SEQ_SHIFT, k = req >> REQ_K_SHIFT & REQ_K_MASK;

	log_drain(d);
	if (d->ring.slot) {
		uint64_t need = __atomic_load_n(&d->mine->need[s].v, __ATOMIC_ACQUIRE);

		if (need >= d->rnext)
			ring_catch_up(d, need);
	}
	if (k == 0 || k > MAX_BATCH)
		errx(1, "request for %u pages", k);
	for (uint32_t j = 0; j < k; j++) {
		uint32_t pg = k == 1 ? (uint32_t)req : d->mine->slot[s].list[j];

		if (pg >= d->pages)
			errx(1, "request for page %u of %u", pg, d->pages);
		memcpy((void *)(cmem + loff(s * MAX_BATCH + j)), d->region + (size_t)pg * PAGE, PAGE);
	}
	_mm_sfence(); /* pages land before the completion word */
	d->theirs->done[s].v = seq;
	_mm_sfence();
	return k;
}

/* The client is done once its quit is this connection's token, not a stale one. */
static unsigned serve_pushes(struct donor *d, struct ring_map *rm, volatile uint8_t *cmem,
			     unsigned timeout_s, sci_local_interrupt_t intr, uint64_t token)
{
	struct ctrl *mine = d->mine, *theirs = d->theirs;
	uint64_t deadline = now_ns() + timeout_s * NSEC_PER_SEC;
	uint64_t idle_ns = (uint64_t)donor_idle_us * 1000, busy = now_ns();
	uint32_t last[FETCH_SLOTS_MAX] = { 0 };
	unsigned spins = 0, pushed = 0, ns;

	/* The client says how many slots it uses before its first request. */
	while (!(ns = __atomic_load_n(&mine->nslots, __ATOMIC_ACQUIRE)) && mine->quit != token) {
		if (++spins % 65536 == 0 && now_ns() > deadline)
			errx(1, "donor timed out");
		_mm_pause();
	}
	if (ns > FETCH_SLOTS_MAX)
		errx(1, "client wants %u fetch slots, at most %d", ns, FETCH_SLOTS_MAX);
	/* Nothing has been applied or published yet, so rnext may start anywhere. */
	if (d->ring.slot && ring_src->donor_first && !(d->rnext = ring_src->donor_first(rm, d->mem)))
		errx(1, "the %s ring gave no first seq", ring_src->name);

	while (mine->quit != token) {
		int served = 0;

		for (unsigned s = 0; s < ns; s++) {
			uint64_t req = __atomic_load_n(&mine->slot[s].req, __ATOMIC_ACQUIRE);

			if ((req >> REQ_SEQ_SHIFT) == last[s])
				continue;
			last[s] = req >> REQ_SEQ_SHIFT;
			pushed += serve_one(d, cmem, s, req);
			served = 1;
		}
		/* A burst between looks at the requests, which are the clients' wait. */
		if (d->ring.slot && ring_apply(d, UINT64_MAX, RING_BURST))
			served = 1;
		if (served) {
			busy = now_ns();
			continue;
		}
		if (mine->log_head != d->consumed) {
			log_drain(d);
			busy = now_ns();
			continue;
		}
		if (++spins % 65536 == 0 && now_ns() > deadline)
			errx(1, "donor timed out");
		if (!idle_ns || spins % 64 || now_ns() - busy < idle_ns) {
			_mm_pause();
			continue;
		}
		/*
		 * A request posted before the flag landed sends no interrupt,
		 * so re-check in slices while sleeping; sleep only while every
		 * request word, the log and the ring are idle.
		 */
		theirs->sleeping = 1;
		_mm_mfence();
		while (mine->quit != token && !pending(d, last, ns)) {
			SCIWaitForInterrupt(intr, DONOR_WAKE_MS, 0, &sci_err);
			if (sci_err != SCI_ERR_OK && sci_err != SCI_ERR_TIMEOUT)
				errx(1, "SCIWaitForInterrupt: %s (0x%x)",
				     SCIGetErrorString(sci_err), sci_err);
			if (now_ns() > deadline)
				errx(1, "donor timed out");
		}
		theirs->sleeping = 0;
		_mm_sfence();
		busy = now_ns();
	}
	log_drain(d);
	if (d->ring.slot)
		ring_apply(d, UINT64_MAX, RING_SLOTS);
	return pushed;
}

int run_donor(unsigned client_node, unsigned inst, unsigned pages,
	      unsigned timeout_s)
{
	sci_desc_t sd;
	sci_local_segment_t lseg;
	sci_remote_segment_t rseg;
	sci_map_t lmap, rmap;
	sci_local_interrupt_t intr;
	struct ring_map rm = { { NULL, 0 }, NULL };
	struct donor d = { .pages = pages, .rnext = 1 };
	volatile uint8_t *cmem;
	struct rusage ru;
	uint64_t start, token, deadline;
	unsigned pushed, intno = 0;

	SCI(SCIInitialize(0, &sci_err));
	SCI(SCIOpen(&sd, 0, &sci_err));
	d.me = local_node();
	/* Ring mode: the pages are private memory, whatever the segment pool allows. */
	d.mem = segment_create(sd, &lseg, &lmap, seg_id(SEG_DONOR, client_node, inst), inst,
			       ring_mode ? RING_OFF + ring_src->seg_bytes : donor_size(pages), 0);
	if (ring_mode) {
		d.region = aligned_alloc(PAGE, (size_t)pages * PAGE);
		if (!d.region)
			errx(1, "no memory for %u pages", pages);
	} else {
		d.region = (uint8_t *)d.mem + roff(0);
	}
	d.mine = (struct ctrl *)d.mem;
	start = now_ns();
	for (uint64_t pg = 0; pg < pages; pg++)
		fill(d.region + (size_t)pg * PAGE, pg, 0);
	if (ring_mode) {
		if (ring_src->donor_attach(sd, d.mem, client_node, inst, &rm))
			errx(1, "the %s ring did not attach", ring_src->name);
		d.ring = rm.ring;
	}

	connect_retry(sd, &rseg, client_node, seg_id(SEG_CLIENT, d.me, inst));
	if (SCIGetRemoteSegmentSize(rseg) < loff(LAND_PAGES))
		errx(1, "the client's segment is too small for fabric ABI %u: client too old, rebuild both",
		     FABRIC_ABI);
	SCI(cmem = SCIMapRemoteSegment(rseg, &rmap, 0, loff(LAND_PAGES), NULL, 0, &sci_err));
	d.theirs = (struct ctrl *)cmem;
	/*
	 * The client names its attempt before its segment is available, so a
	 * client that does not is of another ABI.
	 */
	deadline = now_ns() + TOKEN_WAIT_NS;
	while (!(token = __atomic_load_n(&d.theirs->token, __ATOMIC_ACQUIRE))) {
		if (now_ns() > deadline)
			errx(1, "client ABI mismatch (an old client?): no token in its segment; this donor speaks ABI %u",
			     FABRIC_ABI);
		usleep(1000);
	}
	SCI(SCICreateInterrupt(sd, &intr, ADAPTER, &intno, NULL, NULL, 0, &sci_err));
	d.theirs->intno = intno;
	d.theirs->abi = FABRIC_ABI;
	d.theirs->ring_slots.v = d.ring.n;
	d.theirs->donor_pages.v = pages;
	_mm_sfence(); /* intno, abi and the rest land before ready */
	d.theirs->ready = 1;
	_mm_sfence();
	printf("donor: %u pages exported, serving node %u instance %u%s\n", pages,
	       client_node, inst, ring_mode ? " (ring, private region)" : "");
	fflush(stdout);

	pushed = serve_pushes(&d, &rm, cmem, timeout_s, intr, token);

	/* Like a segment, busy until the client disconnects. */
	for (uint64_t t = now_ns(); SCIRemoveInterrupt(intr, 0, &sci_err), sci_err == SCI_ERR_BUSY;) {
		if (now_ns() - t > DROP_NS)
			errx(1, "interrupt still in use after %u s", (unsigned)(DROP_NS / NSEC_PER_SEC));
		usleep(10000);
	}
	if (sci_err != SCI_ERR_OK)
		errx(1, "SCIRemoveInterrupt: %s (0x%x)", SCIGetErrorString(sci_err), sci_err);
	SCI(SCIUnmapSegment(rmap, 0, &sci_err));
	SCI(SCIDisconnectSegment(rseg, 0, &sci_err));
	if (rm.ring.slot && ring_src->donor_detach)
		ring_src->donor_detach(&rm);
	segment_destroy(lseg, lmap);
	SCI(SCIClose(sd, 0, &sci_err));
	SCITerminate();
	if (ring_mode)
		free(d.region);
	getrusage(RUSAGE_SELF, &ru);
	printf("donor: pushed %u pages, applied %llu forwarded stores and %llu ring slots, clean shutdown, %.2f s CPU in %.2f s\n", pushed,
	       (unsigned long long)log_applied, (unsigned long long)(d.rnext - 1),
	       ru.ru_utime.tv_sec + ru.ru_utime.tv_usec / 1e6 +
	       ru.ru_stime.tv_sec + ru.ru_stime.tv_usec / 1e6,
	       (now_ns() - start) / 1e9);
	return 0;
}

/* SISCI is initialized once per process, however many connections use it. */
static pthread_mutex_t sisci_mu = PTHREAD_MUTEX_INITIALIZER;
static unsigned sisci_users;

/*
 * Connections whose landing segment could not be removed because the donor
 * did not let go: only the segment, the descriptor and the SISCI reference
 * are left. The segment's ID stays registered, so the instance cannot be
 * opened, until a retry of the removal succeeds.
 */
static pthread_mutex_t stuck_mu = PTHREAD_MUTEX_INITIALIZER;
static struct fabric *stuck;

static sci_error_t sisci_get(void)
{
	sci_error_t e = SCI_ERR_OK;

	pthread_mutex_lock(&sisci_mu);
	if (!sisci_users)
		SCIInitialize(0, &e);
	if (e == SCI_ERR_OK)
		sisci_users++;
	pthread_mutex_unlock(&sisci_mu);
	return e;
}

static void sisci_put(void)
{
	pthread_mutex_lock(&sisci_mu);
	if (!--sisci_users)
		SCITerminate();
	pthread_mutex_unlock(&sisci_mu);
}

static void stuck_add(struct fabric *f)
{
	pthread_mutex_lock(&stuck_mu);
	f->stuck_next = stuck;
	stuck = f;
	pthread_mutex_unlock(&stuck_mu);
}

/* Retries the removal of each stuck segment, and releases those that go. */
static void stuck_reap(void)
{
	pthread_mutex_lock(&stuck_mu);
	for (struct fabric **p = &stuck; *p;) {
		struct fabric *f = *p;
		sci_error_t e;

		SCIRemoveSegment(f->lseg, 0, &e);
		if (e != SCI_ERR_OK) {
			p = &f->stuck_next;
			continue;
		}
		*p = f->stuck_next;
		SCIClose(f->sd, 0, &e);
		sisci_put();
		if (!f->pinned)
			free(f);
	}
	pthread_mutex_unlock(&stuck_mu);
}

static int stuck_has(unsigned node, unsigned inst)
{
	int found = 0;

	pthread_mutex_lock(&stuck_mu);
	for (struct fabric *f = stuck; f; f = f->stuck_next)
		found |= f->node == node && f->inst == inst;
	pthread_mutex_unlock(&stuck_mu);
	return found;
}

/* Names one attempt; the donor ignores a quit with any other. Never 0. */
static uint64_t new_token(void)
{
	return (now_ns() ^ (uint64_t)getpid() << 48) | 1;
}

#define WARN(f, fmt, ...) warnx("ntb %u:%u: " fmt, (f)->node, (f)->inst, ##__VA_ARGS__)

static void mark_dead(struct fabric *f)
{
	__atomic_store_n(&f->dead.v, 1, __ATOMIC_RELEASE);
}

static const char *cb_name(sci_segment_cb_reason_t r)
{
	switch (r) {
	case SCI_CB_DISCONNECT: return "disconnect";
	case SCI_CB_NOT_OPERATIONAL: return "link not operational";
	case SCI_CB_OPERATIONAL: return "link operational again";
	case SCI_CB_LOST: return "session lost";
	case SCI_CB_FATAL: return "fatal adapter error";
	default: return "other";
	}
}

/*
 * Session control for the connection to a donor: SISCI calls this, on a thread
 * of its own, when the donor's segment goes away (its process died or let go)
 * or the link to its node is lost. That marks the connection dead, so the next
 * put, flush or fetch fails at once, not after lost_ms; the acknowledgement
 * with its timeout stays the authority, for a donor that stops serving with its
 * segment in place. Only atomic stores to f, no waiting and no SISCI call: the
 * SIGBUS path reads dead the same way and nothing here can block it. A link that
 * is down and may come back (NOT_OPERATIONAL) is reported but left to the timeout.
 * Teardown ignores events, since our own disconnect is one. SCIDisconnectSegment
 * returns only once a running callback has returned (measured: with one asleep
 * for 2 s, it waited the rest), so f is freed after it; if it fails, never.
 */
static sci_callback_action_t seg_event(void *arg, sci_remote_segment_t seg,
				       sci_segment_cb_reason_t reason, sci_error_t status)
{
	struct fabric *f = arg;
	char msg[128];
	int n;

	(void)seg;
	(void)status;
	if (__atomic_load_n(&f->closing, __ATOMIC_ACQUIRE))
		return SCI_CALLBACK_CANCEL;
	switch (reason) {
	case SCI_CB_DISCONNECT:
	case SCI_CB_LOST:
	case SCI_CB_FATAL:
		if (!__atomic_load_n(&f->dead.v, __ATOMIC_RELAXED)) {
			mark_dead(f);
			/* One write, so that it does not split the line of lost(), which another thread may be writing. */
			n = snprintf(msg, sizeof(msg), "uswap: ntb %u:%u: segment event: %s, the donor is lost\n",
				     f->node, f->inst, cb_name(reason));
			(void)!write(2, msg, n);
		}
		return SCI_CALLBACK_CANCEL;
	case SCI_CB_CONNECT: /* sisci_types.h says not for a remote segment; it comes right after connecting */
		return SCI_CALLBACK_CONTINUE;
	default:
		WARN(f, "segment event: %s (%d)", cb_name(reason), (int)reason);
		return SCI_CALLBACK_CONTINUE;
	}
}

/*
 * Releases whatever f holds, best effort: a handle is NULL until it exists.
 * Tells a donor that may be serving us to quit, and wakes it in case it
 * sleeps. Warns of each failure and returns how many. Frees f, unless our
 * landing segment cannot be removed within drop_ns, as when the donor still
 * holds it: then f goes on the stuck list, see stuck_reap.
 */
static int fabric_teardown(struct fabric *f, uint64_t drop_ns)
{
	sci_error_t e;
	int bad = 0;

#define STOP(handle, what, call)                                             \
	do {                                                                 \
		if (handle) {                                                \
			call;                                                \
			if (e != SCI_ERR_OK) {                               \
				WARN(f, "%s: %s (0x%x)", what, SCIGetErrorString(e), e); \
				bad++;                                       \
			}                                                    \
		}                                                            \
	} while (0)

	__atomic_store_n(&f->closing, 1, __ATOMIC_RELEASE);
	if (f->rctrl && f->lavail) {
		f->rctrl->quit = f->token;
		_mm_sfence();
	}
	STOP(f->intr, "wake the donor", SCITriggerInterrupt(f->intr, 0, &e));
	STOP(f->intr, "disconnect its interrupt", SCIDisconnectInterrupt(f->intr, 0, &e));
	STOP(f->dq, "remove the DMA queue", SCIRemoveDMAQueue(f->dq, 0, &e));
	STOP(f->seq, "remove the sequence", SCIRemoveSequence(f->seq, 0, &e));
	if (f->rm.ring.slot && ring_src->client_detach)
		ring_src->client_detach(f, &f->rm);
	STOP(f->rmap, "unmap the donor's segment", SCIUnmapSegment(f->rmap, 0, &e));
	STOP(f->rseg, "disconnect the donor's segment", SCIDisconnectSegment(f->rseg, 0, &e));
	if (f->rseg && e != SCI_ERR_OK) {
		WARN(f, "its memory stays allocated, since segment events may still name it");
		f->pinned = 1;
	}
	if (f->lseg) {
		sci_error_t first;

		e = segment_drop(f->lseg, f->lmap, f->lavail, drop_ns, &first);
		if (first != SCI_ERR_OK) {
			WARN(f, "make the landing segment unavailable or unmap it: %s (0x%x)",
			     SCIGetErrorString(first), first);
			bad++;
		}
		if (e != SCI_ERR_OK) {
			WARN(f, "remove the landing segment: %s (0x%x); the donor may still hold it, so this instance stays registered until a later open can remove it",
			     SCIGetErrorString(e), e);
			stuck_add(f);
			return bad + 1; /* f, its descriptor and the SISCI reference stay */
		}
	}
	STOP(f->sd, "close the descriptor", SCIClose(f->sd, 0, &e));
	if (f->sisci)
		sisci_put();
	if (!f->pinned)
		free(f);
	return bad;
#undef STOP
}

/* Soft: warn and return NULL, after releasing f (if any). Otherwise exit. */
static struct fabric *refuse(struct fabric *f, int soft, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vwarnx(fmt, ap);
	va_end(ap);
	if (!soft)
		exit(1);
	if (f)
		fabric_teardown(f, TRY_DROP_NS);
	return NULL;
}

/* A failed call may leave its handle set to something that is not one: undo. */
#define STEP(what, call, undo)                                              \
	do {                                                                \
		call;                                                       \
		if (sci_err != SCI_ERR_OK) {                                \
			undo;                                               \
			return refuse(f, soft, "ntb %u:%u: %s: %s (0x%x)",  \
				      donor_node, inst, what,               \
				      SCIGetErrorString(sci_err), sci_err); \
		}                                                           \
	} while (0)

/* Divide first: 17 GiB of pages in ns overflows 64 bits. */
static uint64_t fill_ns(unsigned pages)
{
	return (uint64_t)pages * PAGE / FILL_BPS * NSEC_PER_SEC;
}

static uint64_t time_left(uint64_t deadline)
{
	uint64_t now = now_ns();

	return now < deadline ? deadline - now : 0;
}

/*
 * The order keeps a donor from seeing us before we know it is the right one:
 * our landing segment is created, to claim the instance, but made available
 * only after the donor's segment has been checked and mapped. A failure before
 * that leaves the donor untouched. After it, the donor may connect to us at
 * any time; a failed attempt tells it to quit with its token, so a donor that
 * has not connected yet, and is still filling, ignores that and serves the
 * next attempt.
 */
static struct fabric *fabric_connect(unsigned donor_node, unsigned inst, unsigned pages,
				     int soft, uint64_t wait_ns)
{
	size_t rsize = ring_mode ? RING_OFF + ring_src->seg_bytes : donor_size(pages);
	uint64_t deadline = now_ns() + wait_ns, start = 0;
	volatile uint8_t *lmem;
	struct fabric *f;
	unsigned spins = 0, me;
	sci_error_t e;

	if (ring_mode && fetch_dma)
		return refuse(NULL, soft, "ntb %u:%u: -ring cannot fetch with dma: the donor's pages are in private memory, which the NTB cannot read",
			      donor_node, inst);
	stuck_reap();
	/* The struct holds cache-line aligned words, which calloc does not give. */
	f = aligned_alloc(alignof(struct fabric), sizeof(*f));
	if (!f)
		return refuse(NULL, soft, "ntb %u:%u: out of memory", donor_node, inst);
	memset(f, 0, sizeof(*f));
	f->npages = pages;
	f->node = donor_node;
	f->inst = inst;
	if ((e = sisci_get()) != SCI_ERR_OK) {
		free(f);
		return refuse(NULL, soft, "ntb %u:%u: SCIInitialize: %s (0x%x)", donor_node,
			      inst, SCIGetErrorString(e), e);
	}
	f->sisci = 1;
	STEP("open the adapter", SCIOpen(&f->sd, 0, &sci_err), f->sd = NULL);
	if ((e = local_node_try(&me)) != SCI_ERR_OK)
		return refuse(f, soft, "ntb %u:%u: SCIGetLocalNodeId: %s (0x%x)", donor_node,
			      inst, SCIGetErrorString(e), e);
	e = segment_try(f->sd, &f->lseg, &f->lmap, seg_id(SEG_CLIENT, donor_node, inst),
			loff(LAND_PAGES + bg_pages), 0, 0, &lmem);
	if (e != SCI_ERR_OK) {
		f->lseg = NULL; /* segment_try left nothing behind */
		f->lmap = NULL;
		if (e == SCI_ERR_SEGMENTID_USED)
			return refuse(f, soft, stuck_has(donor_node, inst) ?
				      "ntb %u:%u: an earlier attempt's landing segment is still held by its donor" :
				      "ntb %u:%u: already connected, or the instance is in use on this host",
				      donor_node, inst);
		return refuse(f, soft, "ntb %u:%u: create the landing segment: %s (0x%x)",
			      donor_node, inst, SCIGetErrorString(e), e);
	}
	f->lctrl = (struct ctrl *)lmem;
	f->land = lmem + loff(0);
	f->token = new_token();
	f->lctrl->token = f->token;

	e = connect_try(f->sd, &f->rseg, donor_node, seg_id(SEG_DONOR, me, inst),
			time_left(deadline), seg_event, f);
	if (e != SCI_ERR_OK) {
		f->rseg = NULL;
		return refuse(f, soft, "ntb %u:%u: no donor segment 0x%x after %.1f s: %s (0x%x)",
			      donor_node, inst, seg_id(SEG_DONOR, me, inst), wait_ns / 1e9,
			      SCIGetErrorString(e), e);
	}
	if (SCIGetRemoteSegmentSize(f->rseg) != rsize)
		return refuse(f, soft, "ntb %u:%u: the donor has a different -pages, or runs %s -ring",
			      donor_node, inst, ring_mode ? "without" : "with");
	STEP("map the donor's segment",
	     f->rmem = SCIMapRemoteSegment(f->rseg, &f->rmap, 0, rsize, NULL, 0, &sci_err),
	     f->rmap = NULL);
	f->rctrl = (struct ctrl *)f->rmem;
	STEP("create the map's sequence", SCICreateMapSequence(f->rmap, &f->seq, 0, &sci_err),
	     f->seq = NULL);
	/* SCIStartSequence reports PENDING until earlier map errors clear. */
	while (SCIStartSequence(f->seq, 0, &sci_err) != SCI_SEQ_OK)
		if (spin_late(&start, &spins, SEQ_WAIT_NS < time_left(deadline) ?
			      SEQ_WAIT_NS : time_left(deadline)))
			return refuse(f, soft, "ntb %u:%u: timeout waiting for the map's errors to clear",
				      donor_node, inst);
	STEP("create the DMA queue", SCICreateDMAQueue(f->sd, &f->dq, ADAPTER, MAX_BATCH, 0, &sci_err),
	     f->dq = NULL);

	/* The donor fills its pages before connecting back. */
	STEP("make the landing segment available",
	     SCISetSegmentAvailable(f->lseg, ADAPTER, 0, &sci_err), (void)0);
	f->lavail = 1;
	/*
	 * Poll briefly, then sleep: the wait can last minutes, on a plugin's
	 * thread. ready is read before abi, which the donor writes first, so
	 * once it is set abi is too.
	 */
	for (unsigned n = 0;; n++) {
		int ready = f->lctrl->ready;
		uint64_t abi = f->lctrl->abi;

		if (abi && abi != FABRIC_ABI)
			return refuse(f, soft, "ntb %u:%u: the donor speaks fabric ABI %llu, this client %u: rebuild both",
				      donor_node, inst, (unsigned long long)abi, FABRIC_ABI);
		if (ready)
			break;
		if (!time_left(deadline))
			return refuse(f, soft, "ntb %u:%u: timeout waiting for the donor to connect",
				      donor_node, inst);
		if (n < READY_SPINS)
			_mm_pause();
		else
			usleep(1000);
	}
	/* The size says little in ring mode: the donor names its pages. */
	if (!!f->lctrl->ring_slots.v != !!ring_mode)
		return refuse(f, soft, "ntb %u:%u: the donor runs %s -ring, this client %s",
			      donor_node, inst, ring_mode ? "without" : "with",
			      ring_mode ? "with" : "without");
	if (f->lctrl->donor_pages.v != pages)
		return refuse(f, soft, "ntb %u:%u: the donor has %llu pages, this client %u (-pages)",
			      donor_node, inst, (unsigned long long)f->lctrl->donor_pages.v, pages);
	if (ring_mode) {
		if (ring_src->client_attach(f, &f->rm))
			return refuse(f, soft, "ntb %u:%u: the %s ring did not attach",
				      donor_node, inst, ring_src->name);
		ring_tx_init(&f->own_tx, f->rm.ring, (struct fabric *const[]){ f }, 1);
		f->tx = &f->own_tx;
	}
	f->rctrl->nslots = fetch_slots;
	_mm_sfence();
	STEP("connect to the donor's interrupt",
	     SCIConnectInterrupt(f->sd, &f->intr, donor_node, ADAPTER, f->lctrl->intno,
				 SCI_INFINITE_TIMEOUT, 0, &sci_err),
	     f->intr = NULL);
	return f;
}

struct fabric *fabric_open(unsigned donor_node, unsigned inst, unsigned pages)
{
	return fabric_connect(donor_node, inst, pages, 0, OPEN_NS + fill_ns(pages));
}

struct fabric *fabric_try_open(unsigned donor_node, unsigned inst, unsigned pages,
			       uint64_t wait_ns)
{
	if (!wait_ns)
		wait_ns = TRY_OPEN_NS + fill_ns(pages);
	return fabric_connect(donor_node, inst, pages, 1, wait_ns);
}

int fabric_close(struct fabric *f)
{
	printf("# push %u:%u: %u wakeups, %u re-triggers, %llu log appends, %llu waits for a full log\n",
	       f->node, f->inst, f->wake.triggers, f->wake.retriggers,
	       (unsigned long long)f->log.head, (unsigned long long)f->log.full_waits);
	if (f->tx == &f->own_tx)
		printf("# ring %u:%u: %llu puts, %llu waits for a full ring\n", f->node, f->inst,
		       (unsigned long long)f->own_tx.st.puts, (unsigned long long)f->own_tx.st.full_waits);
	return fabric_teardown(f, DROP_NS);
}

int dma_start(const struct fabric *f, sci_dma_queue_t q, uint64_t pg, unsigned slot,
	      unsigned flags)
{
	SCI_TRY(SCIStartDmaTransfer(q, f->lseg, f->rseg, loff(slot), PAGE, roff(pg),
				    NULL, NULL, SCI_FLAG_DMA_GLOBAL | flags, &sci_err));
	return 0;
}

int dma_poll(sci_dma_queue_t q)
{
	sci_dma_queue_state_t st;
	uint64_t start = 0;
	unsigned spins = 0;

	while ((st = SCIDMAQueueState(q)) == SCI_DMAQUEUE_POSTED)
		if (spin_late(&start, &spins, lost_ns()))
			return -1;
	return st == SCI_DMAQUEUE_DONE ? 0 : -1;
}

/* One transfer of k pages between slots first_slot.. and pages pg[]. */
int dma_vec(const struct fabric *f, sci_dma_queue_t q, unsigned first_slot,
	    const uint32_t *pg, unsigned k, unsigned flags)
{
	dis_dma_vec_t v[MAX_VEC];

	if (k > MAX_VEC)
		errx(1, "vector transfer of %u pages", k);
	for (unsigned j = 0; j < k; j++) {
		v[j].size = PAGE;
		v[j].local_offset = loff(first_slot + j);
		v[j].remote_offset = roff(pg[j]);
		v[j].flags = 0;
	}
	SCI_TRY(SCIStartDmaTransferVec(q, f->lseg, f->rseg, k, v, NULL, NULL,
				       SCI_FLAG_DMA_GLOBAL | flags, &sci_err));
	return dma_poll(q);
}

/*
 * Wake the donor. One trigger at a time suffices, since the donor then
 * scans every slot, so a thread that finds another in the call skips it.
 * A skipped trigger may be followed by a request that lands after the donor
 * looked; the callers' re-trigger covers that.
 */
static int trigger(struct fabric *f, unsigned *counter)
{
	if (__atomic_exchange_n(&f->trig.v, 1, __ATOMIC_ACQUIRE))
		return 0;
	SCITriggerInterrupt(f->intr, 0, &sci_err);
	__atomic_store_n(&f->trig.v, 0, __ATOMIC_RELEASE);
	if (sci_err != SCI_ERR_OK)
		return -1;
	__atomic_fetch_add(counter, 1, __ATOMIC_RELAXED);
	return 0;
}

/* A sampled check shared by the polling loops: 1 if the donor is lost. */
static int lost_check(struct fabric *f, uint64_t *start, uint64_t *next)
{
	uint64_t now = now_ns();

	if (__atomic_load_n(&f->dead.v, __ATOMIC_RELAXED))
		return 1;
	if (!*start) {
		*start = *next = now;
		return 0;
	}
	if (now - *start > lost_ns()) {
		mark_dead(f);
		return 1;
	}
	if (now - *next > RETRIGGER_NS && f->lctrl->sleeping) {
		if (trigger(f, &f->wake.retriggers)) {
			mark_dead(f);
			return 1;
		}
		*next = now;
	}
	return 0;
}

/*
 * Ask the donor's CPU to write pages pg[] into slot's landing pages 0..k-1.
 * The sleeping flag and our request are posted writes that can cross, so
 * re-trigger if the request is not served in time. -1 after lost_ms, or if
 * another slot found the donor lost. The caller owns the slot.
 */
int push_pages(struct fabric *f, unsigned slot, const uint32_t *pg, unsigned k)
{
	struct ctrl_slot *rs = &f->rctrl->slot[slot];
	uint64_t start = 0, next = 0;
	uint32_t seq;
	unsigned spins = 0;

	if (__atomic_load_n(&f->dead.v, __ATOMIC_RELAXED))
		return -1;
	seq = f->push_seq[slot].v = (f->push_seq[slot].v + 1) & REQ_SEQ_MASK;
	if (f->tx) {
		/*
		 * The donor applies the ring through the newest put before it
		 * reads. Nothing to say if it has applied them all, and the
		 * request waits behind the word otherwise.
		 */
		uint64_t tail = __atomic_load_n(&f->tx->tail.v, __ATOMIC_ACQUIRE);

		if (tail > __atomic_load_n(&f->lctrl->ring_done.v, __ATOMIC_ACQUIRE)) {
			f->rctrl->need[slot].v = tail;
			_mm_sfence(); /* the need lands before the request */
		}
	}
	if (k == 1) {
		rs->req = (uint64_t)seq << REQ_SEQ_SHIFT | 1ull << REQ_K_SHIFT | pg[0];
	} else {
		for (unsigned j = 0; j < k; j++)
			rs->list[j] = pg[j];
		_mm_sfence(); /* list lands before the request word */
		rs->req = (uint64_t)seq << REQ_SEQ_SHIFT | (uint64_t)k << REQ_K_SHIFT;
	}
	_mm_sfence();
	if (f->lctrl->sleeping && trigger(f, &f->wake.triggers)) {
		mark_dead(f);
		return -1;
	}
	while (__atomic_load_n(&f->lctrl->done[slot].v, __ATOMIC_ACQUIRE) != seq) {
		if (++spins % 64 == 0 && lost_check(f, &start, &next))
			return -1;
		_mm_pause();
	}
	return 0;
}

/*
 * Append a store to the donor's log; the caller holds the swap lock, which
 * orders the head. Returns 0 without appending if the donor sleeps, since
 * waking it for one store costs more than the fetch the caller falls back to.
 * An entry racing with the donor going to sleep is caught by its sleep loop,
 * which also checks the head.
 */
int log_append(struct fabric *f, uint32_t page, unsigned off, unsigned len, uint64_t value)
{
	uint64_t h = f->log.head, start = 0, next = 0;
	unsigned spins = 0;
	volatile uint64_t *e;

	if (f->lctrl->sleeping)
		return 0;
	/* Ring full: wait for the donor to advance log_done. */
	while (h - __atomic_load_n(&f->lctrl->log_done, __ATOMIC_ACQUIRE) >= LOG_ENTRIES) {
		if (!spins)
			f->log.full_waits++;
		if (++spins % 64 == 0 && lost_check(f, &start, &next))
			return -1;
		_mm_pause();
	}
	e = (volatile uint64_t *)(f->rmem + log_off(f->npages) + h % LOG_ENTRIES * sizeof(struct log_ent));
	e[0] = (uint32_t)(h + 1) | (uint64_t)page << 32;
	e[1] = value;
	e[2] = off | (uint64_t)len << 16;
	_mm_sfence(); /* entry lands before the head */
	__atomic_store_n(&f->log.head, ++h, __ATOMIC_RELEASE); /* swap.c reads it unlocked */
	f->rctrl->log_head = h;
	_mm_sfence();
	return 1;
}

/*
 * Wait until the donor has applied the first upto entries. A DMA read bypasses
 * the donor's CPU, so it must not run ahead of the log.
 */
int log_sync(struct fabric *f, uint64_t upto)
{
	uint64_t start = 0, next = 0;
	unsigned spins = 0;

	while (__atomic_load_n(&f->lctrl->log_done, __ATOMIC_ACQUIRE) < upto) {
		if (++spins % 64 == 0 && lost_check(f, &start, &next))
			return -1;
		_mm_pause();
	}
	return 0;
}

/*
 * Wait for our writes to the donor to land: a PCIe read does not pass posted
 * writes. SCIStoreBarrier does not wait for them.
 */
void pio_flush(const struct fabric *f, uint64_t pg)
{
	(void)*(volatile uint64_t *)rpage(f, pg);
}

void ring_tx_init(struct ring_tx *tx, struct ring ring, struct fabric *const *peer, unsigned npeer)
{
	if (!npeer || npeer > RING_PEERS)
		errx(1, "a ring has 1 to %d peers, not %u", RING_PEERS, npeer);
	memset(tx, 0, sizeof(*tx));
	tx->ring = ring;
	for (unsigned i = 0; i < npeer; i++)
		tx->peer[i] = peer[i];
	tx->npeer = npeer;
}

static uint64_t peer_done(const struct fabric *f)
{
	return __atomic_load_n(&f->lctrl->ring_done.v, __ATOMIC_ACQUIRE);
}

/* The lowest seq every peer has applied. */
static uint64_t ring_acked(const struct ring_tx *tx)
{
	uint64_t lo = UINT64_MAX;

	for (unsigned i = 0; i < tx->npeer; i++) {
		uint64_t v = peer_done(tx->peer[i]);

		lo = v < lo ? v : lo;
	}
	return lo;
}

static int ring_lost(const struct ring_tx *tx)
{
	for (unsigned i = 0; i < tx->npeer; i++)
		if (__atomic_load_n(&tx->peer[i]->dead.v, __ATOMIC_RELAXED))
			return 1;
	return 0;
}

/*
 * Waits until every peer has applied seq upto, waking one that sleeps. The
 * timeout is lost_ms from the first check, for the peer still behind (which
 * lost_check marks); a peer found dead, by it or by an event, fails the wait.
 */
static int ring_wait(struct ring_tx *tx, uint64_t upto)
{
	uint64_t start = 0, next = 0;
	unsigned spins = 0;

	while (ring_acked(tx) < upto) {
		if (++spins % 64 == 0)
			for (unsigned i = 0; i < tx->npeer; i++)
				if (peer_done(tx->peer[i]) < upto &&
				    lost_check(tx->peer[i], &start, &next))
					return -1;
		_mm_pause();
	}
	return 0;
}

/* Wakes each peer that sleeps with seq upto not yet applied; -1 if one cannot be reached. */
static int ring_wake(struct ring_tx *tx, uint64_t upto)
{
	for (unsigned i = 0; i < tx->npeer; i++) {
		struct fabric *f = tx->peer[i];

		if (peer_done(f) < upto && f->lctrl->sleeping && trigger(f, &f->wake.triggers)) {
			mark_dead(f);
			return -1;
		}
	}
	return 0;
}

/*
 * The put takes the next seq and writes its slot under the ring's lock, so
 * seq order is write order, as the donor applies them. Waiting for room holds
 * the lock, so it is bounded by lost_ms like every wait here. The tail moves
 * after the slot is written and sfenced: a fetch or flush that reads it finds
 * a put that has been posted.
 */
int ring_tx_put(struct ring_tx *tx, uint32_t pg, const uint8_t *src, unsigned dst)
{
	uint64_t seq;
	int r = 0;

	while (__atomic_exchange_n(&tx->lock.v, 1, __ATOMIC_ACQUIRE))
		_mm_pause();
	seq = tx->tail.v + 1;
	if (ring_lost(tx)) {
		r = -1;
	} else if (!ring_room(&tx->ring, seq, ring_acked(tx))) {
		tx->st.full_waits++;
		r = ring_wait(tx, seq - tx->ring.n);
	}
	if (!r) {
		ring_put(&tx->ring, seq, RING_PUT, dst, pg, src, 0);
		__atomic_store_n(&tx->tail.v, seq, __ATOMIC_RELEASE);
		tx->st.puts++;
	}
	__atomic_store_n(&tx->lock.v, 0, __ATOMIC_RELEASE);
	return r;
}

int ring_tx_flush(struct ring_tx *tx)
{
	uint64_t upto = __atomic_load_n(&tx->tail.v, __ATOMIC_ACQUIRE);

	if (ring_lost(tx))
		return -1;
	if (ring_acked(tx) >= upto)
		return 0;
	return ring_wake(tx, upto) ?: ring_wait(tx, upto);
}

/* The core's ring: inside the donor's per-client segment, after the ctrl page. */
static int unicast_donor_attach(sci_desc_t sd, volatile uint8_t *seg, unsigned client, unsigned inst,
				struct ring_map *m)
{
	(void)sd;
	(void)client;
	(void)inst;
	m->ring = (struct ring){ (struct ring_slot *)(seg + RING_OFF), RING_SLOTS };
	return 0;
}

static int unicast_client_attach(struct fabric *f, struct ring_map *m)
{
	if (f->lctrl->ring_slots.v != RING_SLOTS) {
		WARN(f, "the donor's ring has %llu slots, this client's %u: rebuild both",
		     (unsigned long long)f->lctrl->ring_slots.v, RING_SLOTS);
		return -1;
	}
	m->ring = (struct ring){ (struct ring_slot *)(f->rmem + RING_OFF), RING_SLOTS };
	return 0;
}

const struct ring_source ring_unicast = {
	.name = "unicast",
	.seg_bytes = RING_SLOTS * sizeof(struct ring_slot),
	.donor_attach = unicast_donor_attach,
	.client_attach = unicast_client_attach,
};

/*
 * Opens one connection; c in the other ops. A donor instance can be open once
 * per process (and per host: the landing segment's ID names it).
 */
static void *ntb_open(const char *donor, unsigned pages)
{
	unsigned node, inst;

	if (ntb_peer(donor, &node, &inst))
		errx(1, "the donor must be NODE or NODE:INST, not %s", donor);
	return fabric_open(node, inst, pages);
}

/*
 * NULL if the donor is malformed, absent, serves another -pages, or is open
 * already. It allocates, so a plugin thread may call it while the client
 * runs, but the SIGBUS handler may not.
 */
static void *ntb_try_open(const char *donor, unsigned pages)
{
	unsigned node, inst;

	if (ntb_peer(donor, &node, &inst)) {
		warnx("the donor must be NODE or NODE:INST, not %s", donor);
		return NULL;
	}
	return fabric_try_open(node, inst, pages, 0);
}

/* Whatever fails is warned about; a lost donor must not stop the client. */
static void ntb_close(void *c)
{
	fabric_close(c);
}

/*
 * One DMA queue serves every slot of a connection, one transfer at a time:
 * the holder is bounded by lost_ms in dma_poll, so waiters need no timeout.
 */
static int dma_fetch(struct fabric *f, unsigned first, const uint32_t *pg, unsigned k)
{
	int r;

	while (__atomic_exchange_n(&f->dma.v, 1, __ATOMIC_ACQUIRE))
		_mm_pause();
	if (k == 1)
		/* A plain transfer is cheaper than a one-element vector. */
		r = dma_start(f, f->dq, pg[0], first, SCI_FLAG_DMA_READ) ?: dma_poll(f->dq);
	else
		r = dma_vec(f, f->dq, first, pg, k, SCI_FLAG_DMA_READ);
	__atomic_store_n(&f->dma.v, 0, __ATOMIC_RELEASE);
	return r;
}

static const uint8_t *ntb_fetch(void *c, unsigned slot, const uint32_t *pg, unsigned k)
{
	struct fabric *f = c;
	int r;

	if (__atomic_load_n(&f->dead.v, __ATOMIC_RELAXED))
		return NULL;
	/* DMA bypasses the donor's CPU: wait for the log (see try_forward). */
	if (fetch_dma)
		r = log_sync(f, __atomic_load_n(&f->log.head, __ATOMIC_ACQUIRE)) ?:
		    dma_fetch(f, slot * MAX_BATCH, pg, k);
	else
		r = push_pages(f, slot, pg, k);
	if (r) {
		mark_dead(f);
		return NULL;
	}
	return (const uint8_t *)landing(f, slot * MAX_BATCH);
}

/* The mapping outlives a dead donor; the next fetch finds out. */
/*
 * Direct: a posted write into the donor's page; the put and a later fetch
 * request travel the same path, so they arrive in order. Ring mode: the
 * next slot. Either way -1 once the donor is lost, so a connection that is
 * only written to (a replica) is found out too.
 */
static int ntb_put(void *c, uint32_t pg, const uint8_t *src)
{
	struct fabric *f = c;

	if (f->tx)
		return ring_tx_put(f->tx, pg, src, RING_DST_ALL);
	if (__atomic_load_n(&f->dead.v, __ATOMIC_RELAXED))
		return -1;
	memcpy((void *)rpage(f, pg), src, PAGE);
	_mm_sfence();
	return 0;
}

static int ntb_flush(void *c)
{
	struct fabric *f = c;

	if (f->tx)
		return ring_tx_flush(f->tx);
	if (__atomic_load_n(&f->dead.v, __ATOMIC_RELAXED))
		return -1;
	/* A DMA fetch is not ordered behind CPU writes; this read is. */
	if (fetch_dma)
		pio_flush(f, 0);
	return 0;
}

static int ntb_forward(void *c, uint32_t pg, unsigned off, unsigned len, uint64_t value)
{
	struct fabric *f = c;

	if (f->tx)
		errx(1, "-ring cannot forward stores: the donor's pages are not in a segment the log could address");
	return log_append(c, pg, off, len, value);
}

static int ntb_serve(const char *client, unsigned pages, unsigned timeout_s)
{
	unsigned node, inst;

	if (ntb_peer(client, &node, &inst))
		errx(1, "the client must be NODE or NODE:INST, not %s", client);
	return run_donor(node, inst, pages, timeout_s);
}

const struct transport ntb = {
	.name = "ntb",
	.open = ntb_open,
	.close = ntb_close,
	.fetch = ntb_fetch,
	.put = ntb_put,
	.flush = ntb_flush,
	.forward = ntb_forward,
	.serve = ntb_serve,
	.try_open = ntb_try_open,
};
