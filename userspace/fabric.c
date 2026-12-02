// SPDX-License-Identifier: Apache-2.0
#define _GNU_SOURCE
#include <immintrin.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#include "fabric.h"

#define MAX_VEC 16
#define RETRIGGER_NS 20000ull /* a push this slow may have missed the wakeup */
#define DONOR_WAKE_MS 10      /* backstop against a missed wakeup */

_Static_assert(MAX_BATCH <= MAX_VEC, "dma_vec's vector is too short");

__thread sci_error_t sci_err;
struct fabric fab;
unsigned bg_pages;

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

static void spin_guard(uint64_t *start, unsigned *spins, uint64_t limit_ns,
		       const char *what)
{
	if (spin_late(start, spins, limit_ns))
		errx(1, "timeout waiting for %s", what);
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

/*
 * Apply the log up to the client's head and publish log_done. Posted writes
 * arrive in order, so once the caller has seen a request word, every entry
 * appended before it is visible here.
 */
static uint64_t log_drain(volatile uint8_t *mem, struct ctrl *mine, struct ctrl *theirs,
			  unsigned pages, uint64_t consumed)
{
	uint64_t head = __atomic_load_n(&mine->log_head, __ATOMIC_ACQUIRE);

	if (head == consumed)
		return consumed;
	if (head - consumed > LOG_ENTRIES)
		errx(1, "log overrun: head %llu, consumed %llu", (unsigned long long)head,
		     (unsigned long long)consumed);
	for (; consumed != head; consumed++) {
		volatile uint64_t *e = (volatile uint64_t *)(mem + log_off(pages) +
							     consumed % LOG_ENTRIES * sizeof(struct log_ent));
		uint64_t w0 = e[0], value = e[1], w2 = e[2];
		uint32_t seq = w0, pg = w0 >> 32;
		unsigned off = w2 & 0xffff, len = w2 >> 16 & 0xffff;

		if (seq != (uint32_t)(consumed + 1) || pg >= pages || !len || len > 8 || off + len > PAGE)
			errx(1, "bad log entry %llu: seq %u page %u off %u len %u",
			     (unsigned long long)consumed, seq, pg, off, len);
		memcpy((void *)(mem + roff(pg) + off), &value, len); /* x86 */
	}
	log_applied = consumed;
	theirs->log_done = consumed;
	_mm_sfence();
	return consumed;
}

static void connect_retry(sci_desc_t sd, sci_remote_segment_t *seg,
			  unsigned node, unsigned id)
{
	uint64_t start = now_ns();

	for (;;) {
		SCIConnectSegment(sd, seg, node, id, ADAPTER, NULL, NULL,
				  SCI_INFINITE_TIMEOUT, 0, &sci_err);
		if (sci_err == SCI_ERR_OK)
			return;
		if (now_ns() - start > 30 * NSEC_PER_SEC)
			errx(1, "no segment 0x%x on node %u after 30 s", id, node);
		usleep(100000);
	}
}

/* This host's node ID: SISCI segment IDs name the peer, see ntbid.h. */
static unsigned local_node(void)
{
	unsigned id = 0;

	SCI(SCIGetLocalNodeId(ADAPTER, &id, 0, &sci_err));
	return id;
}

static volatile uint8_t *segment_create(sci_desc_t sd, sci_local_segment_t *seg,
					sci_map_t *map, unsigned id,
					unsigned inst, size_t size)
{
	volatile uint8_t *mem;

	SCICreateSegment(sd, seg, id, size, NULL, NULL, 0, &sci_err);
	if (sci_err == SCI_ERR_SEGMENTID_USED)
		errx(1, "instance %u is in use on this host", inst);
	if (sci_err != SCI_ERR_OK)
		errx(1, "SCICreateSegment 0x%x: %s (0x%x)", id,
		     SCIGetErrorString(sci_err), sci_err);
	SCI(mem = SCIMapLocalSegment(*seg, map, 0, size, NULL, 0, &sci_err));
	memset((void *)mem, 0, size);
	SCI(SCIPrepareSegment(*seg, ADAPTER, 0, &sci_err));
	SCI(SCISetSegmentAvailable(*seg, ADAPTER, 0, &sci_err));
	return mem;
}

/*
 * Removal fails with BUSY while the peer is connected, and Dolphin 5.25 has no
 * SCIWaitForLocalSegmentEvent, so poll.
 */
static void segment_destroy(sci_local_segment_t seg, sci_map_t map)
{
	uint64_t start = now_ns();

	SCI(SCISetSegmentUnavailable(seg, ADAPTER, 0, &sci_err));
	SCI(SCIUnmapSegment(map, 0, &sci_err));
	for (;;) {
		SCIRemoveSegment(seg, 0, &sci_err);
		if (sci_err != SCI_ERR_BUSY)
			break;
		if (now_ns() - start > 5 * NSEC_PER_SEC)
			errx(1, "segment still in use after 5 s");
		usleep(10000);
	}
	if (sci_err != SCI_ERR_OK)
		errx(1, "SCIRemoveSegment: %s (0x%x)", SCIGetErrorString(sci_err), sci_err);
}

/* Whether any slot has a request not yet served, or the log has entries. */
static int pending(const struct ctrl *mine, const uint32_t *last, unsigned ns,
		   uint64_t consumed)
{
	for (unsigned s = 0; s < ns; s++)
		if ((__atomic_load_n(&mine->slot[s].req, __ATOMIC_ACQUIRE) >> REQ_SEQ_SHIFT) !=
		    last[s])
			return 1;
	return mine->log_head != consumed;
}

/*
 * Serve one request on slot s. Ordering, for every slot at once: the client's
 * writes are posted and reach us in order. It writes list[s], sfence, req[s],
 * so list[] is visible once we see the request; the log entries it appended
 * (and sfenced) under the swap lock before it claimed the page are visible
 * once we read log_head after the request, so log_drain runs first. We copy
 * the pages to the slot's own landing pages, sfence, then write done[s]; the
 * client reads its pages only after it sees done[s]. A slot has one owner at
 * a time (the client's slot bitmap, acquire and release), slots share no
 * word, and the client puts a page before it can be fetched, so the order
 * of requests on different slots does not matter.
 */
static unsigned serve_one(volatile uint8_t *mem, volatile uint8_t *cmem, struct ctrl *mine,
			  struct ctrl *theirs, unsigned pages, unsigned s,
			  uint64_t req, uint64_t *consumed)
{
	uint32_t seq = req >> REQ_SEQ_SHIFT, k = req >> REQ_K_SHIFT & REQ_K_MASK;

	*consumed = log_drain(mem, mine, theirs, pages, *consumed);
	if (k == 0 || k > MAX_BATCH)
		errx(1, "request for %u pages", k);
	for (uint32_t j = 0; j < k; j++) {
		uint32_t pg = k == 1 ? (uint32_t)req : mine->slot[s].list[j];

		if (pg >= pages)
			errx(1, "request for page %u of %u", pg, pages);
		memcpy((void *)(cmem + loff(s * MAX_BATCH + j)), (const void *)(mem + roff(pg)), PAGE);
	}
	_mm_sfence(); /* pages land before the completion word */
	theirs->done[s].v = seq;
	_mm_sfence();
	return k;
}

static unsigned serve_pushes(volatile uint8_t *mem, volatile uint8_t *cmem,
			     unsigned pages, unsigned timeout_s,
			     sci_local_interrupt_t intr)
{
	struct ctrl *mine = (struct ctrl *)mem, *theirs = (struct ctrl *)cmem;
	uint64_t deadline = now_ns() + timeout_s * NSEC_PER_SEC;
	uint64_t idle_ns = (uint64_t)donor_idle_us * 1000, busy = now_ns();
	uint32_t last[FETCH_SLOTS_MAX] = { 0 };
	uint64_t consumed = 0;
	unsigned spins = 0, pushed = 0, ns;

	/* The client says how many slots it uses before its first request. */
	while (!(ns = __atomic_load_n(&mine->nslots, __ATOMIC_ACQUIRE)) && !mine->quit) {
		if (++spins % 65536 == 0 && now_ns() > deadline)
			errx(1, "donor timed out");
		_mm_pause();
	}
	if (ns > FETCH_SLOTS_MAX)
		errx(1, "client wants %u fetch slots, at most %d", ns, FETCH_SLOTS_MAX);

	while (!mine->quit) {
		int served = 0;

		for (unsigned s = 0; s < ns; s++) {
			uint64_t req = __atomic_load_n(&mine->slot[s].req, __ATOMIC_ACQUIRE);

			if ((req >> REQ_SEQ_SHIFT) == last[s])
				continue;
			last[s] = req >> REQ_SEQ_SHIFT;
			pushed += serve_one(mem, cmem, mine, theirs, pages, s, req, &consumed);
			served = 1;
		}
		if (served) {
			busy = now_ns();
			continue;
		}
		if (mine->log_head != consumed) {
			consumed = log_drain(mem, mine, theirs, pages, consumed);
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
		 * request word and the log are idle.
		 */
		theirs->sleeping = 1;
		_mm_mfence();
		while (!mine->quit && !pending(mine, last, ns, consumed)) {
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
	log_drain(mem, mine, theirs, pages, consumed);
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
	volatile uint8_t *mem, *cmem;
	struct rusage ru;
	uint64_t start;
	unsigned pushed, intno = 0, me;

	SCI(SCIInitialize(0, &sci_err));
	SCI(SCIOpen(&sd, 0, &sci_err));
	me = local_node();
	mem = segment_create(sd, &lseg, &lmap, seg_id(SEG_DONOR, client_node, inst),
			     inst, donor_size(pages));
	start = now_ns();
	for (uint64_t pg = 0; pg < pages; pg++)
		fill(mem + roff(pg), pg, 0);

	connect_retry(sd, &rseg, client_node, seg_id(SEG_CLIENT, me, inst));
	if (SCIGetRemoteSegmentSize(rseg) < loff(LAND_PAGES))
		errx(1, "the client's segment is too small for fabric ABI %u: client too old, rebuild both",
		     FABRIC_ABI);
	SCI(cmem = SCIMapRemoteSegment(rseg, &rmap, 0, loff(LAND_PAGES), NULL, 0, &sci_err));
	SCI(SCICreateInterrupt(sd, &intr, ADAPTER, &intno, NULL, NULL, 0, &sci_err));
	((struct ctrl *)cmem)->intno = intno;
	((struct ctrl *)cmem)->abi = FABRIC_ABI;
	_mm_sfence(); /* intno and abi land before ready */
	((struct ctrl *)cmem)->ready = 1;
	_mm_sfence();
	printf("donor: %u pages exported, serving node %u instance %u\n", pages,
	       client_node, inst);
	fflush(stdout);

	pushed = serve_pushes(mem, cmem, pages, timeout_s, intr);

	/* Like a segment, busy until the client disconnects. */
	for (uint64_t t = now_ns(); SCIRemoveInterrupt(intr, 0, &sci_err), sci_err == SCI_ERR_BUSY;) {
		if (now_ns() - t > 5 * NSEC_PER_SEC)
			errx(1, "interrupt still in use after 5 s");
		usleep(10000);
	}
	if (sci_err != SCI_ERR_OK)
		errx(1, "SCIRemoveInterrupt: %s (0x%x)", SCIGetErrorString(sci_err), sci_err);
	SCI(SCIUnmapSegment(rmap, 0, &sci_err));
	SCI(SCIDisconnectSegment(rseg, 0, &sci_err));
	segment_destroy(lseg, lmap);
	SCI(SCIClose(sd, 0, &sci_err));
	SCITerminate();
	getrusage(RUSAGE_SELF, &ru);
	printf("donor: pushed %u pages, applied %llu forwarded stores, clean shutdown, %.2f s CPU in %.2f s\n", pushed,
	       (unsigned long long)log_applied,
	       ru.ru_utime.tv_sec + ru.ru_utime.tv_usec / 1e6 +
	       ru.ru_stime.tv_sec + ru.ru_stime.tv_usec / 1e6,
	       (now_ns() - start) / 1e9);
	return 0;
}

void fabric_open(unsigned donor_node, unsigned inst, unsigned pages)
{
	size_t rsize = donor_size(pages);
	volatile uint8_t *lmem;
	uint64_t start = 0;
	unsigned spins = 0;

	fab.npages = pages;
	SCI(SCIInitialize(0, &sci_err));
	SCI(SCIOpen(&fab.sd, 0, &sci_err));
	lmem = segment_create(fab.sd, &fab.lseg, &fab.lmap,
			      seg_id(SEG_CLIENT, donor_node, inst), inst,
			      loff(LAND_PAGES + bg_pages));
	fab.lctrl = (struct ctrl *)lmem;
	fab.land = lmem + loff(0);

	connect_retry(fab.sd, &fab.rseg, donor_node,
		      seg_id(SEG_DONOR, local_node(), inst));
	if (SCIGetRemoteSegmentSize(fab.rseg) != rsize)
		errx(1, "the donor has a different -pages");
	SCI(fab.rmem = SCIMapRemoteSegment(fab.rseg, &fab.rmap, 0, rsize, NULL, 0, &sci_err));
	fab.rctrl = (struct ctrl *)fab.rmem;
	SCI(SCICreateMapSequence(fab.rmap, &fab.seq, 0, &sci_err));
	/* SCIStartSequence reports PENDING until earlier map errors clear. */
	while (SCIStartSequence(fab.seq, 0, &sci_err) != SCI_SEQ_OK)
		spin_guard(&start, &spins, NSEC_PER_SEC, "the map's errors to clear");
	SCI(SCICreateDMAQueue(fab.sd, &fab.dq, ADAPTER, MAX_BATCH, 0, &sci_err));

	/* The donor fills its pages before connecting back. */
	start = 0;
	while (!fab.lctrl->ready)
		spin_guard(&start, &spins, 30 * NSEC_PER_SEC, "the donor to connect");
	if (fab.lctrl->abi != FABRIC_ABI)
		errx(1, "the donor speaks fabric ABI %llu, this client %u: rebuild both",
		     (unsigned long long)fab.lctrl->abi, FABRIC_ABI);
	fab.rctrl->nslots = fetch_slots;
	_mm_sfence();
	SCI(SCIConnectInterrupt(fab.sd, &fab.intr, donor_node, ADAPTER, fab.lctrl->intno,
				SCI_INFINITE_TIMEOUT, 0, &sci_err));
}

void fabric_close(void)
{
	fab.rctrl->quit = 1;
	_mm_sfence();
	SCI(SCITriggerInterrupt(fab.intr, 0, &sci_err)); /* it may be asleep */
	SCI(SCIDisconnectInterrupt(fab.intr, 0, &sci_err));
	printf("# push: %u wakeups, %u re-triggers, %llu log appends, %llu waits for a full log\n", fab.triggers,
	       fab.retriggers, (unsigned long long)fab.log_head, (unsigned long long)fab.log_full_waits);
	SCI(SCIRemoveDMAQueue(fab.dq, 0, &sci_err));
	SCI(SCIRemoveSequence(fab.seq, 0, &sci_err));
	SCI(SCIUnmapSegment(fab.rmap, 0, &sci_err));
	SCI(SCIDisconnectSegment(fab.rseg, 0, &sci_err));
	segment_destroy(fab.lseg, fab.lmap);
	SCI(SCIClose(fab.sd, 0, &sci_err));
	SCITerminate();
}

int dma_start(sci_dma_queue_t q, uint64_t pg, unsigned slot, unsigned flags)
{
	SCI_TRY(SCIStartDmaTransfer(q, fab.lseg, fab.rseg, loff(slot), PAGE, roff(pg),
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
int dma_vec(sci_dma_queue_t q, unsigned first_slot, const uint32_t *pg,
	    unsigned k, unsigned flags)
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
	SCI_TRY(SCIStartDmaTransferVec(q, fab.lseg, fab.rseg, k, v, NULL, NULL,
				       SCI_FLAG_DMA_GLOBAL | flags, &sci_err));
	return dma_poll(q);
}

/*
 * Wake the donor. One trigger at a time suffices, since the donor then
 * scans every slot, so a thread that finds another in the call skips it.
 * A skipped trigger may be followed by a request that lands after the donor
 * looked; the callers' re-trigger covers that.
 */
static int trigger(unsigned *counter)
{
	if (__atomic_exchange_n(&fab.trig.v, 1, __ATOMIC_ACQUIRE))
		return 0;
	SCITriggerInterrupt(fab.intr, 0, &sci_err);
	__atomic_store_n(&fab.trig.v, 0, __ATOMIC_RELEASE);
	if (sci_err != SCI_ERR_OK)
		return -1;
	__atomic_fetch_add(counter, 1, __ATOMIC_RELAXED);
	return 0;
}

static void mark_dead(void)
{
	__atomic_store_n(&fab.dead.v, 1, __ATOMIC_RELAXED);
}

/* A sampled check shared by the polling loops: 1 if the donor is lost. */
static int lost_check(uint64_t *start, uint64_t *next)
{
	uint64_t now = now_ns();

	if (__atomic_load_n(&fab.dead.v, __ATOMIC_RELAXED))
		return 1;
	if (!*start) {
		*start = *next = now;
		return 0;
	}
	if (now - *start > lost_ns()) {
		mark_dead();
		return 1;
	}
	if (now - *next > RETRIGGER_NS && fab.lctrl->sleeping) {
		if (trigger(&fab.retriggers)) {
			mark_dead();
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
int push_pages(unsigned slot, const uint32_t *pg, unsigned k)
{
	struct ctrl_slot *rs = &fab.rctrl->slot[slot];
	uint64_t start = 0, next = 0;
	uint32_t seq;
	unsigned spins = 0;

	if (__atomic_load_n(&fab.dead.v, __ATOMIC_RELAXED))
		return -1;
	seq = fab.push_seq[slot].v = (fab.push_seq[slot].v + 1) & REQ_SEQ_MASK;
	if (k == 1) {
		rs->req = (uint64_t)seq << REQ_SEQ_SHIFT | 1ull << REQ_K_SHIFT | pg[0];
	} else {
		for (unsigned j = 0; j < k; j++)
			rs->list[j] = pg[j];
		_mm_sfence(); /* list lands before the request word */
		rs->req = (uint64_t)seq << REQ_SEQ_SHIFT | (uint64_t)k << REQ_K_SHIFT;
	}
	_mm_sfence();
	if (fab.lctrl->sleeping && trigger(&fab.triggers)) {
		mark_dead();
		return -1;
	}
	while (__atomic_load_n(&fab.lctrl->done[slot].v, __ATOMIC_ACQUIRE) != seq) {
		if (++spins % 64 == 0 && lost_check(&start, &next))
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
int log_append(uint32_t page, unsigned off, unsigned len, uint64_t value)
{
	uint64_t h = fab.log_head, start = 0, next = 0;
	unsigned spins = 0;
	volatile uint64_t *e;

	if (fab.lctrl->sleeping)
		return 0;
	/* Ring full: wait for the donor to advance log_done. */
	while (h - __atomic_load_n(&fab.lctrl->log_done, __ATOMIC_ACQUIRE) >= LOG_ENTRIES) {
		if (!spins)
			fab.log_full_waits++;
		if (++spins % 64 == 0 && lost_check(&start, &next))
			return -1;
		_mm_pause();
	}
	e = (volatile uint64_t *)(fab.rmem + log_off(fab.npages) + h % LOG_ENTRIES * sizeof(struct log_ent));
	e[0] = (uint32_t)(h + 1) | (uint64_t)page << 32;
	e[1] = value;
	e[2] = off | (uint64_t)len << 16;
	_mm_sfence(); /* entry lands before the head */
	__atomic_store_n(&fab.log_head, ++h, __ATOMIC_RELEASE); /* swap.c reads it unlocked */
	fab.rctrl->log_head = h;
	_mm_sfence();
	return 1;
}

/*
 * Wait until the donor has applied the first upto entries. A DMA read bypasses
 * the donor's CPU, so it must not run ahead of the log.
 */
int log_sync(uint64_t upto)
{
	uint64_t start = 0, next = 0;
	unsigned spins = 0;

	while (__atomic_load_n(&fab.lctrl->log_done, __ATOMIC_ACQUIRE) < upto) {
		if (++spins % 64 == 0 && lost_check(&start, &next))
			return -1;
		_mm_pause();
	}
	return 0;
}

/*
 * Wait for our writes to the donor to land: a PCIe read does not pass posted
 * writes. SCIStoreBarrier does not wait for them.
 */
void pio_flush(uint64_t pg)
{
	(void)*(volatile uint64_t *)rpage(pg);
}

/* One NTB connection (fab), so c is unused. */
static void *ntb_open(const char *donor, unsigned pages)
{
	unsigned node, inst;

	if (ntb_peer(donor, &node, &inst))
		errx(1, "the donor must be NODE or NODE:INST, not %s", donor);
	if (fab.npages)
		errx(1, "the ntb transport opens one connection only");
	fabric_open(node, inst, pages);
	return &fab;
}

static void ntb_close(void *c)
{
	(void)c;
	fabric_close();
}

/*
 * One DMA queue serves every slot, one transfer at a time: the holder is
 * bounded by lost_ms in dma_poll, so waiters need no timeout.
 */
static int dma_fetch(unsigned first, const uint32_t *pg, unsigned k)
{
	int r;

	while (__atomic_exchange_n(&fab.dma.v, 1, __ATOMIC_ACQUIRE))
		_mm_pause();
	if (k == 1)
		/* A plain transfer is cheaper than a one-element vector. */
		r = dma_start(fab.dq, pg[0], first, SCI_FLAG_DMA_READ) ?: dma_poll(fab.dq);
	else
		r = dma_vec(fab.dq, first, pg, k, SCI_FLAG_DMA_READ);
	__atomic_store_n(&fab.dma.v, 0, __ATOMIC_RELEASE);
	return r;
}

static const uint8_t *ntb_fetch(void *c, unsigned slot, const uint32_t *pg, unsigned k)
{
	int r;

	(void)c;
	if (__atomic_load_n(&fab.dead.v, __ATOMIC_RELAXED))
		return NULL;
	/* DMA bypasses the donor's CPU: wait for the log (see try_forward). */
	if (fetch_dma)
		r = log_sync(__atomic_load_n(&fab.log_head, __ATOMIC_ACQUIRE)) ?:
		    dma_fetch(slot * MAX_BATCH, pg, k);
	else
		r = push_pages(slot, pg, k);
	if (r) {
		mark_dead();
		return NULL;
	}
	return (const uint8_t *)landing(slot * MAX_BATCH);
}

/* The mapping outlives a dead donor; the next fetch finds out. */
static int ntb_put(void *c, uint32_t pg, const uint8_t *src)
{
	(void)c;
	memcpy((void *)rpage(pg), src, PAGE);
	_mm_sfence();
	return 0;
}

static int ntb_flush(void *c)
{
	(void)c;
	/* A DMA fetch is not ordered behind CPU writes; this read is. */
	if (fetch_dma)
		pio_flush(0);
	return 0;
}

static int ntb_forward(void *c, uint32_t pg, unsigned off, unsigned len, uint64_t value)
{
	(void)c;
	return log_append(pg, off, len, value);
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
};
