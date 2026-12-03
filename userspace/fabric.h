/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SISCI transport and helpers shared by pagebench and uswap.
 *
 * A donor exports a segment of pages; a client maps it over the NTB and can
 * ask the donor's CPU to push pages back. Page 0 of each segment holds a
 * struct ctrl. Donor segment: pages [1, pages] hold data, then bg_pages of
 * background traffic. Client segment: pages [1, LAND_PAGES] are landing pages,
 * MAX_BATCH per fetch slot (slot s from page s * MAX_BATCH), then bg_pages as
 * a background source, after the last slot's. Only pagebench sets bg_pages.
 *
 * An idle donor sleeps in SCIWaitForInterrupt. It sets ctrl.sleeping in the
 * client segment first and the client triggers its interrupt after each
 * request. The two writes can cross, so the client triggers again if a
 * request waits too long.
 *
 * Write forwarding: after bg_pages the donor segment holds a ring of
 * LOG_ENTRIES stores. The client appends an entry (stores, sfence, new
 * log_head, sfence); the donor applies entries in order, before any later
 * request, and publishes the count in ctrl.log_done.
 *
 * Ring mode (ring_mode, -ring on both sides): puts are not posted into the
 * donor's pages. The donor keeps its pages in private memory, which may be
 * larger than a SISCI segment can be, and exports only its ctrl page and a
 * ring of RING_SLOTS slots (ring.h). The client writes each evicted page to
 * the next slot and the donor, in its serve loop, copies the slots in seq order
 * to its pages and publishes the seq consumed in ctrl.ring_done. Fetches are
 * still pushed by the donor; before serving one it applies the ring up to
 * the slot the client names in ctrl.need[slot], the newest put at the time,
 * so a fetch never reads a page whose put is still in the ring. Where the ring
 * is mapped is the ring_source hook below; the core's is a unicast ring
 * inside the donor segment, one per client.
 */
#ifndef FABRIC_H
#define FABRIC_H

#include "ntbid.h"
#include "ring.h"
#include "sisci_api.h"
#include "transport.h"

#define ADAPTER       0
/* Bumped when the layout of either segment changes. */
#define FABRIC_ABI    4
/* One forwarded store: the low len bytes of value go to byte off of page. */
struct log_ent {
	uint32_t seq; /* index + 1, to catch a broken ordering */
	uint32_t page;
	uint64_t value;
	uint16_t off, len;
};
_Static_assert(sizeof(struct log_ent) == 24, "log_append packs three words by hand");

#define LOG_ENTRIES   2048
#define LOG_PAGES     (LOG_ENTRIES * sizeof(struct log_ent) / PAGE)

/*
 * A request is seq << REQ_SEQ_SHIFT | k << REQ_K_SHIFT | page. One page fits
 * in the word, so the donor need not read list[] back across the NTB; k > 1
 * takes its pages from list[]. The sequence wraps and is compared masked;
 * requests on one slot are serialized, so neighbouring sequences always
 * differ.
 *
 * Each fetch slot (transport.h) has its own request word, list, completion
 * word and landing pages (MAX_BATCH of them, from page slot * MAX_BATCH), and
 * no two slots share a cache line or a word. The donor serves them in turn.
 */
#define REQ_K_SHIFT   32
#define REQ_SEQ_SHIFT 37
#define REQ_K_MASK    0x1full
#define REQ_SEQ_MASK  ((1ull << (64 - REQ_SEQ_SHIFT)) - 1)
_Static_assert(MAX_BATCH <= REQ_K_MASK, "k does not fit the request word");

#define LAND_PAGES (FETCH_SLOTS_MAX * MAX_BATCH)

struct ctrl_slot {
	volatile uint64_t req;   /* donor: request, see REQ_* */
	char pad[56];
	volatile uint32_t list[MAX_BATCH]; /* donor: pages when k > 1 */
};
struct ctrl_word {
	volatile uint64_t v;
} __attribute__((aligned(64)));

/*
 * One cache line per field (the segment is page-aligned), so a write never
 * disturbs a poll of another. A comment says whose segment holds the field;
 * the other side writes it.
 */
struct ctrl {
	volatile uint64_t abi;   /* client: donor's FABRIC_ABI, before ready */
	char padabi[56];
	volatile uint64_t nslots; /* donor: client's fetch_slots, before a request */
	char padns[56];
	volatile uint64_t quit;  /* donor: the client's token once it is done */
	char pad1[56];
	volatile uint64_t ready; /* client: donor has mapped it */
	char pad3[56];
	volatile uint64_t sleeping; /* client: donor awaits interrupt */
	char pad4[56];
	volatile uint32_t intno; /* client: donor's irq, before ready */
	char pad5[60];
	volatile uint64_t log_head; /* donor: entries appended */
	char pad6[56];
	volatile uint64_t log_done; /* client: entries applied */
	char pad7[56];
	struct ctrl_slot slot[FETCH_SLOTS_MAX];
	struct ctrl_word done[FETCH_SLOTS_MAX]; /* client: last served seq */
	struct ctrl_word need[FETCH_SLOTS_MAX]; /* donor: ring seq to apply before the slot's request */
	struct ctrl_word ring_done; /* client: ring seq applied, all of 1..v */
	struct ctrl_word ring_slots; /* client: slots in the donor's ring, 0: no ring; before ready */
	struct ctrl_word donor_pages; /* client: the donor's -pages; before ready */
	/*
	 * Last, so that every field above keeps its ABI 2 offset and a peer of
	 * the other ABI is found by abi, which stays first.
	 */
	volatile uint64_t token; /* client: names this connection attempt, see quit */
	char padtok[56];
};
_Static_assert(sizeof(struct ctrl_slot) == 128, "a slot is two cache lines");
_Static_assert(sizeof(struct ctrl_word) == 64, "a word is one cache line");
_Static_assert(sizeof(struct ctrl) == 2816, "the on-wire layout of FABRIC_ABI 4");
_Static_assert(sizeof(struct ctrl) <= PAGE, "the ctrl is page 0");

extern __thread sci_error_t sci_err;

/* Like SCI(), for functions returning int: -1 (donor lost) on failure. */
#define SCI_TRY(call)                                  \
	do {                                           \
		call;                                  \
		if (sci_err != SCI_ERR_OK)             \
			return -1;                     \
	} while (0)

/* Run a SISCI call that reports via sci_err; exit on failure. */
#define SCI(call)                                                        \
	do {                                                             \
		call;                                                    \
		if (sci_err != SCI_ERR_OK)                               \
			errx(1, "%s:%d: %s: %s (0x%x)", __FILE__,        \
			     __LINE__, #call, SCIGetErrorString(sci_err), \
			     sci_err);                                   \
	} while (0)

/*
 * The ring. A ring_tx is the client's end: one writer numbering slots, and
 * the donors (peers) that must consume each before its slot is reused. In the
 * core there is one ring per connection and the connection is its only peer.
 * A ring shared by several donors (a multicast group, in the enterprise
 * build) is one ring_tx whose peer[] holds all their connections, each of which
 * points its tx at it: the writer then waits for the slowest peer's ring_done,
 * and every fetch names the shared tail. The peers array is read without a lock
 * by waiters; change it only with no put or flush running.
 */
#define RING_PEERS 8
#define RING_SLOTS 256 /* the core's unicast ring: 1 MiB per client */
#define RING_OFF   PAGE /* the ring follows the ctrl page in the donor's segment */
_Static_assert(RING_SLOTS * sizeof(struct ring_slot) % PAGE == 0, "a ring is whole pages");

struct fabric;
struct ring_tx {
	struct ring ring;
	struct fabric *peer[RING_PEERS]; /* ring_done of each: lctrl->ring_done.v */
	unsigned npeer;
	struct ctrl_word lock; /* v: a put holds the ring; slots are written in seq order */
	struct ctrl_word tail; /* v: last seq written; stored under lock, read by anyone */
	struct {
		uint64_t puts, full_waits; /* under lock */
	} st __attribute__((aligned(64)));
};

/* Sets up tx to write ring, to be consumed by peer[0 .. npeer), at most RING_PEERS. */
void ring_tx_init(struct ring_tx *tx, struct ring ring, struct fabric *const *peer, unsigned npeer);
/* Writes pg as the next slot, waiting for room; dst is a member or RING_DST_ALL. 0, or -1 if a peer is lost. */
int ring_tx_put(struct ring_tx *tx, uint32_t pg, const uint8_t *src, unsigned dst);
/* Waits until every peer has applied every put that returned before the call. 0, or -1 if a peer is lost. */
int ring_tx_flush(struct ring_tx *tx);

/*
 * THE SEAM for a ring that is not the core's. A ring_source says where a ring
 * lives; the core's, ring_unicast, puts it in the donor's per-client segment.
 * An enterprise build sets ring_src before opening or serving (and before any
 * thread starts) to map something else, such as a segment that a donor made with
 * SCI_FLAG_BROADCAST and its clients connect to as a multicast group. What
 * stays the same: the slot format, the donor's ctrl (ring_done is per
 * connection, so each donor acknowledges on its own), and the serve loop. The
 * hooks run once per connection, in fabric_open or run_donor, and exit or
 * return -1 with a warning on failure.
 */
struct ring_map {
	struct ring ring;
	void *priv; /* the source's, e.g. its multicast connection */
};

struct ring_source {
	const char *name;
	/* Bytes of ring the donor's per-client segment holds after the ctrl page; 0 if the ring is elsewhere. */
	size_t seg_bytes;
	/*
	 * Donor: the ring it reads, for the client at client/inst. seg is the donor's
	 * per-client segment, mapped; ctrl is its page 0 and seg + RING_OFF what seg_bytes made.
	 * A group donor creates its group segment here.
	 */
	int (*donor_attach)(sci_desc_t sd, volatile uint8_t *seg, unsigned client, unsigned inst,
			    struct ring_map *m);
	void (*donor_detach)(struct ring_map *m); /* may be NULL */
	/* Donor: the first seq to apply, asked once the client has named its fetch slots, so
	 * whatever client_attach wrote into the segment has landed. NULL: 1. 0: give up. */
	uint64_t (*donor_first)(struct ring_map *m, volatile uint8_t *seg);
	/*
	 * Client: the ring f writes, once f's donor is ready (f->rctrl and f->rmem are mapped;
	 * f->lctrl->ring_slots is the donor's slot count). The core then makes f's ring_tx over
	 * it; a source that shares one ring replaces f->tx afterwards (see ring_tx).
	 */
	int (*client_attach)(struct fabric *f, struct ring_map *m);
	void (*client_detach)(struct fabric *f, struct ring_map *m); /* may be NULL */
};
extern const struct ring_source ring_unicast;
extern const struct ring_source *ring_src; /* default &ring_unicast */

/*
 * One client connection to one donor instance. A process may hold several,
 * to different donors or instances; each has its own segments, maps, DMA
 * queue, sequences, fetch slots, dead flag and donor interrupt. The segment
 * IDs (ntbid.h) name the donor's node and instance, so two connections never
 * collide, and a second one to the same donor instance is refused.
 */
struct fabric {
	sci_desc_t sd;
	sci_local_segment_t lseg;
	sci_remote_segment_t rseg;
	sci_map_t lmap, rmap;
	sci_sequence_t seq;
	sci_dma_queue_t dq;
	volatile uint8_t *rmem; /* donor segment, mapped over the NTB */
	volatile uint8_t *land; /* landing slot 0 */
	struct ctrl *rctrl, *lctrl;
	sci_remote_interrupt_t intr; /* the donor's, triggered to wake it */
	unsigned npages;
	unsigned node, inst; /* the donor */
	uint64_t token; /* ctrl.token, which the donor's quit must match */
	int sisci; /* holds a reference on the process's SISCI */
	int lavail; /* the landing segment is available: a donor may be serving us */
	int closing; /* teardown has begun: segment events no longer matter */
	int pinned; /* the disconnect failed, so SISCI may still call seg_event with f: never freed */
	struct ring_map rm; /* ring mode: where we put; rm.ring.slot is NULL otherwise */
	struct ring_tx *tx; /* ring mode: the ring our puts go to, &own_tx in the core */
	struct ring_tx own_tx;
	struct fabric *stuck_next; /* on the list of connections that could not be removed */
	/*
	 * Each word below is a cache line of its own (aligned in struct
	 * ctrl_word), so a thread's write never disturbs another's read of
	 * the pointers above or of a neighbouring word.
	 */
	struct ctrl_word push_seq[FETCH_SLOTS_MAX]; /* v: last seq, per slot */
	struct ctrl_word dead;   /* v: the donor was lost, fail every fetch and put */
	struct ctrl_word trig;   /* v: a thread is triggering the donor */
	struct ctrl_word dma;    /* v: the DMA queue is in use */
	struct {
		unsigned triggers, retriggers; /* any thread, atomically */
	} wake __attribute__((aligned(64)));
	struct {
		uint64_t head; /* entries appended; written under the swap lock */
		uint64_t full_waits;
	} log __attribute__((aligned(64)));
};

extern int fetch_dma; /* fetch with the DMA engine, not the donor CPU */
extern unsigned bg_pages; /* spare pages after the data, in both segments */

static inline size_t roff(uint64_t pg)
{
	return (size_t)PAGE * (pg + 1);
}

static inline size_t loff(unsigned slot)
{
	return (size_t)PAGE * (slot + 1);
}

static inline volatile uint8_t *rpage(const struct fabric *f, uint64_t pg)
{
	return f->rmem + roff(pg);
}

static inline volatile uint8_t *landing(const struct fabric *f, unsigned slot)
{
	return f->land + (size_t)PAGE * slot;
}

int run_donor(unsigned client_node, unsigned inst, unsigned pages,
	      unsigned timeout_s);

/* Local segment of size bytes, zeroed and available; exits on error. */
volatile uint8_t *segment_create(sci_desc_t sd, sci_local_segment_t *seg,
				 sci_map_t *map, unsigned id, unsigned inst,
				 size_t size, unsigned flags);
void segment_destroy(sci_local_segment_t seg, sci_map_t map);
/* Connects to a segment, retrying for 30 s while its owner starts up. */
void connect_retry(sci_desc_t sd, sci_remote_segment_t *seg, unsigned node,
		   unsigned id);
unsigned local_node(void);

/*
 * Connects to a donor; exits on any failure. It waits 30 s for the donor to
 * appear, and the time to fill pages at 256 MiB/s, which a donor does first.
 */
struct fabric *fabric_open(unsigned donor_node, unsigned inst, unsigned pages);
/*
 * Like fabric_open, but never exits: after a warning it returns NULL, having
 * released everything it made. It waits wait_ns in all (0: a default of 5 s
 * plus the fill time), and then up to 1 s more for a landing segment its
 * donor still holds. If that donor does not let go, the connection is kept
 * on a list and its landing segment stays registered, so opens of the
 * instance fail and say why; every open retries the removal, and the
 * instance is usable again once the donor has let go. Callable while the
 * client runs.
 */
struct fabric *fabric_try_open(unsigned donor_node, unsigned inst, unsigned pages,
			       uint64_t wait_ns);
/*
 * Disconnects and frees f, even if the donor is lost or an error occurs on
 * the way; never exits. Returns the number of errors, each warned about,
 * which a lost donor makes likely and the caller may ignore. No other call
 * on f may be running or start: the donor's memory is unmapped and f freed,
 * so a thread still in push_pages or a put would fault. The caller stops
 * routing to f first.
 */
int fabric_close(struct fabric *f);

/* These and push_pages return 0, or -1 if the donor is lost. */
int dma_start(const struct fabric *f, sci_dma_queue_t q, uint64_t pg, unsigned slot,
	      unsigned flags);
int dma_poll(sci_dma_queue_t q);
int dma_vec(const struct fabric *f, sci_dma_queue_t q, unsigned first_slot,
	    const uint32_t *pg, unsigned k, unsigned flags);
/*
 * Asks the donor to push pg[0..k) into the slot's landing pages, from page
 * slot * MAX_BATCH; the caller owns the slot. -1 on an error or no answer in
 * lost_ms.
 */
int push_pages(struct fabric *f, unsigned slot, const uint32_t *pg, unsigned k);
/* 1 appended, 0 declined (the donor sleeps), -1 lost */
int log_append(struct fabric *f, uint32_t page, unsigned off, unsigned len,
	       uint64_t value);
int log_sync(struct fabric *f, uint64_t upto);
void pio_flush(const struct fabric *f, uint64_t pg);

#endif
