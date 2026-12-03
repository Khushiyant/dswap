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
 */
#ifndef FABRIC_H
#define FABRIC_H

#include "ntbid.h"
#include "sisci_api.h"
#include "transport.h"

#define ADAPTER       0
/* Bumped when the layout of either segment changes. */
#define FABRIC_ABI    2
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
	volatile uint64_t quit;  /* donor: client is done */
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
};
_Static_assert(sizeof(struct ctrl_slot) == 128, "a slot is two cache lines");
_Static_assert(sizeof(struct ctrl_word) == 64, "a word is one cache line");
_Static_assert(sizeof(struct ctrl) == 2048, "the on-wire layout of FABRIC_ABI 2");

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

/* The client's connection. */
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
	/* Each word is a cache line of its own (aligned in struct ctrl_word). */
	struct ctrl_word push_seq[FETCH_SLOTS_MAX]; /* v: last seq, per slot */
	struct ctrl_word dead;   /* v: the donor was lost, fail every fetch */
	struct ctrl_word trig;   /* v: a thread is triggering the donor */
	struct ctrl_word dma;    /* v: the DMA queue is in use */
	unsigned triggers, retriggers;
	uint64_t log_head; /* entries appended; written under the swap lock */
	uint64_t log_full_waits;
};

extern struct fabric fab;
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

static inline volatile uint8_t *rpage(uint64_t pg)
{
	return fab.rmem + roff(pg);
}

static inline volatile uint8_t *landing(unsigned slot)
{
	return fab.land + (size_t)PAGE * slot;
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

void fabric_open(unsigned donor_node, unsigned inst, unsigned pages);
void fabric_close(void);

/* These and push_pages return 0, or -1 if the donor is lost. */
int dma_start(sci_dma_queue_t q, uint64_t pg, unsigned slot, unsigned flags);
int dma_poll(sci_dma_queue_t q);
int dma_vec(sci_dma_queue_t q, unsigned first_slot, const uint32_t *pg,
	    unsigned k, unsigned flags);
/*
 * Asks the donor to push pg[0..k) into the slot's landing pages, from page
 * slot * MAX_BATCH; the caller owns the slot. -1 on an error or no answer in
 * lost_ms.
 */
int push_pages(unsigned slot, const uint32_t *pg, unsigned k);
/* 1 appended, 0 declined (the donor sleeps), -1 lost */
int log_append(uint32_t page, unsigned off, unsigned len, uint64_t value);
int log_sync(uint64_t upto);
void pio_flush(uint64_t pg);

#endif
