/* SPDX-License-Identifier: Apache-2.0 */
/*
 * The ring of slots through which a client puts evicted pages to a donor. No
 * SISCI here, like ntbid.h, so the unit test (test_ring.c) can include it and
 * run threads over plain memory.
 *
 * A slot is a 64-byte header and a page, guarded like a seqlock. To rewrite a
 * slot the writer first stores its seq as 0, sfence, then the header and the
 * page, sfence, and only then the new seq. A reader that sees the seq it
 * expects before its copy and the same seq after it has read a slot no write
 * touched in between; a seq of 0 means a write in progress. Slots are numbered
 * from seq 1, and seq s lives in slot (s - 1) % n of the ring, so a seq of 0
 * is a slot never written or being rewritten. One writer owns a ring and
 * numbers its slots; any number of readers may read it (a multicast group
 * delivers one writer's slots to every member). The ring does no flow control:
 * the writer must not write seq s until every reader has consumed seq s - n,
 * which ring_room checks against the lowest acknowledged seq. A reader the
 * writer lapped anyway gets RING_OVERRUN, or finds the slot at 0 and waits
 * until the new seq lands and then gets RING_OVERRUN; it never applies a torn
 * page, though a copy it abandoned may have left garbage in its page.
 *
 * Lanes: a segment may hold several rings (lanes) end to end, one per writer,
 * each with its own seq space; ring_lane carves them. A lane is a whole
 * number of slots, so lanes need not be page-aligned.
 */
#ifndef RING_H
#define RING_H

#include <immintrin.h>
#include <nmmintrin.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "transport.h"

enum {
	RING_PUT = 1,   /* copy data to page */
	RING_NOP,       /* no data: moves the seq on */
};
#define RING_DST_ALL 0xffffu /* every member applies the slot */

struct ring_slot {
	uint64_t seq;  /* written last; 0 until first used */
	uint32_t page;
	uint16_t kind; /* RING_* */
	uint16_t dst;  /* the member that applies it, or RING_DST_ALL */
	uint32_t sum;  /* crc32c of data, or 0: not checked */
	char pad[44];
	uint8_t data[PAGE];
};
_Static_assert(sizeof(struct ring_slot) == PAGE + 64, "the header is one cache line");
_Static_assert(offsetof(struct ring_slot, data) == 64, "the page follows the header");

/* A ring: n slots from slot. Never larger than a lane. */
struct ring {
	struct ring_slot *slot;
	unsigned n;
};

/* Bytes a segment needs for n slots: whole pages. */
static inline size_t ring_bytes(unsigned n)
{
	return ((size_t)n * sizeof(struct ring_slot) + PAGE - 1) / PAGE * PAGE;
}

/* Slots in each of nlanes lanes of a segment of bytes. */
static inline unsigned ring_lane_slots(size_t bytes, unsigned nlanes)
{
	return nlanes ? bytes / nlanes / sizeof(struct ring_slot) : 0;
}

/* Lane 0 .. nlanes - 1 of the segment at base; {NULL, 0} if there is no such lane. */
static inline struct ring ring_lane(void *base, size_t bytes, unsigned nlanes, unsigned lane)
{
	unsigned n = ring_lane_slots(bytes, nlanes);

	if (!n || lane >= nlanes)
		return (struct ring){ NULL, 0 };
	return (struct ring){ (struct ring_slot *)base + (size_t)lane * n, n };
}

static inline struct ring_slot *ring_at(const struct ring *r, uint64_t seq)
{
	return r->slot + (seq - 1) % r->n;
}

/* May the writer write seq, given the lowest seq every reader has consumed? */
static inline int ring_room(const struct ring *r, uint64_t seq, uint64_t acked)
{
	return seq - acked <= r->n;
}

/* crc32c of a page; never 0, which means "not checked". */
__attribute__((target("sse4.2")))
static inline uint32_t ring_sum(const void *page)
{
	const uint64_t *p = page;
	uint64_t c = ~0u;

	for (unsigned i = 0; i < PAGE / 8; i++)
		c = _mm_crc32_u64(c, p[i]);
	return ~(uint32_t)c ?: 1;
}

/*
 * Writes slot seq: seq 0 (the slot is being rewritten), sfence, header and
 * data, sfence, seq, sfence (the last pushes the write buffers out, so a reader
 * sees it soon). src is a page, or NULL for
 * RING_NOP; sum asks for a checksum. The caller numbers the slots and has made
 * room. r may be mapped write-combining: the sfence is what orders it.
 */
static inline void ring_put(const struct ring *r, uint64_t seq, unsigned kind, unsigned dst,
			    uint32_t page, const void *src, int sum)
{
	struct ring_slot *s = ring_at(r, seq);

	__atomic_store_n(&s->seq, 0, __ATOMIC_RELAXED);
	_mm_sfence();
	s->page = page;
	s->kind = kind;
	s->dst = dst;
	s->sum = src && sum ? ring_sum(src) : 0;
	if (src)
		memcpy(s->data, src, PAGE);
	_mm_sfence();
	__atomic_store_n(&s->seq, seq, __ATOMIC_RELEASE);
	_mm_sfence();
}

/* Is there anything to consume at next: a slot written for it, or a later one (a lap)? */
static inline int ring_ready(const struct ring *r, uint64_t next)
{
	return __atomic_load_n(&ring_at(r, next)->seq, __ATOMIC_ACQUIRE) >= next;
}

enum {
	RING_OVERRUN = -1, /* the writer lapped the reader: *next is lost, the region is not trustworthy */
	RING_BAD = -2,     /* a slot no reader can apply: unknown kind, page out of range, bad sum */
};

/*
 * Applies up to burst slots from *next in seq order, never beyond seq upto
 * (UINT64_MAX: no limit), and stops at the first one not yet written. Member
 * me applies a RING_PUT whose dst is RING_DST_ALL or me, copying it to page
 * region + page * PAGE; other slots are passed over. Returns the slots passed,
 * 0 if the next is not there yet, or RING_OVERRUN or RING_BAD with *next at the
 * slot that failed. The seq is read before the slot and again after the copy
 * (behind an acquire fence). The writer zeroes it before it touches the slot,
 * so a slot overwritten, finished or not, shows a different seq the second
 * time: an overrun, never a torn page applied silently. The page it was
 * copied to is then garbage, and the caller must treat the region as lost.
 */
static inline int ring_consume(const struct ring *r, uint64_t *next, uint64_t upto, unsigned burst,
			       unsigned me, uint8_t *region, unsigned pages)
{
	unsigned n = 0;

	while (n < burst && *next <= upto) {
		struct ring_slot *s = ring_at(r, *next);
		uint64_t seq = __atomic_load_n(&s->seq, __ATOMIC_ACQUIRE);
		unsigned kind, dst;
		uint32_t page, sum;
		int apply;

		if (seq < *next)
			break;
		if (seq > *next)
			return RING_OVERRUN;
		kind = s->kind;
		dst = s->dst;
		page = s->page;
		sum = s->sum;
		apply = kind == RING_PUT && (dst == RING_DST_ALL || dst == me);
		if (apply && page < pages)
			memcpy(region + (size_t)page * PAGE, s->data, PAGE);
		__atomic_thread_fence(__ATOMIC_ACQUIRE);
		if (__atomic_load_n(&s->seq, __ATOMIC_ACQUIRE) != seq)
			return RING_OVERRUN;
		if (kind != RING_PUT && kind != RING_NOP)
			return RING_BAD;
		if (apply && (page >= pages || (sum && sum != ring_sum(region + (size_t)page * PAGE))))
			return RING_BAD;
		(*next)++;
		n++;
	}
	return n;
}

#endif
