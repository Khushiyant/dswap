/* SPDX-License-Identifier: Apache-2.0 */
/*
 * The ring of slots mcastbench and mcastprobe put through a unicast segment
 * or a multicast group. A slot is a 64-byte header (seq and page number) and
 * the page. The writer stores the page, sfence, then the seq, so a reader
 * that sees its next seq finds the page behind it.
 */
#ifndef MCAST_H
#define MCAST_H

#include <immintrin.h>
#include <string.h>

#include "transport.h"

#define RING       128
#define CLOSE_PAGE UINT32_MAX /* a slot with this page ends the run */

struct slot {
	volatile uint64_t seq; /* written last; 0 until first used */
	volatile uint32_t page;
	char pad[52];
	uint8_t data[PAGE];
};
_Static_assert(sizeof(struct slot) == PAGE + 64, "the header is one cache line");
#define RING_BYTES (RING * sizeof(struct slot))
_Static_assert(RING_BYTES % PAGE == 0, "a segment is whole pages");

static inline volatile struct slot *slot_of(volatile struct slot *ring, uint64_t seq)
{
	return ring + (seq - 1) % RING;
}

/* The page put as seq; both sides compute it, so the reader can check it. */
static inline uint32_t page_of(uint64_t seq, unsigned pages)
{
	return seq * 2654435761ull % pages;
}

/* Ordered, like fabric.c's writes: the page lands before the seq. */
static inline void put_slot(volatile struct slot *s, uint64_t seq, uint32_t page, const void *src)
{
	s->page = page;
	memcpy((void *)s->data, src, PAGE);
	_mm_sfence();
	s->seq = seq;
	_mm_sfence();
}

#endif
