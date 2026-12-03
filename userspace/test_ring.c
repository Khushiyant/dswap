// SPDX-License-Identifier: Apache-2.0
/*
 * Unit test for ring.h: threads over plain memory, no SISCI. Build it under
 * ThreadSanitizer too (make test-ring-tsan): a slot published before its data,
 * or an acknowledged slot rewritten while being read, is a reported race.
 */
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>

#include "ring.h"

#define CHECK(c)                                                         \
	do {                                                             \
		if (!(c)) {                                              \
			fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #c); \
			exit(1);                                         \
		}                                                        \
	} while (0)

#define PAGES 50

/* The word i of the page put as seq. */
static uint64_t word(uint64_t seq, unsigned i)
{
	return seq * 0x9e3779b97f4a7c15ull + i;
}

static void make_page(uint8_t *p, uint64_t seq)
{
	for (unsigned i = 0; i < PAGE / 8; i++)
		((uint64_t *)p)[i] = word(seq, i);
}

static int page_is(const uint8_t *p, uint64_t seq)
{
	for (unsigned i = 0; i < PAGE / 8; i++)
		if (((const uint64_t *)p)[i] != word(seq, i))
			return 0;
	return 1;
}

static struct ring mk(unsigned n)
{
	struct ring r = { aligned_alloc(PAGE, ring_bytes(n)), n };

	CHECK(r.slot);
	memset(r.slot, 0, ring_bytes(n));
	return r;
}

static uint32_t page_of(uint64_t seq)
{
	return seq * 2654435761ull % PAGES;
}

/* Lanes are disjoint, whole slots, and inside the segment. */
static void test_lanes(void)
{
	size_t bytes = 32u << 20;
	char *seg = malloc(bytes);
	unsigned n = ring_lane_slots(bytes, 1);

	CHECK(ring_bytes(1) == PAGE * 2 && ring_bytes(64) == 65 * PAGE);
	CHECK(n == bytes / sizeof(struct ring_slot) && n == 8065);
	for (unsigned lanes = 1; lanes <= 16; lanes++) {
		struct ring prev = ring_lane(seg, bytes, lanes, 0);

		CHECK(prev.slot == (struct ring_slot *)seg && prev.n == ring_lane_slots(bytes, lanes));
		for (unsigned l = 1; l < lanes; l++) {
			struct ring r = ring_lane(seg, bytes, lanes, l);

			CHECK(r.n == prev.n && r.slot == prev.slot + prev.n);
			prev = r;
		}
		CHECK((char *)(prev.slot + prev.n) <= seg + bytes);
		CHECK(!ring_lane(seg, bytes, lanes, lanes).slot);
	}
	CHECK(!ring_lane(seg, bytes, 0, 0).slot);
	CHECK(!ring_lane(seg, sizeof(struct ring_slot) - 1, 1, 0).slot);
	free(seg);
}

/* A writer and a reader through a small ring: wrap, flow control, order. */
struct pair {
	struct ring r;
	uint64_t total, tail, acked, first, applied; /* seqs first..total; applied: how many */
	uint8_t *region;
	int failed;
};

static void *writer(void *arg)
{
	struct pair *p = arg;
	uint8_t page[PAGE];

	for (uint64_t seq = p->first; seq <= p->total; seq++) {
		while (!ring_room(&p->r, seq, __atomic_load_n(&p->acked, __ATOMIC_ACQUIRE)))
			_mm_pause();
		make_page(page, seq);
		ring_put(&p->r, seq, RING_PUT, RING_DST_ALL, page_of(seq), page, seq % 3 == 0);
		__atomic_store_n(&p->tail, seq, __ATOMIC_RELEASE);
	}
	return NULL;
}

static void *reader(void *arg)
{
	struct pair *p = arg;
	uint64_t next = p->first;

	while (next <= p->total) {
		int n = ring_consume(&p->r, &next, UINT64_MAX, 1 + next % 8, 1, p->region, PAGES);

		if (n < 0) {
			p->failed = n;
			return NULL;
		}
		p->applied += n;
		if (n)
			__atomic_store_n(&p->acked, next - 1, __ATOMIC_RELEASE);
		else
			_mm_pause();
	}
	return NULL;
}

/*
 * The ring is already in use: slots 1..first-1 were put and are still there,
 * and the reader starts at first (which may be past n, so every slot holds an
 * older lap), the writer carrying on from first. The reader applies exactly
 * first..total, and pages last put before first stay untouched.
 */
static void test_threads_from(unsigned n, uint64_t total, uint64_t first)
{
	struct pair p = { mk(n), total, first - 1, first - 1, first, 0, calloc(PAGES, PAGE), 0 };
	uint8_t page[PAGE];
	pthread_t w, r;

	CHECK(p.region);
	for (uint64_t seq = 1; seq < first; seq++) {
		make_page(page, seq);
		ring_put(&p.r, seq, RING_PUT, RING_DST_ALL, page_of(seq), page, 0);
	}
	pthread_create(&r, NULL, reader, &p);
	pthread_create(&w, NULL, writer, &p);
	pthread_join(w, NULL);
	pthread_join(r, NULL);
	CHECK(!p.failed);
	CHECK(p.acked == total && p.applied == total - first + 1);
	/* Each page holds the last write to it from first on, else it was never written. */
	for (unsigned pg = 0; pg < PAGES; pg++) {
		uint64_t last = 0;

		for (uint64_t s = first; s <= total; s++)
			if (page_of(s) == pg)
				last = s;
		if (last)
			CHECK(page_is(p.region + (size_t)pg * PAGE, last));
		else
			for (unsigned i = 0; i < PAGE; i++)
				CHECK(!p.region[(size_t)pg * PAGE + i]);
	}
	free(p.region);
	free(p.r.slot);
}

static void test_threads(unsigned n, uint64_t total)
{
	test_threads_from(n, total, 1);
}

/* The reader polls slots as the writer publishes them: a seen seq has its data. */
struct early {
	struct ring r;
	unsigned count;
	int bad;
};

static void *early_writer(void *arg)
{
	struct early *e = arg;
	uint8_t page[PAGE];

	for (uint64_t seq = 1; seq <= e->count; seq++) {
		make_page(page, seq);
		ring_put(&e->r, seq, RING_PUT, RING_DST_ALL, page_of(seq), page, 0);
	}
	return NULL;
}

static void *early_reader(void *arg)
{
	struct early *e = arg;

	for (uint64_t seq = 1; seq <= e->count; seq++) {
		struct ring_slot *s = ring_at(&e->r, seq);

		while (__atomic_load_n(&s->seq, __ATOMIC_ACQUIRE) != seq)
			_mm_pause();
		if (s->page != page_of(seq) || s->kind != RING_PUT || !page_is(s->data, seq))
			e->bad = 1;
	}
	return NULL;
}

static void test_seq_last(void)
{
	struct early e = { mk(2048), 2048, 0 };
	pthread_t w, r;

	pthread_create(&r, NULL, early_reader, &e);
	pthread_create(&w, NULL, early_writer, &e);
	pthread_join(w, NULL);
	pthread_join(r, NULL);
	CHECK(!e.bad);
	free(e.r.slot);
}

/* A reader that falls a lap behind is told, and one that keeps up is not. */
static void test_overrun(void)
{
	struct ring r = mk(64);
	uint8_t page[PAGE], region[PAGES * PAGE];
	uint64_t next = 1;

	make_page(page, 7);
	for (uint64_t s = 1; s <= 64; s++)
		ring_put(&r, s, RING_PUT, RING_DST_ALL, 3, page, 0);
	CHECK(ring_ready(&r, 1) && !ring_ready(&r, 65));
	CHECK(ring_consume(&r, &next, UINT64_MAX, 100, 1, region, PAGES) == 64 && next == 65);
	CHECK(ring_consume(&r, &next, UINT64_MAX, 100, 1, region, PAGES) == 0 && next == 65);
	/* The room check: a full ring has none until the reader acknowledges. */
	CHECK(ring_room(&r, 64, 0) && !ring_room(&r, 65, 0) && ring_room(&r, 65, 1));
	for (uint64_t s = 65; s <= 64 + 64 + 5; s++) /* lap the reader once and a bit */
		ring_put(&r, s, RING_PUT, RING_DST_ALL, 3, page, 0);
	CHECK(ring_ready(&r, 65));
	CHECK(ring_consume(&r, &next, UINT64_MAX, 100, 1, region, PAGES) == RING_OVERRUN && next == 65);
	free(r.slot);
}

/* Slots for another member, NOPs and the limit upto. */
static void test_dst(void)
{
	struct ring r = mk(64);
	uint8_t page[PAGE], region[PAGES * PAGE];
	uint64_t next = 1;

	memset(region, 0xee, sizeof(region));
	memset(page, 0x11, PAGE);
	ring_put(&r, 1, RING_PUT, 5, 1, page, 0);            /* another member */
	ring_put(&r, 2, RING_PUT, 3, 2, page, 0);            /* mine */
	ring_put(&r, 3, RING_NOP, RING_DST_ALL, 0, NULL, 0); /* nothing */
	ring_put(&r, 4, RING_PUT, RING_DST_ALL, 4, page, 1); /* everyone, checked */
	ring_put(&r, 5, RING_PUT, 4, 5, page, 0);            /* another member */
	CHECK(ring_consume(&r, &next, 3, 100, 3, region, PAGES) == 3 && next == 4); /* upto */
	CHECK(ring_consume(&r, &next, UINT64_MAX, 1, 3, region, PAGES) == 1 && next == 5); /* burst */
	CHECK(ring_consume(&r, &next, UINT64_MAX, 100, 3, region, PAGES) == 1 && next == 6);
	for (unsigned pg = 0; pg < 6; pg++)
		CHECK((region[(size_t)pg * PAGE] == 0x11) == (pg == 2 || pg == 4));
	CHECK(region[PAGE] == 0xee && region[5 * PAGE] == 0xee && region[0] == 0xee);
	free(r.slot);
}

/* What no reader can apply stops it at that slot, and a pass over one does not. */
static void test_bad(void)
{
	struct ring r = mk(64);
	uint8_t page[PAGE], region[PAGES * PAGE];
	uint64_t next;

	make_page(page, 1);
	ring_put(&r, 1, RING_PUT, RING_DST_ALL, PAGES, page, 0); /* out of range */
	next = 1;
	CHECK(ring_consume(&r, &next, UINT64_MAX, 8, 1, region, PAGES) == RING_BAD && next == 1);
	ring_put(&r, 2, RING_PUT, 9, PAGES, page, 0); /* not mine: its page is not mine to judge */
	ring_put(&r, 3, RING_NOP + 5, RING_DST_ALL, 0, NULL, 0); /* unused kind */
	next = 2;
	CHECK(ring_consume(&r, &next, UINT64_MAX, 8, 1, region, PAGES) == RING_BAD && next == 3);
	ring_put(&r, 4, RING_PUT, RING_DST_ALL, 1, page, 1);
	r.slot[3].data[100] ^= 1; /* corrupted after the sum */
	next = 4;
	CHECK(ring_consume(&r, &next, UINT64_MAX, 8, 1, region, PAGES) == RING_BAD && next == 4);
	r.slot[3].data[100] ^= 1;
	CHECK(ring_consume(&r, &next, UINT64_MAX, 8, 1, region, PAGES) == 1 && next == 5);
	CHECK(page_is(region + PAGE, 1));
	free(r.slot);
}

/* A slot caught mid-rewrite (seq zeroed, data half new) is not applied, and once the new seq lands it is an overrun. */
static void test_midwrite(void)
{
	struct ring r = mk(4);
	uint8_t page[PAGE], region[PAGES * PAGE];
	struct ring_slot *s = ring_at(&r, 1);
	uint64_t next = 1;

	memset(region, 0xee, sizeof region);
	make_page(page, 1);
	ring_put(&r, 1, RING_PUT, RING_DST_ALL, 3, page, 0);
	__atomic_store_n(&s->seq, 0, __ATOMIC_RELAXED); /* the writer starts lap 2 of slot 0 */
	make_page(page, 5);
	memcpy(s->data, page, PAGE / 2);
	CHECK(ring_consume(&r, &next, UINT64_MAX, 8, 1, region, PAGES) == 0 && next == 1);
	CHECK(region[3 * PAGE] == 0xee); /* nothing was copied */
	memcpy(s->data, page, PAGE);
	__atomic_store_n(&s->seq, 5, __ATOMIC_RELEASE);
	CHECK(ring_consume(&r, &next, UINT64_MAX, 8, 1, region, PAGES) == RING_OVERRUN && next == 1);
	free(r.slot);
}

int main(void)
{
	test_lanes();
	test_threads(64, 100000);
	test_threads(256, 50000);
	test_threads_from(64, 100000, 41);  /* first <= n */
	test_threads_from(64, 100000, 64 * 5 + 7); /* first > n, older laps in every slot */
	test_seq_last();
	test_overrun();
	test_dst();
	test_bad();
	test_midwrite();
	puts("ring: ok");
	return 0;
}
