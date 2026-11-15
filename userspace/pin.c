// SPDX-License-Identifier: Apache-2.0
/*
 * Pins keep a system call on region memory from losing its pages.
 *
 * Such a call fails with EFAULT on a missing page (the uffd is
 * UFFD_USER_MODE_ONLY), so preload.c, around the call:
 *   1. publishes its buffers' page ranges (swap_pin, seq_cst),
 *   2. touches every page from user mode so a fault serves it,
 *   3. checks under the state lock that every page is RESIDENT
 *      (swap_resident), and goes back to 2 if not,
 *   4. makes the call, then unpins.
 * The evictor (stage_oldest) takes the FIFO head only if pin_hit() says it
 * is unpinned; otherwise the page goes to the tail.
 *
 * A pinned page stays mapped from step 3 to the end of the call because
 * victim choice and step 3 both run under the state lock, so one is first:
 *   - Choice first: it may have missed the pin, so the page is MOVING,
 *     STAGED or REMOTE at step 3, never RESIDENT. Step 3 fails and the
 *     thread touches again.
 *   - Step 3 first: the pin was published before it took the lock, and any
 *     later choice takes the lock after it was released (ticket lock,
 *     acquire/release), so it sees the pin and skips the page.
 *
 * swap_check must leave room for every pinning thread's pin_pages on top of
 * what faults need. The slot table is fixed: a thread claims a slot on its
 * first pin and returns it on exit; at most pin_threads may hold one.
 */
#include <pthread.h>

#include "swap.h"

#define MAX_PIN_THREADS 256

unsigned pin_pages, pin_threads;
uint64_t pin_skips;

static struct pinslot {
	uint32_t used, n; /* n: ranges pinned, 0 when unpinned */
	struct page_range r[PIN_RANGES];
} __attribute__((aligned(64))) slots[MAX_PIN_THREADS];
static unsigned hwm; /* slots[0..hwm) have been claimed at some time */
static __thread struct pinslot *mine;
static pthread_key_t key;
static pthread_once_t key_once = PTHREAD_ONCE_INIT;

static void give_back(void *p)
{
	struct pinslot *s = p;

	__atomic_store_n(&s->n, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s->used, 0, __ATOMIC_RELEASE);
}

static void make_key(void)
{
	pthread_key_create(&key, give_back);
}

static struct pinslot *claim(void)
{
	unsigned cap = pin_threads < MAX_PIN_THREADS ? pin_threads : MAX_PIN_THREADS;

	pthread_once(&key_once, make_key);
	for (unsigned i = 0; i < cap; i++) {
		uint32_t unused = 0;
		unsigned h = __atomic_load_n(&hwm, __ATOMIC_RELAXED);

		if (!__atomic_compare_exchange_n(&slots[i].used, &unused, 1, 0, __ATOMIC_ACQ_REL,
						 __ATOMIC_RELAXED))
			continue;
		while (h < i + 1 &&
		       !__atomic_compare_exchange_n(&hwm, &h, i + 1, 0, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED))
			;
		pthread_setspecific(key, &slots[i]);
		return &slots[i];
	}
	errx(1, "more than %u threads pin region memory at once; raise USWAP_THREADS", cap);
}

void swap_pin(const struct page_range *r, unsigned n)
{
	struct pinslot *s = mine ? mine : (mine = claim());

	for (unsigned i = 0; i < n; i++) {
		__atomic_store_n(&s->r[i].first, r[i].first, __ATOMIC_RELAXED);
		__atomic_store_n(&s->r[i].end, r[i].end, __ATOMIC_RELAXED);
	}
	__atomic_store_n(&s->n, n, __ATOMIC_SEQ_CST);
}

void swap_unpin(void)
{
	__atomic_store_n(&mine->n, 0, __ATOMIC_SEQ_CST);
}

int pin_hit(uint32_t page)
{
	unsigned h = __atomic_load_n(&hwm, __ATOMIC_SEQ_CST);

	for (unsigned i = 0; i < h; i++) {
		unsigned n = __atomic_load_n(&slots[i].n, __ATOMIC_SEQ_CST);

		for (unsigned j = 0; j < n; j++)
			if (page >= __atomic_load_n(&slots[i].r[j].first, __ATOMIC_RELAXED) &&
			    page < __atomic_load_n(&slots[i].r[j].end, __ATOMIC_RELAXED)) {
				__atomic_fetch_add(&pin_skips, 1, __ATOMIC_RELAXED);
				return 1;
			}
	}
	return 0;
}
