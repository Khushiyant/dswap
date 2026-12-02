// SPDX-License-Identifier: Apache-2.0
/*
 * xor: test plugin. XORs each page with a byte derived from its page number,
 * to check that the hooks round-trip.
 */
#include <string.h>

#include "../plugin.h"

static uint8_t in[FETCH_SLOTS_MAX][MAX_BATCH][PAGE]; /* land may be donor-mapped */
/* Pages page_out has sent; the rest reach page_in untransformed. */
static uint8_t *sent;

static void xor_page(uint8_t *dst, const uint8_t *src, uint32_t pg)
{
	uint8_t key = pg * 37 + 1;

	for (unsigned i = 0; i < PAGE; i++)
		dst[i] = src[i] ^ key;
}

static const uint8_t *page_out(uint32_t pg, const uint8_t *plain, uint8_t *scratch)
{
	xor_page(scratch, plain, pg);
	sent[pg] = 1;
	return scratch;
}

static const uint8_t *page_in(unsigned slot, const uint32_t *pg, unsigned k,
			      const uint8_t *land)
{
	for (unsigned i = 0; i < k; i++) {
		const uint8_t *src = land + (size_t)PAGE * i;

		if (sent[pg[i]])
			xor_page(in[slot][i], src, pg[i]);
		else
			memcpy(in[slot][i], src, PAGE);
	}
	return in[slot][0];
}

int dswap_plugin_init(const struct dswap_host *host, struct dswap_hooks *hooks)
{
	if (host->abi != DSWAP_ABI || !(sent = calloc(host->npages, 1)))
		return 1;
	hooks->page_out = page_out;
	hooks->page_in = page_in;
	/* The donor would apply a plain store to an XORed page. */
	hooks->no_forward = 1;
	return 0;
}
