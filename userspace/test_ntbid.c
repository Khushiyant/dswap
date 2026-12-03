// SPDX-License-Identifier: Apache-2.0
/* Unit test for ntbid.h: no SISCI needed. */
#include <stdio.h>
#include <stdlib.h>

#include "ntbid.h"

#define CHECK(c)                                                         \
	do {                                                             \
		if (!(c)) {                                              \
			fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #c); \
			exit(1);                                         \
		}                                                        \
	} while (0)

static void peer_ok(const char *s, unsigned node, unsigned inst)
{
	unsigned n = 99, i = 99;

	CHECK(!ntb_peer(s, &n, &i));
	CHECK(n == node && i == inst);
}

static void peer_bad(const char *s)
{
	unsigned n = 99, i = 99;

	CHECK(ntb_peer(s, &n, &i) == -1);
	CHECK(n == 99 && i == 99); /* untouched on failure */
}

int main(void)
{
	static uint8_t seen[1 << 24]; /* IDs are 0xd5xxxxxx: low 24 bits index */
	unsigned nodes[] = { 1, 2, 4, 8, 255, 256, 0x8000, 0xffff };

	peer_ok("8", 8, 0);
	peer_ok("8:0", 8, 0);
	peer_ok("8:3", 8, 3);
	peer_ok("65535:127", 65535, 127);
	peer_ok("1:1", 1, 1);
	peer_bad("");
	peer_bad(":3");
	peer_bad("0");
	peer_bad("8:");
	peer_bad("8:128");
	peer_bad("8:-1");
	peer_bad("8:3x");
	peer_bad("8x");
	peer_bad("-8");
	peer_bad(" 8");
	peer_bad("65536");
	peer_bad("8:3:1");

	/* Distinct across role, instance and node; all in the 0xd5 range. */
	for (unsigned r = SEG_DONOR; r <= SEG_CLIENT; r++)
		for (unsigned i = 0; i < MAX_INST; i++)
			for (unsigned k = 0; k < sizeof(nodes) / sizeof(*nodes); k++) {
				uint32_t id = seg_id(r, nodes[k], i);

				CHECK(id >> 24 == 0xd5);
				CHECK(!seen[id & 0xffffff]);
				seen[id & 0xffffff] = 1;
			}

	/*
	 * One client with connections to several donors exports one segment per
	 * (donor node, instance); each donor exports one per (client, instance).
	 * The same donor instance twice gives one ID, which SISCI refuses.
	 */
	CHECK(seg_id(SEG_CLIENT, 8, 0) != seg_id(SEG_CLIENT, 9, 0)); /* two nodes */
	CHECK(seg_id(SEG_CLIENT, 8, 0) != seg_id(SEG_CLIENT, 8, 1)); /* two instances */
	CHECK(seg_id(SEG_CLIENT, 8, 1) != seg_id(SEG_CLIENT, 9, 0));
	CHECK(seg_id(SEG_CLIENT, 8, 0) != seg_id(SEG_DONOR, 8, 0)); /* a host that is both */
	printf("ok: ntbid\n");
	return 0;
}
