/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Segment IDs and the NODE[:INST] donor syntax. No SISCI here, so the unit
 * test (test_ntbid.c) can include it.
 *
 * SISCI segment IDs are unique per host, so one host can serve or use
 * several donors only if each pair gets its own. A donor on D for client C,
 * instance I, exports seg_id(SEG_DONOR, C, I); the client exports
 * seg_id(SEG_CLIENT, D, I).
 */
#ifndef NTBID_H
#define NTBID_H

#include <ctype.h>
#include <errno.h>
#include <stdint.h>
#include <stdlib.h>

enum { SEG_DONOR, SEG_CLIENT };
#define MAX_INST 128 /* instances per host: 7 bits */
#define MAX_NODE 0xffffu

static inline uint32_t seg_id(unsigned role, unsigned peer, unsigned inst)
{
	return 0xd5000000u | (role & 1) << 23 | (inst & (MAX_INST - 1)) << 16 |
	       (peer & MAX_NODE);
}

/* Parses "NODE" or "NODE:INST" (INST defaults to 0). 0, or -1 if malformed. */
static inline int ntb_peer(const char *s, unsigned *node, unsigned *inst)
{
	unsigned long n, i = 0;
	char *end;

	if (!isdigit((unsigned char)*s))
		return -1;
	errno = 0;
	n = strtoul(s, &end, 10);
	if (errno || !n || n > MAX_NODE)
		return -1;
	if (*end == ':') {
		if (!isdigit((unsigned char)end[1]))
			return -1;
		i = strtoul(end + 1, &end, 10);
		if (errno || i >= MAX_INST)
			return -1;
	}
	if (*end)
		return -1;
	*node = n;
	*inst = i;
	return 0;
}

#endif
