// SPDX-License-Identifier: Apache-2.0
/*
 * ntbprobe: checks ntb.try_open against a real donor; see check-ntb.sh.
 *
 *   ntbprobe absent   NODE[:INST] PAGES   no donor: NULL, after the wait
 *   ntbprobe mismatch NODE[:INST] PAGES   a donor of PAGES; a try for PAGES + 1
 *                                         is refused, then PAGES works
 *   ntbprobe retry    NODE[:INST] PAGES   a try too short for the donor to
 *                                         answer fails, and the next works,
 *                                         which a quit left over from the
 *                                         first would prevent
 *   ntbprobe stuck    NODE[:INST] PAGES FILE
 *                                         a connection to the landing segment
 *                                         that stays open makes its removal
 *                                         fail, as a donor holding it would;
 *                                         the instance is then stuck, and once
 *                                         it is let go and FILE.go exists (a
 *                                         fresh donor is up), it opens again
 *
 * Exit 0 on success, 77 if the donor answered the short try after all. In
 * retry, a donor that connects in the instant before the failed try quits
 * will honour the quit, and the next try fails: the caller runs it again.
 */
#include <string.h>

#include <unistd.h>

#include "fabric.h"

#define FAIL(...) (fprintf(stderr, "ntbprobe: FAIL: " __VA_ARGS__), fputc('\n', stderr), exit(1))

/* Opens, reads page 5 back, closes. */
static void use(unsigned node, unsigned inst, unsigned pages)
{
	uint32_t pg[1] = { 5 };
	const uint8_t *p;
	void *c;
	char spec[32];

	snprintf(spec, sizeof(spec), "%u:%u", node, inst);
	if (!(c = ntb.try_open(spec, pages)))
		FAIL("no connection to %s", spec);
	if (!(p = ntb.fetch(c, 0, pg, 1)) || !verify(p, pg[0], 0))
		FAIL("page %u of %s is wrong", pg[0], spec);
	ntb.close(c);
	printf("ok: %s opened, page %u verified, closed\n", spec, pg[0]);
}

int main(int argc, char **argv)
{
	unsigned node, inst, pages;
	uint64_t t;
	void *c;

	if ((argc != 4 && !(argc == 5 && !strcmp(argv[1], "stuck"))) || ntb_peer(argv[2], &node, &inst))
		errx(2, "usage: ntbprobe absent|mismatch|retry NODE[:INST] PAGES\n"
			"       ntbprobe stuck NODE[:INST] PAGES FILE");
	pages = parse_uint("PAGES", argv[3]);
	fetch_slots = 1;

	if (!strcmp(argv[1], "absent")) {
		t = now_ns();
		if ((c = ntb.try_open(argv[2], pages)))
			FAIL("opened a donor that is not there");
		t = now_ns() - t;
		/* the default wait is 5 s plus the fill time, at most a second more */
		if (t < 4500000000ull || t > 5000000000ull + pages * 4096ull / (256 << 20) * 1000000000ull + 1500000000ull)
			FAIL("gave up after %.1f s", t / 1e9);
		printf("ok: no donor, NULL after %.1f s\n", t / 1e9);
	} else if (!strcmp(argv[1], "mismatch")) {
		if ((c = ntb.try_open(argv[2], pages + 1)))
			FAIL("opened a donor of another size");
		printf("ok: another size refused\n");
		use(node, inst, pages);
	} else if (!strcmp(argv[1], "retry")) {
		t = now_ns();
		if ((c = fabric_try_open(node, inst, pages, 1000000ull))) {
			fabric_close(c);
			printf("skip: the donor answered in %.2f s\n", (now_ns() - t) / 1e9);
			return 77;
		}
		printf("ok: a 1 ms try failed after %.2f s\n", (now_ns() - t) / 1e9);
		use(node, inst, pages);
	} else if (!strcmp(argv[1], "stuck") && argv[4]) {
		char go[256], spec[32];
		sci_remote_segment_t held;
		sci_desc_t sd;
		struct fabric *f;

		snprintf(spec, sizeof(spec), "%u:%u", node, inst);
		snprintf(go, sizeof(go), "%s.go", argv[4]);
		if (!(f = fabric_try_open(node, inst, pages, 0)))
			FAIL("no connection to %s", spec);
		SCI(SCIOpen(&sd, 0, &sci_err));
		SCI(SCIConnectSegment(sd, &held, local_node(), seg_id(SEG_CLIENT, node, inst),
				      ADAPTER, NULL, NULL, SCI_INFINITE_TIMEOUT, 0, &sci_err));
		if (!fabric_close(f)) {
			printf("skip: a held landing segment was removed anyway\n");
			return 77;
		}
		if (ntb.try_open(spec, pages))
			FAIL("%s opened while its landing segment is stuck", spec);
		SCI(SCIDisconnectSegment(held, 0, &sci_err));
		SCI(SCIClose(sd, 0, &sci_err));
		printf("stuck\n");
		fflush(stdout);
		/* The caller waits for the first donor to exit, starts another, then creates FILE.go. */
		for (t = now_ns(); access(go, F_OK); usleep(100000))
			if (now_ns() - t > 120 * NSEC_PER_SEC)
				FAIL("not told that a fresh donor is up");
		use(node, inst, pages);
	} else {
		errx(2, "unknown scenario %s", argv[1]);
	}
	return 0;
}
