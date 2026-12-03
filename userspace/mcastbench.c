// SPDX-License-Identifier: Apache-2.0
/*
 * mcastbench: cost of replicating a 4 KiB page to 1 to 3 donors over a
 * Dolphin PCIe NTB, with separate unicast writes or one hardware multicast
 * write.
 *
 * The client puts pages into a ring of slots. A slot is a 64-byte header (seq
 * and page number) and the page. The client writes the page, sfence, then the
 * seq, so a donor that sees its next seq finds the page behind it. -mode
 * unicast writes the slot into each donor's own segment in turn. -mode mcast
 * writes it once into a multicast group (SCI_FLAG_BROADCAST) that every donor
 * has joined, and the switch copies it. The donor polls the ring in order,
 * copies each page into its region, and writes the seq it consumed into its
 * own cache line of the client's segment, by unicast. The client reuses a slot
 * only when every donor has acked past it.
 *
 * Latency runs with a window of one put: from the start of the slot write
 * until the donors' acks cover its seq. It records when the first donor, a
 * majority of donors and all of them have acked. Throughput runs with -window
 * puts in flight. A donor killed mid-run makes the client give up after
 * -lost ms with the donors that are behind.
 */
#include <getopt.h>
#include <immintrin.h>
#include <string.h>
#include <unistd.h>

#include "fabric.h"

#define RING       128
#define MAX_DONORS 8
#define ACK_BATCH  8 /* a donor acks every this many pages, or when idle */
#define WARMUP     5000
#define MC_GROUP   0 /* multicast group, which is also the segment ID */
#define CLOSE_PAGE UINT32_MAX /* a slot with this page ends the run */
#define SETUP_NS   (30 * NSEC_PER_SEC)

struct slot {
	volatile uint64_t seq; /* written last; 0 until first used */
	volatile uint32_t page;
	char pad[52];
	uint8_t data[PAGE];
};
_Static_assert(sizeof(struct slot) == PAGE + 64, "the header is one cache line");
#define RING_BYTES (RING * sizeof(struct slot))
_Static_assert(RING_BYTES % PAGE == 0, "a segment is whole pages");

/* One per donor, in the client's segment; each donor writes only its own. */
struct ack {
	volatile uint64_t seq;   /* last page consumed */
	volatile uint64_t bad;   /* pages that failed -verify, valid with the close ack */
	volatile uint64_t ready; /* the donor has created its ring */
	char pad[40];
};
_Static_assert(sizeof(struct ack) == 64, "an ack is one cache line");

static inline volatile struct slot *slot_of(volatile struct slot *ring, uint64_t seq)
{
	return ring + (seq - 1) % RING;
}

/* The page put as seq; both sides compute it, so the donor can check it. */
static inline uint32_t page_of(uint64_t seq, unsigned pages)
{
	return seq * 2654435761ull % pages;
}

/* Ordered, like fabric.c's writes: the page lands before the seq. */
static void put_slot(volatile struct slot *s, uint64_t seq, uint32_t page, const void *src)
{
	s->page = page;
	memcpy((void *)s->data, src, PAGE);
	_mm_sfence();
	s->seq = seq;
	_mm_sfence();
}

/* --- donor --- */

/* Consume the ring until the close slot; returns the pages that failed -verify. */
static uint64_t serve(volatile struct slot *ring, volatile struct ack *me, uint8_t *region,
		      unsigned pages, unsigned timeout_s, int check, uint64_t *consumed)
{
	uint64_t next = 1, acked = 0, bad = 0;

	for (;;) {
		volatile struct slot *s = slot_of(ring, next);
		uint64_t seq = __atomic_load_n(&s->seq, __ATOMIC_ACQUIRE);

		if (seq != next) {
			uint64_t start = now_ns();
			unsigned spins = 0;

			if (acked != next - 1) {
				me->seq = acked = next - 1;
				_mm_sfence();
			}
			while ((seq = __atomic_load_n(&s->seq, __ATOMIC_ACQUIRE)) != next) {
				if (seq > next)
					errx(1, "ring overrun: slot holds seq %llu, expected %llu",
					     (unsigned long long)seq, (unsigned long long)next);
				if (++spins % 65536 == 0 && now_ns() - start > timeout_s * NSEC_PER_SEC)
					errx(1, "donor timed out after seq %llu", (unsigned long long)next - 1);
			}
		}
		uint32_t page = s->page;

		if (page == CLOSE_PAGE) {
			me->bad = bad;
			_mm_sfence();
			me->seq = next; /* the bad count lands first */
			_mm_sfence();
			*consumed = next - 1;
			return bad;
		}
		if (page != page_of(next, pages)) {
			bad++;
		} else {
			memcpy(region + (size_t)PAGE * page, (const void *)s->data, PAGE);
			if (check && !verify(region + (size_t)PAGE * page, page, next))
				bad++;
		}
		if (next - acked >= ACK_BATCH) {
			me->seq = acked = next;
			_mm_sfence();
		}
		next++;
	}
}

static int donor(unsigned client_node, unsigned rank, int mcast, unsigned pages,
		 unsigned timeout_s, int check)
{
	sci_desc_t sd;
	sci_local_segment_t lseg;
	sci_remote_segment_t rseg;
	sci_map_t lmap, rmap;
	volatile struct slot *ring;
	volatile struct ack *acks;
	uint8_t *region;
	uint64_t consumed, bad;

	SCI(SCIInitialize(0, &sci_err));
	SCI(SCIOpen(&sd, 0, &sci_err));
	/* The region is touched now, so no page fault lands in a run. */
	region = aligned_alloc(PAGE, (size_t)pages * PAGE);
	if (!region)
		err(1, "malloc");
	memset(region, 0, (size_t)pages * PAGE);

	/* A multicast ring only receives; creating the segment joins the group. */
	ring = (volatile struct slot *)segment_create(
		sd, &lseg, &lmap, mcast ? MC_GROUP : seg_id(SEG_DONOR, client_node, 0), 0,
		RING_BYTES, mcast ? SCI_FLAG_BROADCAST : 0);
	connect_retry(sd, &rseg, client_node, seg_id(SEG_CLIENT, client_node, 0));
	SCI(acks = SCIMapRemoteSegment(rseg, &rmap, 0, (rank + 1) * sizeof(struct ack), NULL, 0,
				       &sci_err));
	acks[rank].ready = 1;
	_mm_sfence();
	printf("donor %u: %s ring ready, %u pages, serving node %u\n", rank,
	       mcast ? "multicast" : "unicast", pages, client_node);
	fflush(stdout);

	bad = serve(ring, &acks[rank], region, pages, timeout_s, check, &consumed);

	SCI(SCIUnmapSegment(rmap, 0, &sci_err));
	SCI(SCIDisconnectSegment(rseg, 0, &sci_err));
	segment_destroy(lseg, lmap);
	SCI(SCIClose(sd, 0, &sci_err));
	SCITerminate();
	printf("donor %u: consumed %llu pages, %llu bad\n", rank, (unsigned long long)consumed,
	       (unsigned long long)bad);
	return bad != 0;
}

/* --- client --- */

static struct {
	unsigned n, quorum, pages;
	int mcast;
	sci_desc_t sd;
	sci_local_segment_t lseg;
	sci_map_t lmap;
	unsigned node[MAX_DONORS];
	volatile struct slot *ring[MAX_DONORS]; /* multicast: ring[0] only */
	sci_sequence_t seq[MAX_DONORS];
	sci_map_t map[MAX_DONORS];
	sci_remote_segment_t rseg[MAX_DONORS];
	volatile struct ack *ack;
	uint64_t sent;  /* last seq put */
	uint64_t acked; /* every donor has acked at least this */
	uint8_t *buf;   /* the page to put */
	int check;
} c;

static uint64_t min_ack(void)
{
	uint64_t m = UINT64_MAX;

	for (unsigned d = 0; d < c.n; d++) {
		uint64_t a = __atomic_load_n(&c.ack[d].seq, __ATOMIC_ACQUIRE);

		m = a < m ? a : m;
	}
	return m;
}

static const char *const seq_status[] = {
	[SCI_SEQ_OK] = "no transfer error",
	[SCI_SEQ_RETRIABLE] = "transfer error, retriable",
	[SCI_SEQ_NOT_RETRIABLE] = "transfer error, not retriable",
	[SCI_SEQ_PENDING] = "transfer error pending",
};

/* A donor was lost or is stuck: say which, and exit. */
static void lost(uint64_t want)
{
	fprintf(stderr, "mcastbench: no ack for seq %llu within %u ms; sent %llu, behind:",
		(unsigned long long)want, lost_ms, (unsigned long long)c.sent);
	for (unsigned d = 0; d < c.n; d++)
		if (c.ack[d].seq < want)
			fprintf(stderr, " donor %u (node %u, acked %llu)", d, c.node[d],
				(unsigned long long)c.ack[d].seq);
	fprintf(stderr, "\n");
	for (unsigned d = 0; d < (c.mcast ? 1 : c.n); d++)
		fprintf(stderr, "mcastbench: %s mapping %u: %s\n", c.mcast ? "multicast" : "donor", d,
			seq_status[SCICheckSequence(c.seq[d], 0, &sci_err)]);
	exit(1);
}

/* Block until fewer than w puts are in flight before putting seq. */
static void window_wait(uint64_t seq, unsigned w)
{
	uint64_t start = now_ns();
	unsigned spins = 0;

	while (seq - 1 - c.acked >= w) {
		c.acked = min_ack();
		if (++spins % 4096 == 0 && now_ns() - start > (uint64_t)lost_ms * 1000000)
			lost(seq - w);
	}
}

static void put_page(uint32_t page, unsigned w)
{
	uint64_t seq = ++c.sent;

	window_wait(seq, w);
	if (c.mcast)
		put_slot(slot_of(c.ring[0], seq), seq, page, c.buf);
	else
		for (unsigned d = 0; d < c.n; d++)
			put_slot(slot_of(c.ring[d], seq), seq, page, c.buf);
}

/*
 * Spin until every donor has acked want, noting when the first donor, a
 * majority and all of them had (t[0..2], absolute). The clock is read only
 * when an ack arrived.
 */
static void wait_acks(uint64_t want, uint64_t t0, uint64_t *t)
{
	const unsigned need[3] = { 1, c.quorum, c.n };
	unsigned got = 0, mask = 0, spins = 0;

	t[0] = t[1] = t[2] = 0;
	while (got < c.n) {
		unsigned before = got;

		for (unsigned d = 0; d < c.n; d++)
			if (!(mask >> d & 1) &&
			    __atomic_load_n(&c.ack[d].seq, __ATOMIC_ACQUIRE) >= want) {
				mask |= 1u << d;
				got++;
			}
		if (got != before) {
			uint64_t now = now_ns();

			for (unsigned k = 0; k < 3; k++)
				if (got >= need[k] && !t[k])
					t[k] = now;
		} else if (++spins % 4096 == 0 && now_ns() - t0 > (uint64_t)lost_ms * 1000000) {
			lost(want);
		}
	}
	c.acked = want;
}

struct lat {
	uint64_t *v[4]; /* issue, first ack, majority ack, all acks; ns each */
};

static void latency(unsigned n, struct lat *l)
{
	for (unsigned i = 0; i < WARMUP + n; i++) {
		uint64_t seq = c.sent + 1, t[3];
		uint32_t page = page_of(seq, c.pages);

		if (c.check)
			fill(c.buf, page, seq);
		uint64_t t0 = now_ns();
		put_page(page, 1);
		uint64_t issued = now_ns();
		wait_acks(seq, t0, t);
		if (i >= WARMUP) {
			l->v[0][i - WARMUP] = issued - t0;
			for (unsigned k = 0; k < 3; k++)
				l->v[k + 1][i - WARMUP] = t[k] - t0;
		}
	}
}

/* Seconds to put n pages with w in flight, until every ack is in. */
static double throughput(unsigned n, unsigned w)
{
	uint64_t t0 = now_ns();

	for (unsigned i = 0; i < n; i++) {
		uint64_t seq = c.sent + 1;
		uint32_t page = page_of(seq, c.pages);

		if (c.check)
			fill(c.buf, page, seq);
		put_page(page, w);
	}
	window_wait(c.sent + 1, 1);
	return (now_ns() - t0) / 1e9;
}

static volatile struct slot *map_ring(unsigned d, sci_remote_segment_t rseg)
{
	volatile struct slot *ring;

	if (SCIGetRemoteSegmentSize(rseg) < RING_BYTES)
		errx(1, "the ring segment is smaller than %zu bytes", (size_t)RING_BYTES);
	SCI(ring = SCIMapRemoteSegment(rseg, &c.map[d], 0, RING_BYTES, NULL, 0, &sci_err));
	SCI(SCICreateMapSequence(c.map[d], &c.seq[d], 0, &sci_err));
	/* SCIStartSequence reports PENDING until earlier map errors clear. */
	while (SCIStartSequence(c.seq[d], 0, &sci_err) != SCI_SEQ_OK)
		;
	return ring;
}

/* The group's segment is the same ID on every member, so there is no node ID to name. */
static void connect_group(void)
{
	uint64_t start = now_ns();

	for (;;) {
		SCIConnectSegment(c.sd, &c.rseg[0], DIS_BROADCAST_NODEID_GROUP_ALL,
				  MC_GROUP, ADAPTER, NULL, NULL, SCI_INFINITE_TIMEOUT,
				  SCI_FLAG_BROADCAST, &sci_err);
		if (sci_err == SCI_ERR_OK)
			return;
		if (now_ns() - start > SETUP_NS)
			errx(1, "cannot join multicast group %u: %s (0x%x)", MC_GROUP,
			     SCIGetErrorString(sci_err), sci_err);
		usleep(100000);
	}
}

static void open_donors(void)
{
	uint64_t start = now_ns();
	unsigned me;

	SCI(SCIInitialize(0, &sci_err));
	SCI(SCIOpen(&c.sd, 0, &sci_err));
	me = local_node();
	c.ack = (volatile struct ack *)segment_create(c.sd, &c.lseg, &c.lmap,
						      seg_id(SEG_CLIENT, me, 0), 0, PAGE, 0);
	for (unsigned d = 0; d < c.n; d++)
		while (!__atomic_load_n(&c.ack[d].ready, __ATOMIC_ACQUIRE)) {
			if (now_ns() - start > SETUP_NS)
				errx(1, "donor %u (node %u) is not ready after 30 s", d, c.node[d]);
			usleep(1000);
		}
	if (c.mcast) {
		connect_group();
		c.ring[0] = map_ring(0, c.rseg[0]);
		return;
	}
	for (unsigned d = 0; d < c.n; d++) {
		connect_retry(c.sd, &c.rseg[d], c.node[d], seg_id(SEG_DONOR, me, 0));
		c.ring[d] = map_ring(d, c.rseg[d]);
	}
}

static void close_donors(void)
{
	for (unsigned d = 0; d < (c.mcast ? 1 : c.n); d++) {
		SCI(SCIRemoveSequence(c.seq[d], 0, &sci_err));
		SCI(SCIUnmapSegment(c.map[d], 0, &sci_err));
		SCI(SCIDisconnectSegment(c.rseg[d], 0, &sci_err));
	}
	segment_destroy(c.lseg, c.lmap);
	SCI(SCIClose(c.sd, 0, &sci_err));
	SCITerminate();
}

static int client(unsigned n, unsigned tn, unsigned w)
{
	struct lat l;
	uint64_t sum = 0, bad = 0;
	double secs, load = 0;

	c.buf = aligned_alloc(PAGE, PAGE);
	if (!c.buf)
		err(1, "malloc");
	fill(c.buf, 0, 0);
	for (unsigned k = 0; k < 4; k++)
		if (!(l.v[k] = malloc(sizeof(uint64_t) * n)))
			err(1, "malloc");

	open_donors();
	warm_up();
	latency(n, &l);
	secs = throughput(tn, w);
	put_page(CLOSE_PAGE, 1);
	window_wait(c.sent + 1, 1);
	for (unsigned d = 0; d < c.n; d++)
		bad += c.ack[d].bad;
	getloadavg(&load, 1);
	close_donors();

	for (unsigned i = 0; i < n; i++)
		sum += l.v[3][i];
	for (unsigned k = 0; k < 4; k++)
		sort_u64(l.v[k], n);
	printf("%-8s %6s %7s %7s %7s %7s %7s %7s %7s %7s %4s %9s %8s %5s %5s\n", "mode",
	       "donors", "n", "issue", "first", "maj50", "maj99", "all50", "all99", "mean", "W",
	       "pages/s", "MB/s", "load", "bad");
	printf("%-8s %6u %7u %7.2f %7.2f %7.2f %7.2f %7.2f %7.2f %7.2f %4u %9.0f %8.1f %5.2f %5llu\n",
	       c.mcast ? "mcast" : "unicast", c.n, n, pct(l.v[0], n, 0.5), pct(l.v[1], n, 0.5),
	       pct(l.v[2], n, 0.5), pct(l.v[2], n, 0.99), pct(l.v[3], n, 0.5),
	       pct(l.v[3], n, 0.99), sum / 1000.0 / n, w, tn / secs, (double)PAGE * tn / secs / 1e6,
	       load, (unsigned long long)bad);
	for (unsigned k = 0; k < 4; k++)
		free(l.v[k]);
	free(c.buf);
	if (bad)
		fprintf(stderr, "mcastbench: %llu pages failed verification\n", (unsigned long long)bad);
	return bad != 0;
}

static void usage(void)
{
	fprintf(stderr,
		"usage: mcastbench -donor -rn CLIENT_NODE -rank R -mode unicast|mcast [-pages N]\n"
		"                  [-t SECONDS] [-verify] [-cpu CPU]\n"
		"       mcastbench -client -rn NODE,NODE,... -mode unicast|mcast [-pages N] [-n PUTS]\n"
		"                  [-tn PUTS] [-window W] [-lost MS] [-verify] [-cpu CPU]\n"
		"R counts from 0; the client's donors are the ranks in -rn order\n");
	exit(2);
}

int main(int argc, char **argv)
{
	static const struct option opts[] = {
		{ "donor",  no_argument,       NULL, 'D' },
		{ "client", no_argument,       NULL, 'C' },
		{ "rn",     required_argument, NULL, 'r' },
		{ "rank",   required_argument, NULL, 'k' },
		{ "mode",   required_argument, NULL, 'm' },
		{ "pages",  required_argument, NULL, 'p' },
		{ "n",      required_argument, NULL, 'n' },
		{ "tn",     required_argument, NULL, 'N' },
		{ "window", required_argument, NULL, 'w' },
		{ "lost",   required_argument, NULL, 'l' },
		{ "cpu",    required_argument, NULL, 'c' },
		{ "t",      required_argument, NULL, 't' },
		{ "verify", no_argument,       NULL, 'v' },
		{ 0 }
	};
	enum { NONE, DONOR, CLIENT } role = NONE;
	unsigned rank = 0, pages = 8192, n = 100000, tn = 500000, w = 64, timeout_s = 30;
	int cpu = 2, opt, mode = -1;
	char *save, *tok;

	while ((opt = getopt_long_only(argc, argv, "", opts, NULL)) != -1) {
		switch (opt) {
		case 'D':
			role = DONOR;
			break;
		case 'C':
			role = CLIENT;
			break;
		case 'r':
			for (tok = strtok_r(optarg, ",", &save); tok; tok = strtok_r(NULL, ",", &save)) {
				if (c.n == MAX_DONORS)
					errx(1, "-rn takes at most %d nodes", MAX_DONORS);
				c.node[c.n++] = parse_uint("-rn", tok);
			}
			break;
		case 'k':
			rank = parse_uint("-rank", optarg);
			break;
		case 'm':
			if (strcmp(optarg, "unicast") && strcmp(optarg, "mcast"))
				errx(1, "-mode takes unicast or mcast");
			mode = !strcmp(optarg, "mcast");
			break;
		case 'p':
			pages = parse_uint("-pages", optarg);
			break;
		case 'n':
			n = parse_uint("-n", optarg);
			break;
		case 'N':
			tn = parse_uint("-tn", optarg);
			break;
		case 'w':
			w = parse_uint("-window", optarg);
			break;
		case 'l':
			lost_ms = parse_uint("-lost", optarg);
			break;
		case 'c':
			cpu = parse_uint("-cpu", optarg);
			break;
		case 't':
			timeout_s = parse_uint("-t", optarg);
			break;
		case 'v':
			c.check = 1;
			break;
		default:
			usage();
		}
	}
	if (role == NONE || mode < 0 || !c.n || optind < argc)
		usage();
	if (!n || !tn || !pages)
		errx(1, "-n, -tn and -pages must be at least 1");
	if (!w || w > RING)
		errx(1, "-window must be 1 to %d", RING);
	if (rank >= MAX_DONORS)
		errx(1, "-rank must be below %d", MAX_DONORS);

	pin(cpu);
	if (role == DONOR) {
		if (c.n != 1)
			errx(1, "a donor's -rn is the client's node alone");
		return donor(c.node[0], rank, mode, pages, timeout_s, c.check);
	}
	c.mcast = mode;
	c.pages = pages;
	c.quorum = c.n / 2 + 1;
	return client(n, tn, w);
}
