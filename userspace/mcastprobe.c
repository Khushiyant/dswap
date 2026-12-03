// SPDX-License-Identifier: Apache-2.0
/*
 * mcastprobe: hardware probes for Dolphin SISCI multicast (SCI_FLAG_BROADCAST),
 * to run before building replication on it. Each probe ends in one line:
 * "Vn PASS|FAIL|ANSWER ..." with its evidence.
 *
 * A writer writes into a multicast group that members joined by creating a
 * segment with the group's ID. The writer's control segment holds a header
 * (phase, arg) and one report line per member, which the member writes by
 * unicast. The data is the slot ring of mcast.h, one ring per writer.
 *
 *  V1  in-order delivery: every member sees data before the seq (-slots)
 *  V2  partial delivery: gaps seen by members, SCICheckSequence status
 *  V3  multicast then unicast write to one member: which does it see first
 *  V4  after a member is killed, do the survivors keep receiving
 *  V5  a member that joins after the writer mapped the group (-late R)
 *  V6a group segment sizes and the segment pool (one process)
 *  V6b members with different group sizes
 *  V7  two members in one host (run two processes, one process tries twice)
 *  V8  several writers in one group (-wid K, members -nw)
 *  V9a which segment IDs can be groups (one process)
 *  V9b groups are isolated (-groups G,G with -mgroups per member)
 *  V10 time from issue to delivery, from a member that echoes at once
 *
 * V1, V2, V4 and V8 are streams: the writer keeps a window of puts in flight,
 * and a member acks every few slots. V2 and V4 go on without a member that
 * stops acking for -lost ms.
 */
#define _GNU_SOURCE
#include <getopt.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "fabric.h"
#include "mcast.h"

#define MAX_MEMBERS 8
#define MAX_WRITERS 2
#define MAX_GROUPS  32
#define ACK_BATCH   16
#define PAGES       8192 /* page numbers in a stream */
#define GAP_NS      2000000ull /* a slot is missing if a later one is here this long */
#define SETUP_NS    (30 * NSEC_PER_SEC)

/* One line per member in the writer's control segment; the member writes it. */
struct rep {
	volatile uint64_t ready; /* 1: member is set up, 2: it is done */
	volatile uint64_t seq;   /* last slot consumed */
	volatile uint64_t bad;
	volatile uint64_t c[5];  /* counters, see each member loop */
};
_Static_assert(sizeof(struct rep) == 64, "a report is one cache line");

struct hdr { /* the writer writes it */
	volatile uint64_t phase; /* PH_RUN once the writer has mapped the group */
	volatile uint64_t arg;   /* iterations, for V3 */
	char pad[48];
};
enum { PH_WAIT, PH_RUN, PH_DONE };

static struct {
	const char *probe;
	int writer;
	unsigned n, node[MAX_MEMBERS]; /* writer: members' nodes; member: writers' nodes */
	unsigned rank, group, nw, wid, window, late, fence, mcast, ngroups;
	unsigned groups[MAX_GROUPS], mgroups[MAX_MEMBERS], unordered;
	unsigned long long slots, iters;
	unsigned secs, timeout_s, rate_us, cap_gb, gsize_mb, step_mb;
	size_t size;
	unsigned long at, join_at;
	int late_set;
} cfg = { .group = 0, .nw = 1, .window = 64, .timeout_s = 30, .rate_us = 100, .cap_gb = 8,
	  .gsize_mb = 4, .step_mb = 32, .mcast = 1 };

static const char *const seq_status[] = {
	[SCI_SEQ_OK] = "ok",
	[SCI_SEQ_RETRIABLE] = "retriable",
	[SCI_SEQ_NOT_RETRIABLE] = "not-retriable",
	[SCI_SEQ_PENDING] = "pending",
};

static unsigned long wall(void)
{
	return time(NULL);
}

static void wait_until(unsigned long t)
{
	while (wall() < t)
		usleep(1000);
}

static const char *sci_str(sci_error_t e)
{
	static __thread char b[96];

	snprintf(b, sizeof b, "%s (0x%x)", SCIGetErrorString(e), e);
	return b;
}

static void parse_list(const char *opt, char *s, unsigned *v, unsigned *n, unsigned max)
{
	char *save, *tok;

	for (tok = strtok_r(s, ",", &save); tok; tok = strtok_r(NULL, ",", &save)) {
		if (*n == max)
			errx(1, "%s takes at most %u values", opt, max);
		v[(*n)++] = parse_uint(opt, tok);
	}
}

/* --- member --- */

static struct {
	sci_desc_t sd;
	sci_local_segment_t lseg, useg;
	sci_map_t lmap, umap;
	volatile uint8_t *grp;
	volatile struct slot *uni; /* unicast ring, if asked for */
	sci_remote_segment_t rseg[MAX_WRITERS];
	sci_map_t rmap[MAX_WRITERS];
	volatile struct hdr *hdr[MAX_WRITERS];
	volatile struct rep *rep[MAX_WRITERS]; /* this member's line */
} M;

/*
 * Join the group (or not), connect to each writer's control segment, say
 * ready, and wait for the writer to run. size 0: no group segment. late:
 * join the group only at join_at.
 */
static void member_open(size_t size, int unicast, unsigned group)
{
	SCI(SCIInitialize(0, &sci_err));
	SCI(SCIOpen(&M.sd, 0, &sci_err));
	if (size && !cfg.join_at)
		M.grp = segment_create(M.sd, &M.lseg, &M.lmap, group, 0, size, SCI_FLAG_BROADCAST);
	if (unicast)
		M.uni = (volatile struct slot *)segment_create(
			M.sd, &M.useg, &M.umap, seg_id(SEG_DONOR, cfg.node[0], 0), 0, RING_BYTES, 0);
	for (unsigned w = 0; w < cfg.nw; w++) {
		volatile uint8_t *p;

		connect_retry(M.sd, &M.rseg[w], cfg.node[w], seg_id(SEG_CLIENT, cfg.node[w], 0));
		SCI(p = SCIMapRemoteSegment(M.rseg[w], &M.rmap[w], 0, PAGE, NULL, 0, &sci_err));
		M.hdr[w] = (volatile struct hdr *)p;
		M.rep[w] = (volatile struct rep *)(p + 64) + cfg.rank;
	}
	if (size && cfg.join_at) {
		wait_until(cfg.join_at);
		M.grp = segment_create(M.sd, &M.lseg, &M.lmap, group, 0, size, SCI_FLAG_BROADCAST);
	}
	for (unsigned w = 0; w < cfg.nw; w++)
		M.rep[w]->ready = 1;
	_mm_sfence();
	while (!M.hdr[0]->phase)
		usleep(1000);
}

static void member_close(size_t size, int unicast)
{
	for (unsigned w = 0; w < cfg.nw; w++) {
		M.rep[w]->ready = 2;
		_mm_sfence();
		SCI(SCIUnmapSegment(M.rmap[w], 0, &sci_err));
		SCI(SCIDisconnectSegment(M.rseg[w], 0, &sci_err));
	}
	if (size)
		segment_destroy(M.lseg, M.lmap);
	if (unicast)
		segment_destroy(M.useg, M.umap);
	SCI(SCIClose(M.sd, 0, &sci_err));
	SCITerminate();
}

static int writer_done(void)
{
	return M.hdr[0]->phase == PH_DONE;
}

struct cnt {
	uint64_t stale, corrupt, miss, over, consumed;
};

static void publish(unsigned w, const struct cnt *k, uint64_t last)
{
	volatile struct rep *r = M.rep[w];

	r->bad = k->stale + k->corrupt;
	r->c[0] = k->stale;
	r->c[1] = k->corrupt;
	r->c[2] = k->miss;
	r->c[3] = k->over;
	r->c[4] = k->consumed;
	_mm_sfence();
	r->seq = last;
	_mm_sfence();
}

/*
 * V1, V2, V4, V8: consume each writer's ring in order, check every page, ack.
 * Counters: stale (the page or data of the previous lap), corrupt (anything
 * else wrong), miss (a slot never arrived but a later one did), over (the
 * writer lapped us, or the slot changed while it was read), consumed.
 */
static void member_stream(void)
{
	struct {
		uint64_t next, acked, last;
		int closed;
		struct cnt k;
	} st[MAX_WRITERS] = { 0 };
	unsigned open = cfg.nw;
	uint64_t t = now_ns();

	for (unsigned w = 0; w < cfg.nw; w++) {
		st[w].next = 1;
		st[w].last = t;
	}
	while (open) {
		for (unsigned w = 0; w < cfg.nw; w++) {
			volatile struct slot *ring = (volatile struct slot *)(M.grp + w * RING_BYTES);
			volatile struct slot *s;
			uint64_t seq, next = st[w].next;

			if (st[w].closed)
				continue;
			s = slot_of(ring, next);
			seq = __atomic_load_n(&s->seq, __ATOMIC_ACQUIRE);
			if (seq == next) {
				uint32_t page = s->page;

				if (page == CLOSE_PAGE) {
					st[w].closed = 1;
					open--;
					publish(w, &st[w].k, next);
					continue;
				}
				if (page != page_of(next, PAGES) || !verify(s->data, page, next)) {
					int prev = next > RING && page == page_of(next - RING, PAGES) &&
						   verify(s->data, page, next - RING);

					st[w].k.stale += prev;
					st[w].k.corrupt += !prev;
				} else if (__atomic_load_n(&s->seq, __ATOMIC_ACQUIRE) != next) {
					st[w].k.over++;
				}
				st[w].k.consumed++;
				st[w].next++;
				st[w].last = now_ns();
				if (st[w].next - 1 - st[w].acked >= ACK_BATCH)
					publish(w, &st[w].k, st[w].acked = st[w].next - 1);
				continue;
			}
			if (seq > next) { /* lapped: the writer did not wait for us */
				st[w].k.over++;
				st[w].next = seq;
				continue;
			}
			if (st[w].acked != next - 1)
				publish(w, &st[w].k, st[w].acked = next - 1);
			uint64_t now = now_ns();

			/* Look at the later slot first, so a stall since the read above cannot fake a gap. */
			if (now - st[w].last > GAP_NS && slot_of(ring, next + 1)->seq == next + 1 &&
			    slot_of(ring, next)->seq != next) {
				st[w].k.miss++;
				st[w].next++;
				st[w].last = now;
			} else if (now - st[w].last > cfg.timeout_s * NSEC_PER_SEC) {
				errx(1, "member %u: nothing from writer %u for %u s after seq %llu", cfg.rank,
				     w, cfg.timeout_s, (unsigned long long)next - 1);
			}
		}
	}
}

/* V3: member X sees which of a multicast write A and a unicast write B comes first. */
static void member_v3(void)
{
	volatile struct slot *a = (volatile struct slot *)M.grp;
	uint64_t n = M.hdr[0]->arg, a_first = 0, b_first = 0, both = 0;

	for (uint64_t i = 1; i <= n; i++) {
		volatile uint64_t *as = &slot_of(a, i)->seq, *bs = &slot_of(M.uni, i)->seq;
		int seen = 0, got_a = 0, got_b = 0;

		/* Reads in the order b, a, b: b seen and a not proves b first, and a seen
		 * with b not at the later read proves a first. */
		while (!(got_a && got_b)) {
			uint64_t b0 = *bs, av = *as, b1 = *bs;

			if (!seen && (b0 == i || av == i || b1 == i)) {
				seen = 1;
				if (b0 == i && av != i)
					b_first++;
				else if (b0 != i && av == i && b1 != i)
					a_first++;
				else
					both++;
			}
			got_a = av == i;
			got_b = b1 == i;
		}
		M.rep[0]->seq = i;
		_mm_sfence();
	}
	M.rep[0]->c[0] = a_first;
	M.rep[0]->c[1] = b_first;
	M.rep[0]->c[2] = both;
	_mm_sfence();
	M.rep[0]->c[3] = 1; /* counts are final */
	_mm_sfence();
}

/*
 * V5, V9b: count what arrives from the first slot seen on, whatever it is.
 * Counters: c[0] first seq seen, c[1] slots counted, c[2..4] counted by page
 * tag 1 to 3; bad counts slots skipped.
 */
static void member_track(void)
{
	volatile struct slot *ring = (volatile struct slot *)M.grp;
	uint64_t next = 0, total = 0, miss = 0, tags[3] = { 0 }, first = 0, idle = 0;
	volatile struct rep *r = M.rep[0];

	for (;;) {
		if (!next) {
			for (unsigned i = 0; i < RING; i++)
				if (ring[i].seq > first)
					first = ring[i].seq;
			if (first) {
				next = first + 1; /* the newest is already here */
				r->c[0] = first;
			}
		} else {
			volatile struct slot *s = slot_of(ring, next);
			uint64_t seq = s->seq;

			if (seq == next) {
				uint32_t tag = s->page;

				total++;
				if (tag >= 1 && tag <= 3)
					tags[tag - 1]++;
				next++;
				idle = 0;
				if (!(total % 64))
					goto publish;
				continue;
			} else if (seq > next) {
				miss += seq - next;
				next = seq;
				continue;
			}
		}
		if (++idle % 2048 == 0) {
			if (writer_done())
				break;
			goto publish;
		}
		continue;
publish:
		r->bad = miss;
		r->c[1] = total;
		r->c[2] = tags[0];
		r->c[3] = tags[1];
		r->c[4] = tags[2];
		_mm_sfence();
		r->seq = next ? next - 1 : 0;
		_mm_sfence();
	}
	r->bad = miss;
	r->c[1] = total;
	r->c[2] = tags[0];
	r->c[3] = tags[1];
	r->c[4] = tags[2];
	_mm_sfence();
}

/* V10: ack each slot as soon as it is here, from the group or the unicast ring. */
static void member_echo(void)
{
	volatile struct slot *ring = cfg.mcast ? (volatile struct slot *)M.grp : M.uni;
	uint64_t next = 1, spins = 0;

	for (;;) {
		if (slot_of(ring, next)->seq == next) {
			M.rep[0]->seq = next++;
			_mm_sfence();
			spins = 0;
		} else if (++spins % (1u << 18) == 0 && writer_done()) {
			return;
		}
	}
}

static void member_wait(void)
{
	while (!writer_done())
		usleep(1000);
}

static int member(void)
{
	size_t size = (size_t)cfg.nw * RING_BYTES;
	int uni = 0;

	if (!strcmp(cfg.probe, "V6b")) {
		size = cfg.size;
	} else if (!strcmp(cfg.probe, "V3") || !strcmp(cfg.probe, "V10")) {
		size = RING_BYTES;
		uni = !strcmp(cfg.probe, "V3") ? cfg.rank == 0 : !cfg.mcast;
	} else if (!strcmp(cfg.probe, "V5") || !strcmp(cfg.probe, "V9b")) {
		size = RING_BYTES;
	}
	member_open(size, uni, cfg.group);

	if (!strcmp(cfg.probe, "V3")) {
		if (cfg.rank == 0)
			member_v3();
		else
			member_wait();
	} else if (!strcmp(cfg.probe, "V5") || !strcmp(cfg.probe, "V9b")) {
		member_track();
	} else if (!strcmp(cfg.probe, "V10")) {
		member_echo();
	} else if (!strcmp(cfg.probe, "V6b")) {
		member_wait();
		/* c[0]: bit i set if marker i landed; c[1]: our size */
		for (unsigned i = 0; i < 6; i++) {
			static const size_t off[6] = { 0, (1 << 20) - 8, (4 << 20) - 8, 4 << 20,
						       (8 << 20) - 8, (16 << 20) - 8 };

			if (off[i] + 8 <= size && *(volatile uint64_t *)(M.grp + off[i]) == 0xA0 + i)
				M.rep[0]->c[0] |= 1 << i;
		}
		M.rep[0]->c[1] = size;
		_mm_sfence();
	} else {
		member_stream();
	}
	member_close(size, uni);
	return 0;
}

/* --- writer --- */

static struct {
	sci_desc_t sd;
	sci_local_segment_t cseg;
	sci_map_t cmap;
	volatile struct hdr *hdr;
	volatile struct rep *rep;
	unsigned me, alive;
	sci_remote_segment_t rseg, urseg[MAX_MEMBERS];
	sci_map_t map, umap[MAX_MEMBERS];
	sci_sequence_t sq;
	volatile uint8_t *base;
	volatile struct slot *ring, *uring[MAX_MEMBERS];
	uint64_t sent, acked, t0;
	uint8_t *buf;
	unsigned long hist[4], never_ok;
	uint64_t bad_slot, bad_ns;
	int first_bad;
	struct {
		unsigned dead;
		uint64_t ns, slot;
		int status;
	} death[MAX_MEMBERS];
} W;

static void writer_open(void)
{
	SCI(SCIInitialize(0, &sci_err));
	SCI(SCIOpen(&W.sd, 0, &sci_err));
	W.me = local_node();
	W.hdr = (volatile struct hdr *)segment_create(W.sd, &W.cseg, &W.cmap,
						      seg_id(SEG_CLIENT, W.me, 0), 0, PAGE, 0);
	W.rep = (volatile struct rep *)((volatile uint8_t *)W.hdr + 64);
	W.hdr->arg = cfg.iters;
	W.alive = (1u << cfg.n) - 1;
	W.buf = aligned_alloc(PAGE, PAGE);
	if (!W.buf)
		err(1, "malloc");
	memset(W.buf, 0, PAGE);
}

/* Wait for the members' ready, except -late's. */
static void writer_wait_members(void)
{
	uint64_t start = now_ns();

	for (unsigned d = 0; d < cfg.n; d++) {
		if (cfg.late_set && d == cfg.late)
			continue;
		while (!W.rep[d].ready) {
			if (now_ns() - start > SETUP_NS)
				errx(1, "member %u (node %u) is not ready after 30 s", d, cfg.node[d]);
			usleep(1000);
		}
	}
}

/* Time of each step of joining the group, in ns. */
static void group_connect(unsigned group, size_t size, uint64_t t[3])
{
	uint64_t start = now_ns(), t1;

	for (;;) {
		SCIConnectSegment(W.sd, &W.rseg, DIS_BROADCAST_NODEID_GROUP_ALL, group, ADAPTER,
				  NULL, NULL, SCI_INFINITE_TIMEOUT, SCI_FLAG_BROADCAST, &sci_err);
		if (sci_err == SCI_ERR_OK)
			break;
		if (now_ns() - start > SETUP_NS)
			errx(1, "cannot join multicast group %u: %s", group, sci_str(sci_err));
		usleep(100000);
	}
	t1 = now_ns();
	if (SCIGetRemoteSegmentSize(W.rseg) < size)
		errx(1, "the group segment is %zu bytes, smaller than %zu", SCIGetRemoteSegmentSize(W.rseg),
		     size);
	SCI(W.base = SCIMapRemoteSegment(W.rseg, &W.map, 0, size, NULL, 0, &sci_err));
	SCI(SCICreateMapSequence(W.map, &W.sq, 0, &sci_err));
	while (SCIStartSequence(W.sq, 0, &sci_err) != SCI_SEQ_OK)
		;
	t[0] = t1 - start;
	t[1] = now_ns() - t1;
}

static void group_disconnect(uint64_t *ns)
{
	uint64_t t0 = now_ns();

	SCI(SCIRemoveSequence(W.sq, 0, &sci_err));
	SCI(SCIUnmapSegment(W.map, 0, &sci_err));
	SCI(SCIDisconnectSegment(W.rseg, 0, &sci_err));
	if (ns)
		*ns = now_ns() - t0;
}

static void writer_close(void)
{
	W.hdr->phase = PH_DONE;
	_mm_sfence();
	segment_destroy(W.cseg, W.cmap);
	SCI(SCIClose(W.sd, 0, &sci_err));
	SCITerminate();
}

static void check_seq(void)
{
	int s = SCICheckSequence(W.sq, 0, &sci_err);

	W.hist[s]++;
	if (s == SCI_SEQ_OK)
		return;
	if (!W.first_bad) {
		W.first_bad = s + 1;
		W.bad_slot = W.sent;
		W.bad_ns = now_ns() - W.t0;
	}
	unsigned tries = 0;

	while (SCIStartSequence(W.sq, 0, &sci_err) != SCI_SEQ_OK)
		if (++tries == 100000) {
			W.never_ok++;
			break;
		}
}

static uint64_t min_ack(void)
{
	uint64_t m = UINT64_MAX;

	for (unsigned d = 0; d < cfg.n; d++)
		if (W.alive >> d & 1)
			m = W.rep[d].seq < m ? W.rep[d].seq : m;
	return m;
}

static const char *hist_str(void)
{
	static char b[160];

	snprintf(b, sizeof b, "ok=%lu retriable=%lu not-retriable=%lu pending=%lu never-ok-after-100000-restarts=%lu",
		 W.hist[0], W.hist[1], W.hist[2], W.hist[3], W.never_ok);
	return b;
}

static int survive(void)
{
	return !strcmp(cfg.probe, "V2") || !strcmp(cfg.probe, "V4");
}

/* A member that has not acked up to want for lost_ms is dead; V2 and V4 go on without it. */
static void declare_dead(uint64_t want)
{
	int status = SCICheckSequence(W.sq, 0, &sci_err);

	for (unsigned d = 0; d < cfg.n; d++) {
		if (!(W.alive >> d & 1) || W.rep[d].seq >= want)
			continue;
		fprintf(stderr, "mcastprobe: member %u (node %u) acked %llu, wants %llu, sent %llu; sequence: %s\n",
			d, cfg.node[d], (unsigned long long)W.rep[d].seq, (unsigned long long)want,
			(unsigned long long)W.sent, seq_status[status]);
		W.death[d].dead = 1;
		W.death[d].ns = now_ns() - W.t0;
		W.death[d].slot = W.sent;
		W.death[d].status = status;
		if (!survive()) {
			printf("%s FAIL member %u (node %u) stopped acking at seq %llu after %.2f s; sequence: %s\n",
			       cfg.probe, d, cfg.node[d], (unsigned long long)W.rep[d].seq,
			       (now_ns() - W.t0) / 1e9, seq_status[status]);
			fflush(stdout);
			exit(1);
		}
		W.alive &= ~(1u << d);
	}
	if (!W.alive)
		errx(1, "no member is left");
	if (status != SCI_SEQ_OK) { /* clear it like check_seq */
		unsigned tries = 0;

		W.hist[status]++;
		while (SCIStartSequence(W.sq, 0, &sci_err) != SCI_SEQ_OK)
			if (++tries == 100000) {
				W.never_ok++;
				break;
			}
	}
}

static void window_wait(uint64_t seq, unsigned w)
{
	uint64_t start = now_ns();
	unsigned spins = 0;
	uint64_t need = seq > w ? seq - w : 0;

	while (seq - 1 - W.acked >= w) {
		W.acked = min_ack();
		if (++spins % 4096 == 0 && now_ns() - start > (uint64_t)lost_ms * 1000000) {
			declare_dead(need);
			start = now_ns();
		}
	}
}

/* Wait for the live members to have the report in: ready == 2 is not needed, seq is. */
static void wait_final(uint64_t want)
{
	window_wait(want + 1, 1);
}

static void print_member(unsigned d, const char *what)
{
	printf("  member %u node %u%s: %s\n", d, cfg.node[d], W.death[d].dead ? " (DEAD)" : "", what);
}

static int stream_verdict(unsigned long long total, double secs)
{
	int fail = 0, isv4 = !strcmp(cfg.probe, "V4");
	int isv2 = !strcmp(cfg.probe, "V2");
	unsigned long long stale = 0, corrupt = 0, miss = 0, over = 0, dead = 0;
	uint64_t last_slot = 0, last_ns = 0;
	char buf[128];

	for (unsigned d = 0; d < cfg.n; d++) {
		volatile struct rep *r = &W.rep[d];

		snprintf(buf, sizeof buf, "consumed %llu stale %llu corrupt %llu missed %llu overrun %llu",
			 (unsigned long long)r->c[4], (unsigned long long)r->c[0],
			 (unsigned long long)r->c[1], (unsigned long long)r->c[2],
			 (unsigned long long)r->c[3]);
		print_member(d, buf);
		if (W.death[d].dead) {
			dead++;
			last_slot = W.death[d].slot > last_slot ? W.death[d].slot : last_slot;
			last_ns = W.death[d].ns > last_ns ? W.death[d].ns : last_ns;
			continue;
		}
		stale += r->c[0];
		corrupt += r->c[1];
		miss += r->c[2];
		over += r->c[3];
		fail |= r->c[4] != total || r->seq != total + 1; /* the close slot is acked too */
	}
	fail |= stale || corrupt || miss || over;
	unsigned long long post = total - last_slot;
	double post_s = secs - last_ns / 1e9;

	if (isv2) {
		printf("V2 ANSWER writer %llu slots in %.1f s; slots missed by a member while others had them: %llu "
		       "(stale %llu corrupt %llu overrun %llu); members dead %llu; SCICheckSequence (every 1024 slots) %s; first non-ok: %s\n",
		       total, secs, miss, stale, corrupt, over, dead, hist_str(),
		       W.first_bad ? seq_status[W.first_bad - 1] : "none");
		return 0;
	}
	if (isv4) {
		int ok = dead && !fail && post_s >= 10;

		printf("V4 %s %llu members dead, writer went on %llu slots for %.1f s after the last was declared dead; "
		       "survivors consumed all, stale %llu corrupt %llu missed %llu overrun %llu; SCICheckSequence %s%s\n",
		       !dead ? "FAIL" : ok ? "PASS" : "FAIL", dead, post, post_s, stale, corrupt, miss, over,
		       hist_str(), dead ? "" : " (no member died: the kill did not land)");
		return !ok;
	}
	printf("%s %s writer %u: %llu slots in %.1f s (%.0f slots/s, %.0f MB/s) to %u members, stale %llu corrupt %llu "
	       "missed %llu overrun %llu; SCICheckSequence %s\n",
	       cfg.probe, fail ? "FAIL" : "PASS", cfg.wid, total, secs, total / secs, total * PAGE / secs / 1e6,
	       cfg.n, stale, corrupt, miss, over, hist_str());
	return fail;
}

/* The negative control for V1: the seq goes out before the page, so a member must see stale data. */
static void put_slot_unordered(volatile struct slot *s, uint64_t seq, uint32_t page, const void *src)
{
	s->seq = seq;
	s->page = page;
	memcpy((void *)s->data, src, PAGE);
	_mm_sfence();
}

static int writer_stream(void)
{
	volatile struct slot *ring;
	uint64_t total;
	double secs;

	writer_open();
	writer_wait_members();
	uint64_t t[3];

	group_connect(cfg.group, (size_t)(cfg.wid + 1) * RING_BYTES, t);
	ring = (volatile struct slot *)(W.base + cfg.wid * RING_BYTES);
	W.ring = ring;
	W.hdr->phase = PH_RUN;
	_mm_sfence();
	if (cfg.at)
		wait_until(cfg.at);
	W.t0 = now_ns();
	for (unsigned long i = 0;; i++) {
		uint64_t seq = ++W.sent;
		uint32_t page = page_of(seq, PAGES);

		if (i % 1024 == 0) {
			check_seq();
			if (cfg.secs && now_ns() - W.t0 > cfg.secs * NSEC_PER_SEC) {
				W.sent--;
				break;
			}
		}
		if (cfg.slots && seq > cfg.slots) {
			W.sent--;
			break;
		}
		window_wait(seq, cfg.window);
		fill(W.buf, page, seq);
		(cfg.unordered ? put_slot_unordered : put_slot)(slot_of(ring, seq), seq, page, W.buf);
	}
	check_seq();
	total = W.sent;
	secs = (now_ns() - W.t0) / 1e9;
	put_slot(slot_of(ring, total + 1), total + 1, CLOSE_PAGE, W.buf);
	W.sent++;
	wait_final(total + 1);
	check_seq();
	int rc = stream_verdict(total, secs);

	fflush(stdout);
	group_disconnect(NULL);
	writer_close();
	return rc;
}

static void wait_reports(void)
{
	uint64_t start = now_ns();

	for (unsigned d = 0; d < cfg.n; d++)
		while (W.rep[d].ready != 2 && now_ns() - start < 10 * NSEC_PER_SEC)
			usleep(1000);
}

static void connect_unicast(unsigned d)
{
	connect_retry(W.sd, &W.urseg[d], cfg.node[d], seg_id(SEG_DONOR, W.me, 0));
	SCI(W.uring[d] = SCIMapRemoteSegment(W.urseg[d], &W.umap[d], 0, RING_BYTES, NULL, 0, &sci_err));
}

static int writer_v3(void)
{
	uint64_t n = cfg.iters, t[3], t0;
	volatile struct slot *a;

	writer_open();
	writer_wait_members();
	connect_unicast(0);
	group_connect(cfg.group, RING_BYTES, t);
	a = (volatile struct slot *)W.base;
	W.hdr->phase = PH_RUN;
	_mm_sfence();
	t0 = now_ns();
	for (uint64_t i = 1; i <= n; i++) {
		slot_of(a, i)->seq = i; /* A, multicast */
		if (cfg.fence)
			_mm_sfence();
		slot_of(W.uring[0], i)->seq = i; /* B, unicast to member 0 */
		_mm_sfence();
		uint64_t start = now_ns();

		while (W.rep[0].seq < i)
			if (now_ns() - start > (uint64_t)lost_ms * 1000000 * 5)
				errx(1, "member 0 did not see both writes of iteration %llu", (unsigned long long)i);
	}
	for (uint64_t start = now_ns(); !W.rep[0].c[3];)
		if (now_ns() - start > 10 * NSEC_PER_SEC)
			errx(1, "member 0 never reported its counts");
	printf("V3 ANSWER %llu iterations, %s sfence between the multicast write A and the unicast write B, "
	       "%.1f s: member saw B before A in %llu, A before B in %llu, unproven (both there at once) in %llu\n",
	       (unsigned long long)n, cfg.fence ? "with" : "without", (now_ns() - t0) / 1e9,
	       (unsigned long long)W.rep[0].c[1], (unsigned long long)W.rep[0].c[0],
	       (unsigned long long)W.rep[0].c[2]);
	fflush(stdout);
	group_disconnect(NULL);
	SCI(SCIUnmapSegment(W.umap[0], 0, &sci_err));
	SCI(SCIDisconnectSegment(W.urseg[0], 0, &sci_err));
	writer_close();
	return 0;
}

static void put_tag(uint64_t seq, uint32_t tag)
{
	put_slot(slot_of(W.ring, seq), seq, tag, W.buf);
}

/* Put slots at -rate_us for ms milliseconds, tagged tag. */
static void stream_for(unsigned ms, uint32_t tag)
{
	uint64_t end = now_ns() + (uint64_t)ms * 1000000;

	while (now_ns() < end) {
		uint64_t next = now_ns() + cfg.rate_us * 1000ull;

		put_tag(++W.sent, tag);
		while (now_ns() < next)
			;
	}
}

static int writer_v5(void)
{
	uint64_t t[3], re[3], dis;
	uint64_t before, mid, after;
	unsigned l = cfg.late;

	writer_open();
	writer_wait_members();
	group_connect(cfg.group, RING_BYTES, t);
	printf("V5 connect %.1f ms, map %.1f ms\n", t[0] / 1e6, t[1] / 1e6);
	W.ring = (volatile struct slot *)W.base;
	W.hdr->phase = PH_RUN;
	_mm_sfence();
	wait_until(cfg.at);
	stream_for(cfg.secs * 1000 / 2, 1);
	before = W.rep[l].c[1];
	printf("V5 late member %u at +%u s, before any remap: first seq %llu, counted %llu, ready %llu\n", l,
	       cfg.secs / 2, (unsigned long long)W.rep[l].c[0], (unsigned long long)before,
	       (unsigned long long)W.rep[l].ready);
	stream_for(1000, 1);
	mid = W.rep[l].c[1];
	group_disconnect(&dis);
	group_connect(cfg.group, RING_BYTES, re);
	W.ring = (volatile struct slot *)W.base;
	printf("V5 remap: disconnect %.1f ms, connect %.1f ms, map %.1f ms, total %.1f ms\n", dis / 1e6,
	       re[0] / 1e6, re[1] / 1e6, (dis + re[0] + re[1]) / 1e6);
	stream_for(cfg.secs * 1000 / 2, 1);
	after = W.rep[l].c[1];
	W.hdr->phase = PH_DONE;
	_mm_sfence();
	wait_reports();
	printf("V5 ANSWER a member that created its group segment after the writer mapped the group %s "
	       "without a reconnect (first seq it saw %llu, %llu slots counted by +%u s, %llu more in the next %u s after "
	       "the writer remapped, which took %.1f ms); slots skipped by each member: ",
	       before ? "receives later writes" : "does NOT receive writes", (unsigned long long)W.rep[l].c[0],
	       (unsigned long long)before, cfg.secs / 2, (unsigned long long)(after - mid), cfg.secs / 2,
	       (dis + re[0] + re[1]) / 1e6);
	for (unsigned d = 0; d < cfg.n; d++)
		printf("member %u %llu, first seq %llu; ", d, (unsigned long long)W.rep[d].bad,
		       (unsigned long long)W.rep[d].c[0]);
	printf("\n");
	fflush(stdout);
	group_disconnect(NULL);
	writer_close();
	return 0;
}

static int writer_v9b(void)
{
	uint64_t t[3];

	writer_open();
	writer_wait_members();
	wait_until(cfg.at);
	if (cfg.ngroups > 3)
		errx(1, "V9b takes at most 3 -groups");
	W.hdr->phase = PH_RUN;
	_mm_sfence();
	for (unsigned g = 0; g < cfg.ngroups; g++) {
		group_connect(cfg.groups[g], RING_BYTES, t);
		W.ring = (volatile struct slot *)W.base;
		W.sent = 0;
		stream_for(cfg.secs * 1000, g + 1);
		printf("V9b wrote %llu slots tagged %u to group %u\n", (unsigned long long)W.sent, cfg.groups[g],
		       cfg.groups[g]);
		group_disconnect(NULL);
	}
	W.hdr->phase = PH_DONE;
	_mm_sfence();
	wait_reports();
	int isolated = 1;

	printf("V9b ANSWER per member (group): slots counted by tag: ");
	for (unsigned d = 0; d < cfg.n; d++) {
		printf("member %u (group %u) tag1 %llu tag2 %llu; ", d, cfg.mgroups[d],
		       (unsigned long long)W.rep[d].c[2], (unsigned long long)W.rep[d].c[3]);
		for (unsigned k = 0; k < 3; k++)
			if (k + 1 != cfg.mgroups[d] && W.rep[d].c[2 + k])
				isolated = 0;
		if (cfg.mgroups[d] <= 3 && !W.rep[d].c[1 + cfg.mgroups[d]])
			isolated = 0;
	}
	printf("%s\n", isolated ? "-> each member got only its own group's writes" : "-> groups leaked or a member got nothing");
	fflush(stdout);
	writer_close();
	return 0;
}

static int writer_v6b(void)
{
	static const size_t off[6] = { 0, (1 << 20) - 8, (4 << 20) - 8, 4 << 20, (8 << 20) - 8, (16 << 20) - 8 };
	static const size_t sizes[] = { 4 << 20, 8 << 20, 16 << 20 };
	size_t mapped = 0;

	writer_open();
	writer_wait_members();
	for (unsigned tries = 0;; sleep(1)) {
		SCIConnectSegment(W.sd, &W.rseg, DIS_BROADCAST_NODEID_GROUP_ALL, cfg.group, ADAPTER, NULL,
				  NULL, SCI_INFINITE_TIMEOUT, SCI_FLAG_BROADCAST, &sci_err);
		if (sci_err == SCI_ERR_OK)
			break;
		printf("V6b connect: %s\n", sci_str(sci_err));
		if (++tries > 5)
			return 1;
	}
	printf("V6b connect ok, SCIGetRemoteSegmentSize %zu\n", SCIGetRemoteSegmentSize(W.rseg));
	/* Ascending, keeping the largest map that works. */
	for (unsigned i = 0; i < 3; i++) {
		sci_map_t m;
		volatile uint8_t *p = SCIMapRemoteSegment(W.rseg, &m, 0, sizes[i], NULL, 0, &sci_err);

		printf("V6b map %zu MB: %s\n", sizes[i] >> 20, sci_err == SCI_ERR_OK ? "ok" : sci_str(sci_err));
		if (sci_err != SCI_ERR_OK)
			continue;
		if (mapped)
			SCI(SCIUnmapSegment(W.map, 0, &sci_err));
		W.base = p;
		W.map = m;
		mapped = sizes[i];
	}
	if (!mapped)
		return 1;
	W.hdr->phase = PH_RUN;
	_mm_sfence();
	for (unsigned i = 0; i < 6; i++)
		if (off[i] + 8 <= mapped)
			*(volatile uint64_t *)(W.base + off[i]) = 0xA0 + i;
	_mm_sfence();
	sleep(1);
	W.hdr->phase = PH_DONE;
	_mm_sfence();
	wait_reports();
	printf("V6b ANSWER writer mapped %zu MB; markers at 0, 1MB-8, 4MB-8, 4MB, 8MB-8, 16MB-8 are bits 0..5; "
	       "per member: ", mapped >> 20);
	for (unsigned d = 0; d < cfg.n; d++)
		printf("member %u size %llu KB saw 0x%llx; ", d, (unsigned long long)(W.rep[d].c[1] >> 10),
		       (unsigned long long)W.rep[d].c[0]);
	printf("\n");
	fflush(stdout);
	SCI(SCIUnmapSegment(W.map, 0, &sci_err));
	SCI(SCIDisconnectSegment(W.rseg, 0, &sci_err));
	writer_close();
	return 0;
}

static int writer_v10(void)
{
	uint64_t *v[3];
	uint64_t t[3];
	unsigned n = cfg.iters;
	enum { WARM = 5000 };
	volatile struct slot *ring[MAX_MEMBERS];

	writer_open();
	writer_wait_members();
	if (cfg.mcast) {
		group_connect(cfg.group, RING_BYTES, t);
		ring[0] = (volatile struct slot *)W.base;
	} else {
		for (unsigned d = 0; d < cfg.n; d++) {
			connect_unicast(d);
			ring[d] = W.uring[d];
		}
	}
	for (unsigned k = 0; k < 3; k++)
		if (!(v[k] = malloc(sizeof(uint64_t) * n)))
			err(1, "malloc");
	W.hdr->phase = PH_RUN;
	_mm_sfence();
	warm_up();
	for (unsigned i = 0; i < WARM + n; i++) {
		uint64_t seq = i + 1, t0, t1, first = 0, all = 0, mask = 0;
		uint32_t page = page_of(seq, PAGES);
		unsigned got = 0;

		fill(W.buf, page, seq);
		t0 = now_ns();
		for (unsigned d = 0; d < (cfg.mcast ? 1 : cfg.n); d++)
			put_slot(slot_of(ring[d], seq), seq, page, W.buf);
		t1 = now_ns();
		while (got < cfg.n) {
			unsigned before = got;

			for (unsigned d = 0; d < cfg.n; d++)
				if (!(mask >> d & 1) && W.rep[d].seq >= seq) {
					mask |= 1u << d;
					got++;
				}
			if (got != before) {
				uint64_t now = now_ns();

				if (!first)
					first = now;
				all = now;
			} else if (now_ns() - t0 > (uint64_t)lost_ms * 1000000) {
				errx(1, "no echo for seq %llu", (unsigned long long)seq);
			}
		}
		if (i >= WARM) {
			v[0][i - WARM] = t1 - t0;
			v[1][i - WARM] = first - t0;
			v[2][i - WARM] = all - t0;
		}
	}
	for (unsigned k = 0; k < 3; k++)
		sort_u64(v[k], n);
	printf("V10 ANSWER %s, %u members, %u puts: issue p50 %.2f us p99 %.2f; first echo seen p50 %.2f p99 %.2f; "
	       "all echoes p50 %.2f p99 %.2f (round trips; one way is about half, minus the echo's unicast leg)\n",
	       cfg.mcast ? "multicast" : "unicast", cfg.n, n, pct(v[0], n, 0.5), pct(v[0], n, 0.99),
	       pct(v[1], n, 0.5), pct(v[1], n, 0.99), pct(v[2], n, 0.5), pct(v[2], n, 0.99));
	fflush(stdout);
	if (cfg.mcast)
		group_disconnect(NULL);
	else
		for (unsigned d = 0; d < cfg.n; d++) {
			SCI(SCIUnmapSegment(W.umap[d], 0, &sci_err));
			SCI(SCIDisconnectSegment(W.urseg[d], 0, &sci_err));
		}
	writer_close();
	return 0;
}

static int writer(void)
{
	const char *p = cfg.probe;

	if (!strcmp(p, "V1") || !strcmp(p, "V2") || !strcmp(p, "V4") || !strcmp(p, "V8"))
		return writer_stream();
	if (!strcmp(p, "V3"))
		return writer_v3();
	if (!strcmp(p, "V5"))
		return writer_v5();
	if (!strcmp(p, "V6b"))
		return writer_v6b();
	if (!strcmp(p, "V9b"))
		return writer_v9b();
	if (!strcmp(p, "V10"))
		return writer_v10();
	errx(1, "no writer for probe %s", p);
}

/* --- one-process probes: V6a, V7, V9a --- */

/* Create, map, prepare and publish a local segment; returns where it failed, or NULL. */
static const char *create_full(sci_desc_t sd, sci_local_segment_t *seg, sci_map_t *map, unsigned id,
			       size_t size, unsigned flags, sci_error_t *e)
{
	SCICreateSegment(sd, seg, id, size, NULL, NULL, flags, e);
	if (*e != SCI_ERR_OK)
		return "create";
	SCIMapLocalSegment(*seg, map, 0, size, NULL, 0, e);
	if (*e != SCI_ERR_OK)
		return "map";
	SCIPrepareSegment(*seg, ADAPTER, 0, e);
	if (*e != SCI_ERR_OK)
		return "prepare";
	SCISetSegmentAvailable(*seg, ADAPTER, 0, e);
	return *e != SCI_ERR_OK ? "available" : NULL;
}

/* Best effort, whatever stage create_full reached. */
static void destroy_full(sci_local_segment_t seg, sci_map_t map, const char *failed)
{
	sci_error_t e;
	uint64_t start = now_ns();

	if (!failed || strcmp(failed, "create")) {
		if (!failed || !strcmp(failed, "available") || !strcmp(failed, "prepare"))
			SCISetSegmentUnavailable(seg, ADAPTER, 0, &e);
		if (!failed || strcmp(failed, "map"))
			SCIUnmapSegment(map, 0, &e);
		while (SCIRemoveSegment(seg, 0, &e), e == SCI_ERR_BUSY && now_ns() - start < 5 * NSEC_PER_SEC)
			usleep(10000);
	}
}

/* Unicast segments of step bytes until one fails or cap; a new descriptor every 16, which may limit their number. */
static const char *fail_str(const char *stage, sci_error_t e)
{
	static char b[128];

	snprintf(b, sizeof b, "%s: %s", stage, sci_str(e));
	return b;
}

static unsigned fill_pool(unsigned base_id, size_t step, size_t cap, const char **stage, sci_error_t *e)
{
	enum { PER_SD = 16, MAX = 4096 };
	static sci_desc_t sd[MAX / PER_SD];
	static sci_local_segment_t seg[MAX];
	static sci_map_t map[MAX];
	unsigned n = 0;

	*stage = NULL;
	while (n < MAX && (n + 1) * step <= cap) {
		if (n % PER_SD == 0)
			SCI(SCIOpen(&sd[n / PER_SD], 0, &sci_err));
		*stage = create_full(sd[n / PER_SD], &seg[n], &map[n], base_id + n, step, 0, e);
		if (*stage) {
			destroy_full(seg[n], map[n], *stage);
			break;
		}
		n++;
	}
	for (unsigned i = 0; i < n; i++)
		destroy_full(seg[i], map[i], NULL);
	for (unsigned i = 0; i <= n / PER_SD && i < MAX / PER_SD; i++)
		if (i * PER_SD < n + 1)
			SCI(SCIClose(sd[i], 0, &sci_err));
	return n;
}

static int v6a(void)
{
	static const size_t sizes[] = { 100, 4096, 4097, 65536, 1 << 20, 4 << 20, 16 << 20, (32 << 20) - 4096,
					32 << 20, (32 << 20) + 4096, 64 << 20, 128 << 20, 512 << 20 };
	size_t lo = 0, hi = 0;
	const size_t step = (size_t)cfg.step_mb << 20, cap = (size_t)cfg.cap_gb << 30;
	sci_desc_t sd;
	sci_error_t e;
	const char *stage;
	unsigned n0, n1 = 0, n2 = 0;

	SCI(SCIInitialize(0, &sci_err));
	SCI(SCIOpen(&sd, 0, &sci_err));
	for (unsigned i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		sci_local_segment_t seg;
		sci_map_t map;

		stage = create_full(sd, &seg, &map, cfg.group, sizes[i], SCI_FLAG_BROADCAST, &e);
		printf("V6a group segment %zu bytes: %s\n", sizes[i], stage ? sci_str(e) : "ok");
		if (stage)
			printf("V6a   failed at %s\n", stage);
		else {
			lo = lo ? lo : sizes[i];
			hi = sizes[i];
		}
		destroy_full(seg, map, stage);
	}
	n0 = fill_pool(0xd6000000, step, cap, &stage, &e);
	printf("V6a pool, unicast segments of %zu MB alone: %u made (%zu MB)%s%s\n", step >> 20, n0,
	       n0 * (step >> 20), stage ? ", failed at " : ", cap reached", stage ? fail_str(stage, e) : "");
	for (unsigned k = 0; k < 2; k++) {
		sci_local_segment_t g;
		sci_map_t gm;
		unsigned flags = SCI_FLAG_BROADCAST | (k ? SCI_FLAG_ALLOW_UNICAST : 0);
		const char *gstage = create_full(sd, &g, &gm, cfg.group, (size_t)cfg.gsize_mb << 20, flags, &e);

		if (gstage) {
			printf("V6a group (%s) %u MB: %s\n", k ? "ALLOW_UNICAST" : "plain", cfg.gsize_mb, sci_str(e));
			destroy_full(g, gm, gstage);
			continue;
		}
		unsigned n = fill_pool(0xd6000000, step, cap, &stage, &e);

		printf("V6a pool, with a %s %u MB group segment: %u made (%zu MB)%s%s\n",
		       k ? "ALLOW_UNICAST" : "plain", cfg.gsize_mb, n, n * (step >> 20), stage ? ", failed at " : ", cap reached",
		       stage ? fail_str(stage, e) : "");
		if (k)
			n2 = n;
		else
			n1 = n;
		destroy_full(g, gm, NULL);
	}
	if (!cfg.step_mb || cfg.step_mb > 32)
		errx(1, "-step is 1 to 32");
	printf("V6a ANSWER group segments of %zu to %zu bytes could be created (smaller than 32 MB: %s); "
	       "pool in %zu MB steps: %u alone, %u with a plain %u MB group (difference %d MB), %u with an ALLOW_UNICAST one "
	       "(difference %d MB)\n",
	       lo, hi, lo && lo < (32 << 20) ? "yes" : "no", step >> 20, n0, n1, cfg.gsize_mb,
	       (int)(n0 - n1) * (int)(step >> 20), n2, (int)(n0 - n2) * (int)(step >> 20));
	SCI(SCIClose(sd, 0, &sci_err));
	return 0;
}

static int v7(void)
{
	sci_desc_t a, b;
	sci_local_segment_t s1, s2, s3;
	sci_map_t m1, m2, m3;
	sci_error_t e1, e2, e3;
	const char *st1, *st2, *st3;

	SCI(SCIInitialize(0, &sci_err));
	SCI(SCIOpen(&a, 0, &sci_err));
	SCI(SCIOpen(&b, 0, &sci_err));
	st1 = create_full(a, &s1, &m1, cfg.group, RING_BYTES, SCI_FLAG_BROADCAST, &e1);
	sleep(1);
	st2 = create_full(b, &s2, &m2, cfg.group, RING_BYTES, SCI_FLAG_BROADCAST, &e2);
	/* SCI_FLAG_AUTO_ID picks a free ID from group..group+128, which would be another group. */
	st3 = create_full(b, &s3, &m3, cfg.group, RING_BYTES, SCI_FLAG_BROADCAST | SCI_FLAG_AUTO_ID, &e3);
	printf("V7 ANSWER pid %d join of group %u: first descriptor %s; second descriptor in the same process %s; "
	       "with SCI_FLAG_AUTO_ID %s, segment ID %u\n", getpid(), cfg.group, st1 ? sci_str(e1) : "ok",
	       st2 ? sci_str(e2) : "ok", st3 ? sci_str(e3) : "ok", st3 ? 0 : SCIGetLocalSegmentId(s3));
	fflush(stdout);
	sleep(cfg.secs);
	if (!st2)
		destroy_full(s2, m2, NULL);
	else
		destroy_full(s2, m2, st2);
	destroy_full(s3, m3, st3);
	destroy_full(s1, m1, st1);
	SCI(SCIClose(b, 0, &sci_err));
	SCI(SCIClose(a, 0, &sci_err));
	return 0;
}

static int v9a(void)
{
	static const unsigned ids[] = { 0, 1, 2, 3, 4, 5, 7, 8, 15, 16, 31, 32, 63, 64, 127, 128, 255, 256, 1000,
					0xffff, 0x10000, 0xd5000000u };
	sci_desc_t sd;
	unsigned groups = 0, nids = sizeof ids / sizeof *ids;
	const unsigned *id = cfg.ngroups ? cfg.groups : ids;
	char list[512] = "", bad[512] = "";
	sci_query_adapter_t q = { .localAdapterNo = ADAPTER, .subcommand = SCI_Q_ADAPTER_MCAST_MAX_GROUPS,
				  .data = &groups };

	SCI(SCIInitialize(0, &sci_err));
	SCI(SCIOpen(&sd, 0, &sci_err));
	SCIQuery(SCI_Q_ADAPTER, &q, 0, &sci_err);
	printf("V9a SCI_Q_ADAPTER_MCAST_MAX_GROUPS: %u (%s)\n", groups, sci_str(sci_err));
	if (cfg.ngroups)
		nids = cfg.ngroups;
	for (unsigned i = 0; i < nids; i++) {
		sci_local_segment_t seg;
		sci_map_t map;
		sci_error_t e;
		const char *stage = create_full(sd, &seg, &map, id[i], RING_BYTES, SCI_FLAG_BROADCAST, &e);
		char one[96];

		printf("V9a group segment ID 0x%x: %s%s%s\n", id[i], stage ? stage : "ok", stage ? ": " : "",
		       stage ? sci_str(e) : "");
		if (stage) {
			snprintf(one, sizeof one, " 0x%x(%s)", id[i], stage);
			strncat(bad, one, sizeof bad - strlen(bad) - 1);
		} else {
			snprintf(one, sizeof one, " 0x%x", id[i]);
			strncat(list, one, sizeof list - strlen(list) - 1);
		}
		destroy_full(seg, map, stage);
		usleep(200000);
	}
	printf("V9a ANSWER %u groups reported; IDs that created a group segment:%s; refused:%s\n", groups, list,
	       bad);
	SCI(SCIClose(sd, 0, &sci_err));
	return 0;
}

static void usage(void)
{
	fprintf(stderr,
		"usage: mcastprobe -probe V1|V2|V3|V4|V5|V8|V9b|V10|V6b -role writer|member -rn NODE,... [options]\n"
		"       mcastprobe -probe V6a|V7|V9a [options]\n"
		"writer -rn: the members' nodes, rank order; member -rn: the writers' nodes\n"
		"options: -rank R -group G -nw N -wid K -slots N -t SEC -window W -lost MS -at EPOCH\n"
		"         -late R -join-at EPOCH -n ITERS -fence -unordered -mode unicast|mcast -size BYTES\n"
		"         -groups G,G -mgroups G,G,... -timeout S -rate US -cap GB -gsize MB -step MB -cpu CPU\n");
	exit(2);
}

int main(int argc, char **argv)
{
	static const struct option opts[] = {
		{ "probe", required_argument, NULL, 'P' }, { "role", required_argument, NULL, 'R' },
		{ "rn", required_argument, NULL, 'r' },    { "rank", required_argument, NULL, 'k' },
		{ "group", required_argument, NULL, 'g' }, { "nw", required_argument, NULL, 'W' },
		{ "wid", required_argument, NULL, 'w' },   { "slots", required_argument, NULL, 's' },
		{ "t", required_argument, NULL, 't' },     { "window", required_argument, NULL, 'o' },
		{ "lost", required_argument, NULL, 'l' },  { "at", required_argument, NULL, 'a' },
		{ "late", required_argument, NULL, 'L' },  { "join-at", required_argument, NULL, 'j' },
		{ "n", required_argument, NULL, 'n' },     { "fence", no_argument, NULL, 'f' }, { "unordered", no_argument, NULL, 'U' },
		{ "mode", required_argument, NULL, 'm' },  { "size", required_argument, NULL, 'z' },
		{ "groups", required_argument, NULL, 'G' }, { "mgroups", required_argument, NULL, 'M' },
		{ "rate", required_argument, NULL, 'T' },  { "cap", required_argument, NULL, 'C' },
		{ "gsize", required_argument, NULL, 'S' }, { "timeout", required_argument, NULL, 'O' }, { "step", required_argument, NULL, 'e' }, { "cpu", required_argument, NULL, 'c' },
		{ 0 }
	};
	int opt, cpu = 2;

	while ((opt = getopt_long_only(argc, argv, "", opts, NULL)) != -1) {
		switch (opt) {
		case 'P': cfg.probe = optarg; break;
		case 'R':
			if (strcmp(optarg, "writer") && strcmp(optarg, "member"))
				usage();
			cfg.writer = !strcmp(optarg, "writer");
			break;
		case 'r': parse_list("-rn", optarg, cfg.node, &cfg.n, MAX_MEMBERS); break;
		case 'k': cfg.rank = parse_uint("-rank", optarg); break;
		case 'g': cfg.group = parse_uint("-group", optarg); break;
		case 'W': cfg.nw = parse_uint("-nw", optarg); break;
		case 'w': cfg.wid = parse_uint("-wid", optarg); break;
		case 's': cfg.slots = strtoull(optarg, NULL, 0); break;
		case 't': cfg.secs = parse_uint("-t", optarg); break;
		case 'o': cfg.window = parse_uint("-window", optarg); break;
		case 'l': lost_ms = parse_uint("-lost", optarg); break;
		case 'a': cfg.at = strtoul(optarg, NULL, 0); break;
		case 'L': cfg.late = parse_uint("-late", optarg); cfg.late_set = 1; break;
		case 'j': cfg.join_at = strtoul(optarg, NULL, 0); break;
		case 'n': cfg.iters = strtoull(optarg, NULL, 0); break;
		case 'f': cfg.fence = 1; break;
		case 'U': cfg.unordered = 1; break;
		case 'm':
			if (strcmp(optarg, "unicast") && strcmp(optarg, "mcast"))
				usage();
			cfg.mcast = !strcmp(optarg, "mcast");
			break;
		case 'z': cfg.size = strtoull(optarg, NULL, 0); break;
		case 'G': parse_list("-groups", optarg, cfg.groups, &cfg.ngroups, MAX_GROUPS); break;
		case 'M': { unsigned n = 0; parse_list("-mgroups", optarg, cfg.mgroups, &n, MAX_MEMBERS); break; }
		case 'T': cfg.rate_us = parse_uint("-rate", optarg); break;
		case 'C': cfg.cap_gb = parse_uint("-cap", optarg); break;
		case 'S': cfg.gsize_mb = parse_uint("-gsize", optarg); break;
		case 'O': cfg.timeout_s = parse_uint("-timeout", optarg); break;
		case 'e': cfg.step_mb = parse_uint("-step", optarg); break;
		case 'c': cpu = parse_uint("-cpu", optarg); break;
		default: usage();
		}
	}
	if (!cfg.probe || optind < argc)
		usage();
	if (cfg.nw < 1 || cfg.nw > MAX_WRITERS || cfg.wid >= MAX_WRITERS || cfg.window < 1 || cfg.window > RING / 2)
		errx(1, "-nw and -wid are below %d, -window is 1 to %d", MAX_WRITERS, RING / 2);
	if (cfg.writer && (!strcmp(cfg.probe, "V1") || !strcmp(cfg.probe, "V2") || !strcmp(cfg.probe, "V4") ||
			   !strcmp(cfg.probe, "V8")) && !cfg.slots && !cfg.secs)
		errx(1, "a stream needs -slots or -t");
	pin(cpu);
	if (!strcmp(cfg.probe, "V6a"))
		return v6a();
	if (!strcmp(cfg.probe, "V7"))
		return v7();
	if (!strcmp(cfg.probe, "V9a"))
		return v9a();
	if (!cfg.n)
		usage();
	return cfg.writer ? writer() : member();
}
