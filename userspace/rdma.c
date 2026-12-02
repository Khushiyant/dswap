// SPDX-License-Identifier: Apache-2.0
/*
 * Transport over RDMA reliable connections (libibverbs and librdmacm), for
 * hosts with an InfiniBand or RoCE adapter. Needs no root, but the locked-memory
 * limit (ulimit -l) must cover the donor's region and the client's buffers.
 *
 * The donor registers its whole region before it listens, on the device it is
 * bound to or on every device if it is not, and hands the client the rkey and
 * base address. Everything after that is one-sided: a fetch is an RDMA read
 * into the client's landing pages, a put an RDMA write, and the donor's CPU
 * sleeps in rdma_cm until the client disconnects.
 *
 * The client makes fetch_slots + 1 connections, each its own QP and CQ. The
 * first fetch_slots serve fetches, one per slot, so slots never share a queue
 * and a fetch is a post and a busy-poll on its own CQ. The last carries puts.
 * Each connection says which one it is in the private data of its request:
 *
 *   request {magic, RDMA_ABI, pages, slot, conns}
 *   reply   {RDMA_MAGIC, status, RDMA_ABI, rkey, pages, base}   (also in a reject)
 *
 * Both structs are host-endian: the two ends are assumed to share a byte order.
 *
 * Both fit the 56 bytes an RC request may carry and the 196 of a reply.
 *
 * A put copies the page into a registered ring and posts a write from there,
 * because the caller reuses src (a plugin's scratch is on its stack) as soon
 * as put returns. A slot of the ring is free again when its write completes;
 * flush waits for all of them, then posts one small signaled read behind them
 * on the same QP: a completed write is not promised visible to a read on
 * another QP, but a read behind writes on its own QP is the standard fence.
 * RC orders the reads of one slot
 * and completes them in order, so only the last read of a fetch is signaled.
 *
 * A donor is lost on any error completion, when a completion takes lost_ms
 * (0: no limit, as in tcp), or when the CM channel has an event (after
 * connecting, every event means the donor disconnected or its device went
 * away). The data path calls no malloc and takes no CM event, so a
 * SIGBUS handler can fetch.
 *
 * forward declines: a one-sided store would need a donor-side write log or a
 * remote atomic on 8 aligned bytes, and the swap core falls back to a fetch.
 * try_open is NULL: it must not allocate while the region is live.
 *
 * The donor serves one client. The first connection must arrive within timeout_s;
 * after that it waits for the client to disconnect without a time limit (it
 * sees no traffic to time, so a client that dies silently, with no FIN to the
 * CM, is waited for forever and its slots stay taken).
 */
#define _GNU_SOURCE
#include <errno.h>
#include <stdalign.h>
#include <infiniband/verbs.h>
#include <poll.h>
#include <rdma/rdma_cma.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include "transport.h"

#define RDMA_ABI   1
#define RDMA_MAGIC 0x64535750u /* "dSWP" */
#define PUT_RING   64 /* writes in flight */
#define SPINS      1024 /* completion polls between looks at the clock */
#define SETUP_MS   5000 /* each step of connecting */

struct hello {
	uint32_t magic, abi, pages, slot, conns;
};

enum { OK, BAD_MAGIC, BAD_ABI, BAD_PAGES, BAD_SLOT, BAD_DEVICE };

struct answer {
	uint32_t magic, status, abi, rkey, pages;
	uint64_t base;
};

_Static_assert(sizeof(struct hello) <= 56, "too big for an RC request");
_Static_assert(sizeof(struct answer) <= 148, "too big for a reject");

struct qp {
	struct rdma_cm_id *id;
	struct ibv_cq *cq;
} __attribute__((aligned(64)));

struct rd_conn {
	struct rdma_event_channel *ch;
	struct ibv_pd *pd;
	struct ibv_mr *mr;
	uint64_t base; /* the donor's region */
	uint32_t rkey;
	/* fetch_slots * MAX_BATCH landing pages, then the put ring. */
	uint8_t *buf;
	size_t buf_len;
	unsigned nfetch;
	struct qp q[FETCH_SLOTS_MAX + 1]; /* q[nfetch] carries puts */
	/* Read by every fetch, written once: a line of its own. */
	int dead __attribute__((aligned(64)));
	/* Written by every put. */
	volatile int lock __attribute__((aligned(64))); /* covers the rest */
	unsigned head, inflight;
	int dirty; /* puts since the last flush */
};

static void note(const char *why)
{
	syscall(SYS_write, 2, "rdma: ", 6);
	syscall(SYS_write, 2, why, strlen(why));
	syscall(SYS_write, 2, "\n", 1);
}

static void fail(struct rd_conn *c, const char *why)
{
	if (!__atomic_exchange_n(&c->dead, 1, __ATOMIC_RELAXED))
		note(why);
}

static void take(struct rd_conn *c)
{
	while (__atomic_exchange_n(&c->lock, 1, __ATOMIC_ACQUIRE))
		while (__atomic_load_n(&c->lock, __ATOMIC_RELAXED))
			syscall(SYS_sched_yield);
}

static void drop(struct rd_conn *c)
{
	__atomic_store_n(&c->lock, 0, __ATOMIC_RELEASE);
}

/* The CM channel is readable: after connecting, the donor has gone. */
static int cm_event(struct rd_conn *c)
{
	struct pollfd pf = { .fd = c->ch->fd, .events = POLLIN };

	return poll(&pf, 1, 0) == 1;
}

/* One completion from cq. 0, or -1: the link failed, timed out or erred. */
static int reap(struct rd_conn *c, struct ibv_cq *cq)
{
	struct ibv_wc wc;
	uint64_t t0 = 0, waited;
	unsigned spins = 0;
	int n;

	while (!(n = ibv_poll_cq(cq, 1, &wc))) {
		if (++spins % SPINS)
			continue;
		if (__atomic_load_n(&c->dead, __ATOMIC_RELAXED))
			return -1;
		if (!t0)
			t0 = now_ns();
		waited = now_ns() - t0;
		if (lost_ms && waited > (uint64_t)lost_ms * 1000000) {
			/* We may have been descheduled past the limit: look once more. */
			if ((n = ibv_poll_cq(cq, 1, &wc)))
				break;
			fail(c, "no completion within lost_ms");
			return -1;
		}
		/* A disconnect is worth a system call only once we are waiting. */
		if (waited > 1000000 && cm_event(c)) {
			fail(c, "the donor disconnected");
			return -1;
		}
	}
	if (n < 0 || wc.status != IBV_WC_SUCCESS) {
		fail(c, n < 0 ? "ibv_poll_cq failed" : ibv_wc_status_str(wc.status));
		return -1;
	}
	return 0;
}

static const uint8_t *rd_fetch(void *conn, unsigned slot, const uint32_t *pg, unsigned k)
{
	struct rd_conn *c = conn;
	uint8_t *land = c->buf + (size_t)slot * MAX_BATCH * PAGE;
	struct ibv_send_wr wr[MAX_BATCH], *bad;
	struct ibv_sge sge[MAX_BATCH];
	unsigned n = 0;

	if (__atomic_load_n(&c->dead, __ATOMIC_RELAXED))
		return NULL;
	/* One read per run of consecutive pages; readahead can skip a page. */
	for (unsigned i = 0, run; i < k; i += run, n++) {
		for (run = 1; i + run < k && pg[i + run] == pg[i] + run; run++)
			;
		sge[n] = (struct ibv_sge){ (uintptr_t)land + (size_t)i * PAGE,
					   run * PAGE, c->mr->lkey };
		wr[n] = (struct ibv_send_wr){
			.sg_list = &sge[n], .num_sge = 1, .opcode = IBV_WR_RDMA_READ,
			.wr.rdma = { c->base + (uint64_t)pg[i] * PAGE, c->rkey },
			.next = &wr[n + 1],
		};
	}
	wr[n - 1].next = NULL;
	wr[n - 1].send_flags = IBV_SEND_SIGNALED;
	if (ibv_post_send(c->q[slot].id->qp, wr, &bad)) {
		fail(c, "ibv_post_send failed");
		return NULL;
	}
	return reap(c, c->q[slot].cq) ? NULL : land;
}

/* Collects finished writes without waiting. Lock held. */
static int put_reclaim(struct rd_conn *c)
{
	struct ibv_wc wc;

	while (c->inflight) {
		int n = ibv_poll_cq(c->q[c->nfetch].cq, 1, &wc);

		if (!n)
			return 0;
		if (n < 0 || wc.status != IBV_WC_SUCCESS) {
			fail(c, n < 0 ? "ibv_poll_cq failed" : ibv_wc_status_str(wc.status));
			return -1;
		}
		c->inflight--;
	}
	return 0;
}

static int rd_put(void *conn, uint32_t pg, const uint8_t *src)
{
	struct rd_conn *c = conn;
	struct qp *q = &c->q[c->nfetch];
	struct ibv_send_wr wr, *bad;
	struct ibv_sge sge;
	uint8_t *slot;
	int r = -1;

	take(c);
	if (__atomic_load_n(&c->dead, __ATOMIC_RELAXED) || put_reclaim(c))
		goto out;
	/* Full: the oldest write holds the slot head is about to reuse. */
	if (c->inflight == PUT_RING) {
		if (reap(c, q->cq))
			goto out;
		c->inflight--;
	}
	slot = c->buf + ((size_t)c->nfetch * MAX_BATCH + c->head) * PAGE;
	memcpy(slot, src, PAGE);
	sge = (struct ibv_sge){ (uintptr_t)slot, PAGE, c->mr->lkey };
	wr = (struct ibv_send_wr){
		.sg_list = &sge, .num_sge = 1, .opcode = IBV_WR_RDMA_WRITE,
		.send_flags = IBV_SEND_SIGNALED,
		.wr.rdma = { c->base + (uint64_t)pg * PAGE, c->rkey },
	};
	if (ibv_post_send(q->id->qp, &wr, &bad)) {
		fail(c, "ibv_post_send failed");
		goto out;
	}
	c->head = (c->head + 1) % PUT_RING;
	c->inflight++;
	c->dirty = 1;
	r = 0;
out:
	drop(c);
	return r;
}

static int rd_flush(void *conn)
{
	struct rd_conn *c = conn;
	int r = 0;

	take(c);
	if (__atomic_load_n(&c->dead, __ATOMIC_RELAXED))
		r = -1;
	while (!r && c->inflight)
		if (!(r = reap(c, c->q[c->nfetch].cq)))
			c->inflight--;
	if (!r && c->dirty) {
		struct qp *q = &c->q[c->nfetch];
		struct ibv_sge sge = { (uintptr_t)c->buf + ((size_t)c->nfetch * MAX_BATCH + PUT_RING) * PAGE,
				       8, c->mr->lkey };
		struct ibv_send_wr wr = {
			.sg_list = &sge, .num_sge = 1, .opcode = IBV_WR_RDMA_READ,
			.send_flags = IBV_SEND_SIGNALED, .wr.rdma = { c->base, c->rkey },
		}, *bad;

		/* The fence: this read completes only after the writes before it landed. */
		if (ibv_post_send(q->id->qp, &wr, &bad)) {
			fail(c, "ibv_post_send failed");
			r = -1;
		} else if (!(r = reap(c, q->cq))) {
			c->dirty = 0;
		}
	}
	drop(c);
	return r;
}

static int rd_forward(void *conn, uint32_t pg, unsigned off, unsigned len, uint64_t value)
{
	(void)conn, (void)pg, (void)off, (void)len, (void)value;
	return 0;
}

/* Split "HOST:PORT", ":PORT" or "PORT"; host is empty if absent. */
static const char *split(char *host, size_t size, const char *addr)
{
	const char *colon = strrchr(addr, ':');
	size_t n = colon ? colon - addr : 0;

	if (n >= size)
		errx(1, "-rdma: host name too long");
	memcpy(host, addr, n);
	host[n] = 0;
	return colon ? colon + 1 : addr;
}

static const char *refusal(unsigned status, const struct answer *a, unsigned pages)
{
	static char buf[160];

	switch (status) {
	case BAD_MAGIC:
		return "that is not a dSwap RDMA donor";
	case BAD_ABI:
		snprintf(buf, sizeof(buf), "the donor speaks RDMA ABI %u, this client ABI %u",
			 a->abi, RDMA_ABI);
		return buf;
	case BAD_PAGES:
		snprintf(buf, sizeof(buf), "the donor serves %u pages, this client %u",
			 a->pages, pages);
		return buf;
	case BAD_SLOT:
		return "the donor does not take this connection (a duplicate, one too many, or a stale or still-connected earlier client)";
	case BAD_DEVICE:
		return "the donor has no region registered on the device this connection arrived on";
	}
	return "the donor refused the connection";
}

/*
 * Waits for the next CM event, which must be of type; copies the private
 * data it carries (if any) to *ans. A reject says why, or that nobody listens.
 */
static void expect(struct rd_conn *c, enum rdma_cm_event_type type, struct answer *ans,
		   const char *donor, unsigned pages)
{
	struct pollfd pf = { .fd = c->ch->fd, .events = POLLIN };
	struct rdma_cm_event *ev;
	enum rdma_cm_event_type got;
	int r, status;

	do
		r = poll(&pf, 1, SETUP_MS);
	while (r < 0 && errno == EINTR);
	if (r < 0)
		err(1, "poll");
	if (!r)
		errx(1, "%s: timed out waiting for %s", donor, rdma_event_str(type));
	if (rdma_get_cm_event(c->ch, &ev))
		err(1, "rdma_get_cm_event");
	got = ev->event;
	status = ev->status;
	memset(ans, 0, sizeof(*ans));
	if ((got == RDMA_CM_EVENT_ESTABLISHED || got == RDMA_CM_EVENT_REJECTED) &&
	    ev->param.conn.private_data_len >= sizeof(*ans))
		memcpy(ans, ev->param.conn.private_data, sizeof(*ans));
	if (ans->magic != RDMA_MAGIC)
		memset(ans, 0, sizeof(*ans)); /* not ours: not a status either */
	rdma_ack_cm_event(ev);
	if (got == type)
		return;
	if (got == RDMA_CM_EVENT_REJECTED && ans->status)
		errx(1, "%s: %s", donor, refusal(ans->status, ans, pages));
	if (got == RDMA_CM_EVENT_REJECTED)
		errx(1, "%s: connection refused (is a donor listening?)", donor);
	errx(1, "%s: %s (status %d) while waiting for %s", donor, rdma_event_str(got),
	     status, rdma_event_str(type));
}

/* Registration failed with errno set; say how to fix a locked-memory limit. */
static void reg_err(const char *what, size_t bytes)
{
	if (errno == ENOMEM)
		errx(1, "%s: cannot lock %zu bytes; raise the locked-memory limit "
			"(ulimit -l, in KiB, needs at least %zu)", what, bytes, (bytes + 1023) / 1024);
	err(1, "%s", what);
}

static void rd_free(struct rd_conn *c)
{
	for (unsigned i = 0; i <= c->nfetch; i++) {
		struct qp *q = &c->q[i];

		if (q->id && q->id->qp)
			rdma_disconnect(q->id);
	}
	for (unsigned i = 0; i <= c->nfetch; i++) {
		struct qp *q = &c->q[i];

		if (q->id && q->id->qp)
			rdma_destroy_qp(q->id);
		if (q->cq)
			ibv_destroy_cq(q->cq);
		if (q->id)
			rdma_destroy_id(q->id);
	}
	if (c->mr)
		ibv_dereg_mr(c->mr);
	if (c->pd)
		ibv_dealloc_pd(c->pd);
	if (c->ch)
		rdma_destroy_event_channel(c->ch);
	if (c->buf)
		munmap(c->buf, c->buf_len);
	free(c);
}

static void *rd_open(const char *donor, unsigned pages)
{
	char host[256];
	const char *port = split(host, sizeof(host), donor);
	struct rdma_addrinfo hints = { .ai_port_space = RDMA_PS_TCP }, *ai;
	struct rd_conn *c = aligned_alloc(alignof(struct rd_conn), sizeof(*c));
	unsigned nconn = fetch_slots + 1;

	if (!c)
		err(1, "aligned_alloc");
	memset(c, 0, sizeof(*c));
	if (!*host)
		errx(1, "-rdma needs HOST:PORT");
	if (rdma_getaddrinfo(host, port, &hints, &ai))
		err(1, "%s", donor);
	c->nfetch = fetch_slots;
	c->ch = rdma_create_event_channel();
	if (!c->ch)
		err(1, "rdma_create_event_channel");

	for (unsigned i = 0; i < nconn; i++) {
		struct qp *q = &c->q[i];
		unsigned depth = i == c->nfetch ? PUT_RING : MAX_BATCH;
		struct hello hello = { RDMA_MAGIC, RDMA_ABI, pages, i, nconn };
		struct rdma_conn_param param = {
			.private_data = &hello, .private_data_len = sizeof(hello),
			.initiator_depth = 1, .responder_resources = 1,
			.retry_count = 7, .rnr_retry_count = 7,
		};
		struct ibv_qp_init_attr attr = {
			.qp_type = IBV_QPT_RC,
			.cap = { .max_send_wr = depth, .max_recv_wr = 1,
				 .max_send_sge = 1, .max_recv_sge = 1 },
		};
		struct answer ans;
		struct ibv_device_attr dev;

		if (rdma_create_id(c->ch, &q->id, NULL, RDMA_PS_TCP))
			err(1, "rdma_create_id");
		if (rdma_resolve_addr(q->id, NULL, ai->ai_dst_addr, SETUP_MS))
			err(1, "rdma_resolve_addr %s", donor);
		expect(c, RDMA_CM_EVENT_ADDR_RESOLVED, &ans, donor, pages);
		if (!c->pd) {
			/* Landing pages for every slot, the put ring, a page of scratch. */
			c->buf_len = ((size_t)c->nfetch * MAX_BATCH + PUT_RING + 1) * PAGE;
			c->buf = mmap(NULL, c->buf_len, PROT_READ | PROT_WRITE,
				      MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
			if (c->buf == MAP_FAILED) {
				c->buf = NULL;
				err(1, "mmap");
			}
			/* A fork must not copy-on-write pages the HCA writes into. */
			if (madvise(c->buf, c->buf_len, MADV_DONTFORK))
				err(1, "madvise");
			c->pd = ibv_alloc_pd(q->id->verbs);
			c->mr = c->pd ? ibv_reg_mr(c->pd, c->buf, c->buf_len, IBV_ACCESS_LOCAL_WRITE) : NULL;
			if (!c->mr)
				reg_err("register the landing pages", c->buf_len);
		} else if (q->id->verbs != c->pd->context) {
			errx(1, "%s: connections left through different devices", donor);
		}
		if (rdma_resolve_route(q->id, SETUP_MS))
			err(1, "rdma_resolve_route %s", donor);
		expect(c, RDMA_CM_EVENT_ROUTE_RESOLVED, &ans, donor, pages);
		/* Reads in flight: as many as a batch can chain, or what the HCA allows. */
		if (ibv_query_device(q->id->verbs, &dev))
			err(1, "ibv_query_device");
		if (i != c->nfetch) {
			param.initiator_depth = dev.max_qp_init_rd_atom < MAX_BATCH ?
						dev.max_qp_init_rd_atom : MAX_BATCH;
			if (!param.initiator_depth)
				param.initiator_depth = 1;
		}
		q->cq = ibv_create_cq(q->id->verbs, depth, NULL, NULL, 0);
		if (!q->cq)
			err(1, "ibv_create_cq");
		attr.send_cq = attr.recv_cq = q->cq;
		if (rdma_create_qp(q->id, c->pd, &attr))
			err(1, "rdma_create_qp");
		if (attr.cap.max_send_wr < depth || attr.cap.max_send_sge < 1)
			errx(1, "%s: the device grants a send queue of %u (%u sge), need %u",
			     donor, attr.cap.max_send_wr, attr.cap.max_send_sge, depth);
		if (rdma_connect(q->id, &param))
			err(1, "rdma_connect %s", donor);
		expect(c, RDMA_CM_EVENT_ESTABLISHED, &ans, donor, pages);
		if (ans.magic != RDMA_MAGIC)
			errx(1, "%s: that is not a dSwap RDMA donor (no or foreign private data)", donor);
		if (ans.abi != RDMA_ABI)
			errx(1, "%s: %s", donor, refusal(BAD_ABI, &ans, pages));
		if (ans.status != OK)
			errx(1, "%s: %s", donor, refusal(ans.status, &ans, pages));
		c->base = ans.base;
		c->rkey = ans.rkey;
	}
	rdma_freeaddrinfo(ai);
	return c;
}

static void rd_close(void *conn)
{
	struct rd_conn *c = conn;

	rd_flush(c); /* puts may be in flight; a lost donor is gone anyway */
	rd_free(c);
}

/* The donor's region, registered on one device. */
struct dev {
	struct ibv_context *verbs;
	struct ibv_pd *pd;
	struct ibv_cq *cq;
	struct ibv_mr *mr;
	unsigned rd_atom; /* reads the device answers at once per QP */
};

struct donor {
	struct dev *dev;
	unsigned ndev;
	uint8_t *mem;
	unsigned pages, conns, open; /* open: accepted, not gone */
	uint32_t seen; /* slots already connected */
	int any;
};

static void reject(struct rdma_cm_event *ev, unsigned status, unsigned pages)
{
	struct answer ans = { .magic = RDMA_MAGIC, .status = status, .abi = RDMA_ABI, .pages = pages };

	rdma_reject(ev->id, &ans, sizeof(ans));
}

/* Registers d->mem on verbs and appends it to d->dev. -1, errno set, on failure. */
static int dev_add(struct donor *d, struct ibv_context *verbs)
{
	struct dev *v = &d->dev[d->ndev];
	struct ibv_device_attr attr;
	int e;

	*v = (struct dev){ .verbs = verbs };
	if (ibv_query_device(verbs, &attr))
		return -1;
	v->rd_atom = attr.max_qp_rd_atom;
	if ((v->pd = ibv_alloc_pd(verbs)) &&
	    (v->cq = ibv_create_cq(verbs, 1, NULL, NULL, 0)) &&
	    (v->mr = ibv_reg_mr(v->pd, d->mem, (size_t)d->pages * PAGE,
				IBV_ACCESS_LOCAL_WRITE | IBV_ACCESS_REMOTE_READ |
				IBV_ACCESS_REMOTE_WRITE))) {
		d->ndev++;
		return 0;
	}
	e = errno;
	if (v->cq)
		ibv_destroy_cq(v->cq);
	if (v->pd)
		ibv_dealloc_pd(v->pd);
	errno = e;
	return -1;
}

/* Accepts the connection in ev, or rejects it. Returns whether it accepted. */
static int accept_one(struct donor *d, struct rdma_cm_event *ev)
{
	const struct hello *h = ev->param.conn.private_data;
	struct dev *v = NULL;
	struct answer ans = { .magic = RDMA_MAGIC, .abi = RDMA_ABI, .pages = d->pages };
	struct rdma_conn_param param = { .private_data = &ans, .private_data_len = sizeof(ans) };
	struct ibv_qp_init_attr attr = {
		.qp_type = IBV_QPT_RC,
		.cap = { .max_send_wr = 1, .max_recv_wr = 1, .max_send_sge = 1, .max_recv_sge = 1 },
	};

	if (ev->param.conn.private_data_len < sizeof(*h) || h->magic != RDMA_MAGIC)
		return reject(ev, BAD_MAGIC, d->pages), 0;
	if (h->abi != RDMA_ABI)
		return reject(ev, BAD_ABI, d->pages), 0;
	if (h->pages != d->pages)
		return reject(ev, BAD_PAGES, d->pages), 0;
	if (!h->conns || h->conns > FETCH_SLOTS_MAX + 1 || h->slot >= h->conns ||
	    (d->conns && h->conns != d->conns) || d->seen & 1u << h->slot)
		return reject(ev, BAD_SLOT, d->pages), 0;
	for (unsigned i = 0; i < d->ndev; i++)
		if (d->dev[i].verbs == ev->id->verbs)
			v = &d->dev[i];
	if (!v)
		return reject(ev, BAD_DEVICE, d->pages), 0;
	attr.send_cq = attr.recv_cq = v->cq;
	if (rdma_create_qp(ev->id, v->pd, &attr))
		err(1, "rdma_create_qp");
	ans.rkey = v->mr->rkey;
	ans.base = (uintptr_t)d->mem;
	/* The client reads; it needs as many reads in flight as it asked for. */
	param.responder_resources = ev->param.conn.initiator_depth < v->rd_atom ?
				    ev->param.conn.initiator_depth : v->rd_atom;
	if (rdma_accept(ev->id, &param))
		err(1, "rdma_accept");
	d->conns = h->conns;
	d->seen |= 1u << h->slot;
	d->open++;
	d->any = 1;
	return 1;
}

/* Pages are filled as the other donors fill theirs, for -verify. */
static int rd_serve(const char *listen_on, unsigned pages, unsigned timeout_s)
{
	char host[256];
	const char *port = split(host, sizeof(host), listen_on);
	struct rdma_addrinfo hints = { .ai_flags = RAI_PASSIVE, .ai_port_space = RDMA_PS_TCP }, *ai;
	struct rdma_event_channel *ch = rdma_create_event_channel();
	struct donor d = { .pages = pages };
	struct ibv_context **devs = NULL;
	struct rdma_cm_id *lid;
	struct pollfd pf;
	struct rusage ru;
	uint64_t start = now_ns();
	size_t len = (size_t)pages * PAGE;
	int n = 0, e = 0, removed = 0;

	if (!ch)
		err(1, "rdma_create_event_channel");
	if (rdma_getaddrinfo(*host ? host : NULL, port, &hints, &ai))
		err(1, "%s", listen_on);
	if (rdma_create_id(ch, &lid, NULL, RDMA_PS_TCP) || rdma_bind_addr(lid, ai->ai_src_addr))
		err(1, "bind %s", listen_on);
	rdma_freeaddrinfo(ai);
	d.mem = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (d.mem == MAP_FAILED)
		err(1, "mmap");
	for (uint64_t pg = 0; pg < pages; pg++)
		fill(d.mem + pg * PAGE, pg, 0);

	/*
	 * Register before listening, so pinning a large region cannot stall the first
	 * connection past the client's timeout. A bound address names its device;
	 * a wildcard may be reached through any, so register on each of them (each
	 * registration counts against the locked-memory limit).
	 */
	if (lid->verbs)
		n = 1;
	else if (!(devs = rdma_get_devices(&n)))
		err(1, "rdma_get_devices");
	d.dev = calloc(n ? n : 1, sizeof(*d.dev));
	if (!d.dev)
		err(1, "calloc");
	for (int i = 0; i < n; i++)
		if (dev_add(&d, lid->verbs ? lid->verbs : devs[i]))
			e = errno;
	if (!d.ndev) {
		errno = e ? e : ENODEV;
		reg_err("register the donor's memory", len);
	}
	if (rdma_listen(lid, FETCH_SLOTS_MAX + 1))
		err(1, "listen on %s", listen_on);
	printf("donor: %u pages, listening on %s, %.2f s to start\n", pages, listen_on,
	       (now_ns() - start) / 1e9);
	fflush(stdout);

	pf = (struct pollfd){ .fd = ch->fd, .events = POLLIN };
	for (;;) {
		struct rdma_cm_event *ev;
		enum rdma_cm_event_type type;
		struct rdma_cm_id *id;
		int r, ours;

		/* The device is gone and so is every connection on it, or all are done. */
		if ((removed || d.any) && !d.open)
			break;
		/* Only the first connection is timed; after that, wait for the end. */
		do
			r = poll(&pf, 1, d.any ? -1 : (int)(timeout_s * 1000));
		while (r < 0 && errno == EINTR);
		if (r < 0)
			err(1, "poll");
		if (!r)
			errx(1, "no client connected in %u s", timeout_s);
		if (rdma_get_cm_event(ch, &ev))
			err(1, "rdma_get_cm_event");
		type = ev->event;
		id = ev->id;
		ours = 0;
		if (type == RDMA_CM_EVENT_CONNECT_REQUEST) {
			if (removed) /* its device is going: no QP can be made on it */
				reject(ev, BAD_DEVICE, d.pages);
			else
				ours = accept_one(&d, ev);
		}
		rdma_ack_cm_event(ev);
		if (type == RDMA_CM_EVENT_DEVICE_REMOVAL) {
			if (!removed)
				warnx("the RDMA device was removed: releasing everything and exiting");
			removed = 1;
		}
		if (id == lid) {
			/*
			 * Only a removal may reach the listening id (a connection's events
			 * come on its own id). It must be destroyed now, or the kernel waits
			 * for it before it can finish removing the device.
			 */
			if (type != RDMA_CM_EVENT_DEVICE_REMOVAL)
				errx(1, "unexpected %s on the listening id", rdma_event_str(type));
			rdma_destroy_id(lid);
			lid = NULL;
			continue;
		}
		if (type == RDMA_CM_EVENT_ESTABLISHED || (type == RDMA_CM_EVENT_CONNECT_REQUEST && ours))
			continue;
		/* A reject, a disconnect or any failure: the connection is over. */
		if (type != RDMA_CM_EVENT_CONNECT_REQUEST)
			d.open--;
		if (id->qp)
			rdma_destroy_qp(id);
		rdma_destroy_id(id);
	}
	for (unsigned i = 0; i < d.ndev; i++) {
		ibv_dereg_mr(d.dev[i].mr);
		ibv_destroy_cq(d.dev[i].cq);
		ibv_dealloc_pd(d.dev[i].pd);
	}
	free(d.dev);
	if (devs)
		rdma_free_devices(devs);
	if (lid)
		rdma_destroy_id(lid);
	rdma_destroy_event_channel(ch);
	if (removed) {
		warnx("donor: exiting: the RDMA device was removed");
		return 1;
	}
	getrusage(RUSAGE_SELF, &ru);
	printf("donor: clean shutdown, %.2f s CPU in %.2f s\n",
	       ru.ru_utime.tv_sec + ru.ru_utime.tv_usec / 1e6 +
	       ru.ru_stime.tv_sec + ru.ru_stime.tv_usec / 1e6,
	       (now_ns() - start) / 1e9);
	return 0;
}

const struct transport rdma = {
	.name = "rdma",
	.open = rd_open,
	.close = rd_close,
	.fetch = rd_fetch,
	.put = rd_put,
	.flush = rd_flush,
	.forward = rd_forward,
	.serve = rd_serve,
};
