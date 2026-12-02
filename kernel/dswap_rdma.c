// SPDX-License-Identifier: GPL-2.0
/*
 * RDMA transport. Connects to the donor of userspace/rdma.c (uswap -donor
 * -rdma) and swaps with one-sided verbs: an RDMA READ for swap-in, an RDMA
 * WRITE for swap-out. The donor's CPU takes no part after the handshake.
 *
 * There is one reliable connection, with its own QP and CQ, per blk-mq
 * hardware queue, and queue_rq posts on it directly. A request is one work
 * request with one scatter/gather entry per page, because the donor's pages
 * for a request are contiguous. The client needs no memory region: the pages
 * are mapped for the request and addressed with the PD's local DMA lkey.
 *
 * A completed RC WRITE is not promised visible to a READ on another QP, and
 * a page written through one queue may be read back through another. So each
 * WRITE is chained to a small signaled READ on the same QP, which completes
 * only after the WRITE has landed, and the request ends on that READ. Both
 * are signaled: the WRITE's completion, which comes first on the same QP and
 * CQ, only matters if the READ could not be posted (see rd_write_done).
 * (userspace/rdma.c fences its flush the same way.)
 *
 * Nothing on the data path allocates: queue_rq and the completion handlers
 * use only the request's pdu. The verbs objects are made at load and live
 * until unload, and a connection is never rebuilt under I/O; the one
 * exception is a removed RDMA device, whose objects rd_remove() destroys
 * while the block device stays up and fails everything. Two things may
 * allocate:
 *  - The IOMMU: with amd_iommu=on, ib_dma_map_page() may allocate IOVA space
 *    in queue_rq. It does so atomically and may fail, and the request is then
 *    retried later.
 *  - The kill work item and rd_remove(), which call ib_modify_qp(),
 *    rdma_disconnect() (ib_send_cm_dreq() builds a MAD) and the destroys: a
 *    provider may allocate with GFP_KERNEL there. WQ_MEM_RECLAIM only gives
 *    the work a thread to run on, not allocations that cannot wait for
 *    memory. These run under memalloc_noreclaim_save(), as the TCP thread
 *    does: they never enter reclaim (which could want swap I/O to this very
 *    device, the requests they exist to flush), and may use the reserves,
 *    which this path is the way to give back. NOIO would not do: an order-0
 *    GFP_NOIO allocation does not fail, it retries and may start the OOM
 *    killer. With noreclaim an allocation can fail; a failed kill is logged
 *    and blk-mq's next timeout runs it again.
 *
 * The donor is lost on an error completion, on a CM event after connecting
 * (the donor disconnected, or its device went away), or when blk-mq times a
 * request out. Each marks the device dead, so new requests fail at once, and
 * moves every QP to the error state, which flushes the requests in flight
 * with error completions. The move is made directly with ib_modify_qp(), not
 * left to a side effect of rdma_disconnect(), and its result is logged. It
 * is repeated on every blk-mq timeout, so a first attempt that failed is
 * retried. This is the same as the TCP transport's loss.
 *
 * If the device is removed (rmmod of the provider, "rdma link delete") the
 * connections are torn down in the CM handler: see rd_remove().
 */
#include <linux/err.h>
#include <linux/in.h>
#include <linux/inet.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sched/mm.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <rdma/ib_verbs.h>
#include <rdma/rdma_cm.h>

#include "dswap.h"

/*
 * Wire format of the rdma_cm private data: must match struct hello and struct
 * answer in userspace/rdma.c (which are the same layout under their short
 * names). Both are host-endian; the two ends are assumed to share a byte
 * order.
 */
#define RDMA_ABI	1
#define RDMA_MAGIC	0x64535750u	/* "dSWP" */

struct dswap_rdma_hello {
	u32 magic, abi, pages, slot, conns;
};

enum {
	DSWAP_RDMA_OK, DSWAP_RDMA_BAD_MAGIC, DSWAP_RDMA_BAD_ABI,
	DSWAP_RDMA_BAD_PAGES, DSWAP_RDMA_BAD_SLOT, DSWAP_RDMA_BAD_DEVICE
};

struct dswap_rdma_answer {
	u32 magic, status, abi, rkey, pages;
	u64 base;
};

/* Each step of connecting must finish within this. */
#define SETUP_MS	5000
/* The fence reads this many bytes of the donor's first page. */
#define FENCE_LEN	8
/*
 * The buffer it lands in owns its cachelines: nothing else shares them, so a
 * non-coherent DMA write cannot corrupt a neighbour. kzalloc() of a power of
 * two this size returns an aligned object.
 */
#define FENCE_BUF	max_t(size_t, L1_CACHE_BYTES, ARCH_DMA_MINALIGN)

enum { RD_DEAD };

struct rd_conn;

struct rd_queue {
	struct rd_conn *c;
	struct rdma_cm_id *id;	/* NULL once someone owns its destruction */
	struct ib_cq *cq;
	bool err_ok;		/* its QP was moved to the error state */
	/*
	 * Connecting: the CM handler reports each step here, and cm_err, ans
	 * and has_ans are read only after cm_done is completed (a step that
	 * timed out is abandoned, and its late event is not looked at).
	 */
	struct completion cm_done;
	int cm_err;
	struct dswap_rdma_answer ans;
	bool has_ans;
	/* Set by the handler on ESTABLISHED: a CM event now means loss. */
	bool live;
	/* Scratch the fence READ lands in; its contents are never used. */
	void *fence;
	u64 fence_dma;
	bool fence_mapped;
};

struct rd_conn {
	struct dswap_dev *owner;
	struct sockaddr_in dst;
	struct ib_device *dev;
	struct ib_pd *pd;
	unsigned int nr, batch, depth;
	u32 rkey;
	u64 base;
	unsigned long flags;
	/* Moves the QPs to the error state, out of softirq. */
	struct workqueue_struct *wq;
	struct work_struct kill;
	unsigned int kills;	/* attempts, for the log */
	spinlock_t lock;	/* closing against queueing kill */
	bool closing;
	/*
	 * mu guards the verbs objects below against being taken away: the
	 * kill work, a device removal and close each hold it to use or
	 * destroy a QP, CQ, PD or id. It is never held while waiting for a CM
	 * handler (rdma_destroy_id), and is taken by nothing in the data path.
	 */
	struct mutex mu;
	bool ready;		/* open is done: removal may tear down */
	bool torn;		/* QPs, CQs, PD and fences are gone */
	struct rd_queue *q;
};

/* Everything a request needs, in its pdu. */
struct rd_cmd {
	struct ib_cqe cqe;	/* the request's last work request */
	struct ib_cqe wcqe;	/* a WRITE */
	struct ib_rdma_wr data;	/* the READ or WRITE of the pages */
	struct ib_rdma_wr fence;	/* the READ behind a WRITE */
	struct ib_sge sge[DSWAP_BATCH];
	struct ib_sge fence_sge;
	struct rd_queue *q;
	unsigned int nr;	/* pages mapped, 0 once unmapped */
	/* Who ends a WRITE whose fence was never posted: see rd_write_done() */
	atomic_t wstate;
	blk_status_t status;
};

enum { RD_WNONE, RD_NOFENCE, RD_WFLUSHED };

/*
 * Marks the device dead. True for the first loss only, which also gives the
 * only "donor lost" message. Callable from any context, even softirq.
 */
static bool rd_mark_dead(struct rd_conn *c, const char *why)
{
	if (test_and_set_bit(RD_DEAD, &c->flags))
		return false;
	pr_err("dswap: donor lost (%s), failing I/O\n", why);
	dswap_dead(c->owner);
	return true;
}

/* Queue the kill; a kill already queued is the same one. Any context. */
static void rd_queue_kill(struct rd_conn *c)
{
	unsigned long flags;

	spin_lock_irqsave(&c->lock, flags);
	if (!c->closing)
		queue_work(c->wq, &c->kill);
	spin_unlock_irqrestore(&c->lock, flags);
}

/* The first loss kills. Callable from any context, even softirq. */
static void rd_fail(struct rd_conn *c, const char *why)
{
	if (rd_mark_dead(c, why))
		rd_queue_kill(c);
}

/*
 * mu held. Every live QP to the error state, which flushes its requests. A
 * queue that is not live yet is still being built by rd_connect() without mu,
 * and has no requests: it is left alone.
 */
static void rd_qps_err(struct rd_conn *c)
{
	struct ib_qp_attr attr = { .qp_state = IB_QPS_ERR };
	unsigned int i;

	for (i = 0; i < c->nr; i++) {
		struct rd_queue *q = &c->q[i];
		int r;

		if (!READ_ONCE(q->live) || !q->id || !q->id->qp)
			continue;
		r = ib_modify_qp(q->id->qp, &attr, IB_QP_STATE);
		q->err_ok = !r;
		if (r)
			pr_err("dswap: queue %u: QP to the error state failed (%d)\n",
			       i, r);
	}
}

static void rd_kill(struct work_struct *work)
{
	struct rd_conn *c = container_of(work, struct rd_conn, kill);
	unsigned int noreclaim = memalloc_noreclaim_save();
	unsigned int i;

	mutex_lock(&c->mu);
	pr_info("dswap: moving the QPs to the error state (attempt %u)\n",
		++c->kills);
	rd_qps_err(c);
	/*
	 * The CM side: tell the donor. Its result says nothing new (a
	 * disconnect already sent is an error), and a removed device has
	 * nothing to tell it through.
	 */
	for (i = 0; i < c->nr && !c->torn; i++)
		if (READ_ONCE(c->q[i].live) && c->q[i].id)
			rdma_disconnect(c->q[i].id);
	mutex_unlock(&c->mu);
	memalloc_noreclaim_restore(noreclaim);
}

/* A request timed out: fail the device, and run the kill once more. */
static void rd_abort(void *conn)
{
	struct rd_conn *c = conn;

	rd_fail(c, "request timed out");
	rd_queue_kill(c);
}

static void rd_unmap(struct rd_conn *c, struct rd_cmd *cmd,
		     enum dma_data_direction dir)
{
	unsigned int i;

	for (i = 0; i < cmd->nr; i++)
		ib_dma_unmap_page(c->dev, cmd->sge[i].addr, cmd->sge[i].length,
				  dir);
	cmd->nr = 0;
}

/*
 * Unmap and complete. The unmap is here, not in rd_complete(), because a
 * completion may run after the device is gone (blk-mq can defer it to a
 * softirq), and the unmap needs the device.
 */
static void rd_end(struct rd_cmd *cmd, blk_status_t status)
{
	struct request *rq = blk_mq_rq_from_pdu(cmd);

	rd_unmap(cmd->q->c, cmd,
		 rq_data_dir(rq) == WRITE ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
	cmd->status = status;
	/* Not blk_mq_end_request(): this also keeps the timeout out. */
	blk_mq_complete_request(rq);
}

static void rd_done(struct ib_cq *cq, struct ib_wc *wc)
{
	struct rd_queue *q = cq->cq_context;
	struct rd_cmd *cmd = container_of(wc->wr_cqe, struct rd_cmd, cqe);
	blk_status_t st = BLK_STS_OK;

	if (unlikely(wc->status != IB_WC_SUCCESS)) {
		rd_fail(q->c, ib_wc_status_msg(wc->status));
		st = BLK_STS_IOERR;
	}
	rd_end(cmd, st);
}

/*
 * The completion of a WRITE, success or error (it is signaled). It comes
 * first: a QP's send queue completes in order (and flushes in order), and
 * completions are delivered in that order on its CQ, which one softirq polls
 * at a time. The READ behind it ends the request, so when it does this has
 * long run, and the request cannot have been reused under it: this relies on
 * that order.
 *
 * The one exception is a chain of which only the WRITE was posted (the READ's
 * post failed, see rd_submit). Then this is the request's only completion,
 * and it ends it, with an error. rd_submit says so with wstate, and the two
 * agree on who ends it by swapping it, in whichever order they run:
 *   - this first: it swaps in RD_WFLUSHED, sees RD_WNONE, ends nothing;
 *     rd_submit then swaps in RD_NOFENCE, sees RD_WFLUSHED, and ends it.
 *   - rd_submit first: it swaps in RD_NOFENCE; this sees it and ends it.
 * A WR completes once, and nothing else was posted, so nothing arrives
 * for this cmd afterwards, and the tag is free to go.
 * In the normal chain this only records RD_WFLUSHED and, on error, fails.
 */
static void rd_write_done(struct ib_cq *cq, struct ib_wc *wc)
{
	struct rd_queue *q = cq->cq_context;
	struct rd_cmd *cmd = container_of(wc->wr_cqe, struct rd_cmd, wcqe);

	if (unlikely(wc->status != IB_WC_SUCCESS))
		rd_fail(q->c, ib_wc_status_msg(wc->status));
	if (atomic_xchg(&cmd->wstate, RD_WFLUSHED) == RD_NOFENCE)
		rd_end(cmd, BLK_STS_IOERR);
}

static blk_status_t rd_submit(void *conn, unsigned int qi, struct request *rq)
{
	struct rd_conn *c = conn;
	struct rd_queue *q = &c->q[qi];
	struct rd_cmd *cmd = blk_mq_rq_to_pdu(rq);
	bool write = rq_data_dir(rq) == WRITE;
	enum dma_data_direction dir = write ? DMA_TO_DEVICE : DMA_FROM_DEVICE;
	struct ib_rdma_wr *wr = &cmd->data;
	/* A provider that fails without setting bad posted nothing. */
	const struct ib_send_wr *bad = &wr->wr;
	struct req_iterator it;
	struct bio_vec bv;

	/* The core fails a dead device's requests too; this is the backstop. */
	if (unlikely(test_bit(RD_DEAD, &c->flags)))
		return BLK_STS_IOERR;
	cmd->nr = 0;
	rq_for_each_segment(bv, rq, it) {
		u64 addr;

		/* Whole pages only: see blk_queue_virt_boundary in dswap_main.c */
		if (bv.bv_len != DSWAP_PAGE || cmd->nr == c->batch)
			goto ioerr;
		addr = ib_dma_map_page(c->dev, bv.bv_page, bv.bv_offset,
				       DSWAP_PAGE, dir);
		if (ib_dma_mapping_error(c->dev, addr)) {
			rd_unmap(c, cmd, dir);
			return BLK_STS_RESOURCE;
		}
		cmd->sge[cmd->nr++] = (struct ib_sge){
			.addr = addr, .length = DSWAP_PAGE,
			.lkey = c->pd->local_dma_lkey,
		};
	}
	cmd->q = q;
	cmd->status = BLK_STS_OK;
	cmd->cqe.done = rd_done;
	cmd->wcqe.done = rd_write_done;
	atomic_set(&cmd->wstate, RD_WNONE);
	*wr = (struct ib_rdma_wr){
		.wr = { .sg_list = cmd->sge, .num_sge = cmd->nr,
			.opcode = write ? IB_WR_RDMA_WRITE : IB_WR_RDMA_READ },
		.remote_addr = c->base + (u64)(blk_rq_pos(rq) >> 3) * DSWAP_PAGE,
		.rkey = c->rkey,
	};
	if (write) {
		cmd->fence_sge = (struct ib_sge){
			.addr = q->fence_dma, .length = FENCE_LEN,
			.lkey = c->pd->local_dma_lkey,
		};
		cmd->fence.wr = (struct ib_send_wr){
			.wr_cqe = &cmd->cqe, .sg_list = &cmd->fence_sge,
			.num_sge = 1, .opcode = IB_WR_RDMA_READ,
			.send_flags = IB_SEND_SIGNALED,
		};
		cmd->fence.remote_addr = c->base;
		cmd->fence.rkey = c->rkey;
		wr->wr.wr_cqe = &cmd->wcqe;
		wr->wr.send_flags = IB_SEND_SIGNALED;
		wr->wr.next = &cmd->fence.wr;
	} else {
		wr->wr.wr_cqe = &cmd->cqe;
		wr->wr.send_flags = IB_SEND_SIGNALED;
	}

	blk_mq_start_request(rq);
	if (ib_post_send(q->id->qp, &wr->wr, &bad)) {
		/* The QP is in the error state, or the SQ is full: not by design. */
		rd_fail(c, "ib_post_send failed");
		if (bad == &wr->wr) {
			/* The first WR was refused: nothing posted. */
			rd_unmap(c, cmd, dir);
			return BLK_STS_IOERR;
		}
		/*
		 * Anything but the first WR: the WRITE is queued and may be
		 * reading the pages this instant; only its fence is not.
		 * Unmapping or ending the request here would be a DMA from a
		 * page that is no longer ours. The WRITE is signaled, so it
		 * completes (or is flushed, the QP being moved to the error
		 * state) and its completion ends the request: unless that has
		 * already run and saw no mark, in which case the WRITE is long
		 * over, and this ends it.
		 */
		if (atomic_xchg(&cmd->wstate, RD_NOFENCE) == RD_WFLUSHED)
			rd_end(cmd, BLK_STS_IOERR);
	}
	return BLK_STS_OK;
ioerr:
	rd_unmap(c, cmd, dir);
	return BLK_STS_IOERR;
}

static void rd_complete(struct request *rq)
{
	struct rd_cmd *cmd = blk_mq_rq_to_pdu(rq);

	blk_mq_end_request(rq, cmd->status);
}

/* A request still out when the QPs are gone: no completion will come. */
static bool rd_cancel(struct request *rq, void *data)
{
	struct rd_cmd *cmd = blk_mq_rq_to_pdu(rq);

	if (!blk_mq_request_completed(rq))
		rd_end(cmd, BLK_STS_IOERR);
	return true;
}

/*
 * mu held, the device still there. Drain (the QPs having been moved to the
 * error state), then destroy, every QP and CQ, the fences and the PD: nothing
 * of ours is left in the provider. The drain delivers every completion, so
 * each request in flight has ended when it returns. The ids stay.
 */
static void rd_release_hw(struct rd_conn *c)
{
	unsigned int i;

	for (i = 0; i < c->nr; i++) {
		struct rd_queue *q = &c->q[i];

		if (q->id && q->id->qp) {
			/*
			 * Not after a failed move to error: the drain would
			 * WARN on a device in fatal error. What it would have
			 * waited for is ended by rd_cancel.
			 */
			if (q->err_ok)
				ib_drain_qp(q->id->qp);
			rdma_destroy_qp(q->id);
		}
		if (q->cq) {
			ib_free_cq(q->cq);
			q->cq = NULL;
		}
		if (q->fence_mapped) {
			ib_dma_unmap_single(c->dev, q->fence_dma, FENCE_BUF,
					    DMA_FROM_DEVICE);
			q->fence_mapped = false;
		}
		kfree(q->fence);
		q->fence = NULL;
	}
	if (c->pd) {
		ib_dealloc_pd(c->pd);
		c->pd = NULL;
	}
	c->torn = true;
}

/*
 * The device is going away: called from the CM handler of q's id, which the
 * CM destroys when the handler returns non-zero (1 here).
 *
 * The handler runs in the task that is unregistering the device (rmmod of
 * the provider, "rdma link delete"), and that task waits for this return.
 * So it may sleep, and waits only for things that need nothing from the
 * unregistration: the queue to quiesce (queue_rq never sleeps), the CQs to
 * drain (completions come in softirq), mu. It must not rdma_destroy_id() its
 * own id (that waits for this very handler), and must not wait for blk-mq's
 * timeout or for the device's removal itself. Other queues' ids get their own
 * event later and find the resources already gone.
 *
 * Order: dead first, so the core fails new requests; QPs to error; quiesce,
 * so no queue_rq is inside a QP we are about to destroy; drain, so the
 * flushed requests end through their completions; destroy; then cancel what
 * the drain could not end (a request whose completion never comes). Only then
 * resume: what was queued meanwhile reaches queue_rq and fails there.
 *
 * It can race the device's own removal (rmmod dswap_rdma): destroy sets
 * going under the gate before del_gendisk(), so a quiesce that comes after
 * is refused, and one in progress finishes first. The tag set stays until
 * after close, and close waits for this on mu, so the tag set walk is safe.
 */
static int rd_remove(struct rd_queue *q, struct rdma_cm_id *id)
{
	struct rd_conn *c = q->c;

	mutex_lock(&c->mu);
	if (!c->ready) {
		/* open is still running: it fails, and close tears down */
		rd_fail(c, "device removed during setup");
		mutex_unlock(&c->mu);
		return 0;
	}
	if (q->id != id) {
		/* close has this id, and destroys it after we return */
		mutex_unlock(&c->mu);
		return 0;
	}
	if (!c->torn) {
		unsigned int noreclaim = memalloc_noreclaim_save();
		bool quiesced;

		rd_mark_dead(c, "device removed");
		rd_qps_err(c);
		/*
		 * False if the device is being removed itself: its close comes
		 * next, waits for mu, and finds the resources gone.
		 */
		quiesced = dswap_quiesce(c->owner);
		rd_release_hw(c);
		dswap_busy_iter(c->owner, rd_cancel, c);
		if (quiesced)
			dswap_resume(c->owner);
		memalloc_noreclaim_restore(noreclaim);
	}
	q->id = NULL;
	mutex_unlock(&c->mu);
	return 1;
}

static int rd_cm_handler(struct rdma_cm_id *id, struct rdma_cm_event *ev)
{
	struct rd_queue *q = id->context;

	if (READ_ONCE(q->live)) {
		if (ev->event == RDMA_CM_EVENT_DEVICE_REMOVAL)
			return rd_remove(q, id);
		/* The donor disconnected, or the link went. */
		rd_fail(q->c, rdma_event_msg(ev->event));
		return 0;
	}
	switch (ev->event) {
	case RDMA_CM_EVENT_ADDR_RESOLVED:
	case RDMA_CM_EVENT_ROUTE_RESOLVED:
		q->cm_err = 0;
		break;
	case RDMA_CM_EVENT_ESTABLISHED:
	case RDMA_CM_EVENT_REJECTED:
		/* An accept or a reject may say why, or what the donor serves. */
		if (ev->param.conn.private_data_len >= sizeof(q->ans)) {
			memcpy(&q->ans, ev->param.conn.private_data,
			       sizeof(q->ans));
			q->has_ans = true;
		}
		q->cm_err = ev->event == RDMA_CM_EVENT_ESTABLISHED ?
			    0 : -ECONNREFUSED;
		/*
		 * Live from the moment of ESTABLISHED, before the waiter is
		 * woken: a DISCONNECTED right behind it is a loss, not a
		 * setup event.
		 */
		if (!q->cm_err)
			WRITE_ONCE(q->live, true);
		break;
	default:
		q->cm_err = ev->status ? ev->status : -ECONNRESET;
		pr_err("dswap: connecting: %s (status %d)\n",
		       rdma_event_msg(ev->event), ev->status);
	}
	complete(&q->cm_done);
	return 0;
}

/*
 * r is the result of starting a step: wait for the CM to finish it. On
 * -ETIMEDOUT nothing the handler writes may be read.
 */
static int rd_step(struct rd_queue *q, int r)
{
	if (r)
		return r;
	if (!wait_for_completion_timeout(&q->cm_done,
					 msecs_to_jiffies(2 * SETUP_MS)))
		return -ETIMEDOUT;
	return q->cm_err;
}

static const char *rd_refusal(u32 status)
{
	switch (status) {
	case DSWAP_RDMA_BAD_MAGIC:
		return "that is not a dSwap RDMA donor";
	case DSWAP_RDMA_BAD_ABI:
		return "ABI mismatch";
	case DSWAP_RDMA_BAD_PAGES:
		return "page count mismatch";
	case DSWAP_RDMA_BAD_SLOT:
		return "the donor takes no such connection (duplicate, too many, or an old client)";
	case DSWAP_RDMA_BAD_DEVICE:
		return "the donor has no region on this connection's device";
	}
	return "the donor refused the connection";
}

/* The donor's answer, from an accept or a reject, must name our donor. */
static int rd_check(struct rd_conn *c, const struct dswap_rdma_answer *a,
		    u32 pages)
{
	if (a->magic != RDMA_MAGIC) {
		pr_err("dswap: %pI4 is not a dSwap RDMA donor\n",
		       &c->dst.sin_addr);
		return -EPROTO;
	}
	if (a->abi != RDMA_ABI) {
		pr_err("dswap: the donor speaks RDMA ABI %u, this module %u\n",
		       a->abi, RDMA_ABI);
		return -EPROTO;
	}
	if (a->pages != pages) {
		pr_err("dswap: the donor serves %u pages, this module %u\n",
		       a->pages, pages);
		return -EPROTO;
	}
	if (a->status != DSWAP_RDMA_OK) {
		pr_err("dswap: the donor refused: %s\n", rd_refusal(a->status));
		return -ECONNREFUSED;
	}
	return 0;
}

/* Binds c to the device the first connection leaves through. */
static int rd_setup_dev(struct rd_conn *c, struct ib_device *dev,
			struct dswap_params *p)
{
	const struct ib_device_attr *a = &dev->attrs;

	c->batch = min3(p->batch, (unsigned int)a->max_send_sge,
			(unsigned int)a->max_sge_rd);
	/* Per request: a WRITE and its fence. Plus one WR to drain with. */
	if (!c->batch || a->max_qp_wr < 2 * c->depth + 1 ||
	    a->max_cqe < 2 * c->depth + 2) {
		pr_err("dswap: %s cannot take %u requests of %u pages per queue\n",
		       dev_name(&dev->dev), c->depth, p->batch);
		return -EINVAL;
	}
	c->pd = ib_alloc_pd(dev, 0);
	if (IS_ERR(c->pd)) {
		int r = PTR_ERR(c->pd);

		c->pd = NULL;
		return r;
	}
	c->dev = dev;
	return 0;
}

static int rd_connect(struct rd_conn *c, unsigned int i, struct dswap_params *p)
{
	struct rd_queue *q = &c->q[i];
	struct dswap_rdma_hello hello = { RDMA_MAGIC, RDMA_ABI, p->pages, i,
					  c->nr };
	/*
	 * retry_count 7 is the most there is, and finite: a dead link fails
	 * a work request after that many transport timeouts. There are no
	 * SENDs, so a receiver is never "not ready", and rnr_retry_count
	 * (where 7 would mean retry for ever) is 0.
	 */
	struct rdma_conn_param param = {
		.private_data = &hello, .private_data_len = sizeof(hello),
		.responder_resources = 1, .retry_count = 7,
		.rnr_retry_count = 0,
	};
	struct ib_qp_init_attr attr = {
		.qp_type = IB_QPT_RC, .sq_sig_type = IB_SIGNAL_REQ_WR,
		.cap = { .max_send_wr = 2 * c->depth + 1, .max_recv_wr = 1,
			 .max_recv_sge = 1 },
	};
	int r;

	q->c = c;
	init_completion(&q->cm_done);
	q->id = rdma_create_id(&init_net, rd_cm_handler, q, RDMA_PS_TCP,
			       IB_QPT_RC);
	if (IS_ERR(q->id)) {
		r = PTR_ERR(q->id);
		q->id = NULL;
		return r;
	}
	r = rd_step(q, rdma_resolve_addr(q->id, NULL,
					 (struct sockaddr *)&c->dst, SETUP_MS));
	if (r)
		return r;
	if (!c->dev) {
		r = rd_setup_dev(c, q->id->device, p);
		if (r)
			return r;
	} else if (q->id->device != c->dev) {
		pr_err("dswap: connections leave through different devices\n");
		return -EINVAL;
	}
	r = rd_step(q, rdma_resolve_route(q->id, SETUP_MS));
	if (r)
		return r;

	/* A WRITE and its fence per request, and a flush completes both. */
	q->cq = ib_alloc_cq(c->dev, q, 2 * c->depth + 2,
			    i % c->dev->num_comp_vectors, IB_POLL_SOFTIRQ);
	if (IS_ERR(q->cq)) {
		r = PTR_ERR(q->cq);
		q->cq = NULL;
		return r;
	}
	attr.send_cq = q->cq;
	attr.recv_cq = q->cq;
	attr.cap.max_send_sge = c->batch;
	r = rdma_create_qp(q->id, c->pd, &attr);
	if (r)
		return r;
	q->fence = kzalloc(FENCE_BUF, GFP_KERNEL);
	if (!q->fence)
		return -ENOMEM;
	q->fence_dma = ib_dma_map_single(c->dev, q->fence, FENCE_BUF,
					 DMA_FROM_DEVICE);
	if (ib_dma_mapping_error(c->dev, q->fence_dma))
		return -ENOMEM;
	q->fence_mapped = true;

	/* The donor reads nothing of ours; we have reads in flight to match. */
	param.initiator_depth = clamp_t(unsigned int,
					c->dev->attrs.max_qp_init_rd_atom, 1,
					DSWAP_BATCH);
	r = rd_step(q, rdma_connect(q->id, &param));
	if (r == -ETIMEDOUT) {
		pr_err("dswap: connecting to %pI4:%u timed out (is a donor listening?)\n",
		       &c->dst.sin_addr, p->port);
		return r;
	}
	if (q->has_ans) {
		int v = rd_check(c, &q->ans, p->pages);

		if (v)
			return v;
	} else if (!r) {
		pr_err("dswap: %pI4 is not a dSwap RDMA donor (no answer)\n",
		       &c->dst.sin_addr);
		return -EPROTO;
	}
	if (r) {
		pr_err("dswap: connecting to %pI4:%u: error %d (is a donor listening?)\n",
		       &c->dst.sin_addr, p->port, r);
		return r;
	}
	c->base = q->ans.base;
	c->rkey = q->ans.rkey;
	return 0;
}

static void rd_close(void *conn)
{
	struct rd_conn *c = conn;
	struct rdma_cm_id *ids[DSWAP_MAX_QUEUES];
	unsigned int i;

	/* From here a CM event or a flush is no news, and no kill is queued. */
	set_bit(RD_DEAD, &c->flags);
	spin_lock_irq(&c->lock);
	c->closing = true;
	spin_unlock_irq(&c->lock);
	/* Before mu: the work takes mu. */
	cancel_work_sync(&c->kill);

	mutex_lock(&c->mu);
	if (!c->torn) {
		for (i = 0; i < c->nr; i++)
			if (c->q[i].id && READ_ONCE(c->q[i].live))
				rdma_disconnect(c->q[i].id);
		rd_qps_err(c);
		rd_release_hw(c);
	}
	/* Claim the ids; a removal that finds its id gone leaves it to us. */
	for (i = 0; i < c->nr; i++) {
		ids[i] = c->q[i].id;
		c->q[i].id = NULL;
	}
	mutex_unlock(&c->mu);
	/* Waits for each CM handler, so not under mu, and last. */
	for (i = 0; i < c->nr; i++)
		if (ids[i])
			rdma_destroy_id(ids[i]);
	destroy_workqueue(c->wq);
	kfree(c->q);
	kfree(c);
}

static void *rd_open(struct dswap_dev *d, struct dswap_params *p)
{
	struct rd_conn *c;
	unsigned int i;
	int r = -ENOMEM;

	BUILD_BUG_ON(sizeof(struct dswap_rdma_hello) != 20);
	BUILD_BUG_ON(sizeof(struct dswap_rdma_answer) != 32);
	BUILD_BUG_ON(offsetof(struct dswap_rdma_answer, base) != 24);

	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return ERR_PTR(-ENOMEM);
	c->owner = d;
	c->nr = p->nr_queues;
	c->depth = p->queue_depth;
	c->dst = (struct sockaddr_in){ .sin_family = AF_INET,
				       .sin_port = htons(p->port) };
	spin_lock_init(&c->lock);
	mutex_init(&c->mu);
	INIT_WORK(&c->kill, rd_kill);
	/* The rescuer lets a kill run when memory is short. */
	c->wq = alloc_workqueue("dswap_rdma", WQ_MEM_RECLAIM, 0);
	c->q = kcalloc(c->nr, sizeof(*c->q), GFP_KERNEL);
	if (!c->wq || !c->q)
		goto err;
	if (!in4_pton(p->donor, -1, (u8 *)&c->dst.sin_addr, -1, NULL)) {
		r = -EINVAL;
		goto err;
	}
	for (i = 0; i < c->nr; i++) {
		r = rd_connect(c, i, p);
		if (r)
			goto err;
	}
	/* A loss while connecting, or a removal, is decided here under mu. */
	mutex_lock(&c->mu);
	if (test_bit(RD_DEAD, &c->flags)) {
		mutex_unlock(&c->mu);
		r = -ECONNRESET;
		goto err;
	}
	c->ready = true;
	mutex_unlock(&c->mu);
	p->batch = c->batch;
	return c;
err:
	if (c->wq && c->q) {
		rd_close(c);
	} else {
		if (c->wq)
			destroy_workqueue(c->wq);
		kfree(c->q);
		kfree(c);
	}
	return ERR_PTR(r);
}

static const struct dswap_tr_ops dswap_rdma_ops = {
	.name = "rdma",
	.owner = THIS_MODULE,
	.open = rd_open,
	.close = rd_close,
	.cmd_size = sizeof(struct rd_cmd),
	.submit = rd_submit,
	.complete = rd_complete,
	.abort = rd_abort,
};

static int __init dswap_rdma_init(void)
{
	return dswap_register_transport(&dswap_rdma_ops);
}

static void __exit dswap_rdma_exit(void)
{
	dswap_unregister_transport(&dswap_rdma_ops);
}

module_init(dswap_rdma_init);
module_exit(dswap_rdma_exit);
MODULE_DESCRIPTION("dswap RDMA transport");
MODULE_LICENSE("GPL");
MODULE_SOFTDEP("pre: dswap");
