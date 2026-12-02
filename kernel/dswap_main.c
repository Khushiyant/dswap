// SPDX-License-Identifier: GPL-2.0
/*
 * dswap: a block device that Linux swaps to, backed by a donor's memory.
 *
 * A transport with a blocking get and put (TCP) is served in order by one
 * kernel thread, so its stream stays ordered. One with an asynchronous submit
 * (RDMA) is called straight from queue_rq, one connection per hardware queue.
 * Any transport error marks the device dead and fails every request with
 * BLK_STS_IOERR.
 *
 * dswap.ko holds the core and the TCP transport, and needs nothing else. The
 * RDMA transport is dswap_rdma.ko, which registers itself here. With
 * transport=rdma the device is made when that module registers, so a host
 * with no RDMA stack loads dswap.ko for TCP, and insmod (there is no modprobe
 * in the test initramfs) needs no request_module.
 */
#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sched/mm.h>

#include "dswap.h"

static char *transport = "tcp";
static char *donor;
static unsigned int port = 7600;
static unsigned int pages = 16384;
static unsigned int lost_ms = 1000;
static unsigned int queues;
static bool sync;

module_param(transport, charp, 0444);
MODULE_PARM_DESC(transport, "tcp (default) or rdma");
module_param(donor, charp, 0444);
MODULE_PARM_DESC(donor, "donor IPv4 address");
module_param(port, uint, 0444);
MODULE_PARM_DESC(port, "donor TCP port, or rdma_cm port");
module_param(pages, uint, 0444);
MODULE_PARM_DESC(pages, "pages the donor serves");
module_param(lost_ms, uint, 0444);
MODULE_PARM_DESC(lost_ms, "a silent donor is lost after this many ms: per call for tcp; "
		 "for rdma per request, counted from blk_mq_start_request, so time queued behind other I/O counts");
module_param(queues, uint, 0444);
MODULE_PARM_DESC(queues, "hardware queues for an async transport, 0: one per CPU");
module_param(sync, bool, 0444);
MODULE_PARM_DESC(sync, "swap in synchronously: no swap cache, no I/O scheduler; rdma only");

/* Requests in flight per hardware queue of an async transport. */
#define DSWAP_QUEUE_DEPTH	64

struct dswap_cmd {
	struct list_head node;
};

struct dswap_dev {
	const struct dswap_tr_ops *ops;
	void *conn;
	unsigned int batch;
	struct blk_mq_tag_set set;
	struct gendisk *disk;
	struct task_struct *thr;
	spinlock_t lock;	/* todo, dead */
	struct list_head todo;
	wait_queue_head_t wq;
	bool dead;
	/*
	 * gate is held from dswap_quiesce() to dswap_resume(), and by destroy
	 * to set going: so a transport's quiesce..resume span is never cut by
	 * del_gendisk(), which would free the hardware queues under it.
	 */
	struct mutex gate;
	bool going;
};

static struct dswap_dev dev;

/* Serialises the registry and the device's creation and removal. */
static DEFINE_MUTEX(dswap_mu);
#define DSWAP_MAX_TR	4
static const struct dswap_tr_ops *registry[DSWAP_MAX_TR];

void dswap_dead(struct dswap_dev *d)
{
	unsigned long flags;

	spin_lock_irqsave(&d->lock, flags);
	d->dead = true;
	spin_unlock_irqrestore(&d->lock, flags);
}
EXPORT_SYMBOL_GPL(dswap_dead);

bool dswap_quiesce(struct dswap_dev *d)
{
	mutex_lock(&d->gate);
	if (d->going) {
		mutex_unlock(&d->gate);
		return false;
	}
	blk_mq_quiesce_queue(d->disk->queue);
	return true;
}
EXPORT_SYMBOL_GPL(dswap_quiesce);

void dswap_resume(struct dswap_dev *d)
{
	blk_mq_unquiesce_queue(d->disk->queue);
	mutex_unlock(&d->gate);
}
EXPORT_SYMBOL_GPL(dswap_resume);

void dswap_busy_iter(struct dswap_dev *d, busy_tag_iter_fn *fn, void *data)
{
	blk_mq_tagset_busy_iter(&d->set, fn, data);
}
EXPORT_SYMBOL_GPL(dswap_busy_iter);

static int dswap_do_rq(struct dswap_dev *d, struct request *rq)
{
	u32 first = blk_rq_pos(rq) >> 3, pg[DSWAP_BATCH];
	unsigned int i, k = blk_rq_bytes(rq) / DSWAP_PAGE;
	struct req_iterator it;
	struct bio_vec bv;
	int r;

	if (!k || k > d->batch || first + k > pages)
		return -EIO;
	if (rq_data_dir(rq) == READ) {
		for (i = 0; i < k; i++)
			pg[i] = first + i;
		return d->ops->get(d->conn, pg, k, rq);
	}
	i = 0;
	rq_for_each_segment(bv, rq, it) {
		/* A segment is a whole page: see blk_queue_virt_boundary below. */
		if (bv.bv_len != DSWAP_PAGE || i == k)
			return -EIO;
		r = d->ops->put(d->conn, first + i++, &bv);
		if (r)
			return r;
	}
	return 0;
}

static int dswap_thread(void *data)
{
	struct dswap_dev *d = data;
	unsigned int flags = memalloc_noreclaim_save();

	for (;;) {
		struct dswap_cmd *c = NULL;
		struct request *rq;
		blk_status_t st = BLK_STS_OK;

		wait_event_idle(d->wq,
				!list_empty(&d->todo) || kthread_should_stop());
		spin_lock_irq(&d->lock);
		if (!list_empty(&d->todo)) {
			c = list_first_entry(&d->todo, struct dswap_cmd, node);
			list_del(&c->node);
		}
		spin_unlock_irq(&d->lock);
		if (!c)
			break;	/* stopping, and nothing is queued */

		rq = blk_mq_rq_from_pdu(c);
		if (READ_ONCE(d->dead)) {
			st = BLK_STS_IOERR;
		} else {
			int r = dswap_do_rq(d, rq);

			if (r) {
				pr_err("dswap: donor lost (%d), failing I/O\n",
				       r);
				dswap_dead(d);
				st = BLK_STS_IOERR;
			}
		}
		blk_mq_end_request(rq, st);
	}
	memalloc_noreclaim_restore(flags);
	return 0;
}

static blk_status_t dswap_queue_rq(struct blk_mq_hw_ctx *hctx,
				   const struct blk_mq_queue_data *bd)
{
	struct request *rq = bd->rq;
	struct dswap_dev *d = hctx->queue->queuedata;
	struct dswap_cmd *c = blk_mq_rq_to_pdu(rq);
	unsigned long flags;

	if (req_op(rq) != REQ_OP_READ && req_op(rq) != REQ_OP_WRITE)
		return BLK_STS_NOTSUPP;
	if (d->ops->submit) {
		u32 first = blk_rq_pos(rq) >> 3;
		unsigned int k = blk_rq_bytes(rq) / DSWAP_PAGE;

		/*
		 * Once dead the transport may have taken its resources away
		 * (dswap_quiesce), so nothing reaches submit.
		 */
		if (READ_ONCE(d->dead) || !k || k > d->batch ||
		    first + k > pages)
			return BLK_STS_IOERR;
		return d->ops->submit(d->conn, hctx->queue_num, rq);
	}
	blk_mq_start_request(rq);
	spin_lock_irqsave(&d->lock, flags);
	if (d->dead) {
		spin_unlock_irqrestore(&d->lock, flags);
		return BLK_STS_IOERR;
	}
	list_add_tail(&c->node, &d->todo);
	spin_unlock_irqrestore(&d->lock, flags);
	wake_up(&d->wq);
	return BLK_STS_OK;
}

static void dswap_complete_rq(struct request *rq)
{
	struct dswap_dev *d = rq->q->queuedata;

	d->ops->complete(rq);
}

/*
 * A request has been out for lost_ms: the donor is silent. The transport
 * fails the device and flushes what is in flight; the flush completes rq, so
 * the timer is only re-armed. Each expiry calls abort again, so a failed first
 * attempt to flush is retried, not left to a timer that re-arms for ever.
 */
static enum blk_eh_timer_return dswap_timeout(struct request *rq)
{
	struct dswap_dev *d = rq->q->queuedata;

	d->ops->abort(d->conn);
	return BLK_EH_RESET_TIMER;
}

static const struct blk_mq_ops dswap_mq_ops = {
	.queue_rq = dswap_queue_rq,
};

static const struct blk_mq_ops dswap_async_mq_ops = {
	.queue_rq = dswap_queue_rq,
	.complete = dswap_complete_rq,
	.timeout = dswap_timeout,
};

/*
 * An open device (swapon holds one) pins its transport's module: the
 * transport's exit removes the device, and must not run under I/O. For TCP the
 * owner is dswap itself.
 */
static int dswap_open(struct gendisk *disk, blk_mode_t mode)
{
	struct dswap_dev *d = disk->private_data;

	return try_module_get(d->ops->owner) ? 0 : -ENODEV;
}

static void dswap_release(struct gendisk *disk)
{
	struct dswap_dev *d = disk->private_data;

	module_put(d->ops->owner);
}

static const struct block_device_operations dswap_fops = {
	.owner = THIS_MODULE,
	.open = dswap_open,
	.release = dswap_release,
};

/* dswap_mu held. The device is made on ops, which transport= names. */
static int dswap_create(const struct dswap_tr_ops *ops)
{
	struct dswap_dev *d = &dev;
	struct dswap_params p = { .donor = donor, .port = port,
				  .pages = pages, .lost_ms = lost_ms,
				  .nr_queues = 1, .queue_depth = 2 * DSWAP_BATCH,
				  .batch = DSWAP_BATCH };
	struct request_queue *q;
	int r;

	if (sync && !ops->submit) {
		/* the I/O thread would run queue_rq's work, not the faulting task */
		pr_err("dswap: sync=1 needs a transport that submits from queue_rq (rdma), not %s\n",
		       ops->name);
		return -EINVAL;
	}
	d->ops = ops;
	d->dead = false;
	d->going = false;
	mutex_init(&d->gate);
	if (ops->submit) {
		p.nr_queues = queues ?: min_t(unsigned int, num_online_cpus(),
					      DSWAP_MAX_QUEUES);
		p.queue_depth = DSWAP_QUEUE_DEPTH;
	}
	spin_lock_init(&d->lock);
	INIT_LIST_HEAD(&d->todo);
	init_waitqueue_head(&d->wq);

	/*
	 * The queue is made before the transport opens: an async transport
	 * quiesces it when its device goes away, even while open is still
	 * connecting other queues. The limits that depend on what the
	 * transport settles on (the batch) are set after open.
	 */
	d->set.ops = ops->submit ? &dswap_async_mq_ops : &dswap_mq_ops;
	d->set.nr_hw_queues = p.nr_queues;
	d->set.queue_depth = p.queue_depth;
	d->set.numa_node = NUMA_NO_NODE;
	d->set.cmd_size = ops->submit ? ops->cmd_size :
					sizeof(struct dswap_cmd);
	d->set.flags = BLK_MQ_F_SHOULD_MERGE;
	if (sync)
		/*
		 * Without an elevator queue_rq runs in the task that submitted
		 * the bio. This only matters with a single hardware queue: with
		 * several, blk-mq defaults to no elevator anyway.
		 */
		d->set.flags |= BLK_MQ_F_NO_SCHED_BY_DEFAULT;
	r = blk_mq_alloc_tag_set(&d->set);
	if (r)
		goto none;
	d->disk = blk_mq_alloc_disk(&d->set, d);
	if (IS_ERR(d->disk)) {
		r = PTR_ERR(d->disk);
		goto tags;
	}

	d->conn = ops->open(d, &p);
	if (IS_ERR(d->conn)) {
		r = PTR_ERR(d->conn);
		goto disk;
	}
	d->batch = p.batch;

	q = d->disk->queue;
	blk_queue_logical_block_size(q, DSWAP_PAGE);
	blk_queue_physical_block_size(q, DSWAP_PAGE);
	blk_queue_max_hw_sectors(q, d->batch * (DSWAP_PAGE >> 9));
	blk_queue_max_segments(q, d->batch);
	/*
	 * Every bio_vec starts and ends on a page boundary, so a segment
	 * (rq_for_each_segment gives at most one page) is a whole page.
	 */
	blk_queue_virt_boundary(q, DSWAP_PAGE - 1);
	blk_queue_flag_set(QUEUE_FLAG_NONROT, q);
	if (ops->submit)
		blk_queue_rq_timeout(q, msecs_to_jiffies(lost_ms));
	if (sync)
		/*
		 * swapon sees it and sets SWP_SYNCHRONOUS_IO: a swap-in then
		 * skips the swap cache and readahead. The flag is documented
		 * as "completes in submit context"; this device does not: it
		 * completes from the CQ's softirq. That is safe because the
		 * swap-in path with the flag reads with submit_bio_wait(),
		 * which waits for the bio's completion wherever it comes from.
		 */
		blk_queue_flag_set(QUEUE_FLAG_SYNCHRONOUS, q);

	d->disk->fops = &dswap_fops;
	d->disk->flags |= GENHD_FL_NO_PART;
	d->disk->private_data = d;
	snprintf(d->disk->disk_name, DISK_NAME_LEN, "dswap0");
	set_capacity(d->disk, (sector_t)pages * (DSWAP_PAGE >> 9));

	if (!ops->submit) {
		d->thr = kthread_run(dswap_thread, d, "dswap0");
		if (IS_ERR(d->thr)) {
			r = PTR_ERR(d->thr);
			d->thr = NULL;
			goto close;
		}
	}
	r = add_disk(d->disk);
	if (r)
		goto stop;
	pr_info("dswap: /dev/dswap0, %u pages from %s:%u over %s, %u queue%s%s\n",
		pages, donor, port, ops->name, d->set.nr_hw_queues,
		d->set.nr_hw_queues == 1 ? "" : "s", sync ? ", sync" : "");
	return 0;
stop:
	if (d->thr)
		kthread_stop(d->thr);
	d->thr = NULL;
close:
	ops->close(d->conn);
disk:
	put_disk(d->disk);
tags:
	blk_mq_free_tag_set(&d->set);
none:
	d->ops = NULL;
	return r;
}

/* dswap_mu held. */
static void dswap_destroy(void)
{
	struct dswap_dev *d = &dev;

	/*
	 * going first: a transport still tearing down under a removed device
	 * (dswap_quiesce) finishes, and none starts again, before del_gendisk()
	 * takes the queue apart.
	 */
	mutex_lock(&d->gate);
	d->going = true;
	mutex_unlock(&d->gate);
	/*
	 * Waits for requests in flight, which the thread still serves, or the
	 * transport completes (or the timeout fails, if the donor is gone).
	 */
	del_gendisk(d->disk);
	if (d->thr)
		kthread_stop(d->thr);
	d->thr = NULL;
	/*
	 * Close before the disk and tag set go: close waits for a removal
	 * still running in the transport, which walks the tag set.
	 */
	d->ops->close(d->conn);
	put_disk(d->disk);
	blk_mq_free_tag_set(&d->set);
	d->ops = NULL;
}

int dswap_register_transport(const struct dswap_tr_ops *ops)
{
	int i, slot = -1, r = 0;

	mutex_lock(&dswap_mu);
	for (i = 0; i < DSWAP_MAX_TR; i++) {
		if (registry[i] && !strcmp(registry[i]->name, ops->name)) {
			mutex_unlock(&dswap_mu);
			return -EEXIST;
		}
		if (!registry[i] && slot < 0)
			slot = i;
	}
	if (slot < 0) {
		mutex_unlock(&dswap_mu);
		return -ENOSPC;
	}
	if (!dev.ops && !strcmp(ops->name, transport))
		r = dswap_create(ops);
	if (!r)
		registry[slot] = ops;
	mutex_unlock(&dswap_mu);
	return r;
}
EXPORT_SYMBOL_GPL(dswap_register_transport);

void dswap_unregister_transport(const struct dswap_tr_ops *ops)
{
	int i;

	mutex_lock(&dswap_mu);
	if (dev.ops == ops)
		dswap_destroy();
	for (i = 0; i < DSWAP_MAX_TR; i++)
		if (registry[i] == ops)
			registry[i] = NULL;
	mutex_unlock(&dswap_mu);
}
EXPORT_SYMBOL_GPL(dswap_unregister_transport);

static int __init dswap_init(void)
{
	int r;

	if (!donor || !port || port > 65535 || !pages || !lost_ms ||
	    queues > DSWAP_MAX_QUEUES)
		return -EINVAL;
	if (strcmp(transport, "tcp") && strcmp(transport, "rdma")) {
		pr_err("dswap: no transport \"%s\"\n", transport);
		return -EINVAL;
	}
	r = dswap_register_transport(&dswap_tcp_ops);
	if (!r && !dev.ops)
		pr_info("dswap: waiting for the %s transport (insmod dswap_%s)\n",
			transport, transport);
	return r;
}

static void __exit dswap_exit(void)
{
	/* A loaded transport module would hold this one: only tcp is left. */
	dswap_unregister_transport(&dswap_tcp_ops);
}

module_init(dswap_init);
module_exit(dswap_exit);
MODULE_DESCRIPTION("swap to a donor's memory over TCP or RDMA");
MODULE_LICENSE("GPL");
