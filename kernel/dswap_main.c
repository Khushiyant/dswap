// SPDX-License-Identifier: GPL-2.0
/*
 * dswap: a block device that Linux swaps to, backed by a donor's memory.
 *
 * Requests are queued by blk-mq and served in order by one kernel thread,
 * so the TCP stream stays ordered. Any transport error marks the device
 * dead and fails every request with BLK_STS_IOERR.
 */
#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/sched/mm.h>

#include "dswap.h"

static char *donor;
static unsigned int port = 7600;
static unsigned int pages = 16384;
static unsigned int lost_ms = 1000;

module_param(donor, charp, 0444);
MODULE_PARM_DESC(donor, "donor IPv4 address");
module_param(port, uint, 0444);
MODULE_PARM_DESC(port, "donor TCP port");
module_param(pages, uint, 0444);
MODULE_PARM_DESC(pages, "pages the donor serves");
module_param(lost_ms, uint, 0444);
MODULE_PARM_DESC(lost_ms, "a silent donor is lost after this many ms");

struct dswap_cmd {
	struct list_head node;
};

struct dswap_dev {
	const struct dswap_tr_ops *ops;
	void *conn;
	struct blk_mq_tag_set set;
	struct gendisk *disk;
	struct task_struct *thr;
	spinlock_t lock;
	struct list_head todo;
	wait_queue_head_t wq;
	bool dead;
};

static struct dswap_dev dev;

static int dswap_do_rq(struct dswap_dev *d, struct request *rq)
{
	u32 first = blk_rq_pos(rq) >> 3, pg[DSWAP_BATCH];
	unsigned int i, k = blk_rq_bytes(rq) / DSWAP_PAGE;
	struct req_iterator it;
	struct bio_vec bv;
	int r;

	if (!k || k > DSWAP_BATCH || first + k > pages)
		return -EIO;
	if (rq_data_dir(rq) == READ) {
		for (i = 0; i < k; i++)
			pg[i] = first + i;
		return d->ops->get(d->conn, pg, k, rq);
	}
	i = 0;
	rq_for_each_segment(bv, rq, it) {
		/* The virt boundary makes every segment a whole page. */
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

		wait_event_idle(d->wq, !list_empty(&d->todo) ||
				       kthread_should_stop());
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
				spin_lock_irq(&d->lock);
				d->dead = true;
				spin_unlock_irq(&d->lock);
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

static const struct blk_mq_ops dswap_mq_ops = {
	.queue_rq = dswap_queue_rq,
};

static const struct block_device_operations dswap_fops = {
	.owner = THIS_MODULE,
};

static int __init dswap_init(void)
{
	struct dswap_dev *d = &dev;
	struct request_queue *q;
	int r;

	if (!donor || !port || port > 65535 || !pages || !lost_ms)
		return -EINVAL;
	d->ops = &dswap_tcp_ops;
	spin_lock_init(&d->lock);
	INIT_LIST_HEAD(&d->todo);
	init_waitqueue_head(&d->wq);

	d->conn = d->ops->open(donor, port, pages, lost_ms);
	if (IS_ERR(d->conn))
		return PTR_ERR(d->conn);

	d->set.ops = &dswap_mq_ops;
	d->set.nr_hw_queues = 1;
	d->set.queue_depth = 2 * DSWAP_BATCH;
	d->set.numa_node = NUMA_NO_NODE;
	d->set.cmd_size = sizeof(struct dswap_cmd);
	d->set.flags = BLK_MQ_F_SHOULD_MERGE;
	r = blk_mq_alloc_tag_set(&d->set);
	if (r)
		goto close;
	d->disk = blk_mq_alloc_disk(&d->set, d);
	if (IS_ERR(d->disk)) {
		r = PTR_ERR(d->disk);
		goto tags;
	}
	q = d->disk->queue;
	blk_queue_logical_block_size(q, DSWAP_PAGE);
	blk_queue_physical_block_size(q, DSWAP_PAGE);
	blk_queue_max_hw_sectors(q, DSWAP_BATCH * (DSWAP_PAGE >> 9));
	blk_queue_max_segments(q, DSWAP_BATCH);
	blk_queue_virt_boundary(q, DSWAP_PAGE - 1);
	blk_queue_flag_set(QUEUE_FLAG_NONROT, q);

	d->disk->fops = &dswap_fops;
	d->disk->flags |= GENHD_FL_NO_PART;
	d->disk->private_data = d;
	snprintf(d->disk->disk_name, DISK_NAME_LEN, "dswap0");
	set_capacity(d->disk, (sector_t)pages * (DSWAP_PAGE >> 9));

	d->thr = kthread_run(dswap_thread, d, "dswap0");
	if (IS_ERR(d->thr)) {
		r = PTR_ERR(d->thr);
		goto disk;
	}
	r = add_disk(d->disk);
	if (r)
		goto stop;
	pr_info("dswap: /dev/dswap0, %u pages from %s:%u\n", pages, donor,
		port);
	return 0;
stop:
	kthread_stop(d->thr);
disk:
	put_disk(d->disk);
tags:
	blk_mq_free_tag_set(&d->set);
close:
	d->ops->close(d->conn);
	return r;
}

static void __exit dswap_exit(void)
{
	struct dswap_dev *d = &dev;

	/* Waits for requests in flight, which the thread still serves. */
	del_gendisk(d->disk);
	kthread_stop(d->thr);
	put_disk(d->disk);
	blk_mq_free_tag_set(&d->set);
	d->ops->close(d->conn);
}

module_init(dswap_init);
module_exit(dswap_exit);
MODULE_DESCRIPTION("swap to a donor's memory over TCP");
MODULE_LICENSE("GPL");
