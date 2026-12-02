/* SPDX-License-Identifier: GPL-2.0 */
#ifndef DSWAP_H
#define DSWAP_H

#include <linux/blk-mq.h>
#include <linux/types.h>

#define DSWAP_PAGE	4096
/* Same as MAX_BATCH in userspace/transport.h */
#define DSWAP_BATCH	16
/* The donor takes FETCH_SLOTS_MAX + 1 = 9 connections, userspace/transport.h */
#define DSWAP_MAX_QUEUES	8

struct dswap_dev;
struct module;

/* What the device asks of a transport. The transport may lower batch. */
struct dswap_params {
	const char *donor;
	u16 port;
	u32 pages;
	unsigned int lost_ms;
	unsigned int nr_queues;		/* connections wanted, async only */
	unsigned int queue_depth;	/* requests in flight per queue */
	unsigned int batch;		/* most pages in one request */
};

/*
 * A transport carries pages to and from the donor. It has one of two paths.
 *
 * Blocking (get and put): calls are serialised and made from the device's
 * I/O thread; any error kills the device.
 *
 * Asynchronous (submit): blk-mq calls submit from queue_rq, in whatever task
 * or softirq it runs, so it must not sleep or allocate. The transport ends a
 * request with blk_mq_complete_request(), which calls complete.
 */
struct dswap_tr_ops {
	const char *name;	/* what transport= names */
	struct module *owner;	/* pinned while the device is open */
	void *(*open)(struct dswap_dev *d, struct dswap_params *p);
	void (*close)(void *conn);

	/* Fetch pages pg[0..k) into the segments of rq, in order. */
	int (*get)(void *conn, const u32 *pg, unsigned int k,
		   struct request *rq);
	/* Store one page, no ack. */
	int (*put)(void *conn, u32 pg, const struct bio_vec *bv);

	/* Bytes of per-request data in the request's pdu. */
	unsigned int cmd_size;
	/*
	 * Start rq (blk_mq_start_request) and send it on queue q. Anything
	 * but BLK_STS_OK, or BLK_STS_RESOURCE to try again later, fails rq.
	 */
	blk_status_t (*submit)(void *conn, unsigned int q, struct request *rq);
	/* Release what submit took and end rq. */
	void (*complete)(struct request *rq);
	/*
	 * A request timed out: fail whatever is in flight, and fail it
	 * again if an earlier attempt did not take. Called on every timeout,
	 * so every re-armed timer retries. May not sleep.
	 */
	void (*abort)(void *conn);
};

extern const struct dswap_tr_ops dswap_tcp_ops;

/*
 * A transport module registers its ops from its init. If transport= names it
 * and there is no device yet, dswap makes the device then, and the error
 * (open failed, say) is the registration's. Unregister, from the exit, removes
 * the device. An open device pins the transport module, so that exit cannot
 * run under I/O.
 */
int dswap_register_transport(const struct dswap_tr_ops *ops);
void dswap_unregister_transport(const struct dswap_tr_ops *ops);

/* The donor is lost: fail all I/O from now on. Callable from any context. */
void dswap_dead(struct dswap_dev *d);

/*
 * For a transport that has to take its resources away under a live device
 * (an RDMA device removed). dswap_quiesce() returns true, with I/O stopped,
 * when no queue_rq is running and none starts until dswap_resume(); requests
 * already queued then reach queue_rq and, the device being dead, fail there.
 * It returns false, and dswap_resume() must then not be called, if the device
 * is already being removed: its queue may be gone, and the removal closes the
 * transport itself. Between the two calls the device's removal waits, so keep
 * the span short. dswap_busy_iter() calls fn on every request started and not
 * yet completed; the tag set outlives ops->close, so it is always safe. These
 * may sleep. The device exists from before open, so open's own events may call
 * them.
 */
bool dswap_quiesce(struct dswap_dev *d);
void dswap_resume(struct dswap_dev *d);
void dswap_busy_iter(struct dswap_dev *d, busy_tag_iter_fn *fn, void *data);

#endif
