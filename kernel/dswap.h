/* SPDX-License-Identifier: GPL-2.0 */
#ifndef DSWAP_H
#define DSWAP_H

#include <linux/blk-mq.h>
#include <linux/types.h>

#define DSWAP_PAGE	4096
/* Same as MAX_BATCH in userspace/transport.h */
#define DSWAP_BATCH	16

/*
 * A transport carries pages to and from the donor. Calls are serialised
 * and made from the device's I/O thread; any error kills the device.
 */
struct dswap_tr_ops {
	void *(*open)(const char *donor, u16 port, u32 pages,
		      unsigned int lost_ms);
	void (*close)(void *conn);
	/* Fetch pages pg[0..k) into the segments of rq, in order. */
	int (*get)(void *conn, const u32 *pg, unsigned int k,
		   struct request *rq);
	/* Store one page, no ack. */
	int (*put)(void *conn, u32 pg, const struct bio_vec *bv);
};

extern const struct dswap_tr_ops dswap_tcp_ops;

#endif
