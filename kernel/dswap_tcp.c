// SPDX-License-Identifier: GPL-2.0
/*
 * TCP transport. Speaks the protocol of userspace/tcp.c unchanged.
 * Everything here runs in the I/O thread, which has PF_MEMALLOC.
 */
#include <linux/err.h>
#include <linux/in.h>
#include <linux/inet.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/tcp.h>
#include <linux/uio.h>
#include <net/sock.h>

#include "dswap.h"

/* Wire format: must match userspace/tcp.c */
enum { OP_HELLO = 1, OP_GET, OP_PUT };
#define TCP_ABI		1

struct tcp_conn {
	struct socket *sock;
};

/* op | k_or_len << 8 | off << 16 | page << 32, little endian */
static __le64 msg(unsigned int op, unsigned int k, unsigned int off, u32 page)
{
	return cpu_to_le64(op | (u64)k << 8 | (u64)off << 16 | (u64)page << 32);
}

/* Move all of m's iterator. A timeout surfaces as an error. */
static int xfer(struct socket *s, struct msghdr *m, bool send)
{
	while (iov_iter_count(&m->msg_iter)) {
		int r = send ? sock_sendmsg(s, m) :
			       sock_recvmsg(s, m, MSG_WAITALL);

		if (r < 0)
			return r;
		if (!r)
			return -ECONNRESET;
	}
	return 0;
}

static int send_kv(struct tcp_conn *c, struct kvec *kv, unsigned int n,
		   size_t len, int flags)
{
	struct msghdr m = { .msg_flags = flags | MSG_NOSIGNAL };

	iov_iter_kvec(&m.msg_iter, ITER_SOURCE, kv, n, len);
	return xfer(c->sock, &m, true);
}

static void tcp_close(void *conn)
{
	struct tcp_conn *c = conn;

	sk_clear_memalloc(c->sock->sk);
	sock_release(c->sock);
	kfree(c);
}

static void *tcp_open(struct dswap_dev *d, struct dswap_params *p)
{
	struct sockaddr_in a = { .sin_family = AF_INET,
				 .sin_port = htons(p->port) };
	__le64 hello = msg(OP_HELLO, 0, TCP_ABI, p->pages);
	struct kvec kv = { &hello, sizeof(hello) };
	struct kvec rkv;
	struct msghdr m = {};
	struct tcp_conn *c;
	struct sock *sk;
	u8 ok;
	int r;

	if (!in4_pton(p->donor, -1, (u8 *)&a.sin_addr, -1, NULL))
		return ERR_PTR(-EINVAL);
	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return ERR_PTR(-ENOMEM);
	r = sock_create_kern(&init_net, AF_INET, SOCK_STREAM, IPPROTO_TCP,
			     &c->sock);
	if (r) {
		kfree(c);
		return ERR_PTR(r);
	}
	sk = c->sock->sk;
	/* A silent donor or dead link fails a call in about lost_ms. */
	sk->sk_rcvtimeo = msecs_to_jiffies(p->lost_ms);
	sk->sk_sndtimeo = msecs_to_jiffies(p->lost_ms);
	tcp_sock_set_nodelay(sk);
	tcp_sock_set_user_timeout(sk, p->lost_ms);
	/* Swap I/O must not recurse into reclaim; it may use the reserves. */
	sk->sk_allocation = GFP_NOIO;
	sk_set_memalloc(sk);

	r = kernel_connect(c->sock, (struct sockaddr *)&a, sizeof(a), 0);
	if (!r)
		r = send_kv(c, &kv, 1, sizeof(hello), 0);
	if (!r) {
		rkv = (struct kvec){ &ok, 1 };
		iov_iter_kvec(&m.msg_iter, ITER_DEST, &rkv, 1, 1);
		r = xfer(c->sock, &m, false);
	}
	if (!r && ok != 1)
		r = -EPROTO;
	if (r) {
		tcp_close(c);
		return ERR_PTR(r);
	}
	return c;
}

static int tcp_get(void *conn, const u32 *pg, unsigned int k,
		   struct request *rq)
{
	struct tcp_conn *c = conn;
	__le64 hdr = msg(OP_GET, k, 0, 0);
	__le32 list[DSWAP_BATCH];
	struct kvec kv[2] = { { &hdr, sizeof(hdr) }, { list, k * 4 } };
	struct req_iterator it;
	struct bio_vec bv;
	unsigned int i;
	int r;

	for (i = 0; i < k; i++)
		list[i] = cpu_to_le32(pg[i]);
	r = send_kv(c, kv, 2, sizeof(hdr) + k * 4, 0);
	if (r)
		return r;
	/* The reply lands straight in the request's pages. */
	rq_for_each_segment(bv, rq, it) {
		struct msghdr m = {};

		iov_iter_bvec(&m.msg_iter, ITER_DEST, &bv, 1, bv.bv_len);
		r = xfer(c->sock, &m, false);
		if (r)
			return r;
	}
	return 0;
}

static int tcp_put(void *conn, u32 pg, const struct bio_vec *bv)
{
	struct tcp_conn *c = conn;
	__le64 hdr = msg(OP_PUT, 0, 0, pg);
	struct kvec kv = { &hdr, sizeof(hdr) };
	struct msghdr m = { .msg_flags = MSG_NOSIGNAL };
	int r;

	r = send_kv(c, &kv, 1, sizeof(hdr), MSG_MORE);
	if (r)
		return r;
	/* No MSG_SPLICE_PAGES: the page is copied, not shared with TCP. */
	iov_iter_bvec(&m.msg_iter, ITER_SOURCE, bv, 1, bv->bv_len);
	return xfer(c->sock, &m, true);
}

const struct dswap_tr_ops dswap_tcp_ops = {
	.name = "tcp",
	.owner = THIS_MODULE,
	.open = tcp_open,
	.close = tcp_close,
	.get = tcp_get,
	.put = tcp_put,
};
