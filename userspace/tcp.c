// SPDX-License-Identifier: Apache-2.0
/*
 * Transport over one TCP connection, for hosts without a fabric.
 *
 * Every message starts with a little-endian word,
 * op | k_or_len << 8 | off << 16 | page << 32:
 *
 *   HELLO  off = ABI, page = pages       -> one byte, 1 if the donor agrees
 *   GET    k, then k u32 page numbers    -> k pages
 *   PUT    page, then 4096 bytes         -> nothing
 *   FWD    page, off, len, then 8 bytes  -> nothing
 *   QUIT   (or EOF)
 *
 * The byte stream orders everything: a GET sees every PUT and FWD sent before
 * it, and forward never declines. One lock covers each outgoing message.
 * GETs pipeline: the donor answers in order, so a GET takes a ticket when it
 * is sent, and reads its reply once every earlier one has been read. Several
 * threads then have a GET in flight at once, each landing in its own slot.
 *
 * Puts are buffered, up to MAX_BATCH messages per system call. The buffer goes
 * out ahead of any other message and on flush, so the stream keeps call order.
 * A put still buffered when the link fails is lost with it.
 *
 * A client that gets an error, or no answer in lost_ms, reports the donor
 * lost; the donor exits on any error.
 *
 * libuswap.so links this file and interposes send, recv, read and write, so
 * traffic after open goes through syscall(). Nothing on that path allocates
 * or uses stdio, so a SIGBUS handler can fetch.
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <sys/uio.h>
#include <unistd.h>

#include "transport.h"

enum { HELLO = 1, GET, PUT, FWD, QUIT };

#define TCP_ABI 1
#define PUT_LEN (8 + PAGE)

struct tcp_conn {
	int sock;
	volatile int lock;
	/* Unsent PUT messages, back to back. */
	uint8_t *out;
	unsigned pending;
	/* Private, so a reply never lands in the swapped region. */
	uint8_t *land; /* fetch_slots * MAX_BATCH pages, one run per slot */
	size_t land_len;
	int raw; /* from tcp_try_open: raw-mapped, not malloc'd */
	/* GET tickets: sent is taken under lock, recvd is the next reply due. */
	uint32_t sent, recvd;
	int dead; /* the link failed: waiters give up */
};

static uint64_t msg(unsigned op, unsigned k, unsigned off, uint32_t page)
{
	return op | (uint64_t)k << 8 | (uint64_t)off << 16 | (uint64_t)page << 32;
}

static void die(const char *why)
{
	syscall(SYS_write, 2, "tcp: ", 5);
	syscall(SYS_write, 2, why, strlen(why));
	syscall(SYS_write, 2, "\n", 1);
	syscall(SYS_exit_group, 1);
}

static void take(struct tcp_conn *c)
{
	while (__atomic_exchange_n(&c->lock, 1, __ATOMIC_ACQUIRE))
		while (__atomic_load_n(&c->lock, __ATOMIC_RELAXED))
			syscall(SYS_sched_yield);
}

static void drop(struct tcp_conn *c)
{
	__atomic_store_n(&c->lock, 0, __ATOMIC_RELEASE);
}

/* Send all of iov, consuming it. 0, or -1 on error or timeout. */
static int send_all(int fd, struct iovec *iov, unsigned n)
{
	while (n) {
		struct msghdr m = { .msg_iov = iov, .msg_iovlen = n };
		long r = syscall(SYS_sendmsg, fd, &m, MSG_NOSIGNAL);

		if (r < 0 && errno == EINTR)
			continue;
		if (r < 0)
			return -1;
		while (n && (size_t)r >= iov->iov_len) {
			r -= iov->iov_len;
			iov++;
			n--;
		}
		if (n) {
			iov->iov_base = (char *)iov->iov_base + r;
			iov->iov_len -= r;
		}
	}
	return 0;
}

/* 0 on EOF before the first byte if eof_ok; any other short read is -1. */
static int recv_all(int fd, void *buf, size_t len, int eof_ok)
{
	size_t got = 0;

	while (got < len) {
		long r = syscall(SYS_recvfrom, fd, (char *)buf + got, len - got,
				 MSG_WAITALL, NULL, NULL);

		if (r < 0 && errno == EINTR)
			continue;
		if (r == 0 && !got && eof_ok)
			return 0;
		if (r <= 0)
			return -1;
		got += r;
	}
	return 1;
}

/* Donor side: any failure is fatal. */
static void send_or_die(int fd, struct iovec *iov, unsigned n)
{
	if (send_all(fd, iov, n))
		die("send failed");
}

static int recv_or_die(int fd, void *buf, size_t len, int eof_ok)
{
	int r = recv_all(fd, buf, len, eof_ok);

	if (r < 0)
		die("receive failed or the peer closed the connection");
	return r;
}

/* Send the buffered puts, then a and b. Called with the lock held. */
static int send_locked(struct tcp_conn *c, const void *a, size_t alen, const void *b, size_t blen)
{
	struct iovec iov[3], *v = iov;

	if (c->pending)
		*v++ = (struct iovec){ c->out, (size_t)c->pending * PUT_LEN };
	if (alen)
		*v++ = (struct iovec){ (void *)a, alen };
	if (blen)
		*v++ = (struct iovec){ (void *)b, blen };
	c->pending = 0;
	return v == iov ? 0 : send_all(c->sock, iov, v - iov);
}

static int send_msg(struct tcp_conn *c, const void *a, size_t alen, const void *b, size_t blen)
{
	int r;

	take(c);
	r = send_locked(c, a, alen, b, blen);
	drop(c);
	return r;
}

/* Split "HOST:PORT", ":PORT" or "PORT"; host is empty if absent. */
static const char *split(char *host, size_t size, const char *addr)
{
	const char *colon = strrchr(addr, ':');
	size_t n = colon ? colon - addr : 0;

	if (n >= size)
		errx(1, "-tcp: host name too long");
	memcpy(host, addr, n);
	host[n] = 0;
	return colon ? colon + 1 : addr;
}

/* Nodelay, and a silent donor or dead link fails a call in about lost_ms. */
static void tune(int sock)
{
	struct timeval tv = { .tv_sec = lost_ms / 1000, .tv_usec = lost_ms % 1000 * 1000 };
	int one = 1, ms = lost_ms;

	setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
	setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
	setsockopt(sock, IPPROTO_TCP, TCP_USER_TIMEOUT, &ms, sizeof(ms));
}

static void *tcp_open(const char *donor, unsigned pages)
{
	char host[256];
	const char *port = split(host, sizeof(host), donor);
	struct addrinfo hints = { .ai_socktype = SOCK_STREAM }, *ai, *a;
	uint64_t hello = msg(HELLO, 0, TCP_ABI, pages);
	struct tcp_conn *c = calloc(1, sizeof(*c));
	uint8_t ok;
	int rc, sock = -1;

	if (!c)
		err(1, "calloc");
	if (!*host)
		errx(1, "-tcp needs HOST:PORT");
	if ((rc = getaddrinfo(host, port, &hints, &ai)))
		errx(1, "%s: %s", donor, gai_strerror(rc));
	for (a = ai; a; a = a->ai_next) {
		sock = socket(a->ai_family, a->ai_socktype, a->ai_protocol);
		if (sock >= 0 && !connect(sock, a->ai_addr, a->ai_addrlen))
			break;
		if (sock >= 0)
			close(sock);
		sock = -1;
	}
	freeaddrinfo(ai);
	if (sock < 0)
		err(1, "connect %s", donor);
	tune(sock);
	c->sock = sock;
	c->land_len = (size_t)fetch_slots * MAX_BATCH * PAGE;
	c->land = mmap(NULL, c->land_len, PROT_READ | PROT_WRITE,
		       MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	c->out = mmap(NULL, (size_t)MAX_BATCH * PUT_LEN, PROT_READ | PROT_WRITE,
		      MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (c->land == MAP_FAILED || c->out == MAP_FAILED)
		err(1, "mmap");
	if (send_msg(c, &hello, sizeof(hello), NULL, 0) || recv_all(sock, &ok, 1, 0) < 0)
		errx(1, "%s: no answer to the hello", donor);
	if (!ok)
		errx(1, "the donor refused: it serves another number of pages or ABI");
	return c;
}

/* A page-aligned block the interposed mmap cannot place in the region. */
static void *raw_map(size_t n)
{
	long r = syscall(SYS_mmap, NULL, n, PROT_READ | PROT_WRITE,
			 MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);

	return r < 0 && r > -4096 ? NULL : (void *)r;
}

/*
 * Connects to HOST:PORT with a numeric HOST, in about lost_ms. NULL on any
 * failure; never exits. The state is raw-mapped and no name is resolved, so
 * a thread may call this while the region is live. Never close the result:
 * the donor treats EOF as a clean quit.
 */
static void *tcp_try_open(const char *donor, unsigned pages)
{
	char host[64], *brk;
	const char *port = split(host, sizeof(host), donor);
	uint64_t hello = msg(HELLO, 0, TCP_ABI, pages);
	struct sockaddr_in6 a6 = { .sin6_family = AF_INET6 };
	struct sockaddr_in a4 = { .sin_family = AF_INET };
	struct sockaddr *sa = (struct sockaddr *)&a4;
	socklen_t len = sizeof(a4);
	struct tcp_conn *c;
	uint8_t ok;
	int sock, err_ = 0;
	long p = strtol(port, &brk, 10);
	socklen_t el = sizeof(err_);

	if (!*host || *brk || p < 1 || p > 65535)
		return NULL;
	if (inet_pton(AF_INET, host, &a4.sin_addr) == 1) {
		a4.sin_port = htons(p);
	} else if (inet_pton(AF_INET6, host, &a6.sin6_addr) == 1) {
		a6.sin6_port = htons(p);
		sa = (struct sockaddr *)&a6;
		len = sizeof(a6);
	} else {
		return NULL;
	}
	sock = socket(sa->sa_family, SOCK_STREAM | SOCK_NONBLOCK, 0);
	if (sock < 0)
		return NULL;
	if (connect(sock, sa, len)) {
		struct pollfd pf = { sock, POLLOUT, 0 };

		if (errno != EINPROGRESS || poll(&pf, 1, lost_ms) != 1 ||
		    getsockopt(sock, SOL_SOCKET, SO_ERROR, &err_, &el) || err_)
			goto fail;
	}
	fcntl(sock, F_SETFL, fcntl(sock, F_GETFL) & ~O_NONBLOCK);
	tune(sock);
	c = raw_map(PAGE);
	if (!c)
		goto fail;
	c->sock = sock;
	c->raw = 1;
	c->land_len = (size_t)fetch_slots * MAX_BATCH * PAGE;
	c->land = raw_map(c->land_len);
	c->out = raw_map((size_t)MAX_BATCH * PUT_LEN);
	if (!c->land || !c->out ||
	    send_msg(c, &hello, sizeof(hello), NULL, 0) ||
	    recv_all(sock, &ok, 1, 0) < 0 || !ok)
		goto fail;
	return c;
fail:
	close(sock);
	return NULL;
}

static void tcp_close(void *conn)
{
	struct tcp_conn *c = conn;
	uint64_t quit = msg(QUIT, 0, 0, 0);

	send_msg(c, &quit, sizeof(quit), NULL, 0);
	close(c->sock);
	if (c->raw) {
		syscall(SYS_munmap, c->land, c->land_len);
		syscall(SYS_munmap, c->out, (size_t)MAX_BATCH * PUT_LEN);
		syscall(SYS_munmap, c, PAGE);
		return;
	}
	munmap(c->land, c->land_len);
	munmap(c->out, (size_t)MAX_BATCH * PUT_LEN);
	free(c);
}

/*
 * The ticket is taken with the request in the stream, so tickets and replies
 * are in the same order. Whoever fails marks the link dead: the stream is out
 * of step, and waiters, who have no timeout of their own, must not wait on it.
 */
static const uint8_t *tcp_fetch(void *conn, unsigned slot, const uint32_t *pg, unsigned k)
{
	struct tcp_conn *c = conn;
	uint64_t hdr = msg(GET, k, 0, 0);
	uint8_t *land = c->land + (size_t)slot * MAX_BATCH * PAGE;
	uint32_t t;

	take(c);
	if (__atomic_load_n(&c->dead, __ATOMIC_RELAXED) ||
	    send_locked(c, &hdr, sizeof(hdr), pg, k * sizeof(*pg))) {
		__atomic_store_n(&c->dead, 1, __ATOMIC_RELAXED);
		drop(c);
		return NULL;
	}
	t = c->sent++;
	drop(c);
	while (__atomic_load_n(&c->recvd, __ATOMIC_ACQUIRE) != t) {
		if (__atomic_load_n(&c->dead, __ATOMIC_RELAXED))
			return NULL;
		syscall(SYS_sched_yield);
	}
	if (recv_all(c->sock, land, (size_t)k * PAGE, 0) < 0) {
		__atomic_store_n(&c->dead, 1, __ATOMIC_RELAXED);
		return NULL;
	}
	__atomic_store_n(&c->recvd, t + 1, __ATOMIC_RELEASE);
	return land;
}

static int tcp_put(void *conn, uint32_t pg, const uint8_t *src)
{
	struct tcp_conn *c = conn;
	uint64_t hdr = msg(PUT, 0, 0, pg);
	int r = 0;

	take(c);
	memcpy(c->out + (size_t)c->pending * PUT_LEN, &hdr, sizeof(hdr));
	memcpy(c->out + (size_t)c->pending * PUT_LEN + sizeof(hdr), src, PAGE);
	if (++c->pending == MAX_BATCH)
		r = send_locked(c, NULL, 0, NULL, 0);
	drop(c);
	return r;
}

static int tcp_flush(void *conn)
{
	return send_msg(conn, NULL, 0, NULL, 0);
}

static int tcp_forward(void *conn, uint32_t pg, unsigned off, unsigned len, uint64_t value)
{
	uint64_t buf[2] = { msg(FWD, len, off, pg), value };

	return send_msg(conn, buf, sizeof(buf), NULL, 0) ? -1 : 1;
}

/*
 * Token bucket, in pages: refill at -bw, burst max(rate/10, 64).  Debt is
 * paid by sleeping after the reply, at most 50 ms so the client's lost_ms
 * never nears.  Debt beyond the cap carries over to the next request.
 */
struct bucket {
	double rate, burst, tokens;	/* pages/ns, pages, pages */
	uint64_t last;
};

static void bucket_init(struct bucket *b, unsigned mbit)
{
	b->rate = mbit * 1e6 / 8 / PAGE / 1e9;
	b->burst = b->rate * 1e8 > 64 ? b->rate * 1e8 : 64;
	b->tokens = b->burst;
	b->last = now_ns();
}

static void bucket_pay(struct bucket *b, unsigned pages)
{
	uint64_t t = now_ns(), ns;

	b->tokens += (t - b->last) * b->rate;
	if (b->tokens > b->burst)
		b->tokens = b->burst;
	b->last = t;
	b->tokens -= pages;
	if (b->tokens >= 0)
		return;
	ns = -b->tokens / b->rate;
	if (ns > 50000000)
		ns = 50000000;
	usleep(ns / 1000);
}

/* Pages are filled as the NTB donor fills its own, for -verify. */
static int tcp_serve(const char *listen_on, unsigned pages, unsigned timeout_s)
{
	char host[256];
	const char *port = split(host, sizeof(host), listen_on);
	struct addrinfo hints = { .ai_socktype = SOCK_STREAM, .ai_flags = AI_PASSIVE }, *ai;
	struct timeval tv = { .tv_sec = timeout_s };
	uint64_t h, applied = 0, start = now_ns();
	struct rusage ru;
	struct bucket bk;
	uint8_t *mem, ok;
	int ls, fd, one = 1, rc;

	if ((rc = getaddrinfo(*host ? host : NULL, port, &hints, &ai)))
		errx(1, "%s: %s", listen_on, gai_strerror(rc));
	ls = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
	setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	if (ls < 0 || bind(ls, ai->ai_addr, ai->ai_addrlen) || listen(ls, 1))
		err(1, "listen on %s", listen_on);
	freeaddrinfo(ai);
	mem = mmap(NULL, (size_t)pages * PAGE, PROT_READ | PROT_WRITE,
		   MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (mem == MAP_FAILED)
		err(1, "mmap");
	for (uint64_t pg = 0; pg < pages; pg++)
		fill(mem + pg * PAGE, pg, 0);
	printf("donor: %u pages, listening on %s\n", pages, listen_on);
	fflush(stdout);

	alarm(timeout_s);
	fd = accept(ls, NULL, NULL);
	alarm(0);
	if (fd < 0)
		err(1, "accept");
	close(ls);
	setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
	setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	if (donor_bw_mbit)
		bucket_init(&bk, donor_bw_mbit);

	while (recv_or_die(fd, &h, sizeof(h), 1)) {
		unsigned op = h & 0xff, k = h >> 8 & 0xff, off = h >> 16 & 0xffff;
		uint32_t pg = h >> 32, list[MAX_BATCH];

		if (op == QUIT)
			break;
		if (op == HELLO) {
			ok = off == TCP_ABI && pg == pages;
			send_or_die(fd, &(struct iovec){ &ok, 1 }, 1);
		} else if (op == GET && k && k <= MAX_BATCH) {
			struct iovec iov[MAX_BATCH];

			recv_or_die(fd, list, k * sizeof(*list), 0);
			for (unsigned i = 0; i < k; i++) {
				if (list[i] >= pages)
					errx(1, "GET of page %u of %u", list[i], pages);
				iov[i] = (struct iovec){ mem + (size_t)list[i] * PAGE, PAGE };
			}
			send_or_die(fd, iov, k);
			if (donor_bw_mbit)
				bucket_pay(&bk, k);
		} else if (op == PUT && pg < pages) {
			recv_or_die(fd, mem + (size_t)pg * PAGE, PAGE, 0);
			if (donor_bw_mbit)
				bucket_pay(&bk, 1);
		} else if (op == FWD && pg < pages && k <= 8 && off + k <= PAGE) {
			uint64_t v;

			recv_or_die(fd, &v, sizeof(v), 0);
			memcpy(mem + (size_t)pg * PAGE + off, &v, k);
			applied++;
		} else {
			errx(1, "bad message %#llx", (unsigned long long)h);
		}
	}
	close(fd);
	getrusage(RUSAGE_SELF, &ru);
	printf("donor: applied %llu forwarded stores, clean shutdown, %.2f s CPU in %.2f s\n",
	       (unsigned long long)applied,
	       ru.ru_utime.tv_sec + ru.ru_utime.tv_usec / 1e6 +
	       ru.ru_stime.tv_sec + ru.ru_stime.tv_usec / 1e6,
	       (now_ns() - start) / 1e9);
	return 0;
}

const struct transport tcp = {
	.name = "tcp",
	.open = tcp_open,
	.try_open = tcp_try_open,
	.close = tcp_close,
	.fetch = tcp_fetch,
	.put = tcp_put,
	.flush = tcp_flush,
	.forward = tcp_forward,
	.serve = tcp_serve,
};
