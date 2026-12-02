// SPDX-License-Identifier: Apache-2.0
/*
 * tee: test plugin that wraps the transport. Calls go to the donor chosen by
 * -tcp or -rn; with TEE_DONOR=<transport>:<donor> (e.g. tcp:HOST:PORT) puts
 * also go to a second donor, which is never read.
 */
#include <string.h>

#include "../plugin.h"

struct tee {
	void *a, *b;
};

static const struct transport *inner, *second;
static volatile uint64_t nput;
static char second_donor[256];

static void *tee_open(const char *donor, unsigned pages)
{
	struct tee *c = calloc(1, sizeof(*c));

	if (!c)
		err(1, "calloc");
	c->a = inner->open(donor, pages);
	if (second)
		c->b = second->open(second_donor, pages);
	return c;
}

static void tee_close(void *conn)
{
	struct tee *c = conn;

	inner->close(c->a);
	if (second)
		second->close(c->b);
	free(c);
}

static const uint8_t *tee_fetch(void *conn, unsigned slot, const uint32_t *pg, unsigned k)
{
	return inner->fetch(((struct tee *)conn)->a, slot, pg, k);
}

static int tee_put(void *conn, uint32_t pg, const uint8_t *src)
{
	struct tee *c = conn;
	int r = inner->put(c->a, pg, src);

	__atomic_add_fetch(&nput, 1, __ATOMIC_RELAXED);
	if (second && second->put(c->b, pg, src))
		r = -1;
	return r;
}

static int tee_flush(void *conn)
{
	struct tee *c = conn;
	int r = inner->flush(c->a);

	if (second && second->flush(c->b))
		r = -1;
	return r;
}

static int tee_forward(void *conn, uint32_t pg, unsigned off, unsigned len, uint64_t value)
{
	return inner->forward(((struct tee *)conn)->a, pg, off, len, value);
}

static const struct transport tee = {
	.name = "tee",
	.open = tee_open,
	.close = tee_close,
	.fetch = tee_fetch,
	.put = tee_put,
	.flush = tee_flush,
	.forward = tee_forward,
};

static size_t metrics(char *buf, size_t size, int pid)
{
	int n = snprintf(buf, size,
			 "# HELP uswap_tee_puts_total Pages put through the tee plugin.\n"
			 "# TYPE uswap_tee_puts_total counter\n"
			 "uswap_tee_puts_total{pid=\"%d\"} %llu\n",
			 pid, (unsigned long long)__atomic_load_n(&nput, __ATOMIC_RELAXED));

	return n < 0 ? 0 : n;
}

static const struct transport *wrap(const struct transport *in)
{
	inner = in;
	return &tee;
}

int dswap_plugin_init(const struct dswap_host *host, struct dswap_hooks *hooks)
{
	const char *s = getenv("TEE_DONOR"), *colon = s ? strchr(s, ':') : NULL;

	if (host->abi != DSWAP_ABI)
		return 1;
	if (s) {
		char name[8];

		if (!colon || (size_t)(colon - s) >= sizeof(name) || strlen(colon + 1) >= sizeof(second_donor))
			return 1;
		memcpy(name, s, colon - s);
		name[colon - s] = 0;
		if (!(second = host->transport(name)))
			return 1;
		strcpy(second_donor, colon + 1);
		/* A forwarded store would reach only one donor. */
		hooks->no_forward = 1;
	}
	hooks->wrap = wrap;
	hooks->metrics = metrics;
	return 0;
}
