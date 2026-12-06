// SPDX-License-Identifier: Apache-2.0
/*
 * backup: a transport wrap that also writes every put to a file (file.c).
 * When the donor is lost it carries on from the file instead of exiting. The
 * disk write comes first in put, so a put that dies on the donor side is
 * already on disk. Write-back is the kernel's and nothing bounds it yet.
 * Everything after open is atomics and raw system calls, for the SIGBUS
 * handler: no malloc, stdio or lock.
 */
#define _GNU_SOURCE
#include <string.h>
#include <sys/syscall.h>
#include <sys/uio.h>
#include <unistd.h>

#include "transport.h"

struct backup {
	void *in, *fc;
	uint8_t *have; /* 1: the page was put, so the file holds it */
	int dead; /* the donor side is lost; never cleared */
	int disk_bad; /* the file failed; never cleared */
	uint64_t nread; /* pages served from the file */
	unsigned pages, nhave; /* pages in all, and with have set */
};

static const struct transport *inner;
static const char *dir;

#define LOAD(x) __atomic_load_n(&(x), __ATOMIC_ACQUIRE)

static void say(const char *a, const char *b, const char *c, const char *d)
{
	struct iovec v[5] = { { (void *)a, strlen(a) }, { (void *)b, strlen(b) }, { (void *)c, strlen(c) },
			      { (void *)d, strlen(d) }, { "\n", 1 } };

	syscall(SYS_writev, 2, v, 5);
}

static void fail_over(struct backup *c, const char *why)
{
	if (!__atomic_exchange_n(&c->dead, 1, __ATOMIC_ACQ_REL))
		say("uswap: donor lost (", why, "): continuing from ", dir);
}

static void *backup_open(const char *donor, unsigned pages)
{
	struct backup *c = calloc(1, sizeof(*c));

	if (!c || !(c->have = calloc(pages, 1)))
		err(1, "calloc");
	c->pages = pages;
	c->fc = file.open(dir, pages); /* the cheap refusals first */
	c->in = inner->open(donor, pages);
	return c;
}

static void backup_close(void *conn)
{
	struct backup *c = conn;

	fprintf(stderr, "uswap: backup: %llu pages read from %s\n", (unsigned long long)c->nread, dir);
	inner->close(c->in);
	file.close(c->fc);
	free(c->have);
	free(c);
}

static const uint8_t *backup_fetch(void *conn, unsigned slot, const uint32_t *pg, unsigned k)
{
	struct backup *c = conn;
	const uint8_t *got;

	if (!LOAD(c->dead)) {
		const uint8_t *land = inner->fetch(c->in, slot, pg, k);

		if (land)
			return land;
		fail_over(c, "fetch");
	}
	if (LOAD(c->disk_bad))
		return NULL;
	for (unsigned i = 0; i < k; i++)
		if (!LOAD(c->have[pg[i]])) {
			char num[12], *p = num + sizeof(num) - 1;
			uint32_t n = pg[i];

			*p = 0;
			do
				*--p = '0' + n % 10;
			while (n /= 10);
			say("uswap: backup: page ", p, " was never put: no copy on disk", "");
			return NULL;
		}
	got = file.fetch(c->fc, slot, pg, k);
	if (got)
		__atomic_add_fetch(&c->nread, k, __ATOMIC_RELAXED);
	return got;
}

static int backup_put(void *conn, uint32_t pg, const uint8_t *src)
{
	struct backup *c = conn;

	if (!LOAD(c->disk_bad)) {
		if (!file.put(c->fc, pg, src)) {
			/* Once every page has a copy, kill tests may begin. */
			if (!__atomic_exchange_n(&c->have[pg], 1, __ATOMIC_ACQ_REL) &&
			    __atomic_add_fetch(&c->nhave, 1, __ATOMIC_RELAXED) == c->pages)
				say("uswap: backup: every page written once", "", "", "");
		} else if (!__atomic_exchange_n(&c->disk_bad, 1, __ATOMIC_ACQ_REL))
			say("uswap: backup write failed: the donor is no longer backed up", "", "", "");
	}
	if (!LOAD(c->dead) && inner->put(c->in, pg, src))
		fail_over(c, "put");
	return LOAD(c->dead) && LOAD(c->disk_bad) ? -1 : 0;
}

static int backup_flush(void *conn)
{
	struct backup *c = conn;

	if (!LOAD(c->dead) && inner->flush(c->in))
		fail_over(c, "flush");
	return LOAD(c->dead) && LOAD(c->disk_bad) ? -1 : 0;
}

/* swap_backup sets no_forward, so the core never calls this. */
static int backup_forward(void *conn, uint32_t pg, unsigned off, unsigned len, uint64_t value)
{
	(void)conn, (void)pg, (void)off, (void)len, (void)value;
	return 0;
}

static const struct transport backup = {
	.name = "backup",
	.open = backup_open,
	.close = backup_close,
	.fetch = backup_fetch,
	.put = backup_put,
	.flush = backup_flush,
	.forward = backup_forward,
};

const struct transport *backup_wrap(const struct transport *in, const char *d)
{
	inner = in;
	dir = d;
	return &backup;
}
