// SPDX-License-Identifier: Apache-2.0
/*
 * backup.c against a fake inner transport that fails on demand. The backup
 * file goes in the current directory, so run it where the disk is local, not
 * tmpfs.
 */
#define _GNU_SOURCE
#include <dirent.h>
#include <fcntl.h>
#include <pthread.h>
#include <string.h>
#include <unistd.h>

#include "transport.h"

#define PAGES 64
/* stderr is the file lines() reads, so report on stdout. */
#define assert(x) ((x) || (printf("test_backup.c:%d: %s\n", __LINE__, #x), fflush(stdout), abort(), 0))

static int fail_put, fail_flush, fail_fetch;
static uint8_t mem[PAGES][PAGE], land[PAGE * MAX_BATCH];

static void *f_open(const char *d, unsigned n)
{
	(void)d, (void)n;
	return mem;
}
static void f_close(void *c)
{
	(void)c;
}
static const uint8_t *f_fetch(void *c, unsigned slot, const uint32_t *pg, unsigned k)
{
	(void)c, (void)slot;
	if (fail_fetch)
		return NULL;
	for (unsigned i = 0; i < k; i++)
		memcpy(land + i * PAGE, mem[pg[i]], PAGE);
	return land;
}
static int f_put(void *c, uint32_t pg, const uint8_t *src)
{
	(void)c;
	if (fail_put)
		return -1;
	memcpy(mem[pg], src, PAGE);
	return 0;
}
static int f_flush(void *c)
{
	(void)c;
	return fail_flush ? -1 : 0;
}
static const struct transport fake = { .name = "fake", .open = f_open, .close = f_close, .fetch = f_fetch, .put = f_put, .flush = f_flush };

static int errfd;
static const struct transport *bk;

/* How many "continuing from" lines stderr got since the last call. */
static int lines(void)
{
	char buf[4096] = "";
	int n = 0;
	ssize_t r = pread(errfd, buf, sizeof(buf) - 1, 0);

	for (char *p = buf; r > 0 && (p = strstr(p, "continuing from")); p++)
		n++;
	if (ftruncate(errfd, 0))
		abort();
	lseek(errfd, 0, SEEK_SET);
	return n;
}

static void page(uint8_t *p, unsigned pg)
{
	memset(p, pg + 1, PAGE);
}

static void fresh(void)
{
	fail_put = fail_flush = fail_fetch = 0;
	memset(mem, 0, sizeof(mem));
}

/* Close the descriptor of the unnamed backup file, as a failing disk would. */
static void break_disk(void)
{
	DIR *d = opendir("/proc/self/fd");
	struct dirent *e;

	while ((e = readdir(d))) {
		char p[300], t[256];
		ssize_t n;

		snprintf(p, sizeof(p), "/proc/self/fd/%s", e->d_name);
		n = readlink(p, t, sizeof(t) - 1);
		if (n > 0 && (t[n] = 0, strstr(t, "(deleted)")) && atoi(e->d_name) > 2 && atoi(e->d_name) != errfd)
			close(atoi(e->d_name));
	}
	closedir(d);
}

static void *flip(void *c)
{
	uint8_t p[PAGE];

	page(p, 1);
	bk->put(c, 1, p);
	return NULL;
}

int main(void)
{
	uint8_t p[PAGE];
	uint32_t pg[MAX_BATCH];
	const uint8_t *got;
	void *c;

	errfd = fileno(tmpfile());
	dup2(errfd, 2);
	bk = backup_wrap(&fake, ".");

	/* A healthy donor serves; a page never put fails over, then is refused. */
	fresh();
	c = bk->open("x", PAGES);
	page(p, 3);
	assert(!bk->put(c, 3, p) && !bk->flush(c));
	pg[0] = 3;
	assert((got = bk->fetch(c, 0, pg, 1)) && !memcmp(got, p, PAGE) && !lines());
	fail_fetch = 1;
	pg[0] = 7; /* the donor held it from the start, the disk never saw it */
	assert(!bk->fetch(c, 0, pg, 1) && lines() == 1);
	pg[0] = 3;
	assert((got = bk->fetch(c, 0, pg, 1)) && !memcmp(got, p, PAGE)); /* now from disk */
	bk->close(c);

	/* A page put twice: the disk holds the second version. */
	fresh();
	c = bk->open("x", PAGES);
	page(p, 4);
	assert(!bk->put(c, 6, p));
	page(p, 5);
	assert(!bk->put(c, 6, p));
	fail_fetch = 1;
	pg[0] = 6;
	assert((got = bk->fetch(c, 0, pg, 1)) && !memcmp(got, p, PAGE));
	assert(lines() == 1);
	bk->close(c);

	/* The donor fails at fetch: k pages come from disk. */
	fresh();
	c = bk->open("x", PAGES);
	for (unsigned i = 8; i < 12; i++) {
		page(p, i);
		assert(!bk->put(c, i, p));
	}
	fail_fetch = 1;
	pg[0] = 8, pg[1] = 9, pg[2] = 11, pg[3] = 10; /* not adjacent, in order */
	assert((got = bk->fetch(c, 0, pg, 4)));
	for (unsigned i = 0; i < 4; i++)
		page(p, pg[i]), assert(!memcmp(got + i * PAGE, p, PAGE));
	assert(lines() == 1);
	bk->close(c);

	/* At put: the page is on disk already, and the put succeeds. */
	fresh();
	c = bk->open("x", PAGES);
	fail_put = 1;
	page(p, 5);
	assert(!bk->put(c, 5, p) && lines() == 1);
	pg[0] = 5;
	assert((got = bk->fetch(c, 0, pg, 1)) && !memcmp(got, p, PAGE));
	bk->close(c);

	/* At flush. */
	fresh();
	c = bk->open("x", PAGES);
	page(p, 9);
	assert(!bk->put(c, 9, p));
	fail_flush = 1;
	assert(!bk->flush(c) && lines() == 1 && !bk->flush(c) && !lines());
	pg[0] = 9;
	assert((got = bk->fetch(c, 0, pg, 1)) && !memcmp(got, p, PAGE));
	bk->close(c);

	/* The disk fails first: the donor carries on, then both gone is loss. */
	fresh();
	c = bk->open("x", PAGES);
	break_disk();
	page(p, 2);
	assert(!bk->put(c, 2, p) && !bk->flush(c) && !lines());
	pg[0] = 2;
	assert((got = bk->fetch(c, 0, pg, 1)) && !memcmp(got, p, PAGE));
	fail_put = 1;
	assert(bk->put(c, 2, p) == -1 && lines() == 1);
	assert(bk->flush(c) == -1);
	fail_fetch = 1;
	assert(!bk->fetch(c, 0, pg, 1));
	bk->close(c);

	/* Threads finding the donor dead together: one line. */
	fresh();
	c = bk->open("x", PAGES);
	fail_put = 1;
	pthread_t t[8];
	for (int i = 0; i < 8; i++)
		pthread_create(&t[i], NULL, flip, c);
	for (int i = 0; i < 8; i++)
		pthread_join(t[i], NULL);
	assert(lines() == 1);
	bk->close(c);

	printf("test_backup: ok\n");
	return 0;
}
