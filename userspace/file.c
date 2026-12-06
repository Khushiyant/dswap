// SPDX-License-Identifier: Apache-2.0
/*
 * file: pages in an unnamed file in a local directory, page pg at offset
 * pg * 4096. Alone it is uswap swapping to local disk (-file DIR); backup.c
 * uses it as the copy that outlives the donor. put and fetch run in the
 * SIGBUS handler, so they make raw system calls only.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/statfs.h>
#include <sys/syscall.h>
#include <unistd.h>

#include "transport.h"

struct file {
	int fd;
	uint8_t *buf; /* MAX_BATCH pages per fetch slot */
};

/* Network and RAM-backed filesystems: the copy must be on a local disk. */
static const struct {
	uint32_t magic;
	const char *name;
} refused[] = {
	{ 0x6969, "nfs" }, { 0x517B, "smb" }, { 0xFF534D42, "cifs" }, { 0xFE534D42, "smb2" },
	{ 0x00C36400, "ceph" }, { 0x01021997, "9p" }, { 0x19830326, "beegfs" },
	{ 0x0BD00BD0, "lustre" }, { 0x65735546, "fuse" }, { 0x01021994, "tmpfs" }, { 0x858458F6, "ramfs" },
};

static int pio(int fd, uint8_t *p, size_t n, off_t off, long op)
{
	while (n) {
		long r = syscall(op, fd, p, n, off);

		if (r < 0 && errno == EINTR)
			continue;
		if (r <= 0)
			return -1;
		p += r;
		off += r;
		n -= r;
	}
	return 0;
}

static void *file_open(const char *dir, unsigned pages)
{
	size_t size = (size_t)pages * PAGE;
	struct file *c = calloc(1, sizeof(*c));
	struct statfs fs;
	struct rlimit rl;

	if (!c)
		err(1, "calloc");
	c->fd = open(dir, O_TMPFILE | O_RDWR | O_CLOEXEC, 0600);
	if (c->fd < 0 && (errno == EOPNOTSUPP || errno == EISDIR || errno == EINVAL)) {
		char path[4096];

		if (snprintf(path, sizeof(path), "%s/.uswap-XXXXXX", dir) >= (int)sizeof(path))
			errx(1, "file %s: path too long", dir);
		c->fd = mkostemp(path, O_CLOEXEC);
		if (c->fd >= 0)
			unlink(path);
	}
	if (c->fd < 0)
		err(1, "file %s", dir);
	if (fstatfs(c->fd, &fs))
		err(1, "file %s: statfs", dir);
	for (unsigned i = 0; i < sizeof(refused) / sizeof(*refused); i++)
		if ((uint32_t)fs.f_type == refused[i].magic)
			errx(1, "file %s: %s is not a local disk", dir, refused[i].name);
	uint64_t total = (uint64_t)fs.f_blocks * fs.f_bsize, avail = (uint64_t)fs.f_bavail * fs.f_bsize;

	if (avail < size || avail - size < total / 10)
		errx(1, "file %s: %zu MiB would leave under 10%% free", dir, size >> 20);
	if (!getrlimit(RLIMIT_FSIZE, &rl) && rl.rlim_cur != RLIM_INFINITY && size > rl.rlim_cur)
		errx(1, "file %s: %zu MiB is over ulimit -f", dir, size >> 20);
	if (fallocate(c->fd, 0, 0, size)) {
		if (errno != EOPNOTSUPP && errno != ENOSYS)
			err(1, "file %s: fallocate %zu MiB", dir, size >> 20);
		warnx("file %s: cannot preallocate, the disk may fill", dir);
		if (ftruncate(c->fd, size))
			err(1, "file %s: ftruncate", dir);
	}
	c->buf = aligned_alloc(PAGE, (size_t)FETCH_SLOTS_MAX * MAX_BATCH * PAGE);
	if (!c->buf)
		err(1, "aligned_alloc");
	return c;
}

static void file_close(void *conn)
{
	struct file *c = conn;

	close(c->fd);
	free(c->buf);
	free(c);
}

static const uint8_t *file_fetch(void *conn, unsigned slot, const uint32_t *pg, unsigned k)
{
	struct file *c = conn;
	uint8_t *dst = c->buf + (size_t)slot * MAX_BATCH * PAGE;

	/* The pages need not be adjacent in the file: one read per run. */
	for (unsigned i = 0, n; i < k; i += n) {
		for (n = 1; i + n < k && pg[i + n] == pg[i] + n; n++)
			;
		if (pio(c->fd, dst + (size_t)i * PAGE, (size_t)n * PAGE, (off_t)pg[i] * PAGE, SYS_pread64))
			return NULL;
	}
	return dst;
}

static int file_put(void *conn, uint32_t pg, const uint8_t *src)
{
	return pio(((struct file *)conn)->fd, (uint8_t *)src, PAGE, (off_t)pg * PAGE, SYS_pwrite64);
}

static int file_flush(void *conn)
{
	(void)conn;
	return 0;
}

static int file_forward(void *conn, uint32_t pg, unsigned off, unsigned len, uint64_t value)
{
	(void)conn, (void)pg, (void)off, (void)len, (void)value;
	return 0; /* declined: the caller fetches */
}

const struct transport file = {
	.name = "file",
	.open = file_open,
	.close = file_close,
	.fetch = file_fetch,
	.put = file_put,
	.flush = file_flush,
	.forward = file_forward,
};
