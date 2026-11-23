// SPDX-License-Identifier: Apache-2.0
/*
 * prom.c: the swap core's counters as a node_exporter textfile; see swap.h.
 *
 * Every sample carries pid: the collector rejects one series from two files
 * and a host may run several swapped processes. A process that dies without
 * prom_stop leaves a stale file, visible in node_textfile_mtime_seconds.
 */
#define _GNU_SOURCE
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <pthread.h>
#include <stdarg.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include "swap.h"

static char path[PATH_MAX], tmp[PATH_MAX + 8];
static char buf[16384];
static size_t len;
static const char *info_transport;
static unsigned interval;
static int stop_fd[2] = { -1, -1 };
static pthread_t thread;
static pid_t owner;

/* Appends to buf, truncating if full. */
static void add(const char *fmt, ...)
{
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vsnprintf(buf + len, sizeof(buf) - len, fmt, ap);
	va_end(ap);
	if (n > 0)
		len = len + n < sizeof(buf) ? len + n : sizeof(buf) - 1;
}

/* labels: extra pairs after pid with a leading comma, or "". help NULL:
 * another sample of the previous metric. */
static void metric(const char *name, const char *type, const char *help, const char *labels, uint64_t v)
{
	if (help)
		add("# HELP %s %s\n# TYPE %s %s\n", name, help, name, type);
	add("%s{pid=\"%d\"%s} %llu\n", name, (int)owner, labels, (unsigned long long)v);
}

static void render(void)
{
	struct stats s = stats_now();
	struct fwd_stats f = fwd_stats_now();
	struct gauges g = swap_gauges();
	struct rusage ru;
	static const char *const why[] = { "notwrite", "decode", "addr", "state", "asleep", "limit" };
	const uint64_t *fb = &f.fb_notwrite; /* fwd_stats is all uint64_t */

	getrusage(RUSAGE_SELF, &ru);
	len = 0;
	add("# HELP uswap_info The swap configuration, as labels; the value is 1.\n# TYPE uswap_info gauge\n");
	add("uswap_info{pid=\"%d\",transport=\"%s\",pages=\"%u\",resident_limit=\"%u\",sigbus=\"%d\"} 1\n",
	    (int)owner, info_transport, npages, max_resident, sigbus);
	metric("uswap_faults_total", "counter", "Page faults served.", "", s.faults);
	metric("uswap_pages_fetched_total", "counter", "Pages fetched from the donor, readahead included.", "", s.fetched);
	metric("uswap_zero_fills_total", "counter", "Faults on never-written pages, served with a zero page.", "", s.zero_fills);
	metric("uswap_victim_hits_total", "counter", "Faults on a page still staged for eviction, served without a fetch.", "", s.victim_hits);
	metric("uswap_inline_evictions_total", "counter", "Evictions done by a faulting thread because the evictor was behind.", "", s.inline_evicts);
	metric("uswap_fault_waits_total", "counter", "Faults that waited for another thread's fetch or move of the page.", "", s.waits);
	metric("uswap_evictions_total", "counter", "Pages evicted (32-bit: a wrap reads as a counter reset).", "", g.evictions);
	metric("uswap_forwarded_stores_total", "counter", "Stores sent to the donor's write log instead of fetching the page.", "", f.forwarded);
	for (unsigned i = 0; i < sizeof(why) / sizeof(*why); i++) {
		char l[32];

		snprintf(l, sizeof(l), ",reason=\"%s\"", why[i]);
		metric("uswap_forward_fallbacks_total", "counter",
		       i ? NULL : "Faults on a store that fetched the page instead of forwarding it, by reason.", l, fb[i]);
	}
	metric("uswap_resident_pages", "gauge", "Pages mapped in the region.", "", g.resident);
	metric("uswap_staged_pages", "gauge", "Evicted pages still held in staging slots.", "", g.staged);
	metric("uswap_major_faults_total", "counter", "Major page faults of the process, from getrusage.", "", ru.ru_majflt);
	len += swap_metrics(buf + len, sizeof(buf) - len, (int)owner);
}

/* -1 if the file cannot be created; the thread retries next interval. */
static int write_file(void)
{
	long fd;
	size_t done = 0;

	render();
	fd = syscall(SYS_openat, AT_FDCWD, tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
	if (fd < 0)
		return -1;
	while (done < len) {
		long n = syscall(SYS_write, fd, buf + done, len - done);

		if (n <= 0)
			break;
		done += n;
	}
	syscall(SYS_close, fd);
	if (done == len)
		syscall(SYS_renameat, AT_FDCWD, tmp, AT_FDCWD, path);
	return 0;
}

static void *writer(void *arg)
{
	struct pollfd p = { .fd = stop_fd[0], .events = POLLIN };

	(void)arg;
	while (!poll(&p, 1, interval * 1000))
		write_file();
	return NULL;
}

void prom_start(const char *dir, unsigned sec, const char *transport)
{
	int rc;

	if (!sec)
		errx(1, "the stats interval must be at least 1 second");
	owner = getpid();
	info_transport = transport;
	interval = sec;
	if (snprintf(path, sizeof(path), "%s/uswap-%d.prom", dir, (int)owner) >= (int)sizeof(path))
		errx(1, "stats: directory name too long");
	snprintf(tmp, sizeof(tmp), "%s.tmp", path);
	if (pipe2(stop_fd, O_CLOEXEC))
		err(1, "pipe2");
	/* Write now so a bad directory fails before the workload starts. */
	if (write_file())
		err(1, "stats: %s", tmp);
	rc = pthread_create(&thread, NULL, writer, NULL);
	if (rc)
		errx(1, "pthread_create: %s", strerror(rc));
}

void prom_stop(void)
{
	/* A forked child inherits this state, but not the thread or file. */
	if (stop_fd[1] < 0 || getpid() != owner)
		return;
	syscall(SYS_write, stop_fd[1], "x", 1);
	pthread_join(thread, NULL);
	syscall(SYS_unlinkat, AT_FDCWD, path, 0);
	stop_fd[1] = -1;
}
