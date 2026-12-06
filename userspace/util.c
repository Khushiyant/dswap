// SPDX-License-Identifier: Apache-2.0
#define _GNU_SOURCE
#include <errno.h>
#include <limits.h>
#include <sched.h>
#include <string.h>
#include <time.h>

#include "transport.h"

int fetch_dma; /* fetch with the DMA engine, not the donor CPU (ntb only) */
int ring_mode; /* see transport.h */
unsigned donor_idle_us = IDLE_US;
unsigned donor_bw_mbit;
unsigned lost_ms = LOST_MS;
unsigned fetch_slots = 1;

const struct transport *transport_find(const char *name)
{
#ifndef NO_SISCI
	if (!strcmp(name, ntb.name))
		return &ntb;
#endif
#ifdef HAVE_RDMA
	if (!strcmp(name, rdma.name))
		return &rdma;
#endif
	if (!strcmp(name, file.name))
		return &file;
	return strcmp(name, tcp.name) ? NULL : &tcp;
}

uint64_t now_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * NSEC_PER_SEC + (uint64_t)ts.tv_nsec;
}

/* Busy-loop so the cpufreq governor raises the clock. */
void warm_up(void)
{
	uint64_t end = now_ns() + NSEC_PER_SEC * 3 / 10;

	while (now_ns() < end)
		;
}

void pin(int cpu)
{
	cpu_set_t set;

	if (cpu < 0 || cpu >= CPU_SETSIZE)
		errx(1, "no CPU %d", cpu);
	CPU_ZERO(&set);
	CPU_SET(cpu, &set);
	if (sched_setaffinity(0, sizeof(set), &set))
		err(1, "sched_setaffinity");
}

unsigned parse_uint(const char *opt, const char *s)
{
	unsigned long v;
	char *end;

	errno = 0;
	v = strtoul(s, &end, 0);
	if (errno || end == s || *end || v > UINT_MAX)
		errx(1, "%s takes a number, not %s", opt, s);
	return v;
}

uint64_t pattern(uint64_t page, uint64_t word, uint64_t tag)
{
	return (page << 32 | word) ^ tag;
}

void fill(volatile void *dst, uint64_t page, uint64_t tag)
{
	volatile uint64_t *p = dst;

	for (uint64_t w = 0; w < PAGE / 8; w++)
		p[w] = pattern(page, w, tag);
}

int verify(const volatile void *src, uint64_t page, uint64_t tag)
{
	const volatile uint64_t *p = src;

	for (uint64_t w = 0; w < PAGE / 8; w++)
		if (p[w] != pattern(page, w, tag))
			return 0;
	return 1;
}

static int cmp_u64(const void *a, const void *b)
{
	uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;

	return (x > y) - (x < y);
}

void sort_u64(uint64_t *v, size_t n)
{
	qsort(v, n, sizeof(*v), cmp_u64);
}

/* The q quantile of sorted nanoseconds, in microseconds. */
double pct(const uint64_t *sorted_ns, size_t n, double q)
{
	return sorted_ns[(size_t)(q * (n - 1))] / 1000.0;
}

/* Quantiles in steps of 0.01, then 0.001 from 0.99 and 0.0001 from 0.999. */
void print_cdf(const char *label, const uint64_t *sorted_ns, size_t n)
{
	for (unsigned q = 0; q <= 10000; q += q < 9900 ? 100 : q < 9990 ? 10 : 1)
		printf("cdf %s %.4f %.3f\n", label, q / 10000.0, pct(sorted_ns, n, q / 10000.0));
}
