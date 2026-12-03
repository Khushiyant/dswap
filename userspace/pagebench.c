// SPDX-License-Identifier: Apache-2.0
/*
 * pagebench: latency of each SISCI method for moving 4 KiB pages between
 * two nodes on a Dolphin PCIe NTB fabric.
 *
 * The donor exports pages filled with a known pattern. The client moves
 * batches of -b pages with each method, verifying every page it reads and
 * reading back every page it writes. With -bg, a second thread streams
 * page-outs to a spare donor region meanwhile.
 */
#include <getopt.h>
#include <immintrin.h>
#include <pthread.h>
#include <string.h>

#include "fabric.h"

/* A lost donor aborts the run. */
#define LOST(call) do { if (call) errx(1, "donor lost in %s", #call); } while (0)

#define WARMUP 1000
#define BG_PAGES 16
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

static uint8_t *buf;  /* ordinary local buffer, MAX_BATCH pages */
static uint8_t *dram; /* local copy of every page, for local-memcpy */
static int show_cdf;

/* Created here, as only these methods use them. */
static struct fabric *fab; /* the default connection */
static sci_dma_queue_t dq_wait, bgq, mq[MAX_BATCH];

/* Sleep until the transfer completes; q is never polled. */
static void dma_wait(sci_dma_queue_t q)
{
	sci_dma_queue_state_t st;

	SCI(st = SCIWaitForDMAQueue(q, 1000, 0, &sci_err));
	if (st != SCI_DMAQUEUE_DONE)
		errx(1, "DMA ended in state %d", st);
}

/* Move pages pg[0..k); reads return where they landed, writes NULL. */
typedef const volatile uint8_t *(*op_fn)(const uint32_t *pg, unsigned k);

static const volatile uint8_t *local_memcpy(const uint32_t *pg, unsigned k)
{
	for (unsigned j = 0; j < k; j++)
		memcpy(buf + PAGE * j, dram + (size_t)PAGE * pg[j], PAGE);
	return buf;
}

static const volatile uint8_t *pio_read(const uint32_t *pg, unsigned k)
{
	for (unsigned j = 0; j < k; j++)
		memcpy(buf + PAGE * j, (const void *)rpage(fab, pg[j]), PAGE);
	return buf;
}

/* AVX2 streaming loads; on write-combining memory they may overlap. */
static const volatile uint8_t *pio_read_nt(const uint32_t *pg, unsigned k)
{
	for (unsigned j = 0; j < k; j++) {
		__m256i *s = (__m256i *)rpage(fab, pg[j]), *d = (__m256i *)(buf + PAGE * j);

		for (unsigned i = 0; i < PAGE / 32; i += 4) {
			__m256i v0 = _mm256_stream_load_si256(s + i);
			__m256i v1 = _mm256_stream_load_si256(s + i + 1);
			__m256i v2 = _mm256_stream_load_si256(s + i + 2);
			__m256i v3 = _mm256_stream_load_si256(s + i + 3);

			_mm256_store_si256(d + i, v0);
			_mm256_store_si256(d + i + 1, v1);
			_mm256_store_si256(d + i + 2, v2);
			_mm256_store_si256(d + i + 3, v3);
		}
	}
	return buf;
}

static const volatile uint8_t *sci_read(const uint32_t *pg, unsigned k)
{
	for (unsigned j = 0; j < k; j++)
		SCI(SCIMemCpy(fab->seq, buf + PAGE * j, fab->rmap, roff(pg[j]), PAGE,
			      SCI_FLAG_BLOCK_READ, &sci_err));
	return buf;
}

static const volatile uint8_t *dma_pull(const uint32_t *pg, unsigned k)
{
	for (unsigned j = 0; j < k; j++) {
		LOST(dma_start(fab, fab->dq, pg[j], j, SCI_FLAG_DMA_READ));
		LOST(dma_poll(fab->dq));
	}
	return fab->land;
}

static const volatile uint8_t *dma_pull_wait(const uint32_t *pg, unsigned k)
{
	for (unsigned j = 0; j < k; j++) {
		LOST(dma_start(fab, dq_wait, pg[j], j, SCI_FLAG_DMA_READ));
		dma_wait(dq_wait);
	}
	return fab->land;
}

static const volatile uint8_t *dma_pull_vec(const uint32_t *pg, unsigned k)
{
	LOST(dma_vec(fab, fab->dq, 0, pg, k, SCI_FLAG_DMA_READ));
	return fab->land;
}

/* One transfer per page, each on its own queue, all in flight at once. */
static const volatile uint8_t *dma_pull_multi(const uint32_t *pg, unsigned k)
{
	for (unsigned j = 0; j < k; j++)
		LOST(dma_start(fab, mq[j], pg[j], j, SCI_FLAG_DMA_READ));
	for (unsigned j = 0; j < k; j++)
		LOST(dma_poll(mq[j]));
	return fab->land;
}

static const volatile uint8_t *remote_push(const uint32_t *pg, unsigned k)
{
	LOST(push_pages(fab, 0, pg, k));
	return fab->land;
}

static const volatile uint8_t *pio_write(const uint32_t *pg, unsigned k)
{
	for (unsigned j = 0; j < k; j++)
		memcpy((void *)rpage(fab, pg[j]), (const void *)landing(fab, j), PAGE);
	_mm_sfence();
	return NULL;
}

static const volatile uint8_t *pio_write_rb(const uint32_t *pg, unsigned k)
{
	pio_write(pg, k);
	pio_flush(fab, pg[k - 1]);
	return NULL;
}

static const volatile uint8_t *dma_push(const uint32_t *pg, unsigned k)
{
	for (unsigned j = 0; j < k; j++) {
		LOST(dma_start(fab, fab->dq, pg[j], j, 0));
		LOST(dma_poll(fab->dq));
	}
	return NULL;
}

static const volatile uint8_t *dma_push_vec(const uint32_t *pg, unsigned k)
{
	LOST(dma_vec(fab, fab->dq, 0, pg, k, 0));
	return NULL;
}

static const volatile uint8_t *dma_push_multi(const uint32_t *pg, unsigned k)
{
	for (unsigned j = 0; j < k; j++)
		LOST(dma_start(fab, mq[j], pg[j], j, 0));
	for (unsigned j = 0; j < k; j++)
		LOST(dma_poll(mq[j]));
	return NULL;
}

struct method {
	const char *name;
	int write;
	op_fn op;
};

/* Reads run first, because writes overwrite the donor's pattern. */
static const struct method methods[] = {
	{ "local-memcpy",   0, local_memcpy },
	{ "pio-read",       0, pio_read },
	{ "pio-read-nt",    0, pio_read_nt },
	{ "sci-read",       0, sci_read },
	{ "dma-pull",       0, dma_pull },
	{ "dma-pull-wait",  0, dma_pull_wait },
	{ "dma-pull-vec",   0, dma_pull_vec },
	{ "dma-pull-multi", 0, dma_pull_multi },
	{ "remote-push",    0, remote_push },
	{ "pio-write",      1, pio_write },
	{ "pio-write-rb",   1, pio_write_rb },
	{ "dma-push",       1, dma_push },
	{ "dma-push-vec",   1, dma_push_vec },
	{ "dma-push-multi", 1, dma_push_multi },
};

/* A page-out stream: BG_PAGES pages at a time to the donor's spare region. */
static int bg_dma, bg_stop;
static uint64_t bg_bytes;

static void *background(void *cpu)
{
	uint32_t pg[BG_PAGES];

	pin(*(int *)cpu);
	for (unsigned j = 0; j < BG_PAGES; j++)
		pg[j] = fab->npages + j;
	while (!__atomic_load_n(&bg_stop, __ATOMIC_RELAXED)) {
		if (bg_dma) {
			LOST(dma_vec(fab, bgq, LAND_PAGES, pg, BG_PAGES, 0));
		} else {
			for (unsigned j = 0; j < BG_PAGES; j++)
				memcpy((void *)rpage(fab, pg[j]),
				       (const void *)landing(fab, LAND_PAGES + j), PAGE);
			_mm_sfence();
		}
		bg_bytes += BG_PAGES * PAGE;
	}
	return NULL;
}

/* 0..n-1 in a fixed random order, the same for every run. */
static uint32_t *shuffled(unsigned n)
{
	uint32_t *p = malloc(sizeof(*p) * n);

	if (!p)
		err(1, "malloc");
	for (unsigned i = 0; i < n; i++)
		p[i] = i;
	srand(1);
	for (unsigned i = n - 1; i > 0; i--) {
		unsigned j = (unsigned)rand() % (i + 1);
		uint32_t t = p[i];

		p[i] = p[j];
		p[j] = t;
	}
	return p;
}

static unsigned read_back(const uint32_t *perm, size_t written, uint64_t tag)
{
	unsigned bad = 0;

	for (size_t i = 0; i < written && i < fab->npages; i++)
		if (!verify(dma_pull(&perm[i], 1), perm[i], tag))
			bad++;
	return bad;
}

static int run(const struct method *m, uint64_t tag, const uint32_t *perm,
	       unsigned k, unsigned n, uint64_t *lat)
{
	uint32_t pg[MAX_BATCH];
	uint64_t sum = 0;
	size_t next = 0;
	unsigned bad = 0;

	for (unsigned i = 0; i < WARMUP + n; i++) {
		for (unsigned j = 0; j < k; j++)
			pg[j] = perm[next++ % fab->npages];
		if (m->write)
			for (unsigned j = 0; j < k; j++)
				fill(landing(fab, j), pg[j], tag);
		uint64_t t0 = now_ns();
		const volatile uint8_t *dst = m->op(pg, k);
		uint64_t t1 = now_ns();
		if (i >= WARMUP)
			lat[i - WARMUP] = t1 - t0;
		if (!m->write)
			for (unsigned j = 0; j < k; j++)
				if (!verify(dst + PAGE * j, pg[j], 0))
					bad++;
	}
	if (m->write)
		bad += read_back(perm, next, tag);

	for (unsigned i = 0; i < n; i++)
		sum += lat[i];
	sort_u64(lat, n);
	printf("%-15s %3u %6u %8.2f %8.2f %8.2f %8.2f %8.2f %8.2f %8.2f %8.0f %5u\n",
	       m->name, k, n, pct(lat, n, 0), pct(lat, n, 0.5), pct(lat, n, 0.9),
	       pct(lat, n, 0.99), pct(lat, n, 0.999), pct(lat, n, 1),
	       sum / 1000.0 / n, (double)PAGE * k * n / (sum / 1000.0), bad);
	if (show_cdf)
		print_cdf(m->name, lat, n);
	fflush(stdout);
	return bad != 0;
}

static int client(unsigned donor_node, unsigned inst, unsigned pages, unsigned n, unsigned k,
		  int cpu, const char *only, const char *bg)
{
	uint32_t *perm = shuffled(pages);
	uint64_t *lat = malloc(sizeof(*lat) * n), bg_start = 0;
	pthread_t bg_thread;
	int bg_cpu = cpu + 1, failed = 0, rc;

	buf = aligned_alloc(PAGE, MAX_BATCH * PAGE);
	dram = aligned_alloc(PAGE, (size_t)pages * PAGE);
	if (!buf || !dram || !lat)
		err(1, "malloc");
	for (uint64_t pg = 0; pg < pages; pg++)
		fill(dram + (size_t)PAGE * pg, pg, 0);

	fab = fabric_open(donor_node, inst, pages);
	SCI(SCICreateDMAQueue(fab->sd, &dq_wait, ADAPTER, 1, 0, &sci_err));
	SCI(SCICreateDMAQueue(fab->sd, &bgq, ADAPTER, BG_PAGES, 0, &sci_err));
	for (unsigned j = 0; j < MAX_BATCH; j++)
		SCI(SCICreateDMAQueue(fab->sd, &mq[j], ADAPTER, 1, 0, &sci_err));
	if (bg) {
		bg_dma = !strcmp(bg, "dma");
		printf("# background: %s page-out of %u pages at a time on cpu %d\n",
		       bg_dma ? "DMA" : "PIO", BG_PAGES, bg_cpu);
		bg_start = now_ns();
		rc = pthread_create(&bg_thread, NULL, background, &bg_cpu);
		if (rc)
			errx(1, "pthread_create: %s", strerror(rc));
	}

	warm_up();
	printf("%-15s %3s %6s %8s %8s %8s %8s %8s %8s %8s %8s %5s\n", "method", "k",
	       "n", "min", "p50", "p90", "p99", "p99.9", "max", "mean", "MB/s", "bad");
	for (size_t i = 0; i < ARRAY_SIZE(methods); i++) {
		char key[64];

		snprintf(key, sizeof(key), ",%s,", methods[i].name);
		if (only && !strstr(only, key))
			continue;
		/* Tag i + 1 distinguishes each method's writes. */
		failed |= run(&methods[i], i + 1, perm, k, n, lat);
	}

	if (bg) {
		__atomic_store_n(&bg_stop, 1, __ATOMIC_RELAXED);
		pthread_join(bg_thread, NULL);
		printf("# background: %.0f MB/s\n", bg_bytes * 1000.0 / (now_ns() - bg_start));
	}

	SCI(SCIRemoveDMAQueue(bgq, 0, &sci_err));
	for (unsigned j = 0; j < MAX_BATCH; j++)
		SCI(SCIRemoveDMAQueue(mq[j], 0, &sci_err));
	SCI(SCIRemoveDMAQueue(dq_wait, 0, &sci_err));
	if (fabric_close(fab))
		failed = 1;
	free(buf);
	free(dram);
	free(perm);
	free(lat);
	if (failed)
		fprintf(stderr, "pagebench: data verification failed\n");
	return failed;
}

static void check_methods(const char *list)
{
	char copy[512], *save, *name;

	snprintf(copy, sizeof(copy), "%s", list);
	for (name = strtok_r(copy, ",", &save); name; name = strtok_r(NULL, ",", &save)) {
		size_t i = 0;

		while (i < ARRAY_SIZE(methods) && strcmp(methods[i].name, name))
			i++;
		if (i == ARRAY_SIZE(methods))
			errx(1, "no method %s", name);
	}
}

static void usage(void)
{
	fprintf(stderr,
		"usage: pagebench -donor -rn NODE[:INST] [-pages N] [-t SECONDS] [-idle US]\n"
		"       pagebench -client -rn NODE[:INST] [-pages N] [-n OPS] [-b PAGES] [-cpu CPU]\n"
		"                 [-m METHOD,...] [-bg dma|pio] [-cdf]\n");
	exit(2);
}

int main(int argc, char **argv)
{
	static const struct option opts[] = {
		{ "donor",  no_argument,       NULL, 'D' },
		{ "client", no_argument,       NULL, 'C' },
		{ "rn",     required_argument, NULL, 'r' },
		{ "pages",  required_argument, NULL, 'p' },
		{ "n",      required_argument, NULL, 'n' },
		{ "b",      required_argument, NULL, 'b' },
		{ "cpu",    required_argument, NULL, 'c' },
		{ "t",      required_argument, NULL, 't' },
		{ "m",      required_argument, NULL, 'm' },
		{ "bg",     required_argument, NULL, 'g' },
		{ "cdf",    no_argument,       NULL, 'q' },
		{ "idle",   required_argument, NULL, 'i' },
		{ 0 }
	};
	enum { NONE, DONOR, CLIENT } role = NONE;
	unsigned node = 0, inst = 0, pages = 8192, n = 10000, k = 1, timeout_s = DONOR_TIMEOUT;
	const char *bg = NULL;
	char only[512] = "";
	int cpu = 2, opt;

	while ((opt = getopt_long_only(argc, argv, "", opts, NULL)) != -1) {
		switch (opt) {
		case 'D':
			role = DONOR;
			break;
		case 'C':
			role = CLIENT;
			break;
		case 'r':
			if (ntb_peer(optarg, &node, &inst))
				errx(1, "-rn takes NODE or NODE:INST, not %s", optarg);
			break;
		case 'p':
			pages = parse_uint("-pages", optarg);
			break;
		case 'n':
			n = parse_uint("-n", optarg);
			break;
		case 'b':
			k = parse_uint("-b", optarg);
			break;
		case 'c':
			cpu = parse_uint("-cpu", optarg);
			break;
		case 't':
			timeout_s = parse_uint("-t", optarg);
			break;
		case 'm':
			snprintf(only, sizeof(only), ",%s,", optarg);
			break;
		case 'g':
			if (strcmp(optarg, "dma") && strcmp(optarg, "pio"))
				errx(1, "-bg takes dma or pio");
			bg = optarg;
			break;
		case 'q':
			show_cdf = 1;
			break;
		case 'i':
			donor_idle_us = parse_uint("-idle", optarg);
			break;
		default:
			usage();
		}
	}
	if (role == NONE || optind < argc || !node)
		usage();
	if (pages < MAX_BATCH)
		errx(1, "-pages must be at least %d", MAX_BATCH);
	if (!k || k > MAX_BATCH)
		errx(1, "-b must be 1 to %d", MAX_BATCH);
	if (!n)
		errx(1, "-n must be at least 1");
	if (only[0])
		check_methods(only);

	bg_pages = BG_PAGES; /* donor and client must agree on the layout */
	pin(cpu);
	if (role == DONOR)
		return run_donor(node, inst, pages, timeout_s);
	return client(node, inst, pages, n, k, cpu, only[0] ? only : NULL, bg);
}
