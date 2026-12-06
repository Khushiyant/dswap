// SPDX-License-Identifier: Apache-2.0
/*
 * uswap: the dSwap donor, and a client that runs a benchmark. The client's
 * memory region is backed by the donor's memory; swap.c serves its page
 * faults and evicts pages in the background.
 *
 * Every page starts as pattern(page, word, 0). The workload touches every
 * page in order, then does one-word operations on random pages (consecutive
 * with -seq): a read checks that the word belongs to its page, a write
 * increments it. -verify keeps a shadow copy, checks every read against it
 * and every word at the end.
 *
 * -local     run on plain memory with no donor. Under a memory cgroup limit
 *            this measures the kernel's own swap.
 * -sigbus    no handler thread: the faulting thread serves its own fault.
 * -threads N run the measured phase on N application threads.
 * -slots N   (with -sigbus) fetches in flight at once (default: -threads, at
 *            most 8). Needs the donor of this build.
 * -forward   (with -sigbus) send a pure store to a donor page to the donor's
 *            write log instead of fetching it. Increments read first and
 *            never qualify; -store makes writes plain stores. With -threads
 *            each thread writes only its own words.
 * -ring      (NTB, on the donor and the client alike) put pages through a ring
 *            the donor applies to its own memory, which then may exceed the
 *            host's SISCI segment pool; the client's put and flush wait for
 *            the donor's acknowledgement. Not with -forward or -fetch dma.
 * -policy    ghost (default) protects pages refetched soon after eviction;
 *            fifo is plain FIFO.
 * -idle US   the evictor and handler spin this long after their last work
 *            (default 1000; 0 never sleeps), then sleep.
 *
 * Limits: every evicted page is written back, dirty or not; the victim cache
 * holds STAGE_SLOTS pages.
 */
#include <getopt.h>
#include <immintrin.h>
#include <pthread.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <unistd.h>

#ifndef NO_SISCI
#include "fabric.h"
#endif
#include "swap.h"

#define MAX_CPUS 256

static int show_cdf, plain_store, lock_mem;
static unsigned nthreads = 1;

/* Sums over the application's faulting operations, in ns. */
struct paired {
	uint64_t n, lat, deliver, evict, fetch, resume;
};

/*
 * The workload's own arrays. With -local they are locked so the cgroup limit
 * swaps the region, not these. A client has no limit and needs no memlock.
 */
static void *locked_alloc(size_t size)
{
	void *p = calloc(1, size);

	if (!p)
		err(1, "calloc");
	if (lock_mem && mlock(p, size))
		err(1, "mlock");
	return p;
}

static uint64_t *shadow_create(void)
{
	uint64_t *shadow = locked_alloc((size_t)npages * PAGE);

	for (uint32_t p = 0; p < npages; p++)
		for (unsigned w = 0; w < PAGE / 8; w++)
			shadow[(size_t)p * (PAGE / 8) + w] = pattern(p, w, 0);
	return shadow;
}

static uint64_t xorshift(uint64_t *s)
{
	*s ^= *s << 13;
	*s ^= *s >> 7;
	*s ^= *s << 17;
	return *s;
}

static double cpu_seconds(void)
{
	struct rusage ru;

	getrusage(RUSAGE_SELF, &ru);
	return ru.ru_utime.tv_sec + ru.ru_stime.tv_sec + (ru.ru_utime.tv_usec + ru.ru_stime.tv_usec) / 1e6;
}

static long major_faults(void)
{
	struct rusage ru;

	getrusage(RUSAGE_SELF, &ru);
	return ru.ru_majflt;
}

static double us_mean(uint64_t ns, uint64_t n)
{
	return n ? ns / 1000.0 / n : 0;
}

/* b - a for every counter, except lock_max_ns, which is a maximum. */
static struct stats stats_sub(struct stats b, struct stats a)
{
	struct stats d = b;

	for (unsigned i = 0; i < sizeof(d) / 8; i++)
		((uint64_t *)&d)[i] -= ((uint64_t *)&a)[i];
	d.lock_max_ns = b.lock_max_ns;
	return d;
}

static void report(int local, unsigned ops, unsigned writes, uint64_t *lat,
		   uint64_t elapsed, struct stats s, struct paired pr, long majflt,
		   unsigned bad, double cpu, struct fwd_stats f)
{
	sort_u64(lat, ops);
	printf("%-6s %-5s %5u %6u %8u %8u %6u%% %10.0f %7.2f %7.2f %7.2f %7.2f %8.2f %7lu %7lu %7.2f %7.2f %7.2f %7ld %5u %7lu %8.2f %8.2f %8.2f %8.2f %8.2f %6.1f %7lu %7lu %6lu %9.2f %8.2f %10.2f %5.2f %9lu %8lu %9lu %8lu %8lu %8lu %8lu\n",
	       local ? "local" : "uswap", local ? "-" : fetch_dma ? "dma" : "push",
	       local ? 0 : ahead, npages, local ? 0 : max_resident, ops, writes,
	       ops * (double)NSEC_PER_SEC / elapsed, pct(lat, ops, 0.5),
	       pct(lat, ops, 0.9), pct(lat, ops, 0.99), pct(lat, ops, 0.999),
	       pct(lat, ops, 1), (unsigned long)s.faults, (unsigned long)s.fetched,
	       us_mean(s.evict_ns, s.faults), us_mean(s.fetch_ns, s.faults),
	       us_mean(s.map_ns, s.faults),
	       majflt, bad, (unsigned long)pr.n, us_mean(pr.lat, pr.n),
	       us_mean(pr.deliver, pr.n), us_mean(pr.evict, pr.n),
	       us_mean(pr.fetch, pr.n), us_mean(pr.resume, pr.n),
	       100.0 * (s.evict_ns + s.fetch_ns + s.map_ns) / elapsed, (unsigned long)s.victim_hits,
	       (unsigned long)s.inline_evicts, (unsigned long)s.waits,
	       us_mean(s.lock_wait_ns, s.faults), s.lock_max_ns / 1000.0,
	       us_mean(s.fetch_wait_ns, s.faults), cpu, (unsigned long)f.forwarded,
	       (unsigned long)f.fb_notwrite, (unsigned long)f.fb_decode, (unsigned long)f.fb_addr,
	       (unsigned long)f.fb_state, (unsigned long)f.fb_asleep, (unsigned long)f.fb_limit);
	if (show_cdf) {
		char label[32];

		snprintf(label, sizeof(label), local ? "local" : "uswap-%s-%u",
			 fetch_dma ? "dma" : "push", ahead);
		print_cdf(label, lat, ops);
	}
	fflush(stdout);
}

static struct {
	int seq;
	unsigned writes;
	uint64_t *shadow;
	int ready, go;
} job;

struct worker {
	pthread_t thread;
	int cpu;
	unsigned id, ops;
	uint64_t *lat; /* this worker's slice of the latency array */
	struct paired pr;
	unsigned bad;
};

static void *worker(void *arg)
{
	struct worker *w = arg;
	uint64_t rng = 88172645463325252u ^ (w->id * 0x9e3779b97f4a7c15ull);
	struct rec *rec = rec_cur();
	/* The handler's records pair with one application thread only. */
	int pairing = sigbus || nthreads == 1;
	uint64_t seen;

	pin(w->cpu);
	warm_up();
	seen = __atomic_load_n(&rec->seq, __ATOMIC_RELAXED);
	__atomic_fetch_add(&job.ready, 1, __ATOMIC_RELEASE);
	while (!__atomic_load_n(&job.go, __ATOMIC_ACQUIRE))
		_mm_pause();

	for (unsigned i = 0; i < w->ops; i++) {
		uint32_t p = job.seq ? i % npages : xorshift(&rng) % npages;
		unsigned wd = xorshift(&rng) % (PAGE / 8);
		int store = xorshift(&rng) % 100 < job.writes;
		uint64_t sv = 0;
		volatile uint64_t *word;
		uint64_t v = 0, t0, t1, cur;

		if (plain_store && store) {
			/* One writer per word, so final values do not depend on timing. */
			wd = wd - wd % nthreads + w->id;
			if (wd >= PAGE / 8)
				wd = w->id;
			sv = pattern(p, wd, (uint64_t)w->id << 28 | ((i + 1) & 0xfffffff));
		}
		word = (volatile uint64_t *)page_addr(p) + wd;
		t0 = now_ns();
		/* Relaxed atomics compile to plain moves; threads share words. */
		if (plain_store && store) {
			__atomic_store_n(word, sv, __ATOMIC_RELAXED);
		} else if (!store)
			v = __atomic_load_n(word, __ATOMIC_RELAXED);
		else if (nthreads > 1)
			__atomic_fetch_add(word, 1, __ATOMIC_RELAXED);
		else
			*word += 1;
		t1 = now_ns();
		w->lat[i] = t1 - t0;
		cur = __atomic_load_n(&rec->seq, __ATOMIC_ACQUIRE);
		if (pairing && cur != seen &&
		    __atomic_load_n(&rec->page, __ATOMIC_RELAXED) == p) {
			uint64_t rd = __atomic_load_n(&rec->t_read, __ATOMIC_RELAXED);
			uint64_t ev = __atomic_load_n(&rec->t_evicted, __ATOMIC_RELAXED);
			uint64_t fe = __atomic_load_n(&rec->t_fetched, __ATOMIC_RELAXED);

			w->pr.n++;
			w->pr.lat += t1 - t0;
			w->pr.deliver += rd - t0;
			w->pr.evict += ev - rd;
			w->pr.fetch += fe - ev;
			w->pr.resume += t1 - fe;
		}
		seen = cur;
		if (job.shadow) {
			uint64_t *sh = &job.shadow[(size_t)p * (PAGE / 8) + wd];

			if (plain_store && store)
				*sh = sv;
			else if (store && nthreads > 1)
				__atomic_fetch_add(sh, 1, __ATOMIC_RELAXED);
			else if (store)
				(*sh)++;
			/* Threads race: check only the page until the end. */
			else if (nthreads > 1 ? v >> 32 != p : v != *sh)
				w->bad++;
		} else if (!store && v >> 32 != p) {
			w->bad++;
		}
	}
	return NULL;
}

static int workload(int local, unsigned ops, unsigned writes, int seq, int check,
		    const int *cpus)
{
	size_t words = (size_t)npages * (PAGE / 8);
	uint64_t *lat = locked_alloc(sizeof(*lat) * ops);
	uint64_t *shadow = check ? shadow_create() : NULL;
	struct worker *ws = calloc(nthreads, sizeof(*ws));
	struct paired pr = { 0 };
	unsigned bad = 0, off = 0;
	int rc;

	if (!ws)
		err(1, "calloc");
	/* Touch every page once; uswap faults it in. */
	for (uint32_t p = 0; p < npages; p++) {
		if (local)
			fill(page_addr(p), p, 0);
		else if (*(volatile uint64_t *)page_addr(p) != pattern(p, 0, 0))
			bad++;
	}

	job.seq = seq;
	job.writes = writes;
	job.shadow = shadow;
	for (unsigned t = 0; t < nthreads; t++) {
		ws[t].id = t;
		ws[t].cpu = cpus[t];
		ws[t].ops = ops / nthreads + (t < ops % nthreads);
		ws[t].lat = lat + off;
		off += ws[t].ops;
		rc = pthread_create(&ws[t].thread, NULL, worker, &ws[t]);
		if (rc)
			errx(1, "pthread_create: %s", strerror(rc));
	}
	while (__atomic_load_n(&job.ready, __ATOMIC_ACQUIRE) != (int)nthreads)
		usleep(1000);

	stats_reset_max();
	struct stats before = stats_now();
	long majflt = major_faults();
	double cpu0 = cpu_seconds();
	uint64_t start = now_ns();

	__atomic_store_n(&job.go, 1, __ATOMIC_RELEASE);
	for (unsigned t = 0; t < nthreads; t++)
		pthread_join(ws[t].thread, NULL);

	uint64_t elapsed = now_ns() - start;
	struct stats after = stats_now();

	double cpu = cpu_seconds() - cpu0;

	majflt = major_faults() - majflt;
	for (unsigned t = 0; t < nthreads; t++) {
		bad += ws[t].bad;
		pr.n += ws[t].pr.n;
		pr.lat += ws[t].pr.lat;
		pr.deliver += ws[t].pr.deliver;
		pr.evict += ws[t].pr.evict;
		pr.fetch += ws[t].pr.fetch;
		pr.resume += ws[t].pr.resume;
	}
	if (shadow)
		for (size_t i = 0; i < words; i++)
			if (((volatile uint64_t *)region)[i] != shadow[i])
				bad++;

	report(local, ops, writes, lat, elapsed, stats_sub(after, before),
		   pr, majflt, bad, cpu * NSEC_PER_SEC / elapsed, fwd_stats_now());
	free(ws);
	free(shadow);
	free(lat);
	return bad != 0;
}

static void usage(void)
{
	fprintf(stderr,
		"usage: uswap -donor -rn NODE[:INST] | -tcp [:]PORT | -rdma [ADDR:]PORT [-pages N] [-t SECONDS] [-idle US]\n"
		"             [-bw MBIT] (TCP donor only: limit to MBIT Mbit/s, 0 = none; NTB ignores it)\n"
		"             [-ring] (NTB: keep the pages in private memory and take puts through a ring; the client needs -ring too)\n"
		"       uswap -client -rn NODE[:INST] | -tcp HOST:PORT | -rdma HOST:PORT | -file DIR [-pages N] [-resident N] [-fetch push|dma]\n"
		"             [-ahead N] [-reserve N] [-ops N] [-writes PERCENT] [-seq] [-verify] [-cpu CPU]\n"
		"             [-sigbus] [-forward] [-store] [-threads N] [-ring] (NTB; not with -forward or -fetch dma)\n"
		"             [-slots N] [-idle US] [-cdf] [-plugin PATH]...\n"
		"             [-lost-ms MS] [-backup DIR] [-policy ghost|fifo] [-stats DIR] [-stats-sec N]\n"
		"       uswap -local [-pages N] [-ops N] [-writes PERCENT] [-seq] [-verify] [-cpu CPU]\n"
		"             [-threads N] [-cdf] [-stats DIR] [-stats-sec N]\n");
	exit(2);
}

int main(int argc, char **argv)
{
	static const struct option opts[] = {
		{ "donor",    no_argument,       NULL, 'D' },
		{ "client",   no_argument,       NULL, 'C' },
		{ "local",    no_argument,       NULL, 'L' },
		{ "rn",       required_argument, NULL, 'r' },
		{ "file",     required_argument, NULL, 'E' },
		{ "backup",   required_argument, NULL, 'K' },
		{ "tcp",      required_argument, NULL, 'N' },
		{ "rdma",     required_argument, NULL, 'A' },
		{ "pages",    required_argument, NULL, 'p' },
		{ "resident", required_argument, NULL, 'R' },
		{ "fetch",    required_argument, NULL, 'f' },
		{ "ahead",    required_argument, NULL, 'a' },
		{ "reserve",  required_argument, NULL, 'e' },
		{ "ops",      required_argument, NULL, 'o' },
		{ "writes",   required_argument, NULL, 'w' },
		{ "seq",      no_argument,       NULL, 's' },
		{ "verify",   no_argument,       NULL, 'v' },
		{ "cpu",      required_argument, NULL, 'c' },
		{ "t",        required_argument, NULL, 't' },
		{ "cdf",      no_argument,       NULL, 'q' },
		{ "sigbus",   no_argument,       NULL, 'b' },
		{ "threads",  required_argument, NULL, 'T' },
		{ "slots",    required_argument, NULL, 'x' },
		{ "idle",     required_argument, NULL, 'i' },
		{ "policy",   required_argument, NULL, 'P' },
		{ "forward",  no_argument,       NULL, 'F' },
		{ "ring",     no_argument,       NULL, 'g' },
		{ "store",    no_argument,       NULL, 'S' },
		{ "plugin",   required_argument, NULL, 'G' },
		{ "stats",    required_argument, NULL, 'm' },
		{ "stats-sec", required_argument, NULL, 'M' },
		{ "lost-ms",  required_argument, NULL, 'l' },
		{ "bw",       required_argument, NULL, 'B' },
		{ 0 }
	};
	enum { NONE, DONOR, CLIENT, LOCAL } role = NONE;
	const char *node = NULL, *plugin[MAX_PLUGINS], *stats_dir = NULL, *backup_dir = NULL;
	unsigned nplugin = 0;
	unsigned ops = 1000000, writes = 30, timeout_s = DONOR_TIMEOUT, stats_sec = 10;
	int slots_set = 0, forward = 0, seq = 0, check = 0, cpu = 2;
	int handler_cpu, evictor_cpu, reserve_set = 0, failed, opt;
	int app_cpus[MAX_CPUS], used[MAX_CPUS] = { 0 }, ncpu = sysconf(_SC_NPROCESSORS_ONLN), napp = 0;

	swap_timing = 1;
	while ((opt = getopt_long_only(argc, argv, "", opts, NULL)) != -1) {
		switch (opt) {
		case 'D':
			role = DONOR;
			break;
		case 'C':
			role = CLIENT;
			break;
		case 'L':
			role = LOCAL;
			lock_mem = 1;
			break;
		case 'G':
			if (nplugin == MAX_PLUGINS)
				errx(1, "at most %d -plugin", MAX_PLUGINS);
			plugin[nplugin++] = optarg;
			break;
		case 'm':
			stats_dir = optarg;
			break;
		case 'M':
			stats_sec = parse_uint("-stats-sec", optarg);
			break;
		case 'l':
			lost_ms = parse_uint("-lost-ms", optarg);
			break;
		case 'B':
			donor_bw_mbit = parse_uint("-bw", optarg);
			break;
		case 'r':
#ifdef NO_SISCI
			errx(1, "built without SISCI; use -tcp");
#else
			node = optarg;
			tr = &ntb;
			break;
#endif
		case 'N':
			node = optarg;
			tr = &tcp;
			break;
		case 'E':
			node = optarg;
			tr = &file;
			break;
		case 'K':
			backup_dir = optarg;
			break;
		case 'A':
#ifndef HAVE_RDMA
			errx(1, "built without RDMA; use -tcp");
#else
			node = optarg;
			tr = &rdma;
			break;
#endif
		case 'p':
			npages = parse_uint("-pages", optarg);
			break;
		case 'R':
			max_resident = parse_uint("-resident", optarg);
			break;
		case 'f':
			if (strcmp(optarg, "push") && strcmp(optarg, "dma"))
				errx(1, "-fetch takes push or dma");
			fetch_dma = !strcmp(optarg, "dma");
			break;
		case 'a':
			ahead = parse_uint("-ahead", optarg);
			break;
		case 'e':
			reserve = parse_uint("-reserve", optarg);
			reserve_set = 1;
			break;
		case 'o':
			ops = parse_uint("-ops", optarg);
			break;
		case 'w':
			writes = parse_uint("-writes", optarg);
			break;
		case 's':
			seq = 1;
			break;
		case 'v':
			check = 1;
			break;
		case 'c':
			cpu = parse_uint("-cpu", optarg);
			break;
		case 't':
			timeout_s = parse_uint("-t", optarg);
			break;
		case 'q':
			show_cdf = 1;
			break;
		case 'b':
			sigbus = 1;
			break;
		case 'T':
			nthreads = parse_uint("-threads", optarg);
			break;
		case 'x':
			fetch_slots = parse_uint("-slots", optarg);
			slots_set = 1;
			break;
		case 'P':
			if (strcmp(optarg, "fifo") && strcmp(optarg, "ghost"))
				errx(1, "-policy takes fifo or ghost");
			ghost = !strcmp(optarg, "ghost");
			break;
		case 'F':
			forward = 1;
			break;
		case 'S':
			plain_store = 1;
			break;
		case 'g':
			ring_mode = 1;
			break;
		case 'i':
			/* 0: neither the donor nor the client ever sleeps. */
			idle_us = donor_idle_us = parse_uint("-idle", optarg);
			break;
		default:
			usage();
		}
	}
	if (!max_resident)
		max_resident = npages / 4;
	if (role == NONE || optind < argc || (role != LOCAL && !node))
		usage();
	if (npages < MAX_BATCH)
		errx(1, "-pages must be at least %d", MAX_BATCH);
	if (!ahead || ahead > MAX_BATCH)
		errx(1, "-ahead must be 1 to %d", MAX_BATCH);
	if (!reserve_set)
		reserve = ahead > 8 ? 2 * ahead : 16;
	if (max_resident < ahead || max_resident > npages)
		errx(1, "-resident must be %u to %u", ahead, npages);
	if (ncpu > MAX_CPUS)
		ncpu = MAX_CPUS;
	if (!nthreads || nthreads > (unsigned)ncpu)
		errx(1, "-threads must be 1 to %d", ncpu);
	if (seq && nthreads > 1)
		errx(1, "-seq cannot be used with -threads above 1");
	if (sigbus && role != CLIENT)
		errx(1, "-sigbus needs -client");
	if (forward && !(sigbus && role == CLIENT))
		errx(1, "-forward needs -client -sigbus");
	if (ring_mode && (role == LOCAL || strcmp(tr->name, "ntb")))
		errx(1, "-ring needs the NTB transport (-rn)");
	if (ring_mode && forward)
		errx(1, "-ring cannot forward stores: the donor's pages are not in a segment the log could address");
	if (ring_mode && fetch_dma)
		errx(1, "-ring cannot fetch with dma: the donor's pages are in private memory, which the NTB cannot read");
	if (backup_dir && role != CLIENT)
		errx(1, "-backup needs -client");
	if (backup_dir && forward)
		warnx("-backup: write forwarding is off");
	if (role == DONOR && !tr->serve)
		errx(1, "-file has no donor");
	if (stats_dir && role == DONOR)
		errx(1, "-stats needs -client or -local");
	if (slots_set && !sigbus)
		errx(1, "-slots needs -sigbus");
	if (!slots_set) {
		if (!sigbus)
			fetch_slots = 1;
		else if (nthreads < FETCH_SLOTS_MAX)
			fetch_slots = nthreads;
		else
			fetch_slots = FETCH_SLOTS_MAX;
	}
	if (role == CLIENT)
		swap_check(nthreads);
	if (role == CLIENT && reserve && cpu < 1)
		errx(1, "the evictor runs on CPU -cpu minus 1; use -cpu 1 or more, or -reserve 0");
	if (!ops)
		errx(1, "-ops must be at least 1");
	if (writes > 100)
		errx(1, "-writes is a percentage");

	if (role == DONOR) {
		pin(cpu);
		return tr->serve(node, npages, timeout_s);
	}
	if (cpu >= ncpu)
		errx(1, "-cpu must be below %d", ncpu);
	/* Evictor on cpu - 1, handler on cpu + 1, application threads the rest. */
	handler_cpu = cpu + 1;
	evictor_cpu = cpu - 1;
	if (role == CLIENT && reserve)
		used[evictor_cpu] = 1;
	if (role == CLIENT && !sigbus) {
		if (handler_cpu >= ncpu)
			errx(1, "the handler runs on CPU -cpu plus 1, which does not exist; use a lower -cpu or -sigbus");
		used[handler_cpu] = 1;
	}
	for (int c = 0; c < ncpu; c++)
		if (!used[(cpu + c) % ncpu])
			app_cpus[napp++] = (cpu + c) % ncpu;
	if (napp < (int)nthreads)
		errx(1, "-threads %u needs %u free CPUs, but only %d of %d are free", nthreads, nthreads, napp, ncpu);
	pin(cpu);

	region = mmap(NULL, (size_t)PAGE * npages, PROT_READ | PROT_WRITE,
		      MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (region == MAP_FAILED)
		err(1, "mmap");
	/* 4 KiB pages, as the handler uses; failure means no huge pages. */
	madvise(region, (size_t)PAGE * npages, MADV_NOHUGEPAGE);

	printf("%-6s %-5s %5s %6s %8s %8s %7s %10s %7s %7s %7s %7s %8s %7s %7s %7s %7s %7s %7s %5s %7s %8s %8s %8s %8s %8s %6s %7s %7s %6s %9s %8s %10s %5s %9s %8s %9s %8s %8s %8s %8s\n",
	       "mode", "fetch", "ahead", "pages", "resident", "ops", "writes", "ops/s",
	       "p50", "p90", "p99", "p99.9", "max", "faults", "fetched", "evict",
	       "fetch", "map", "majflt", "bad", "pairs", "pair_lat", "deliver",
	       "p_evict", "p_fetch", "resume", "busy%", "victim", "inline", "waits",
	       "lock_wait", "lock_max", "fetch_wait", "cpu", "fwd", "fb_nw", "fb_dec", "fb_addr", "fb_state",
	       "fb_sleep", "fb_limit");
	if (role == LOCAL) {
		if (stats_dir)
			prom_start(stats_dir, stats_sec, "local");
		failed = workload(1, ops, writes, seq, check, app_cpus);
		prom_stop();
		return failed;
	}

	/*
	 * Plugins first: one may wrap the transport, and the metrics hooks must
	 * be known before the writer thread starts.
	 */
	const char *tname = tr->name;

	for (unsigned i = 0; i < nplugin; i++)
		swap_plugin(plugin[i]);
	if (backup_dir)
		swap_backup(backup_dir); /* outermost */
	if (stats_dir)
		prom_start(stats_dir, stats_sec, tname);
	tr_conn = tr->open(node, npages);
	swap_forward(forward);
	swap_start(handler_cpu, evictor_cpu);
	failed = workload(0, ops, writes, seq, check, app_cpus);
	prom_stop();
	swap_stop();
	munmap(region, (size_t)PAGE * npages);
	tr->close(tr_conn);
	return failed;
}
