// SPDX-License-Identifier: Apache-2.0
/*
 * apps: application kernels for exercising uswap on real access patterns.
 * Each kernel keeps its large data in a few malloc/calloc calls, so a preload
 * library can redirect them into a swapped region, and (except io) never
 * hands that memory to a system call.
 *
 *   sort      qsort of random uint64.
 *   kmeans    10 iterations of Lloyd's algorithm on 16-float points, 16
 *             clusters; sequential sweeps.
 *   kv        open-addressing hash table, one 64-byte line per entry, 70%
 *             full, then a 90/10 get/set stream on Zipf(0.99) keys (-uniform
 *             for uniform keys); a memcached stand-in.
 *   bfs       BFS from 8 sources on an undirected R-MAT graph in CSR.
 *   pagerank  10 iterations of pull-based PageRank on the same graph.
 *   io        big buffers through a file, a pipe and a socket pair, with
 *             madvise and mremap, every byte checked (-mb 4 or more).
 *
 * All data derives from -seed via xorshift and nothing depends on timing or
 * addresses, so the checksum is the same on every run with the same -mb and
 * -seed: a run under uswap must match one on plain memory.
 *
 * Output is a header and one result line: kernel, MiB requested, MiB in big
 * buffers, setup and kernel seconds, kernel operations, operations per
 * second, checksum, major faults and CPU seconds over the kernel phase, and
 * p50, p99, p99.9 op latency in us (kv -lat; "-" otherwise). Only the kernel
 * phase is timed. kv -ops N sets the stream length; kv -lat records every op
 * in a static histogram, so nothing lands in a swapped region.
 */
#define _GNU_SOURCE
#include <err.h>
#include <errno.h>
#include <float.h>
#include <fcntl.h>
#include <getopt.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

#define MIB            (1ULL << 20)
#define DEFAULT_MB     48
#define MAX_MB         65536

#define KM_DIM         16
#define KM_K           16
#define KM_ITERS       10
#define KV_OPS_PER_KEY 128 /* stream length, in gets and sets per key */
#define KV_THETA       0.99
#define BFS_SOURCES    8
#define PR_ITERS       10
#define PR_DAMPING     0.85
#define DEGREE         16 /* average degree: entries per vertex in the CSR */
#define UNSEEN         UINT32_MAX

struct result {
	double alloc_mb, setup_s, kernel_s;
	uint64_t ops, sum;
};

static uint64_t big_bytes;
static double lat_us[3]; /* kv -lat: p50, p99, p99.9 */
static uint64_t kv_ops; /* 0: nkeys * KV_OPS_PER_KEY */
static int check, uniform, lat;

static uint64_t ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

static double now(void)
{
	return ns() * 1e-9;
}

/* Major faults and CPU seconds, summed over the kernel phase(s). */
static struct rusage ru0;
static double kcpu;
static long kflt;

static double cpu(const struct rusage *u)
{
	return u->ru_utime.tv_sec + u->ru_utime.tv_usec * 1e-6 +
	       u->ru_stime.tv_sec + u->ru_stime.tv_usec * 1e-6;
}

static double kbegin(void)
{
	getrusage(RUSAGE_SELF, &ru0);
	return now();
}

static double kend(void)
{
	struct rusage u;
	double t = now();

	getrusage(RUSAGE_SELF, &u);
	kcpu += cpu(&u) - cpu(&ru0);
	kflt += u.ru_majflt - ru0.ru_majflt;
	return t;
}

/* All large allocations go through here. */
static void *big(size_t bytes, int zero)
{
	void *p = zero ? calloc(1, bytes) : malloc(bytes);

	if (!p)
		err(1, "cannot allocate %zu MiB", bytes >> 20);
	big_bytes += bytes;
	return p;
}

static void fail(const char *what)
{
	errx(1, "check failed: %s", what);
}

/* splitmix64's finalizer: a bijection on 64 bits with mix64(0) == 0. */
static uint64_t mix64(uint64_t x)
{
	x ^= x >> 30;
	x *= 0xbf58476d1ce4e5b9ULL;
	x ^= x >> 27;
	x *= 0x94d049bb133111ebULL;
	x ^= x >> 31;
	return x;
}

static uint64_t seed_rng(uint64_t seed, uint64_t stream)
{
	uint64_t s = mix64(seed + stream * 0x9e3779b97f4a7c15ULL);

	return s ? s : 1;
}

/* xorshift64* */
static uint64_t next(uint64_t *s)
{
	*s ^= *s >> 12;
	*s ^= *s << 25;
	*s ^= *s >> 27;
	return *s * 0x2545f4914f6cdd1dULL;
}

/* Uniform in [0, n) for n below 2^32, by multiplication. */
static uint32_t below(uint64_t *s, uint32_t n)
{
	return (uint64_t)(uint32_t)(next(s) >> 32) * n >> 32;
}

/* Uniform float in [0, 1), exact. */
static float unit(uint64_t *s)
{
	return (next(s) >> 40) * (1.0f / 16777216.0f);
}

/* sort */

static int cmp_u64(const void *a, const void *b)
{
	uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;

	return x < y ? -1 : x > y;
}

static void run_sort(uint64_t seed, size_t mb, struct result *r)
{
	size_t n = mb * MIB / 8, i;
	uint64_t *a, rng = seed_rng(seed, 1), sum = 0, xor = 0, h = 0;
	double t0 = now(), t1, t2;

	a = big(n * 8, 0);
	for (i = 0; i < n; i++) {
		a[i] = next(&rng);
		sum += a[i];
		xor ^= a[i];
	}
	t1 = kbegin();
	qsort(a, n, 8, cmp_u64);
	t2 = kend();
	for (i = 0; i < n; i++)
		h = mix64(h + a[i]);
	if (check) {
		for (i = 1; i < n; i++)
			if (a[i - 1] > a[i])
				fail("array is not sorted");
		for (i = 0; i < n; i++)
			sum -= a[i], xor ^= a[i];
		if (sum || xor)
			fail("sort changed the multiset (sum or xor differs)");
	}
	free(a);
	*r = (struct result){ 0, t1 - t0, t2 - t1, n, h };
}

/* kmeans */

static double sse(const float *p, size_t n, float (*c)[KM_DIM])
{
	double total = 0;
	size_t i;
	int k, j;

	for (i = 0; i < n; i++) {
		double best = DBL_MAX;

		for (k = 0; k < KM_K; k++) {
			double d = 0;

			for (j = 0; j < KM_DIM; j++) {
				double t = (double)p[i * KM_DIM + j] - c[k][j];

				d += t * t;
			}
			if (d < best)
				best = d;
		}
		total += best;
	}
	return total;
}

static void run_kmeans(uint64_t seed, size_t mb, struct result *r)
{
	size_t n = mb * MIB / (KM_DIM * 4), i;
	float *p, ctr[KM_K][KM_DIM], cent[KM_K][KM_DIM], first[KM_K][KM_DIM];
	double sum[KM_K][KM_DIM], sse0 = 0;
	uint64_t rng = seed_rng(seed, 2), cnt[KM_K], h = 0;
	double t0 = now(), t1, t2;
	int it, j, k;

	if (n < KM_K)
		errx(1, "kmeans needs at least %d points", KM_K);
	p = big(n * KM_DIM * 4, 0);
	for (k = 0; k < KM_K; k++)
		for (j = 0; j < KM_DIM; j++)
			ctr[k][j] = unit(&rng) * 8.0f;
	for (i = 0; i < n; i++) {
		k = below(&rng, KM_K);
		for (j = 0; j < KM_DIM; j++)
			p[i * KM_DIM + j] = ctr[k][j] + (unit(&rng) - 0.5f) * 2.0f;
	}
	t1 = kbegin();
	for (k = 0; k < KM_K; k++)
		memcpy(cent[k], p + (n / KM_K * k) * KM_DIM, sizeof(cent[k]));
	memcpy(first, cent, sizeof(first));
	for (it = 0; it < KM_ITERS; it++) {
		memset(sum, 0, sizeof(sum));
		memset(cnt, 0, sizeof(cnt));
		for (i = 0; i < n; i++) {
			const float *x = p + i * KM_DIM;
			float bd = FLT_MAX;
			int best = 0;

			for (k = 0; k < KM_K; k++) {
				float d = 0;

				for (j = 0; j < KM_DIM; j++) {
					float t = x[j] - cent[k][j];

					d += t * t;
				}
				if (d < bd) {
					bd = d;
					best = k;
				}
			}
			cnt[best]++;
			for (j = 0; j < KM_DIM; j++)
				sum[best][j] += x[j];
		}
		for (k = 0; k < KM_K; k++)
			if (cnt[k])
				for (j = 0; j < KM_DIM; j++)
					cent[k][j] = (float)(sum[k][j] / cnt[k]);
	}
	t2 = kend();
	for (k = 0; k < KM_K; k++) {
		h = mix64(h + cnt[k]);
		for (j = 0; j < KM_DIM; j++)
			h = mix64(h + (uint64_t)(int64_t)floor(cent[k][j] * 4096.0 + 0.5));
	}
	if (check) {
		uint64_t total = 0;

		for (k = 0; k < KM_K; k++)
			total += cnt[k];
		if (total != n)
			fail("cluster sizes do not add up to the point count");
		sse0 = sse(p, n, first);
		if (!(sse(p, n, cent) < sse0))
			fail("k-means did not reduce the squared error");
	}
	free(p);
	*r = (struct result){ 0, t1 - t0, t2 - t1, (uint64_t)n * KM_ITERS, h };
}

/* kv */

/* YCSB's ZipfianGenerator. */
struct zipf {
	uint64_t n;
	double zetan, eta, zeta2;
};

static void zipf_init(struct zipf *z, uint64_t n)
{
	uint64_t i;

	z->n = n;
	z->zetan = 0;
	for (i = 1; i <= n; i++)
		z->zetan += 1 / pow(i, KV_THETA);
	z->zeta2 = 1 + pow(0.5, KV_THETA);
	z->eta = (1 - pow(2.0 / n, 1 - KV_THETA)) / (1 - z->zeta2 / z->zetan);
}

static uint64_t zipf_next(const struct zipf *z, uint64_t *s)
{
	double u = (next(s) >> 11) * (1.0 / 9007199254740992.0), uz = u * z->zetan;
	uint64_t i;

	if (uz < 1)
		return 0;
	if (uz < z->zeta2)
		return 1;
	i = (uint64_t)(z->n * pow(z->eta * u - z->eta + 1, 1 / (1 - KV_THETA)));
	return i < z->n ? i : z->n - 1;
}

/*
 * Op latency histogram: 32 linear buckets per power of two of ns, at most 3.1%
 * wide. Values of 2^27 ns or more land in the last bucket.
 */
#define HIST_SUB 32
#define HIST_N   (23 * HIST_SUB)
static uint32_t hist[HIST_N];

static void hist_add(uint64_t v)
{
	int e = v < HIST_SUB ? 0 : 63 - __builtin_clzll(v) - 4;
	uint64_t i = e ? (uint64_t)e * HIST_SUB + ((v >> (e - 1)) & (HIST_SUB - 1)) : v;

	hist[i < HIST_N ? i : HIST_N - 1]++;
}

/* Midpoint of the bucket holding the q-quantile of n samples, in us. */
static double hist_pct(uint64_t n, double q)
{
	uint64_t want = (uint64_t)ceil(q * n), cum = 0, i = 0;
	int e;

	if (!n)
		return 0;
	while (i < HIST_N - 1 && (cum += hist[i]) < want)
		i++;
	e = i / HIST_SUB;
	if (!e)
		return (i + 0.5) * 1e-3;
	return ((HIST_SUB + i % HIST_SUB + 0.5) * (double)(1ULL << (e - 1))) * 1e-3;
}

struct entry {
	uint64_t key; /* 0: empty */
	uint64_t v[7];
};

_Static_assert(sizeof(struct entry) == 64, "an entry is one cache line");

/* Value words are determined by the key and the stamp in v[0]. */
static void put_value(struct entry *e, uint64_t stamp)
{
	int j;

	e->v[0] = stamp;
	for (j = 1; j < 7; j++)
		e->v[j] = mix64(e->key + stamp * 0x9e3779b97f4a7c15ULL + j);
}

static struct entry *find(struct entry *tab, uint32_t nslots, uint64_t key)
{
	uint32_t i = (uint64_t)(uint32_t)(key >> 32) * nslots >> 32;

	while (tab[i].key && tab[i].key != key)
		i = i + 1 == nslots ? 0 : i + 1;
	return &tab[i];
}

static void run_kv(uint64_t seed, size_t mb, struct result *r)
{
	uint64_t nslots = mb * MIB / 64, nkeys = nslots / 10 * 7, ops, salt, i;
	uint64_t rng = seed_rng(seed, 3), acc = 0, h = 0;
	struct entry *tab;
	struct zipf z = { 0 };
	void *raw;
	double t0 = now(), t1, t2;
	int j, timed = lat;

	if (nslots >= UINT32_MAX)
		errx(1, "-mb is too large for the key-value table");
	ops = kv_ops ? kv_ops : nkeys * KV_OPS_PER_KEY;
	salt = next(&rng) << 32; /* in the top half, so keys are never 0 */
#define KEY(rank) mix64(salt + (rank) + 1)
	raw = big(nslots * 64 + 64, 1);
	tab = (struct entry *)(((uintptr_t)raw + 63) & ~(uintptr_t)63);
	for (i = 0; i < nkeys; i++) {
		struct entry *e = find(tab, nslots, KEY(i));

		if (e->key)
			errx(1, "kv: duplicate key");
		e->key = KEY(i);
		put_value(e, 0);
	}
	if (!uniform)
		zipf_init(&z, nkeys);
	t1 = kbegin();
	for (i = 0; i < ops; i++) {
		uint64_t rank = uniform ? below(&rng, nkeys) : zipf_next(&z, &rng);
		uint64_t t = timed ? ns() : 0;
		struct entry *e = find(tab, nslots, KEY(rank));

		if ((next(&rng) >> 40) % 10 == 0) {
			put_value(e, i + 1);
		} else {
			uint64_t x = 0;

			for (j = 0; j < 7; j++)
				x ^= e->v[j];
			acc = mix64(acc + x);
		}
		if (timed)
			hist_add(ns() - t);
	}
	t2 = kend();
	h = acc;
	for (i = 0; i < nslots; i++) {
		h = mix64(h + tab[i].key);
		for (j = 0; j < 7; j++)
			h = mix64(h + tab[i].v[j]);
	}
	if (check) {
		uint64_t used = 0;

		for (i = 0; i < nkeys; i++)
			if (!find(tab, nslots, KEY(i))->key)
				fail("an inserted key is missing");
		for (i = 0; i < nslots; i++) {
			struct entry t = tab[i];

			if (!t.key)
				continue;
			used++;
			for (j = 1; j < 7; j++)
				if (t.v[j] != mix64(t.key + t.v[0] * 0x9e3779b97f4a7c15ULL + j))
					fail("a value is torn or corrupt");
		}
		if (used != nkeys)
			fail("the table does not hold exactly the inserted keys");
	}
#undef KEY
	free(raw);
	*r = (struct result){ 0, t1 - t0, t2 - t1, ops, h };
	if (timed)
		for (j = 0; j < 3; j++)
			lat_us[j] = hist_pct(ops, (double[]){ 0.5, 0.99, 0.999 }[j]);
}

/* The graph, for bfs and pagerank. */

#define RMAT_A ((uint32_t)(0.57 * 4294967296.0))
#define RMAT_B ((uint32_t)(0.76 * 4294967296.0))
#define RMAT_C ((uint32_t)(0.95 * 4294967296.0))

struct graph {
	uint32_t n, *off, *adj, *w1, *w2; /* w1 and w2: n words of scratch each */
};

static uint64_t gcd(uint64_t a, uint64_t b)
{
	return b ? gcd(b, a % b) : a;
}

/*
 * Edge e of the stream: an R-MAT draw over the next power of two, resampled
 * until both ends are below n and differ, then relabelled by a bijection
 * (u * a + b) mod n so hubs are not clustered at low ids.
 */
struct edgegen {
	uint64_t rng, a, b, n;
	int scale;
};

static void edge_next(struct edgegen *g, uint32_t *src, uint32_t *dst)
{
	uint64_t u, v;
	int l;

	do {
		u = v = 0;
		for (l = 0; l < g->scale; l++) {
			uint32_t x = next(&g->rng) >> 32;

			u <<= 1;
			v <<= 1;
			if (x >= RMAT_C) {
				u |= 1;
				v |= 1;
			} else if (x >= RMAT_B) {
				u |= 1;
			} else if (x >= RMAT_A) {
				v |= 1;
			}
		}
	} while (u >= g->n || v >= g->n || u == v);
	*src = (u * g->a + g->b) % g->n;
	*dst = (v * g->a + g->b) % g->n;
}

static void graph_build(struct graph *g, uint64_t seed, size_t mb)
{
	uint64_t n = (mb * MIB - 4) / (4 * (DEGREE + 3)), pairs, e, rng = seed_rng(seed, 4);
	struct edgegen gen = { .n = n };
	uint32_t u, v, i;

	if (n < 2 || n * DEGREE >= UINT32_MAX)
		errx(1, "-mb is out of range for the graph");
	g->n = n;
	pairs = n * DEGREE / 2;
	while ((1ULL << gen.scale) < n)
		gen.scale++;
	gen.a = n / 3 + next(&rng) % (n / 3);
	while (gcd(gen.a, n) != 1)
		gen.a++;
	gen.b = next(&rng) % n;
	gen.rng = next(&rng) | 1;
	g->off = big((n + 1) * 4, 1);
	g->w1 = big(n * 4, 1);
	g->w2 = big(n * 4, 1);
	rng = gen.rng;
	for (e = 0; e < pairs; e++) { /* pass 1: degrees */
		edge_next(&gen, &u, &v);
		g->off[u + 1]++;
		g->off[v + 1]++;
	}
	for (i = 0; i < n; i++)
		g->off[i + 1] += g->off[i];
	if (g->off[n] != pairs * 2)
		errx(1, "graph: edge count mismatch");
	g->adj = big(pairs * 2 * 4, 0);
	gen.rng = rng; /* pass 2: the same edges, placed */
	for (e = 0; e < pairs; e++) {
		edge_next(&gen, &u, &v);
		g->adj[g->off[u] + g->w1[u]++] = v;
		g->adj[g->off[v] + g->w1[v]++] = u;
	}
	memset(g->w1, 0, n * 4);
}

static void run_bfs(uint64_t seed, size_t mb, struct result *r)
{
	struct graph g;
	uint32_t *depth, *queue, n, s, v, head, tail, src;
	uint64_t rng = seed_rng(seed, 5), h = 0, ops = 0, e;
	double t0 = now(), t1, tk = 0, ta;
	int si;

	graph_build(&g, seed, mb);
	n = g.n;
	depth = g.w1;
	queue = g.w2;
	t1 = now();
	for (si = 0; si < BFS_SOURCES; si++) {
		do
			src = below(&rng, n);
		while (g.off[src] == g.off[src + 1]);
		ta = kbegin();
		memset(depth, 0xff, n * 4);
		depth[src] = 0;
		queue[0] = src;
		for (head = 0, tail = 1; head < tail;) {
			s = queue[head++];
			for (e = g.off[s]; e < g.off[s + 1]; e++) {
				v = g.adj[e];
				if (depth[v] == UNSEEN) {
					depth[v] = depth[s] + 1;
					queue[tail++] = v;
				}
			}
			ops += g.off[s + 1] - g.off[s];
		}
		tk += kend() - ta;
		for (v = 0; v < n; v++)
			h = mix64(h + depth[v]);
		h = mix64(h + tail);
		if (check)
			for (v = 0; v < n; v++) {
				int parent = depth[v] == 0 && v == src;

				if ((depth[v] == 0) != (v == src))
					fail("only the source has depth 0");
				for (e = g.off[v]; e < g.off[v + 1]; e++) {
					uint32_t d = depth[g.adj[e]];

					if ((d == UNSEEN) != (depth[v] == UNSEEN))
						fail("a neighbour is reached and its vertex is not");
					if (d != UNSEEN && (d > depth[v] + 1 || d + 1 < depth[v]))
						fail("depths of neighbours differ by more than one");
					parent |= depth[v] != UNSEEN && d + 1 == depth[v];
				}
				if (depth[v] == UNSEEN)
					parent = 1;
				if (!parent)
					fail("a vertex has no parent one level up");
			}
	}
	free(g.off);
	free(g.adj);
	free(g.w1);
	free(g.w2);
	*r = (struct result){ 0, t1 - t0, tk, ops, h };
}

static void run_pagerank(uint64_t seed, size_t mb, struct result *r)
{
	struct graph g;
	float *rank, *contrib;
	uint32_t n, u, v, d;
	uint64_t h = 0, e, ops;
	double t0 = now(), t1, t2, base, dangling, s, total = 0;
	int it;

	graph_build(&g, seed, mb);
	n = g.n;
	rank = (float *)g.w1;
	contrib = (float *)g.w2;
	for (v = 0; v < n; v++)
		rank[v] = 1.0f / n;
	ops = (uint64_t)g.off[n] * PR_ITERS;
	t1 = kbegin();
	for (it = 0; it < PR_ITERS; it++) {
		dangling = 0;
		for (u = 0; u < n; u++) {
			d = g.off[u + 1] - g.off[u];
			contrib[u] = d ? rank[u] / (float)d : 0.0f;
			if (!d)
				dangling += rank[u];
		}
		base = (1 - PR_DAMPING) / n + PR_DAMPING * dangling / n;
		for (v = 0; v < n; v++) {
			for (s = 0, e = g.off[v]; e < g.off[v + 1]; e++)
				s += contrib[g.adj[e]];
			rank[v] = (float)(base + PR_DAMPING * s);
		}
	}
	t2 = kend();
	for (v = 0; v < n; v++) {
		h = mix64(h + (uint64_t)floor(rank[v] * (double)n * 4096.0 + 0.5));
		total += rank[v];
	}
	if (check) {
		if (fabs(total - 1) > 1e-4)
			fail("ranks do not sum to 1");
		for (v = 0; v < n; v++)
			if (rank[v] < 0.999 * (1 - PR_DAMPING) / n)
				fail("a rank is below the teleport floor");
	}
	free(g.off);
	free(g.adj);
	free(g.w1);
	free(g.w2);
	*r = (struct result){ 0, t1 - t0, t2 - t1, ops, h };
}

/*
 * io: malloc'd and mmap'd buffers go through a file, a pipe and a socket pair
 * with the write family on one side and the read family on the other, at odd
 * offsets and lengths. Every byte that arrives is checked, as is every byte
 * that must stay untouched. Then madvise(MADV_DONTNEED), mremap, munmap and
 * mprotect are checked on mmap'd blocks. Under libuswap.so the system calls
 * see pages that may be evicted; this needs USWAP_THREADS=2, since a writer
 * thread feeds the pipe and the socket.
 */

#define IO_PG 4096

enum { W_WRITE, W_WRITEV, W_SEND, W_SENDMSG, W_PWRITE, W_FWRITE };
enum { R_READ, R_READV, R_RECV, R_RECVMSG, R_PREAD, R_FREAD };
enum { T_FILE, T_PIPE, T_SOCK };

static const char *io_case;
static uint64_t io_sum = 0xcbf29ce484222325ULL;

static uint8_t pat(uint64_t seed, size_t i)
{
	return mix64(seed + (i >> 3)) >> ((i & 7) * 8);
}

static void *io_map(size_t bytes)
{
	void *p = mmap(NULL, bytes, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);

	if (p == MAP_FAILED)
		err(1, "mmap of %zu KiB", bytes >> 10);
	return p;
}

/* dst[off, off+len) must hold pat(seed, so + j); the rest must be 0xa5. */
static void io_verify(const uint8_t *dst, size_t size, size_t off, size_t len, uint64_t seed, size_t so)
{
	for (size_t i = 0; i < size; i++) {
		int in = i >= off && i < off + len;
		uint8_t want = in ? pat(seed, so + i - off) : 0xa5;

		if (dst[i] != want)
			errx(1, "check failed: io %s: byte %zu is %02x, want %02x", io_case, i, dst[i], want);
		if (in)
			io_sum = (io_sum ^ dst[i]) * 0x100000001b3ULL;
	}
}

static void io_write(int fd, FILE *f, int how, const uint8_t *p, size_t len)
{
	for (size_t done = 0; done < len;) {
		size_t n = len - done, a = n > 5000 ? 5000 : n, b;
		struct iovec iov[3];
		struct msghdr mh = { .msg_iov = iov, .msg_iovlen = 3 };
		ssize_t r = -1;

		b = n - a > 3 * IO_PG + 13 ? 3 * IO_PG + 13 : n - a;
		iov[0] = (struct iovec){ (void *)(p + done), a };
		iov[1] = (struct iovec){ (void *)(p + done + a), b };
		iov[2] = (struct iovec){ (void *)(p + done + a + b), n - a - b };
		switch (how) {
		case W_WRITE:
			r = write(fd, p + done, n);
			break;
		case W_PWRITE:
			r = pwrite(fd, p + done, n > MIB ? MIB : n, done);
			break;
		case W_SEND:
			r = send(fd, p + done, n, 0);
			break;
		case W_WRITEV:
			r = writev(fd, iov, 3);
			break;
		case W_SENDMSG:
			r = sendmsg(fd, &mh, 0);
			break;
		case W_FWRITE:
			r = fwrite(p + done, 1, n, f) == n ? (ssize_t)n : -1;
			break;
		}
		if (r < 0)
			err(1, "io %s: write side", io_case);
		done += r;
	}
	if (f && fflush(f))
		err(1, "io %s: fflush", io_case);
}

static void io_read(int fd, FILE *f, int how, uint8_t *p, size_t len)
{
	for (size_t done = 0; done < len;) {
		size_t n = len - done, a = n > 100 ? 100 : n, b;
		struct iovec iov[3];
		struct msghdr mh = { .msg_iov = iov, .msg_iovlen = 3 };
		ssize_t r = -1;

		b = n - a > 2 * IO_PG - 7 ? 2 * IO_PG - 7 : n - a;
		iov[0] = (struct iovec){ p + done, a };
		iov[1] = (struct iovec){ p + done + a, b };
		iov[2] = (struct iovec){ p + done + a + b, n - a - b };
		switch (how) {
		case R_READ:
			r = read(fd, p + done, n);
			break;
		case R_PREAD:
			r = pread(fd, p + done, n > MIB ? MIB : n, done);
			break;
		case R_RECV:
			r = recv(fd, p + done, n, 0);
			break;
		case R_READV:
			r = readv(fd, iov, 3);
			break;
		case R_RECVMSG:
			r = recvmsg(fd, &mh, 0);
			break;
		case R_FREAD:
			r = fread(p + done, 1, n, f) == n ? (ssize_t)n : -1;
			break;
		}
		if (r < 0)
			err(1, "io %s: read side", io_case);
		if (!r)
			errx(1, "check failed: io %s: end of data after %zu of %zu bytes", io_case, done, len);
		done += r;
	}
}

struct io_feed {
	int fd, how;
	const uint8_t *src;
	size_t len;
};

static void *io_feeder(void *arg)
{
	struct io_feed *w = arg;

	io_write(w->fd, NULL, w->how, w->src, w->len);
	close(w->fd);
	return NULL;
}

static void run_io(uint64_t seed, size_t mb, struct result *r)
{
	static const struct {
		const char *name;
		int transport, w, r;
	} cases[] = {
		{ "file write/read", T_FILE, W_WRITE, R_READ },
		{ "file pwrite/pread", T_FILE, W_PWRITE, R_PREAD },
		{ "file writev/readv", T_FILE, W_WRITEV, R_READV },
		{ "file fwrite/fread", T_FILE, W_FWRITE, R_FREAD },
		{ "pipe write/read", T_PIPE, W_WRITE, R_READ },
		{ "pipe writev/readv", T_PIPE, W_WRITEV, R_READV },
		{ "socket send/recv", T_SOCK, W_SEND, R_RECV },
		{ "socket sendmsg/recvmsg", T_SOCK, W_SENDMSG, R_RECVMSG },
		{ "socket write/read", T_SOCK, W_WRITE, R_READ },
	};
	size_t B = mb * MIB / 4, so = 61, off = 1000, len, i, k, P = IO_PG;
	uint8_t *src[2], *dst[2], *x, *m;
	uint64_t sseed[2] = { mix64(seed * 2 + 1), mix64(seed * 2 + 2) };
	double t0 = now(), t1, t2;
	uint64_t moved = 0;

	if (mb < 4)
		errx(1, "io needs -mb 4 or more");
	len = B - 5000;
	src[0] = big(B, 0);
	dst[0] = big(B, 0);
	src[1] = io_map(B);
	dst[1] = io_map(B);
	big_bytes += 2 * B;
	for (k = 0; k < 2; k++)
		for (i = 0; i < B; i++)
			src[k][i] = pat(sseed[k], i);
	t1 = kbegin();
	for (k = 0; k < sizeof(cases) / sizeof(*cases); k++) {
		int s = k & 1, d = k >> 1 & 1, fds[2];
		uint8_t *buf = dst[d];
		FILE *f = NULL;

		io_case = cases[k].name;
		memset(buf, 0xa5, B);
		if (cases[k].transport == T_FILE) {
			char path[] = "/tmp/apps-io-XXXXXX";

			fds[0] = mkstemp(path);
			if (fds[0] < 0)
				err(1, "mkstemp");
			unlink(path);
			if (cases[k].w == W_FWRITE && !(f = fdopen(fds[0], "w+")))
				err(1, "fdopen");
			io_write(fds[0], f, cases[k].w, src[s] + so, len);
			if (f)
				rewind(f);
			else if (lseek(fds[0], 0, SEEK_SET))
				err(1, "lseek");
			io_read(fds[0], f, cases[k].r, buf + off, len);
			f ? fclose(f) : close(fds[0]);
		} else {
			pthread_t th;
			struct io_feed w = { 0, cases[k].w, src[s] + so, len };
			int e;

			if (cases[k].transport == T_PIPE ? pipe(fds) : socketpair(AF_UNIX, SOCK_STREAM, 0, fds))
				err(1, "pipe or socketpair");
			w.fd = fds[cases[k].transport == T_PIPE ? 1 : 0];
			if ((e = pthread_create(&th, NULL, io_feeder, &w)))
				errx(1, "pthread_create: %s", strerror(e));
			io_read(fds[cases[k].transport == T_PIPE ? 0 : 1], NULL, cases[k].r, buf + off, len);
			pthread_join(th, NULL);
			close(fds[cases[k].transport == T_PIPE ? 0 : 1]);
		}
		io_verify(buf, B, off, len, sseed[s], so);
		moved += len;
	}

	/* MADV_DONTNEED leaves zeros, in whole pages only. */
	io_case = "madvise";
	x = dst[1];
	memset(x, 0xff, B);
	if (madvise(x + 5 * P, 100 * P, MADV_DONTNEED) || madvise(x + 120 * P, 3 * P + 1, MADV_DONTNEED))
		err(1, "madvise(MADV_DONTNEED)");
	if (madvise(x + 200 * P, 10 * P, MADV_FREE))
		err(1, "madvise(MADV_FREE)");
	for (i = 0; i < B; i++) {
		int zero = (i >= 5 * P && i < 105 * P) || (i >= 120 * P && i < 124 * P);

		if (x[i] != (zero ? 0 : 0xff))
			errx(1, "check failed: madvise: byte %zu is %02x after MADV_DONTNEED", i, x[i]);
		io_sum = (io_sum ^ x[i]) * 0x100000001b3ULL;
	}
	if (mprotect(x, B, PROT_READ | PROT_WRITE))
		err(1, "mprotect");

	/* mremap keeps contents and zero-fills beyond; munmap succeeds. */
	io_case = "mremap";
	m = io_map(128 << 10);
	for (i = 0; i < 128 << 10; i++)
		m[i] = pat(7, i);
	m = mremap(m, 128 << 10, 512 << 10, MREMAP_MAYMOVE);
	if (m == MAP_FAILED)
		err(1, "mremap");
	for (i = 0; i < 512 << 10; i++) {
		uint8_t want = i < 128 << 10 ? pat(7, i) : 0;

		if (m[i] != want)
			errx(1, "check failed: mremap: byte %zu is %02x, want %02x", i, m[i], want);
		io_sum = (io_sum ^ m[i]) * 0x100000001b3ULL;
		m[i] = 0x5a;
	}
	if (munmap(m, 512 << 10))
		err(1, "munmap");
	m = io_map(16 << 10); /* below USWAP_MMAP_MIN: stays with the kernel */
	memset(m, 1, 16 << 10);
	if (munmap(m, 16 << 10))
		err(1, "munmap");

	/* recvmsg returns msg_flags; stack and region buffers. */
	io_case = "recvmsg flags";
	for (int j = 0, sv[2]; j < 2; j++) {
		uint8_t stack[10], *b = j ? dst[0] : stack;
		struct iovec v = { b, 10 };
		struct msghdr mh = { .msg_iov = &v, .msg_iovlen = 1 };

		if (!j && socketpair(AF_UNIX, SOCK_DGRAM, 0, sv))
			err(1, "socketpair");
		if (send(sv[0], src[0], 100, 0) != 100 || recvmsg(sv[1], &mh, 0) != 10 || !(mh.msg_flags & MSG_TRUNC))
			errx(1, "check failed: recvmsg of a 100-byte datagram into 10 bytes (%d) lost MSG_TRUNC", j);
		for (i = 0; i < 10; i++)
			if (b[i] != pat(sseed[0], i))
				errx(1, "check failed: recvmsg datagram byte %zu", i);
		io_sum = (io_sum ^ MSG_TRUNC) * 0x100000001b3ULL;
	}
	t2 = kend();
	free(src[0]);
	free(dst[0]);
	*r = (struct result){ 0, t1 - t0, t2 - t1, moved, io_sum };
}

static const struct kernel {
	const char *name;
	void (*run)(uint64_t, size_t, struct result *);
} kernels[] = {
	{ "io", run_io },
	{ "sort", run_sort },
	{ "kmeans", run_kmeans },
	{ "kv", run_kv },
	{ "bfs", run_bfs },
	{ "pagerank", run_pagerank },
};

static void usage(void)
{
	fprintf(stderr,
		"usage: apps sort|kmeans|kv|bfs|pagerank|io [-mb N] [-seed S] [-check]\n"
		"       apps kv [-uniform] [-ops N] [-lat] ...\n");
	exit(2);
}

static uint64_t parse_u64(const char *opt, const char *s)
{
	unsigned long long v;
	char *end;

	errno = 0;
	v = strtoull(s, &end, 0);
	if (errno || end == s || *end || *s == '-')
		errx(1, "%s takes a number, not %s", opt, s);
	return v;
}

int main(int argc, char **argv)
{
	static const struct option opts[] = {
		{ "mb",      required_argument, NULL, 'm' },
		{ "seed",    required_argument, NULL, 's' },
		{ "uniform", no_argument,       NULL, 'u' },
		{ "check",   no_argument,       NULL, 'c' },
		{ "ops",     required_argument, NULL, 'o' },
		{ "lat",     no_argument,       NULL, 'l' },
		{ 0 }
	};
	const struct kernel *k = NULL;
	uint64_t mb = DEFAULT_MB, seed = 1;
	struct result r;
	size_t i;
	int opt;

	if (argc < 2)
		usage();
	for (i = 0; i < sizeof(kernels) / sizeof(*kernels); i++)
		if (!strcmp(argv[1], kernels[i].name))
			k = &kernels[i];
	if (!k)
		usage();
	argc--;
	argv++;
	while ((opt = getopt_long_only(argc, argv, "", opts, NULL)) != -1) {
		switch (opt) {
		case 'm':
			mb = parse_u64("-mb", optarg);
			break;
		case 's':
			seed = parse_u64("-seed", optarg);
			break;
		case 'u':
			uniform = 1;
			break;
		case 'c':
			check = 1;
			break;
		case 'o':
			kv_ops = parse_u64("-ops", optarg);
			if (!kv_ops)
				errx(1, "-ops must be at least 1");
			break;
		case 'l':
			lat = 1;
			break;
		default:
			usage();
		}
	}
	if (optind < argc)
		usage();
	if (mb < 1 || mb > MAX_MB)
		errx(1, "-mb must be 1 to %d", MAX_MB);
	if (uniform && strcmp(k->name, "kv"))
		errx(1, "-uniform applies to the kv kernel only");
	if ((kv_ops || lat) && strcmp(k->name, "kv"))
		errx(1, "-ops and -lat apply to the kv kernel only");

	k->run(seed, mb, &r);
	r.alloc_mb = big_bytes / (double)MIB;
	printf("kernel mib_requested mib_allocated setup_s kernel_s ops ops_per_s checksum"
	       " majflt cpu_s p50_us p99_us p999_us\n");
	printf("%s %" PRIu64 " %.2f %.3f %.3f %" PRIu64 " %.0f %016" PRIx64 " %ld %.3f",
	       k->name, mb, r.alloc_mb, r.setup_s, r.kernel_s, r.ops,
	       r.kernel_s > 0 ? r.ops / r.kernel_s : 0.0, r.sum, kflt, kcpu);
	for (i = 0; i < 3; i++) {
		if (lat)
			printf(" %.3f", lat_us[i]);
		else
			printf(" -");
	}
	printf("\n");
	return 0;
}
