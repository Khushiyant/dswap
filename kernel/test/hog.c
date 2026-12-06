// SPDX-License-Identifier: GPL-2.0
/*
 * hog MB [loop]: fill MB megabytes with a page-and-word pattern, verify it
 * in order, verify 20000 random words, then touch /tmp/ready and wait for
 * SIGUSR1 and verify once more. With "loop" it verifies forever instead,
 * until SIGUSR1 (then it exits 0 after a clean pass).
 * Run under a memory limit so the pages go through swap.
 */
#include <fcntl.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define PAGE	4096
#define WORDS	(PAGE / 8)

static uint64_t *mem;
static size_t npages;

static uint64_t val(size_t p, size_t w)
{
	return (((uint64_t)p << 32 | w) + 1) * 0x9E3779B97F4A7C15ull ^ p;
}

static void bad(size_t p, size_t w, uint64_t got)
{
	printf("HOG MISMATCH page %zu word %zu: %llx != %llx\n", p, w,
	       (unsigned long long)got, (unsigned long long)val(p, w));
	exit(2);
}

/* the loop's completed passes, for the shell: /tmp/passes, rewritten each pass */
static void note_pass(unsigned long n)
{
	char b[16];
	int fd = open("/tmp/passes", O_CREAT | O_WRONLY, 0600);

	if (fd < 0)
		return;
	snprintf(b, sizeof(b), "%10lu\n", n);
	if (pwrite(fd, b, 11, 0) < 0)
		perror("passes");
	close(fd);
}

static void verify_all(void)
{
	for (size_t p = 0; p < npages; p++)
		for (size_t w = 0; w < WORDS; w++)
			if (mem[p * WORDS + w] != val(p, w))
				bad(p, w, mem[p * WORDS + w]);
}

int main(int argc, char **argv)
{
	int loop = argc > 2 && !strcmp(argv[2], "loop");
	uint64_t x = 88172645463325252ull;
	sigset_t set;
	int sig;

	if (argc < 2)
		return 1;
	npages = (size_t)atoi(argv[1]) << 20 >> 12;
	mem = mmap(NULL, npages * PAGE, PROT_READ | PROT_WRITE,
		   MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (mem == MAP_FAILED)
		return 1;
	sigemptyset(&set);
	sigaddset(&set, SIGUSR1);
	sigprocmask(SIG_BLOCK, &set, NULL);

	for (size_t p = 0; p < npages; p++)
		for (size_t w = 0; w < WORDS; w++)
			mem[p * WORDS + w] = val(p, w);
	verify_all();
	for (int i = 0; i < 20000; i++) {
		size_t p, w;

		x ^= x << 13;
		x ^= x >> 7;
		x ^= x << 17;
		p = x % npages;
		w = (x >> 32) % WORDS;
		if (mem[p * WORDS + w] != val(p, w))
			bad(p, w, mem[p * WORDS + w]);
	}
	if (loop) {
		close(open("/tmp/loop", O_CREAT | O_WRONLY, 0600));
		printf("HOG LOOP\n");
		fflush(stdout);
		/* SIGUSR1 ends the loop after a clean pass: the md cases use it */
		for (unsigned long n = 1;; n++) {
			verify_all();
			note_pass(n);
			sigpending(&set);
			if (sigismember(&set, SIGUSR1)) {
				printf("HOG DONE OK\n");
				return 0;
			}
		}
	}
	close(open("/tmp/ready", O_CREAT | O_WRONLY, 0600));
	sigwait(&set, &sig);
	verify_all();
	printf("HOG DONE OK\n");
	return 0;
}
