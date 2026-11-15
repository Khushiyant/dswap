// SPDX-License-Identifier: Apache-2.0
/*
 * Tests emul.h's store decoder on x86-64 Linux; no SISCI needed:
 *   cc -O1 -Wall -Wextra -o test_emul test_emul.c && ./test_emul
 *
 * 1. Assembler-made encodings: the decoder must find the assembler's length,
 *    the size, source value and effective address (computed from the table).
 * 2. Encodings that must be rejected.
 * 3. Against the CPU: each whitelisted encoding runs with the trap flag set,
 *    which gives its true length, and the bytes it writes to a scratch
 *    buffer must match emulating the decoder's result on a copy. Registers
 *    are random except those forming the address, which point into the
 *    buffer. Every rejected encoding must have no memory store to forward.
 */
#define _GNU_SOURCE
#include <err.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/ucontext.h>

#include "emul.h"

enum { RAX, RCX, RDX, RBX, RSP, RBP, RSI, RDI, R8, R9, R10, R11, R12, R13, R14, R15, AH, CH, DH, BH };
enum { NONE = -1, RIPREL = -2 };
enum { REG, IMM };

_Static_assert(UC_ERR == REG_ERR && UC_RIP == REG_RIP, "gregs indices");

/* X(id, asm, size, source kind, source, base, index, scale, disp) */
#define CASES(X) \
	X(1, "mov %eax,(%rdx)", 4, REG, RAX, RDX, NONE, 1, 0) \
	X(2, "mov %r9b,0x10(%rax,%rcx,8)", 1, REG, R9, RAX, RCX, 8, 0x10) \
	X(3, "movq $-1,0x1234(%rip)", 8, IMM, -1, RIPREL, NONE, 1, 0x1234) \
	X(4, "mov %ah,(%rbx)", 1, REG, AH, RBX, NONE, 1, 0) \
	X(5, "movw $7,(%rsi)", 2, IMM, 7, RSI, NONE, 1, 0) \
	X(6, "mov %r15,-8(%rsp,%r12,2)", 8, REG, R15, RSP, R12, 2, -8) \
	X(7, "mov %al,(%rax)", 1, REG, RAX, RAX, NONE, 1, 0) \
	X(8, "mov %sil,(%rdi)", 1, REG, RSI, RDI, NONE, 1, 0) \
	X(9, "mov %dil,0x7f(%rbp)", 1, REG, RDI, RBP, NONE, 1, 0x7f) \
	X(10, "mov %spl,-0x80(%rax)", 1, REG, RSP, RAX, NONE, 1, -0x80) \
	X(11, "mov %ch,0x100(%rdx)", 1, REG, CH, RDX, NONE, 1, 0x100) \
	X(12, "mov %bl,(%r13)", 1, REG, RBX, R13, NONE, 1, 0) \
	X(13, "mov %cx,(%r12)", 2, REG, RCX, R12, NONE, 1, 0) \
	X(14, "mov %ecx,0x12345678(%rax)", 4, REG, RCX, RAX, NONE, 1, 0x12345678) \
	X(15, "mov %rax,0x100(,%rcx,4)", 8, REG, RAX, NONE, RCX, 4, 0x100) \
	X(16, "movl $0x12345678,(%rax)", 4, IMM, 0x12345678, RAX, NONE, 1, 0) \
	X(17, "movq $0x12345678,0x8(%rbx)", 8, IMM, 0x12345678, RBX, NONE, 1, 8) \
	X(18, "movq $-2,(%rbx,%rcx,1)", 8, IMM, -2, RBX, RCX, 1, 0) \
	X(19, "movq $0x7fffffff,(%r8)", 8, IMM, 0x7fffffff, R8, NONE, 1, 0) \
	X(20, "movb $0x7f,0x10(%rax)", 1, IMM, 0x7f, RAX, NONE, 1, 0x10) \
	X(21, "movb $-1,(%r8)", 1, IMM, -1, R8, NONE, 1, 0) \
	X(22, "movw $0x1234,0x10(%rax,%rbx,2)", 2, IMM, 0x1234, RAX, RBX, 2, 0x10) \
	X(23, "movw $-1,(%r14)", 2, IMM, -1, R14, NONE, 1, 0) \
	X(24, "mov %r8d,(%r9,%r10,4)", 4, REG, R8, R9, R10, 4, 0) \
	X(25, "mov %r11w,0x20(%r12,%r13,8)", 2, REG, R11, R12, R13, 8, 0x20) \
	X(26, "movl $5,(%rsp)", 4, IMM, 5, RSP, NONE, 1, 0) \
	X(27, "movl $5,0x10(%rsp)", 4, IMM, 5, RSP, NONE, 1, 0x10) \
	X(28, "mov %eax,0x5678(%rip)", 4, REG, RAX, RIPREL, NONE, 1, 0x5678) \
	X(29, "mov %rdx,0x40(%rip)", 8, REG, RDX, RIPREL, NONE, 1, 0x40) \
	X(30, "movw $3,0x10(%rip)", 2, IMM, 3, RIPREL, NONE, 1, 0x10) \
	X(31, "movb $9,0x10(%rip)", 1, IMM, 9, RIPREL, NONE, 1, 0x10) \
	X(32, "movl $1,-0x10(%rip)", 4, IMM, 1, RIPREL, NONE, 1, -0x10) \
	X(33, "mov %r10,(%r11,%r12,8)", 8, REG, R10, R11, R12, 8, 0) \
	X(34, "mov %ax,(%rax)", 2, REG, RAX, RAX, NONE, 1, 0) \
	X(35, "mov %bp,0x10(%rbp,%rbp,2)", 2, REG, RBP, RBP, RBP, 2, 0x10) \
	X(36, "mov %rax,(%rbp,%rax,1)", 8, REG, RAX, RBP, RAX, 1, 0) \
	X(37, ".byte 0x89,0x80,0,0,0,0", 4, REG, RAX, RAX, NONE, 1, 0) \
	X(38, ".byte 0x89,0x04,0x25,0x10,0,0,0", 4, REG, RAX, NONE, NONE, 1, 0x10) \
	X(39, "mov %r12d,(%rax,%r12,4)", 4, REG, R12, RAX, R12, 4, 0) \
	X(40, ".byte 0x66,0x48,0xc7,0x00,0x01,0,0,0", 8, IMM, 1, RAX, NONE, 1, 0) \
	X(41, ".byte 0x66,0x40,0xc7,0x00,0x34,0x12", 2, IMM, 0x1234, RAX, NONE, 1, 0) \
	X(42, "movl $0x80000000,(%rax)", 4, IMM, 0x80000000, RAX, NONE, 1, 0) \
	X(43, "movq $-0x80000000,(%rax)", 8, IMM, -0x80000000LL, RAX, NONE, 1, 0) \
	X(44, "mov %dh,0x20(%rbx,%rsi,4)", 1, REG, DH, RBX, RSI, 4, 0x20) \
	X(45, "mov %r13,(%rax,%r13,1)", 8, REG, R13, RAX, R13, 1, 0)

#define REJECTS(X) \
	X(1, "lock addl $1,(%rax)") \
	X(2, "mov (%rax),%eax") \
	X(3, "mov %eax,%ebx") \
	X(4, "mov %eax,%fs:(%rdx)") \
	X(5, "movnti %eax,(%rdx)") \
	X(6, "movaps %xmm0,(%rax)") \
	X(7, "vmovdqa %ymm0,(%rax)") \
	X(8, "rep stosq") \
	X(9, "movsq") \
	X(10, "xchg %eax,(%rdx)") \
	X(11, "addl $1,(%rax)") \
	X(12, ".byte 0x65,0x89,0x00") \
	X(13, "mov %eax,(%edx)") \
	X(14, "movq %xmm0,(%rax)") \
	X(15, "movsd %xmm0,(%rax)") \
	X(16, "cmpxchg %ecx,(%rdx)") \
	X(17, "mov %ds,(%rax)") \
	X(18, ".byte 0xc6,0xc0,0x01") \
	X(19, ".byte 0xc7,0x08,0,0,0,0") \
	X(20, ".byte 0xc6,0x08,0x01") \
	X(21, ".byte 0x44,0xc7,0x00,1,0,0,0") \
	X(22, ".byte 0x40,0x40,0x89,0x00") \
	X(23, ".byte 0x66,0x66,0x89,0x00") \
	X(24, ".byte 0x48,0x66,0x89,0x00") \
	X(25, ".byte 0xf3,0x89,0x00") \
	X(26, ".byte 0x2e,0x89,0x00") \
	X(27, "movabs %eax,0x1122334455667788") \
	X(28, "vmovaps %xmm0,(%rax)") \
	X(29, "vmovdqu64 %zmm0,(%rax)") \
	X(30, "push %rax") \
	X(31, "mov %eax,%gs:0x10") \
	X(32, ".byte 0xf0,0x89,0x00") \
	X(33, "xadd %eax,(%rdx)") \
	X(34, "movb $1,%al")

#define EMIT(n, text, ...) \
	__asm__(".pushsection .tcode,\"ax\",@progbits\n.globl tcs" #n "\ntcs" #n ":\n" text "\n.globl tce" #n "\ntce" #n ":\n.popsection");
CASES(EMIT)
#define DECL(n, ...) extern const uint8_t tcs##n[], tce##n[];
CASES(DECL)
#undef EMIT
#define EMIT(n, text, ...) \
	__asm__(".pushsection .tcode,\"ax\",@progbits\n.globl trs" #n "\ntrs" #n ":\n" text "\n.globl tre" #n "\ntre" #n ":\n.popsection");
REJECTS(EMIT)
#define DECLR(n, ...) extern const uint8_t trs##n[], tre##n[];
REJECTS(DECLR)

static uint64_t rng = 0x9e3779b97f4a7c15ull;

static uint64_t rnd(void)
{
	uint64_t z = (rng += 0x9e3779b97f4a7c15ull);

	z = (z ^ z >> 30) * 0xbf58476d1ce4e5b9ull;
	z = (z ^ z >> 27) * 0x94d049bb133111ebull;
	return z ^ z >> 31;
}

static int failures;

#define CHECK(cond, ...)                                  \
	do {                                              \
		if (!(cond)) {                            \
			failures++;                       \
			printf("FAIL: " __VA_ARGS__);     \
			printf("\n");                     \
		}                                         \
	} while (0)

static void table_test(void)
{
	static const struct {
		const char *text;
		const uint8_t *s, *e;
		unsigned size;
		int kind;
		int64_t src;
		int base, index;
		unsigned scale;
		int64_t disp;
	} t[] = {
#define ROW(n, text, size, kind, src, base, index, scale, disp) \
	{ text, tcs##n, tce##n, size, kind, src, base, index, scale, disp },
		CASES(ROW)
	};
	static const char *const rej_text[] = {
#define RTXT(n, text) text,
		REJECTS(RTXT)
	};
	static const uint8_t *const rej_s[] = {
#define RS(n, text) trs##n,
		REJECTS(RS)
	};
	uint64_t regs[16];
	struct store st;
	unsigned n = sizeof(t) / sizeof(t[0]), nrej = sizeof(rej_s) / sizeof(rej_s[0]);

	for (unsigned i = 0; i < n; i++)
		for (int rep = 0; rep < 16; rep++) {
			uint64_t want, a;
			unsigned len = t[i].e - t[i].s;

			for (int r = 0; r < 16; r++)
				regs[r] = rnd();
			if (!decode_store(t[i].s, regs, &st)) {
				CHECK(0, "%s: rejected", t[i].text);
				break;
			}
			if (t[i].kind == IMM)
				want = t[i].src;
			else if (t[i].src >= AH)
				want = regs[t[i].src - AH] >> 8;
			else
				want = regs[t[i].src];
			if (t[i].size < 8)
				want &= (1ull << (8 * t[i].size)) - 1;
			a = (uint64_t)t[i].disp;
			if (t[i].base == RIPREL)
				a += (uint64_t)(uintptr_t)t[i].s + len;
			else if (t[i].base >= 0)
				a += regs[t[i].base];
			if (t[i].index >= 0)
				a += regs[t[i].index] * t[i].scale;
			CHECK(st.len == len, "%s: length %u, assembler %u", t[i].text, st.len, len);
			CHECK(st.size == t[i].size, "%s: size %u, want %u", t[i].text, st.size, t[i].size);
			CHECK(st.value == want, "%s: value %llx, want %llx", t[i].text,
			      (unsigned long long)st.value, (unsigned long long)want);
			CHECK(st.addr == a, "%s: address %llx, want %llx", t[i].text,
			      (unsigned long long)st.addr, (unsigned long long)a);
		}
	printf("table: %u whitelisted encodings x 16 register files\n", n);
	for (unsigned i = 0; i < nrej; i++) {
		for (int r = 0; r < 16; r++)
			regs[r] = rnd();
		CHECK(!decode_store(rej_s[i], regs, &st), "accepted %s", rej_text[i]);
	}
	printf("table: %u encodings rejected\n", nrej);
}

/* Hardware run: a trampoline loads registers, sets TF, jumps to the code. */
extern void emul_tramp(const uint8_t *code, const uint64_t *regs);
extern char emul_tramp_end[], emul_resume[];
uintptr_t emul_sp, emul_tgt;
__asm__(".text\n"
	".globl emul_tramp\nemul_tramp:\n"
	"push %rbx\npush %rbp\npush %r12\npush %r13\npush %r14\npush %r15\n"
	"mov %rsp, emul_sp(%rip)\n"
	"mov %rdi, emul_tgt(%rip)\n"
	"mov 0(%rsi),%rax\nmov 8(%rsi),%rcx\nmov 16(%rsi),%rdx\nmov 24(%rsi),%rbx\n"
	"mov 40(%rsi),%rbp\nmov 56(%rsi),%rdi\n"
	"mov 64(%rsi),%r8\nmov 72(%rsi),%r9\nmov 80(%rsi),%r10\nmov 88(%rsi),%r11\n"
	"mov 96(%rsi),%r12\nmov 104(%rsi),%r13\nmov 112(%rsi),%r14\nmov 120(%rsi),%r15\n"
	"lea emul_flags(%rip),%rsp\n"
	"popfq\n"
	"mov 32(%rsi),%rsp\n"
	"mov 48(%rsi),%rsi\n"
	"jmp *emul_tgt(%rip)\n"
	".globl emul_tramp_end\nemul_tramp_end:\n"
	".globl emul_resume\nemul_resume:\n"
	"mov emul_sp(%rip),%rsp\n"
	"pop %r15\npop %r14\npop %r13\npop %r12\npop %rbp\npop %rbx\nret\n"
	".data\nemul_flags: .quad 0x302\n.text\n");

static volatile uintptr_t hw_code;
static volatile long hw_len;
static volatile int hw_sig;

static void on_signal(int sig, siginfo_t *si, void *ctx)
{
	greg_t *g = ((ucontext_t *)ctx)->uc_mcontext.gregs;
	uintptr_t rip = g[REG_RIP];

	(void)si;
	/* Traps from the trampoline's setup and jump are not the instruction's. */
	if (sig == SIGTRAP && ((rip >= (uintptr_t)emul_tramp && rip < (uintptr_t)emul_tramp_end) || rip == hw_code))
		return;
	if (sig == SIGTRAP)
		hw_len = rip - hw_code;
	else
		hw_sig = sig;
	g[REG_EFL] &= ~0x100;
	g[REG_RIP] = (uintptr_t)emul_resume;
}

#define SCRATCH 0x4000

static void hardware_test(void)
{
	uint8_t *code = mmap(NULL, 0x1000 + SCRATCH, PROT_READ | PROT_WRITE | PROT_EXEC,
			     MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT, -1, 0);
	uint8_t *scr, *shadow = malloc(SCRATCH);
	uint64_t mid;
	unsigned long accepted = 0, rejected = 0, bad_reject = 0, ran = 0;
	static uint8_t stack[1 << 16];
	stack_t ss = { .ss_sp = stack, .ss_size = sizeof(stack) };
	struct sigaction sa = { .sa_sigaction = on_signal, .sa_flags = SA_SIGINFO | SA_ONSTACK };

	if (code == MAP_FAILED)
		err(1, "mmap");
	scr = code + 0x1000;
	mid = (uint64_t)(uintptr_t)scr + SCRATCH / 2;
	if (mid >= 0x7fffff00)
		errx(1, "MAP_32BIT gave a high address");
	sigaltstack(&ss, NULL);
	sigemptyset(&sa.sa_mask);
	sigaction(SIGTRAP, &sa, NULL);
	sigaction(SIGSEGV, &sa, NULL);
	sigaction(SIGBUS, &sa, NULL);
	sigaction(SIGILL, &sa, NULL);
	hw_code = (uintptr_t)code;

	for (unsigned op = 0; op < 4; op++)
	for (unsigned p66 = 0; p66 < 2; p66++)
	for (unsigned rexi = 0; rexi < 17; rexi++)
	for (unsigned modrm = 0; modrm < 256; modrm++) {
		unsigned mod = modrm >> 6, rm = modrm & 7, reg = modrm >> 3 & 7;
		unsigned nsib = mod != 3 && rm == 4 ? 256 : 1;
		uint8_t opc = (uint8_t[]){ 0x88, 0x89, 0xc6, 0xc7 }[op];
		uint8_t rex = rexi ? 0x3f + rexi : 0;

		for (unsigned sib = 0; sib < nsib; sib++) {
			uint8_t buf[16];
			uint64_t regs[16];
			unsigned n = 0, immsz, expect_reject;
			int32_t d32 = (int32_t)(rnd() % 0x800) - 0x400;
			struct store st;

			if (p66)
				buf[n++] = 0x66;
			if (rex)
				buf[n++] = rex;
			buf[n++] = opc;
			buf[n++] = modrm;
			if (nsib > 1)
				buf[n++] = sib;
			memcpy(buf + n, &d32, 4);
			for (unsigned k = 4; k < 8; k++)
				buf[n + k] = rnd();
			memset(code, 0xcc, 0x100);
			memcpy(code, buf, n + 8);
			for (int r = 0; r < 16; r++)
				regs[r] = rnd();
			expect_reject = mod == 3 || (opc >= 0xc6 && (reg || (rex & 4)));
			if (!decode_store(code, regs, &st)) {
				rejected++;
				if (!expect_reject) {
					bad_reject++;
					CHECK(0, "rejected %02x %02x %02x (sib %02x), rex %02x p66 %u", opc, modrm, sib, sib, rex, p66);
				}
				continue;
			}
			CHECK(!expect_reject, "accepted %02x %02x, rex %02x", opc, modrm, rex);
			accepted++;
			immsz = opc == 0xc6 ? 1 : opc == 0xc7 ? (st.size == 2 ? 2 : 4) : 0;
			/* Point the address into the scratch buffer via registers or disp. */
			if (st.ripr || (st.base < 0 && st.index < 0)) {
				int32_t d = st.ripr ? (int32_t)(mid + (int)(rnd() % 256) - 128 - (uint64_t)(uintptr_t)code - st.len)
						    : (int32_t)mid;

				memcpy(code + st.len - immsz - 4, &d, 4);
			} else if (st.base >= 0 && st.index >= 0 && st.base != st.index) {
				regs[st.base] = mid;
				regs[st.index] = rnd() % 50;
			} else if (st.base >= 0 && st.index == st.base) {
				regs[st.base] = (uint64_t)(((int64_t)mid - st.disp) / (int64_t)(1 + st.scale));
			} else if (st.base >= 0) {
				regs[st.base] = mid;
			} else {
				regs[st.index] = (uint64_t)(((int64_t)mid - st.disp) / (int64_t)st.scale);
			}
			if (!decode_store(code, regs, &st))
				errx(1, "decode changed after patching");
			if (st.addr < (uint64_t)(uintptr_t)scr || st.addr + st.size > (uint64_t)(uintptr_t)scr + SCRATCH) {
				CHECK(0, "address %llx outside the scratch buffer (op %02x modrm %02x sib %02x rex %02x)",
				      (unsigned long long)st.addr, opc, modrm, sib, rex);
				continue;
			}
			for (unsigned k = 0; k < SCRATCH; k += 8) {
				uint64_t v = rnd();

				memcpy(scr + k, &v, 8);
			}
			memcpy(shadow, scr, SCRATCH);
			memcpy(shadow + (st.addr - (uint64_t)(uintptr_t)scr), &st.value, st.size);
			hw_len = 0;
			hw_sig = 0;
			emul_tramp(code, regs);
			ran++;
			CHECK(!hw_sig, "signal %d running %02x %02x sib %02x rex %02x p66 %u", hw_sig, opc, modrm, sib, rex, p66);
			CHECK(hw_len == (long)st.len, "length: CPU %ld, decoder %u (op %02x modrm %02x sib %02x rex %02x p66 %u)",
			      hw_len, st.len, opc, modrm, sib, rex, p66);
			CHECK(!memcmp(shadow, scr, SCRATCH), "memory differs (op %02x modrm %02x sib %02x rex %02x p66 %u)",
			      opc, modrm, sib, rex, p66);
			if (failures > 20)
				exit(1);
		}
	}
	printf("hardware: %lu encodings decoded (%lu run on the CPU), %lu rejected (%lu of them wrongly)\n",
	       accepted, ran, rejected, bad_reject);
	free(shadow);
}

int main(void)
{
	static const int order[16] = { 13, 14, 12, 11, 15, 10, 9, 8, 0, 1, 2, 3, 4, 5, 6, 7 };
	static const int gregs[16] = { REG_RAX, REG_RCX, REG_RDX, REG_RBX, REG_RSP, REG_RBP, REG_RSI, REG_RDI,
				       REG_R8, REG_R9, REG_R10, REG_R11, REG_R12, REG_R13, REG_R14, REG_R15 };

	for (int i = 0; i < 16; i++)
		CHECK(uc_greg[i] == gregs[i] && order[i] == gregs[i], "gregs index of register %d", i);
	table_test();
	hardware_test();
	if (failures) {
		printf("FAIL: %d failures\n", failures);
		return 1;
	}
	printf("PASS\n");
	return 0;
}
