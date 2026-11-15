/* SPDX-License-Identifier: Apache-2.0 */
/*
 * emul.h: decode the plain x86-64 stores that write forwarding emulates.
 *
 * Accepted: mov r/m8,r8 (88), mov r/m,r (89), mov r/m8,imm8 (C6 /0) and
 * mov r/m,imm (C7 /0), with an optional 66 prefix, an optional REX prefix
 * and a memory ModRM (any SIB, disp8, disp32 or RIP-relative). Anything else
 * (LOCK, REP, segment or address-size prefixes, VEX/EVEX, register ModRM,
 * other opcodes) is rejected. Each byte is read only after the bytes before
 * it were accepted, so nothing past the instruction is touched.
 */
#ifndef EMUL_H
#define EMUL_H

#include <stdint.h>
#include <string.h>

/* Indices into uc_mcontext.gregs; test_emul.c checks them against REG_*. */
#define UC_ERR 19
#define UC_RIP 16

/* gregs index of x86 register n, in encoding order (rax, rcx, ... r15). */
static const unsigned char uc_greg[16] = { 13, 14, 12, 11, 15, 10, 9, 8, 0, 1, 2, 3, 4, 5, 6, 7 };

struct store {
	unsigned len;  /* instruction length */
	unsigned size; /* bytes written: 1, 2, 4 or 8 */
	uint64_t value; /* the low size bytes are written, little endian */
	uint64_t addr;  /* effective address */
	/* How addr was formed (for tests); base, index are register numbers or -1 */
	int base, index, ripr;
	unsigned scale; /* index multiplier: 1, 2, 4 or 8 */
	int64_t disp;
};

/* Decode the instruction at ip; regs is indexed by x86 register number. */
static inline int decode_store(const uint8_t *ip, const uint64_t regs[16], struct store *s)
{
	const uint8_t *p = ip;
	unsigned rex = 0, op, modrm, mod, reg, rm, size, p66 = 0;
	uint64_t value, a;
	int64_t imm = 0;

	s->base = s->index = -1;
	s->ripr = 0;
	s->scale = 1;
	s->disp = 0;
	if (*p == 0x66) {
		p66 = 1;
		p++;
	}
	if ((*p & 0xf0) == 0x40)
		rex = *p++;
	op = *p++;
	if (op != 0x88 && op != 0x89 && op != 0xc6 && op != 0xc7)
		return 0;
	modrm = *p++;
	mod = modrm >> 6;
	reg = modrm >> 3 & 7;
	rm = modrm & 7;
	if (mod == 3)
		return 0;
	if (op >= 0xc6 && (reg || rex & 4)) /* only /0; REX.R is meaningless */
		return 0;
	size = op == 0x88 || op == 0xc6 ? 1 : rex & 8 ? 8 : p66 ? 2 : 4;

	if (rm == 4) {
		unsigned sib = *p++, idx = (sib >> 3 & 7) | (rex & 2 ? 8 : 0), bs = sib & 7;

		s->scale = 1u << (sib >> 6);
		if (idx != 4) /* 4 with REX.X is r12, a real index */
			s->index = idx;
		if (bs == 5 && mod == 0) { /* no base, disp32 */
			int32_t d;

			memcpy(&d, p, 4);
			p += 4;
			s->disp = d;
		} else {
			s->base = bs | (rex & 1 ? 8 : 0);
		}
	} else if (rm == 5 && mod == 0) {
		int32_t d;

		memcpy(&d, p, 4);
		p += 4;
		s->disp = d;
		s->ripr = 1;
	} else {
		s->base = rm | (rex & 1 ? 8 : 0);
	}
	if (mod == 1) {
		s->disp = (int8_t)*p++;
	} else if (mod == 2) {
		int32_t d;

		memcpy(&d, p, 4);
		p += 4;
		s->disp = d;
	}

	if (op >= 0xc6) {
		if (size == 1) {
			imm = (int8_t)*p++;
		} else if (size == 2) {
			int16_t v;

			memcpy(&v, p, 2);
			p += 2;
			imm = v;
		} else { /* imm32, sign-extended for a 64-bit write */
			int32_t v;

			memcpy(&v, p, 4);
			p += 4;
			imm = v;
		}
		value = (uint64_t)imm;
	} else {
		unsigned r = reg | (rex & 4 ? 8 : 0);

		/* Without any REX prefix, 4..7 of an 8-bit register are ah, ch, dh, bh. */
		if (size == 1 && !rex && r >= 4 && r < 8)
			value = regs[r - 4] >> 8;
		else
			value = regs[r];
	}
	s->len = p - ip;
	a = (uint64_t)s->disp;
	if (s->ripr)
		a += (uint64_t)(uintptr_t)ip + s->len;
	if (s->base >= 0)
		a += regs[s->base];
	if (s->index >= 0)
		a += regs[s->index] * s->scale;
	s->addr = a;
	s->size = size;
	s->value = size == 8 ? value : value & ((1ull << (8 * size)) - 1);
	return 1;
}

#endif
