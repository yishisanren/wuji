/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* WujiMpss.c's logic without hardware, so the host tests run the same code: the checks of a split modem image, the memory the
 * modem may be given, the run of steps with its way back, and who may start what. */
#ifndef WUJI_MPSS_CORE_H
#define WUJI_MPSS_CORE_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <sys/errno.h>

/* ---- memory (wuji DT /reserved-memory; the rmtfs buffer is its own range of /memory) ---- */
#define MP_DSM1_PA     0x84a00000ull
#define MP_DSM1_SIZE   0x05500000ull
#define MP_DSM2_PA     0x89f00000ull
#define MP_DSM2_SIZE   0x00a80000ull
#define MP_MAIN_PA     0x8aa00000ull
#define MP_MAIN_SIZE   0x0eb00000ull
#define MP_DTB_PA      0x99500000ull
#define MP_DTB_SIZE    0x00080000ull
#define MP_RMTFS_PA    0xd7c00000ull
#define MP_RMTFS_SIZE  0x00400000ull

/* Only these three, whole, ever change owner. */
static inline bool
mpss_may_assign(uint64_t pa, uint64_t size)
{
	return (pa == MP_DSM1_PA && size == MP_DSM1_SIZE) || (pa == MP_DSM2_PA && size == MP_DSM2_SIZE) ||
	       (pa == MP_RMTFS_PA && size == MP_RMTFS_SIZE);
}

/* ---- a split .mdt: ELF32 header and program headers, then the hash segment; the segments are in .bNN files ---- */
#define MPSS_MAX_PHDR 64u
struct mpss_phdr {
	uint32_t type, offset, vaddr, paddr, filesz, memsz, flags, align;
};
struct mpss_image {
	uint32_t phnum, ehdr_size, hash_size;
	uint64_t base;                  /* the p_paddr that lands on the region's first byte */
	uint64_t span;                  /* bytes from there to the end of the last segment, whole pages */
	struct mpss_phdr ph[MPSS_MAX_PHDR];
};

static inline bool
mpss_loadable(const struct mpss_phdr *p)
{
	return p->type == 1 && ((p->flags >> 24) & 7) != 2 && p->memsz;
}

static inline uint64_t
mpss_seg_offset(const struct mpss_image *m, unsigned i)
{
	return (uint64_t)m->ph[i].paddr - m->base;
}

/* 0, or a negative number naming the check that failed (for the log). Nothing outside [region_pa, region_pa + region_size) passes. */
static inline int
mpss_image_parse(const uint8_t *img, size_t size, uint64_t region_pa, uint64_t region_size, struct mpss_image *m)
{
	uint32_t phoff, hash = 0;
	uint64_t lo = ~0ull, hi = 0;
	bool reloc = false;

	memset(m, 0, sizeof(*m));
	if (size < 52 || img[0] != 0x7f || img[1] != 'E' || img[2] != 'L' || img[3] != 'F' || img[4] != 1) {
		return -1;
	}
	memcpy(&phoff, img + 28, 4);
	m->phnum = (uint32_t)img[44] | ((uint32_t)img[45] << 8);
	if (m->phnum < 2 || m->phnum > MPSS_MAX_PHDR || (uint64_t)phoff + m->phnum * sizeof(struct mpss_phdr) > size) {
		return -2;
	}
	memcpy(m->ph, img + phoff, m->phnum * sizeof(struct mpss_phdr));
	for (unsigned i = 0; i < m->phnum; i++) {
		const struct mpss_phdr *p = &m->ph[i];
		if (!hash && i && ((p->flags >> 24) & 7) == 2) {
			hash = i;
		}
		if (!mpss_loadable(p)) {
			continue;
		}
		if (p->filesz > p->memsz || (p->paddr & 3)) {
			return -3;
		}
		const uint64_t end = ((uint64_t)p->paddr + p->memsz + 0xfff) & ~0xfffull;
		reloc |= (p->flags & (1u << 27)) != 0;
		lo = p->paddr < lo ? p->paddr : lo;
		hi = end > hi ? end : hi;
		for (unsigned j = 0; j < i; j++) {
			const struct mpss_phdr *q = &m->ph[j];
			if (mpss_loadable(q) && p->paddr < (uint64_t)q->paddr + q->memsz && q->paddr < (uint64_t)p->paddr + p->memsz) {
				return -4;
			}
		}
	}
	m->ehdr_size = m->ph[0].filesz;
	m->hash_size = m->ph[hash].filesz;
	/* The split form only: the hash right behind the headers, nothing else in the file. */
	if (!hash || m->ph[0].type == 1 || !m->hash_size || (uint64_t)m->ehdr_size + m->hash_size != size) {
		return -5;
	}
	m->base = reloc ? lo : region_pa;
	if (lo == ~0ull || lo < m->base || hi - m->base > region_size) {
		return -6;
	}
	m->span = hi - m->base;
	return 0;
}

/* ---- the run: steps up in order, then every one entered taken down in reverse, whatever happened ---- */
typedef int (*mpss_step_fn)(void *ctx, unsigned step);

/* up()'s first error stops the way up; the step that failed is taken down too (it may have got halfway). down() is called for every
 * step entered even when another down() failed. *undo gets the first error on the way down. */
static inline int
mpss_run(const uint8_t *plan, unsigned count, mpss_step_fn up, mpss_step_fn down, void *ctx, int *undo)
{
	unsigned entered = 0;
	int err = 0;

	*undo = 0;
	while (entered < count && !err) {
		err = up(ctx, plan[entered++]);
	}
	while (entered) {
		const int e = down(ctx, plan[--entered]);
		if (e && !*undo) {
			*undo = e;
		}
	}
	return err;
}

/* ---- who may start what: 1 = the checks, 2 and 3 = the modem, one of them once a boot and only after 1 has passed ---- */
struct mpss_gate {
	bool busy, passed, started, locked;
	bool ipa;                       /* the IPA's own experiments have run (WujiIpa.c): no modem on this boot */
};

static inline int
mpss_gate_enter(struct mpss_gate *g, int value)
{
	if (value < 1 || value > 7) {
		return EINVAL;
	}
	if (g->busy) {
		return EBUSY;
	}
	if (g->locked || (g->ipa && value != 1)) {
		return EPERM;
	}
	if (g->started) {
		return EALREADY;
	}
	if (value != 1 && !g->passed) {
		return EAGAIN;
	}
	g->busy = true;
	g->passed = false;
	g->started = value != 1;
	return 0;
}

/* For the IPA's experiments: the modem is kept off from here on, or it is too late for them. */
static inline int
mpss_gate_keep_off(struct mpss_gate *g)
{
	if (g->busy) {
		return EBUSY;
	}
	if (g->started || g->locked) {
		return EPERM;
	}
	g->ipa = true;
	return 0;
}

static inline void
mpss_gate_leave(struct mpss_gate *g, int value, int err, int undo)
{
	g->passed = value == 1 && !err && !undo;
	g->locked |= undo != 0;
	g->busy = false;
}

/* ---- rmtfs ---- */
/* The index of a name worth printing, or -1: anything else the modem asks for is only counted. */
static inline int
mpss_known_path(const uint8_t *path, uint32_t size, const char *const *known, unsigned count)
{
	while (path && size && !path[size - 1]) {
		size--;
	}
	for (unsigned i = 0; path && i < count; i++) {
		if (strlen(known[i]) == size && !memcmp(known[i], path, size)) {
			return (int)i;
		}
	}
	return -1;
}

/* The answer to a request (QMI header type, transaction, message): result TLV 2 = failure 1, error 1, as the rmtfs daemon refuses. */
#define MPSS_REFUSAL_BYTES 14u
static inline void
mpss_refusal(uint8_t out[MPSS_REFUSAL_BYTES], uint16_t transaction, uint16_t message)
{
	const uint8_t answer[MPSS_REFUSAL_BYTES] = {
		2, (uint8_t)transaction, (uint8_t)(transaction >> 8), (uint8_t)message, (uint8_t)(message >> 8), 7, 0,
		2, 4, 0, 1, 0, 1, 0
	};
	memcpy(out, answer, sizeof(answer));
}
#endif
