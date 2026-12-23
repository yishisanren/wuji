/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* WujiVideo.c's logic without hardware, so the host tests run the same code: the register sequences as tables, the checks of the
 * firmware image, the firmware's queues and messages (HFI, second generation), and the choice of SMMU slots.
 *
 * Offsets and values are facts read out of these, none of their text is here:
 *   Linux drivers/clk/qcom/videocc-kaanapali.c (PLL, RCG, CBCR, GDSC, SPARE1 0x9f24, CFG3), clk-alpha-pll.c (order of a Lucid EVO /
 *     Taycan EKO_T PLL), gdsc.c (order and waits of a GDSC), gcc-kaanapali.c (0x32004, 0x32018, 0x3202c, 0x32040)
 *   Linux drivers/media/platform/qcom/iris/iris_vpu4x.c, iris_vpu_common.c (order of the core, idle bits 0x7103, NoC reset 0x70103, APV
 *     0x080200, fuses at 0xb0008), and the kaanapali fix "release the NoC low power request on power off": the request outlasts a power
 *     collapse, and left set only the first start after a boot works
 *   OPPO-Pad-Mini-macOS-Release Opd2515VideoProto.h (BSD-2-Clause-Patent; the layout of the 3 MiB region, run on SM8845P)
 *   wuji's DT qcom,vidc@2000000 (0x2000000 + 0xf0000, clocks 0x20f0000 + 0x10000, SPI 174, streams, addresses) */
#ifndef WUJI_VIDEO_CORE_H
#define WUJI_VIDEO_CORE_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include "WujiCarve.h"

#define VID_CONST __attribute__((section("__DATA_CONST,__const")))

/* ---- register sequences ---- */
enum {
	VidNext,        /* val: what the next writes do (enum vid_name); logged, then a pause */
	VidWrite,       /* val */
	VidModify,      /* (reg & ~mask) | val */
	VidWait,        /* until (reg & mask) == val, us at most; else the sequence fails */
	VidWaitAny,     /* until reg & mask, us at most; else it fails */
	VidExpect,      /* as VidWait, but only logged when it does not come: Linux goes on too */
	VidLpi,         /* the low power handshake of a NoC: request at reg, status at reg + 4; the request is taken back at the end */
	VidDelay,       /* us */
	VidGcc,         /* as VidModify, a register of the global clock controller, under its lock and read back */
};
/* Only on a core that has the unit (vid_units), 0: always. */
#define VID_VPP0 1u
#define VID_VPP1 2u
#define VID_APV  4u

struct vid_op {
	uint8_t op, unit;
	uint16_t us;
	uint32_t reg, mask, val;
};

enum vid_name {
	VidNameBus, VidNameClockControl, VidNamePll0, VidNameCtlDomain, VidNameCtlClocks, VidNamePlls, VidNameApvPll, VidNameHwDomains,
	VidNameHwClocks, VidNameApv, VidNameBoot, VidNameHwMode, VidNameSwMode, VidNameApvIdle, VidNameApvOff, VidNameHwIdle, VidNameHwOff,
	VidNameCtlIdle, VidNameCtlOff, VidNameResets, VidNames
};

/* One window: the core at 0, the video clock controller behind it. */
#define VID_PA        0x02000000ull
#define VID_BYTES     0x100000u
#define VID_CC        0xf0000u
#define VID_FUSES     0xb0008u
#define VID_STATUS    0xa004cu
#define VID_DOORBELL  0xa0150u
#define VID_IRQ_CLEAR 0xa001cu
#define VID_GDSC_CTL  (VID_CC + 0x814cu)
#define VID_PLL_MODE(n) (VID_CC + 0x1000u * (n))

static inline unsigned
vid_units(uint32_t fuses)
{
	return (fuses >> 29 & 1 ? 0 : VID_VPP0) | (fuses >> 28 & 1 ? 0 : VID_VPP1) | (fuses >> 27 & 1 ? 0 : VID_APV);
}

#define V_BIT31         0x80000000u
#define V_NEXT(u, n)    {VidNext, u, 0, 0, 0, n}
#define V_WRITE(u, r, v) {VidWrite, u, 0, r, 0, v}
#define V_SET(u, r, b)  {VidModify, u, 0, r, b, b}
#define V_CLR(u, r, b)  {VidModify, u, 0, r, b, 0}
#define V_US(n)         {VidDelay, 0, n, 0, 0, 0}
/* clk-alpha-pll.c clk_lucid_evo_pll_configure, alpha_pll_lucid_evo_enable. A PLL that already runs is not ours (or has users): stop. */
#define V_PLL_ON(u, p, l, alpha) \
	{VidWait, u, 0, VID_CC + (p), 1, 0}, V_WRITE(u, VID_CC + (p) + 0x10, 0x48u << 16 | (l)), V_WRITE(u, VID_CC + (p) + 0x14, alpha), \
	V_WRITE(u, VID_CC + (p) + 0x20, 0x25c400e7u), V_WRITE(u, VID_CC + (p) + 0x24, 0x0a8062e0u), \
	V_WRITE(u, VID_CC + (p) + 0x28, 0xf51dea20u), V_WRITE(u, VID_CC + (p) + 0x18, 8), V_WRITE(u, VID_CC + (p) + 0x1c, 2), \
	V_WRITE(u, VID_CC + (p) + 4, 0), V_SET(u, VID_CC + (p), 4), V_WRITE(u, VID_CC + (p) + 4, 1), \
	{VidWait, u, 1000, VID_CC + (p), V_BIT31, V_BIT31}, V_SET(u, VID_CC + (p) + 0x18, 7), V_SET(u, VID_CC + (p), 1)
#define V_PLL_OFF(p) V_CLR(0, VID_CC + (p), 1), V_CLR(0, VID_CC + (p) + 0x18, 7), V_WRITE(0, VID_CC + (p) + 4, 0)
/* The root clock from its PLL: 1 undivided, 3 halved; hardware may gate it. */
#define V_RCG(u, r, div) \
	V_WRITE(u, VID_CC + (r) + 4, 1u << 20 | 1u << 8 | (div)), V_SET(u, VID_CC + (r), 1), {VidWait, u, 500, VID_CC + (r), 1, 0}
/* The controller's own bus and crystal clocks: the crystal, undivided, as OPPO sets them. */
#define V_RCG_XO(u, r, hw) \
	V_WRITE(u, VID_CC + (r) + 4, (hw) | 1u), V_SET(u, VID_CC + (r), 1), {VidWait, u, 500, VID_CC + (r), 1, 0}
#define V_CLK_ON(u, r)  V_SET(u, VID_CC + (r), 1), {VidWait, u, 500, VID_CC + (r), V_BIT31, 0}
#define V_CLK_OFF(u, r) V_CLR(u, VID_CC + (r), 1)
/* A freerun branch has no hardware vote: its halt is looked at. */
#define V_FREERUN_OFF(u, r) V_CLK_OFF(u, r), {VidExpect, u, 200, VID_CC + (r), V_BIT31, V_BIT31}
/* gdsc.c gdsc_init, gdsc_enable: software control, the waits between its states, on, registers kept. */
#define V_GDSC_ON(u, r, dis) \
	{VidModify, u, 0, VID_CC + (r), 0x00fff006u, 2u << 20 | 2u << 16 | (dis) << 12}, V_CLR(u, VID_CC + (r), 1), V_US(1), \
	{VidWait, u, 2000, VID_CC + (r) + 4, 1u << 16, 1u << 16}, V_US(1), V_SET(u, VID_CC + (r), 1u << 11)
/* Off: no longer up is a must; the "down" bit is only expected, nobody knows what it reads on a domain that was never up. */
#define V_GDSC_OFF(u, r) \
	V_SET(u, VID_CC + (r), 1), V_US(1), {VidWait, u, 2000, VID_CC + (r) + 4, 1u << 16, 0}, \
	{VidExpect, u, 2000, VID_CC + (r) + 4, 1u << 15, 1u << 15}
/* gdsc_set_hwmode: back from hardware control the domain powers up again. */
#define V_GDSC_SW(u, r) V_CLR(u, VID_CC + (r), 2), V_US(1), {VidWait, u, 2000, VID_CC + (r) + 4, 1u << 16, 1u << 16}
#define V_BRIDGE_RESET(u, r) V_WRITE(u, r, 3), V_WRITE(u, r, 2), V_WRITE(u, r, 0)
#define V_NOC_RESET(u, bits) \
	V_WRITE(u, 0x1f000, bits), {VidWaitAny, u, 2000, 0x1f004, bits, 0}, V_WRITE(u, 0x1f008, bits), V_WRITE(u, 0x1f008, 0), \
	V_WRITE(u, 0x1f000, 0), {VidWait, u, 2000, 0x1f004, 0xffffffffu, 0}

/* The clocks the clock controller's own registers need. Linux and Android keep both on for good; so do we. */
static const struct vid_op vid_bus[] VID_CONST = {
	V_NEXT(0, VidNameBus),
	{VidGcc, 0, 0, 0x32004, 1, 1}, {VidGcc, 0, 0, 0x32040, 1, 1}, V_US(10),      /* no halt bit to wait for in Linux or OPPO's */
};
/* The controller: its core, its bus. 360 MHz, the lowest operating point. */
static const struct vid_op vid_ctl_on[] VID_CONST = {
	V_NEXT(0, VidNameClockControl),
	V_SET(0, VID_CC + 0x9f24, 1),
	V_SET(0, VID_CC + 0x8088, 0x03e00000), V_SET(0, VID_CC + 0x80b4, 0x03e00000), V_SET(0, VID_CC + 0x8100, 0x03e00000),
	V_SET(0, VID_CC + 0x812c, 0x03e00000), V_SET(0, VID_CC + 0x8158, 0x03e00000),
	V_SET(0, VID_CC + 0x817c, 1), V_SET(0, VID_CC + 0x81bc, 1), V_SET(0, VID_CC + 0x81b0, 1), V_SET(0, VID_CC + 0x81ac, 1),
	V_RCG_XO(0, 0x8060, 1u << 20), V_RCG_XO(0, 0x8194, 0),
	V_NEXT(0, VidNamePll0), V_PLL_ON(0, 0, 0x12, 0xc000), V_RCG(0, 0x8048, 1),
	V_NEXT(0, VidNameCtlDomain), V_GDSC_ON(0, 0x814c, 6u),
	V_NEXT(0, VidNameCtlClocks), {VidGcc, 0, 0, 0x3202c, 1, 1}, V_US(10), V_CLK_ON(0, 0x8174), V_CLK_ON(0, 0x8164),
};
/* The rest, by the fuses: 480 MHz halved, the lowest operating point. */
static const struct vid_op vid_hw_on[] VID_CONST = {
	V_NEXT(0, VidNamePlls), V_PLL_ON(0, 0x1000, 0x19, 0), V_RCG(0, 0x8030, 3), V_PLL_ON(0, 0x2000, 0x19, 0), V_RCG(0, 0x8018, 3),
	V_NEXT(VID_APV, VidNameApvPll), V_PLL_ON(VID_APV, 0x3000, 0x19, 0), V_RCG(VID_APV, 0x8000, 3),
	V_NEXT(0, VidNameHwDomains), V_GDSC_ON(0, 0x80a8, 6u), V_GDSC_ON(VID_VPP0, 0x8120, 0xfu), V_GDSC_ON(VID_VPP1, 0x80f4, 0xfu),
	V_NEXT(0, VidNameHwClocks), {VidGcc, 0, 0, 0x32018, 1, 1}, V_US(10),
	V_CLR(0, VID_CC + 0x80e4, 8), {VidWaitAny, 0, 2000, VID_CC + 0x80e4, 0xc00, 0},     /* the freerun branch's memory: */
	{VidExpect, 0, 2000, VID_CC + 0x80e4, 0xc00, 0xc00},                                 /* Linux takes either bit, OPPO wants both */
	V_CLK_ON(0, 0x80e0), V_CLK_ON(0, 0x80d0), V_CLK_ON(0, 0x80bc), V_CLK_ON(VID_VPP0, 0x8134), V_CLK_ON(VID_VPP1, 0x8108),
	V_NEXT(VID_APV, VidNameApv), V_GDSC_ON(VID_APV, 0x807c, 0xfu), V_CLK_ON(VID_APV, 0x8090),
	V_WRITE(0, 0xb0088, 0),
};
/* The firmware told where its queues are, and let go. */
#define VID_IOVA      0xff900000u        /* Android's: the end of the streams' range, 0x25800000 to 0xffc00000 */
#define VID_UC_BYTES  0x300000u
#define VID_SFR       0x2fe000u          /* 4 KiB for the reason of a failure, in the firmware's words */
#define VID_MMAP      0x2ff000u
#define VID_DMA_PAGES (VID_UC_BYTES / 4096u)
/* The root clocks of mvs0 and mvs0b at 480 MHz, the PLLs' own, and back at 240, while the core runs. The same chip's clocks in Linux
 * (videocc-kaanapali.c) are shared ones, which the hardware may have gated, and are changed as here (clk-rcg2.c
 * clk_rcg2_shared_force_enable_clear): forced on, seen on, the new divider, the update seen done, no longer forced. An update from before
 * has to be over first; the divider is read back, and at last that neither an update nor the force is left.
 * Not from there: 480 MHz. Linux halves its PLLs and runs these two at 533 with the controller at 800; ours stays at 360. */
#if WUJI_VIDEO && WUJI_VIDEO_FAST
#define V_RCG_LIVE(r, div) \
	{VidWait, 0, 500, VID_CC + (r), 1, 0}, V_SET(0, VID_CC + (r), 2), {VidWait, 0, 500, VID_CC + (r), V_BIT31, 0}, \
	V_WRITE(0, VID_CC + (r) + 4, 1u << 20 | 1u << 8 | (div)), V_SET(0, VID_CC + (r), 1), {VidWait, 0, 500, VID_CC + (r), 1, 0}, \
	{VidWait, 0, 0, VID_CC + (r) + 4, 31, div}, V_CLR(0, VID_CC + (r), 2), {VidWait, 0, 0, VID_CC + (r), 3, 0}
static const struct vid_op vid_fast[] VID_CONST = {V_RCG_LIVE(0x8030, 1), V_RCG_LIVE(0x8018, 1)};
static const struct vid_op vid_slow[] VID_CONST = {V_RCG_LIVE(0x8030, 3), V_RCG_LIVE(0x8018, 3)};
#endif
static const struct vid_op vid_boot[] VID_CONST = {
	V_NEXT(0, VidNameBoot),
	V_WRITE(0, 0xa0064, VID_IOVA), V_WRITE(0, 0xa0068, VID_UC_BYTES), V_WRITE(0, 0xa0054, VID_IOVA), V_WRITE(0, 0xa0050, 1),
	V_WRITE(0, 0xa0060, VID_IOVA + VID_MMAP), V_WRITE(0, 0xa005c, VID_IOVA + VID_SFR + 1), V_WRITE(0, 0xb0078, 1),
	V_WRITE(0, 0xa0048, 1), V_WRITE(0, 0xa0058, 1),      /* the first of these two starts it */
};
/* Once it runs: its doorbell, and the domains under its own control, as Linux does before the first message. */
static const struct vid_op vid_hw_mode[] VID_CONST = {
	V_NEXT(0, VidNameHwMode), V_WRITE(0, 0xa0148, 1), V_WRITE(0, 0xa0168, 0),
	V_BRIDGE_RESET(VID_APV, 0xa0174), V_BRIDGE_RESET(0, 0xa0160),
	V_SET(0, VID_CC + 0x80a8, 2), V_SET(VID_VPP0, VID_CC + 0x8120, 2), V_SET(VID_VPP1, VID_CC + 0x80f4, 2), V_SET(VID_APV, VID_CC + 0x807c, 2),
	V_US(1),
};
/* The way down after a run, each table in this order. 0xb0080 bit 1: the core's registers from 0 to 0x1ffff have power. */
static const struct vid_op vid_apv_idle[] VID_CONST = {
	V_NEXT(0, VidNameSwMode), V_GDSC_SW(0, 0x80a8), V_GDSC_SW(VID_VPP0, 0x8120), V_GDSC_SW(VID_VPP1, 0x80f4), V_GDSC_SW(VID_APV, 0x807c),
	{VidWait, 0, 2000, 0xb0080, 2, 2},
	V_NEXT(VID_APV, VidNameApvIdle), V_WRITE(VID_APV, 0xb0088, 0), {VidLpi, VID_APV, 0, 0xe0000, 0, 0},
	V_NOC_RESET(VID_APV, 0x080200), V_BRIDGE_RESET(VID_APV, 0xa0174),
};
static const struct vid_op vid_apv_off[] VID_CONST = {
	V_NEXT(VID_APV, VidNameApvOff), V_CLK_OFF(VID_APV, 0x8090), V_GDSC_OFF(VID_APV, 0x807c),
};
static const struct vid_op vid_hw_idle[] VID_CONST = {
	V_NEXT(0, VidNameHwIdle), V_WRITE(0, 0xb0088, 0), {VidExpect, 0, 20000, 0x70, 0x7103, 0x7103}, {VidLpi, 0, 0, 0xe0000, 0, 0},
	V_NOC_RESET(0, 0x70103), V_BRIDGE_RESET(0, 0xa0160),
};
static const struct vid_op vid_hw_off[] VID_CONST = {
	V_NEXT(0, VidNameHwOff), V_CLK_OFF(VID_VPP1, 0x8108), V_CLK_OFF(VID_VPP0, 0x8134), V_CLK_OFF(0, 0x80bc), V_CLK_OFF(0, 0x80d0),
	V_SET(0, VID_CC + 0x80e4, 8), V_FREERUN_OFF(0, 0x80e0), {VidGcc, 0, 0, 0x32018, 1, 0},
	V_GDSC_OFF(VID_VPP1, 0x80f4), V_GDSC_OFF(VID_VPP0, 0x8120), V_GDSC_OFF(0, 0x80a8),
};
static const struct vid_op vid_ctl_idle[] VID_CONST = {
	V_NEXT(0, VidNameCtlIdle), V_WRITE(0, 0xa0168, 3), V_WRITE(0, 0xb005c, 1), {VidWait, 0, 2000, 0xb0060, 1, 1}, V_WRITE(0, 0xb005c, 0),
	{VidLpi, 0, 0, 0xe002c, 0, 0}, V_WRITE(0, 0xb0054, 0), {VidExpect, 0, 2000, 0xb0058, 0xffffffffu, 0},
};
/* Both freerun branches are reset here, mvs0c's (0x8174) and mvs0's (0x80e0). */
static const struct vid_op vid_ctl_off[] VID_CONST = {
	V_NEXT(0, VidNameCtlOff), V_CLK_OFF(0, 0x8164), V_FREERUN_OFF(0, 0x8174), {VidGcc, 0, 0, 0x3202c, 1, 0}, V_GDSC_OFF(0, 0x814c),
	V_NEXT(0, VidNameResets), {VidGcc, 0, 0, 0x32018, 4, 4}, {VidGcc, 0, 0, 0x3202c, 4, 4}, V_SET(0, VID_CC + 0x8174, 4),
	V_SET(0, VID_CC + 0x80e0, 4), V_US(450), {VidGcc, 0, 0, 0x32018, 4, 0}, {VidGcc, 0, 0, 0x3202c, 4, 0}, V_CLR(0, VID_CC + 0x8174, 4),
	V_CLR(0, VID_CC + 0x80e0, 4),
	V_PLL_OFF(0x3000), V_PLL_OFF(0x2000), V_PLL_OFF(0x1000), V_PLL_OFF(0),
};
#define VID_COUNT(t) ((unsigned)(sizeof(t) / sizeof((t)[0])))

/* ---- the firmware: one whole .mbn (ELF32, every segment in the file) ---- */
#define VID_FW_PA   0x9a600000ull       /* wuji DT video_region@9a600000 */
#define VID_FW_SIZE 0x00800000ull
struct vid_phdr {
	uint32_t type, offset, vaddr, paddr, filesz, memsz, flags, align;
};

/* 0, or a negative number naming the check that failed. Whatever passes is read inside the file and lands inside the region:
 * WujiAudioPas.c, which loads it, looks for missing pieces in other files, and does not look for overlaps. */
static inline int
vid_image_check(const uint8_t *img, size_t size, uint64_t region)
{
	uint32_t phoff, hash = 0;
	uint64_t lo = ~0ull, hi = 0;
	struct vid_phdr p, q;

	if (size < 52 || memcmp(img, "\177ELF\1", 5)) {
		return -1;
	}
	memcpy(&phoff, img + 28, 4);
	const uint32_t n = (uint32_t)img[44] | (uint32_t)img[45] << 8;
	if (n < 2 || n > 64 || phoff & 3 || (uint64_t)phoff + n * sizeof(p) > size) {
		return -2;
	}
	for (uint32_t i = 0; i < n; i++) {
		memcpy(&p, img + phoff + i * sizeof(p), sizeof(p));
		if ((uint64_t)p.offset + p.filesz > size) {
			return -3;
		}
		const uint32_t kind = p.flags >> 24 & 7;
		if (!i && (p.type == 1 || p.offset || p.filesz < phoff + n * sizeof(p) || p.filesz > 0x10000)) {
			return -4;              /* the headers, what TrustZone is shown first */
		}
		if (i && kind == 2) {
			if (hash || !p.filesz || p.filesz > 0x10000) {
				return -5;
			}
			hash = i;
		}
		if (p.type != 1 || kind == 2 || !p.memsz) {
			continue;
		}
		if (p.filesz > p.memsz || p.paddr & 3 || !(p.flags >> 27 & 1)) {
			return -6;              /* not relocatable: it would go to its own address, not to the region */
		}
		const uint64_t end = ((uint64_t)p.paddr + p.memsz + 0xfff) & ~0xfffull;
		lo = p.paddr < lo ? p.paddr : lo;
		hi = end > hi ? end : hi;
		for (uint32_t j = 1; j < i; j++) {
			memcpy(&q, img + phoff + j * sizeof(q), sizeof(q));
			if (q.type == 1 && (q.flags >> 24 & 7) != 2 && q.memsz && p.paddr < (uint64_t)q.paddr + q.memsz &&
			    q.paddr < (uint64_t)p.paddr + p.memsz) {
				return -7;
			}
		}
	}
	return !hash ? -5 : lo == ~0ull || hi - lo > region ? -8 : 0;
}

/* ---- the queues: 456 bytes of headers, then three rings of 32-bit words ---- */
enum { VidCommands, VidMessages, VidDebug, VidQueues };
#define VID_RING_AT(q)    (456u + (q) * 0xc8000u)
#define VID_RING_WORDS    0x32000u
#define VID_QUEUE_HDR(q)  (72u + 14u * (q))     /* in words */
enum { VidQueueReadAt = 12, VidQueueWriteAt = 13 };

static inline void
vid_queues_init(volatile uint32_t *uc)
{
	wuji_carve_store((volatile uint8_t *)uc, NULL, 0, VID_UC_BYTES);
	uc[1] = 456;
	uc[2] = 288;
	uc[3] = 56;
	uc[4] = uc[5] = VidQueues;
	for (unsigned q = 0; q < VidQueues; q++) {
		volatile uint32_t *h = uc + VID_QUEUE_HDR(q);
		h[0] = 1;
		h[1] = VID_IOVA + VID_RING_AT(q);
		h[2] = 0x0101u << 16 | q;
		h[3] = VID_RING_WORDS;
		h[6] = h[7] = 1;
		h[8] = q != VidDebug;
	}
	uc[VID_SFR / 4] = 4096;
	uc[VID_MMAP / 4] = 1;
}

static inline bool
vid_queue_put(volatile uint32_t *uc, const uint32_t *words, uint32_t n)
{
	volatile uint32_t *h = uc + VID_QUEUE_HDR(VidCommands), *ring = uc + VID_RING_AT(VidCommands) / 4;
	const uint32_t rd = h[VidQueueReadAt], wr = h[VidQueueWriteAt];
	if (rd >= VID_RING_WORDS || wr >= VID_RING_WORDS || (rd + VID_RING_WORDS - wr - 1) % VID_RING_WORDS < n) {
		return false;
	}
	for (uint32_t i = 0; i < n; i++) {
		ring[(wr + i) % VID_RING_WORDS] = words[i];
	}
	h[9] = 0;                       /* tx_req: no room asked for */
	WUJI_CARVE_BARRIER();
	h[VidQueueWriteAt] = (wr + n) % VID_RING_WORDS;
	WUJI_CARVE_BARRIER();
	return true;
}

/* The next message, or entry of the debug queue: its words, 0 none, -1 the queue makes no sense. One longer than the buffer is dropped
 * (its first words are given). */
static inline int
vid_queue_get(volatile uint32_t *uc, unsigned q, uint32_t *words, uint32_t capacity)
{
	volatile uint32_t *h = uc + VID_QUEUE_HDR(q), *ring = uc + VID_RING_AT(q) / 4;
	const uint32_t rd = h[VidQueueReadAt], wr = h[VidQueueWriteAt];
	if (rd >= VID_RING_WORDS || wr >= VID_RING_WORDS) {
		return -1;
	}
	if (rd == wr) {
		return 0;
	}
	WUJI_CARVE_BARRIER();
	const uint32_t bytes = ring[rd], n = bytes / 4, used = (wr + VID_RING_WORDS - rd) % VID_RING_WORDS;
	if (bytes & 3 || n < (q == VidDebug ? 4 : 8) || n > used) {
		return -1;
	}
	const uint32_t take = n < capacity ? n : capacity;
	for (uint32_t i = 0; i < take; i++) {
		words[i] = ring[(rd + i) % VID_RING_WORDS];
	}
	WUJI_CARVE_BARRIER();
	h[VidQueueReadAt] = (rd + n) % VID_RING_WORDS;
	WUJI_CARVE_BARRIER();
	return (int)take;
}

/* ---- messages: a header of 8 words, then packets of 8 words and their payload ---- */
#define VID_INIT          0x01000001u
#define VID_VERSION       0x03000001u
#define VID_MESSAGE_WORDS 1024u          /* the firmware's longest */
struct vid_message {
	uint32_t w[8 + 8 * 9];
	uint32_t n;
};
static inline void
vid_add(struct vid_message *m, uint32_t type, uint32_t flags, uint32_t payload_kind, uint32_t id, uint32_t value)
{
	const uint32_t words = payload_kind ? 9 : 8;
	uint32_t *p = m->w + m->n;
	p[0] = 4 * words;
	p[1] = type;
	p[2] = flags;
	p[3] = payload_kind;
	p[5] = id;
	if (payload_kind) {
		p[8] = value;
	}
	m->n += words;
	m->w[0] = 4 * m->n;
	m->w[7]++;
}
/* SYS_INIT with the memory's layout (UBWC: channels, MAL, highest bank bit, swizzles, spreading), as Linux and Android send it. */
static inline void
vid_message_init(struct vid_message *m)
{
	static const uint32_t layout[7] VID_CONST = {8, 32, 16, 0, 1, 1, 1};
	memset(m, 0, sizeof(*m));
	m->n = 8;
	vid_add(m, VID_INIT, 1 | 2 | 4, 1, 0, 1);       /* interrupt, response, not to be discarded */
	for (uint32_t i = 0; i < 7; i++) {
		vid_add(m, 0x03000003u + i, 0, 1, 1 + i, layout[i]);
	}
}
static inline void
vid_message_version(struct vid_message *m)
{
	memset(m, 0, sizeof(*m));
	m->n = 8;
	m->w[2] = 1;
	vid_add(m, VID_VERSION, 1 | 2 | 8, 0, 8, 0);    /* interrupt, response, read */
}

struct vid_answer {
	bool ready;                     /* SYS_INIT succeeded */
	uint32_t error;                 /* the packet that reports one, or VID_INIT itself */
	uint32_t error_flags;
	char version[128];
};
/* false: its lengths make no sense. */
static inline bool
vid_message_read(const uint32_t *w, uint32_t n, struct vid_answer *a)
{
	if (n < 8 || w[0] != 4 * n) {
		return false;
	}
	uint32_t at = 8;
	for (uint32_t i = 0; i < w[7]; i++) {
		if (n - at < 8 || w[at] & 3 || w[at] < 32 || w[at] / 4 > n - at) {
			return false;
		}
		const uint32_t type = w[at + 1], flags = w[at + 2], bytes = w[at] - 32;
		if (flags & 8 || (type >= 0x04000000u && type <= 0x040000ffu) || (type >= 0x05000000u && type <= 0x05ffffffu) || (type == VID_INIT && !(flags & 1))) {
			a->error = type;
			a->error_flags = flags;
		} else if (type == VID_INIT) {
			a->ready = true;
		} else if (type == VID_VERSION) {
			const uint8_t *s = (const uint8_t *)(w + at + 8);
			uint32_t to = 0;
			for (uint32_t k = 0; k < bytes && to < sizeof(a->version) - 1; k++) {
				if (s[k] > ' ' && s[k] < 0x7f) {
					a->version[to++] = (char)s[k];
				} else if (to && a->version[to - 1] != ' ') {
					a->version[to++] = ' ';
				}
			}
			while (to && a->version[to - 1] == ' ') {
				to--;
			}
			a->version[to] = 0;
		}
		at += w[at] / 4;
	}
	return true;
}

/* ---- the apps SMMU ---- */
/* The decoder's buffers: from 1 GiB, above the 600 MB the streams must not touch (Linux iris 0275: a stream that is not the pixel one
 * resets the machine there), up to the 2 MiB in which the queues begin: 3064 MiB. More there is not: addresses have 32 bits, and from
 * 0xffc00000 on they are not this context's (the vendor's device tree, and what up(StProtect) tells TrustZone). The tables of levels 2
 * and 3 are filled in while the bank is off and stay; at work only leaves change, between "nothing" and a page. */
#define VID_WINDOW        0x40000000u
#define VID_WINDOW_BYTES  0xbf800000u
#define VID_WINDOW_GAP    0x4000u        /* nothing between two buffers: an overrun faults, and its address tells whose it is */
#define VID_BUFFERS       256u
#define VID_LEAF_ADDRESS  0x0000fffffffff000ull
struct vid_span {
	uint32_t iova, bytes;           /* bytes 0: a free entry */
};
/* The first place where bytes and the gaps around them fit; 0 none. */
static inline uint32_t
vid_window_find(const struct vid_span *s, uint32_t bytes)
{
	const uint64_t end = (uint64_t)VID_WINDOW + VID_WINDOW_BYTES;
	uint64_t at = VID_WINDOW + VID_WINDOW_GAP;
	for (unsigned i = 0; i < VID_BUFFERS; i++) {
		if (s[i].bytes && at < (uint64_t)s[i].iova + s[i].bytes + VID_WINDOW_GAP && s[i].iova < at + bytes + VID_WINDOW_GAP) {
			at = (uint64_t)s[i].iova + s[i].bytes + VID_WINDOW_GAP;
			i = ~0u;                /* at only grows: at most VID_BUFFERS rounds */
		}
	}
	return at + bytes + VID_WINDOW_GAP <= end ? (uint32_t)at : 0;
}
#define VID_FAULTS        0xc00001feu     /* of a bank's FSR; bits 9 and 10 only say how the tables are */

#define VID_STREAMS 4u
static const uint16_t vid_streams[VID_STREAMS] VID_CONST = {0x1940, 0x1943, 0x1944, 0x1a20};    /* DT iommus, no mask */
#define VID_ACTLR 0x103u                /* DT qcom,actlr, the same for the four */

/* The first four free slots, and the banks that valid slots point at. 0; -1 a stream is taken; -2 not enough slots. */
static inline int
vid_smmu_plan(const uint32_t *smr, const uint32_t *s2cr, unsigned slots, unsigned slot[VID_STREAMS], uint64_t used[4])
{
	unsigned found = 0;
	memset(used, 0, 4 * sizeof(used[0]));
	for (unsigned i = 0; i < slots; i++) {
		if (!(smr[i] >> 31)) {
			if (found < VID_STREAMS) {
				slot[found++] = i;
			}
			continue;
		}
		for (unsigned s = 0; s < VID_STREAMS; s++) {
			if (!((smr[i] ^ vid_streams[s]) & ~(smr[i] >> 16) & 0x7fff)) {
				return -1;
			}
		}
		used[(s2cr[i] & 255) / 64] |= 1ull << (s2cr[i] & 63);
	}
	return found == VID_STREAMS ? 0 : -2;
}
#endif
