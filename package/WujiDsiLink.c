/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * WujiDsiLink.h. The boot loader runs the four data lanes at 1160.4 Mbit/s each, where a picture takes 7.1 ms: too long for 144 and 165 Hz. The vendor's
 * driver runs them at 1488.8 for all of the panel's rates, and writes the whole of the PHY and the PLL again each time that it lets the link's clocks run
 * after an idle screen (msm_drm: dsi_pll_3nm_configure, dsi_phy_hw_v7_2_enable), without a command to the panel. That is done once here: the same writes
 * in the same order. The PHY keeps its power, so what the vendor does for one that has lost it is left out (PHY 114, 1ac, the wait of 500 us).
 * The way back is the same again but for the last write to each address, which then has what the boot loader had left there.
 * Bytes and pixels come from the PLL through two root clocks of DISP_CC and three branches, all of which stand still meanwhile.
 */
#include <sys/errno.h>
#include <mach/mach_time.h>
#include <IOKit/IOLib.h>
#include "WujiLog.h"
#include "WujiDsiLink.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
uint32_t wuji_backlight_dsi0_read(uint32_t reg);   /* WujiBacklight.cpp */

#define LINK_PHY_PA   0x9ac1000u   /* DSI0's; its PLL at +500 */
#define LINK_CC_PA    0x9ba2000u   /* DISP_CC */
#define LINK_GATE     0xf000u      /* 0x9bb1000: the hardware's own gates, bits 5, 7 and 9 those of the byte, pixel and PHY clocks */
#define GATE_BITS     0x2a0u
#define BYTE_CMD      0x8194u      /* the configuration behind it */
#define PIXEL_CMD     0x811cu
#define BYTE_BRANCH   0x8044u
#define INTF_BRANCH   0x8048u
#define PIXEL_BRANCH  0x8004u
#define PLL_LOCK      0x6b0u
#define LINK_CONST    __attribute__((section("__DATA_CONST,__const")))
#define LINK_LOG(...) WUJI_LOG("wuji dsi link: " __VA_ARGS__)

/* One write: the PHY's offset, the value for 1489, the value for 1160. L: the last one to that address, and the value stays: it is compared. */
#define L 0x8000u
struct link_row { uint16_t at; uint8_t fast, slow; };
static const struct link_row link_phy_rows[] LINK_CONST = {
	{0x24, 0x60, 0x60}, {0x3c, 0x0, 0x0}, {0x1c, 0x0, 0x0}, {0x114 | L, 0x4, 0x4}, {0x34 | L, 0x21, 0x21}, {0x38 | L, 0x84, 0x84}, {0x20 | L, 0x57, 0x56}, {0x110 | L, 0x19, 0x19},
	{0x30, 0x0, 0x0}, {0x10c | L, 0x1, 0x1}, {0xec | L, 0xff, 0x9c}, {0x104 | L, 0xff, 0x0}, {0xf4 | L, 0x3c, 0x3d}, {0xf8 | L, 0x3c, 0x38}, {0x100 | L, 0x55, 0x55}, {0x24, 0x7f, 0x7f},
	{0xa0 | L, 0x1f, 0x1f}, {0x2c | L, 0x64, 0x0}, {0x14, 0x0, 0x0}, {0xb4 | L, 0x0, 0x0}, {0xb8 | L, 0x2f, 0x26}, {0xbc | L, 0xd, 0xa}, {0xc0 | L, 0xd, 0xa}, {0xc4 | L, 0x1e, 0x1b},
	{0xc8 | L, 0x1c, 0x19}, {0xcc | L, 0xc, 0xa}, {0xd0 | L, 0xd, 0xa}, {0xd4 | L, 0xc, 0xa}, {0xd8 | L, 0x2, 0x2}, {0xdc | L, 0x4, 0x4}, {0xe0 | L, 0x0, 0x0}, {0xe4 | L, 0x27, 0x20},
	{0xe8 | L, 0x11, 0xf}, {0x214, 0x0, 0x0}, {0x210 | L, 0x0, 0x0}, {0x294 | L, 0x0, 0x0}, {0x290 | L, 0x0, 0x0}, {0x314 | L, 0x0, 0x0}, {0x310 | L, 0x0, 0x0}, {0x394 | L, 0x0, 0x0},
	{0x390 | L, 0x0, 0x0}, {0x414 | L, 0x0, 0x0}, {0x410 | L, 0x0, 0x0}, {0x214 | L, 0x3, 0x3}, {0x200 | L, 0x0, 0x0}, {0x204 | L, 0x0, 0x0}, {0x208 | L, 0xa, 0xa}, {0x218 | L, 0x40, 0x40},
	{0x280 | L, 0x0, 0x0}, {0x284 | L, 0x0, 0x0}, {0x288 | L, 0xa, 0xa}, {0x298 | L, 0x40, 0x40}, {0x300 | L, 0x0, 0x0}, {0x304 | L, 0x0, 0x0}, {0x308 | L, 0xa, 0xa}, {0x318 | L, 0x40, 0x40},
	{0x380 | L, 0x0, 0x0}, {0x384 | L, 0x0, 0x0}, {0x388 | L, 0xa, 0xa}, {0x398 | L, 0x46, 0x46}, {0x400 | L, 0x0, 0x0}, {0x404 | L, 0x0, 0x0}, {0x408 | L, 0x8a, 0x8a}, {0x418 | L, 0x41, 0x41},
};
static const struct link_row link_pll_rows[] LINK_CONST = {
	{0x500 | L, 0x0, 0x0}, {0x508 | L, 0x3f, 0x3f}, {0x50c | L, 0x0, 0x0}, {0x514 | L, 0x0, 0x0}, {0x51c | L, 0x80, 0x80}, {0x528 | L, 0x0, 0xc0}, {0x52c | L, 0x0, 0x0}, {0x530 | L, 0x10, 0x10},
	{0x534 | L, 0x20, 0x20}, {0x538 | L, 0x10, 0x10}, {0x53c | L, 0x2, 0x2}, {0x540 | L, 0x1c, 0x1c}, {0x548 | L, 0x0, 0x0}, {0x54c | L, 0x2, 0x2}, {0x550 | L, 0x20, 0x20}, {0x554 | L, 0x0, 0x0},
	{0x558 | L, 0xff, 0xff}, {0x55c | L, 0x0, 0x0}, {0x560 | L, 0xa, 0xa}, {0x564 | L, 0x25, 0x25}, {0x568, 0xba, 0xba}, {0x56c | L, 0x4f, 0x4f}, {0x570 | L, 0xa, 0xa}, {0x574 | L, 0x0, 0x0},
	{0x578, 0xc, 0xc}, {0x57c | L, 0x20, 0x20}, {0x580 | L, 0x0, 0x0}, {0x584 | L, 0xff, 0xff}, {0x588 | L, 0x10, 0x10}, {0x58c | L, 0x46, 0x46}, {0x598 | L, 0x54, 0x54}, {0x59c | L, 0x0, 0x0},
	{0x5a0 | L, 0x0, 0x0}, {0x5a4 | L, 0x40, 0x40}, {0x5ac | L, 0x4, 0x3f}, {0x5b0 | L, 0x0, 0x0}, {0x5b4 | L, 0x0, 0x0}, {0x5b8, 0x0, 0x0}, {0x5bc, 0x10, 0x10}, {0x5c0 | L, 0x0, 0x0},
	{0x5c4 | L, 0x8, 0x8}, {0x5c8, 0x8, 0x8}, {0x5dc | L, 0x0, 0x0}, {0x600 | L, 0x3, 0x3}, {0x604 | L, 0x0, 0x0}, {0x608 | L, 0x0, 0x0}, {0x60c | L, 0x0, 0x0}, {0x610 | L, 0x0, 0x0},
	{0x614 | L, 0x0, 0x0}, {0x618 | L, 0x0, 0x0}, {0x61c | L, 0x0, 0x0}, {0x620, 0x0, 0x0}, {0x624, 0x0, 0x0}, {0x628, 0x0, 0x0}, {0x62c, 0x0, 0x0}, {0x630, 0x0, 0x0},
	{0x634, 0x0, 0x0}, {0x638 | L, 0x0, 0x0}, {0x63c | L, 0x0, 0x0}, {0x640 | L, 0x0, 0x0}, {0x644 | L, 0x0, 0x0}, {0x648 | L, 0x0, 0x0}, {0x64c | L, 0x0, 0x0}, {0x650, 0x0, 0x0},
	{0x654 | L, 0x0, 0x0}, {0x658, 0x40, 0x40}, {0x65c | L, 0x40, 0x40}, {0x660, 0xc, 0xc}, {0x664 | L, 0xa, 0xa}, {0x668, 0xc0, 0xc0}, {0x66c | L, 0x0, 0x0}, {0x670, 0x54, 0x54},
	{0x674 | L, 0x54, 0x54}, {0x678, 0x4c, 0x4c}, {0x67c | L, 0x4c, 0x4c}, {0x680 | L, 0x3, 0x3}, {0x684 | L, 0x0, 0x0}, {0x688 | L, 0x0, 0x0}, {0x68c | L, 0x0, 0x0}, {0x690, 0x80, 0x80},
	{0x694, 0x6, 0x6}, {0x698 | L, 0x19, 0x0}, {0x69c | L, 0x0, 0x0}, {0x6a0 | L, 0x0, 0x0}, {0x6a4 | L, 0x40, 0x40}, {0x6a8 | L, 0x20, 0x20}, {0x6ac | L, 0x0, 0x0}, {0x6b0, 0x0, 0x0},
	{0x6b4, 0x0, 0x0}, {0x6b8, 0x0, 0x0}, {0x6cc, 0x0, 0x0}, {0x6c0, 0x0, 0x0}, {0x6c4, 0x0, 0x0}, {0x6c8, 0x0, 0x0}, {0x6bc, 0x0, 0x0}, {0x6d0 | L, 0x0, 0x0},
	{0x6d4 | L, 0x2, 0x8b}, {0x6d8 | L, 0x11, 0x5}, {0x6dc | L, 0x0, 0x2}, {0x6e0 | L, 0x0, 0x14}, {0x6e4 | L, 0x80, 0x0}, {0x6e8 | L, 0x0, 0x2}, {0x6ec | L, 0x0, 0x0}, {0x6f0 | L, 0x0, 0x4f},
	{0x6f4, 0x0, 0x0}, {0x6f8, 0x0, 0x0}, {0x6fc | L, 0x0, 0x0}, {0x700 | L, 0x0, 0x0}, {0x704 | L, 0x0, 0x0}, {0x708 | L, 0x0, 0x0}, {0x70c | L, 0x0, 0x0}, {0x710 | L, 0x0, 0x0},
	{0x714 | L, 0x0, 0x0}, {0x718, 0x0, 0x0}, {0x71c, 0x0, 0x0}, {0x720 | L, 0x0, 0x0}, {0x724 | L, 0x0, 0x0}, {0x728 | L, 0x1d, 0x1d}, {0x72c | L, 0x1c, 0x1c}, {0x730 | L, 0xff, 0x11},
	{0x734 | L, 0x22, 0x22}, {0x738 | L, 0x9, 0x9}, {0x73c | L, 0x0, 0x0}, {0x740, 0x0, 0x0}, {0x744 | L, 0x0, 0x0}, {0x748, 0x40, 0x40}, {0x74c | L, 0x0, 0x0}, {0x750, 0x10, 0x10},
	{0x754 | L, 0x10, 0x10}, {0x75c | L, 0x3, 0x3}, {0x5bc | L, 0x12, 0x12}, {0x5e0 | L, 0x26, 0x1e}, {0x5e4 | L, 0x9d, 0x8}, {0x5e8 | L, 0x16, 0xe0}, {0x5ec | L, 0x3, 0x0}, {0x658 | L, 0x40, 0x40},
	{0x694 | L, 0x6, 0x6}, {0x750 | L, 0x10, 0x10}, {0x748 | L, 0x20, 0x20}, {0x758 | L, 0x1, 0x1}, {0x740 | L, 0x8, 0x8}, {0x518 | L, 0x1, 0x1}, {0x504 | L, 0x3, 0x3}, {0x510 | L, 0x0, 0x0},
	{0x520 | L, 0x0, 0x0}, {0x524 | L, 0x4e, 0x4e}, {0x544 | L, 0x40, 0x40}, {0x568 | L, 0xba, 0xba}, {0x578 | L, 0xc, 0xc}, {0x5a8 | L, 0x0, 0x0}, {0x5b8 | L, 0x0, 0x0}, {0x5c8 | L, 0x8, 0x8},
	{0x660 | L, 0xa, 0xa}, {0x668 | L, 0xc0, 0xc0}, {0x670, 0x84, 0x84}, {0x670 | L, 0x82, 0x82}, {0x678 | L, 0x4c, 0x4c}, {0x690 | L, 0x80, 0x80}, {0x590, 0x29, 0x29}, {0x590 | L, 0x2f, 0x2f},
	{0x594, 0x2a, 0x2a}, {0x594 | L, 0x3f, 0x3f}, {0x760 | L, 0x22, 0x22}, {0x620 | L, 0xe3, 0x0}, {0x624 | L, 0x1, 0x0}, {0x628 | L, 0x2e, 0x0}, {0x62c | L, 0x1, 0x0}, {0x630 | L, 0x2, 0x0},
	{0x634 | L, 0x0, 0x0}, {0x650 | L, 0x2, 0x0},
};
#define PLL_STATIC 130u   /* so many of them before the dividers */
/* What the steps around the tables leave, compared as well. */
static const struct link_row link_rest[] LINK_CONST = {
	{0x10, 0x51, 0x51}, {0x14, 0x20, 0x30}, {0x1c, 1, 1}, {0x24, 0x7f, 0x7f}, {0x28, 0, 0}, {0x30, 4, 4}, {0x3c, 1, 1}, {0x128, 0, 0},
};
/* The two roots: command, what the configuration is on the PLL, on the crystal; the command's bits of something written and not taken yet. */
struct link_root { uint32_t cmd, pll, xo, pending; };
static const struct link_root link_roots[2] LINK_CONST = {{BYTE_CMD, 0x100201u, 0x100001u, 0x10u}, {PIXEL_CMD, 0x102100u, 0x102000u, 0xf0u}};
/* DISP_CC otherwise: the pixel clock's M, N, D and the interface's divider. */
static const uint32_t link_ratio[][2] LINK_CONST = {{0x8124u, 2}, {0x8128u, 0xfe}, {0x812cu, 0xfd}, {0x81acu, 1}};
#define COUNT(a) (sizeof(a) / sizeof *(a))

static volatile uint32_t *link_phy, *link_cc;

/* The kernel's __TEXT_EXEC is nearly full, and none of this is in a hurry. */
#pragma clang attribute push (__attribute__((minsize)), apply_to = function)

static uint32_t
phy_rd(uint32_t at)
{
	const uint32_t v = link_phy[at / 4u];
	__asm__ volatile ("dsb ld" ::: "memory");
	return v;
}
static void
phy_wr(uint32_t at, uint32_t v)
{
	link_phy[at / 4u] = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}
static uint32_t
cc_rd(uint32_t at)
{
	const uint32_t v = link_cc[at / 4u];
	__asm__ volatile ("dsb ld" ::: "memory");
	return v;
}
static void
cc_wr(uint32_t at, uint32_t v)
{
	link_cc[at / 4u] = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}
/* 20 ms at most, as for the MDP clock: what is still under way after that is not touched again, and then there is no picture until the next boot. */
static bool
cc_is(uint32_t at, uint32_t mask, uint32_t want)
{
	for (unsigned us = 0; (cc_rd(at) & mask) != want; us++) {
		if (us == 20000u) {
			return false;
		}
		delay(1);
	}
	return true;
}

static bool
link_is(const struct link_row *row, size_t n, bool fast, bool all)
{
	for (; n--; row++) {
		const uint32_t at = row->at & ~L, want = fast ? row->fast : row->slow, is = (all || (row->at & L)) ? phy_rd(at) : want;
		if (is != want) {
			LINK_LOG("PHY %x is %x, not %x as at %u\n", at, is, want, fast ? 1489u : 1160u);
			return false;
		}
	}
	return true;
}

bool
wuji_link_runs(void)
{
	return (phy_rd(PLL_LOCK) & 1u) && !((cc_rd(BYTE_CMD) | cc_rd(PIXEL_CMD) | cc_rd(BYTE_BRANCH) | cc_rd(INTF_BRANCH) | cc_rd(PIXEL_BRANCH)) >> 31) &&
	    (cc_rd(BYTE_BRANCH) & cc_rd(INTF_BRANCH) & cc_rd(PIXEL_BRANCH) & 1u);
}

uint32_t
wuji_link_rate(void)
{
	if (!link_phy) {
		LINK_LOG("next: DSI0's PHY %#x, DISP_CC %#x and its gates at +%x (reads)\n", LINK_PHY_PA, LINK_CC_PA, LINK_GATE);
		IOSleep(1200);
		link_cc = (volatile uint32_t *)ml_io_map(LINK_CC_PA, 0x10000);
		link_phy = link_cc ? (volatile uint32_t *)ml_io_map(LINK_PHY_PA, 0x1000) : NULL;
		if (!link_phy) {
			return 0;
		}
		LINK_LOG("gates %x, PHY 138 %x, 1c0 %x, DSI0 bc %x, cc %x\n", cc_rd(LINK_GATE), phy_rd(0x138), phy_rd(0x1c0), wuji_backlight_dsi0_read(0xbc), wuji_backlight_dsi0_read(0xcc));
	}
	const bool fast = phy_rd(0x5e0) == 0x26u;
	if (!link_is(link_phy_rows, COUNT(link_phy_rows), fast, false) || !link_is(link_pll_rows, COUNT(link_pll_rows), fast, false) || !link_is(link_rest, COUNT(link_rest), fast, true)) {
		return 0;
	}
	bool good = wuji_link_runs() && (phy_rd(0x140) & 1u) && (phy_rd(0x1ac) & 1u);
	for (unsigned i = 0; i < 2; i++) {
		const struct link_root *r = &link_roots[i];
		good = good && !(cc_rd(r->cmd) & (r->pending | 3u)) && cc_rd(r->cmd + 4u) == r->pll;
	}
	for (unsigned i = 0; i < COUNT(link_ratio); i++) {
		good = good && cc_rd(link_ratio[i][0]) == link_ratio[i][1];
	}
	if (!good) {
		LINK_LOG("not running: lock %x, PHY 140 %x, 1ac %x, byte %x %x, pixel %x %x, branches %x %x %x\n", phy_rd(PLL_LOCK), phy_rd(0x140), phy_rd(0x1ac), cc_rd(BYTE_CMD),
		    cc_rd(BYTE_CMD + 4u), cc_rd(PIXEL_CMD), cc_rd(PIXEL_CMD + 4u), cc_rd(BYTE_BRANCH), cc_rd(INTF_BRANCH), cc_rd(PIXEL_BRANCH));
		return 0;
	}
	return fast ? 1489u : 1160u;
}

static bool
lanes_still(void)
{
	const uint32_t lanes = 0x1fu | (phy_rd(0x18) & 0x20u);
	return (phy_rd(0x14c) & lanes) == lanes;
}

bool
wuji_link_quiet(void)
{
	for (unsigned us = 0; wuji_backlight_dsi0_read(0x8) & 7u; us += 20u) {
		if (us >= 20000u) {
			LINK_LOG("DSI0 is busy: %x\n", wuji_backlight_dsi0_read(0x8));
			return false;
		}
		delay(20);
	}
	for (unsigned us = 0; !lanes_still(); us++) {
		if (us == 100u) {
			LINK_LOG("a lane does not stop: %x\n", phy_rd(0x14c));
			return false;
		}
		delay(1);
	}
	return true;
}

bool
wuji_link_errors(uint32_t seen[5], bool first)
{
	static const uint32_t bits[5][2] LINK_CONST = {{0x8, 1u << 31}, {0xc, 0xcccc0480u}, {0x68, 0x1938000u}, {0xb4, 0x11111u}, {0xc0, 0x111u}};
	bool more = false;
	for (unsigned i = 0; i < 5; i++) {
		const uint32_t is = wuji_backlight_dsi0_read(bits[i][0]) & bits[i][1];
		if (!first && (is & ~seen[i])) {
			LINK_LOG("DSI0 %x: %x, before %x\n", bits[i][0], is, seen[i]);
			more = true;
		}
		seen[i] = first ? is : seen[i];
	}
	return more;
}

/* One root to the PLL or the crystal. An update that is under way is waited for, never written over; a root that is off takes none, so it is forced on for it,
 * and if it does not come on nothing is written. The force goes when no update is left: it was not there before. false: it may still go there later. */
static bool
root_to(const struct link_root *r, bool pll)
{
	const uint32_t want = pll ? r->pll : r->xo;
	if (!cc_is(r->cmd, 1u, 0)) {
		return false;
	}
	bool took = true;
	if (cc_rd(r->cmd + 4u) != want || (cc_rd(r->cmd) & r->pending)) {
		if (cc_rd(r->cmd) >> 31) {
			cc_wr(r->cmd, cc_rd(r->cmd) | 2u);
			took = cc_is(r->cmd, 1u << 31, 0);
		}
		if (took) {
			cc_wr(r->cmd + 4u, want);
			cc_wr(r->cmd, cc_rd(r->cmd) | 1u);
			took = cc_is(r->cmd, 1u, 0) && cc_rd(r->cmd + 4u) == want && !(cc_rd(r->cmd) & r->pending);
		}
	}
	if ((cc_rd(r->cmd) & 3u) == 2u) {
		cc_wr(r->cmd, cc_rd(r->cmd) & ~2u);
	}
	return took;
}

static bool
branch(uint32_t at, bool on)
{
	const uint32_t want = on ? 1u : 1u << 31;
	if ((cc_rd(at) & (1u << 31 | 1u)) != want) {
		cc_wr(at, (cc_rd(at) & ~1u) | on);
	}
	return cc_is(at, 1u << 31 | 1u, want);
}

/* Those of the three bits that were set, and nothing else of the word. */
static bool
gates_to(uint32_t bits)
{
	const uint32_t is = cc_rd(LINK_GATE);
	if ((is & GATE_BITS) != bits) {
		cc_wr(LINK_GATE, (is & ~GATE_BITS) | bits);
	}
	return (cc_rd(LINK_GATE) & GATE_BITS) == bits;
}

static bool
clocks_off(void)
{
	return gates_to(0) && branch(INTF_BRANCH, false) && branch(PIXEL_BRANCH, false) && branch(BYTE_BRANCH, false) && root_to(&link_roots[0], false) && root_to(&link_roots[1], false);
}

static bool
clocks_on(uint32_t gates, bool fast)
{
	if (!root_to(&link_roots[0], true) || !root_to(&link_roots[1], true) || !branch(BYTE_BRANCH, true) || !branch(PIXEL_BRANCH, true) || !branch(INTF_BRANCH, true)) {
		return false;
	}
	phy_wr(0x1c, 0);
	phy_wr(0x1c, 1);
	if (fast) {
		phy_wr(0x14, phy_rd(0x14) & ~0x10u);
	}
	return gates_to(gates);
}

static void
link_write(const struct link_row *row, const struct link_row *end, bool fast)
{
	for (; row < end; row++) {
		phy_wr(row->at & ~L, fast ? row->fast : row->slow);
	}
}

/* The PLL off, everything written, on again and locked. Both roots are on the crystal. cold: the PHY has lost its power, so its lanes say nothing yet. */
static bool
pll_to(bool fast, bool cold)
{
	phy_wr(0x14, phy_rd(0x14) & ~0x20u);
	phy_wr(0x3c, 0);
	phy_wr(0x1c, 0);
	phy_wr(0x528, 0);
	phy_wr(0x24, phy_rd(0x24) & ~0x20u);
	delay(1);
	if (!(phy_rd(0x140) & 1u) || !(phy_rd(0x1ac) & 1u) || !(cold || lanes_still())) {
		LINK_LOG("the PHY is not ready: 140 %x, 1ac %x, 14c %x\n", phy_rd(0x140), phy_rd(0x1ac), phy_rd(0x14c));
		return false;
	}
	link_write(link_phy_rows, link_phy_rows + COUNT(link_phy_rows), fast);
	phy_wr(0x128, 1);
	phy_wr(0x128, 0);
	phy_wr(0x28, 0x80);
	phy_wr(0x28, 0);
	phy_wr(0x24, phy_rd(0x24) | 0x20u);
	phy_wr(0x528, 0xc0);
	delay(1);
	link_write(link_pll_rows, link_pll_rows + PLL_STATIC, fast);
	phy_wr(0x654, 0);
	phy_wr(0x10, (phy_rd(0x10) & ~0xfu) | 1u);
	phy_wr(0x14, phy_rd(0x14) & ~3u);
	phy_wr(0x10, (phy_rd(0x10) & ~0xf0u) | 0x50u);
	if (phy_rd(0x10) != 0x51u) {
		LINK_LOG("the divider reads %x\n", phy_rd(0x10));
		return false;
	}
	link_write(link_pll_rows + PLL_STATIC, link_pll_rows + COUNT(link_pll_rows), fast);
	phy_wr(0x3c, 1);
	unsigned tries = 0;
	while (!(phy_rd(PLL_LOCK) & 1u)) {
		if (++tries > 51u) {
			LINK_LOG("the PLL does not lock: %x\n", phy_rd(PLL_LOCK));
			return false;
		}
		delay(100);
	}
	phy_wr(0x30, 4);
	phy_wr(0x14, phy_rd(0x14) | 0x30u);
	return true;
}

int
wuji_link_switch(uint32_t mbps)
{
	static uint32_t before, gates;   /* the last change's */
	uint32_t from = wuji_link_rate();
	const bool fast = mbps == 1489u, undo = !from && before == mbps;
	if (from == mbps || (!from && !undo)) {
		return from ? 0 : ENXIO;
	}
	if (!undo) {
		before = from;
		gates = cc_rd(LINK_GATE) & GATE_BITS;
	}
	const uint64_t t0 = mach_absolute_time();
	const char *step = "the clocks do not stop";
	bool stopped = false, good = clocks_off();
	if (good) {
		stopped = true;
		step = "the PLL";
		good = pll_to(fast, false);
	}
	if (good) {
		step = "the clocks do not start";
		good = clocks_on(gates, fast);
	}
	if (good) {
		step = "it is not what was written";
		good = wuji_link_rate() == mbps;
	}
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	LINK_LOG("%u -> %u in %u us: %s\n", from, mbps, (unsigned)(ns / 1000u), good ? "done" : step);
	if (good) {
		return 0;
	}
	if (undo) {
		return EFAULT;
	}
	/* Once, and all of it from where it can be told: what ran out of time may still have happened since. */
	good = (!stopped || (clocks_off() && pll_to(!fast, false))) && clocks_on(gates, !fast) && wuji_link_rate() == from;
	LINK_LOG("back to %u: %s\n", from, good ? "done" : "NOT done, nothing touches it any more until the next boot");
	return good ? EIO : EFAULT;
}

bool
wuji_link_rest(void)
{
	if (!clocks_off()) {
		return false;
	}
	phy_wr(0x1c, 0);
	phy_wr(0x3c, 0);
	return true;
}

/* What wuji_link_switch leaves out for a PHY that kept its power comes first: its reference, 500 us, and that it says it is there. */
bool
wuji_link_start(uint32_t mbps)
{
	const bool fast = mbps == 1489u;
	phy_wr(0x1ac, 1);
	for (unsigned us = 0; us < 1500u && (us < 500u || !(phy_rd(0x140) & 1u)); us += 5u) {
		delay(5);
	}
	if (!clocks_off()) {
		return false;
	}
	for (unsigned i = 0; i < COUNT(link_ratio); i++) {
		cc_wr(link_ratio[i][0], link_ratio[i][1]);
	}
	return pll_to(fast, true) && clocks_on(0, fast) && wuji_link_rate() == mbps;
}
#pragma clang attribute pop
