/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved. */
/*
 * The built-in display in the deep sleep. Its power rail (MMCX) goes with the votes, and with it whatever the boot loader and our drivers have written
 * into the display's clock controller, the DPU, the DSI host and perhaps the PHY. rest keeps those words, stops all of it in order and takes the two power
 * domains down; back gives everything its words again. The panel sleeps by its own command meanwhile, and lights up the way it does after any sleep.
 *
 * From Opd2515DispCold.cpp (OPPO-Pad-Mini-macOS-Release 5e9f506c), the same chip and the same kind of panel: the order, the blocks and which of their
 * words are configuration. Checked against Linux's dispcc-kaanapali.c and dpu_13_0_kaanapali.h and this tablet's device tree. Ours: the link is
 * WujiDsiLink.c's, at whichever of its two rates it was; what is not the built-in display's (DisplayPort, a second panel) has to be off; a clock source
 * is forced on for its change; no picture is sent: the autorefresh does, once the panel is lit.
 */
#include <stdbool.h>
#include "WujiDeep.h"
#include "WujiMemory.h"

bool wuji_dpu_still(void);                                              /* WujiDpu.c */
uint32_t wuji_link_rate(void);                                          /* WujiDsiLink.h */
bool wuji_link_quiet(void), wuji_link_rest(void), wuji_link_start(uint32_t mbps);

enum {Mdss = 0x9800000, Span = 0x3b5000, HfAxi = 0x2701c /* GCC: the way to the memory; its status bit says nothing */};
enum {Top = 0x1000, Ctl = 0x20000, Intf = 0x18f000, Dsi = 0x2c0000, Phy = 0x2c1000, Vbif = 0x316000, Cc = 0x3a2000};
enum {DsiCtrl = Dsi + 0x4, DsiIntr = Dsi + 0x110, DsiReset = Dsi + 0x118, DsiClk = Dsi + 0x11c, Domain = Cc + 0x9000, Domain2 = Cc + 0xb000, Gates = Cc + 0xf000};
enum {CtlFlush = 0x18, CtlMerge = 0xe4, CtlDsc = 0xe8, CtlIntf = 0xf4, CtlFetch = 0xfc, CtlMergeFlush = 0x100, CtlDscFlush = 0x104, CtlIntfFlush = 0x110};
enum {Esync = 0x80cc, Osc = 0x80c8, Esc = 0x8054};                      /* branches; the roots: */
enum {MdpRoot = 0x8164, AhbRoot = 0x8378, VsyncRoot = 0x817c, EscRoot = 0x81cc, OscRoot = 0x8104, EsyncRoot = 0x80d4};
#define ON   (1u << 31)                                                 /* a domain's; a branch's or a root's is off with it */

/* What is kept: only words that a published driver or the device tree knows, for a gap between two blocks answers nobody and resets the tablet. Of the DPU
 * only configuration: no trigger, no counter, no status. Its last one switches the tear check on. */
enum kind {Clock, Host, Lane, Dpu};
#define PIPE(K, at) K(Dpu, at, 0x21) K(Dpu, at + 0x1000, 0x60) K(Dpu, at + 0x1800, 0x40) K(Dpu, at + 0x2000, 0x3b)
#define PONG(K, at) K(Dpu, at, 16) K(Dpu, at + 0xa0, 4) K(Dpu, at + 0xc0, 9)
#define KEPT(K) \
	K(Clock, Cc, 13) K(Clock, Cc + 0x1000, 13) K(Clock, Cc + 0x8004, 1) K(Clock, Cc + 0x8044, 2) K(Clock, Cc + 0x8010, 1) K(Clock, Cc + 0x8020, 1) K(Clock, Cc + 0x8030, 1) K(Clock, Cc + 0x8040, 1) \
	K(Clock, Cc + 0x8054, 1) K(Clock, Cc + 0x80c0, 4) K(Clock, Cc + 0x80d4, 5) K(Clock, Cc + 0x8104, 2) K(Clock, Cc + 0x8164, 2) K(Clock, Cc + 0x817c, 2) \
	K(Clock, Cc + 0x81cc, 2) K(Clock, Cc + 0x8374, 3) K(Clock, Domain, 1) K(Clock, Cc + 0xa004, 1) K(Clock, Cc + 0xa014, 1) K(Clock, Cc + 0xa024, 2) \
	K(Clock, Domain2, 1) K(Clock, Cc + 0xc004, 3) K(Clock, Cc + 0xe05c, 3) K(Clock, Gates, 1) \
	K(Lane, Phy + 0x18, 1) K(Lane, Phy + 0x40, 1) K(Lane, Phy + 0xb0, 1) K(Lane, Phy + 0xf0, 1) K(Lane, Phy + 0xfc, 1) K(Lane, Phy + 0x108, 1) \
	K(Lane, Phy + 0x1b0, 1) \
	K(Host, Dsi + 0x10, 14) K(Host, Dsi + 0x50, 6) K(Host, Dsi + 0x84, 3) K(Host, Dsi + 0xa0, 2) K(Host, Dsi + 0xac, 2) K(Host, Dsi + 0xb8, 2) \
	K(Host, Dsi + 0xc4, 3) K(Host, Dsi + 0x10c, 1) K(Host, Dsi + 0x124, 1) K(Host, Dsi + 0x130, 1) K(Host, Dsi + 0x144, 1) K(Host, Dsi + 0x160, 7) \
	K(Host, Dsi + 0x194, 1) K(Host, Dsi + 0x19c, 10) K(Host, Dsi + 0x1cc, 3) K(Host, Dsi + 0x1e8, 1) K(Host, Dsi + 0x1f0, 1) K(Host, Dsi + 0x1f8, 3) \
	K(Host, Dsi + 0x2a0, 6) K(Host, Dsi + 0x2bc, 2) K(Host, Dsi + 0x2c8, 1) K(Host, Dsi + 0x2d0, 3) K(Host, Dsi + 0x310, 1) K(Host, Dsi + 0x330, 1) \
	K(Host, Dsi + 0x390, 1) K(Clock, DsiCtrl, 1) K(Clock, DsiIntr, 1) K(Clock, DsiReset, 2) \
	K(Dpu, 0x144, 1) K(Dpu, 0x150, 2) K(Dpu, Vbif + 0x4, 99) K(Dpu, Vbif + 0x550, 44) \
	K(Dpu, Top + 0x4, 1) K(Dpu, Top + 0x28, 1) K(Dpu, Top + 0x60, 4) K(Dpu, Top + 0x124, 1) K(Dpu, Top + 0x2f4, 2) K(Dpu, Top + 0x3f0, 1) \
	K(Dpu, Top + 0x410, 30) K(Dpu, 0x6000, 32) PIPE(K, 0x2c000) PIPE(K, 0x35000) K(Dpu, 0x104000, 256) K(Dpu, 0x10c000, 256) \
	PONG(K, 0x109000) PONG(K, 0x111000) K(Dpu, 0x164000, 7) K(Dpu, 0x182000, 2) K(Dpu, 0x182100, 64) K(Dpu, 0x182200, 64) K(Dpu, 0x182f00, 9) \
	K(Dpu, 0x182f80, 9) K(Dpu, Intf + 0x4, 42) K(Dpu, Intf + 0xb4, 67) K(Dpu, Intf + 0x1cc, 40) K(Dpu, Intf + 0x270, 2) K(Dpu, Intf + 0x27c, 2) \
	K(Dpu, Intf + 0x288, 4) K(Dpu, Intf + 0x29c, 4) K(Dpu, Intf + 0x2b8, 129) K(Dpu, Ctl, 6) K(Dpu, Ctl + 0x40, 32) K(Dpu, Ctl + 0xe4, 7) \
	K(Dpu, Ctl + 0x12c, 3) K(Dpu, Intf + 0x284, 1)
#define ROW(kind, at, words) {at, words, kind},
#define SUM(kind, at, words) + (words)
static const struct {uint32_t at; uint16_t words, kind;} rows[] = {KEPT(ROW)};
enum {Rows = sizeof rows / sizeof *rows, Words = 0 KEPT(SUM)};
static uint32_t kept[Words];

static volatile uint32_t *mdss, *axi;
static uint32_t mbps;
static bool down;
static struct wuji_deep_look *now;
static uint64_t until;                                                  /* 19.2 MHz */
enum {DownMs = 900, UpMs = 500, UndoMs = 2000 /* matches WujiSleep.cpp kUndoMs */}; /* half as much again as all waits of allOff and one allOn; a little more than those of allOn */

/* The hypervisor emulates part of this window, and takes no other form of a load and a store. */
#ifdef WUJI_DEEP_HOST_TEST
uint32_t load(volatile uint32_t *at);
void store(volatile uint32_t *at, uint32_t v);
uint64_t ticks(void);
#else
static uint64_t ticks(void) {uint64_t v; __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(v)); return v;}
static uint32_t load(volatile uint32_t *at) {uint32_t v; __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(at) : "memory"); return v;}
static void store(volatile uint32_t *at, uint32_t v) {__asm__ volatile("str %w0, [%1]\n\tdsb sy" : : "r"(v), "r"(at) : "memory");}
#endif
static void within(uint32_t ms) {until = ticks() + ms * 19200ull;}
static bool left(uint32_t ms) {return ticks() + ms * 19200ull <= until;}
static uint32_t rd(uint32_t at) {return load(mdss + at / 4);}
static void wr(uint32_t at, uint32_t v) {store(mdss + at / 4, v);}
static uint32_t was(uint32_t at)
{
	const uint32_t *k = kept;
	for (unsigned i = 0; i < Rows; k += rows[i++].words) if (at >= rows[i].at && at < rows[i].at + 4u * rows[i].words) return k[(at - rows[i].at) / 4];
	return 0;                                                       /* host/display asks for each that is used */
}
static bool fails(uint32_t at)
{
	now->value[0] = at;
	now->value[1] = rd(at);
	return false;
}
static bool comes(uint32_t at, uint32_t mask, uint32_t want, unsigned us)
{
	for (; (rd(at) & mask) != want; us--) {
		if (!us || !left(0)) return fails(at);
		IODelay(1);
	}
	return left(0) || fails(at);
}
static void put(enum kind kind)
{
	const uint32_t *k = kept;
	for (unsigned i = 0; i < Rows; k += rows[i++].words) for (unsigned w = 0; rows[i].kind == kind && w < rows[i].words; w++)
		if (rd(rows[i].at + 4 * w) != k[w]) wr(rows[i].at + 4 * w, k[w]);
}

/* ---- the clocks ---- */
static bool branch(uint32_t at, bool on) {at += Cc; wr(at, on ? was(at) & ~ON : rd(at) & ~1u); return comes(at, ON | 1u, on ? 1 : ON, 500);}
static bool branches(const uint16_t *list, unsigned n, bool on)         /* on: those that were */
{
	for (; n--; list++) if ((on ? was(Cc + *list) : rd(Cc + *list)) & 1u && !branch(*list, on)) return false;
	return true;
}
/* A root to what it was, or from a PLL to the crystal. One that nobody uses is off, and off it takes no change. */
static bool root(uint32_t at, bool on, bool mnd)
{
	at += Cc;
	if (!on && !(rd(at + 4) & 0x700u)) return true;
	wr(at, rd(at) | 2u);
	if (!comes(at, ON, 0, 500)) return false;
	for (unsigned w = 8; on && mnd && w <= 0x10; w += 4) wr(at + w, was(at + w));
	wr(at + 4, on ? was(at + 4) : rd(at + 4) & ~0x71fu);
	wr(at, rd(at) | 1u);
	if (!comes(at, 1u, 0, 1000)) return false;
	wr(at, rd(at) & ~2u);
	return true;
}
enum {Lock = 1u << 31, NoReset = 1u << 2, Out = 1u << 0, Pcal = 1u << 8};
static bool ran(uint32_t pll) {return was(pll + 4) & 1u && (was(pll) & (Lock | Out)) == (Lock | Out);}
static void pllOff(uint32_t pll) {wr(pll, rd(pll) & ~Out); wr(pll + 0x18, rd(pll + 0x18) & ~7u); wr(pll + 4, 0);}
static bool pllOn(uint32_t pll)
{
	static const uint8_t words[] = {0x10, 0x14, 0x20, 0x24, 0x28, 0x18, 0x1c, 0x2c, 0x30};
	if (rd(pll + 4) & 1u && (rd(pll) & (Lock | Out)) == (Lock | Out)) return true;
	for (unsigned i = 0; i < sizeof words; i++) wr(pll + words[i], was(pll + words[i]) & (words[i] == 0x18 ? ~7u : ~0u));
	pllOff(pll);
	wr(pll, rd(pll) | NoReset);
	for (unsigned pass = rd(pll) & Pcal ? 0 : 1; pass < 2; pass++) {        /* never calibrated since its power came: once up and down */
		wr(pll + 4, 1);
		if (!comes(pll, Lock, Lock, 1500)) return false;
		wr(pll + 0x18, rd(pll + 0x18) | 7u);
		wr(pll, rd(pll) | Out);
		if (!pass) pllOff(pll);
	}
	return true;
}
static bool domain(uint32_t at, bool on)
{
	if (was(at) & 1u) {                                             /* it was off */
		if (on) wr(at, was(at) & ~ON);
		return true;
	}
	wr(at, rd(at) & ~2u);                                           /* the hardware's own hand is off it meanwhile */
	IODelay(1);
	if (on && !(rd(at) & ON)) {wr(at, rd(at) | 1u); IODelay(1);}    /* one that did not come the last time is asked anew */
	wr(at, on ? was(at) & ~(ON | 3u) : rd(at) | 1u);
	if (!comes(at + 4, on ? 1u << 16 : 1u << 15, on ? 1u << 16 : 1u << 15, 3000)) return false;
	if (on) wr(at, was(at) & ~ON);
	return on || !(rd(at) & ON) || fails(at);
}
static const uint16_t kAhb[] = {0x80c4, 0x80c0, 0xa028}, kMdp[] = {0x8010, 0xa004, 0x8020, 0xa014, 0x8030, 0x8040, 0xa024}, kLink[] = {Esc, Osc, Esync}, kFast[] = {0x8004, 0x8044, 0x8048};
#define N(list) (sizeof list / sizeof *list)

/* ---- down ---- */
static bool allOff(void)
{
	now->step = 2;                                                  /* the DPU's port to the memory stops; under way there is nothing */
	wr(Vbif + 0x4, rd(Vbif + 0x4) | 1u);
	wr(Vbif + 0x208, 1);
	if (!comes(Vbif + 0x20c, 1, 1, 4000)) return false;
	now->step = 3;
	wr(DsiCtrl, 0);
	wr(DsiClk, 0);
	/* Those that may run from the link's PLL let go of it first. */
	if (!branches(kLink, N(kLink), false) || (was(Cc + Esc) & 1u && !root(EscRoot, false, false)) || (was(Cc + Esync) & 1u && !root(EsyncRoot, false, false))) return false;
	if (!wuji_link_rest() || !left(0)) return fails(Phy + 0x6b0);
	now->step = 4;
	if (!branches(kMdp, N(kMdp), false) || !root(MdpRoot, false, false) || !root(VsyncRoot, false, false)) return false;
	store(axi, load(axi) & ~1u);
	if (!branches(kAhb, N(kAhb), false) || !root(AhbRoot, false, false)) return false;
	now->step = 5;
	if (!domain(Domain2, false) || !domain(Domain, false)) return false;
	for (uint32_t pll = Cc; pll <= Cc + 0x1000; pll += 0x1000) if (ran(pll)) pllOff(pll);
	return true;
}
/* ---- and up ---- */
static bool allOn(void)
{
	static const uint16_t always[] = {0xe05c, 0xe060, 0xe064, 0xc008, 0xc00c};
	now->step = 10;
	store(axi, load(axi) | 1u);
	for (unsigned i = 0; i < N(always); i++) wr(Cc + always[i], was(Cc + always[i]) & ~ON);
	wr(Gates, was(Gates) & ~0x2a0u);                                /* the link's own three once it runs */
	for (uint32_t pll = Cc; pll <= Cc + 0x1000; pll += 0x1000) if (ran(pll) && !pllOn(pll)) return false;
	if (!domain(Domain, true) || !domain(Domain2, true) || !root(AhbRoot, true, false)) return false;
	wr(Cc + 0x8374, was(Cc + 0x8374));                              /* the bus clock's divider */
	wr(Cc + 0xc004, was(Cc + 0xc004) & ~ON);
	if (!branches(kAhb, N(kAhb), true) || !root(MdpRoot, true, false) || !root(VsyncRoot, true, false) || !branches(kMdp, N(kMdp), true)) return false;
	now->step = 11;
	wr(Phy + 0x1ac, 1);                                             /* the PHY's reference */
	if (!comes(Phy + 0x140, 1, 1, 1500)) return false;
	put(Lane);
	if (!wuji_link_start(mbps) || !left(0)) return fails(Phy + 0x6b0);
	wr(Gates, was(Gates));
	for (unsigned i = 0; i < N(kFast); i++) wr(Cc + kFast[i], was(Cc + kFast[i]) & ~ON);         /* on already; their other bits */
	if (!root(EscRoot, true, false) || (was(Cc + Osc) & 1u && !root(OscRoot, true, false)) || (was(Cc + Esync) & 1u && !root(EsyncRoot, true, true)) ||
	    !branches(kLink, N(kLink), true)) return false;
	now->step = 12;
	wr(DsiCtrl, 0);
	put(Host);
	wr(Dsi + 0x15c, 0);                                             /* no test pattern */
	wr(DsiClk, 0x23f);
	wr(DsiReset, was(DsiReset) | 1u);
	IOSleep(1);
	if (!left(0)) return fails(DsiReset);
	wr(DsiReset, was(DsiReset) & ~1u);
	wr(DsiClk, was(DsiClk));
	wr(DsiIntr, was(DsiIntr) & 0xaaaaaaaau);                        /* what is enabled; the other bits would be answers */
	wr(DsiCtrl, was(DsiCtrl));
	wr(Phy + 0x1c, 0);                                              /* its queue starts anew with the host's clock */
	wr(Phy + 0x1c, 1);
	now->step = 13;
	wr(Vbif + 0x208, 0);
	put(Dpu);
	/* Taken over with the first picture: both pipes, both mixers, the controller, the interface, the compression, the merge. */
	const uint32_t dsc = was(Ctl + CtlDsc), merge = was(Ctl + CtlMerge);
	if (dsc) wr(Ctl + CtlDscFlush, dsc);
	if (merge) wr(Ctl + CtlMergeFlush, merge);
	wr(Ctl + CtlIntfFlush, was(Ctl + CtlIntf));
	wr(Ctl + CtlFlush, 1u << 31 | 1u << 17 | 3u << 6 | 3u | (dsc ? 1u << 22 : 0) | (merge ? 1u << 23 : 0));
	return true;
}
static int rebuild(void)
{
	for (unsigned tries = 0; tries < 3; tries++) {
		if (!left(UpMs + (tries ? 20u : 0u))) return ETIMEDOUT;
		if (tries) IOSleep(20);
		if (!left(UpMs)) return ETIMEDOUT;
		if (!allOn()) continue;
		const uint32_t *k = kept;                                /* what reads otherwise is only told: some words may be read-only here */
		uint32_t odd = 0, first = 0;
		for (unsigned i = 0; i < Rows; k += rows[i++].words) for (unsigned w = 0; rows[i].kind == Dpu && w < rows[i].words; w++)
			if (rd(rows[i].at + 4 * w) != k[w] && !odd++) first = rows[i].at + 4 * w;
		now->value[2] = odd | tries << 16;
		now->value[3] = first;
		if (!left(0)) return ETIMEDOUT;
		down = false;
		return 0;
	}
	return EIO;
}

static int refused(int rc, uint32_t at) {(void)fails(at); return rc;}
static int rest(uint32_t limit_ms, struct wuji_deep_look *look)
{
	if (limit_ms < DownMs) return ETIMEDOUT;                        /* the first look at the link alone takes 1.2 s */
	within(limit_ms);
	now = look;
	look->step = 1;
	if (!mdss) mdss = wuji_registers(Mdss, Span);
	if (!axi) axi = wuji_registers(0x100000 + HfAxi, 4);
	if (!mdss || !axi) return ENOTSUP;
	/* It runs, the way we know it, and nothing but the built-in panel does: what else there may be is neither kept nor started again. */
	if (!(rd(Domain) & ON)) return refused(ENOTSUP, Domain);
	for (uint32_t at = 0x8008; at <= 0x80d0; at += at == 0x800c ? 0x40 : at == 0x8050 ? 8 : at == 0x80bc ? 0x14 : 4)
		if (rd(Cc + at) & 1u) return refused(ENOTSUP, Cc + at);
	if (rd(Cc + Osc) & 1u && (rd(Cc + OscRoot + 4) >> 8 & 7u) == 2u) return refused(ENOTSUP, Cc + OscRoot + 4);           /* the third PLL */
	if (rd(Cc + Esync) & 1u && (rd(Cc + EsyncRoot + 4) >> 8 & 7u) == 2u) return refused(ENOTSUP, Cc + EsyncRoot + 4);
	if (rd(Ctl + CtlIntf) != 2u) return refused(ENOTSUP, Ctl + CtlIntf);
	if (rd(Ctl + CtlFetch) != 0x30000u) return refused(ENOTSUP, Ctl + CtlFetch);
	for (uint32_t at = Ctl + 0x1000 + CtlIntf; at < Ctl + 0x6000; at += 0x1000) if (rd(at)) return refused(ENOTSUP, at);
	mbps = wuji_link_rate();
	if (!mbps) return refused(ENOTSUP, Phy + 0x6b0);
	if ((rd(DsiCtrl) & 5u) != 5u) return refused(ENOTSUP, DsiCtrl);
	if (!wuji_dpu_still()) return refused(EBUSY, Intf + 0x2b4);
	if (!wuji_link_quiet()) return refused(EBUSY, Dsi + 0x8);
	uint32_t *k = kept;
	for (unsigned i = 0; i < Rows; i++) for (unsigned w = 0; w < rows[i].words; w++) *k++ = rd(rows[i].at + 4 * w);
	if (!left(DownMs)) return ETIMEDOUT;                            /* nothing is written yet */
	down = allOff();
	if (down) return 0;
	const uint32_t step = look->step, at = look->value[0], is = look->value[1];
	within(UndoMs);                                                 /* its own: rest's may be what has run out */
	if (rebuild()) return EIO;
	look->step = step;
	look->value[0] = at;
	look->value[1] = is;
	return ETIMEDOUT;
}
static int off(void) {return down && !(wuji_deep_gcc(HfAxi) & 1u) ? 0 : EBUSY;}
static int back(uint32_t limit_ms, struct wuji_deep_look *look)
{
	within(limit_ms);
	now = look;
	return rebuild();
}
const struct wuji_deep_device wuji_deep_display = {"display", rest, off, back};
