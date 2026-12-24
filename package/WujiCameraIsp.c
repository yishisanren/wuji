/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji's cameras, step 2: one frame. The levels =10 to =13 of kern.wuji_cam (WujiCamera.c, boot-arg wuji-cam), root only:
 *   =10  the camera's clocks and power domains on, each one checked, and off again; no other camera register
 *   =11  and the versions of CSID0, TFE0 and CSIPHY2 read, which have to be this tablet's
 *   =12  color bars: TPG15 -> CSID0 -> TFE0's write master 23 -> SMMU -> memory, 640x480; the sensor stays without power
 *   =13  the sensor -> CSIPHY2 -> the same way, 3264x2448; the second frame is kept
 * and the rear camera's, with CSIPHY3 and 4080x3072: =110, =111 (CSIPHY3 only if its supplies are on already), =112 (color bars out of the
 * sensor itself, all of the way), =113.
 * kern.wuji_cam_frame, root only: the frame of the last =12, =13, =112 or =113, packed RAW10, from the offset (uint64_t) written in the same call;
 * zeroed and freed by the next of them, =0 or stream. The stream (step 3, WujiCameraStream.c) comes up as =13 does, with four buffers
 * in memory that programs can map, and keeps two of them queued. Steps, log lines and what they mean: docs/2026-12-23-camera-step2.md and
 * 2026-12-24-rear-camera-step1.md of the port's workspace.
 *
 * Nothing here takes an interrupt: the status registers are polled. The CSI supplies are the storage's, USB's and the display's too:
 * CSIPHY2's are on, and are not voted here; for CSIPHY3's see supply_look(). A write master that does not stop keeps its clocks, page tables and memory.
 *
 * Sources: the order, the values and the raw receive path are UniXNU-OPPO 0.5.1 Opd2515Camera.cpp's (same camera block, another
 * board); the SMMU part is WujiSns.c's. Register facts checked against Lenovo's published camera driver and camcc-canoe, and against
 * what this tablet's Android wrote (out/android-facts-4/c-front.log, out/android-facts-7/rear/c-rear.log); the sensors' registers are what
 * it wrote there. The rear sensor's test pattern and gain registers: Linux s5kjn1.c, the same family.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <vm/vm_kern_xnu.h>
#include <vm/pmap.h>
#include <arm/caches_internal.h>
#include "ArmSmmu4K.h"
#include "ArmSmmu4KContext.h"
#include "ArmSmmu4KProgram.h"
#include "WujiLog.h"
#include "Sm8850Platform/Sm8850GeniUart.h"
#include "Sm8850Platform/Sm8850Rpmh.h"
#include "WujiCameraIsp.h"
#include "WujiCameraProto.h"
#include "WujiCameraRear.h"

extern ppnum_t pmap_find_phys(pmap_t, addr64_t);
extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern int wuji_spmi_read8(uint32_t ppid, uint8_t reg, uint8_t *value);    /* ButtonProbe.cpp */

#define ISP_CONST __attribute__((section("__DATA_CONST,__const")))
#define ISP_STR(id, text) static const char id[] ISP_CONST = text
ISP_STR(kMxc, "mxc.lvl");
ISP_STR(kMmcx, "mmcx.lvl");
ISP_STR(kMx, "mx.lvl");
ISP_STR(kMm1, "MM1");            /* the bandwidth of the camera and the video core; the display is not on it */
ISP_STR(kMm0, "MM0");            /* the way on to the memory, shared with the display: with MM1 alone another SM8850's write master */
ISP_STR(kSh0, "SH0");            /* stood still 92 % into a picture. The highest vote lowers nobody's */
ISP_STR(kMc0, "MC0");
ISP_STR(kL3i, "L3I_E0");         /* CSIPHY3's 0.88 V */
ISP_STR(kOidName, "wuji_cam_frame");
ISP_STR(kOidFmt, "S");
ISP_STR(kOidText, "The last picture of kern.wuji_cam, packed RAW10; write the offset in the same call");

#define NEXT(format, ...) WUJI_LOG("wuji cam: next: " format "\n", ##__VA_ARGS__)
#define TRY(call) do { int e_ = wuji_cam_go_on(); if (e_ || (e_ = (call))) return e_; } while (0)

/* ---- registers ---- */
enum { Gcc, CamCc, Csid, Tfe, Phy, Tpg, Smmu, Phy3, Blocks };    /* Phy: CSIPHY2, the front camera's; Phy3 the rear one's */
static const struct {
	uint32_t pa, bytes;
} block[Blocks] = {
	[Gcc] = {0x100000, 0xa4000}, [CamCc] = {0x956d000, 0x30000}, [Csid] = {0x9253000, 0x6000}, [Tfe] = {0x9151000, 0x4000},
	[Phy] = {0x9527000, 0x2000}, [Tpg] = {0x93ff000, 0x1000}, [Smmu] = {0x15000000, 0x100000},
	[Phy3] = {0x9529000, 0x2000},
};

/* CSID0 (cam_ife_csid_common_reg_v1.h); a status register is cleared by its clear register and then IRQ_CMD */
#define CSID_RST_CFG      0x108u    /* bit 0 at once, bit 4 the whole CSID instead of the paths */
#define CSID_RST_CMD      0x10cu    /* bit 0 the hardware, bit 2 the interrupt controller */
#define CSID_IRQ_CMD      0x110u
#define CSID_RUP          0x114u
#define CSID_AUP          0x118u
#define CSID_RUP_AUP      0x11cu
#define CSID_TOP          0x180u    /* status; +4 mask, +8 clear, as the next three */
#define CSID_BUF_DONE     0x1a0u
#define CSID_RX           0x1b0u
#define CSID_RDI0         0x224u
#define CSID_RX_CFG0      0x880u
#define CSID_RX_CFG1      0x884u
#define CSID_RX_LOOK      0x888u    /* which packets' headers to keep: +8 of a type nobody takes, +0x10 short, +0x18 long, +0x28 four lanes */
#define CSID_RX_PACKETS   0x8c0u    /* +4 corrected by ECC, +8 wrong checksums */
#define RDI0_CFG0         0x5480u
#define RDI0_CTRL         0x5488u
#define RDI0_CFG1         0x5494u
#define RDI0_PIX_STORE    0x5498u
#define TOP_RESET_DONE    1u
#define RDI0_BIT          (1u << 8)
#define RDI0_WRITTEN      (1u << 16)
#define RDI_SOF           (1u << 12)
#define RDI_EOF           (1u << 9)
#define RX_BAD            0x27fff000u    /* the driver's fatal and partly fatal ones: overflows, CRC, ECC, sync */
#define RX_UNMAPPED       (1u << 28)     /* a type that no path takes; its header is kept */
#define HEADER_TYPE(h)    ((h) >> 16 & 0x7ffu)    /* channel << 6 | data type; below: the line's bytes */
/* TFE0: the bus is at 0x1000, its write master 23 (RDI0) at 0x2c00 (cam_tfe1080.h) */
#define TFE_CGC           0x1008u
#define TFE_VIOLATION     0x1064u    /* +4 overflow, +0xc image size */
#define TFE_TEST_BUS      0x1128u
#define WM_CFG            0x2c00u
#define WM_ADDRESS        0x2c04u    /* a queue of two; in units of 256 bytes */
#define WM_STATUS         0x2c90u    /* last consumed address, last frame's, addresses queued, current address */
#define PHY_RESET         0x1000u
#define PHY_LANES         0x1014u
#define PHY_POWER         0x1018u
#define PHY_IRQ_MASK      0x102cu    /* and the ten after it */
#define PHY_STATUS        0x1138u

#define SID        0x1c00u           /* TFE's stream, wuji DT; its qcom,actlr entry is 1 */
#define ACTLR      1u
#define IOVA(b)    (0x10000000u + 0x1000000u * (b))    /* 16 MiB apart: at least 1 MiB of nothing after each buffer */
#define BUFS       WUJI_CAM_SLOTS
/* 4 KiB each: one of level 1, one of level 2 (1 GiB, all of IOVA()), and of level 3 (2 MiB each) as many as each buffer needs: for the
 * front camera 1 + 1 + 4 * 5 = 22, 88 KiB, which 16 KiB pages make 96; for the rear one 34, 144 KiB. */
#define TABLE_PAGES (2u + (isp.bytes + 0x1fffffu) / 0x200000u * BUFS)
#define TABLE_BYTES ((TABLE_PAGES * 4096u + 0x3fffu) & ~0x3fffu)
#define FRAME_US   1000000u          /* two frames take 67 ms, and the sensor's own time limit holds as well */
#define FSR_FAULT  0xc00001feu

/* The way up, in order; the way down is the same list backwards. */
enum { OpBits, OpWrite, OpDomain, OpPll, OpSource };
struct isp_power {
	uint8_t op, block;
	bool wait;                   /* its "off" status bit has to clear, else no further */
	uint32_t reg, val;
};
static const struct isp_power power[] = {
	{OpBits, Gcc, true, 0x26004, 1}, {OpBits, Gcc, true, 0x2603c, 1}, {OpBits, Gcc, false, 0xa0004, 1},   /* AHB, XO */
	{OpBits, Gcc, false, 0x26014, 1}, {OpBits, Gcc, false, 0x26028, 1},                                     /* HF and SF AXI */
	{OpBits, CamCc, false, 0x21308, 1}, {OpBits, CamCc, false, 0x21398, 1}, {OpBits, CamCc, false, 0x21390, 1},  /* always on */
	{OpBits, CamCc, false, 0x21364, 1}, {OpBits, CamCc, false, 0x21368, 1}, {OpWrite, CamCc, false, 0x212f4, 0xc1},
	{OpDomain, CamCc, true, 0x21334, 0},                                                                   /* TITAN */
	{OpPll, CamCc, true, 0x0000, 0x8000003e}, {OpPll, CamCc, true, 0x3000, 0x87770025},                     /* 1200 and 720.56 MHz */
	{OpSource, CamCc, true, 0x21064, 0x105}, {OpSource, CamCc, true, 0x212a4, 0x105},                       /* PHY rx, CSID: 400 MHz */
	{OpSource, CamCc, true, 0x20044, 0x301}, {OpSource, CamCc, true, 0x21018, 0x601},                       /* PHY timer 400, TFE 360 */
	{OpSource, CamCc, true, 0x212cc, 0x100203},                                                            /* camera NoC 300 MHz */
	{OpDomain, CamCc, true, 0x21004, 0},                                                                   /* TFE0 */
	{OpBits, CamCc, true, 0x2137c, 1}, {OpBits, CamCc, true, 0x2136c, 1}, {OpBits, CamCc, false, 0x21348, 1},
	{OpBits, CamCc, true, 0x212e4, 1}, {OpBits, CamCc, false, 0x212f8, 1}, {OpBits, CamCc, true, 0x21330, 1},
	{OpBits, CamCc, true, 0x2105c, 1}, {OpBits, CamCc, true, 0x21030, 1}, {OpBits, CamCc, true, 0x21040, 1},
	{OpBits, CamCc, false, 0x210bc, 1}, {OpBits, CamCc, false, 0x21120, 1}, {OpBits, CamCc, true, 0x212bc, 1},
	{OpBits, CamCc, true, 0x20020, 1}, {OpBits, CamCc, true, 0x2005c, 1}, {OpBits, CamCc, true, 0x20060, 1},
};
#define POWER_STEPS (sizeof(power) / sizeof(power[0]))
#define CLOCK_OFF   (1u << 31)

/* ---- state: what is set here is still to be taken back ---- */
enum { ArmReceiver = 1, ArmPhy = 2, ArmTpg = 4, ArmSensor = 8 };
enum { L3iOurs = 1, L3iLost };
static struct {
	vm_offset_t va[Blocks];              /* mapped once, for the boot */
	uint32_t old[POWER_STEPS];
	unsigned steps;                      /* of power[], begun */
	unsigned votes;
	unsigned armed;
	bool rear;                           /* whose run this is, until all of it is back */
	uint8_t l3i;                         /* our vote for it: 0 none, L3iOurs, L3iLost */
	uint32_t cb, asid, slot, s2cr;       /* our context bank, 0: none; and what was in the free slot */
	bool bank_on;                        /* the way back: the slot is free, the bank not yet off */
	vm_offset_t buf[BUFS], tables;
	unsigned bufs;                       /* 2, or all of them for the stream */
	void *ring;                          /* the stream's memory, which all buf[] are in */
	uint64_t tables_pa;
	uint32_t bytes;                      /* of one buffer, and what the write master goes on by for each frame */
	bool frame;                          /* buf[1] is a picture */
} isp;

#ifdef WUJI_CAM_HOST_TEST
uint32_t isp_host_rd(unsigned b, uint32_t off);
uint64_t isp_host_rd64(unsigned b, uint32_t off);
void isp_host_wr(unsigned b, uint32_t off, uint32_t v);
void isp_host_wr64(unsigned b, uint32_t off, uint64_t v);
#define rd isp_host_rd
#define wr isp_host_wr
#define rd64 isp_host_rd64
#define wr64 isp_host_wr64
#define barrier() __sync_synchronize()
#else
#define barrier() __asm__ volatile ("dsb sy" ::: "memory")

static uint32_t
rd(unsigned b, uint32_t off)
{
	const uint32_t v = *(volatile uint32_t *)(isp.va[b] + off);
	barrier();
	return v;
}

/* Gunyah emulates the SMMU's global registers and cannot decode a store of the zero register: "r" is always a general one. */
static void
wr(unsigned b, uint32_t off, uint32_t v)
{
	barrier();
	__asm__ volatile ("str %w0, [%1]" :: "r"(v), "r"(isp.va[b] + off) : "memory");
	barrier();
}

static uint64_t
rd64(unsigned b, uint32_t off)
{
	const uint64_t v = *(volatile uint64_t *)(isp.va[b] + off);
	barrier();
	return v;
}

static void
wr64(unsigned b, uint32_t off, uint64_t v)
{
	barrier();
	__asm__ volatile ("str %0, [%1]" :: "r"(v), "r"(isp.va[b] + off) : "memory");
	barrier();
}
#endif

static bool
wait_for(unsigned b, uint32_t off, uint32_t mask, uint32_t want, unsigned us)
{
	for (unsigned t = 0; t < us; t += 10) {
		if ((rd(b, off) & mask) == want) {
			return true;
		}
		IODelay(10);
	}
	return (rd(b, off) & mask) == want;
}

/* Maps a block, once; its clocks and power are on and checked by now. The caller's next read may be the first ever. */
static int
block_open(unsigned b)
{
	NEXT("registers at %#x", block[b].pa);
	if (!isp.va[b]) {
		isp.va[b] = ml_io_map(block[b].pa, block[b].bytes);
		if (!isp.va[b]) {
			return ENOMEM;
		}
		wuji_cam_first_access();
	}
	return 0;
}

/* ---- clocks and power domains ---- */
static void
bits(unsigned b, uint32_t reg, uint32_t clear, uint32_t set)
{
	if (b == Gcc) {
		(void)sm8850_gcc_update32((volatile uint32_t *)(isp.va[Gcc] + reg), clear, set);    /* shared: under its lock */
	} else {
		wr(b, reg, (rd(b, reg) & ~clear) | set);
	}
}

#define DOMAIN_OFF    1u
#define DOMAIN_RETAIN (1u << 11)
#define DOMAIN_FIELDS (0xfff000u | 6u)                      /* the wait counts; bits 1 and 2: hardware control */
#define DOMAIN_WAITS  (2u << 20 | 2u << 16 | 0xfu << 12)
#define PLL_OPMODE    0x04u
#define PLL_L         0x10u     /* +4 alpha, +8 user control, +c its upper word, +10 three words of configuration */
#define PLL_USER      0x18u

static bool
source_set(uint32_t reg, uint32_t cfg)
{
	bits(CamCc, reg, 0, 2);                         /* on while it changes */
	bool ok = wait_for(CamCc, reg, CLOCK_OFF, 0, 500);
	if (ok) {
		wr(CamCc, reg + 4, cfg);
		bits(CamCc, reg, 0, 1);
		ok = wait_for(CamCc, reg, 1, 0, 500);
	}
	bits(CamCc, reg, 2, 0);
	return ok && !(rd(CamCc, reg) & 3) && rd(CamCc, reg + 4) == cfg;
}

static int
pll_on(uint32_t at, uint32_t val, uint32_t *ours)
{
	const uint32_t l = val & 0xffff, words[7] = {l | 0x48u << 16, val >> 16, at ? 0x0408 : 0x8408, 2, 0x25c400e7, 0x0a8062e0, 0xf51dea20};
	const uint32_t user = rd(CamCc, at + PLL_USER);
	*ours = 0;
	if (user & 1u << 25) {
		return EBUSY;                           /* voted for by somebody */
	}
	if ((rd(CamCc, at + PLL_OPMODE) & 1) && (rd(CamCc, at) & 1)) {
		return (rd(CamCc, at + PLL_L) & 0xffff) == l ? 0 : EBUSY;
	}
	*ours = 1;
	for (unsigned i = 0; i < 7; i++) {
		wr(CamCc, at + PLL_L + 4 * i, words[i]);
	}
	bits(CamCc, at, 1, 0);
	wr(CamCc, at + PLL_OPMODE, 0);
	bits(CamCc, at, 0, 4);                          /* out of reset */
	wr(CamCc, at + PLL_OPMODE, 1);
	if (!wait_for(CamCc, at, 1u << 31, 1u << 31, 1500)) {
		return ETIMEDOUT;
	}
	bits(CamCc, at + PLL_USER, 0, 7);
	bits(CamCc, at, 0, 1);
	return 0;
}

/* A step of power[], for this run's camera: CSIPHY2's timer source, timer and clock are 0x20044 to 0x20060, CSIPHY3's 0x20 further on
 * (camcc-canoe.c). */
static struct isp_power
power_at(unsigned i)
{
	struct isp_power p = power[i];
	p.reg += isp.rear && p.block == CamCc && p.reg >= 0x20044 && p.reg <= 0x20060 ? 0x20 : 0;
	return p;
}

static int
power_step(unsigned i, uint32_t *old)
{
	const struct isp_power step = power_at(i), *p = &step;
	int err = 0;
	*old = rd(p->block, p->reg);
	switch (p->op) {
	case OpBits:
		bits(p->block, p->reg, 0, p->val);
		/* With hardware gating (bit 1) the status may read "off" on a good clock. */
		if (p->wait && !wait_for(p->block, p->reg, CLOCK_OFF, 0, 2000) && !(rd(p->block, p->reg) & 2)) {
			err = ETIMEDOUT;
		} else if (!(rd(p->block, p->reg) & p->val) && (p->block == Gcc || p->wait || (rd(p->block, p->reg) & CLOCK_OFF))) {
			err = EIO;                      /* 0x21348 (core AHB) does not take the bit, but runs: it reads 0x8000000, on or off */
		}
		break;
	case OpWrite:
		wr(p->block, p->reg, p->val);
		break;
	case OpDomain:
		bits(CamCc, p->reg, DOMAIN_FIELDS, DOMAIN_WAITS);
		bits(CamCc, p->reg, DOMAIN_OFF, 0);
		if (!wait_for(CamCc, p->reg + 4, 1u << 16, 1u << 16, 4000)) {
			err = ETIMEDOUT;
		} else {
			IODelay(2);
			bits(CamCc, p->reg, 0, DOMAIN_RETAIN);
		}
		break;
	case OpPll:
		err = pll_on(p->reg, p->val, old);
		break;
	default:
		*old = rd(CamCc, p->reg + 4);
		err = source_set(p->reg, p->val) ? 0 : ETIMEDOUT;
	}
	WUJI_LOG("wuji cam: power %u: %#x: was %#x, reads %#x %#x -> %d\n", i, p->reg, *old, rd(p->block, p->reg),
	    rd(p->block, p->reg + 4), err);
	return err;
}

/* 0, or the register that did not go back. */
static uint32_t
power_undo(unsigned i, uint32_t old)
{
	const struct isp_power step = power_at(i), *p = &step;
	switch (p->op) {
	case OpBits:
		bits(p->block, p->reg, p->val & ~old, 0);
		return (rd(p->block, p->reg) ^ old) & p->val ? p->reg : 0;
	case OpWrite:
		wr(p->block, p->reg, old);
		return rd(p->block, p->reg) == old ? 0 : p->reg;
	case OpDomain:
		if (old & DOMAIN_OFF) {
			bits(CamCc, p->reg, 0, DOMAIN_OFF);
			if (!wait_for(CamCc, p->reg + 4, 1u << 15, 1u << 15, 4000)) {
				return p->reg;
			}
		}
		bits(CamCc, p->reg, DOMAIN_FIELDS | DOMAIN_RETAIN, old & (DOMAIN_FIELDS | DOMAIN_RETAIN));
		return (rd(CamCc, p->reg) ^ old) & (DOMAIN_FIELDS | DOMAIN_RETAIN | DOMAIN_OFF) ? p->reg : 0;
	case OpPll:
		if (old) {                              /* ours */
			bits(CamCc, p->reg, 1, 0);
			bits(CamCc, p->reg + PLL_USER, 7, 0);
			wr(CamCc, p->reg + PLL_OPMODE, 0);
			if ((rd(CamCc, p->reg) & 1) || (rd(CamCc, p->reg + PLL_USER) & 7) || (rd(CamCc, p->reg + PLL_OPMODE) & 1)) {
				return p->reg + PLL_OPMODE;     /* not p->reg: 0 for the first one */
			}
		}
		return 0;
	default:
		return source_set(p->reg, old) ? 0 : p->reg;
	}
}

static const char *const votes[] ISP_CONST = {kMxc, kMmcx, kMx, kMm1, kMm0, kSh0, kMc0};
#define VOTES (sizeof(votes) / sizeof(votes[0]))
static struct {
	uint32_t on, off;
} tally[POWER_STEPS + VOTES];                /* since the boot: power[], then votes[]; the same twice whenever nothing is on */

/* Votes to the top of the range: what the boot loader left for the display cannot be read, and must not come out lower. */
static int
power_up(void)
{
	NEXT("votes for mxc, mmcx, mx, MM1, MM0, SH0, MC0");
	while (isp.votes < VOTES) {
		const int err = wuji_rpmh_vote(RpmhCamera, votes[isp.votes], UINT32_MAX);
		if (!err || err == ETIMEDOUT) {         /* one that timed out may have gone through */
			tally[POWER_STEPS + isp.votes++].on++;
		}
		TRY(err);
	}
	TRY(block_open(Gcc));
	WUJI_LOG("wuji cam: GCC 0x26040 reads %#x (not touched)\n", rd(Gcc, 0x26040));
	while (isp.steps < POWER_STEPS) {
		if (power[isp.steps].block == CamCc && power[isp.steps - 1].block == Gcc) {
			TRY(block_open(CamCc));
		}
		NEXT("power %u: %#x", isp.steps, power_at(isp.steps).reg);
		TRY(0);                                 /* canceled: before the step counts as begun, for the way back takes it for written */
		tally[isp.steps++].on++;
		const int err = power_step(isp.steps - 1, &isp.old[isp.steps - 1]);
		if (err) {
			return err;
		}
	}
	return 0;
}

static int
power_down(void)
{
	if (isp.steps) {
		NEXT("clocks and power domains off");
	}
	for (; isp.steps; isp.steps--) {
		const uint32_t left = power_undo(isp.steps - 1, isp.old[isp.steps - 1]);
		if (left) {                             /* what it depends on stays on */
			WUJI_LOG("wuji cam: power %u: %#x DID NOT GO BACK: reads %#x\n", isp.steps - 1, left, rd(power[isp.steps - 1].block, left));
			return EIO;
		}
		tally[isp.steps - 1].off++;
	}
	for (; isp.votes; isp.votes--) {
		const int err = wuji_rpmh_vote(RpmhCamera, votes[isp.votes - 1], 0);
		if (err) {
			return err;
		}
		tally[POWER_STEPS + isp.votes - 1].off++;
	}
	return 0;
}

/* ---- CSIPHY3's supplies: L1D, 1.2 V, and L3I, 0.88 V. Android switches L3I off with the camera; the storage's and USB's PHYs are on it too ---- */
#define SUPPLY_LDO 0x04      /* the type register's */
/* A vote cannot be read back, so the PMIC is asked. Its peripherals are named by the devicetree's regulator-ocp-notifier (periph-8c3 is l3i;
 * l1d follows from l2d, 3c2, and l4d, 3c4). Registers as Linux's qcom_spmi-regulator.c has them for this kind: 0x04 type, 0x05 subtype,
 * 0x08 bit 7 ready, 0x46 bit 7 on, 0x40 and 0x41 millivolts. Not proven on this PMIC, so all of it has to fit, on or off, and to read the same
 * twice in a row (boot 53: a subtype that was 0 once): else an error, and nothing is voted. subtype: 0, any. */
static int
supply_look(uint32_t ppid, uint8_t subtype, uint32_t mv, bool *on)
{
	static const uint8_t at[7] ISP_CONST = {0x04, 0x05, 0x08, 0x40, 0x41, 0x45, 0x46};
	uint8_t was[7], v[7] = {0};
	int err = ENXIO;
	for (unsigned t = 0; err == ENXIO && t < 4; t++) {
		memcpy(was, v, sizeof(v));
		err = 0;
		for (unsigned i = 0; !err && i < 7; i++) {
			err = wuji_spmi_read8(ppid, at[i], &v[i]) ? EIO : 0;
		}
		err = err ? err : memcmp(was, v, sizeof(v)) ? ENXIO : 0;
	}
	*on = v[6] & 0x80;
	if (!err && (v[0] != SUPPLY_LDO || !v[1] || v[1] == 0xff || (subtype && v[1] != subtype) || ((v[2] ^ v[6]) & 0x80) ||
	    ((uint32_t)v[4] << 8 | v[3]) != mv)) {
		err = ENXIO;
	}
	WUJI_LOG("wuji cam: supply %#x: %s, %u mV; type %#x/%#x status %#x mode %#x enable %#x -> %d\n", ppid, *on ? "on" : "off", v[4] << 8 | v[3],
	    v[0], v[1], v[2], v[5], v[6], err);
	return err;
}

/* L1D is on whenever the display or USB is: if it does not read so, these registers are not what we take them for, and nothing they say
 * of L3I counts. */
int
wuji_cam_isp_supplies(bool *l3i)
{
	bool l1d = false;
	*l3i = false;
	const int err = supply_look(0x3c1, 0, 1200, &l1d);
	return err ? err : !l1d ? ENXIO : supply_look(0x8c3, WUJI_CAM_L3I_SUBTYPE, 880, l3i);
}

/* Asked right before this camera's PHY is touched. The front one's supplies are on all the time. */
static int
supplied(void)
{
	bool on = true;
	const int err = isp.rear ? wuji_cam_isp_supplies(&on) : 0;
	return err ? err : on ? 0 : ENXIO;
}

/* Our own vote, only while the rail is off. The boot loader's vote for the storage or USB is the same voter's as ours: written over and then
 * withdrawn, it would be gone, and their supply with it. A vote or a withdrawal that is not seen to have done its work leaves L3iLost: not touched
 * again in this boot, and the cameras stay busy. */
static int
l3i_on(void)
{
	QcomRpmhResource r;
	bool on;
	int err = wuji_cam_isp_supplies(&on);
	if (err || on) {
		return err;
	}
	err = wuji_rpmh_find(kL3i, &r);
	if (err) {
		return err;
	}
	NEXT("L3I on, 880 mV");
	isp.l3i = L3iLost;
	err = wuji_rpmh_vrm_on(kL3i, 880, 7 /* high power, the devicetree's */);
	for (unsigned t = 0; !err && isp.l3i == L3iLost && t < 5; t++) {
		IOSleep(1);
		if (!supplied()) {
			isp.l3i = L3iOurs;
		}
	}
	return err ? err : isp.l3i == L3iOurs ? 0 : ENXIO;
}

static int
l3i_off(void)
{
	bool on;
	int err = 0;
	if (isp.l3i == L3iOurs) {
		NEXT("our vote for L3I back");
		isp.l3i = L3iLost;
		err = wuji_rpmh_vrm_enable(kL3i, 0);
		for (unsigned t = 0; !err && isp.l3i && t < 5; t++) {
			IOSleep(1);
			if (!wuji_cam_isp_supplies(&on) && !on) {
				isp.l3i = 0;
			}
		}
	}
	if (isp.l3i) {
		WUJI_LOG("wuji cam: L3I: WHAT BECAME OF OUR VOTE IS NOT KNOWN: no camera until a restart\n");
	}
	return err ? err : isp.l3i ? EIO : 0;
}

/* look: =111, which votes for nothing; with L3I off there is no CSIPHY3 to look at then. */
static int
versions(bool look)
{
	const unsigned b = isp.rear ? Phy3 : Phy;
	uint32_t phy = 0;
	bool there = true;
	TRY(block_open(Csid));
	const uint32_t csid = rd(Csid, 0);
	WUJI_LOG("wuji cam: CSID0 version %#x (Android 0x3000000a)\n", csid);
	TRY(block_open(Tfe));
	const uint32_t tfe = rd(Tfe, 0), bus = rd(Tfe, 0x1000);
	WUJI_LOG("wuji cam: TFE0 version %#x (Android 0x20000000), bus %#x (Android 0x60000000)\n", tfe, bus);
	if (isp.rear) {
		TRY(wuji_cam_isp_supplies(&there));
		if (!there && !look) {
			return ENXIO;
		}
	}
	if (there) {
		TRY(block_open(b));
		TRY(supplied());        /* again: block_open() waits before the first time */
		wr(b, PHY_RESET, 1);    /* the version shows only out of reset, with these two written */
		IODelay(100);
		wr(b, PHY_RESET, 0);
		wr(b, PHY_POWER, 2);
		for (unsigned i = 0; i < 4; i++) {
			phy |= (rd(b, PHY_STATUS + 4 * (12 + i)) & 0xff) << 8 * i;
		}
		wr(b, PHY_POWER, 0);
		wr(b, PHY_RESET, 1);
		WUJI_LOG("wuji cam: CSIPHY%u version %#x\n", isp.rear ? 3 : 2, phy);
	} else {
		WUJI_LOG("wuji cam: CSIPHY3 not read: L3I is off\n");
	}
	/* This tablet's, at every boot so far; for CSIPHY3 CSIPHY2's. Anything else is not what the rest is written for, or does not read right. */
	return csid == 0x3000000au && tfe == 0x20000000u && bus == 0x60000000u && (!there || phy == 0x40010000u) ? 0 : ENXIO;
}

/* ---- memory and the SMMU ---- */
static void
memory_down(void)
{
	if (isp.cb || (isp.armed & ArmReceiver)) {
		return;                                 /* something may still write there */
	}
	if (isp.ring) {
		bzero((void *)(wuji_cam_memory_at(isp.ring) + WUJI_CAM_DATA), BUFS * WUJI_CAM_SLOT_BYTES);
		wuji_cam_memory_put(isp.ring);          /* whoever still maps it keeps it */
		isp.ring = NULL;
		bzero(isp.buf, sizeof(isp.buf));
	}
	for (unsigned b = 0; b < BUFS; b++) {
		if (isp.buf[b] && !(b == 1 && isp.frame)) {
			bzero((void *)isp.buf[b], round_page(isp.bytes));
			kmem_free(kernel_map, isp.buf[b], round_page(isp.bytes));
			isp.buf[b] = 0;
		}
	}
	if (isp.tables) {
		kmem_free(kernel_map, isp.tables, TABLE_BYTES);
		isp.tables = 0;
	}
}

void
wuji_cam_frame_drop(void)
{
	isp.frame = false;
	memory_down();
}

/* A part of a buffer out of the CPU's caches, which the camera does not see. */
static void
flush(unsigned b, uint32_t off, uint32_t bytes)
{
	for (uint32_t n; bytes; off += n, bytes -= n) {
		n = MIN(bytes, (uint32_t)PAGE_SIZE - off % (uint32_t)PAGE_SIZE);
		flush_dcache64((addr64_t)ptoa_64(pmap_find_phys(kernel_pmap, isp.buf[b] + off)) + off % PAGE_SIZE, n, TRUE);
	}
}

/* What a buffer is filled with before the rear camera's frame, each with its own: what is left of it says where the lines were laid. */
static uint8_t
mark_of(unsigned b)
{
	return b ? 0x5a : 0xa5;
}

static int
memory_up(uint32_t bytes)
{
	isp.bytes = bytes;
	isp.bufs = isp.ring ? BUFS : 2;
	NEXT("memory: %u times %u bytes", isp.bufs, bytes);
	for (unsigned b = 0; b < isp.bufs && isp.ring; b++) {
		isp.buf[b] = wuji_cam_memory_at(isp.ring) + WUJI_CAM_DATA + b * WUJI_CAM_SLOT_BYTES;
	}
	for (unsigned b = 0; b < isp.bufs && !isp.ring; b++) {
		if (kmem_alloc(kernel_map, &isp.buf[b], round_page(bytes), KMA_DATA_SHARED | KMA_ZERO, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			isp.buf[b] = 0;
			return ENOMEM;
		}
	}
	if (kmem_alloc_contig(kernel_map, &isp.tables, TABLE_BYTES, PAGE_MASK, 0, 0, KMA_DATA | KMA_ZERO, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		isp.tables = 0;
		return ENOMEM;
	}
	isp.tables_pa = ptoa_64(pmap_find_phys(kernel_pmap, isp.tables));
	return 0;
}

/* The buffers as physically contiguous runs: how many, and into r unless it is NULL. */
static unsigned
runs(ArmSmmu4KRange *r)
{
	unsigned n = 0;
	for (unsigned b = 0; b < isp.bufs; b++) {
		uint64_t next = 0;
		for (uint32_t off = 0; off < isp.bytes; off += PAGE_SIZE) {
			const uint64_t pa = ptoa_64(pmap_find_phys(kernel_pmap, isp.buf[b] + off));
			if (!pa) {
				return 0;
			}
			if (pa != next) {
				if (r) {
					r[n] = (ArmSmmu4KRange){IOVA(b) + off, pa, 0, ArmSmmu4KRead | ArmSmmu4KWrite, 0, 2};
				}
				n++;
			}
			if (r) {
				r[n - 1].bytes += PAGE_SIZE;
			}
			next = pa + PAGE_SIZE;
		}
	}
	return n;
}

static int smmu_read32(__unused void *c, size_t at, uint32_t *v) {*v = rd(Smmu, (uint32_t)at); return 0;}
static int smmu_read64(__unused void *c, size_t at, uint64_t *v) {*v = rd64(Smmu, (uint32_t)at); return 0;}
static int smmu_write32(__unused void *c, size_t at, uint32_t v) {wr(Smmu, (uint32_t)at, v); return 0;}
static int smmu_write64(__unused void *c, size_t at, uint64_t v) {wr64(Smmu, (uint32_t)at, v); return 0;}
static int smmu_barrier(__unused void *c) {barrier(); return 0;}
static const ArmSmmu4KIo smmu_io ISP_CONST = {0, 0x100000, smmu_read32, smmu_read64, smmu_write32, smmu_write64, smmu_barrier};
#define S2CR(slot) (0xc00u + 4 * (slot))
#define SMR(slot)  (0x800u + 4 * (slot))
#define S2CR_FAULT (2u << 16)
#define NO_SLOT    ~0u

/* Our stream to "fault", its slot free, the bank off: each only after the one before has read back right. */
static int
smmu_down(void)
{
	ArmSmmu4KProgramResult result = {0};
	if (!isp.cb) {
		return 0;
	}
	NEXT("the stream out of the SMMU");
	if (!sm8850_apps_smmu_lock()) {
		return ENOMEM;
	}
	const uint32_t fsr = rd(Smmu, isp.cb + 0x58);
	int err = EIO;
	/* Called again after a failure: a slot once free may be another's by then, and a bank once off too, so neither is written again. */
	if (isp.slot != NO_SLOT) {
		wr(Smmu, S2CR(isp.slot), S2CR_FAULT);
		if ((rd(Smmu, S2CR(isp.slot)) >> 16 & 3) == 2) {
			wr(Smmu, SMR(isp.slot), 0);
			if (!rd(Smmu, SMR(isp.slot))) {
				wr(Smmu, S2CR(isp.slot), isp.s2cr);
				isp.slot = NO_SLOT;
				isp.bank_on = true;
			}
		}
	}
	if (isp.slot == NO_SLOT && isp.bank_on) {
		wr(Smmu, isp.cb, 0);
		isp.bank_on = rd(Smmu, isp.cb) != 0;
	}
	if (isp.slot == NO_SLOT && !isp.bank_on && ArmSmmu4KSyncContextTlb(&smmu_io, isp.cb, isp.asid, 0, 1000, &result) == ArmSmmu4KSuccess) {
		err = 0;
	}
	sm8850_apps_smmu_unlock();
	WUJI_LOG("wuji cam: SMMU: status %#x, taken back -> %d%s\n", fsr, err, err ? ": THE MEMORY STAYS" : "");
	if (!err) {
		isp.cb = 0;
	}
	return err;
}

static int
smmu_up_locked(const ArmSmmu4KRange *r, unsigned n)
{
	static const uint8_t widths[6] ISP_CONST = {32, 36, 40, 42, 44, 48};
	const uint32_t scr0 = rd(Smmu, 0), id0 = rd(Smmu, 0x20), id1 = rd(Smmu, 0x24), id2 = rd(Smmu, 0x28);
	const uint32_t slots = id0 & 255, banks = id1 & 255, s2banks = id1 >> 16 & 255, page = id1 >> 31 ? 0x10000 : 0x1000;
	const uint32_t first = page << ((id1 >> 28 & 7) + 1), width = id2 >> 4 & 15;
	/* On, and strangers' streams fault; the shape is the one this code knows. */
	if ((scr0 & 0x407) != 0x406 || !(id0 >> 27 & 1) || id0 >> 8 & 1 || !slots || slots > 128 || banks < 4 || banks > 128 || width > 5 ||
	    (uint64_t)first + (uint64_t)banks * page > block[Smmu].bytes) {
		WUJI_LOG("wuji cam: SMMU: %#x %#x %#x %#x are not what this code knows\n", scr0, id0, id1, id2);
		return ENOTSUP;
	}
	uint64_t used[2] = {0, 0}, asids[4] = {1, 0, 0, 0};     /* ASID 0 is never ours */
	uint32_t slot = slots, bank = 0, asid = 1;
	for (uint32_t i = 0; i < slots; i++) {
		const uint32_t smr = rd(Smmu, SMR(i)), s2cr = rd(Smmu, S2CR(i));
		if (!(smr >> 31)) {
			slot = slot == slots ? i : slot;
			continue;
		}
		if (!((SID ^ smr) & ~(smr >> 16) & 0x7fff)) {
			WUJI_LOG("wuji cam: SMMU: stream %#x is taken: slot %u %#x %#x\n", SID, i, smr, s2cr);
			return EBUSY;
		}
		used[(s2cr & 127) / 64] |= 1ull << (s2cr & 63);
	}
	for (uint32_t b = s2banks; b < banks; b++) {
		const uint32_t asid_at = first + b * page + 0x20;
		if (used[b / 64] >> b % 64 & 1 && rd(Smmu, first + b * page) & 1) {
			const uint64_t id = rd64(Smmu, asid_at) >> 48;
			asids[id / 64 & 3] |= 1ull << id % 64;
		}
	}
	/* From 78 down, as the sensors: 79 is Wi-Fi's whichever of us comes first. */
	for (uint32_t b = banks > 81 ? 78 : banks - 3, tries = 0; !bank && b >= 16 && b >= s2banks && tries < 8; b--, tries++) {
		if (!(used[b / 64] >> b % 64 & 1) && !(rd(Smmu, first + b * page) & 1)) {
			bank = b;
		}
	}
	while (asid < 256 && asids[asid / 64] >> asid % 64 & 1) {
		asid++;
	}
	if (slot == slots || !bank || asid == 256) {
		WUJI_LOG("wuji cam: SMMU: no free slot (%u of %u), bank (%u) or ASID (%u)\n", slot, slots, bank, asid);
		return EBUSY;
	}

	const ArmSmmu4KConfig config = {32, widths[width], isp.tables_pa, isp.bufs * (isp.bytes / 4096 + PAGE_SIZE / 4096)};
	ArmSmmu4KResult built = {0};
	const ArmSmmu4KStatus status = ArmSmmu4KBuild(&config, r, n, (uint64_t *)isp.tables, TABLE_PAGES, &built);
	if (status != ArmSmmu4KSuccess || built.start_level != 1 || built.leaf_pages != isp.bufs * (round_page(isp.bytes) / 4096)) {
		WUJI_LOG("wuji cam: SMMU: page tables for %u runs: status %d\n", n, status);
		return EIO;
	}
	clean_dcache64((addr64_t)isp.tables_pa, TABLE_BYTES, TRUE);

	/* From here on hardware is written; smmu_down() takes any part of it back. */
	const ArmSmmu4KContextConfig context = {&config, 0, &built, 0, id0, id2, asid, 0, 0, 0, 0};
	ArmSmmu4KProgramResult result = {0};
	isp.slot = slot;
	isp.asid = asid;
	isp.s2cr = rd(Smmu, S2CR(slot));
	isp.cb = first + bank * page;
	wr(Smmu, S2CR(slot), S2CR_FAULT);
	wr(Smmu, isp.cb + 4, ACTLR);
	if ((rd(Smmu, S2CR(slot)) >> 16 & 3) != 2 || rd(Smmu, isp.cb + 4) != ACTLR ||
	    ArmSmmu4KProgramDisabledContext(&smmu_io, bank, &context, 1000, &result) != ArmSmmu4KSuccess) {
		return EIO;
	}
	bits(Smmu, isp.cb, 1u << 6, 0);                         /* no interrupt handler: the fault status is read */
	wr(Smmu, S2CR(slot), bank);
	wr(Smmu, SMR(slot), 1u << 31 | SID);
	WUJI_LOG("wuji cam: SMMU: stream %#x in slot %u, bank %u, ASID %u, %u runs, control %#x\n", SID, slot, bank, asid, n, rd(Smmu, isp.cb));
	return (rd(Smmu, isp.cb) & 0x41) == 1 && (rd(Smmu, S2CR(slot)) & 0x300ff) == bank && rd(Smmu, SMR(slot)) == (1u << 31 | SID) ? 0 : EIO;
}

static int
smmu_up(void)
{
	TRY(block_open(Smmu));
	const unsigned n = runs(NULL);
	ArmSmmu4KRange *r = n ? IOMallocData(n * sizeof(*r)) : NULL;
	if (!r) {
		return ENOMEM;
	}
	(void)runs(r);
	for (unsigned i = 0; i < n; i++) {                      /* the camera does not see the caches */
		flush_dcache64((addr64_t)r[i].physical, (unsigned)r[i].bytes, TRUE);
	}
	int err = ENOMEM;
	if (sm8850_apps_smmu_lock()) {
		err = smmu_up_locked(r, n);
		sm8850_apps_smmu_unlock();
	}
	IOFreeData(r, n * sizeof(*r));
	return err;
}

/* ---- the picture's way ---- */
struct shape {
	uint32_t width, height;
	uint32_t line, stride;               /* bytes of a packed RAW10 line, and what is set aside for one: the memory and the frame increment */
};
/* The rear one's 5100 bytes are no multiple of 16. Android's write master goes on by 5120 a line; ours writes whole frames, and how far it
 * goes on is not known: 5120 holds any, and lines_measure() finds out. */
static const struct shape bars = {640, 480, 800, 800}, full = {3264, 2448, 4080, 4080}, rear = {4080, 3072, 5100, 5120};
_Static_assert(5120u * 3072u < 0x1000000u, "IOVA()");

/* The write master takes an address off its queue at each frame's start. */
static void
queue_address(unsigned b)
{
	wr(Tfe, WM_ADDRESS, IOVA(b) >> 8);
	wr(Csid, CSID_AUP, RDI0_BIT);
	wr(Csid, CSID_RUP_AUP, 1);
}

/* what: 1 the paths, 0x11 everything, both at once. how: 1 the hardware, 2 "software", what Qualcomm's driver takes after the input is cut off, 5
 * the hardware and the interrupt controller. Does it say that it is done? */
static bool
receiver_reset(uint32_t what, uint32_t how)
{
	wr(Csid, CSID_TOP + 8, TOP_RESET_DONE);
	wr(Csid, CSID_TOP + 4, TOP_RESET_DONE);
	wr(Csid, CSID_IRQ_CMD, 1);
	wr(Csid, CSID_RST_CFG, what);
	wr(Csid, CSID_RST_CMD, how);
	const bool done = wait_for(Csid, CSID_TOP, TOP_RESET_DONE, TOP_RESET_DONE, 100000);
	if (!done) {
		WUJI_LOG("wuji cam: CSID0 reset %#x/%u: no answer, status %#x\n", what, how, rd(Csid, CSID_TOP));
	}
	return done;
}

static int
receiver_start(const struct shape *s, uint32_t source)
{
	static const struct {
		uint16_t at;
		uint32_t v;
	} wm[] = {
		{0x0c, 0xffff}, {0x14, 0xffff}, {0x18, 0}, {0x38, 0}, {0x3c, 1}, {0x30, 0}, {0x34, 1}, {0x60, 1}, {0x64, 0xffffffff},
		{0x00, 1u << 16 | 1},                   /* whole frames */
	};
	NEXT("CSID0 reset");
	isp.armed |= ArmReceiver;
	if (!receiver_reset(0x11, 5)) {
		return ETIMEDOUT;
	}
	wr(Csid, CSID_TOP + 8, TOP_RESET_DONE);
	wr(Csid, CSID_IRQ_CMD, 1);

	NEXT("write master 23");
	wr(Tfe, TFE_CGC, 0x7ffffff);
	wr(Tfe, TFE_TEST_BUS, 0);
	wr(Tfe, WM_CFG + 8, isp.bytes >> 8);
	for (unsigned i = 0; i < sizeof(wm) / sizeof(wm[0]); i++) {
		wr(Tfe, WM_CFG + wm[i].at, wm[i].v);
	}
	wr(Tfe, WM_ADDRESS, IOVA(0) >> 8);
	wr(Tfe, WM_ADDRESS, IOVA(1) >> 8);

	NEXT("CSID0 for %u x %u, source %#x", s->width, s->height, source);
	wr(Csid, CSID_RX_CFG0, 3 | 0x3210u << 4 | source);      /* four lanes, in order */
	wr(Csid, CSID_RX_CFG1, 1);                              /* ECC */
	wr(Csid, CSID_RX_LOOK, 0x2bu << 20 | 0x2bu << 4 | 3);   /* for receiver_tell() alone */
	/* Type 0x2b, RAW10, as it comes (0xf: not unpacked), time stamps as Android. */
	const uint32_t cfg = 0x2bu << 16 | 0xfu << 12 | 1u << 9 | 1u << 6 | 1u << 5;
	wr(Csid, RDI0_CFG0, cfg);
	wr(Csid, RDI0_CFG1, 1u << 15);
	wr(Csid, RDI0_PIX_STORE, 4u << 1 | 1);
	wr(Csid, RDI0_CTRL, 0);
	wr(Csid, RDI0_CFG0, cfg | 1u << 31);
	static const uint16_t status[3] = {CSID_RX, CSID_RDI0, CSID_BUF_DONE};
	for (unsigned i = 0; i < 3; i++) {
		wr(Csid, status[i] + 8u, 0xffffffff);
		wr(Csid, status[i] + 4u, i < 2 ? 0xffffffff : RDI0_WRITTEN);
	}
	wr(Csid, CSID_IRQ_CMD, 1);
	for (unsigned i = 0; i < 2; i++) {                      /* one address each */
		wr(Csid, CSID_AUP, RDI0_BIT);
		wr(Csid, CSID_RUP_AUP, 1);
	}
	wr(Csid, CSID_RUP, RDI0_BIT);
	wr(Csid, CSID_RUP_AUP, 1);
	wr(Csid, RDI0_CTRL, 1);
	return 0;
}

/* Off, and known to be idle, in the order of Qualcomm's driver (cam_ife_csid_ver2_stop): first the reset of the paths, with the paths and the
 * write master still on. It cuts the frame off where it is and reports done once nothing moves any more. With the write master off before
 * it, the rest of the frame had nowhere to go, and no reset reported done again (boots 57 and 58). If it does not answer all the same, the
 * input is cut off and all of CSID0 reset. The write master's addresses have to stand still, too. */
static int
receiver_stop(void)
{
	uint32_t was[4];
	NEXT("receiver and write master off");
	wr(Csid, CSID_RX + 4, 0);
	wr(Csid, CSID_RDI0 + 4, 0);
	wr(Csid, CSID_BUF_DONE + 4, 0);
	bool idle = receiver_reset(1, 1);
	if (!idle) {
		NEXT("the paths do not answer: all of CSID0 reset");
		wr(Csid, CSID_RX_CFG0, 0);
		wr(Csid, CSID_RX_CFG1, 0);
		idle = receiver_reset(0x11, 2) || receiver_reset(0x11, 5);
	}
	wr(Csid, RDI0_CTRL, 0);
	bits(Csid, RDI0_CFG0, 1u << 31, 0);
	wr(Csid, CSID_RUP, RDI0_BIT);
	wr(Csid, CSID_RUP_AUP, 1);
	wr(Tfe, WM_CFG, 0);
	idle = idle && !rd(Tfe, WM_CFG);
	for (unsigned i = 0; i < 4; i++) {
		was[i] = rd(Tfe, WM_STATUS + 4 * i);
	}
	IODelay(2000);
	for (unsigned i = 0; i < 4; i++) {
		idle = idle && rd(Tfe, WM_STATUS + 4 * i) == was[i];
	}
	if (!idle) {
		WUJI_LOG("wuji cam: THE WRITE MASTER DOES NOT STOP: reset %#x, control %#x, address %#x; clocks, tables and memory stay\n",
		    rd(Csid, CSID_TOP), rd(Tfe, WM_CFG), rd(Tfe, WM_STATUS + 12));
		return ETIMEDOUT;
	}
	isp.armed &= ~(unsigned)ArmReceiver;
	return 0;
}

static void
tpg_reset(void)
{
	wr(Tpg, 0x64, 0);
	wr(Tpg, 0x1e4, 0);
	wr(Tpg, 0x1e8, 1);
	wr(Tpg, 0x1f0, 1);
	wr(Tpg, 0x1f4, 1);
	IODelay(100);
}

static int
tpg_start(void)
{
	static const struct {
		uint16_t at;
		uint32_t v;
	} set[] = {
		{0x78, 0}, {0x70, 4000}, {0x74, 100}, {0xac, 0},        /* bars; clocks between lines, lines between frames; no gaps */
		{0x6c, 0x12345678}, {0x68, 0},                          /* channel 0, one data type, no end */
		{0x7c, 640u << 16 | 480}, {0x80, 0x2b}, {0x84, 2u << 28 | 8},    /* RAW10, color bars */
		{0x1e4, 3}, {0x64, 0xau << 16 | 3u << 4},               /* four lanes, D-PHY */
	};
	TRY(block_open(Tpg));
	WUJI_LOG("wuji cam: TPG15 version %#x\n", rd(Tpg, 0));
	isp.armed |= ArmTpg;
	tpg_reset();
	for (unsigned i = 0; i < sizeof(set) / sizeof(set[0]); i++) {
		wr(Tpg, set[i].at, set[i].v);
	}
	/* On, off, the registers taken over, on again: another SM8850's gave no frame when only told to go on. */
	wr(Tpg, 0x1f4, 1u << 4);
	wr(Tpg, 0x1f4, 0);
	const bool taken = wait_for(Tpg, 0x1e0, 2, 2, 10000);
	WUJI_LOG("wuji cam: TPG15 update %s: %#x\n", taken ? "done" : "NOT SEEN, going on", rd(Tpg, 0x1e0));
	wr(Tpg, 0x1e8, rd(Tpg, 0x1e0));
	wr(Tpg, 0x1f0, 1);
	wr(Tpg, 0x1f4, 1u << 4);
	return 0;
}

/* What Android wrote for these sensors, in its order, but for the interrupt masks: those stay 0 here. Only a reset ends it. The two cameras'
 * differ in the settle count alone: 672 and 1344 Mbps. */
static int
phy_start(void)
{
	const unsigned b = isp.rear ? Phy3 : Phy;
	static const uint16_t lanes[5] = {0x000, 0x400, 0x800, 0xc00, 0xe00};     /* the last one: the clock */
	static const uint8_t lane[][2] = {
		{0x94, 0}, {0xa0, 0}, {0x90, 0x0f}, {0x98, 8}, {0x94, 7}, {0x30, 0}, {0x00, 0x8c}, {0x38, 0xfe}, {0x2c, 1}, {0x34, 0x0f},
		{0x1c, 0x0a}, {0x14, 0x60}, {0x3c, 0xb8}, {0x04, 0x0c}, {0x20, 0}, {0x08, 40 /* settle; the rear one's 24 */}, {0x10, 0x52},
		{0x94, 0}, {0x5c, 0}, {0x60, 0}, {0x64, 0},             /* no skew calibration below 1.5 Gbps */
		{0x28, 4}, {0x00, 0x80}, {0x0c, 0xff}, {0x38, 0x1f},    /* the clock lane alone */
	};
	NEXT("CSIPHY%u", isp.rear ? 3 : 2);
	isp.armed |= ArmPhy;
	wr(b, PHY_RESET, 1);
	IODelay(20);
	wr(b, 0x1084, 0);
	wr(b, 0x108c, 0);
	IODelay(2);
	wr(b, 0x101c, 0x7a);
	wr(b, PHY_POWER, 1);
	wr(b, PHY_LANES, 0xd5);
	for (unsigned l = 0; l < 5; l++) {
		for (unsigned i = 0; i < (l == 4 ? 25 : 21); i++) {
			wr(b, lanes[l] + (uint32_t)lane[i][0], lane[i][0] == 8 && isp.rear ? 24 : lane[i][1]);
			IODelay(i == 4 ? 209 : 0);
		}
	}
	for (unsigned i = 0; i < 11; i++) {
		wr(b, PHY_IRQ_MASK + 4 * i, 0);
	}
	IODelay(100);
	wr(b, PHY_RESET, 2);
	IODelay(10);
	return 0;
}

#define SENSOR_STREAM 0x0100
/* 3264x2448 at 30 frames a second, 672 Mbps on each of four lanes. */
static const struct {
	uint16_t reg;
	uint8_t v;
} sensor[] = {
	{0x0103, 0x01}, {0x36e9, 0x80}, {0x37f9, 0x80}, {0x36ea, 0x07}, {0x36eb, 0x0c}, {0x36ec, 0x5a}, {0x36ed, 0x28},
	{0x37fa, 0x0b}, {0x37fb, 0x71}, {0x37fc, 0x10}, {0x37fd, 0x28}, {0x301f, 0xa6}, {0x3205, 0xc7}, {0x3211, 0x04},
	{0x3270, 0x00}, {0x3271, 0x00}, {0x3272, 0x00}, {0x3273, 0x03}, {0x3301, 0x08}, {0x3303, 0x10}, {0x3306, 0x84},
	{0x3307, 0x04}, {0x3309, 0x88}, {0x330a, 0x01}, {0x330b, 0x0c}, {0x330c, 0x10}, {0x330d, 0x18}, {0x330e, 0x30},
	{0x330f, 0x04}, {0x3310, 0x02}, {0x3314, 0x15}, {0x3317, 0x04}, {0x331f, 0x79}, {0x3326, 0x0e}, {0x3327, 0x0a},
	{0x3329, 0x0b}, {0x3333, 0x10}, {0x3334, 0x40}, {0x3347, 0x0f}, {0x335d, 0x60}, {0x3364, 0x56}, {0x336c, 0xce},
	{0x3390, 0x08}, {0x3391, 0x09}, {0x3392, 0x0f}, {0x3393, 0x10}, {0x3394, 0x20}, {0x3395, 0x28}, {0x33ad, 0x3c},
	{0x33af, 0x70}, {0x33b2, 0x70}, {0x33b3, 0x40}, {0x349f, 0x1e}, {0x34a6, 0x09}, {0x34a7, 0x0f}, {0x34a8, 0x30},
	{0x34a9, 0x20}, {0x34f8, 0x1f}, {0x34f9, 0x08}, {0x3637, 0x43}, {0x363c, 0x8d}, {0x3670, 0x4a}, {0x3674, 0xf6},
	{0x3675, 0xdc}, {0x3676, 0xcc}, {0x367c, 0x09}, {0x367d, 0x0f}, {0x3690, 0x34}, {0x3691, 0x44}, {0x3692, 0x55},
	{0x3698, 0x86}, {0x3699, 0x8d}, {0x369a, 0x99}, {0x369b, 0xb7}, {0x369c, 0x0f}, {0x369d, 0x1f}, {0x36a2, 0x09},
	{0x36a3, 0x0b}, {0x36a4, 0x0f}, {0x36b0, 0x48}, {0x36b1, 0x38}, {0x36b2, 0x41}, {0x370f, 0x01}, {0x3724, 0xc1},
	{0x3771, 0x07}, {0x3772, 0x03}, {0x3773, 0x63}, {0x377a, 0x08}, {0x377b, 0x0f}, {0x3901, 0x04}, {0x3903, 0xa0},
	{0x3905, 0x8d}, {0x391d, 0x01}, {0x3926, 0x23}, {0x393f, 0x80}, {0x3940, 0x00}, {0x3941, 0x00}, {0x3942, 0x00},
	{0x3943, 0x63}, {0x3944, 0x5f}, {0x3c04, 0x01}, {0x3e00, 0x01}, {0x3e01, 0x38}, {0x3e02, 0x00}, {0x4401, 0x13},
	{0x4402, 0x03}, {0x4403, 0x0e}, {0x4404, 0x28}, {0x4405, 0x34}, {0x4407, 0x0e}, {0x440c, 0x42}, {0x440d, 0x42},
	{0x440e, 0x32}, {0x440f, 0x53}, {0x4412, 0x01}, {0x4424, 0x01}, {0x442d, 0x00}, {0x442e, 0x00}, {0x4509, 0x28},
	{0x450d, 0x18}, {0x451d, 0xc8}, {0x4526, 0x09}, {0x4819, 0x0b}, {0x481b, 0x06}, {0x481d, 0x17}, {0x481f, 0x05},
	{0x4821, 0x0c}, {0x4823, 0x06}, {0x4825, 0x05}, {0x4827, 0x05}, {0x4829, 0x0a}, {0x5000, 0x0e}, {0x550e, 0x00},
	{0x550f, 0xbc}, {0x5780, 0x66}, {0x578d, 0x40}, {0x57aa, 0xeb}, {0x36e9, 0x04}, {0x37f9, 0x00},
};

static int
sensor_set(void)
{
	static const uint16_t look[5] = {0x3205, 0x3211, 0x36ea, 0x3e01, 0x4819};
	unsigned same = 0;
	NEXT("the sensor's %u registers", (unsigned)(sizeof(sensor) / sizeof(sensor[0])));
	for (unsigned i = 0; i < sizeof(sensor) / sizeof(sensor[0]); i++) {
		TRY(wuji_cam_sensor_write(sensor[i].reg, sensor[i].v));
		if (!i) {
			IOSleep(2);                     /* the first one is its reset */
		}
		for (unsigned k = 0; k < 5; k++) {
			uint8_t v = 0;
			if (sensor[i].reg == look[k]) {
				TRY(wuji_cam_sensor_read(look[k], &v));
				same += v == sensor[i].v;
				if (v != sensor[i].v) {
					WUJI_LOG("wuji cam: sensor %#x=%#x reads back %#x\n", look[k], sensor[i].v, v);
				}
			}
		}
	}
	WUJI_LOG("wuji cam: sensor registers written, %u of 5 read back the same\n", same);
	return same == 5 ? 0 : EIO;
}

#define REAR_LINES 3174u     /* of a frame's 3184, as Android at most: 33 ms */
#define REAR_GAIN  0x0040u   /* 2.0, what Android starts with */

/* The rear sensor's: all of its table, an exposure for a room, and for =112 its own color bars. */
static int
rear_set(bool bars_on)
{
	static const uint16_t look[4] = {0x034c, 0x034e, 0x0340, 0x0342};      /* width, height, lines of a frame, clocks of a line */
	static const uint8_t want[8] = {4080 >> 8, 4080 & 255, 3072 >> 8, 3072 & 255, 3184 >> 8, 3184 & 255, 5840 >> 8, 5840 & 255};
	uint8_t v[8] = {0};
	int err = 0;
	NEXT("the rear sensor's %u registers", (unsigned)(sizeof(rear_sensor) / sizeof(rear_sensor[0])));
	for (unsigned i = 0; i < sizeof(rear_sensor) / sizeof(rear_sensor[0]); i++) {
		TRY(wuji_cam_sensor_write16(rear_sensor[i].reg, rear_sensor[i].v));
		if (i + 1 == REAR_SENSOR_FIRST) {
			IOSleep(15);
		}
	}
	for (unsigned i = 0; !err && i < 8; i++) {
		err = wuji_cam_sensor_read((uint16_t)(look[i / 2] + i % 2), &v[i]);
	}
	WUJI_LOG("wuji cam: rear sensor: %u x %u, %u lines of %u clocks, %d\n", v[0] << 8 | v[1], v[2] << 8 | v[3], v[4] << 8 | v[5],
	    v[6] << 8 | v[7], err);
	if (err || memcmp(v, want, sizeof(v))) {
		return EIO;                                     /* more lines than that would not stay in the buffer */
	}
	TRY(wuji_cam_sensor_write16(0x0202, REAR_LINES));
	TRY(wuji_cam_sensor_write16(0x0204, REAR_GAIN));
	if (bars_on) {
		TRY(wuji_cam_sensor_write16(0x0600, 2));
	}
	return 0;
}

static uint32_t
us_since(uint64_t t)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time() - t, &ns);
	return (uint32_t)(ns / 1000);
}

/* How far the data came, for the log: read while the clocks run and before anything is reset. */
static void
receiver_tell(void)
{
	const uint32_t at = CSID_RX_LOOK;
	WUJI_LOG("wuji cam: headers: short %#x %#x, long %#x, of no use %#x; lanes %#x %#x %#x %#x\n", rd(Csid, at + 0x10), rd(Csid, at + 0x14),
	    rd(Csid, at + 0x18), rd(Csid, at + 8), rd(Csid, at + 0x28), rd(Csid, at + 0x2c), rd(Csid, at + 0x30), rd(Csid, at + 0x34));
	if (isp.armed & ArmPhy && !supplied()) {
		const unsigned b = isp.rear ? Phy3 : Phy;
		WUJI_LOG("wuji cam: CSIPHY%u lanes %#x %#x %#x %#x clock %#x; status %#x %#x %#x %#x\n", isp.rear ? 3 : 2, rd(b, 0xc0), rd(b, 0x4c0),
		    rd(b, 0x8c0), rd(b, 0xcc0), rd(b, 0xec0), rd(b, PHY_STATUS), rd(b, PHY_STATUS + 4), rd(b, PHY_STATUS + 8), rd(b, PHY_STATUS + 12));
	}
}

/* What the receiver, the path and the write master have seen since the last time. */
static void
receiver_poll(uint32_t now[3])
{
	static const uint16_t from[3] = {CSID_RX, CSID_RDI0, CSID_BUF_DONE};
	for (unsigned i = 0; i < 3; i++) {
		now[i] = rd(Csid, from[i]);
		if (now[i]) {
			wr(Csid, from[i] + 8u, now[i]);
		}
	}
	if (now[0] | now[1] | now[2]) {
		wr(Csid, CSID_IRQ_CMD, 1);
	}
}

static bool
all_same(const uint8_t *p, uint32_t n, uint8_t v)
{
	while (n && p[n - 1] == v) {
		n--;
	}
	return !n;
}

/* Where the write master laid the lines of a buffer, from what it left of the mark: how far apart, if all of each is there, with nothing but
 * the mark or zeros between them and nothing touched after the last; else 0. A line is all there if no 20 bytes, 16 pixels, are still the mark, nor
 * its last 5, 4 pixels. Not every 5: a flat wall may well have such pixels somewhere. */
static uint32_t
lines_measure(const struct shape *s, unsigned b)
{
	static const uint16_t steps[3] = {5100, 5104, 5120};       /* as they come, or to a multiple of 16 bytes, or Android's */
	const uint8_t *p = (const uint8_t *)isp.buf[b], mark = mark_of(b);
	uint32_t end = isp.bytes, step = 0, lines = 0, gaps = 0;
	while (end && p[end - 1] == mark) {
		end--;
	}
	for (unsigned i = 0; i < 3; i++) {
		if (end > steps[i] * (s->height - 1) && end <= steps[i] * s->height) {
			step = steps[i];
		}
	}
	for (uint32_t y = 0; step && y < s->height; y++) {
		const uint8_t *line = p + y * step, *gap = line + s->line;
		uint32_t x = 0;
		while (x < s->line && !all_same(line + x, 20, mark)) {
			x += 20;
		}
		lines += x == s->line && !all_same(gap - 5, 5, mark);
		gaps += all_same(gap, step - s->line, mark) || all_same(gap, step - s->line, 0);
	}
	WUJI_LOG("wuji cam: buffer %u: written up to %u of %u: LINES OF %u BYTES EVERY %u; %u of %u written, %u gaps clean\n", b, end, isp.bytes,
	    s->line, step, lines, s->height, gaps);
	return lines == s->height && gaps == s->height ? step : 0;
}

/* Of the rear sensor's two kinds of packets we take the picture; the other one is its focus data, on channel 1, which nobody takes here. Any
 * other stranger may be the picture itself. */
static int
headers_look(const struct shape *s, uint32_t seen)
{
	const uint32_t taken = rd(Csid, CSID_RX_LOOK + 0x18), stranger = rd(Csid, CSID_RX_LOOK + 8);
	const bool right = (taken & 0x7ffffffu) == (0x2bu << 16 | s->line), known = !(seen & RX_UNMAPPED) || HEADER_TYPE(stranger) == (1u << 6 | 0x30);
	WUJI_LOG("wuji cam: picture: channel %u type %#x, %u bytes%s; not taken: channel %u type %#x, %u bytes%s\n", taken >> 22 & 0x1f,
	    taken >> 16 & 0x3f, taken & 0xffff, right ? "" : " IS NOT THE PICTURE", stranger >> 22 & 0x1f, stranger >> 16 & 0x3f, stranger & 0xffff,
	    known ? "" : " IS NOT THE FOCUS DATA");
	return right && known ? 0 : EIO;
}

static int
capture(const struct shape *s)
{
	const uint64_t begin = mach_absolute_time();
	uint32_t written = 0, starts = 0, ends = 0, seen[3] = {0, 0, 0}, us;
	int err = 0, wrong = 0;
	while ((us = us_since(begin)) < FRAME_US && written < 2 && !(err = wuji_cam_go_on())) {
		uint32_t now[3];
		receiver_poll(now);
		for (unsigned i = 0; i < 3; i++) {
			seen[i] |= now[i];
		}
		starts += (now[1] & RDI_SOF) != 0;
		ends += (now[1] & RDI_EOF) != 0;
		written += (now[2] & RDI0_WRITTEN) != 0;
		if (written < 2) {
			IODelay(100);
		}
	}
	if (written < 2) {
		receiver_tell();
	}
	/* Before the reset, which may clear them, and may cut a third frame off where it is. */
	const uint32_t packets = rd(Csid, CSID_RX_PACKETS), ecc = rd(Csid, CSID_RX_PACKETS + 4), crc = rd(Csid, CSID_RX_PACKETS + 8);
	const uint32_t bad[3] = {rd(Tfe, TFE_VIOLATION), rd(Tfe, TFE_VIOLATION + 4), rd(Tfe, TFE_VIOLATION + 0xc)};
	if (isp.rear) {
		wrong = headers_look(s, seen[0]);
	}
	/* At once: the next frame starts 0.7 ms after this one, and there is no third address. */
	const int stop = receiver_stop();
	const uint32_t fsr = rd(Smmu, isp.cb + 0x58);
	WUJI_LOG("wuji cam: FRAMES WRITTEN %u in %u.%03u ms: %u starts, %u ends; receiver %#x, errors %#x, path %#x, packets %u, ECC %u, CRC %u\n",
	    written, us / 1000, us % 1000, starts, ends, seen[0], seen[0] & RX_BAD, seen[1], packets, ecc, crc);
	WUJI_LOG("wuji cam: SMMU status %#x address %#llx %#x; write master violation %#x overflow %#x size %#x\n", fsr,
	    (unsigned long long)rd64(Smmu, isp.cb + 0x60), rd(Smmu, isp.cb + 0x68), bad[0], bad[1], bad[2]);
	if (err || stop) {
		return err ? err : stop;
	}
	if (fsr & FSR_FAULT) {
		return EFAULT;
	}
	if (written < 2) {
		return ETIMEDOUT;
	}
	flush(1, 0, isp.bytes);                 /* what the CPU may have read ahead of the camera's writes */
	isp.frame = true;
	if (isp.rear) {
		flush(0, 0, isp.bytes);
		const uint32_t step = lines_measure(s, 0);
		if (lines_measure(s, 1) != step || !step || ecc || crc || bad[0] || bad[1] || bad[2]) {
			wrong = EIO;
		}
	}
	return seen[0] & RX_BAD ? EIO : wrong;  /* the picture is kept all the same: it shows what kind of error */
}

/* ---- the stream's part (WujiCameraStream.c), on its thread ---- */
#define MARK 0xa5u       /* neither black, nor white, nor what 48 pixels in a row can be */

/* Marks the end of a buffer, so that a finished picture shows. */
void
wuji_cam_ring_mark(unsigned b)
{
	const uint32_t at = isp.bytes - WUJI_CAM_MARK;
	memset((void *)(isp.buf[b] + at), MARK, WUJI_CAM_MARK);
	flush(b, at, WUJI_CAM_MARK);
}

bool
wuji_cam_ring_written(unsigned b)
{
	const uint32_t at = isp.bytes - WUJI_CAM_MARK;
	const volatile uint8_t *p = (const volatile uint8_t *)(isp.buf[b] + at);
	flush(b, at, WUJI_CAM_MARK);
	for (unsigned i = 0; i < WUJI_CAM_MARK; i++) {
		if (p[i] != MARK) {
			return true;
		}
	}
	return false;
}

/* What the CPU may have read ahead of the camera's writes goes, for every mapping. */
void
wuji_cam_ring_fresh(unsigned b)
{
	flush(b, 0, isp.bytes);
}

void
wuji_cam_ring_queue(unsigned b)
{
	queue_address(b);
}

/* What the write master itself says of its queue: 0 is empty. */
uint32_t
wuji_cam_ring_left(void)
{
	return rd(Tfe, WM_STATUS + 8);
}

void
wuji_cam_ring_poll(struct wuji_cam_look *look)
{
	uint32_t now[3];
	receiver_poll(now);
	*look = (struct wuji_cam_look){(now[1] & RDI_SOF) != 0, (now[2] & RDI0_WRITTEN) != 0, now[0] & RX_BAD};
}

/* The SMMU's fault status: where a write went that we did not allow. */
bool
wuji_cam_ring_fault(void)
{
	return rd(Smmu, isp.cb + 0x58) & FSR_FAULT;
}

void
wuji_cam_ring_tell(void)
{
	WUJI_LOG("wuji cam: write master: last address %#x, last frame's %#x, queue %#x, now %#x; violation %#x overflow %#x size %#x; "
	    "SMMU %#x at %#llx\n", rd(Tfe, WM_STATUS), rd(Tfe, WM_STATUS + 4), rd(Tfe, WM_STATUS + 8), rd(Tfe, WM_STATUS + 12),
	    rd(Tfe, TFE_VIOLATION), rd(Tfe, TFE_VIOLATION + 4), rd(Tfe, TFE_VIOLATION + 0xc), rd(Smmu, isp.cb + 0x58),
	    (unsigned long long)rd64(Smmu, isp.cb + 0x60));
	receiver_tell();
}

/* Exposure in lines and gain in 1024ths, held to the sensor's limits, and what the registers can say of it. */
#define GAIN_MAX  (16u * 1024)
#define LINES_MAX (2500u - 4)                /* of a frame's 2500; more would slow the sensor down */
_Static_assert(WUJI_CAM_LINES_MAX == LINES_MAX && WUJI_CAM_GAIN_MAX == GAIN_MAX, "WujiCameraIsp.h");

static unsigned
gain_step(uint32_t gain)
{
	unsigned step = 0;
	while (step < 4 && gain >= 2048u << step) {
		step++;
	}
	return step;
}

void
wuji_cam_exposure_clamp(uint32_t *lines, uint32_t *gain)
{
	*lines = MIN(MAX(*lines, WUJI_CAM_LINES_MIN), LINES_MAX);
	*gain = MIN(MAX(*gain, WUJI_CAM_GAIN_MIN), GAIN_MAX);
	*gain &= ~((8u << gain_step(*gain)) - 1);       /* 1/128 of 1x, 2x, 4x ... */
}

/* The only sensor registers written while it streams, of clamped values; in the time of one frame, they count together. */
int
wuji_cam_exposure_write(uint32_t lines, uint32_t gain)
{
	static const uint8_t coarse[5] ISP_CONST = {0x00, 0x08, 0x09, 0x0b, 0x0f};     /* 1x to 16x */
	const uint32_t half = lines * 2;                /* in half lines */
	const unsigned step = gain_step(gain);
	const struct {
		uint16_t reg;
		uint8_t v;
	} set[5] = {
		{0x3e00, (uint8_t)(half >> 12)}, {0x3e01, (uint8_t)(half >> 4)}, {0x3e02, (uint8_t)(half << 4)},
		{0x3e08, coarse[step]}, {0x3e07, (uint8_t)(gain >> (3 + step))},     /* 0x80 is 1.0 */
	};
	int err = 0;
	for (unsigned i = 0; !err && i < 5; i++) {
		err = wuji_cam_sensor_write(set[i].reg, set[i].v);
	}
	return err;
}

/* ---- what WujiCamera.c calls ---- */
/* The stream's way up; the memory is held from here until nothing can write there any more. */
int
wuji_cam_isp_ring_up(void *memory)
{
	wuji_cam_frame_drop();
	wuji_cam_memory_get(memory);
	isp.ring = memory;
	return wuji_cam_isp_up(false, WUJI_CAM_RING);
}

/* Something switched on more often than off, or the other way round: its place in power[] and votes[], or -1. */
int
wuji_cam_isp_uneven(void)
{
	for (unsigned i = 0; i < POWER_STEPS + VOTES; i++) {
		if (tally[i].on != tally[i].off) {
			return (int)i;
		}
	}
	return -1;
}

int
wuji_cam_isp_up(bool rear_one, int value)
{
	const struct shape *s = rear_one ? &rear : value >= 13 ? &full : &bars;
	isp.rear = rear_one;
	if (value >= 12 && value != WUJI_CAM_RING) {
		wuji_cam_frame_drop();
	}
	TRY(power_up());
	if (value == 10) {
		return 0;
	}
	if (rear_one && value > 11) {
		TRY(l3i_on());
	}
	TRY(versions(value == 11));
	if (value == 11) {
		return 0;
	}
	TRY(memory_up(s->stride * s->height));
	if (value == WUJI_CAM_RING) {
		wuji_cam_ring_mark(0);                          /* the two receiver_start() queues */
		wuji_cam_ring_mark(1);
	}
	for (unsigned b = 0; b < 2 && rear_one; b++) {
		memset((void *)isp.buf[b], mark_of(b), isp.bytes);      /* smmu_up() gets it out of the caches */
	}
	TRY(smmu_up());
	if (value == 12 && !rear_one) {
		TRY(receiver_start(s, 1u << 27 | 3u << 28));    /* the third of the CSID's test generators */
		TRY(tpg_start());
	} else {
		TRY(wuji_cam_sensor_up());
		TRY(rear_one ? rear_set(value == 12) : sensor_set());
		if (value == WUJI_CAM_RING) {
			TRY(wuji_cam_exposure_write(LINES_MAX, 1024));   /* the table's, and the gain it leaves to the reset */
		}
		TRY(receiver_start(s, (rear_one ? 4u : 3u) << 20));     /* PHY 3 or 2, counted from 1 */
		TRY(supplied());
		TRY(phy_start());
		isp.armed |= ArmSensor;
		if (rear_one) {
			TRY(wuji_cam_sensor_write16(0x6028, 0x4000));   /* the register page, as Android */
			TRY(wuji_cam_sensor_write16(SENSOR_STREAM, 0x0100));
		} else {
			TRY(wuji_cam_sensor_write(SENSOR_STREAM, 1));
		}
	}
	return value == WUJI_CAM_RING ? 0 : capture(s);
}

/* The sensor's power goes next, whatever it answers. */
static int
sensor_stop(void)
{
	int err = EIO, first = 0;
	for (unsigned t = 0; err && t < 3; t++) {
		err = wuji_cam_sensor_write(SENSOR_STREAM, 0);
		first = first ? first : err;
	}
	if (err) {
		WUJI_LOG("wuji cam: THE SENSOR DOES NOT TAKE ITS STOP: %d\n", err);
	}
	return first;
}

int
wuji_cam_isp_stop(void)
{
	int err = isp.armed & ArmReceiver ? receiver_stop() : 0, stop = 0;
	const unsigned b = isp.rear ? Phy3 : Phy;
	unsigned left = isp.armed & ArmReceiver;
	if (isp.armed & ArmTpg) {
		tpg_reset();
	}
	if (isp.armed & ArmSensor && isp.rear) {
		stop = sensor_stop();                           /* before the PHY, as Android has it for this one */
		err = err ? err : stop;
	}
	if (isp.armed & ArmPhy) {
		bool on = true;
		const int e = isp.rear ? wuji_cam_isp_supplies(&on) : 0;
		if (!e && on) {
			wr(b, PHY_LANES, 0);
			wr(b, PHY_POWER, 0);
			wr(b, PHY_RESET, 1);
			IODelay(30);
		} else {
			WUJI_LOG("wuji cam: CSIPHY3 not stopped: %s\n", e ? "nobody knows if it has power" : "it has no power any more");
			err = err ? err : ENXIO;
			left |= e ? ArmPhy : 0;                 /* without power there is nothing left of what it was told */
		}
	}
	if (isp.armed & ArmSensor && !isp.rear) {
		stop = sensor_stop();
	}
	isp.armed = left;
	return err ? err : stop;
}

int
wuji_cam_isp_down(void)
{
	if (isp.armed) {
		return 0;                                       /* wuji_cam_isp_stop() has reported it */
	}
	const int err = smmu_down();
	memory_down();
	int off = power_down();
	off = off ? off : l3i_off();                            /* what stands on it is off by then */
	return err ? err : off;
}

bool
wuji_cam_isp_back(void)
{
	return !isp.armed && !isp.cb && !isp.steps && !isp.votes && !isp.l3i;
}

static int
frame_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	uint64_t at = 0;
	if (!kauth_cred_issuser(kauth_cred_get())) {
		return EPERM;                                   /* XNU gates only writes by itself */
	}
	if (req->newptr && (req->newlen != sizeof(at) || SYSCTL_IN(req, &at, sizeof(at)))) {
		return EINVAL;
	}
	if (!lck_mtx_try_lock(&cam_lock)) {
		return EBUSY;
	}
	int err = !isp.frame ? ENOENT : at > isp.bytes ? EINVAL : 0;
	if (!err) {
		const size_t left = isp.bytes - (size_t)at;
		err = SYSCTL_OUT(req, (void *)(isp.buf[1] + (vm_offset_t)at), req->oldptr ? MIN(left, req->oldlen) : left);
	}
	lck_mtx_unlock(&cam_lock);
	return err;
}

SYSCTL_DECL(_kern);
static struct sysctl_oid frame_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = kOidName,
	.oid_handler = frame_sysctl,
	.oid_fmt = kOidFmt,
	.oid_descr = kOidText,
	.oid_version = SYSCTL_OID_VERSION,
};

void
wuji_cam_isp_init(void)
{
	sysctl_register_oid(&frame_oid);
}
