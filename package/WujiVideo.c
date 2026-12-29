/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji's video core (Iris 4, two pipes): its firmware started and stopped, and what a decoder needs of the platform. No service.
 *
 * kern.wuji_video, write-only, root only. Until it is written nothing here runs (no power, no vote, no file, no thread), except that on
 * macOS wuji_video_init() once clears boot-left-on GCC video AXI0/AXI1 clocks (0x32018, 0x3202c) when video domains and PLLs are verified off.
 *   =1  power, the signed firmware (TrustZone's PAS service, id 9), its queues, SYS_INIT, and the version it answers, in the log
 *   =2  the firmware stopped, the core's power off
 *   =31, 32, 33  with the firmware on: a test clip decoded and every picture compared (WujiVideoDecode.c), =3 all of them, up to the
 *       first that fails. ENOTSUP without the decoder, which is GPL-2.0-only (WujiVideoComponent.h)
 * kern.vt_paravirt, write-only, root only, with the decoder only: =1, with the firmware on, publishes the service through
 * which programs started from then on decode with this core (WujiVtParavirt.cpp). While one does, kern.wuji_video says EBUSY.
 * All run in the caller's thread and return its errno. Steps and the way back: docs/2026-12-23-video-step1.md and -step2.md of the
 * port's workspace.
 *
 * A step that fails is taken back with those before it, last first. Two things end that: once the firmware has been let go and does not
 * answer, and once a handshake or a call on the way down fails. Then nothing more is touched - no power off, no clock, no memory: a core
 * that still has a transfer open on the bus takes the whole system with it - and kern.wuji_video refuses until the reboot.
 *
 * Polling only: SPI 174 is not registered and the core's interrupt mask stays as it is. The two answers of this step come within a
 * second, armcpu_spi_attach has no way back, and an interrupt nobody serves would be one more way to stop the machine.
 *
 * The votes: mmcx.lvl, mxc.lvl and MM1 are the application processor's one vote each, the last writer's wins, and there is no known way
 * to read what the boot loader left there for the display. So they are voted to the top of their range, which lowers nobody, and stay.
 * SH0 and MC0, the way to memory, are voted only while several sessions may need more than half of what the boot
 * loader left them (12 GB/s), and the vote is taken back (wuji_video_load): the arbiter then restores the boot loader's.
 *
 * The PAS code is WujiAudioPas.c's, the SMMU context WujiSns.c's (four streams here), the tables WujiVideoCore.h's.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <arm/caches_internal.h>
#include "ArmSmmu4KProgram.h"
#include "Sm8850Platform/Sm8850GeniUart.h"      /* sm8850_gcc_update32, sm8850_apps_smmu_lock */
#include "Sm8850Platform/Sm8850Rpmh.h"
#include "QcomScm.h"
#include "WujiAudio.h"
#include "WujiLog.h"
#include "WujiSleep.h"
#include "WujiSnsCore.h"                        /* wsn_smmu_check_tables */
#include "WujiVideoCore.h"
#include "WujiVideoComponent.h"

extern ppnum_t pmap_find_phys(pmap_t, addr64_t);
extern void pmap_set_cache_attributes(ppnum_t, unsigned int);
extern boolean_t pmap_valid_address(uint64_t addr);
extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern unsigned int vm_page_free_count, vm_page_inactive_count;
extern char osversion[];
extern kern_return_t thread_terminate(thread_t);
void wuji_video_init(void);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#define DECODER wuji_video_there()      /* a component, which may be missing */
#else
#define DECODER WUJI_VIDEO
#endif

#define VI_STR(id, text) static const char id[] VID_CONST = text
VI_STR(kDir, "qcom/video");
VI_STR(kName, "vpu40_2v");
VI_STR(kFile, "vpu40_2v.mbn");
VI_STR(kMxc, "mxc.lvl");
VI_STR(kMmcx, "mmcx.lvl");
VI_STR(kMm1, "MM1");
VI_STR(kOidName, "wuji_video");
VI_STR(kOidFmt, "I");
VI_STR(kEmpty, "");
#if WUJI_VIDEO
VI_STR(kSh0, "SH0");
VI_STR(kMc0, "MC0");
VI_STR(kClocks, "the clocks for the sessions there are");
VI_STR(kVtOidName, "vt_paravirt");
VI_STR(kSystem, "26C5035r");             /* whose VideoToolbox and IOSurface the channel was read from */
#endif
/* enum vid_name */
static const char kNames[VidNames][44] VID_CONST = {
	"the bus and crystal clocks (GCC)", "the first access to the video clocks", "PLL 0", "GDSC mvs0c", "AXI1, mvs0c clocks", "PLL 1 and 2",
	"PLL 3 (APV)", "GDSC mvs0, vpp0, vpp1", "AXI0, mvs0, mvs0b, vpp clocks", "GDSC and clock mvs0a (APV)", "THE FIRMWARE'S START",
	"the domains to hardware control", "the domains back to software control", "the APV bus idle", "mvs0a off", "the core's bus idle",
	"the core off", "the controller's bus idle", "the controller off", "the resets, the PLLs off",
};

#define VI_PAS          9u              /* Linux IRIS_PAS_ID */
#define VI_GCC_PA       0x130000ull     /* the page of GCC with the four video branches */
#define VI_GCC_BYTES    0x4000u
#define VI_SMMU_PA      0x15000000ull
#define VI_SMMU_BYTES   0x100000u
#define VI_TABLE_PAGES  4u              /* 4 KiB each: levels 1 and 2, two of level 3 */
#define VI_TABLE_BYTES  16384u
#define VI_BOOT_MS      1000u
#define VI_ANSWER_MS    2000u

uint32_t wuji_video_lines, wuji_video_runs;

enum step { StFile, StMemory, StPas, StVotes, StController, StCore, StSmmu, StLoad, StStart, StProtect, StRun, Steps };

LCK_GRP_DECLARE(vi_grp, "wuji_video");
LCK_MTX_DECLARE(vi_lock, &vi_grp);

/* manual and users, under the lock, say who has the core (WujiVideo.h). The rest is the user's to write: kern.wuji_video's one thread, or
 * the channel's with the lock held. */
static struct {
	bool manual;                    /* kern.wuji_video has it, alone */
	uint32_t users;                 /* so many sessions have it */
	bool stuck, on;
	bool ready;                     /* on and not stuck, for those who have neither the core nor the lock */
	bool clocks;                    /* the clock controller's registers may be touched */
	bool ran;                       /* the firmware was let go: the way down needs the handshakes */
	bool authentic;                 /* TrustZone runs it: PAS shutdown on the way down */
	unsigned units;
	vm_offset_t io, gcc, smmu, dma, tables;         /* mapped or allocated once, for good */
	uint64_t dma_pa, tables_pa;
	uint32_t context, asid, slot[VID_STREAMS], old[VID_STREAMS];    /* context 0: no streams of ours in the SMMU */
	uint32_t smr[128], s2cr[128];
	uint32_t message[VID_MESSAGE_WORDS];
#if WUJI_VIDEO
	bool faulted;
	uint32_t sessions;              /* so many had an identity */
	unsigned reach;                 /* bits of a physical address the SMMU can put out */
	vm_offset_t window;             /* VI_WINDOW_LEAVES of leaves, then the tables above them */
	uint64_t leaf;                  /* a leaf's attributes */
	struct vid_span span[VID_BUFFERS];
	struct wuji_video_buffer buffer[VID_BUFFERS];
	struct {
		bool used;
		struct wuji_video_need need;    /* what it was promised and has not yet got */
		uint32_t macroblocks;           /* of a picture: wuji_video_admit() */
	} share[WUJI_VIDEO_SESSIONS + 1];       /* the last: the self test's */
	bool sealed;                    /* the firmware kept a session's memory: nobody comes in any more, the last one out loses the core */
	uint64_t taking;                /* bytes for which wuji_video_allocate() is waiting without the lock */
	/* What wuji_video_load() knows, not what it asked for. held, sure: bits, 1 SH0, 2 MC0 */
	bool fast;                      /* both root clocks were seen at 480 MHz, else at 240 */
	bool slow_only;                 /* they did not go up once: 240 MHz until the reboot */
	uint8_t held;                   /* a vote is there, or may be: to be taken back */
	uint8_t sure;                   /* it is */
	uint8_t turn;                   /* the vote that was to go down last */
#endif
} vi;
#if WUJI_VIDEO
#define VI_WINDOW_LEAVES (VID_WINDOW_BYTES / 4096u * 8u)
#define VI_WINDOW_TABLES (VID_WINDOW_BYTES >> 21)       /* pages of leaves: entries of level 2 */
#define VI_SPARE         (2ull << 30)   /* what several sessions leave the system */
#define VI_TRAFFIC       6000000000ull  /* bytes a second: half of what the boot loader voted for SH0 and MC0 */
/* What the decoder needs, after Linux's iris_vpu3x_vpu4x_calculate_frequency: 200 cycles a macroblock, shared by two pipes, and 5, 5.9 and
 * 5 % on top. 4K at 60 a second is 229 MHz of that, and 240 is Linux's operating point for it. */
#define VI_CYCLES(macroblocks) ((uint64_t)(macroblocks) * 11675 / 100)
#define VI_SLOW_HZ       240000000ull
#define VI_FAST_HZ       480000000ull
/* At 240 MHz several sessions of 10 bits (10 bytes a pixel: WujiVideoMedia.c) stay below VI_TRAFFIC: no votes without the faster clock. */
_Static_assert(VI_SLOW_HZ * 100 / 11675 * 256 * 10 <= VI_TRAFFIC, "votes are needed at 240 MHz");
#endif

/* ---- registers ---- */
/* Gunyah emulates the SMMU's global registers and cannot decode a store of the zero register: "r" is always a general one. */
#ifndef WUJI_VIDEO_HOST_TEST
static void barrier(void) {__asm__ volatile("dsb sy" ::: "memory");}
static void store32(vm_offset_t at, uint32_t v) {__asm__ volatile("str %w0, [%1]" : : "r"(v), "r"(at) : "memory");}
static void store64(vm_offset_t at, uint64_t v) {__asm__ volatile("str %0, [%1]" : : "r"(v), "r"(at) : "memory");}
static uint32_t load32(vm_offset_t at) {const uint32_t v = *(volatile uint32_t *)at; __asm__ volatile("dsb ld" ::: "memory"); return v;}
#endif

static void
write32(vm_offset_t at, uint32_t v)
{
	barrier();
	store32(at, v);
	barrier();
}

/* The low power handshake as Linux and the hardware's documentation have it: asked again, up to 1000 times, while the NoC refuses. */
static bool
low_power(uint32_t reg, uint32_t *status)
{
	for (unsigned n = 0; n < 1000; n++) {
		write32(vi.io + reg, 1);
		delay(20);
		*status = load32(vi.io + reg + 4);
		if (!(*status & 6) || *status & 1) {
			break;
		}
		write32(vi.io + reg, 0);
		delay(20);
	}
	for (unsigned us = 0; !(*status & 1) && us < 2000; us += 20) {
		delay(20);
		*status = load32(vi.io + reg + 4);
	}
	if (!(*status & 1)) {
		return false;
	}
	write32(vi.io + reg, 0);        /* left set, the firmware's next start fails */
	return true;
}

static int
sequence(const struct vid_op *op, unsigned count, const char *name)
{
	for (unsigned i = 0; i < count; i++, op++) {
		if ((op->unit & vi.units) != op->unit) {
			continue;
		}
		const vm_offset_t at = op->op == VidGcc ? vi.gcc + (op->reg + 0x100000u - (uint32_t)VI_GCC_PA) : vi.io + op->reg;
		uint32_t v = 0;
		bool good = true;
		switch (op->op) {
		case VidNext:
			name = kNames[op->val];
			NEXT("%s", name);
			break;
		case VidDelay:
			delay(op->us);
			break;
		case VidWrite:
			write32(at, op->val);
			break;
		case VidModify:
			write32(at, (load32(at) & ~op->mask) | op->val);
			break;
		case VidGcc:
			good = sm8850_gcc_update32((volatile uint32_t *)at, op->mask, op->val);
			v = load32(at);
			break;
		case VidLpi:
			good = low_power(op->reg, &v);
			break;
		default:
			for (unsigned us = 0;; us += 10) {
				v = load32(at);
				good = op->op == VidWaitAny ? (v & op->mask) != 0 : (v & op->mask) == op->val;
				if (good || us >= op->us) {
					break;
				}
				delay(10);
			}
			if (!good && op->op == VidExpect) {
				VLOG("%#x reads %#x, expected %#x of %#x: going on", op->reg, v, op->val, op->mask);
				good = true;
			}
		}
		if (!good) {
			VLOG("FAILED at %s: %#x reads %#x, wanted %#x of %#x", name, op->reg, v, op->val, op->mask);
			return EIO;
		}
	}
	return 0;
}
#define SEQUENCE(t) sequence(t, VID_COUNT(t), kEmpty)

/* ---- memory ---- */
static vm_offset_t
contiguous(uint32_t bytes, uint64_t *pa)
{
	vm_offset_t va = 0;
	if (kmem_alloc_contig(kernel_map, &va, bytes, PAGE_MASK, 0, 0, KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return 0;
	}
	*pa = ptoa_64(pmap_find_phys(kernel_pmap, va));
	return va;
}

static bool
window(vm_offset_t *va, uint64_t pa, uint32_t bytes)
{
	if (!*va) {
		*va = ml_io_map((vm_offset_t)pa, bytes);
	}
	return *va != 0;
}

static int
memory(void)
{
	for (uint64_t at = VID_FW_PA; at < VID_FW_PA + VID_FW_SIZE; at += PAGE_SIZE) {
		if (pmap_valid_address(at)) {
			VLOG("%#llx is XNU's memory: refused", at);
			return EPERM;
		}
	}
	if (!window(&vi.io, VID_PA, VID_BYTES) || !window(&vi.gcc, VI_GCC_PA, VI_GCC_BYTES) || !window(&vi.smmu, VI_SMMU_PA, VI_SMMU_BYTES)) {
		return ENOMEM;
	}
	if (!vi.tables && !(vi.tables = contiguous(VI_TABLE_BYTES, &vi.tables_pa))) {
		return ENOMEM;
	}
	if (!vi.dma) {
		const vm_offset_t va = contiguous(VID_UC_BYTES, &vi.dma_pa);
		if (!va) {
			VLOG("no %u contiguous bytes for the queues", VID_UC_BYTES);
			return ENOMEM;
		}
		for (uint32_t at = 0; at < VID_UC_BYTES; at += PAGE_SIZE) {
			pmap_set_cache_attributes((ppnum_t)atop_64(vi.dma_pa + at), VM_WIMG_WCOMB);
		}
		flush_dcache64((addr64_t)vi.dma_pa, VID_UC_BYTES, TRUE);
		barrier();
		vi.dma = va;
	}
#if WUJI_VIDEO
	if (!vi.window && kmem_alloc(kernel_map, &vi.window, VI_WINDOW_LEAVES + 8192, KMA_DATA | KMA_ZERO | KMA_PERMANENT,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		vi.window = 0;
		return ENOMEM;
	}
#endif
	return 0;
}

#if WUJI_VIDEO
static uint64_t physical(vm_offset_t va) {return ptoa_64(pmap_find_phys(kernel_pmap, va & ~PAGE_MASK)) | (va & PAGE_MASK);}

/* The window's tables below the root that was just built, before the bank goes on: all leaves empty. */
static bool
window_tables(unsigned bits)
{
	const vm_offset_t second = vi.window + VI_WINDOW_LEAVES;        /* entries 1 and 2 of the root: two pages, which need not lie together */
	uint64_t *root = (uint64_t *)vi.tables;
	/* A leaf of the queues' region gives the attributes: not cached, read and write, no execution. */
	const uint64_t l2 = root[VID_IOVA >> 30] & VID_LEAF_ADDRESS;
	const uint64_t l3 = root[(l2 - vi.tables_pa) / 8 + (VID_IOVA >> 21 & 511)] & VID_LEAF_ADDRESS;
	vi.leaf = root[(l3 - vi.tables_pa) / 8 + (VID_IOVA >> 12 & 511)] & ~VID_LEAF_ADDRESS;
	vi.reach = bits;
	memset((void *)vi.window, 0, VI_WINDOW_LEAVES);
	for (unsigned i = 0; i < VI_WINDOW_TABLES; i++) {
		const uint64_t pa = physical(vi.window + 4096 * i);
		if ((pa + 4095) >> bits) {
			return false;
		}
		/* the last gigabyte's table is there: the queues stand in it, behind the window's end */
		*(i < 1024 ? (uint64_t *)second + i : &root[(l2 - vi.tables_pa) / 8 + i - 1024]) = pa | 3;
	}
	if ((physical(second) + 4095) >> bits || (physical(second + 4096) + 4095) >> bits) {
		return false;
	}
	FlushPoC_DcacheRegion(vi.window, VI_WINDOW_LEAVES + 8192);
	root[VID_WINDOW >> 30] = physical(second) | 3;
	root[(VID_WINDOW >> 30) + 1] = physical(second + 4096) | 3;
	return true;
}
#endif

/* ---- the SMMU (WujiSns.c smmuLocked, smmuTakeBack) ---- */
static uint32_t smmu_read(uint32_t at) {return load32(vi.smmu + at);}
static void smmu_write(uint32_t at, uint32_t v) {write32(vi.smmu + at, v);}
static int io_read32(__unused void *c, size_t at, uint32_t *v) {if (at > VI_SMMU_BYTES - 4) return EIO; *v = smmu_read((uint32_t)at); return 0;}
static int io_write32(__unused void *c, size_t at, uint32_t v) {if (at > VI_SMMU_BYTES - 4) return EIO; smmu_write((uint32_t)at, v); return 0;}
static int io_read64(__unused void *c, size_t at, uint64_t *v) {if (at > VI_SMMU_BYTES - 8) return EIO; *v = *(volatile uint64_t *)(vi.smmu + at); return 0;}
static int
io_write64(__unused void *c, size_t at, uint64_t v)
{
	if (at > VI_SMMU_BYTES - 8) {
		return EIO;
	}
	barrier();
	store64(vi.smmu + at, v);
	barrier();
	return 0;
}
static int io_barrier(__unused void *c) {barrier(); return 0;}
static const ArmSmmu4KIo kIo VID_CONST = {0, VI_SMMU_BYTES, io_read32, io_read64, io_write32, io_write64, io_barrier};

/* Our streams to "fault", their slots free, the bank off: each only after the one before has read back right. 0, or what did not. */
static uint32_t
smmu_take_back(uint32_t cb)
{
	ArmSmmu4KProgramResult result = {0};
	uint32_t left = 0;
	for (unsigned s = 0; s < VID_STREAMS; s++) {
		const uint32_t s2cr = 0xc00 + 4 * vi.slot[s], smr = 0x800 + 4 * vi.slot[s];
		smmu_write(s2cr, 2u << 16);
		if ((smmu_read(s2cr) >> 16 & 3) != 2) {
			left |= 1u << s;
			continue;
		}
		smmu_write(smr, 0);
		if (smmu_read(smr)) {
			left |= 16u << s;
			continue;
		}
		smmu_write(s2cr, vi.old[s]);
	}
	if (!cb) {
		return left;
	}
	if (left & 15) {
		return left | 256;      /* a stream may still reach the bank: off, its addresses would be physical ones */
	}
	smmu_write(cb, 0);
	if (smmu_read(cb)) {
		return left | 512;
	}
	return ArmSmmu4KSyncContextTlb(&kIo, cb, vi.asid, 0, 1000, &result) == ArmSmmu4KSuccess ? left : left | 1024;
}

static int
smmu_locked(void)
{
	const uint32_t scr0 = smmu_read(0), id0 = smmu_read(0x20), id1 = smmu_read(0x24), id2 = smmu_read(0x28);
	const uint32_t slots = id0 & 255, banks = id1 & 255, s2banks = id1 >> 16 & 255, page = id1 >> 31 ? 0x10000 : 0x1000;
	const uint32_t first = page << ((id1 >> 28 & 7) + 1);
	if (!(id0 >> 27 & 1) || id0 >> 8 & 1 || !slots || slots > 128 || banks > 128 || banks < 4 ||
	    (uint64_t)first + (uint64_t)banks * page > VI_SMMU_BYTES) {
		VLOG("smmu: idr0 %#x idr1 %#x are not what this code knows", id0, id1);
		return ENOTSUP;
	}
	/* on, global faults reported, unmatched streams fault */
	if ((scr0 & 0x407) != 0x406) {
		VLOG("smmu: scr0 %#x: not on, or strangers bypass it: nothing written", scr0);
		return ENOTSUP;
	}
	for (uint32_t i = 0; i < slots; i++) {
		vi.smr[i] = smmu_read(0x800 + 4 * i);
		vi.s2cr[i] = smmu_read(0xc00 + 4 * i);
	}
	uint64_t used[4], asids[4] = {1, 0, 0, 0};       /* ASID 0 is never ours */
	const int plan = vid_smmu_plan(vi.smr, vi.s2cr, slots, vi.slot, used);
	if (plan) {
		VLOG("smmu: plan %d (-1 a stream is taken, -2 no free slots) of %u slots", plan, slots);
		return EBUSY;
	}
	for (uint32_t b = s2banks; b < banks; b++) {
		uint64_t ttbr = 0;
		if (!(used[b / 64] >> b % 64 & 1) || !(smmu_read(first + b * page) & 1)) {
			continue;
		}
		(void)io_read64(0, first + b * page + 0x20, &ttbr);
		if (ttbr >> 48 < 256) {
			asids[(ttbr >> 48) / 64] |= 1ull << (ttbr >> 48) % 64;
		}
	}
	/* From 78 down, as the sensors: 79 is Wi-Fi's whichever of us comes first. */
	uint32_t bank = 0, asid = 1;
	for (uint32_t b = banks > 81 ? 78 : banks - 3, n = 0; b >= 16 && b >= s2banks && b < banks && n < 8; b--, n++) {
		if (!(used[b / 64] >> b % 64 & 1) && !(smmu_read(first + b * page) & 1)) {
			bank = b;
			break;
		}
	}
	while (asid < 256 && asids[asid / 64] >> asid % 64 & 1) {
		asid++;
	}
	if (!bank || asid == 256) {
		VLOG("smmu: no free bank (%u) or ASID (%u)", bank, asid);
		return EBUSY;
	}

	static const uint8_t widths[6] VID_CONST = {32, 36, 40, 42, 44, 48};
	const uint32_t encoding = id2 >> 4 & 15;
	const unsigned bits = encoding < 6 ? widths[encoding] : 0;
	if (!bits || (vi.dma_pa + VID_UC_BYTES) >> bits || (vi.tables_pa + VI_TABLE_BYTES) >> bits) {
		VLOG("smmu: memory at %#llx or %#llx out of its reach", vi.dma_pa, vi.tables_pa);
		return ENOTSUP;
	}
	/* The queues' region alone. The firmware's own memory is no business of this context: TrustZone set that up. */
	const ArmSmmu4KConfig config = {32, bits, vi.tables_pa, VID_DMA_PAGES};
	const ArmSmmu4KRange range = {VID_IOVA, vi.dma_pa, VID_UC_BYTES, ArmSmmu4KRead | ArmSmmu4KWrite, 0, 2};
	ArmSmmu4KResult built;
	const ArmSmmu4KStatus status = ArmSmmu4KBuild(&config, &range, 1, (uint64_t *)vi.tables, VI_TABLE_PAGES, &built);
	if (status != ArmSmmu4KSuccess || built.start_level != 1 ||
	    wsn_smmu_check_tables((const uint64_t *)vi.tables, vi.tables_pa, VI_TABLE_PAGES, VID_IOVA, vi.dma_pa, VID_UC_BYTES)) {
		VLOG("smmu: page tables: status %d: not what was asked for", status);
		return EIO;
	}
#if WUJI_VIDEO
	if (!window_tables(bits)) {
		VLOG("smmu: the window's tables are out of its reach");
		return ENOTSUP;
	}
#endif
	clean_dcache64((addr64_t)vi.tables_pa, VI_TABLE_BYTES, TRUE);

	/* From here on hardware is written. */
	const uint32_t cb = first + bank * page;
	const ArmSmmu4KContextConfig context = {&config, 0, &built, 0, id0, id2, asid, 0, 0, 0, 0};
	ArmSmmu4KProgramResult result = {0};
	uint32_t bad = 0;
	bool touched = false;
	vi.asid = asid;
	for (unsigned s = 0; s < VID_STREAMS; s++) {
		vi.old[s] = vi.s2cr[vi.slot[s]];
	}
	for (unsigned s = 0; s < VID_STREAMS; s++) {
		smmu_write(0xc00 + 4 * vi.slot[s], 2u << 16);
		if ((smmu_read(0xc00 + 4 * vi.slot[s]) >> 16 & 3) != 2 || smmu_read(0x800 + 4 * vi.slot[s]) >> 31) {
			bad |= 1;
		}
	}
	if (!bad) {
		smmu_write(cb + 4, VID_ACTLR);
		if (smmu_read(cb + 4) != VID_ACTLR) {
			bad |= 2;
		}
	}
	if (!bad) {
		touched = true;
		if (ArmSmmu4KProgramDisabledContext(&kIo, bank, &context, 1000, &result) != ArmSmmu4KSuccess) {
			bad |= 4;
		}
	}
	if (!bad) {
		const uint32_t control = smmu_read(cb) & ~(1u << 6);    /* no interrupt handler: the FSR is read */
		smmu_write(cb, control);
		if (smmu_read(cb) != control) {
			bad |= 8;
		}
	}
	for (unsigned s = 0; !bad && s < VID_STREAMS; s++) {
		const uint32_t smr = 1u << 31 | vid_streams[s];
		smmu_write(0xc00 + 4 * vi.slot[s], bank);
		if ((smmu_read(0xc00 + 4 * vi.slot[s]) & 0x300ff) != bank) {
			bad |= 16;
			break;
		}
		smmu_write(0x800 + 4 * vi.slot[s], smr);
		if (smmu_read(0x800 + 4 * vi.slot[s]) != smr) {
			bad |= 32;
		}
	}
	VLOG("smmu: bank %u asid %u slots %u %u %u %u: sctlr %#x fsr %#x checks %#x", bank, asid, vi.slot[0], vi.slot[1], vi.slot[2],
	    vi.slot[3], smmu_read(cb), smmu_read(cb + 0x58), bad);
	if (!bad) {
		vi.context = cb;
		return 0;
	}
	const uint32_t left = smmu_take_back(touched ? cb : 0);
	VLOG("smmu: taken back, left over %#x", left);
	vi.stuck |= left != 0;
	return EIO;
}

static int
smmu_down(void)
{
	if (!vi.context) {
		return 0;
	}
	NEXT("the streams out of the SMMU");
	if (!sm8850_apps_smmu_lock()) {
		return ENOMEM;
	}
	const uint32_t fsr = smmu_read(vi.context + 0x58), left = smmu_take_back(vi.context);
	sm8850_apps_smmu_unlock();
	VLOG("smmu: fsr %#x, taken back, left over %#x", fsr, left);
	if (left) {
		return EIO;
	}
	vi.context = 0;
	return 0;
}

/* ---- TrustZone ---- */
static int
scm(uint32_t svc, uint32_t cmd, unsigned count, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, uint64_t out[2])
{
	const uint64_t x[4] = {x2, x3, x4, x5};
	const int err = wuji_audio_scm(svc, cmd, count, x, out);
	VLOG("SCM %#x/%#x %#llx -> %#llx %#llx", svc, cmd, x2, out[0], out[1]);
	return err;
}

/* ---- the firmware's answers ---- */
/* What tells why nothing came; reads only, and only while the core has its clocks. */
static void
autopsy(void)
{
	uint32_t text[32];
	const volatile uint32_t *sfr = (const volatile uint32_t *)(vi.dma + VID_SFR + 4);
	char *c = (char *)text;
	for (unsigned i = 0; i < 32; i++) {
		text[i] = sfr[i];
	}
	unsigned n = 0;
	while (n < sizeof(text) - 1 && c[n] >= ' ' && c[n] < 0x7f) {
		n++;
	}
	c[n] = 0;
	uint64_t far = 0;
	(void)io_read64(0, vi.context + 0x60, &far);
	VLOG("status %#x, smmu fsr %#x far %#llx fsynr0 %#x, its own words: \"%s\"", load32(vi.io + VID_STATUS),
	    smmu_read(vi.context + 0x58), far, smmu_read(vi.context + 0x68), c);
}

static bool
send(const uint32_t *words, uint32_t n)
{
	if (!vid_queue_put((volatile uint32_t *)vi.dma, words, n)) {
		return false;
	}
	write32(vi.io + VID_DOORBELL, 1);
	return true;
}

/* From the start of the firmware on: any error leaves everything as it is. */
static int
run(void)
{
	struct vid_message m;
	struct vid_answer a;
	uint32_t status = 0;
	int n = 0;

	vid_queues_init((volatile uint32_t *)vi.dma);
	vi.ran = true;                  /* before the write: whatever it does */
	int err = SEQUENCE(vid_boot);
	for (unsigned ms = 0; !err && ms < VI_BOOT_MS; ms++) {
		status = load32(vi.io + VID_STATUS);
		if (status & 0xff) {
			break;
		}
		IOSleep(1);
	}
	VLOG("firmware status %#x", status);
	if (err || (status & 0xff) != 1) {
		return err ? err : status & 0xfe ? EIO : ETIMEDOUT;
	}
	if ((err = SEQUENCE(vid_hw_mode))) {
		return err;
	}
	NEXT("SYS_INIT and the version");
	vid_message_init(&m);
	if (!send(m.w, m.n)) {
		return EIO;
	}
	vid_message_version(&m);
	if (!send(m.w, m.n)) {
		return EIO;
	}
	memset(&a, 0, sizeof(a));
	for (unsigned ms = 0; ms < VI_ANSWER_MS && !(a.ready && a.version[0]); ms++) {
		/* 64 a round: a firmware that never stops talking does not keep us here */
		for (unsigned k = 0; k < 64 && (n = vid_queue_get((volatile uint32_t *)vi.dma, VidMessages, vi.message, VID_MESSAGE_WORDS)) > 0; k++) {
			write32(vi.io + VID_IRQ_CLEAR, 1);
			if (!vid_message_read(vi.message, (uint32_t)n, &a)) {
				VLOG("a message of %d words, %#x bytes by its header: not understood", n, vi.message[0]);
			}
		}
		if (n < 0 || a.error) {
			VLOG("queue %d, the firmware reports %#x, flags %#x", n, a.error, a.error_flags);
			return EIO;
		}
		IOSleep(1);
	}
	VLOG("SYS_INIT %s", a.ready ? "done" : "NOT ANSWERED");
	if (!a.ready || !a.version[0]) {
		return ETIMEDOUT;
	}
	VLOG("FIRMWARE VERSION %s", a.version);
	return 0;
}

uint64_t        /* the Wi-Fi's clock too */
wuji_video_now(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}

#if WUJI_VIDEO
/* ---- for the decoder (WujiVideo.h) ----
 * Why plain leaves and one invalidation of the whole ASID, not ArmSmmu4KLive: that wants every master quiet while it changes a mapping
 * and walks the whole graph each time, and the core is at work when its input buffers are replaced. Here the upper tables never change,
 * a leaf goes from nothing to a page without an invalidation (an SMMU does not keep what faulted), and back with one. */
void
wuji_video_flush(const struct wuji_video_buffer *b, uint32_t offset, uint32_t bytes)
{
	FlushPoC_DcacheRegion((vm_offset_t)b->cpu + offset, bytes);     /* ends in a dsb sy */
}

void
wuji_video_lost(void)
{
	vi.stuck = true;
	__atomic_store_n(&vi.ready, false, __ATOMIC_RELEASE);
}

bool
wuji_video_is_lost(void)
{
	return vi.stuck;
}

void
wuji_video_seal(void)
{
	if (vi.users <= 1) {
		wuji_video_lost();
		return;
	}
	vi.sealed = true;
	__atomic_store_n(&vi.ready, false, __ATOMIC_RELEASE);
}

void wuji_video_lock(void) {lck_mtx_lock(&vi_lock);}
void wuji_video_unlock(void) {lck_mtx_unlock(&vi_lock);}
bool wuji_video_ready(void) {return __atomic_load_n(&vi.ready, __ATOMIC_ACQUIRE);}

uint32_t
wuji_video_session_id(void)
{
	vi.sessions += vi.sessions == UINT32_MAX ? 2 : 1;       /* 0 is what the firmware says of its own accord */
	return vi.sessions;
}

static uint64_t spare_pages(void) {return (uint64_t)vm_page_free_count + vm_page_inactive_count;}

/* The one place that decides who gets in and who may grow: does it all fit if `slot` may still ask for `need`? What is taken is read off
 * the buffers there are, what is still to come off everybody's promise, so between two sessions that start together nothing is given
 * twice. A session alone is not held back, as before there were others: it takes what wuji_video_allocate() finds. */
static bool
fits(unsigned slot, struct wuji_video_need need)
{
	uint64_t taken = VID_WINDOW_GAP;
	uint32_t buffers = 0;
	bool alone = true;
	for (unsigned i = 0; i < WUJI_VIDEO_SESSIONS; i++) {
		if (i != slot && vi.share[i].used) {
			alone = false;
			need.bytes += vi.share[i].need.bytes;
			need.buffers += vi.share[i].need.buffers;
		}
	}
	for (unsigned i = 0; i < VID_BUFFERS; i++) {
		if (vi.span[i].bytes) {
			taken += vi.span[i].bytes + VID_WINDOW_GAP;
			buffers++;
		}
	}
	/* What is being taken off the free pages right now is in none of the promises any more, and may not be off them yet. */
	return alone || (buffers + need.buffers <= VID_BUFFERS &&
	    taken + need.bytes + (uint64_t)need.buffers * VID_WINDOW_GAP <= VID_WINDOW_BYTES &&
	    need.bytes + vi.taking + VI_SPARE <= spare_pages() * PAGE_SIZE);
}

int
wuji_video_claim(unsigned *slot)
{
	unsigned n = 0;
	while (n < WUJI_VIDEO_SESSIONS && vi.share[n].used) {
		n++;
	}
	const int err = vi.manual || wuji_sleep_holds() || n == WUJI_VIDEO_SESSIONS ? EBUSY : vi.stuck || vi.sealed ? EPERM : !vi.on ? ENXIO : 0;
	if (!err) {
		vi.share[n].used = true;
		vi.users++;
		*slot = n;
	}
	return err;
}

void
wuji_video_unclaim(unsigned slot)
{
	vi.share[slot].used = false;
	vi.share[slot].need = (struct wuji_video_need){0, 0};
	vi.share[slot].macroblocks = 0;
	if (vi.users == 1 && vi.sealed && !vi.stuck) {
		VLOG("the last session is gone: THE CORE IS LOST until the reboot");
		vi.stuck = true;
	}
	vi.users--;
}

int
wuji_video_promise(unsigned slot, struct wuji_video_need need)
{
	const struct wuji_video_need had = vi.share[slot].need;
	if ((need.bytes > had.bytes || need.buffers > had.buffers) && !fits(slot, need)) {
		return ENOMEM;
	}
	vi.share[slot].need = need;
	return 0;
}

#define VI_MOST_HZ (vi.slow_only ? VI_SLOW_HZ : VI_FAST_HZ)
void
wuji_video_account(const char *when)
{
	uint64_t taken = 0, promised = 0, macroblocks = 0;
	uint32_t buffers = 0, to_come = 0;
	for (unsigned i = 0; i < WUJI_VIDEO_SESSIONS; i++) {
		macroblocks += vi.share[i].macroblocks;
		promised += vi.share[i].need.bytes;
		to_come += vi.share[i].need.buffers;
	}
	for (unsigned i = 0; i < VID_BUFFERS; i++) {
		taken += vi.span[i].bytes;
		buffers += vi.span[i].bytes != 0;
	}
	VLOG("account, %s: %u sessions; %u buffers of %llu KB, %u of %llu KB may come; %llu KB free; %llu of %llu MHz", when, vi.users, buffers,
	    taken >> 10, to_come, promised >> 10, spare_pages() * (PAGE_SIZE >> 10), VI_CYCLES(macroblocks * WUJI_VIDEO_RATE) / 1000000,
	    VI_MOST_HZ / 1000000);
}

int
wuji_video_admit(unsigned slot, uint32_t macroblocks)
{
	uint64_t all = macroblocks;
	bool alone = true;
	for (unsigned i = 0; i < WUJI_VIDEO_SESSIONS; i++) {
		if (i != slot && vi.share[i].used) {
			alone = false;
			all += vi.share[i].macroblocks;
		}
	}
	if (!alone && macroblocks > vi.share[slot].macroblocks && VI_CYCLES(all * WUJI_VIDEO_RATE) > VI_MOST_HZ) {
		return ENOSPC;
	}
	vi.share[slot].macroblocks = macroblocks;
	return 0;
}

/* A vote up or down. One that timed out on its way up may be there, and one that did not go down is: both stay to be taken back. */
static int
vote_wide(unsigned i, bool up)
{
	const uint8_t bit = (uint8_t)(1u << i);
	const int err = wuji_rpmh_vote(RpmhVideo, i ? kMc0 : kSh0, up ? UINT32_MAX : 0);
	vi.sure &= (uint8_t)~bit;
	if (up) {
		vi.sure |= err ? 0 : bit;
		vi.held |= !err || err == ETIMEDOUT ? bit : 0;
	} else if (!err) {
		vi.held &= (uint8_t)~bit;
	}
	VLOG("load: %s %s -> %d", i ? kMc0 : kSh0, up ? "to the top" : "as the boot loader had it", err);
	return err;
}

static int roots(bool fast) {return fast ? sequence(vid_fast, VID_COUNT(vid_fast), kClocks) : sequence(vid_slow, VID_COUNT(vid_slow), kClocks);}

static void
roots_tell(const char *when)
{
	VLOG("load: %s: roots %#x %#x and %#x %#x", when, load32(vi.io + VID_CC + 0x8030), load32(vi.io + VID_CC + 0x8034),
	    load32(vi.io + VID_CC + 0x8018), load32(vi.io + VID_CC + 0x801c));
}

/* Both root clocks, or both as they were, or the core is lost: nobody works on at a rate that was not seen. */
static int
clocks_go(bool fast)
{
	roots_tell("before");
	const int err = roots(fast);
	roots_tell("after");
	if (!err) {
		vi.fast = fast;
	} else if (roots(vi.fast)) {
		VLOG("load: neither the new rate nor the old one is confirmed: THE CORE IS LOST until the reboot");
		wuji_video_lost();
	} else {
		vi.slow_only |= fast;
	}
	VLOG("load: the decoder to %u MHz -> %d; it runs at %u", fast ? 480 : 240, err, vi.stuck ? 0 : vi.fast ? 480 : 240);
	return err;
}

static bool wants_fast(uint64_t macroblocks) {return VI_CYCLES(macroblocks) > VI_SLOW_HZ;}

bool
wuji_video_load_due(uint64_t macroblocks, uint64_t traffic)
{
	return (!vi.stuck && wants_fast(macroblocks) != vi.fast) || (traffic > VI_TRAFFIC ? vi.sure != 3 : vi.held != 0);
}

int
wuji_video_load(uint64_t macroblocks, uint64_t traffic)
{
	const bool fast = wants_fast(macroblocks), wide = traffic > VI_TRAFFIC;
	for (unsigned i = 0; i < 2 && wide; i++) {      /* up: first the way to memory */
		if (!(vi.sure >> i & 1)) {
			return vote_wide(i, true) ? EIO : 0;
		}
	}
	if (fast != vi.fast && !vi.stuck) {
		if (fast && vi.slow_only) {
			return EIO;
		}
		const int err = clocks_go(fast);
		return !err ? 0 : fast || vi.stuck ? EIO : EAGAIN;
	}
	if (!wide && vi.held) {
		vi.turn = vi.held == 3 ? !vi.turn : vi.held >> 1;       /* one that will not go does not keep the other there */
		return vote_wide(vi.turn, false) ? EAGAIN : 0;
	}
	return 0;
}

/* Before the core goes off: after that nobody tries again. */
static int
votes_back(void)
{
	for (unsigned n = 0; vi.held && n < 6; n++) {
		if (vi.held >> (n & 1) & 1 && vote_wide(n & 1, false)) {
			IOSleep(20);
		}
	}
	if (vi.held) {
		VLOG("load: votes that stay: %#x (1 SH0, 2 MC0)", vi.held);
	}
	return vi.held ? EBUSY : 0;
}

static void
thread_main(void *work, __unused wait_result_t result)
{
	((void (*)(void))work)();
	(void)thread_terminate(current_thread());
}

int
wuji_video_thread(void (*work)(void))
{
	thread_t thread;
	if (kernel_thread_start(thread_main, (void *)work, &thread) != KERN_SUCCESS) {
		return ENOMEM;
	}
	thread_deallocate(thread);
	return 0;
}

bool
wuji_video_room(uint64_t bytes)
{
	return bytes / PAGE_SIZE * 2 + vi.taking / PAGE_SIZE <= spare_pages();
}

int
wuji_video_allocate(unsigned slot, uint32_t bytes, uint32_t kind, struct wuji_video_buffer **out)
{
	struct wuji_video_need *need = &vi.share[slot].need;
	const bool lent = !vi.manual;           /* then the caller holds the lock */
	vm_offset_t va = 0;
	unsigned n = 0;

	*out = NULL;
	if (!bytes || bytes > VID_WINDOW_BYTES / 2) {
		return EINVAL;
	}
	bytes = (bytes + (uint32_t)PAGE_MASK) & ~(uint32_t)PAGE_MASK;
	while (n < VID_BUFFERS && vi.span[n].bytes) {
		n++;
	}
	const uint32_t iova = n < VID_BUFFERS ? vid_window_find(vi.span, bytes) : 0;
	/* More than it was promised, or never was: that has to fit beside the others as well. */
	const bool may = (bytes <= need->bytes && need->buffers) ||
	    fits(slot, (struct wuji_video_need){MAX(need->bytes, bytes), MAX(need->buffers, 1u)});
	/* Wired memory waits for pages: only while the system can find twice as many without paging out the working ones. */
	if (!iova || !may || !wuji_video_room(bytes)) {
		VLOG("no memory for %u bytes (address %#x, %u free pages)%s", bytes, iova, vm_page_free_count, may ? "" : ": beside the others");
		return ENOMEM;
	}
	need->bytes -= MIN(need->bytes, bytes);
	need->buffers -= need->buffers != 0;
	vi.span[n] = (struct vid_span){iova, bytes};
	vi.buffer[n] = (struct wuji_video_buffer){NULL, iova, bytes, kind};
	/* 25 MB take the system 4 ms, eight of them in a row 30 to 43 (boot 94): not while the other sessions wait for the lock. The address is
	 * this buffer's already, and nobody else knows of it.
	 * The kernel's addresses for private data are all but used up, 25 MB in one piece are not to be had (boot 53); those for what is shared
	 * with hardware are not. */
	if (lent) {
		vi.taking += bytes;
		wuji_video_unlock();
	}
	bool good = kmem_alloc(kernel_map, &va, bytes, KMA_DATA_SHARED | KMA_ZERO, VM_KERN_MEMORY_IOKIT) == KERN_SUCCESS;
	if (!good) {
		VLOG("no memory for %u bytes (address %#x, %u free pages)", bytes, iova, vm_page_free_count);
	} else {
		for (uint32_t at = 0; good && at < bytes; at += PAGE_SIZE) {
			good = !((physical(va + at) + PAGE_MASK) >> vi.reach);
		}
		if (good) {
			FlushPoC_DcacheRegion(va, bytes);
		} else {
			VLOG("memory out of the SMMU's reach");
		}
	}
	if (lent) {
		wuji_video_lock();
		vi.taking -= bytes;
	}
	if (!good || vi.stuck) {
		vi.span[n].bytes = 0;
		if (va) {
			kmem_free(kernel_map, va, bytes);       /* the core never knew of it */
		}
		return good ? EIO : ENOMEM;
	}
	uint64_t *leaves = (uint64_t *)vi.window + (iova - VID_WINDOW) / 4096;
	for (uint32_t at = 0; at < bytes; at += 4096) {
		leaves[at / 4096] = physical(va + at) | vi.leaf;
	}
	FlushPoC_DcacheRegion((vm_offset_t)leaves, bytes / 4096 * 8);
	vi.buffer[n].cpu = (uint8_t *)va;
	*out = &vi.buffer[n];
	return 0;
}

void
wuji_video_release(struct wuji_video_buffer *b)
{
	const unsigned n = (unsigned)(b - vi.buffer);
	uint64_t *leaves = (uint64_t *)vi.window + (b->iova - VID_WINDOW) / 4096;
	ArmSmmu4KProgramResult result = {0};

	if (vi.stuck) {
		return;
	}
	memset(leaves, 0, b->bytes / 4096 * 8);
	FlushPoC_DcacheRegion((vm_offset_t)leaves, b->bytes / 4096 * 8);
	if (ArmSmmu4KSyncContextTlb(&kIo, vi.context, vi.asid, 0, 1000, &result) != ArmSmmu4KSuccess) {
		VLOG("smmu: the TLB does not let go of %#x: its memory stays", b->iova);
		wuji_video_lost();
		return;
	}
	kmem_free(kernel_map, (vm_offset_t)b->cpu, b->bytes);
	vi.span[n].bytes = 0;
}

int
wuji_video_send(const void *message, uint32_t bytes)
{
	return !(bytes & 3) && send(message, bytes / 4) ? 0 : EIO;
}

int
wuji_video_receive(bool log, const uint32_t **words)
{
	const int n = vid_queue_get((volatile uint32_t *)vi.dma, log ? VidDebug : VidMessages, vi.message, VID_MESSAGE_WORDS);
	if (n > 0 && !log) {
		write32(vi.io + VID_IRQ_CLEAR, 1);
	}
	*words = vi.message;
	return n;
}

bool
wuji_video_faulted(void)
{
	uint64_t far = 0;
	const uint32_t fsr = smmu_read(vi.context + 0x58);
	if (!(fsr & VID_FAULTS) || vi.faulted) {
		return vi.faulted;
	}
	vi.faulted = true;
	(void)io_read64(0, vi.context + 0x60, &far);
	VLOG("SMMU FAULT: fsr %#x (2 nothing mapped, 8 not allowed) at %#llx, fsynr0 %#x (0x10 a write)", fsr, far,
	    smmu_read(vi.context + 0x68));
	for (unsigned i = 0; i < VID_BUFFERS; i++) {
		if (vi.span[i].bytes && far + VID_WINDOW_GAP >= vi.span[i].iova && far < (uint64_t)vi.span[i].iova + vi.span[i].bytes + VID_WINDOW_GAP) {
			VLOG("  %lld bytes into the buffer at %#x, kind %u, %u bytes", (long long)(far - vi.span[i].iova), vi.span[i].iova,
			    vi.buffer[i].kind, vi.span[i].bytes);
		}
	}
	return true;
}

void
wuji_video_autopsy(void)
{
	/* bit 3 of the wrapper's interrupt status: the firmware's watchdog bit */
	VLOG("wrapper interrupts %#x", load32(vi.io + 0xb000c));
	autopsy();
}

/* =3x: one clip, or all of them up to the first that fails. */
static int
decode(int value)
{
	int err = 0;
	for (unsigned clip = 1; clip <= 3 && !err; clip++) {
		if (value == 3 || value == 30 + (int)clip) {
			err = wuji_video_decode(clip);
		}
	}
	return err;
}
#endif

/* ---- the steps ---- */
static int
vote(const char *name)
{
	const int err = wuji_rpmh_vote(RpmhVideo, name, UINT32_MAX);
	VLOG("vote %s: the highest there is (the boot loader's cannot be read; stays until the reboot) -> %d", name, err);
	return err;
}

static int
up(enum step step)
{
	uint64_t out[2] = {0, 0};
	uint8_t *file = NULL;
	size_t size = 0;
	int err;

	switch (step) {
	case StFile:
		err = wuji_audio_file(kDir, kFile, &file, &size);
		if (err) {
			VLOG("%s/%s: %d", kDir, kFile, err);
			return err;
		}
		err = vid_image_check(file, size, VID_FW_SIZE);
		VLOG("%s: %lu bytes, check %d", kFile, (unsigned long)size, err);
		wuji_audio_file_free(file, size);
		return err ? EINVAL : 0;
	case StMemory:
		return memory();
	case StPas:
		NEXT("is PAS %u known (SCM 2/7)", VI_PAS);
		err = scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_IS_SUPPORTED, 1, VI_PAS, 0, 0, 0, out);
		return out[0] == 0 && out[1] == 1 ? 0 : err == ETIMEDOUT ? err : ENOTSUP;
	case StVotes:
		NEXT("votes for mxc.lvl, mmcx.lvl, MM1");
		if ((err = vote(kMxc)) || (err = vote(kMmcx))) {
			return err;
		}
		return vote(kMm1);
	case StController:
		vi.clocks = false;
		if ((err = SEQUENCE(vid_bus))) {
			return err;
		}
		vi.clocks = true;
		VLOG("found: bus %#x crystal %#x, mvs0c %#x/%#x, PLLs %#x %#x %#x %#x", load32(vi.gcc + 0x32004 + 0x100000 - (uint32_t)VI_GCC_PA),
		    load32(vi.gcc + 0x32040 + 0x100000 - (uint32_t)VI_GCC_PA), load32(vi.io + VID_GDSC_CTL), load32(vi.io + VID_GDSC_CTL + 4),
		    load32(vi.io + VID_PLL_MODE(0)), load32(vi.io + VID_PLL_MODE(1)), load32(vi.io + VID_PLL_MODE(2)), load32(vi.io + VID_PLL_MODE(3)));
		/* Whoever runs these PLLs has users: before the first write, so that the way back finds nothing of ours either. */
		for (unsigned n = 0; n < 4; n++) {
			if (load32(vi.io + VID_PLL_MODE(n)) & 1) {
				vi.clocks = false;
				VLOG("PLL %u already runs, not by us: refused", n);
				return EBUSY;
			}
		}
		return SEQUENCE(vid_ctl_on);
	case StCore: {
		const uint32_t fuses = load32(vi.io + VID_FUSES);
		vi.units = vid_units(fuses);
		VLOG("fuses %#x: vpp0 %d vpp1 %d apv %d", fuses, !!(vi.units & VID_VPP0), !!(vi.units & VID_VPP1), !!(vi.units & VID_APV));
		return SEQUENCE(vid_hw_on);
	}
	case StSmmu:
		NEXT("a context of the SMMU at %#llx", VI_SMMU_PA);
		if (!sm8850_apps_smmu_lock()) {
			return ENOMEM;
		}
		err = smmu_locked();
		sm8850_apps_smmu_unlock();
		return err;
	case StLoad:
		NEXT("the firmware to %#llx (SCM 2/1, 2/2)", VID_FW_PA);
		err = wuji_audio_pas_load(kDir, kName, VI_PAS, VID_FW_PA, VID_FW_SIZE);
		VLOG("load -> %d", err);
		return err;
	case StStart:
		NEXT("auth_and_reset (SCM 2/5)");
		err = scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET, 1, VI_PAS, 0, 0, 0, out);
		vi.authentic = !err;
		return err;
	case StProtect:
		/* Which addresses belong to which of the core's contexts: the secure ones, then ours. There is no call that takes it back; the
		 * next start says the same again (Linux does so on every load). */
		NEXT("the address ranges (SCM 0xc/8)");
		err = scm(0x0c, 0x08, 4, 1, 0, 0x01000000, 0x24800000, out);
		return err ? err : scm(0x0c, 0x08, 4, 5, 0, 0x25800000, 0xda400000, out);
	case StRun:
		err = run();
		if (err) {
			autopsy();
		}
		return err;
	default:
		return EINVAL;
	}
}

static int
down(enum step step)
{
	uint64_t out[2] = {0, 0};
	int err = 0;

	switch (step) {
	case StStart:
		if (!vi.authentic) {
			return 0;
		}
		VLOG("status %#x", load32(vi.io + VID_STATUS));
		NEXT("PAS shutdown (SCM 2/6)");
		if (!(err = scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN, 1, VI_PAS, 0, 0, 0, out))) {
			vi.authentic = false;
		}
		return err;
	case StSmmu:
		return smmu_down();
	case StCore:
		if (vi.ran && (err = SEQUENCE(vid_apv_idle))) {
			return err;
		}
		if ((err = SEQUENCE(vid_apv_off)) || (vi.ran && (err = SEQUENCE(vid_hw_idle)))) {
			return err;
		}
		return SEQUENCE(vid_hw_off);
	case StController:
		if (!vi.clocks) {
			return 0;               /* nothing behind the bus clock was written */
		}
		if ((vi.ran && (err = SEQUENCE(vid_ctl_idle))) || (err = SEQUENCE(vid_ctl_off))) {
			return err;
		}
		vi.ran = vi.clocks = false;
		vi.units = 0;
#if WUJI_VIDEO
		vi.fast = false;                /* the way up sets 240 MHz */
#endif
		return 0;
	default:
		return 0;                       /* nothing to take back: checks, votes that stay, memory that is kept */
	}
}

static int
take_down(unsigned entered)
{
	int err = 0;
	while (entered && !err) {
		err = down((enum step)--entered);
		if (err) {
			VLOG("the way down failed at step %u: %d", entered, err);
			vi.stuck = true;
		}
	}
	return err;
}

static int
start(void)
{
	unsigned entered = 0;
	int err = 0;

	while (entered < Steps && !err) {
		err = up((enum step)entered++);
	}
	if (!err) {
		vi.on = true;
		return 0;
	}
	VLOG("step %u failed: %d", entered - 1, err);
	/* The firmware runs and nobody knows what it does, or TrustZone or the AOP never finished a call. */
	if (vi.ran || err == ETIMEDOUT) {
		vi.stuck = true;
	}
	if (!vi.stuck) {
		(void)take_down(entered);
	}
	return err;
}

static int
video(int value)
{
	const bool clip = value == 3 || (value >= 31 && value <= 33);
	if (value != 1 && value != 2 && !clip) {
		return EINVAL;
	}
	if (clip && !DECODER) {
		return ENOTSUP;
	}
	lck_mtx_lock(&vi_lock);
	int err = vi.manual || vi.users || wuji_sleep_holds() ? EBUSY : vi.stuck ? EPERM : clip ? (vi.on ? 0 : ENXIO) : vi.on == (value == 1) ? EALREADY : 0;
	vi.manual |= !err;
	lck_mtx_unlock(&vi_lock);
	if (err) {
		return err;
	}
	if (value == 1) {
		wuji_video_runs++;
	}
	VLOG("BEGIN %d (run %u)", value, wuji_video_runs);
	if (value == 1) {
		err = start();
#if WUJI_VIDEO
	} else if (clip) {
		err = decode(value);
#endif
	} else {
		__atomic_store_n(&vi.ready, false, __ATOMIC_RELEASE);
		vi.on = false;
#if WUJI_VIDEO
		const int kept = votes_back();
		err = take_down(Steps);
		err = err ? err : kept;
#else
		err = take_down(Steps);
#endif
	}
	VLOG("END %d: result %d%s", value, err, vi.stuck ? ". LEFT AS IT IS, REFUSED UNTIL THE REBOOT" : vi.on ? ", on" : ", off");
	lck_mtx_lock(&vi_lock);
	__atomic_store_n(&vi.ready, vi.on && !vi.stuck, __ATOMIC_RELEASE);
	vi.manual = false;
	lck_mtx_unlock(&vi_lock);
	return err;
}

static int
video_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int value = 0;
	if (!req->newptr) {
		return EPERM;
	}
	const int err = SYSCTL_IN(req, &value, sizeof(value));
	return err ? err : video(value);
}

SYSCTL_DECL(_kern);
static struct sysctl_oid video_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_INT | CTLFLAG_WR | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = kOidName,
	.oid_handler = video_sysctl,
	.oid_fmt = kOidFmt,
	.oid_descr = kEmpty,
	.oid_version = SYSCTL_OID_VERSION,
};

#if WUJI_VIDEO
/* The channel speaks to two private interfaces of the system. They were read from one version of it, so it is for that one alone. */
static int
paravirt_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int value = 0;
	if (!req->newptr) {
		return EPERM;
	}
	int err = SYSCTL_IN(req, &value, sizeof(value));
	if (!err && value != 1) {
		err = EINVAL;
	}
	if (!err && strncmp(osversion, kSystem, sizeof(kSystem))) {
		VLOG("kern.vt_paravirt: this system is %s, the channel is %s's: refused", osversion, kSystem);
		err = ENOTSUP;
	}
	if (!err && !wuji_video_ready()) {
		err = ENXIO;                    /* kern.wuji_video=1 first */
	}
	return err ? err : wuji_vt_publish();
}

static struct sysctl_oid paravirt_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_INT | CTLFLAG_WR | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = kVtOidName,
	.oid_handler = paravirt_sysctl,
	.oid_fmt = kOidFmt,
	.oid_descr = kEmpty,
	.oid_version = SYSCTL_OID_VERSION,
};
#endif

/* For the whole machine's sleep (WujiSleep.cpp): starting, stopping, a program's sessions, or left half way. */
bool wuji_video_busy(void);
bool
wuji_video_busy(void)
{
	lck_mtx_lock(&vi_lock);
	const bool busy = vi.manual || vi.users || vi.stuck;
	lck_mtx_unlock(&vi_lock);
	return busy;
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX && !defined(WUJI_VIDEO_HOST_TEST)
/* Clear boot-left-on gcc_video_axi{0,1}_clk (0x32018, 0x3202c) on macOS when video GDSCs and PLLs are verified off,
 * matching Linux clk_disable_unused() so WujiDeepMedia observes the true idle hardware state. */
static void
clear_boot_axi(void)
{
	if (!window(&vi.gcc, VI_GCC_PA, VI_GCC_BYTES)) {
		return;
	}
	const vm_offset_t reg_bus  = vi.gcc + (0x32004u + 0x100000u - (uint32_t)VI_GCC_PA);
	const vm_offset_t reg_xo   = vi.gcc + (0x32040u + 0x100000u - (uint32_t)VI_GCC_PA);
	const vm_offset_t reg_axi0 = vi.gcc + (0x32018u + 0x100000u - (uint32_t)VI_GCC_PA);
	const vm_offset_t reg_axi1 = vi.gcc + (0x3202cu + 0x100000u - (uint32_t)VI_GCC_PA);
	const uint32_t a0 = load32(reg_axi0);
	const uint32_t a1 = load32(reg_axi1);
	if (a0 == 0xffffffffu || a1 == 0xffffffffu) {
		VLOG("boot idle: skip (axi0 %#x axi1 %#x)", a0, a1);
		return;
	}
	if (((a0 | a1) & 1u) == 0) {
		return;
	}
	const uint32_t bus = load32(reg_bus);
	const uint32_t xo  = load32(reg_xo);
	if ((bus & 1u) == 0 || (bus & V_BIT31) != 0 || (xo & 1u) == 0 || (xo & V_BIT31) != 0) {
		VLOG("boot idle: skip (bus %#x xo %#x)", bus, xo);
		return;
	}
	if (!window(&vi.io, VID_PA, VID_BYTES)) {
		return;
	}
	/* Off state per WujiVideoCore.h: SW_COLLAPSE=1, HW_CONTROL=0, PWR_ON(bit31)=0, CFG2 PWR_ON(bit16)=0. */
	const uint32_t mvs0c  = load32(vi.io + VID_GDSC_CTL);
	const uint32_t mvs0c2 = load32(vi.io + VID_GDSC_CTL + 4u);
	const uint32_t mvs0   = load32(vi.io + VID_CC + 0x80a8u);
	const uint32_t mvs0_2 = load32(vi.io + VID_CC + 0x80a8u + 4u);
	if ((mvs0c & (V_BIT31 | 3u)) != 1u || (mvs0c2 & (1u << 16)) != 0 ||
	    (mvs0 & (V_BIT31 | 3u)) != 1u || (mvs0_2 & (1u << 16)) != 0) {
		VLOG("boot idle: skip (mvs0c %#x/%#x mvs0 %#x/%#x)", mvs0c, mvs0c2, mvs0, mvs0_2);
		return;
	}
	/* Lucid EVO / Taycan EKO_T PLLs off: MODE LOCK(bit31)=0, OUT(bit0)=0, OPMODE(+4, bits 1:0)=0 (STANDBY). */
	for (unsigned n = 0; n < 4; n++) {
		const uint32_t mode = load32(vi.io + VID_PLL_MODE(n));
		const uint32_t op   = load32(vi.io + VID_PLL_MODE(n) + 4u);
		if ((mode & (V_BIT31 | 1u)) != 0 || (op & 3u) != 0) {
			VLOG("boot idle: skip (pll%u %#x/%#x)", n, mode, op);
			return;
		}
	}
	if (a0 & 1u) {
		(void)sm8850_gcc_update32((volatile uint32_t *)reg_axi0, 1u, 0);
	}
	if (a1 & 1u) {
		(void)sm8850_gcc_update32((volatile uint32_t *)reg_axi1, 1u, 0);
	}
	VLOG("boot idle: axi0 %#x->%#x axi1 %#x->%#x (mvs0c %#x/%#x mvs0 %#x/%#x)",
	    a0, load32(reg_axi0), a1, load32(reg_axi1), mvs0c, mvs0c2, mvs0, mvs0_2);
}
#endif

/* LegacyDisplayProbe.cpp, once. */
void
wuji_video_init(void)
{
	sysctl_register_oid(&video_oid);
#if WUJI_VIDEO
	if (DECODER) {
		sysctl_register_oid(&paravirt_oid);
	}
#endif
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX && !defined(WUJI_VIDEO_HOST_TEST)
	clear_boot_axi();
#endif
}
