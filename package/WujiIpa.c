/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji cellular, experiment 4: the IPA (the packet engine between the modem and us) set up without a modem; and the packets over it,
 * once there is a modem with a data session (WujiMpss.c).
 *
 * Boot-arg wuji-mpss (macOS: unless =0; iPadOS: only =1) registers the write-only, root-only sysctl kern.wuji_ipa; without it nothing here runs. From the computer:
 *   =1  the votes for its clock and its way to memory; its registers and the GSI's status read for 10 s, nothing written
 *   =2  its streams in the SMMU, watched for 5 s; the GSI's firmware (TrustZone's PAS service, id 15), watched for 30 s
 *   =3  its memory, registers, channels, endpoints and empty tables, watched for 60 s
 * One after the other, each once a boot (=1 until =2 has run); after a failure no more until the restart. All run in the caller's thread
 * and return its errno. Never on a boot that started the modem, and the other way round: there WujiMpss.c drives the same steps. Steps,
 * logs and what to do about a failure: docs/2026-12-23-cellular-exp4.md of the port's workspace.
 *
 * Nothing is taken back, whatever happens: votes, SMMU context, firmware and memory stay until the restart. A register read without its
 * clock, or memory taken from under a running engine, stops the whole machine. The one exception: a context the SMMU did not take.
 *
 * The values are WujiIpaCore.h's, the SMMU context is WujiVideo.c's (two streams, three ranges), the loader WujiMpss.c's.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <pexpert/pexpert.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <arm/caches_internal.h>
#include "ArmSmmu4KProgram.h"
#include "Sm8850Platform/Sm8850GeniUart.h"      /* sm8850_apps_smmu_lock */
#include "Sm8850Platform/Sm8850Rpmh.h"
#include "QcomScm.h"
#include "WujiAudio.h"
#include "WujiLog.h"
#include "WujiIpa.h"
#include "WujiIpaData.h"

extern ppnum_t pmap_find_phys(pmap_t, addr64_t);
extern void pmap_set_cache_attributes(ppnum_t, unsigned int);
extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
void wuji_ipa_init(void);

#define IPA_STR(id, text) static const char id[] IPA_CONST = text
IPA_STR(kSn3, "SN3");
IPA_STR(kIp0, "IP0");
IPA_STR(kFirmware, "ipa_fws");
IPA_STR(kBootArg, "wuji-mpss");
IPA_STR(kOidName, "wuji_ipa");
IPA_STR(kOidFmt, "I");
IPA_STR(kEmpty, "");
IPA_STR(kFailed, "FAILED: ");
IPA_STR(kNot, " not");

#define IP_SMMU_PA       0x15000000ull
#define IP_SMMU_BYTES    0x100000u
#define IP_TABLE_BYTES   32768u
_Static_assert(IPA_TABLE_PAGES * 4096u <= IP_TABLE_BYTES, "the page tables");
#define IP_SETTLE_MS     2000u          /* nobody looks at the IPA for so long after its firmware's start (ios-hyper) */
#define IP_START_US      100000u
#define IP_GSI_US        50000u
#define IP_COMMAND_US    200000u
#define IP_PAUSE_MS      1200u          /* the disk log flushes about once a second */

#define ILOG(format, ...) WUJI_LOG("ipa: " format "\n", ##__VA_ARGS__)

enum { DoVotes, DoSize, DoStatus, DoFiles, DoSmmu, DoLoad, DoStart, DoStarted, DoClear, DoCanaries, DoMarker, DoGroup, DoLimits, DoQuiet,
	DoRings, DoEndpoints, DoRun, DoCommand, DoCheck };
/* In this order. The name is the "next:" line: of each group of accesses, before its first. */
static const struct {uint8_t what, arg, stage; uint16_t wait_ms; char name[62];} kSteps[] IPA_CONST = {
	{DoVotes, 0, IpaRead, 0, "RPMh votes SN3, IP0"},
	{DoSize, 0, IpaRead, 0, "read the IPA's register 0x3f4005c"},
	{DoStatus, 0, IpaRead, 0, "read the GSI's register 0x3e29000"},
	{DoFiles, 0, IpaMapped, 0, "the firmware's files (no hardware)"},
	{DoSmmu, 0, IpaMapped, 0, "a context of the SMMU at 0x15000000"},
	{DoLoad, 0, IpaStarted, 0, "pas 0xf: init_image, mem_setup, copy to 0x99590000"},
	{DoStart, 0, IpaStarted, 0, "pas 0xf auth_and_reset (SCM 2/5)"},
	{DoStarted, 0, IpaStarted, IP_SETTLE_MS, "2 s of nothing, then the GSI's status and numbers"},
	{DoClear, 0, IpaReady, 0, "zeroes into the IPA's memory, 0x3f50400 to 0x3f54517"},
	{DoCanaries, 0, IpaReady, 0, "canaries into the IPA's memory"},
	{DoMarker, 0, IpaReady, 0, "the marker at 0x3f50000"},
	{DoGroup, GroupBus, IpaReady, 0, "IPA registers 0x70, 0x74 (bus limits)"},
	{DoGroup, GroupOrder, IpaReady, 0, "IPA register 0x48 (GSI order)"},
	{DoGroup, GroupRoute, IpaReady, 0, "IPA registers 0x478, 0x54 (contexts, default route)"},
	{DoGroup, GroupIdle, IpaReady, 0, "IPA register 0x4a8 (idle)"},
	{DoGroup, GroupTimers, IpaReady, 0, "IPA registers 0x4ac to 0x4b4 (timers)"},
	{DoLimits, 0, IpaReady, 0, "IPA registers 0x500 to 0x64c (resource limits)"},
	{DoQuiet, 0, IpaReady, 0, "GSI interrupts off"},
	{DoRings, ChCommand, IpaReady, 0, "event ring 0, channel 12 (commands)"},
	{DoRings, ChLan, IpaReady, 0, "event ring 1, channel 14 (what no rule takes)"},
	{DoRings, ChOut, IpaReady, 0, "event ring 2, channel 11 (to the modem)"},
	{DoRings, ChIn, IpaReady, 0, "event ring 3, channel 1 (from the modem)"},
	{DoEndpoints, 0, IpaReady, 0, "IPA endpoints 14, 17, 2, 24"},
	{DoRun, ChCommand, IpaReady, 0, "channel 12 starts"},
	{DoRun, ChLan, IpaReady, 0, "channel 14 starts, 15 buffers"},
	{DoRun, ChOut, IpaReady, 0, "channel 11 starts"},
	{DoRun, ChIn, IpaReady, 0, "channel 1 starts, 63 buffers"},
	{DoCommand, 0, IpaReady, 0, "command 0x7 (IPv4 routes)"},
	{DoCommand, 1, IpaReady, 0, "command 0x8 (IPv6 routes)"},
	{DoCommand, 2, IpaReady, 0, "command 0x3 (IPv4 filters)"},
	{DoCommand, 3, IpaReady, 0, "command 0x4 (IPv6 filters)"},
	{DoCommand, 4, IpaReady, 0, "command 0x9 (headers)"},
	{DoCheck, 0, IpaReady, 0, "the tables' caches flushed, everything looked at"},
};

LCK_GRP_DECLARE(ip_grp, "wuji_ipa");
LCK_MTX_DECLARE(ip_lock, &ip_grp);              /* gate only */
LCK_MTX_DECLARE(ip_send_lock, &ip_grp);         /* the ring of ChOut and ip_out */

/* All but the gate is written by the one caller of wuji_ipa_advance(). */
static struct {
	struct ipa_gate gate;
	unsigned step;                          /* of kSteps, the next */
	bool said;                              /* its "next:" line, at said_at */
	uint64_t said_at;
	int stopped;                            /* the error it stopped at */
	bool voted;                             /* without that no register of the IPA or the GSI is touched */
	bool look;                              /* the GSI's status may be read, and its bit 0 has to be `running` */
	bool running, marked, ready, opened;    /* opened: the filter tables are wuji_ipa_data()'s */
	bool with_modem, let_go;                /* wuji_ipa_with_modem(), wuji_ipa_let_go() */
	uint32_t ticket;                        /* the log's, for the "next:" line */
	uint32_t shared, off;
	vm_offset_t va[Windows], smmu, tables, pool;    /* mapped or allocated once, for good */
	uint64_t tables_pa, pool_pa;
	uint32_t context, gfsr;                 /* context 0: no streams of ours in the SMMU */
	uint32_t error_log;                     /* the GSI's, when it had started: what is new after that is an error */
	struct ipa_ring rings[Channels];        /* the data's; ChOut's under ip_send_lock */
	uint32_t received, foreign, commands, acks, malformed, unrouted;
	bool owes;                              /* a command of this session that wants an answer has none */
} ip;
static struct {
	bool open, full;                        /* full: somebody has been told ENOBUFS */
	uint32_t sent, refused;
} ip_out;

/* ---- registers ---- */
/* Gunyah emulates the SMMU's global registers and cannot decode a store of the zero register: "r" is always a general one. */
#ifndef WUJI_IPA_HOST_TEST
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

static bool
reachable(unsigned window, uint32_t at)
{
	return ip.voted && ip.va[window] && !(at & 3) && at < ipa_windows[window].bytes;
}

static uint32_t rd(unsigned window, uint32_t at) {return reachable(window, at) ? load32(ip.va[window] + at) : 0xffffffffu;}
static void wr(unsigned window, uint32_t at, uint32_t v) {if (reachable(window, at)) write32(ip.va[window] + at, v);}
static uint32_t mem_rd(uint32_t at) {return rd(WinMem, ip.off + at);}
static void mem_wr(uint32_t at, uint32_t v) {wr(WinMem, ip.off + at, v);}

static uint32_t
ms_since(uint64_t t)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time() - t, &ns);
	return (uint32_t)(ns / 1000000);
}

/* ---- memory (WujiVideo.c) ---- */
static vm_offset_t
contiguous(uint32_t bytes, unsigned heap, uint64_t *pa)
{
	vm_offset_t va = 0;
	if (kmem_alloc_contig(kernel_map, &va, bytes, PAGE_MASK, 0, 0, heap | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return 0;
	}
	*pa = ptoa_64(pmap_find_phys(kernel_pmap, va));
	return va;
}

static int
memory(void)
{
	if (!ip.smmu) {
		ip.smmu = ml_io_map((vm_offset_t)IP_SMMU_PA, IP_SMMU_BYTES);
	}
	if (!ip.tables) {
		ip.tables = contiguous(IP_TABLE_BYTES, KMA_DATA, &ip.tables_pa);
	}
	if (!ip.pool) {
		const vm_offset_t va = contiguous(PoolBytes, KMA_DATA_SHARED, &ip.pool_pa);
		if (va) {
			for (uint32_t at = 0; at < PoolBytes; at += PAGE_SIZE) {
				pmap_set_cache_attributes((ppnum_t)atop_64(ip.pool_pa + at), VM_WIMG_WCOMB);
			}
			flush_dcache64((addr64_t)ip.pool_pa, PoolBytes, TRUE);
			barrier();
			ip.pool = va;
		}
	}
	return ip.smmu && ip.tables && ip.pool ? 0 : ENOMEM;
}

/* ---- the SMMU (WujiVideo.c smmu_locked, smmu_take_back) ---- */
#define FSR_FAULT 0xc00001feu           /* the rest tells the table format: 0x400 on the tablet with nothing wrong */
static uint32_t smmu_read(uint32_t at) {return load32(ip.smmu + at);}
static void smmu_write(uint32_t at, uint32_t v) {write32(ip.smmu + at, v);}
static int io_read32(__unused void *c, size_t at, uint32_t *v) {if (at > IP_SMMU_BYTES - 4) return EIO; *v = smmu_read((uint32_t)at); return 0;}
static int io_write32(__unused void *c, size_t at, uint32_t v) {if (at > IP_SMMU_BYTES - 4) return EIO; smmu_write((uint32_t)at, v); return 0;}
static int io_read64(__unused void *c, size_t at, uint64_t *v) {if (at > IP_SMMU_BYTES - 8) return EIO; *v = *(volatile uint64_t *)(ip.smmu + at); return 0;}
static int
io_write64(__unused void *c, size_t at, uint64_t v)
{
	if (at > IP_SMMU_BYTES - 8) {
		return EIO;
	}
	barrier();
	store64(ip.smmu + at, v);
	barrier();
	return 0;
}
static int io_barrier(__unused void *c) {barrier(); return 0;}
static const ArmSmmu4KIo kIo IPA_CONST = {0, IP_SMMU_BYTES, io_read32, io_read64, io_write32, io_write64, io_barrier};

/* Our streams to "fault", their slots free, the bank off: each only after the one before has read back right. 0, or what did not. */
static uint32_t
smmu_take_back(uint32_t cb, uint32_t asid, const unsigned *slot, const uint32_t *old)
{
	ArmSmmu4KProgramResult result = {0};
	uint32_t left = 0;
	for (unsigned s = 0; s < IPA_STREAMS; s++) {
		const uint32_t s2cr = 0xc00 + 4 * slot[s], smr = 0x800 + 4 * slot[s];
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
		smmu_write(s2cr, old[s]);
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
	return ArmSmmu4KSyncContextTlb(&kIo, cb, asid, 0, 1000, &result) == ArmSmmu4KSuccess ? left : left | 1024;
}

static int
smmu_locked(void)
{
	const uint32_t scr0 = smmu_read(0), id0 = smmu_read(0x20), id1 = smmu_read(0x24), id2 = smmu_read(0x28);
	const uint32_t slots = id0 & 255, banks = id1 & 255, s2banks = id1 >> 16 & 255, page = id1 >> 31 ? 0x10000 : 0x1000;
	const uint32_t first = page << ((id1 >> 28 & 7) + 1);
	if (!(id0 >> 27 & 1) || id0 >> 8 & 1 || !slots || slots > 128 || banks > 128 || banks < 4 ||
	    (uint64_t)first + (uint64_t)banks * page > IP_SMMU_BYTES) {
		ILOG("smmu: idr0 %#x idr1 %#x are not what this code knows", id0, id1);
		return ENOTSUP;
	}
	/* on, global faults reported, unmatched streams fault */
	if ((scr0 & 0x407) != 0x406) {
		ILOG("smmu: scr0 %#x: not on, or strangers bypass it: nothing written", scr0);
		return ENOTSUP;
	}
	struct ipa_smmu_plan plan = {0};
	for (uint32_t i = 0; i < slots; i++) {
		ipa_smmu_look(&plan, i, smmu_read(0x800 + 4 * i), smmu_read(0xc00 + 4 * i));
	}
	if (plan.taken || plan.found < IPA_STREAMS) {
		ILOG("smmu: a stream of ours is taken %d, free slots %u of %u", plan.taken, plan.found, slots);
		return EBUSY;
	}
	uint64_t asids[4] = {1, 0, 0, 0};       /* ASID 0 is never ours */
	for (uint32_t b = s2banks; b < banks; b++) {
		uint64_t ttbr = 0;
		if (!(plan.used[b / 64] >> b % 64 & 1) || !(smmu_read(first + b * page) & 1)) {
			continue;
		}
		(void)io_read64(0, first + b * page + 0x20, &ttbr);
		if (ttbr >> 48 < 256) {
			asids[(ttbr >> 48) / 64] |= 1ull << (ttbr >> 48) % 64;
		}
	}
	/* From 78 down, as the sensors and the video core: 79 is Wi-Fi's whichever of us comes first. */
	uint32_t bank = 0, asid = 1;
	for (uint32_t b = banks > 81 ? 78 : banks - 3, n = 0; b >= 16 && b >= s2banks && b < banks && n < 8; b--, n++) {
		if (!(plan.used[b / 64] >> b % 64 & 1) && !(smmu_read(first + b * page) & 1)) {
			bank = b;
			break;
		}
	}
	while (asid < 256 && asids[asid / 64] >> asid % 64 & 1) {
		asid++;
	}
	if (!bank || asid == 256) {
		ILOG("smmu: no free bank (%u) or ASID (%u)", bank, asid);
		return EBUSY;
	}

	static const uint8_t widths[6] IPA_CONST = {32, 36, 40, 42, 44, 48};
	const uint32_t encoding = id2 >> 4 & 15;
	const unsigned bits = encoding < 6 ? widths[encoding] : 0;
	if (!bits || (ip.pool_pa + PoolBytes) >> bits || (ip.tables_pa + IP_TABLE_BYTES) >> bits) {
		ILOG("smmu: memory at %#llx or %#llx out of its reach", ip.pool_pa, ip.tables_pa);
		return ENOTSUP;
	}
	/* What Android shows the IPA, and no more: what it takes beside these leaves an error here instead of a byte in somebody's memory. */
	const ArmSmmu4KConfig config = {32, bits, ip.tables_pa, IPA_LEAVES};
	const ArmSmmu4KRange ranges[3] = {
		{IPA_IMEM_PA, IPA_IMEM_PA, IPA_IMEM_BYTES, ArmSmmu4KRead | ArmSmmu4KWrite, 0, 2},
		{IPA_IOVA, ip.pool_pa, PoolBytes, ArmSmmu4KRead | ArmSmmu4KWrite, 0, 2},
		{IPA_SMEM_PA, IPA_SMEM_PA, IPA_SMEM_BYTES, ArmSmmu4KRead | ArmSmmu4KWrite, 0, 2},
	};
	const uint64_t *t = (const uint64_t *)ip.tables;
	ArmSmmu4KResult built;
	const ArmSmmu4KStatus status = ArmSmmu4KBuild(&config, ranges, 3, (uint64_t *)ip.tables, IPA_TABLE_PAGES, &built);
	bool good = status == ArmSmmu4KSuccess && built.start_level == 1 && built.leaf_pages == IPA_LEAVES;
	for (unsigned i = 0; good && i < 3; i++) {
		for (uint64_t at = 0; at < ranges[i].bytes; at += ranges[i].bytes - 4096) {     /* its first page and its last */
			good &= (ipa_smmu_leaf(t, ip.tables_pa, IPA_TABLE_PAGES, (uint32_t)(ranges[i].iova + at)) & 0xfffffffff000ull) ==
			    ranges[i].physical + at;
		}
	}
	if (!good) {
		ILOG("smmu: page tables: status %d: not what was asked for", status);
		return EIO;
	}
	clean_dcache64((addr64_t)ip.tables_pa, IP_TABLE_BYTES, TRUE);

	/* From here on hardware is written. */
	const uint32_t cb = first + bank * page, *slot = plan.slot;
	const ArmSmmu4KContextConfig context = {&config, 0, &built, 0, id0, id2, asid, 0, 0, 0, 0};
	ArmSmmu4KProgramResult result = {0};
	uint32_t bad = 0, old[IPA_STREAMS];
	bool touched = false;
	for (unsigned s = 0; s < IPA_STREAMS; s++) {
		old[s] = smmu_read(0xc00 + 4 * slot[s]);
	}
	for (unsigned s = 0; s < IPA_STREAMS; s++) {
		smmu_write(0xc00 + 4 * slot[s], 2u << 16);
		if ((smmu_read(0xc00 + 4 * slot[s]) >> 16 & 3) != 2 || smmu_read(0x800 + 4 * slot[s]) >> 31) {
			bad |= 1;
		}
	}
	if (!bad) {
		smmu_write(cb + 4, 0);          /* ACTLR: the DT gives these streams none */
		if (smmu_read(cb + 4)) {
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
	for (unsigned s = 0; !bad && s < IPA_STREAMS; s++) {
		const uint32_t smr = 1u << 31 | ipa_streams[s];
		smmu_write(0xc00 + 4 * slot[s], bank);
		if ((smmu_read(0xc00 + 4 * slot[s]) & 0x300ff) != bank) {
			bad |= 16;
			break;
		}
		smmu_write(0x800 + 4 * slot[s], smr);
		if (smmu_read(0x800 + 4 * slot[s]) != smr) {
			bad |= 32;
		}
	}
	const uint32_t fsr = smmu_read(cb + 0x58);
	if (fsr & FSR_FAULT) {
		bad |= 64;
	}
	ip.gfsr = smmu_read(0x48);              /* old ones may be anybody's: only news count */
	ILOG("smmu: bank %u asid %u slots %u %u: sctlr %#x fsr %#x gfsr %#x checks %#x", bank, asid, slot[0], slot[1], smmu_read(cb), fsr,
	    ip.gfsr, bad);
	if (!bad) {
		ip.context = cb;
		return 0;
	}
	ILOG("smmu: taken back, left over %#x", smmu_take_back(touched ? cb : 0, asid, slot, old));
	return EIO;
}

/* EIO: the IPA was refused something. Another master's fault is only told of. */
static int
smmu_faults(void)
{
	if (!ip.context) {
		return 0;
	}
	const uint32_t fsr = smmu_read(ip.context + 0x58), global = smmu_read(0x48);
	int err = 0;
	if (fsr & FSR_FAULT) {
		uint64_t far = 0;
		(void)io_read64(0, ip.context + 0x60, &far);
		ILOG("SMMU FAULT: fsr %#x far %#llx fsynr0 %#x", fsr, far, smmu_read(ip.context + 0x68));
		err = EIO;
	}
	if (global != ip.gfsr) {
		/* The stream is the first fault's: with an old one there already, whose the new one is stays unknown. */
		const uint32_t stream = smmu_read(0x54) & 0x7fff;
		ILOG("SMMU GLOBAL FAULT: gfsr %#x, was %#x, stream %#x", global, ip.gfsr, stream);
		if (ip.gfsr || IPA_IS_STREAM(stream)) {
			err = EIO;
		}
		ip.gfsr = global;
	}
	return err;
}

/* ---- the GSI ---- */
static void
gsi_trouble(void)
{
	const uint32_t log = rd(WinGsi, GSI_ERROR_LOG);
	ILOG("GSI status %#x, error log %#x (code %u type %u ee %u index %u), global %#x, general %#x", rd(WinGsi, GSI_STATUS), log,
	    log >> 12 & 15, log >> 24 & 15, log >> 28, log >> 19 & 31, rd(WinGsi, 0x25200), rd(WinGsi, 0x2520c));
}

static uint32_t channel_state(const struct ipa_channel *c) {return rd(WinGsi, GSI_CHANNEL(c->id)) >> 20 & 15;}

static int
gsi_command(bool events, uint32_t number, uint32_t opcode, uint32_t wanted)
{
	const uint32_t at = events ? GSI_EVENTS(number) : GSI_CHANNEL(number);
	uint32_t state = 0;
	wr(WinGsi, events ? GSI_EV_CMD : GSI_CH_CMD, number | opcode << 24);
	for (unsigned us = 0; (state = rd(WinGsi, at) >> 20 & 15) != wanted && us < IP_GSI_US; us += 100) {
		delay(100);
	}
	wr(WinGsi, events ? GSI_EV_IRQ_CLEAR : GSI_CH_IRQ_CLEAR, 1u << number);
	if (state == wanted) {
		return 0;
	}
	ILOG("FAILED: GSI command %u on %s%u: state %u, wanted %u", opcode, events ? "event ring " : "channel ", number, state, wanted);
	gsi_trouble();
	return ETIMEDOUT;
}

static int
rings(const struct ipa_channel *c)
{
	const uint32_t ev = GSI_EVENTS(c->ring), ch = GSI_CHANNEL(c->id), bytes = c->slots * IPA_ELEMENT;
	int err = gsi_command(true, c->ring, GsiAllocate, GsiAllocated);
	if (err) {
		return err;
	}
	wr(WinGsi, ev, IPA_ELEMENT << 24 | 1u << 7 | 2);        /* GPI, lines */
	wr(WinGsi, ev + 4, bytes);
	wr(WinGsi, ev + 8, IPA_IOVA + c->events_at);
	wr(WinGsi, ev + 12, 0);
	wr(WinGsi, ev + 32, 1u << 16 | 32);                     /* moderation: every event, or 1 ms */
	for (uint32_t n = 9; n <= 13; n++) {
		wr(WinGsi, ev + 4 * n, 0);
	}
	wr(WinGsi, GSI_EV_BELL(c->ring), IPA_IOVA + c->events_at + bytes - IPA_ELEMENT);
	if ((err = gsi_command(false, c->id, GsiAllocate, GsiAllocated))) {
		return err;
	}
	wr(WinGsi, ch, IPA_ELEMENT << 24 | (c->out ? 1u << 7 : 0) | 2);
	wr(WinGsi, ch + 4, (uint32_t)c->ring << 24 | bytes);
	wr(WinGsi, ch + 8, IPA_IOVA + c->ring_at);
	wr(WinGsi, ch + 12, 0);
	wr(WinGsi, ch + 0x48, c->qos);
	wr(WinGsi, ch + 0x4c, c->credits * IPA_ELEMENT << 16);
	wr(WinGsi, ch + 0x50, 2 * IPA_ELEMENT << 16);
	wr(WinGsi, ch + 0x54, 0);
	wr(WinGsi, ch + 0x58, rd(WinGsi, ch + 0x58) & 0xffff);
	return 0;
}

static int
run_channel(const struct ipa_channel *c)
{
	const int err = gsi_command(false, c->id, GsiStart, GsiStarted);
	if (!err && !c->out) {
		ipa_receive_fill((volatile uint32_t *)ip.pool, c);
		ip.rings[c - ipa_channels] = (struct ipa_ring){c->slots - 1u, 0, false, rd(WinGsi, GSI_EVENTS(c->ring) + 16)};
		wr(WinGsi, GSI_CH_BELL(c->id), IPA_IOVA + c->ring_at + (c->slots - 1u) * IPA_ELEMENT);
	}
	return err;
}

static int
command(unsigned n)
{
	volatile uint32_t *pool = (volatile uint32_t *)ip.pool;
	const struct ipa_channel *c = &ipa_channels[ChCommand];
	int code = -1;
	if (!n) {
		ipa_table_fill(pool);
	}
	ipa_command_fill(pool, n, ip.off);
	wr(WinGsi, GSI_CH_BELL(c->id), IPA_IOVA + c->ring_at + (n + 1) * IPA_ELEMENT);
	for (unsigned us = 0; us < IP_COMMAND_US; us += 200) {
		/* the event ring's write pointer: the event was written before it moved */
		if (rd(WinGsi, GSI_EVENTS(c->ring) + 16) == IPA_IOVA + c->events_at + (n + 1) * IPA_ELEMENT) {
			barrier();
			if ((code = ipa_command_event(pool, n)) >= 0) {
				break;
			}
		}
		delay(200);
	}
	if (code < 1 || code > 6) {
		ILOG("FAILED: command %u: event code %d (-1: none in %u ms), channel state %u", n, code, IP_COMMAND_US / 1000, channel_state(c));
		gsi_trouble();
		return code < 0 ? ETIMEDOUT : EIO;
	}
	wr(WinGsi, GSI_EV_BELL(c->ring), IPA_IOVA + c->events_at + n * IPA_ELEMENT);
	ILOG("command %u done, code %d", n, code);
	return 0;
}

/* ---- the steps ---- */
/* Commit, valid, no average, the peak: WujiMpss.c bcm_vote. Nobody else in this tree votes for these two. */
static int
vote(const char *name, uint32_t peak)
{
	QcomRpmhResource r = {0};
	int err = wuji_rpmh_find(name, &r);
	if (!err && WUJI_RPMH_SLAVE(r.address) != WUJI_RPMH_BCM) {
		err = EINVAL;
	}
	if (!err) {
		const uint32_t value = 1u << 30 | 1u << 29 | peak;
		err = wuji_rpmh_write(&r.address, &value, 1, NULL);
	}
	return err;
}

static int
readback(const char *what, uint32_t at, uint32_t v, uint32_t wanted)
{
	if (v == wanted) {
		return 0;
	}
	ILOG("FAILED: %s %#x reads %#x, wanted %#x", what, at, v, wanted);
	return EIO;
}
IPA_STR(kRegister, "register");
IPA_STR(kMemory, "memory");

static int
group(unsigned g)
{
	int err = 0;
	for (unsigned pass = 0; pass < 2; pass++) {
		for (unsigned i = 0; i < IPA_COUNT(ipa_ops) && !err; i++) {
			const struct ipa_op *op = &ipa_ops[i];
			const uint32_t v = op->val + (op->in_memory ? ip.off : 0);
			if (op->group != g) {
				continue;
			}
			if (!pass) {
				wr(WinIpa, op->reg, op->mask == 0xffffffffu ? v : (rd(WinIpa, op->reg) & ~op->mask) | v);
			} else if (!op->passing) {
				err = readback(kRegister, op->reg, rd(WinIpa, op->reg) & op->mask, v);
			}
		}
	}
	return err;
}

static int
limits(void)
{
	int err = 0;
	for (unsigned pass = 0; pass < 3; pass++) {     /* all zero, the values, the look */
		for (unsigned i = 0; i < 4 * IPA_TYPES && !err; i++) {
			const uint32_t at = IPA_LIMIT_REG(i / 4, i % 4), v = ipa_limits[i / 4][i % 4];
			if (pass == 2) {
				err = readback(kRegister, at, rd(WinIpa, at), v);
			} else if (!pass || v) {
				wr(WinIpa, at, pass ? v : 0);
			}
		}
	}
	return err;
}

static int
started(void)
{
	uint32_t status = 0;
	for (unsigned us = 0; !((status = rd(WinGsi, GSI_STATUS)) & 1) && us < IP_START_US; us += 1000) {
		delay(1000);
	}
	const uint32_t channels = rd(WinGsi, GSI_HW_CHANNELS) & 255, events = rd(WinGsi, GSI_HW_EVENTS) & 255;
	ip.error_log = rd(WinGsi, GSI_ERROR_LOG);
	ILOG("GSI status %#x, %u channels, %u event rings, error log %#x", status, channels, events, ip.error_log);
	if (!(status & 1)) {
		return ETIMEDOUT;
	}
	if (status == 0xffffffffu || channels < IPA_CHANNELS_NEEDED || events < Channels) {
		return ENOTSUP;
	}
	ip.running = ip.look = true;
	return 0;
}

static int
act(unsigned what, unsigned arg)
{
	int err = 0;

	switch (what) {
	case DoVotes: {
		const int sn3 = vote(kSn3, 0x400), ip0 = sn3 ? ECANCELED : vote(kIp0, 1);
		ILOG("SN3 %d, IP0 %d", sn3, ip0);
		if (sn3 || ip0) {
			return sn3 ? sn3 : ip0;
		}
		ip.voted = true;
		for (unsigned i = 0; i < Windows; i++) {
			if (!ip.va[i] && !(ip.va[i] = ml_io_map(ipa_windows[i].pa, ipa_windows[i].bytes))) {
				return ENOMEM;
			}
		}
		return 0;
	}
	case DoSize: {
		ip.shared = rd(WinIpa, IPA_SHARED_MEM);
		const int32_t off = ipa_mem_offset(ip.shared);
		ILOG("shared-mem %#x off %#x size %#x: %s", ip.shared, 8 * (ip.shared >> 16), 8 * (ip.shared & 0xffff), off < 0 ? "NOT ENOUGH" : "enough");
		ip.off = off < 0 ? 0 : (uint32_t)off;
		return off < 0 ? ENOTSUP : 0;
	}
	case DoStatus: {
		const uint32_t status = rd(WinGsi, GSI_STATUS);
		ILOG("gsi status %#x", status);
		if (status & 1) {
			ILOG("FAILED: the GSI already runs: a firmware from before this start");
			return EALREADY;
		}
		ip.look = true;
		return 0;
	}
	case DoFiles:
		return wuji_mpss_image(kFirmware, IPA_PAS, IPA_FW_PA, IPA_FW_SIZE, false);
	case DoSmmu:
		if ((err = memory())) {
			return err;
		}
		if (!sm8850_apps_smmu_lock()) {
			return ENOMEM;
		}
		err = smmu_locked();
		sm8850_apps_smmu_unlock();
		return err;
	case DoLoad:
		return wuji_mpss_image(kFirmware, IPA_PAS, IPA_FW_PA, IPA_FW_SIZE, true);
	case DoStart: {
		const uint64_t pas[4] = {IPA_PAS, 0, 0, 0};
		uint64_t out[2] = {0, 0};
		ip.look = false;                /* before the call, whatever it answers */
		const uint64_t t = mach_absolute_time();
		err = wuji_audio_scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET, 1, pas, out);
		ILOG("pas %#x auth_and_reset -> a0 %#llx a1 %#llx, %u ms", IPA_PAS, out[0], out[1], ms_since(t));
		return err;
	}
	case DoStarted:
		return started();
	case DoClear:
		for (uint32_t at = IPA_MEM_FIRST; at < IPA_MEM_END; at += 4) {
			mem_wr(at, 0);
		}
		for (uint32_t at = IPA_MEM_FIRST; at < IPA_MEM_END && !err; at += 4) {
			err = readback(kMemory, at, mem_rd(at), 0);
		}
		return err;
	case DoCanaries:
		for (unsigned i = 0; i < 2 * IPA_COUNT(ipa_regions) && !err; i++) {
			const uint32_t at = ipa_regions[i / 2].at - 8u + 4 * (i & 1);
			mem_wr(at, IPA_CANARY);
			err = readback(kMemory, at, mem_rd(at), IPA_CANARY);
		}
		return err;
	case DoMarker:
		mem_wr(0, IPA_MARKER);
		ILOG("marker %#x", mem_rd(0));
		err = readback(kMemory, 0, mem_rd(0), IPA_MARKER);
		ip.marked = !err;
		return err;
	case DoGroup:
		return group(arg);
	case DoLimits:
		return limits();
	case DoQuiet:
		wr(WinGsi, GSI_INTSET, 1);
		for (unsigned i = 0; i < IPA_COUNT(gsi_irq_off); i++) {
			wr(WinGsi, 0x20000u + gsi_irq_off[i], 0);
		}
		for (unsigned i = 0; i < IPA_COUNT(gsi_inter_irq_off); i++) {
			wr(WinGsi, gsi_inter_irq_off[i], 0);
		}
		return 0;
	case DoRings:
		return rings(&ipa_channels[arg]);
	case DoEndpoints:
		for (unsigned i = 0; i < IPA_COUNT(ipa_endpoint_ops); i++) {
			const struct ipa_endpoint_op *op = &ipa_endpoint_ops[i];
			wr(WinIpa, IPA_ENDPOINT(ipa_channels[op->channel].endpoint) + op->reg, op->val);
		}
		return 0;
	case DoRun:
		return run_channel(&ipa_channels[arg]);
	case DoCommand:
		return command(arg);
	case DoCheck:
		wr(WinIpa, IPA_FLUSH, 0x11);    /* a command: it does not read back */
		ip.ready = true;
		ILOG("ch 12 state %u, ch 14 state %u, ch 11 state %u, ch 1 state %u, error log %#x", channel_state(&ipa_channels[ChCommand]),
		    channel_state(&ipa_channels[ChLan]), channel_state(&ipa_channels[ChOut]), channel_state(&ipa_channels[ChIn]),
		    rd(WinGsi, GSI_ERROR_LOG));
		return wuji_ipa_watch();
	}
	return EINVAL;
}

/* ---- packets ---- */
static int
send(const uint8_t head[IPA_QMAP], const uint8_t *data, uint32_t length, const uint32_t *turns, uint32_t turn)
{
	const struct ipa_channel *c = &ipa_channels[ChOut];
	struct ipa_ring *r = &ip.rings[ChOut];
	int err = 0;
	lck_mtx_lock(&ip_send_lock);
	if (!ip_out.open || r->broken || (turns && __atomic_load_n(turns, __ATOMIC_RELAXED) != turn)) {
		err = ENETDOWN;
	} else if (!ipa_send_put((volatile uint32_t *)ip.pool, c, r, head, data, length)) {
		ip_out.full = true;
		ip_out.refused++;
		err = ENOBUFS;
	} else {
		wr(WinGsi, GSI_CH_BELL(c->id), ipa_ring_end(c, r));
		ip_out.sent++;
	}
	lck_mtx_unlock(&ip_send_lock);
	return err;
}

int
wuji_ipa_transmit_in(const uint8_t *packet, size_t length, const uint32_t *turns, uint32_t turn)
{
	if (!length || length > IPA_OUT_BUFFER - IPA_QMAP) {
		return EMSGSIZE;
	}
	const uint8_t head[IPA_QMAP] = {0, IPA_MUX, (uint8_t)(length >> 8), (uint8_t)length};
	return send(head, packet, (uint32_t)length, turns, turn);
}

int
wuji_ipa_transmit(const uint8_t *packet, size_t length)
{
	return wuji_ipa_transmit_in(packet, length, NULL, 0);
}

static void
command_frame(const struct ipa_frame *f)
{
	uint8_t answer[IPA_COMMAND_MAX];
	const uint8_t head[IPA_QMAP] = {IPA_QMAP_COMMAND, f->mux, (uint8_t)(f->length >> 8), (uint8_t)f->length};
	ip.commands++;
	if (ipa_command_ack(f, answer)) {
		const bool sent = !send(head, answer, f->length, NULL, 0);
		ip.acks += sent;
		ip.owes |= !sent;
	}
}

/* What of a receive buffer is no frame. Its first eight bytes are said a few times: an address is further behind in a packet, whether
 * its frame's four bytes are before it or not. */
#define IPA_RESTS 8u
static void
rest(const uint8_t *buffer, uint32_t length, uint32_t code, uint32_t at, uint32_t again)
{
	uint8_t b[8] = {0};
	if (ip.malformed++ >= IPA_RESTS) {
		return;
	}
	memcpy(b, buffer + at, MIN(length - at, sizeof(b)));
	ILOG("a buffer of %u bytes, code %u: from %u on no frame, %02x %02x %02x %02x %02x %02x %02x %02x; the next packet at %u (0: none)",
	    length, code, at, b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], again);
}

/* What has arrived on a receiving channel: read, its buffers given back. */
static void
receive(unsigned which, wuji_ipa_packet *packet, void *ctx)
{
	volatile uint32_t *pool = (volatile uint32_t *)ip.pool;
	const struct ipa_channel *c = &ipa_channels[which];
	struct ipa_ring *r = &ip.rings[which];
	const uint32_t wp = rd(WinGsi, GSI_EVENTS(c->ring) + 16), before = r->done;
	uint32_t slot, length, code;

	while (ipa_event(pool, c, r, wp, &slot, &length, &code)) {
		const uint8_t *buffer = (const uint8_t *)ip.pool + c->buffers_at + slot * c->buffer_bytes;
		struct ipa_frame f;
		uint32_t at = 0;
		int more;
		if (which == ChLan) {
			ip.unrouted++;          /* what no rule took: nobody's; read only so that the ring does not fill up */
		} else if (length > c->buffer_bytes || code == IPA_EVENT_OVERFLOW) {
			rest(buffer, length, code, 0, 0);
		} else {
			while ((more = ipa_frame_next(buffer, length, &at, &f)) != 0) {
				if (more < 0) {
					const uint32_t again = ipa_frame_again(buffer, length, at);
					rest(buffer, length, code, at, again);
					if (!again) {
						break;
					}
					at = again;
				} else if (f.command) {
					command_frame(&f);
				} else if (f.mux != IPA_MUX) {
					ip.foreign++;
				} else {
					ip.received++;
					packet(ctx, f.packet, f.length);
				}
			}
		}
		ipa_receive_again(pool, c, r);
	}
	if (r->done != before) {
		wr(WinGsi, GSI_EV_BELL(c->ring), ipa_ring_read(c, r));
		wr(WinGsi, GSI_CH_BELL(c->id), ipa_ring_end(c, r));
	}
}

bool
wuji_ipa_poll(wuji_ipa_packet *packet, void *ctx)
{
	const struct ipa_channel *c = &ipa_channels[ChOut];
	struct ipa_ring *r = &ip.rings[ChOut];
	uint32_t slot, length, code;

	if (!ip.ready) {
		return false;
	}
	receive(ChIn, packet, ctx);
	receive(ChLan, packet, ctx);
	lck_mtx_lock(&ip_send_lock);
	const uint32_t wp = rd(WinGsi, GSI_EVENTS(c->ring) + 16), before = r->done;
	while (ipa_event((volatile uint32_t *)ip.pool, c, r, wp, &slot, &length, &code)) {
	}
	const bool room = r->done != before && ip_out.full;
	if (r->done != before) {
		wr(WinGsi, GSI_EV_BELL(c->ring), ipa_ring_read(c, r));
		ip_out.full = false;
	}
	lck_mtx_unlock(&ip_send_lock);
	return room;
}

bool
wuji_ipa_idle(void)
{
	static const uint8_t receives[] IPA_CONST = {ChIn, ChLan};
	lck_mtx_lock(&ip_send_lock);
	bool idle = ip.ready && !ip.owes && !ip.rings[ChOut].broken && ip.rings[ChOut].next == ip.rings[ChOut].done;
	lck_mtx_unlock(&ip_send_lock);
	for (unsigned i = 0; idle && i < IPA_COUNT(receives); i++) {
		/* Only a pointer to where we have read is: one outside the ring or between two events says nothing of what is there. The one exception is a
		 * ring that has not had an event yet. Nobody says what the GSI's register holds then (Linux's gsi.c counts from the ring's base, but only
		 * looks behind the first event), so it is what it held when the channel had no buffer yet (run_channel()). */
		const struct ipa_channel *c = &ipa_channels[receives[i]];
		const struct ipa_ring *r = &ip.rings[receives[i]];
		const uint32_t wp = rd(WinGsi, GSI_EVENTS(c->ring) + 16);
		idle = !r->broken && (wp == IPA_IOVA + c->events_at + r->done % c->slots * IPA_ELEMENT || (!r->done && wp == r->first));
	}
	return idle;
}

uint32_t
wuji_ipa_came(void)
{
	return rd(WinGsi, GSI_EVENTS(ipa_channels[ChIn].ring) + 16) * 16777619u ^ rd(WinGsi, GSI_EVENTS(ipa_channels[ChLan].ring) + 16);
}

void
wuji_ipa_data(bool on)
{
	static const uint16_t tables[] IPA_CONST = {MemFilter4Hash, MemFilter4, MemFilter6Hash, MemFilter6};
	if (on && !ip.ready) {
		return;
	}
	for (unsigned i = 0; on && i < IPA_COUNT(tables); i++) {
		if (!ip.opened) {                       /* later ones may be our own */
			const uint32_t was = mem_rd(tables[i]) | mem_rd(tables[i] + 4);
			ILOG("the filter table at %#x was%s zero", tables[i], was ? kNot : kEmpty);
		}
		mem_wr(tables[i], IPA_FILTERING);
		mem_wr(tables[i] + 4, 0);
	}
	if (on) {
		wr(WinIpa, IPA_FLUSH, 0x11);
		ip.opened = true;
		ip.owes = false;                        /* that was the last session's */
	}
	lck_mtx_lock(&ip_send_lock);
	const uint32_t sent = ip_out.sent, refused = ip_out.refused, waiting = ip.rings[ChOut].next - ip.rings[ChOut].done;
	ip_out.open = on;
	lck_mtx_unlock(&ip_send_lock);
	if (!on) {
		ILOG("packets sent %u, refused for a full ring %u, not taken yet %u; received %u, of other muxes %u, commands %u, answered %u, "
		    "malformed %u, without a rule %u", sent, refused, waiting, ip.received, ip.foreign, ip.commands, ip.acks, ip.malformed,
		    ip.unrouted);
	}
}

uint32_t wuji_ipa_offset(void) {return ip.off;}
uint32_t wuji_ipa_loaded(void) {return mem_rd(IPA_MEM_LOADED) & 0xff;}
void wuji_ipa_with_modem(void) {ip.with_modem = true;}
void wuji_ipa_let_go(void) {ip.let_go = true;}

int
wuji_ipa_stop_modem(uint32_t limit_ms)
{
	const uint64_t t = mach_absolute_time();
	for (unsigned c = 0, tries = 0; c < GSI_MODEM_CHANNELS;) {
		uint32_t code = 0;
		wr(WinGsi, GSI_SCRATCH, rd(WinGsi, GSI_SCRATCH) & ~(7u << 5));
		wr(WinGsi, GSI_GENERIC_CMD, GSI_MODEM_STOP(c));
		for (unsigned us = 0; !(code = rd(WinGsi, GSI_SCRATCH) >> 5 & 7) && us < IP_GSI_US; us += 100) {
			delay(100);
		}
		if (code == GsiRetry && ++tries < 10 && ms_since(t) < limit_ms) {
			continue;
		}
		ILOG("the modem's channel %u: code %u", c, code);
		if ((code != GsiDone && code != GsiNotRunning) || ms_since(t) >= limit_ms) {
			gsi_trouble();
			return code ? EIO : ETIMEDOUT;
		}
		c++;
		tries = 0;
	}
	return 0;
}

int
wuji_ipa_watch(void)
{
	int err = smmu_faults();
	if (ip.look) {
		const uint32_t status = rd(WinGsi, GSI_STATUS);
		if ((status & 1) != ip.running) {
			ILOG("FAILED: gsi status %#x", status);
			err = EIO;
		}
	}
	if (ip.marked && mem_rd(0) != IPA_MARKER) {
		/* The marker is there for the microcontroller's start. Then the word is its own: told of once, no failure. */
		const bool taken = ip.let_go && wuji_ipa_loaded() == 1;
		ILOG("%smarker %#x", taken ? kEmpty : kFailed, mem_rd(0));
		ip.marked = !taken;
		err = taken ? err : EIO;
	}
	if (ip.ready) {
		for (unsigned i = 0; i < Channels; i++) {
			if (channel_state(&ipa_channels[i]) != GsiStarted) {
				ILOG("FAILED: channel %u state %u", ipa_channels[i].id, channel_state(&ipa_channels[i]));
				err = EIO;
			}
			if (ip.rings[i].broken) {
				ILOG("FAILED: channel %u: event %u is none of its own", ipa_channels[i].id, ip.rings[i].done);
				err = EIO;
			}
		}
	}
	if (ip.running && rd(WinGsi, GSI_ERROR_LOG) != ip.error_log) {
		gsi_trouble();
		err = EIO;
	}
	return err;
}

int
wuji_ipa_advance(enum ipa_stage to, uint32_t pause_ms)
{
	if (ip.stopped || ip.step == IPA_COUNT(kSteps) || kSteps[ip.step].stage > to) {
		return ip.stopped;
	}
	if (!ip.said) {
		ILOG("next: %s", kSteps[ip.step].name);
		ip.said = true;
		ip.said_at = mach_absolute_time();
		ip.ticket = ip.with_modem ? wuji_log_ask() : 0;
		return EINPROGRESS;
	}
	int err = wuji_ipa_watch();
	pause_ms = ip.with_modem && wuji_log_landed(ip.ticket) ? 0 : pause_ms;
	if (!err && ms_since(ip.said_at) < MAX(pause_ms, kSteps[ip.step].wait_ms)) {
		return EINPROGRESS;
	}
	err = err ? err : act(kSteps[ip.step].what, kSteps[ip.step].arg);
	if (err) {
		ILOG("STOPPED at \"%s\": %d", kSteps[ip.step].name, err);
		ip.stopped = err;
		return err;
	}
	ip.said = false;
	ip.step++;
	return EINPROGRESS;
}

/* ---- kern.wuji_ipa ---- */
static int
drive(enum ipa_stage to)
{
	int err;
	while ((err = wuji_ipa_advance(to, IP_PAUSE_MS)) == EINPROGRESS) {
		IOSleep(20);
	}
	return err;
}

/* Nothing done, everything looked at ten times a second and told of ten times in all. */
static int
idle(uint32_t ms)
{
	const uint64_t t = mach_absolute_time();
	uint32_t told = 0, gone;
	while ((gone = ms_since(t)) < ms) {
		const int err = wuji_ipa_watch();
		if (err) {
			return err;
		}
		if (gone >= told * (ms / 10)) {
			told++;
			ILOG("idle %u ms: shared-mem %#x, gsi status %#x, fsr %#x gfsr %#x", gone, rd(WinIpa, IPA_SHARED_MEM),
			    rd(WinGsi, GSI_STATUS), ip.context ? smmu_read(ip.context + 0x58) : 0, ip.context ? smmu_read(0x48) : 0);
		}
		IOSleep(100);
	}
	return wuji_ipa_watch();
}

static int
run(int value)
{
	lck_mtx_lock(&ip_lock);
	int err = ipa_gate_enter(&ip.gate, value);
	if (!err && (err = wuji_mpss_keep_off())) {
		ip.gate.busy = false;
	}
	lck_mtx_unlock(&ip_lock);
	if (err) {
		ILOG("kern.wuji_ipa=%d refused: %d", value, err);
		return err;
	}
	ILOG("BEGIN %d", value);
	switch (value) {
	case 1:
		ip.step = 0;
		ip.look = false;
		err = drive(IpaRead);
		err = err ? err : idle(10000);
		break;
	case 2:
		err = drive(IpaMapped);
		err = err ? err : idle(5000);
		err = err ? err : drive(IpaStarted);
		err = err ? err : idle(30000);
		break;
	default:
		err = drive(IpaReady);
		err = err ? err : idle(60000);
	}
	ip.stopped = err;                       /* also what the idle time showed: no step may follow it */
	ILOG("END %d: %d%s", value, err, err ? ". ALL STAYS AS IT IS, REFUSED UNTIL THE RESTART" : kEmpty);
	lck_mtx_lock(&ip_lock);
	ip.gate.busy = false;
	ip.gate.failed = err != 0;
	ip.gate.level = err ? ip.gate.level : (uint8_t)value;
	lck_mtx_unlock(&ip_lock);
	return err;
}

static int
ipa_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int value = 0;
	if (!req->newptr) {
		return EPERM;
	}
	const int err = SYSCTL_IN(req, &value, sizeof(value));
	return err ? err : run(value);
}

SYSCTL_DECL(_kern);
static struct sysctl_oid ipa_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_INT | CTLFLAG_WR | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = kOidName,
	.oid_handler = ipa_sysctl,
	.oid_fmt = kOidFmt,
	.oid_descr = kEmpty,
	.oid_version = SYSCTL_OID_VERSION,
};

/* LegacyDisplayProbe.cpp, once: switched off, nothing is registered, mapped or started. */
void
wuji_ipa_init(void)
{
	uint32_t on = 0;
	const bool given = PE_parse_boot_argn(kBootArg, &on, sizeof(on));
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
	if (!given || on) {
#else
	if (given && on == 1) {
#endif
		sysctl_register_oid(&ipa_oid);
		ILOG("kern.wuji_ipa is there: 1 reads, 2 loads the GSI's firmware, 3 sets all up");
	}
}
