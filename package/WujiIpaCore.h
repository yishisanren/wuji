/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* WujiIpa.c's logic without hardware, so the host tests run the same code: where everything lies, the register values, the rings, the
 * tables and the commands that give them to the IPA, the choice of SMMU slots, and who may run what.
 *
 * IPA 5.5 with GSI 5.0. Offsets and values are facts read out of these, none of their text is here:
 *   Android dataipa (sm8850) ipa_utils.c [IPA_5_5]: memory partition, endpoints, resource groups, QOS of the data channels
 *   Linux drivers/net/ipa: reg/ipa_reg-v5.5.c, reg/gsi_reg-v5.0.c, ipa_mem.c (the size check), ipa_cmd.c, ipa_table.c
 *   ios-hyper ipa.c, mpss.c (the same SoC under XNU): order, rings, endpoint values
 *   wuji's DT qcom,ipa@3e00000, ipa_gsi_region@99590000, gpu_microcode_region@9959a000
 * Where they differ and what was taken: docs/2026-12-23-cellular-exp4.md of the port's workspace. */
#ifndef WUJI_IPA_CORE_H
#define WUJI_IPA_CORE_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <sys/errno.h>

#define IPA_CONST __attribute__((section("__DATA_CONST,__const")))
#define IPA_COUNT(t) ((unsigned)(sizeof(t) / sizeof((t)[0])))

/* ---- registers ---- */
enum { WinIpa, WinGsi, WinMem, Windows };
static const struct {uint32_t pa, bytes;} ipa_windows[Windows] IPA_CONST = {
	{0x03f40000u, 0x4000u}, {0x03e04000u, 0x28000u}, {0x03f50000u, 0xb000u},
};
#define IPA_SHARED_MEM   0x5cu          /* 31:16 offset, 15:0 size of the memory, in 8 bytes */
#define IPA_ROUTE        0x54u
#define IPA_FLUSH        0x404u
#define IPA_ENDPOINT(ep) (0x1000u + 0x80u * (ep))
/* execution environment 0, the application processor's */
#define GSI_CHANNEL(c)   (0x14000u + 0x80u * (c))
#define GSI_EVENTS(e)    (0x1c000u + 0x80u * (e))
#define GSI_CH_BELL(c)   (0x24000u + 8u * (c))
#define GSI_EV_BELL(e)   (0x24800u + 8u * (e))
#define GSI_STATUS       0x25000u
#define GSI_CH_CMD       0x25008u
#define GSI_EV_CMD       0x25010u
#define GSI_HW_CHANNELS  0x25040u       /* 7:0 how many there are */
#define GSI_HW_EVENTS    0x25050u
#define GSI_CH_IRQ_CLEAR 0x25098u
#define GSI_EV_IRQ_CLEAR 0x250a4u
#define GSI_ERROR_LOG    0x25240u
/* a command for another environment's channel; its result in bits 7:5 of the scratch register */
#define GSI_GENERIC_CMD  0x25018u
#define GSI_SCRATCH      0x25400u
#define GSI_MODEM_STOP(c) (1u | (uint32_t)(c) << 5 | 1u << 13)
#define GSI_MODEM_CHANNELS 9u           /* 0 to 8 */
enum { GsiDone = 1, GsiNotRunning = 2, GsiRetry = 6 };
enum { GsiAllocate = 0, GsiStart = 1 };
enum { GsiAllocated = 1, GsiStarted = 2 };      /* context 0, bits 23:20 */

/* INTSET 1 (lines, not messages), every source masked: the rings are polled, neither SPI is registered. */
static const uint16_t gsi_irq_off[] IPA_CONST = {0x5088, 0x5094, 0x50a0, 0x5204, 0x50ac, 0x5210};   /* + 0x20000 */
static const uint16_t gsi_inter_irq_off[] IPA_CONST = {0xc01c, 0xc028};
#define GSI_INTSET 0x25220u

/* ---- the GSI's firmware: PAS 15 ---- */
#define IPA_PAS     15u
#define IPA_FW_PA   0x99590000ull
#define IPA_FW_SIZE 0xa000ull
_Static_assert(IPA_FW_PA + IPA_FW_SIZE == 0x9959a000ull, "right behind it is the GPU's microcode");

/* ---- the IPA's own memory (Android's ipa_5_5_mem_part); each region here has two canary words before it ---- */
#define IPA_MEM_FIRST   0x400u          /* below: the microcontroller's, but for its marker at 0 */
#define IPA_MEM_END     0x4518u
#define IPA_MARKER      0xabcdef01u
#define IPA_MEM_LOADED  0x30cu          /* its first byte: 1 once the microcontroller runs */
#define IPA_CANARY      0xdeadbeefu
enum { MemFilter4Hash = 0x408, MemFilter4 = 0x488, MemFilter6Hash = 0x508, MemFilter6 = 0x588, MemRoute4Hash = 0x608, MemRoute4 = 0x6a8,
	MemRoute6Hash = 0x748, MemRoute6 = 0x7e8, MemHeaders = 0x888, MemContexts = 0xcc0 };
#define IPA_FILTER_BYTES  0x48u         /* a bitmap and one entry for each of its endpoints */
#define IPA_ROUTE_BYTES   0x98u
#define IPA_HEADER_BYTES  0x420u        /* the modem's 0x240, ours 0x1e0 */
static const struct {uint16_t at, bytes;} ipa_regions[] IPA_CONST = {
	{MemFilter4Hash, 0x78}, {MemFilter4, 0x78}, {MemFilter6Hash, 0x78}, {MemFilter6, 0x78}, {MemRoute4Hash, 0x98}, {MemRoute4, 0x98},
	{MemRoute6Hash, 0x98}, {MemRoute6, 0x98}, {MemHeaders, IPA_HEADER_BYTES}, {MemContexts, 0xd20}, {0x19e8, 0x1488}, {0x2e78, 0x1648},
	{0x44c8, 0x50},
};

/* The memory as the hardware declares it, a size from an offset on (Linux ipa_mem_config): the offset, or -1 when not all of ours lies
 * in it and in our window. */
static inline int32_t
ipa_mem_offset(uint32_t shared)
{
	const uint32_t off = 8 * (shared >> 16), size = 8 * (shared & 0xffff);
	const uint32_t limit = off + size < ipa_windows[WinMem].bytes ? off + size : ipa_windows[WinMem].bytes;
	if (off + IPA_MEM_END > limit) {
		return -1;
	}
	for (unsigned i = 0; i < IPA_COUNT(ipa_regions); i++) {
		if (off + ipa_regions[i].at + ipa_regions[i].bytes > limit) {
			return -1;
		}
	}
	return (int32_t)off;
}

/* ---- the IPA's registers, group by group ---- */
enum ipa_group { GroupBus, GroupOrder, GroupRoute, GroupIdle, GroupTimers };
struct ipa_op {
	uint8_t group;
	bool passing;                   /* written over later in the group: not read back */
	bool in_memory;                 /* val is an offset in the IPA's memory */
	uint16_t reg;
	uint32_t mask, val;
};
static const struct ipa_op ipa_ops[] IPA_CONST = {
	{GroupBus, 0, 0, 0x70, 0xffffffffu, 0x8c},              /* writes at a time: 12 to DDR, 8 to PCIe */
	{GroupBus, 0, 0, 0x74, 0xffff00ffu, 0},                 /* reads: the hardware's own limit */
	{GroupOrder, 0, 0, 0x48, 0x180, 0x180},                 /* GSI_MULTI_INORDER_RD_DIS, _WR_DIS */
	{GroupRoute, 0, 1, 0x478, 0xffffffffu, MemContexts},    /* the modem's processing contexts */
	{GroupRoute, 0, 0, IPA_ROUTE, 0xffffffffu, 0x08001111u},/* what no rule takes, and fragments: endpoint 17, the header kept */
	{GroupIdle, 0, 0, 0x4a8, 0xffffffffu, 256},
	{GroupTimers, 1, 0, 0x4b0, 0xffffffffu, 0},             /* the divider off, the rest, the divider, and on again */
	{GroupTimers, 0, 0, 0x4ac, 0xffffffffu, 24u << 16 | 14u << 8},
	{GroupTimers, 0, 0, 0x4b4, 0xffffffffu, 3u | 4u << 3 | 5u << 6 | 5u << 9},      /* 100 us, 1 ms, 10 ms, 10 ms */
	{GroupTimers, 1, 0, 0x4b0, 0xffffffffu, 191},
	{GroupTimers, 0, 0, 0x4b0, 0xffffffffu, 1u << 31 | 191},
};
/* Resource limits by type and pair of groups: least and most of the pair's lower group, then of its upper one. */
#define IPA_PAIR(a, b, c, d) ((uint32_t)(a) | (uint32_t)(b) << 8 | (uint32_t)(c) << 16 | (uint32_t)(d) << 24)
#define IPA_TYPES 8u                    /* 5 of the source at 0x500, 3 of the destination at 0x600 */
#define IPA_LIMIT_REG(type, pair) (((type) < 5 ? 0x500u + 0x20u * (type) : 0x600u + 0x20u * ((type) - 5)) + 4u * (pair))
static const uint32_t ipa_limits[IPA_TYPES][4] IPA_CONST = {
	{IPA_PAIR(3, 9, 4, 10), 0, IPA_PAIR(1, 63, 0, 63), 0},                          /* packet contexts */
	{IPA_PAIR(9, 9, 12, 12), 0, IPA_PAIR(10, 10, 0, 0), 0},                         /* descriptor lists */
	{IPA_PAIR(9, 9, 24, 24), 0, IPA_PAIR(20, 20, 0, 0), 0},                         /* descriptor buffers */
	{IPA_PAIR(0, 63, 0, 63), IPA_PAIR(0, 63, 0, 63), IPA_PAIR(1, 63, 0, 63), 0},    /* HPS DMARs */
	{IPA_PAIR(22, 22, 16, 16), 0, IPA_PAIR(16, 16, 0, 0), 0},                       /* ACK entries */
	{IPA_PAIR(6, 6, 5, 5), 0, 0, IPA_PAIR(39, 39, 0, 0)},                           /* data sectors */
	{IPA_PAIR(0, 3, 0, 3), 0, 0, 0},                                                /* DPS DMARs */
	{IPA_PAIR(0, 63, 0, 63), 0, 0, 0},                                              /* ULSO segments */
};

/* ---- the memory the IPA reads and writes: one piece, seen by it at IPA_IOVA ---- */
#define IPA_IOVA        0x20000000u
#define IPA_ELEMENT     16u             /* a transfer element (TRE), an event */
#define IPA_SHORT_RING  16u
#define IPA_LONG_RING   64u
#define IPA_LAN_BUFFER  0x1000u
#define IPA_DATA_BUFFER 0x4000u         /* the IPA closes one at 12 KiB; a packet more has to fit */
#define IPA_OUT_BUFFER  0x800u          /* one packet with its QMAP header */
#define IPA_PAYLOAD     64u
enum {
	PoolCommandRing = 0x0000, PoolCommandEvents = 0x1000, PoolLanRing = 0x2000, PoolLanEvents = 0x3000, PoolOutRing = 0x4000,
	PoolOutEvents = 0x5000, PoolInRing = 0x6000, PoolInEvents = 0x7000, PoolTable = 0x8000, PoolZeroes = 0x9000, PoolPayloads = 0xa000,
	PoolLanBuffers = 0x10000, PoolInBuffers = 0x20000, PoolOutBuffers = 0x120000, PoolBytes = 0x140000,
};
#define IPA_FITS(from, bytes, next) _Static_assert((from) % 0x1000 == 0 && (from) + (bytes) <= (next), #from " runs into " #next)
IPA_FITS(PoolCommandRing, IPA_SHORT_RING * IPA_ELEMENT, PoolCommandEvents);
IPA_FITS(PoolCommandEvents, IPA_SHORT_RING * IPA_ELEMENT, PoolLanRing);
IPA_FITS(PoolLanRing, IPA_SHORT_RING * IPA_ELEMENT, PoolLanEvents);
IPA_FITS(PoolLanEvents, IPA_SHORT_RING * IPA_ELEMENT, PoolOutRing);
IPA_FITS(PoolOutRing, IPA_LONG_RING * IPA_ELEMENT, PoolOutEvents);
IPA_FITS(PoolOutEvents, IPA_LONG_RING * IPA_ELEMENT, PoolInRing);
IPA_FITS(PoolInRing, IPA_LONG_RING * IPA_ELEMENT, PoolInEvents);
IPA_FITS(PoolInEvents, IPA_LONG_RING * IPA_ELEMENT, PoolTable);
IPA_FITS(PoolTable, 16 + IPA_ROUTE_BYTES, PoolZeroes);
IPA_FITS(PoolZeroes, IPA_HEADER_BYTES, PoolPayloads);
IPA_FITS(PoolPayloads, IPA_SHORT_RING * IPA_PAYLOAD, PoolLanBuffers);
IPA_FITS(PoolLanBuffers, IPA_SHORT_RING * IPA_LAN_BUFFER, PoolInBuffers);
IPA_FITS(PoolInBuffers, IPA_LONG_RING * IPA_DATA_BUFFER, PoolOutBuffers);
IPA_FITS(PoolOutBuffers, IPA_LONG_RING * IPA_OUT_BUFFER, PoolBytes);
/* An address above it on this bus stops the storage (NX 0120). */
_Static_assert((uint64_t)IPA_IOVA + PoolBytes <= 0x40000000ull && PoolBytes >= 0x30000, "the IPA's DMA addresses");

/* ---- channels and endpoints ---- */
struct ipa_channel {
	uint8_t id, ring, endpoint, credits;    /* credits: TREs under way at most, the endpoint's TLV FIFO */
	uint8_t slots;
	bool out;                               /* towards the IPA */
	uint16_t buffer_bytes;                  /* of a receiving channel */
	uint32_t ring_at, events_at, buffers_at, qos;
};
enum { ChCommand, ChLan, ChOut, ChIn, Channels };
/* QOS: weight, 13:10 prefetch mode (1 escape buffer only, 2 smart), 23:16 its threshold, bit 24 doorbells in bytes. The commands' and
 * the LAN's are ios-hyper's and Linux's, the data channels' Android's own. */
static const struct ipa_channel ipa_channels[Channels] IPA_CONST = {
	{12, 0, 14, 20, IPA_SHORT_RING, true, 0, PoolCommandRing, PoolCommandEvents, 0, 1u << 24 | 15},
	{14, 1, 17, 9, IPA_SHORT_RING, false, IPA_LAN_BUFFER, PoolLanRing, PoolLanEvents, PoolLanBuffers, 1u << 24 | 1u << 10},
	{11, 2, 2, 25, IPA_LONG_RING, true, 0, PoolOutRing, PoolOutEvents, PoolOutBuffers, 1u << 24 | 3u << 16 | 2u << 10 | 1},
	{1, 3, 24, 9, IPA_LONG_RING, false, IPA_DATA_BUFFER, PoolInRing, PoolInEvents, PoolInBuffers, 1u << 24 | 3u << 16 | 2u << 10 | 1},
};
#define IPA_CHANNELS_NEEDED 15u         /* the highest number and one */

enum { EpCfg = 0x08, EpNat = 0x0c, EpHdr = 0x10, EpHdrExt = 0x14, EpMetadata = 0x18, EpMode = 0x20, EpAggr = 0x24, EpHolBlock = 0x2c,
	EpDeaggr = 0x34, EpGroup = 0x38, EpSeq = 0x3c, EpStatus = 0x40 };
struct ipa_endpoint_op {uint8_t channel, reg; uint32_t val;};
/* QMAP: 4 bytes before each packet, the mux id in byte 1, the length in bytes 2 and 3, big-endian. */
static const struct ipa_endpoint_op ipa_endpoint_ops[] IPA_CONST = {
	{ChCommand, EpCfg, 0}, {ChCommand, EpNat, 0}, {ChCommand, EpHdr, 0}, {ChCommand, EpHdrExt, 0},
	{ChCommand, EpMode, 3u | 17u << 4},                                     /* DMA, to the LAN's endpoint */
	{ChCommand, EpAggr, 0}, {ChCommand, EpDeaggr, 0}, {ChCommand, EpGroup, 0}, {ChCommand, EpSeq, 0}, {ChCommand, EpStatus, 0},
	{ChLan, EpCfg, 0}, {ChLan, EpNat, 0}, {ChLan, EpHdr, 0}, {ChLan, EpHdrExt, 0}, {ChLan, EpMetadata, 0}, {ChLan, EpAggr, 0},
	{ChLan, EpHolBlock, 0}, {ChLan, EpGroup, 0}, {ChLan, EpStatus, 0},
	{ChOut, EpCfg, 0}, {ChOut, EpNat, 0}, {ChOut, EpHdr, 1u << 6 | 4}, {ChOut, EpHdrExt, 1}, {ChOut, EpMode, 0},
	{ChOut, EpAggr, 6u << 2 | 2},                                           /* taken apart, QCMAP */
	{ChOut, EpDeaggr, 0}, {ChOut, EpGroup, 0}, {ChOut, EpSeq, 4}, {ChOut, EpStatus, 0},
	{ChIn, EpCfg, 0}, {ChIn, EpNat, 0}, {ChIn, EpHdr, 2u << 20 | 1u << 19 | 1u << 7 | 1u << 6 | 4}, {ChIn, EpHdrExt, 1u << 3 | 1u << 1 | 1},
	{ChIn, EpMetadata, 0xff000000u}, {ChIn, EpAggr, 1u << 23 | 5u << 12 | 12u << 5 | 4u << 2 | 1},  /* up to 12 KiB or 500 us */
	{ChIn, EpHolBlock, 0}, {ChIn, EpGroup, 1}, {ChIn, EpStatus, 0},
};

/* ---- what is written into that memory; whole aligned words, it is mapped uncached ---- */
#define TRE_TRANSFER 0x20200u           /* type, and an event when done */
#define TRE_COMMAND  0x30200u
static inline void
ipa_tre(volatile uint32_t *pool, uint32_t ring_at, uint32_t slot, uint32_t iova, uint32_t length_or_opcode, uint32_t flags)
{
	volatile uint32_t *t = pool + (ring_at + slot * IPA_ELEMENT) / 4;
	t[0] = iova;
	t[1] = 0;
	t[2] = length_or_opcode;
	t[3] = flags;
}

/* All of a receiving channel's slots but one: a write pointer back at the start would say "empty". */
static inline void
ipa_receive_fill(volatile uint32_t *pool, const struct ipa_channel *c)
{
	for (uint32_t i = 0; i + 1 < c->slots; i++) {
		ipa_tre(pool, c->ring_at, i, IPA_IOVA + c->buffers_at + i * c->buffer_bytes, c->buffer_bytes, TRE_TRANSFER);
	}
}

/* One rule of 8 zero bytes; the endpoints that filter; then the longest table's entries, all of them that rule. */
#define IPA_FILTERING 0x94e6u           /* endpoints 1, 2, 5, 6, 7, 10, 12, 15 */
static inline void
ipa_table_fill(volatile uint32_t *pool)
{
	volatile uint32_t *t = pool + PoolTable / 4;
	t[0] = t[1] = t[3] = 0;
	t[2] = IPA_FILTERING;
	for (uint32_t i = 0; i < IPA_ROUTE_BYTES / 8; i++) {
		t[4 + 2 * i] = IPA_IOVA + PoolTable;
		t[5 + 2 * i] = 0;
	}
}

#define IPA_COMMANDS 5u
static const struct {uint8_t opcode; uint16_t hashed, plain;} ipa_tables[IPA_COMMANDS - 1] IPA_CONST = {
	{0x7, MemRoute4Hash, MemRoute4}, {0x8, MemRoute6Hash, MemRoute6}, {0x3, MemFilter4Hash, MemFilter4}, {0x4, MemFilter6Hash, MemFilter6},
};
/* The n-th immediate command, its payload and its TRE: the four tables, then the headers. off: the IPA's memory. */
static inline void
ipa_command_fill(volatile uint32_t *pool, unsigned n, uint32_t off)
{
	volatile uint32_t *p = pool + (PoolPayloads + n * IPA_PAYLOAD) / 4;
	uint64_t w[3] = {IPA_IOVA + PoolZeroes, IPA_HEADER_BYTES | (uint64_t)(off + MemHeaders) << 12, 0};
	uint8_t opcode = 0x9;
	if (n < IPA_COMMANDS - 1) {
		const bool filter = n >= 2;
		const uint64_t bytes = filter ? IPA_FILTER_BYTES : IPA_ROUTE_BYTES;
		opcode = ipa_tables[n].opcode;
		w[0] = w[2] = IPA_IOVA + PoolTable + (filter ? 8 : 16);
		w[1] = bytes | (uint64_t)(off + ipa_tables[n].hashed) << 12 | bytes << 28 | (uint64_t)(off + ipa_tables[n].plain) << 40;
	}
	for (unsigned i = 0; i < 3; i++) {
		p[2 * i] = (uint32_t)w[i];
		p[2 * i + 1] = (uint32_t)(w[i] >> 32);
	}
	ipa_tre(pool, PoolCommandRing, n, IPA_IOVA + PoolPayloads + n * IPA_PAYLOAD, opcode, TRE_COMMAND);
}
_Static_assert(IPA_COMMANDS < IPA_SHORT_RING, "no command waits for a free slot");

/* The n-th event of the command ring: its code once it is the n-th command's (1 to 6 are ends of a transfer), else -1. */
static inline int
ipa_command_event(const volatile uint32_t *pool, unsigned n)
{
	const volatile uint32_t *e = pool + (PoolCommandEvents + n * IPA_ELEMENT) / 4;
	return e[0] == IPA_IOVA + PoolCommandRing + n * IPA_ELEMENT && !e[1] ? (int)(e[2] >> 24) : -1;
}

/* ---- the apps SMMU ---- */
#define IPA_STREAMS 2u
static const uint16_t ipa_streams[IPA_STREAMS] IPA_CONST = {0x4a0, 0x4a2};      /* DT: us, the microcontroller; no mask */
#define IPA_IS_STREAM(s) (((s) & 0x7fe0u) == 0x4a0u)            /* theirs and the others of the DT node */
#define IPA_IMEM_PA    0x14683000u      /* DT qcom,additional-mapping */
#define IPA_IMEM_BYTES 0x2000u
#define IPA_SMEM_PA    0x81d00000u      /* all of it: where the modem will put item 497 is not known */
#define IPA_SMEM_BYTES 0x200000u
#define IPA_LEAVES     ((IPA_IMEM_BYTES + PoolBytes + IPA_SMEM_BYTES) / 4096u)
#define IPA_TABLE_PAGES 7u              /* the root, two of level 2, four of level 3: SMEM begins in the middle of 2 MiB */

struct ipa_smmu_plan {
	unsigned found, slot[IPA_STREAMS];
	bool taken;                     /* somebody has a stream of ours */
	uint64_t used[4];               /* the banks valid slots point at */
};
static inline void
ipa_smmu_look(struct ipa_smmu_plan *p, unsigned slot, uint32_t smr, uint32_t s2cr)
{
	if (!(smr >> 31)) {
		if (p->found < IPA_STREAMS) {
			p->slot[p->found++] = slot;
		}
		return;
	}
	for (unsigned s = 0; s < IPA_STREAMS; s++) {
		p->taken |= !((smr ^ ipa_streams[s]) & ~(smr >> 16) & 0x7fff);
	}
	p->used[(s2cr & 255) / 64] |= 1ull << (s2cr & 63);
}

/* The leaf that maps iova in tables of `pages` pages at physical pa, 0: none. */
static inline uint64_t
ipa_smmu_leaf(const uint64_t *t, uint64_t pa, unsigned pages, uint32_t iova)
{
	uint64_t e = t[iova >> 30];
	for (unsigned shift = 21; shift >= 12; shift -= 9) {
		const uint64_t page = ((e & 0xfffffffff000ull) - pa) / 4096;
		if ((e & 3) != 3 || (e & 0xfffffffff000ull) < pa || page >= pages) {
			return 0;
		}
		e = t[page * 512 + (iova >> shift & 511)];
	}
	return (e & 3) == 3 ? e : 0;
}

/* ---- who may run what: one level up at a time, each once a boot, 1 again until 2 has run; nothing after a failure ---- */
struct ipa_gate {
	bool busy, failed;
	uint8_t level;                  /* the highest that passed */
};
static inline int
ipa_gate_enter(struct ipa_gate *g, int value)
{
	if (value < 1 || value > 3) {
		return EINVAL;
	}
	if (g->busy) {
		return EBUSY;
	}
	if (g->failed) {
		return EPERM;
	}
	if (value <= g->level && !(value == 1 && g->level == 1)) {
		return EALREADY;
	}
	if (value > g->level + 1) {
		return EAGAIN;
	}
	g->busy = true;
	return 0;
}
#endif
