/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* WujiSe5.h. The registers and their order are WujiAudioI2c.c's, for the engine next to this one: 0x138/0x13c further on in the GCC, as that file
 * and pandora's pg_vote have them. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <libkern/OSAtomic.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <machine/machine_routines.h>
#include "WujiLog.h"
#include "WujiSe5.h"
#include "GeniI2c.h"
#include "Sm8850Platform/Sm8850GeniUart.h"

extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
extern void ml_io_unmap(vm_offset_t, vm_size_t);

enum {
	Pins, Vote, Branches, Engines, Engine, Windows,   /* the windows below */
	Se5Branch = 0x508, Se5Rcg = 0x518,
	VoteBits = 0xf << 18 | 1 << 27,
	GeniStatus = 0x40, GeniClkSel = 0x7c, GeniOutput = 0x24, GeniForceDefault = 0x20, GeniGating = 0x28, GeniLines = 0x908,
	GeniGsiEvents = 0xe18, GeniDmaGeneral = 0xe30,
	ClkCfg = 2 << 4 | 1, SclCounters = 5 << 20 | 11 << 10 | 22,   /* 400 kHz from 19.2 MHz */
};
static const struct { uint32_t at, size; } kWindow[Windows] __attribute__((section("__DATA_CONST,__const"))) = {
	{0x0f134000, 0x2000}, {0x00152000, 0x1000}, {0x00123000, 0x1000}, {0x00118000, 0x1000}, {0x00a94000, 0x4000}};
/* What a transfer (geni_i2c_prepare) and the set-up change. It goes back from the end: the interrupt enables last. */
static const uint16_t kKept[] __attribute__((section("__DATA_CONST,__const"))) = {GENI_SE_IRQ_EN, GENI_M_IRQ_EN, GENI_TX_WATERMARK, GENI_RX_WATERMARK, GENI_RX_RFR_WATERMARK,
	GENI_BYTE_GRAN, GENI_TX_PACK0, GENI_TX_PACK1, GENI_RX_PACK0, GENI_RX_PACK1, GENI_SCL_COUNTERS, GENI_CLK_CFG, GeniClkSel, GeniOutput, GeniDmaGeneral, GeniGating,
	GeniGsiEvents, GENI_DMA_MODE};

static IOLock *gBus;

static uint32_t
get(vm_offset_t b, uint32_t o)
{
	const uint32_t v = *(volatile uint32_t *)(b + o);
	__asm__ volatile ("dmb oshld" ::: "memory");
	return v;
}
static __attribute__((noinline)) void   /* the value in a register of its own: the hypervisor takes no store of the zero register */
put(vm_offset_t b, uint32_t o, uint32_t v)
{
	__asm__ volatile ("" : "+r"(v));
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(b + o) = v;
	__asm__ volatile ("dsb osh" ::: "memory");
}
static uint32_t engine_get(void *ctx, uint32_t reg) { return get((vm_offset_t)ctx, reg); }
static void engine_put(void *ctx, uint32_t reg, uint32_t value) { put((vm_offset_t)ctx, reg, value); }

static bool
branch(vm_offset_t page, uint32_t off)
{
	for (unsigned t = 0; t < 1000 && get(page, off) >> 31; t++) delay(10);
	return !(get(page, off) >> 31);
}
static bool clock_19m2(uint32_t cfg) { return !(cfg & 0x3700u) && (cfg & 0x1fu) <= 1; }
/* The clock level that is 19.2 MHz: of the engine's own table when it switches by itself (DFS), else its one source. -1: none. */
static int
level(vm_offset_t g)
{
	if (!(get(g, Se5Rcg + 0x14) & 1)) return clock_19m2(get(g, Se5Rcg + 4)) ? 0 : -1;
	for (int l = 0; l < 8; l++) if (clock_19m2(get(g, Se5Rcg + 0x1c + 4 * (uint32_t)l))) return l;
	return -1;
}

static int
transfer(GeniI2c *g, vm_offset_t se, const uint8_t *write, unsigned writes, uint8_t *read, unsigned reads)
{
	if (reads ? geni_i2c_start_read_bytes(g, write, writes, reads) : geni_i2c_start_write_bytes(g, write, writes)) return EBUSY;
	int r = GeniPending;
	for (unsigned stage = 0; stage < 3 && r == GeniPending; stage++) {
		for (unsigned i = 0; i < 1000 && r == GeniPending; i++) if ((r = geni_i2c_poll(g)) == GeniPending) delay(20);
		if (r == GeniPending) r = geni_i2c_timeout(g);   /* cancel, abort, give up */
	}
	if (r == GeniDone) {
		for (unsigned i = 0; i < reads; i++) read[i] = (uint8_t)(g->rx >> (8 * i));
		return 0;
	}
	/* The engine reports the end of a failed command a little later: not to the next one. */
	uint32_t late = get(se, GENI_M_IRQ_STATUS);
	for (unsigned t = 0; t < 50 && !((late | g->error_status) & GENI_M_CMD_DONE); t++) {
		delay(20);
		late |= get(se, GENI_M_IRQ_STATUS);
	}
	return g->error == GeniErrTimeout ? ETIMEDOUT : (g->error_status | late) & (1u << 10) ? ENOENT : EIO;   /* GP_IRQ_1: NACK */
}

/* *held: a command is still on the engine, which nothing ended. Then its clocks and its hands on the two lines stay as they are. */
static int
with_engine(const vm_offset_t *w, bool *held, uint8_t address, const uint8_t *write, unsigned writes, uint8_t *read, unsigned reads)
{
	static const uint16_t wrapper[] __attribute__((section("__DATA_CONST,__const"))) = {0x15c, 0x148, 0x140, 0x144};
	for (unsigned i = 0; i < 4; i++) if (!branch(w[Branches], wrapper[i])) return EIO;
	if (!branch(w[Engines], Se5Branch)) return EIO;
	const vm_offset_t se = w[Engine];
	if ((get(se, GENI_FW_REVISION) >> 8 & 0xff) != GENI_PROTO_I2C || (get(se, GENI_IF_DISABLE) & 1)) return ENODEV;
	if (get(se, GeniStatus) & 1) return EBUSY;
	if ((get(se, GeniLines) & 3) != 3) return ENXIO;
	uint32_t kept[sizeof kKept / sizeof *kKept];
	for (unsigned i = 0; i < sizeof kKept / sizeof *kKept; i++) kept[i] = get(se, kKept[i]);
	int error = 0;
	if (!(get(se, GENI_CLK_CFG) & 1) || !get(se, GENI_SCL_COUNTERS)) {   /* the boot loader has not used it */
		const int l = level(w[Engines]);
		if (l < 0) return EIO;
		put(se, GeniGating, get(se, GeniGating) | 0x7f);
		put(se, GeniDmaGeneral, get(se, GeniDmaGeneral) | 0xf);
		put(se, GeniOutput, 0x7f);
		put(se, GeniForceDefault, 1);
		put(se, GeniClkSel, (uint32_t)l);
		put(se, GENI_CLK_CFG, ClkCfg);
		put(se, GENI_SCL_COUNTERS, SclCounters);
	}
	put(se, GeniGsiEvents, 0);
	GeniI2c bus;
	const GeniIo io = {engine_get, engine_put, (void *)se};
	error = geni_i2c_prepare(&bus, &io, address, NULL) ? ENODEV : transfer(&bus, se, write, writes, read, reads);
	*held = error == ETIMEDOUT && (get(se, GeniStatus) & 1);
	if (*held) WUJI_LOG("wuji se5: the engine does not end its command: status %08x, the bus stays with it\n", get(se, GeniStatus));
	/* Nothing raises the line any more before the rest goes back. */
	put(se, GENI_M_IRQ_EN, 0);
	put(se, GENI_M_IRQ_CLEAR, 0xffffffffu);
	if (*held) return error;
	for (unsigned i = sizeof kKept / sizeof *kKept; i-- > 0;) put(se, kKept[i], kept[i]);
	return error;
}

int
wuji_se5_i2c(uint8_t address, const uint8_t *write, unsigned writes, uint8_t *read, unsigned reads)
{
	if (!write || !writes || writes > (reads ? 4 : 8) || reads > 4 || (reads && !read)) return EINVAL;
	IOLock *bus = __atomic_load_n(&gBus, __ATOMIC_ACQUIRE);
	if (!bus) {
		if (!(bus = IOLockAlloc())) return ENOMEM;
		if (!OSCompareAndSwapPtr(NULL, bus, &gBus)) { IOLockFree(bus); bus = gBus; }
	}
	IOLockLock(bus);
	vm_offset_t w[Windows];
	unsigned mapped = 0;
	for (; mapped < Windows; mapped++) if (!(w[mapped] = ml_io_map_unmappable(kWindow[mapped].at, kWindow[mapped].size, VM_WIMG_IO))) break;
	int error = mapped == Windows ? 0 : ENOMEM;
	if (!error) {
		volatile uint32_t *vote = (volatile uint32_t *)(w[Vote] + 8);
		const uint32_t before = get(w[Vote], 8);
		error = sm8850_gcc_update32(vote, 0, VoteBits) ? 0 : EIO;
		uint32_t pin[2];
		bool held = false;
		for (unsigned i = 0; i < 2; i++) {
			pin[i] = get(w[Pins], i * 0x1000);
			/* As the device tree has it for a bus in use: function 1, pull-up, 2 mA. GPIO is what it sleeps as. */
			if (!error && !(pin[i] >> 2 & 0xf)) put(w[Pins], i * 0x1000, (pin[i] & ~0x3ffu) | (pin[i] & 1u << 11 ? 1u << 12 : 0) | 1 << 2 | 3);
		}
		if (!error) delay(20);
		if (!error) error = with_engine(w, &held, address, write, writes, read, reads);
		for (unsigned i = 0; !held && i < 2; i++) if (get(w[Pins], i * 0x1000) != pin[i]) put(w[Pins], i * 0x1000, pin[i]);
		if (!held) (void)sm8850_gcc_update32(vote, VoteBits & ~before, 0);
	}
	while (mapped--) ml_io_unmap(w[mapped], kWindow[mapped].size);
	IOLockUnlock(bus);
	return error;
}
