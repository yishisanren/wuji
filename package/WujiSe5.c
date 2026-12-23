/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* WujiSe5.h: I2C by hand, about 65 kHz. A line is low while its pin's output, always 0, is enabled, and high by its pull-up otherwise. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <libkern/OSAtomic.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <machine/machine_routines.h>
#include "WujiSe5.h"

extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
extern void ml_io_unmap(vm_offset_t, vm_size_t);

/* TLMM: a page a pin, its control word and, 4 further on, bit 0 what the line is, bit 1 what an enabled output drives. */
enum { Pins = 0x0f134000, Data = 0, Clock = 0x1000, Level = 4, Function = 0xf << 2, Output = 1 << 9, HalfUs = 5 };
struct bus { vm_offset_t pins; uint32_t let[2]; };   /* let: the control words that let go of the line */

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

static bool high(const struct bus *b, uint32_t line) { return get(b->pins, line + Level) & 1; }
static void
drive(const struct bus *b, uint32_t line, bool up)
{
	put(b->pins, line, b->let[line / Clock] | (up ? 0 : Output));
	(void)get(b->pins, line);
	delay(HalfUs);
}
static bool   /* a chip may hold the clock low */
clock_up(const struct bus *b)
{
	drive(b, Clock, true);
	unsigned held = 0;
	while (!high(b, Clock) && held < 200) { delay(HalfUs); held++; }
	if (held) delay(HalfUs);   /* its high half begins when the chip lets go */
	return high(b, Clock);
}
/* One bit, the clock low before and after. *bit: sent, 1 also to receive; then what was on the line. */
static int
one(const struct bus *b, bool *bit)
{
	drive(b, Data, *bit);
	if (!clock_up(b)) return ETIMEDOUT;
	*bit = high(b, Data);
	drive(b, Clock, false);
	return 0;
}
static int
send(const struct bus *b, uint8_t byte)
{
	for (unsigned i = 8; i-- > 0;) {
		bool bit = byte >> i & 1;
		const bool sent = bit;
		const int error = one(b, &bit);
		if (error) return error;
		if (bit != sent) return EBUSY;   /* somebody else is sending */
	}
	bool refused = true;
	const int error = one(b, &refused);
	return error ? error : refused ? ENOENT : 0;
}
static int
receive(const struct bus *b, uint8_t *byte, bool more)
{
	uint8_t v = 0;
	for (unsigned i = 0; i < 8; i++) {
		bool bit = true;
		const int error = one(b, &bit);
		if (error) return error;
		v = (uint8_t)(v << 1 | bit);
	}
	*byte = v;
	bool last = !more;
	return one(b, &last);
}
static int   /* both lines high, or the clock low and any data */
start(const struct bus *b)
{
	drive(b, Data, true);
	if (!clock_up(b)) return ETIMEDOUT;
	if (!high(b, Data)) return EBUSY;
	drive(b, Data, false);
	drive(b, Clock, false);
	return 0;
}
static int
transfer(const struct bus *b, uint8_t address, const uint8_t *write, unsigned writes, uint8_t *read, unsigned reads)
{
	int error = start(b);
	if (!error) error = send(b, (uint8_t)(address << 1));
	for (unsigned i = 0; !error && i < writes; i++) error = send(b, write[i]);
	if (!error && reads && !(error = start(b))) error = send(b, (uint8_t)(address << 1 | 1));
	for (unsigned i = 0; !error && i < reads; i++) error = receive(b, &read[i], i + 1 < reads);
	if (error != EBUSY) {   /* the stop; not into what somebody else sends */
		drive(b, Data, false);
		if (!clock_up(b) && !error) error = ETIMEDOUT;
		drive(b, Data, true);
	}
	drive(b, Data, true);
	drive(b, Clock, true);
	return error;
}

int
wuji_se5_i2c(uint8_t address, const uint8_t *write, unsigned writes, uint8_t *read, unsigned reads)
{
	if (!write || !writes || writes > (reads ? 4 : 8) || reads > 4 || (reads && !read)) return EINVAL;
	IOLock *lock = __atomic_load_n(&gBus, __ATOMIC_ACQUIRE);
	if (!lock) {
		if (!(lock = IOLockAlloc())) return ENOMEM;
		if (!OSCompareAndSwapPtr(NULL, lock, &gBus)) { IOLockFree(lock); lock = gBus; }
	}
	struct bus b = {ml_io_map_unmappable(Pins, 2 * Clock, VM_WIMG_IO), {0, 0}};
	if (!b.pins) return ENOMEM;
	IOLockLock(lock);
	uint32_t was[2], level[2];
	bool engine = true;
	for (unsigned i = 0; i < 2; i++) {
		was[i] = get(b.pins, i * Clock);
		level[i] = get(b.pins, i * Clock + Level);
		engine = engine && was[i] & Function;
		/* GPIO, 2 mA, the pull-up for I2C (the device tree's qcom,i2c_pull); bit 12: a pin that two can own is this side's (bit 11). */
		b.let[i] = (was[i] & ~0x33ffu) | (was[i] & 1u << 11 ? 1u << 12 : 0) | 1 << 13 | 3;
	}
	/* With the pins at the engine, whoever runs that may be at it: then the lines move within this time. */
	int error = 0;
	for (unsigned t = 0; engine && !error && t < 40; t++, delay(HalfUs)) if (!high(&b, Data) || !high(&b, Clock)) error = EBUSY;
	if (!error) {
		for (unsigned i = 0; i < 2; i++) {
			put(b.pins, i * Clock, b.let[i]);
			put(b.pins, i * Clock + Level, level[i] & ~2u);
		}
		delay(20);
		error = high(&b, Data) && high(&b, Clock) ? transfer(&b, address, write, writes, read, reads) : ENXIO;
		for (unsigned i = 2; i-- > 0;) {   /* the clock first: the other way round is a start, if the lines fall */
			put(b.pins, i * Clock + Level, level[i]);
			put(b.pins, i * Clock, was[i]);
		}
	}
	IOLockUnlock(lock);
	ml_io_unmap(b.pins, 2 * Clock);
	return error;
}
