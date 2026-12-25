/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji's key-press haptics, step 1, macOS only: two Awinic AW86937, left 0x5a (reset GPIO 216) and right 0x5b (215), alone on QUPv3 wrapper 1's
 * SE6. Without the boot-arg wuji-haptic=1 there is no kern.wuji_haptic, no thread and no access. With it, root alone:
 *   read         the state and every value last seen. The first read after a start or a sleep looks at the clocks, the engine and the pins, and writes nothing
 *   1, 2, 3      one tap, weak, medium, strong; returns at once, and a read waits for its end
 *   0            off until the tablet restarts
 * Never the boost converter, never a drive level above 28 of 127 (0.97 V at 4.45 V). The chip counts the half cycles of its resonance (CONT mode) and
 * stops by itself: 6 of drive, 4 of brake, 29 ms. A value that is not known to be good, a failed transfer, a chip that does not stop: both resets low,
 * and nothing more until the tablet restarts. Nothing is repaired, and nothing is tried again.
 * Sources: Awinic's AW8693X datasheet V1.7; wuji's Android devicetree and a capture of its driver; SE4 as the boot loader leaves it (WujiAudioI2c.c).
 */
#include <sys/param.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <pexpert/pexpert.h>
#include "GeniI2c.h"
#include "WujiAudio.h"
#include "WujiLog.h"                         /* IOLib.h, and with it the locks, the threads and the clock */
#include "WujiSleep.h"

extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
void wuji_haptic_init(void);                 /* LegacyDisplayProbe.cpp, once */
bool wuji_haptic_busy(void);                 /* WujiSleep.cpp */

/* Everything that is looked at, in this order. Known good is (value & mask) == good; a row that is not gives its name as the reason. */
enum { Vote, Branches, Source, Engine, Sda, Scl, ResetR, ResetL, Windows };
static const uint32_t windows[Windows] = {0x00152000, 0x00123000, 0x00118000, 0x00a98000, 0x0f138000, 0x0f139000, 0x0f1d7000, 0x0f1d8000};
enum { RstR = 4, RstRIo, RstL, RstLIo, Clocks, Rest = Clocks + 6 };        /* rows; any of the six from Clocks on off: an access to SE6 can hang the bus */
static const struct { char name[8]; uint8_t window; uint16_t offset; uint32_t mask, good; } rows[] = {
	{"sda", Sda, 0, 0x38, 0}, {"sda_io", Sda, 4, 0, 0}, {"scl", Scl, 0, 0x38, 0}, {"scl_io", Scl, 4, 0, 0},     /* still a GPIO, or SE6's (1) */
	{"rst_r", ResetR, 0, 0x3c, 0}, {"rst_rio", ResetR, 4, 0, 0}, {"rst_l", ResetL, 0, 0x3c, 0}, {"rst_lio", ResetL, 4, 0, 0},
	{"vote", Vote, 0x008, 0x103c0000, 0x103c0000}, {"core2x", Branches, 0x15c, 1u << 31, 0}, {"core", Branches, 0x148, 1u << 31, 0},
	{"m_ahb", Branches, 0x140, 1u << 31, 0}, {"s_ahb", Branches, 0x144, 1u << 31, 0}, {"se6", Source, 0x644, 1u << 31, 0},
	{"cfg", Source, 0x658, 0, 0}, {"dfs", Source, 0x668, 1, 1}, {"level0", Source, 0x670, 0x371e, 0}, {"sel", Engine, 0x7c, 7, 0},      /* 19.2 MHz */
	{"fw", Engine, GENI_FW_REVISION, 0xff00, GENI_PROTO_I2C << 8}, {"ifdis", Engine, GENI_IF_DISABLE, 1, 0}, {"status", Engine, 0x40, 0x1001, 0},
	{"div", Engine, GENI_CLK_CFG, ~0u, 0x11}, {"timing", Engine, GENI_SCL_COUNTERS, ~0u, 0x130ec62}, {"gsi", Engine, 0xe18, 0xf, 0},     /* SE4's, 196 kHz */
	{"dma", Engine, GENI_DMA_MODE, 0, 0}, {"txfifo", Engine, GENI_HW_PARAM_0, 0, 0}, {"rxfifo", Engine, GENI_HW_PARAM_1, 0, 0},
};
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

static const uint8_t address[2] = {0x5a, 0x5b};             /* left, right */
static const uint8_t levels[3] = {14, 20, 28};              /* 3 dB apart; 28 is the most there may be */
enum { SYSINT = 0x02, GO = 0x09, LEVEL1 = 0x1d, LEVEL2 = 0x1e, STATE = 0x3f, ID = 0x57 };
static const struct { uint8_t reg, mask, value; bool ours; } setup[] = {
	{STATE, 0x0f, 0, false}, {0x06, 0x60, 0, false}, {0x4c, 0x40, 0, false}, {0x18, 0xe0, 0, false},    /* standby, no boost: else it was not reset */
	{0x1f, 0xff, 4, true}, {0x20, 0xff, 2, true}, {0x21, 0xff, 4, true},                                /* half cycles: first, second level, brake */
	{0x22, 0x1f, 15, true}, {0x4e, 0x07, 2, true}, {0x08, 0x1f, 0x16, true},                            /* tracking margin, brake gain, CONT with the brake */
};

enum { Unchecked, Checked, Ready, Off, Look };              /* the states; and besides 0 to 3 this can be asked */
static const char *const states[] = {"unchecked", "checked", "ready", "off"};
static struct seen {                         /* now to driven: the worker's alone, without the lock, for it waits for the hardware */
	uint32_t value[COUNT(rows)];
	uint8_t chip, reg;                   /* the last transfer's */
	uint8_t during[2], after[2], irq[2]; /* STATE 2 ms after GO and at the end; SYSINT, which reading clears */
	uint16_t id[2];
	uint32_t plays, go_us, go_max_us, end_ms;
} now;
static vm_offset_t io[Windows];
static GeniI2c bus;
static bool driven;                          /* everything was good once: the pins and SE6 are ours */
LCK_GRP_DECLARE(haptic_grp, "wuji_haptic");
LCK_MTX_DECLARE(haptic_lock, &haptic_grp);   /* for h; nobody holds it during an access */
static struct {
	struct seen seen;
	unsigned state, asked;               /* asked: 1 to 3, Look, or 0; stays until it is over */
	bool off;                            /* has been asked for */
	uint64_t at;
	const char *why;
} h;

static uint64_t now_us(void) {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000;}
static uint32_t rd(unsigned window, uint32_t offset)
{
	const uint32_t v = *(volatile uint32_t *)(io[window] + offset);
	__asm__ volatile("dmb oshld" ::: "memory");
	return v;
}
static uint32_t se_read(__unused void *ctx, uint32_t reg) {return rd(Engine, reg);}
static void se_write(__unused void *ctx, uint32_t reg, uint32_t value)
{
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(io[Engine] + reg) = value;
	__asm__ volatile("dsb osh" ::: "memory");
}

/* These rows, read again: the first that is not good, or NULL */
static const char *look(unsigned from, unsigned to)
{
	const char *why = NULL;
	for (unsigned i = from; i < to; i++) {
		now.value[i] = rd(rows[i].window, rows[i].offset);
		if (!why && (now.value[i] & rows[i].mask) != rows[i].good) why = rows[i].name;
	}
	return why;
}
static const char *clocks(void) {return look(Clocks, Rest);}

/* Writes nothing. SE6 only behind its clocks. */
static const char *check(void)
{
	for (unsigned i = 0; i < Windows; i++)
		if (!io[i] && !(io[i] = ml_io_map_unmappable(windows[i], i == Engine ? 0x4000 : 0x1000, VM_WIMG_IO))) return "mapping";
	const char *const pins = look(0, Clocks), *const off = clocks(), *const rest = off ? off : look(Rest, COUNT(rows));
	return pins ? pins : rest;
}

/* One register: n 0 writes value, else n bytes are read, the first in bits 7:0 of bus.rx */
static const char *transfer(unsigned chip, uint8_t reg, unsigned n, uint8_t value)
{
	const char *why = clocks();
	int is = GeniPending;
	now.chip = bus.address = address[chip];
	now.reg = reg;
	if (why || (n ? geni_i2c_start_read_bytes(&bus, &reg, 1, n) : geni_i2c_start_write(&bus, reg, value))) return why ? why : "bus";
	for (unsigned i = 0; is == GeniPending && i < 500; i++) {        /* 0.2 ms as a rule. After 5 ms it is cancelled, once, with 5 ms for that */
		if (i == 250) (void)geni_i2c_timeout(&bus);
		delay(20);
		if ((why = clocks())) return why;
		is = geni_i2c_poll(&bus);
	}
	return is == GeniDone ? NULL : is == GeniPending || bus.error == GeniErrTimeout ? "timeout" : "no answer";
}

/* A register as it has to be: written if it is not, and is ours to write, then read back */
static const char *set(unsigned chip, uint8_t reg, uint8_t mask, uint8_t value, bool ours)
{
	const char *why = transfer(chip, reg, 1, 0);
	if (why || (bus.data & mask) == value) return why;
	if (!ours) return "not reset";
	why = transfer(chip, reg, 0, (uint8_t)((bus.data & ~mask) | value));
	if (!why) why = transfer(chip, reg, 1, 0);
	return why ? why : (bus.data & mask) == value ? NULL : "not taken";
}

static const char *both(uint8_t reg, uint8_t out[2])
{
	const char *why = NULL;
	for (unsigned c = 0; !why && c < 2; c++) {
		why = transfer(c, reg, 1, 0);
		out[c] = bus.data;
	}
	return why;
}

/* Both resets; are they there? */
static bool reset(bool high)
{
	driven = true;
	wuji_audio_gpio(216, 0, 0, 2, high);
	wuji_audio_gpio(215, 0, 0, 2, high);
	(void)look(0, Clocks);
	const uint32_t *const v = now.value, out = high ? 2 : 0;
	return (v[RstR] & v[RstL] & 0x200) && (v[RstRIo] & 2) == out && (v[RstLIo] & 2) == out;
}

static const char *open_chips(void)
{
	static const GeniIo se = {se_read, se_write, NULL};
	const char *why;
	wuji_audio_gpio(56, 1, 3, 2, -1);
	wuji_audio_gpio(57, 1, 3, 2, -1);
	for (unsigned high = 0; high < 2; high++) {
		if (!reset(high)) return "reset pins";
		IOSleep(high ? 5 : 2);               /* 4 at least before the first transfer; 0.1 */
	}
	if ((why = clocks())) return why;
	if (geni_i2c_prepare(&bus, &se, 0, NULL)) return "engine";
	for (unsigned c = 0; !why && c < 2; c++) {
		why = transfer(c, ID, 2, 0);
		now.id[c] = (uint16_t)((bus.rx & 0xff) << 8 | (bus.rx >> 8 & 0xff));
		if (!why && now.id[c] != 0x9370) why = "chip";
		for (unsigned i = 0; !why && i < COUNT(setup); i++) why = set(c, setup[i].reg, setup[i].mask, setup[i].value, setup[i].ours);
	}
	return why ? why : both(SYSINT, now.irq);    /* what the reset has left there */
}

static const char *play(uint8_t level, uint64_t asked)
{
	const char *why = NULL;
	for (unsigned c = 0; !why && c < 2; c++) {
		why = set(c, LEVEL1, 0xff, 0x80 | level, true);              /* bit 7: follows the resonance */
		if (!why) why = set(c, LEVEL2, 0x7f, level, true);
	}
	const uint64_t from = now_us();
	for (unsigned c = 0; !why && c < 2; c++) why = transfer(c, GO, 0, 1);
	if (why) return why;
	now.go_us = (uint32_t)(now_us() - asked);
	now.go_max_us = MAX(now.go_max_us, now.go_us);
	IOSleep(2);                                  /* 1 at least */
	why = both(STATE, now.during);
	for (unsigned n = 0; !why && (!n || ((now.after[0] | now.after[1]) & 0x0f)); n++) {
		IOSleep(n ? 3 : 31);                 /* 1 ms to start, 29.4 of tap; tracking may stretch it, but not to 60 */
		why = n < 10 ? both(STATE, now.after) : "does not stop";
	}
	now.end_ms = (uint32_t)((now_us() - from) / 1000);
	if (!why) why = both(SYSINT, now.irq);
	if (!why && ((now.irq[0] | now.irq[1]) & 0x26)) why = "voltage, current or heat";
	now.plays += !why;
	return why;
}

/* For good. The pins need no clocks; SE6 is left alone without them. */
static void end(const char *why)
{
	const bool low = !driven || reset(false);
	if (driven && !clocks()) {
		se_write(NULL, GENI_SE_IRQ_EN, se_read(NULL, GENI_SE_IRQ_EN) & ~GENI_SE_M_IRQ_EN);
		se_write(NULL, GENI_M_IRQ_CLEAR, ~0u);
	}
	WUJI_LOG("wuji haptic: off until the next start: %s (chip %#x, register %#x)%s\n", why, now.chip, now.reg, low ? "" : ". A RESET IS NOT LOW");
}

static bool under_way(void) {return h.state != Off && (h.asked || h.off);}       /* with the lock held */
static void worker(__unused void *arg, __unused wait_result_t wait)
{
	lck_mtx_lock(&haptic_lock);
	for (;;) {
		while (!under_way()) (void)lck_mtx_sleep(&haptic_lock, LCK_SLEEP_DEFAULT, &h, THREAD_UNINT);
		const unsigned asked = h.asked, state = h.state;
		const uint64_t at = h.at;
		lck_mtx_unlock(&haptic_lock);
		const char *why = asked ? check() : "asked for";
		if (!why && asked != Look && state != Ready) why = open_chips();
		if (!why && asked != Look) why = play(levels[asked - 1], at);
		if (why) end(why);
		lck_mtx_lock(&haptic_lock);
		h.state = why ? Off : asked == Look ? Checked : Ready;
		h.why = why;
		h.seen = now;
		h.asked = 0;
	}
}

static int haptic_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char text[768] = {0};
	unsigned what = Look;
	int err = 0;
	if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
	if (req->newptr) {
		err = req->newlen < 1 || req->newlen > 2 ? EINVAL : SYSCTL_IN(req, text, req->newlen);
		if (err || text[0] < '0' || text[0] > '3' || text[1]) return err ? err : EINVAL;
		what = (unsigned)(text[0] - '0');
	} else if (!req->oldptr) return SYSCTL_OUT(req, NULL, sizeof(text));
	lck_mtx_lock(&haptic_lock);
	if (!what) h.off = true;                     /* behind the tap that is under way, if any */
	else if (h.state == Off || h.off) err = ENXIO;
	else if (h.asked || wuji_sleep_holds()) err = EBUSY;
	else if (what != Look || h.state == Unchecked) {
		h.asked = what;
		h.at = now_us();
	}
	thread_wakeup(&h);
	if (req->newptr) {
		lck_mtx_unlock(&haptic_lock);
		return err;
	}
	for (unsigned i = 0; under_way() && i < 50; i++) {
		lck_mtx_unlock(&haptic_lock);
		IOSleep(10);
		lck_mtx_lock(&haptic_lock);
	}
	const struct seen *const s = &h.seen;
	size_t n = (size_t)scnprintf(text, sizeof(text), "state=%s why=%s last=%x:%x plays=%u id=%x,%x during=%x,%x after=%x,%x irq=%x,%x go_us=%u go_max_us=%u end_ms=%u",
	    under_way() ? "busy" : states[h.state], h.why ? h.why : "-", s->chip, s->reg, s->plays, s->id[0], s->id[1], s->during[0], s->during[1],
	    s->after[0], s->after[1], s->irq[0], s->irq[1], s->go_us, s->go_max_us, s->end_ms);
	for (unsigned i = 0; i < COUNT(rows); i++) n += (size_t)scnprintf(text + n, sizeof(text) - n, " %s=%x", rows[i].name, s->value[i]);
	lck_mtx_unlock(&haptic_lock);
	return SYSCTL_OUT(req, text, n + 1);
}

/* The machine's sleep, whose hold is up already. It never gets there without a no from here, so after it everything is looked at anew. */
bool wuji_haptic_busy(void)
{
	if (!lck_mtx_try_lock(&haptic_lock)) return true;
	const bool busy = under_way();
	if (!busy && h.state != Off) h.state = Unchecked;
	lck_mtx_unlock(&haptic_lock);
	return busy;
}

SYSCTL_DECL(_kern);
static struct sysctl_oid haptic_oid = {
	.oid_parent = &sysctl__kern_children, .oid_number = OID_AUTO, .oid_kind = CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = "wuji_haptic", .oid_handler = haptic_sysctl, .oid_fmt = "A", .oid_descr = "Key-press haptics: 1, 2, 3 a tap, 0 off; read the state",
	.oid_version = SYSCTL_OID_VERSION,
};

void wuji_haptic_init(void)
{
	uint32_t wanted = 0;
	thread_t thread;
	if (!PE_parse_boot_argn("wuji-haptic", &wanted, sizeof(wanted)) || wanted != 1 || kernel_thread_start(worker, NULL, &thread) != KERN_SUCCESS) return;
	thread_deallocate(thread);
	sysctl_register_oid(&haptic_oid);
}
