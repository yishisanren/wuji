/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji's torch: the yellow one of the rear flash LEDs, channels 0 and 3 of the PMH0101's flash block, macOS only. kern.wuji_torch: anybody
 * reads, which writes no register; root writes:
 *   pulse MA   one light that the hardware's timer has to end after 1.28 s, never triggered again; the software's off comes at 3 s, late enough to
 *              be told from the timer's by eye
 *   on MA      triggered again every half second, for 10 s at most
 *   off
 * MA: both channels together, 10 to 100, rounded down to steps of 10. Once off, it stays off for as long as it was on.
 * Boot-arg wuji-torch=1: a lamp found on at boot is switched off, its registers in the log before. Without it, and until somebody writes, no
 * register is written, by a restart or a panic neither.
 *
 * Light begins in fire() alone, which reads the status, the resolution, both currents and the timers back before every trigger. Should both
 * resolution bits be lost after that, 100 mA become 250. From before the first register is written until both switches were written and read as
 * off, the machine does not sleep.
 *
 * Sources: wuji's Android devicetree (led-controller@ee00); the register facts as in Linux drivers/leds/flash/leds-qcom-flash.c (no code of it);
 * the order of switching off from UniXNU-OPPO 0.5.1 Opd2515Flash.cpp. Steps on the tablet: docs/2026-12-24-torch-step1.md of the port's workspace.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <mach/mach_time.h>
#include <machine/machine_routines.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "BootResetCore.h"
#include "WujiLog.h"
#include "WujiSleep.h"

int wuji_spmi_open(uint32_t ppid, volatile uint32_t **read, volatile uint32_t **write, uint32_t *owner, uint32_t *claims);   /* ButtonProbe.cpp */
bool wuji_display_lit(void);                 /* WujiDisplayStandby.cpp */
void wuji_torch_init(void);                  /* LegacyDisplayProbe.cpp, once */
bool wuji_torch_busy(void);                  /* WujiSleep.cpp */
void wuji_torch_kill(void);                  /* BootReset.c, BootLog.c */

#define PPID      0x1eeu                     /* SID 1, 0xee00 */
enum { TYPE = 0x04, SUBTYPE = 0x05, STATUS1 = 0x06, STATUS2 = 0x07, STATUS3 = 0x09, TIMER = 0x3e, CURRENT = 0x42, MODULE = 0x46,
       RESOLUTION = 0x49, SELECT = 0x4a, STROBE = 0x4e };
enum { A = 0, B = 3 };                       /* the two channels in parallel */
#define OURS      0x09u                      /* their bits in RESOLUTION and STROBE */
#define CHANNELS  0x0fu
#define MODULE_ON 0x80u
#define TIMED_OUT 0x41u                      /* STATUS3, theirs */

#define MIN_MA    10u
#define MAX_MA    100u                       /* a code of 9 at most, 250 mA with both resolution bits lost */
#define MS        1000000ull
#define PULSE_NS  (3000 * MS)
#define STEADY_NS (10000 * MS)               /* shortcut: 10 s, longer once the temperature at the LED has been measured */
#define RENEW_NS  (500 * MS)
#define TIMER_NS  (1400 * MS)                /* no trigger later than this before the end: the hardware's timer is over by then too */
#define WATCH_MS  100u
#define TEXT      320u

static struct step { uint8_t reg, mask, value; } steps[] = {        /* in this order, each read back before the next */
	{RESOLUTION, OURS, OURS},            /* 5 mA a step, else 12.5 */
	{CURRENT + A, 0x7f, 0}, {CURRENT + B, 0x7f, 0},
	{TIMER + A, 0xff, 0xff}, {TIMER + B, 0xff, 0xff},           /* on, 1.28 s */
	{SELECT + A, 0x7f, 0x01}, {SELECT + B, 0x7f, 0x01},         /* by software */
	{MODULE, MODULE_ON, MODULE_ON},
};
#define STEPS (sizeof(steps) / sizeof(steps[0]))

enum { Off, Found, Lit, Stuck };             /* Found: on, and not by us; Lit: may be lit; Stuck: could not be read as off. From Lit on it is ours to write */
static const char *const states[] = {"off", "FOUND ON", "lit", "NOT KNOWN TO BE OFF"};
static const char other_chip[] = "REFUSED: another chip";
static struct {
	volatile uint32_t *rd, *wr;          /* the arbiter's channels, mapped for good; no wr: not ours to write */
	uint32_t owner, claims;
	const char *refused;                 /* why nothing is written in this boot, NULL: it is the chip we know, and ours */
	bool known;                          /* the chip has been read */
	bool used, asked;                    /* somebody has read or written kern.wuji_torch, or wuji-torch=1; the sleep has asked */
	bool ready;                          /* the thread that watches */
	bool steady;
	uint8_t timer;                       /* the timer's bits so far */
	unsigned state, ma, retries;
	uint64_t on_at, fired_at, until, rest;
	const char *why;                     /* the last off's */
} t = {.why = "-"};
static unsigned dead;                        /* a restart or a panic: nothing but wuji_torch_kill writes any more */
LCK_GRP_DECLARE(torch_grp, "wuji_torch");
LCK_MTX_DECLARE(torch_lock, &torch_grp);     /* for everything but dead and what wuji_torch_kill reads */

static uint64_t
now_ns(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}

/* ---- registers: a read that failed is sent again, as ButtonProbe.cpp does; a write is not, the world may have changed ---- */
static int
get(uint8_t reg, uint8_t *value)
{
	static const struct br_arbiter ours;
	int rc = 0;
	for (unsigned n = 0; n < 3; n++) {
		rc = br_read8(t.rd, &ours, 0, reg, value);
		if (rc != 2) {
			break;
		}
	}
	return rc ? EIO : 0;
}

static void
store(uint8_t reg, uint8_t value)
{
	t.wr[BR_WDATA0 / 4] = value;
	t.wr[BR_CMD / 4] = br_cmd(BR_OP_EXT_WRITEL, reg, 0);
}

static int
put(uint8_t reg, uint8_t value)
{
	/* No interrupt between the look at "dead" and the store: wuji_torch_kill, on another core, waits longer than that. */
	const boolean_t on = ml_set_interrupts_enabled(FALSE);
	const bool go = !__atomic_load_n(&dead, __ATOMIC_SEQ_CST);
	if (go) {
		store(reg, value);
	}
	ml_set_interrupts_enabled(on);
	return go && !br_wait(t.wr) ? 0 : EIO;
}

static int
set(uint8_t reg, uint8_t mask, uint8_t value)
{
	uint8_t was = 0, is = 0;
	int err = get(reg, &was);
	err = err ? err : put(reg, (uint8_t)((was & ~mask) | value));
	err = err ? err : get(reg, &is);
	err = err ? err : (is & mask) != value ? EIO : 0;
	if (err) {
		WUJI_LOG("wuji torch: %#x: bits %#x to %#x: was %#x, reads %#x: %d\n", reg, mask, value, was, is, err);
	}
	return err;
}

static size_t
describe(char *text, size_t size)
{
	static const uint8_t regs[] = {TYPE, SUBTYPE, STATUS1, STATUS2, STATUS3, TIMER, TIMER + 1, TIMER + 2, TIMER + 3, CURRENT, CURRENT + 1, CURRENT + 2,
		CURRENT + 3, MODULE, RESOLUTION, SELECT, SELECT + 1, SELECT + 2, SELECT + 3, STROBE, 0x78, 0x7a, 0xed};     /* the last three: thermal limits, clamp */
	size_t n = (size_t)scnprintf(text, size, "%s, %u mA, last off: %s; %s; owner %u, channels %u; registers",
	    states[t.state], t.state < Lit ? 0 : t.ma, t.why, t.refused ? t.refused : t.known ? "chip ok" : "CHIP NOT READ", t.owner, t.claims);
	for (unsigned i = 0; i < sizeof(regs); i++) {
		uint8_t v;
		n += (size_t)(get(regs[i], &v) ? scnprintf(text + n, size - n, " %02x=??", regs[i]) : scnprintf(text + n, size - n, " %02x=%02x", regs[i], v));
	}
	return n;
}

/*
 * Reads only, the two switches every time. 0: t.refused says whether the chip may be written, and the state what the switches say, unless it is
 * ours; an error: not known.
 */
static int
look(void)
{
	uint8_t type = 0, subtype = 0, module, strobe;
	char text[TEXT];
	if (!t.rd) {
		const int rc = wuji_spmi_open(PPID, &t.rd, &t.wr, &t.owner, &t.claims);
		if (rc) {
			return rc == -1 ? EAGAIN : ENXIO;
		}
	}
	if (t.refused == other_chip) {
		return 0;
	}
	if ((!t.known && (get(TYPE, &type) || get(SUBTYPE, &subtype))) || get(MODULE, &module) || get(STROBE, &strobe)) {
		return EIO;
	}
	const bool first = !t.known;
	if (first) {
		t.refused = type != 0x18 || subtype != 0x07 ? other_chip : t.owner ? "REFUSED: not ours to write" : t.claims != 1 ? "REFUSED: more than one channel" : NULL;
		t.known = true;
	}
	if (!t.refused && (strobe & CHANNELS & ~OURS)) {
		t.refused = "REFUSED: another lamp is on";
	}
	const unsigned was = t.state;
	if (was < Lit && t.refused != other_chip) {
		t.state = (strobe & CHANNELS) && (module & MODULE_ON) ? Found : Off;
	}
	if (first || t.state != was) {
		(void)describe(text, sizeof(text));
		WUJI_LOG("wuji torch: %s\n", text);
	}
	return 0;
}

/* ---- light ---- */
static const char *
forbidden(void)
{
	return __atomic_load_n(&dead, __ATOMIC_SEQ_CST) ? "restart" : wuji_sleep_holds() ? "sleep" : !wuji_display_lit() ? "screen" : NULL;
}

static const char *
fault(uint8_t *timer)
{
	uint8_t s1, s2, s3;
	if (get(STATUS1, &s1) || get(STATUS2, &s2) || get(STATUS3, &s3)) {
		return "status not read";
	}
	*timer = s3 & TIMED_OUT;
	return s1 & 0xc3 ? "short or open" : s2 & 0x70 ? "too hot" : s2 & 0x0e ? "too much current" : s2 & 0x01 ? "voltage too low" : NULL;
}

/* The one trigger, the first and every one after it. NULL, or why not; the caller switches off then. */
static const char *
fire(bool again)
{
	uint8_t v, timer = 0;
	const char *why = again && set(STROBE, CHANNELS, 0) ? "trigger" : fault(&timer);      /* dark first: what is lost from here on is lost in the dark */
	if (!why && t.steady && timer) {
		why = "timer";
	}
	for (unsigned i = 0; !why && i < STEPS; i++) {
		if (get(steps[i].reg, &v) || (v & steps[i].mask) != steps[i].value) {
			why = "setup lost";
		}
	}
	t.timer = timer;
	t.fired_at = now_ns();
	why = why ? why : t.fired_at + TIMER_NS > t.until ? "time" : forbidden();
	return why ? why : put(STROBE, OURS) || get(STROBE, &v) || (v & CHANNELS) != OURS ? "trigger" : NULL;
}

/* 0: both switches were written and read as off. Else the state is Stuck: nothing is lit any more, and the thread tries again, which is why == NULL. */
static int
off(const char *why)
{
	uint8_t strobe = 0xff, module = 0xff;
	bool dark = false;
	unsigned n = 0;
	t.retries = why ? 50 : t.retries - 1;
	t.why = why ? why : t.why;
	__atomic_store_n(&t.state, Stuck, __ATOMIC_SEQ_CST);          /* before the first store, for wuji_torch_kill */
	for (; !dark && n < 3; n++) {        /* each write whatever became of the one before */
		int failed = put(STROBE, 0);
		failed |= put(MODULE, 0);
		dark = !get(STROBE, &strobe) && !get(MODULE, &module) && !failed && !(strobe & CHANNELS) && !(module & MODULE_ON);
	}
	int left = put(CURRENT + A, 0);
	left |= put(CURRENT + B, 0);
	if (dark || why || !t.retries) {
		WUJI_LOG("wuji torch: %s (%s), %u ms after the first light, tried %u times, strobe %#x, module %#x%s\n", dark ? "off" : why ? "DOES NOT GO OFF" :
		    "STILL NOT OFF, given up: write off, or restart", t.why, t.on_at ? (uint32_t)((now_ns() - t.on_at) / MS) : 0, n, strobe, module,
		    left ? ", the currents were not cleared" : "");
	}
	if (!dark) {
		return EIO;
	}
	if (t.on_at) {
		const uint64_t now = now_ns();
		t.rest = now + (now - t.on_at);
		t.on_at = 0;
	}
	__atomic_store_n(&t.state, Off, __ATOMIC_SEQ_CST);
	return 0;
}

static int
light(unsigned ma, bool steady)
{
	const char *why = NULL;
	const uint64_t now = now_ns();
	if (ma < MIN_MA || ma > MAX_MA) {
		return EINVAL;
	}
	if (t.state != Off || forbidden()) {
		return EBUSY;
	}
	if (!t.ready || now < t.rest) {
		return EAGAIN;
	}
	t.ma = ma / 10 * 10;
	t.steady = steady;
	t.on_at = now;
	t.until = now + (steady ? STEADY_NS : PULSE_NS);
	steps[1].value = steps[2].value = (uint8_t)(ma / 10 - 1);     /* half of it each, 5 mA a step, 0 is the first */
	__atomic_store_n(&t.state, Lit, __ATOMIC_SEQ_CST);            /* before the first store, for wuji_torch_kill */
	if (set(STROBE, CHANNELS, 0) || set(MODULE, MODULE_ON, 0)) {
		why = "not off before";
	}
	for (unsigned i = 0; !why && i < STEPS; i++) {
		if (set(steps[i].reg, steps[i].mask, steps[i].value)) {
			why = "setup";
		}
	}
	why = why ? why : fire(false);
	if (why) {
		(void)off(why);
		return EIO;
	}
	WUJI_LOG("wuji torch: %u mA, %s\n", t.ma, steady ? "renewed" : "one pulse");
	return 0;
}

/* Every 100 ms while it is ours and not off. */
static void
watch(void)
{
	uint8_t timer = 0;
	if (t.state == Stuck) {
		(void)off(NULL);
		return;
	}
	const char *why = fault(&timer);
	const uint64_t now = now_ns();
	if (timer & ~t.timer) {
		WUJI_LOG("wuji torch: the hardware's timer: bits %#x, 0x1 and 0x40 are ours, seen %u ms after the last trigger\n", timer, (uint32_t)((now - t.fired_at) / MS));
		t.timer |= timer;
	}
	why = why ? why : forbidden();
	why = why ? why : now >= t.until ? "time" : t.steady && timer ? "timer" : NULL;
	if (!why && t.steady && now - t.fired_at >= RENEW_NS && now + TIMER_NS <= t.until) {
		why = fire(true);
	}
	if (why) {
		(void)off(why);
	}
}

/* From boot on, so that no light has to wait for somebody who watches it. arg: wuji-torch=1; the arbiter is mapped by the buttons' thread, a little later. */
static void
watcher(void *arg, __unused wait_result_t wait)
{
	int err = EAGAIN;
	thread_set_thread_name(current_thread(), "wuji torch");
	lck_mtx_lock(&torch_lock);
	for (unsigned n = 0; arg && n < 300 && (err = look()); n++) {
		lck_mtx_unlock(&torch_lock);
		IOSleep(200);
		lck_mtx_lock(&torch_lock);
	}
	if (!err && !t.refused && t.state == Found) {
		(void)off("boot");
	}
	t.ready = true;
	for (;;) {
		if (t.state < Lit || (t.state == Stuck && !t.retries)) {
			(void)lck_mtx_sleep(&torch_lock, LCK_SLEEP_DEFAULT, &t, THREAD_UNINT);
			continue;
		}
		uint64_t until;
		clock_interval_to_deadline(WATCH_MS, 1000 * 1000, &until);
		(void)lck_mtx_sleep_deadline(&torch_lock, LCK_SLEEP_DEFAULT, &t, THREAD_UNINT, until);
		if (t.state >= Lit) {
			watch();
		}
	}
}

static int
number(const char *p, unsigned *out)
{
	unsigned v = 0;
	const char *const from = p;
	for (; *p >= '0' && *p <= '9' && p < from + 4; p++) {
		v = v * 10 + (unsigned)(*p - '0');
	}
	*out = v;
	return *p || p == from ? EINVAL : 0;
}

/* With the lock held. */
static int
command(const char *text)
{
	const bool pulse = !strncmp(text, "pulse ", 6), dark = !strncmp(text, "off", 4);
	unsigned ma;
	if (dark && t.state >= Lit) {
		return off("asked");                 /* ours: whatever else can or cannot be read */
	}
	const int err = look();
	if (err || t.refused) {
		return err ? err : ENOTSUP;
	}
	if (dark) {
		return off("asked");
	}
	if ((!pulse && strncmp(text, "on ", 3)) || number(text + (pulse ? 6 : 3), &ma)) {
		return EINVAL;
	}
	return light(ma, !pulse);
}

static int
torch_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char text[TEXT] = {0};
	int err;
	if (req->newptr) {
		if (req->newlen >= 16) {
			return EINVAL;
		}
		err = SYSCTL_IN(req, text, req->newlen);
		if (err) {
			return err;
		}
		lck_mtx_lock(&torch_lock);
		t.used = true;
		err = command(text);
		thread_wakeup(&t);
		lck_mtx_unlock(&torch_lock);
		return err;
	}
	if (!req->oldptr) {
		return SYSCTL_OUT(req, NULL, sizeof(text));
	}
	lck_mtx_lock(&torch_lock);
	t.used = true;
	err = look();
	err = t.rd ? 0 : err;                        /* what cannot be read is ?? in the text */
	const size_t n = err ? 0 : describe(text, sizeof(text));
	lck_mtx_unlock(&torch_lock);
	return err ? err : SYSCTL_OUT(req, text, n + 1);
}

/* ---- the others ---- */
/*
 * The machine's sleep. Somebody at the lamp, or a lamp that is on: busy. Once anybody has used the switch, the lamp's own switches are read each
 * time, and busy too if they cannot be. Never used: read once, and what cannot be read is no torch.
 */
bool
wuji_torch_busy(void)
{
	int err = 0;
	if (!lck_mtx_try_lock(&torch_lock)) {
		return true;
	}
	if (t.state < Lit && (t.used || !t.asked)) {
		err = look();
		if (err && !t.used) {
			WUJI_LOG("wuji torch: not read before the sleep (%d), taken for none\n", err);
		}
	}
	t.asked = true;
	const bool busy = t.state != Off || (err && t.used);
	lck_mtx_unlock(&torch_lock);
	return busy;
}

/*
 * A restart, the power off or a panic: any context, interrupts masked or not, the other cores perhaps still running. No lock, no memory, no
 * mapping. Two writes and two reads a round, at most three rounds, each command waited for 100000 looks at most.
 */
void
wuji_torch_kill(void)
{
	static const struct br_arbiter ours;
	uint8_t strobe, module;
	__atomic_store_n(&dead, 1, __ATOMIC_SEQ_CST);        /* no other core stores from here on, but for one that has just looked */
	if (__atomic_load_n(&t.state, __ATOMIC_SEQ_CST) < Lit) {
		return;                                      /* not ours to write, or off */
	}
	for (unsigned n = 0; n < 3; n++) {
		store(STROBE, 0);
		int failed = br_wait(t.wr);
		store(MODULE, 0);
		failed |= br_wait(t.wr);
		IODelay(50);                                 /* and that one's store is in by now */
		if (!failed && !br_read8(t.rd, &ours, 0, STROBE, &strobe) && !br_read8(t.rd, &ours, 0, MODULE, &module) && !(strobe & CHANNELS) && !(module & MODULE_ON)) {
			return;
		}
	}
}

SYSCTL_DECL(_kern);
static struct sysctl_oid torch_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = "wuji_torch",
	.oid_handler = torch_sysctl,
	.oid_fmt = "A",
	.oid_descr = "Rear flash LED: pulse MA, on MA, off; read the state",
	.oid_version = SYSCTL_OID_VERSION,
};

void
wuji_torch_init(void)
{
	uint32_t clear = 0;
	thread_t thread;
	t.used = PE_parse_boot_argn("wuji-torch", &clear, sizeof(clear)) && clear == 1;
	if (kernel_thread_start(watcher, t.used ? &t : NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		WUJI_LOG("wuji torch: NOBODY WATCHES IT, so it is never lit, and an off that fails is not tried again\n");
	}
	sysctl_register_oid(&torch_oid);
}
