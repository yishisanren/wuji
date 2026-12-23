/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji's torch: the yellow one of the rear flash LEDs, channels 0 and 3 of the PMH0101's flash block, macOS only. kern.wuji_torch: anybody
 * reads, which writes no register; root writes:
 *   pulse MA   one light that the hardware's timer has to end after 1.28 s, never triggered again; the software's off comes at 3 s, late enough to
 *              be told from the timer's by eye. Above 25 mA only after "arm"
 *   arm        only after a pulse of this boot that the timer was seen to end; "on" and more current are taken from then on
 *   on MA      triggered again every half second; off 10 s after the first light, whatever is written meanwhile
 *   hold       with "on": not triggered any more, so that the timer has to end it
 *   off
 * MA: both channels together, 10 to 250, rounded down to steps of 10. Once off, it stays off for as long as it was on.
 * Boot-arg wuji-torch=1: a lamp found on at boot is switched off, its registers in the log before. Without it nothing is read or written until
 * somebody asks.
 *
 * Light begins in fire() alone, which reads the resolution, both currents and the timers back before every trigger: with the resolution bit
 * lost, the code for 250 mA asks for 625. From before the first register is written until both switches have been read as off, the state is not
 * Off, and the machine does not sleep.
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
#define MAX_MA    250u
#define FIRST_MA  25u                        /* until the timer has been seen to work */
#define MS        1000000ull
#define PULSE_NS  (3000 * MS)
#define STEADY_NS (10000 * MS)               /* shortcut: 10 s, longer once the temperature at the LED has been measured */
#define RENEW_NS  (500 * MS)
#define WATCH_MS  100u
#define TEXT      400u

static struct step { uint8_t reg, mask, value; } steps[] = {        /* in this order, each read back before the next */
	{RESOLUTION, OURS, OURS},            /* 5 mA a step, else 12.5 */
	{CURRENT + A, 0x7f, 0}, {CURRENT + B, 0x7f, 0},
	{TIMER + A, 0xff, 0xff}, {TIMER + B, 0xff, 0xff},           /* on, 1.28 s */
	{SELECT + A, 0x7f, 0x01}, {SELECT + B, 0x7f, 0x01},         /* by software */
	{MODULE, MODULE_ON, MODULE_ON},
};
#define STEPS (sizeof(steps) / sizeof(steps[0]))

enum { Off, Lit, Stuck };                    /* Lit: may be lit; Stuck: could not be read as off */
static const char *const states[] = {"off", "lit", "NOT KNOWN TO BE OFF"};
static struct {
	volatile uint32_t *rd, *wr;          /* the arbiter's channels, mapped for good; no wr: not ours to write */
	uint32_t owner, claims;
	bool looked;
	const char *refused;                 /* why nothing is written in this boot, NULL: it is the chip we know, and ours */
	unsigned state;
	bool steady, renew, fresh;           /* fresh: the timer's bits were clear before the light */
	bool proved, armed;
	bool started, ready;                 /* the thread that watches */
	unsigned ma, retries;
	uint64_t on_at, fired_at, until, rest;
	uint32_t cut_ms;                     /* the timer's bits came so long after the last trigger, 0: not seen */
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

/* ---- registers: a command that failed is sent again, as ButtonProbe.cpp does ---- */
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
	int rc = 0;
	for (unsigned n = 0; n < 3; n++) {
		/* No interrupt between the look at "dead" and the store: wuji_torch_kill, on another core, waits longer than that. */
		const boolean_t on = ml_set_interrupts_enabled(FALSE);
		const bool go = !__atomic_load_n(&dead, __ATOMIC_SEQ_CST);
		if (go) {
			store(reg, value);
		}
		ml_set_interrupts_enabled(on);
		if (!go) {
			return ENXIO;
		}
		rc = br_wait(t.wr);
		if (rc != 2) {
			break;
		}
	}
	return rc ? EIO : 0;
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
	size_t n = (size_t)scnprintf(text, size, "%s, %u mA, last off: %s, timer seen after %u ms, proved %d, armed %d; %s; owner %u, channels %u; registers",
	    states[t.state], t.state == Off ? 0 : t.ma, t.why, t.cut_ms, t.proved, t.armed, t.refused ? t.refused : "chip ok", t.owner, t.claims);
	for (unsigned i = 0; i < sizeof(regs); i++) {
		uint8_t v;
		n += (size_t)(get(regs[i], &v) ? scnprintf(text + n, size - n, " %02x=??", regs[i]) : scnprintf(text + n, size - n, " %02x=%02x", regs[i], v));
	}
	return n;
}

/* Reads only. 0: t.refused says whether the chip may be written; an error: nothing is known yet, the next one looks again. */
static int
look(void)
{
	uint8_t type, subtype, module, strobe;
	char text[TEXT];
	if (t.looked) {
		return 0;
	}
	if (!t.rd) {
		const int rc = wuji_spmi_open(PPID, &t.rd, &t.wr, &t.owner, &t.claims);
		if (rc) {
			return rc == -1 ? EAGAIN : ENXIO;
		}
	}
	if (get(TYPE, &type) || get(SUBTYPE, &subtype) || get(MODULE, &module) || get(STROBE, &strobe)) {
		return EIO;
	}
	if (type != 0x18 || subtype != 0x07) {
		t.refused = "REFUSED: another chip";
	} else if (t.owner) {
		t.refused = "REFUSED: not ours to write";
	} else if (t.claims != 1) {
		t.refused = "REFUSED: more than one channel";
	} else if (strobe & CHANNELS & ~OURS) {
		t.refused = "REFUSED: another lamp is on";
	} else if ((strobe & CHANNELS) || (module & MODULE_ON)) {
		t.state = Stuck;                     /* left on by whoever ran before; nothing is lit until "off" has done its work */
		t.why = "found on";
	}
	t.looked = true;
	(void)describe(text, sizeof(text));
	WUJI_LOG("wuji torch: %s\n", text);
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
	const char *why = fault(&timer);
	if (!why && t.steady && timer) {
		why = "timer";
	}
	for (unsigned i = 0; !why && i < STEPS; i++) {
		if (get(steps[i].reg, &v) || (v & steps[i].mask) != steps[i].value) {
			why = "setup lost";
		}
	}
	why = why ? why : now_ns() >= t.until ? "time" : forbidden();        /* last: a wish for the dark that comes later finds it lit */
	if (why) {
		return why;
	}
	if (again && set(STROBE, CHANNELS, 0)) {
		return "trigger";
	}
	if (!again) {
		t.fresh = !timer;
	}
	t.fired_at = now_ns();
	return put(STROBE, OURS) || get(STROBE, &v) || (v & CHANNELS) != OURS ? "trigger" : NULL;
}

/* 0: both switches have been read as off. Else the state stays Stuck: nothing is lit any more, and the thread tries again. */
static int
off(const char *why)
{
	uint8_t strobe = 0xff, module = 0xff;
	bool dark = false;
	unsigned n = 0;
	for (; !dark && n < 3; n++) {        /* each write whatever became of the one before */
		(void)put(STROBE, 0);
		(void)put(MODULE, 0);
		(void)put(CURRENT + A, 0);
		(void)put(CURRENT + B, 0);
		dark = !get(STROBE, &strobe) && !get(MODULE, &module) && !(strobe & CHANNELS) && !(module & MODULE_ON);
	}
	if (dark || t.state != Stuck) {
		WUJI_LOG("wuji torch: %s (%s), %u ms after the first light, tried %u times, strobe %#x, module %#x\n", dark ? "off" : "DOES NOT GO OFF", why,
		    t.on_at ? (uint32_t)((now_ns() - t.on_at) / MS) : 0, n, strobe, module);
	}
	if (!dark && t.state != Stuck) {
		t.retries = 50;
	}
	t.why = why;
	if (dark && t.on_at) {
		const uint64_t now = now_ns();
		t.rest = now + (now - t.on_at);
		t.on_at = 0;
	}
	__atomic_store_n(&t.state, dark ? Off : Stuck, __ATOMIC_SEQ_CST);
	return dark ? 0 : EIO;
}

static int
light(unsigned ma, bool steady)
{
	const char *why = NULL;
	t.ma = ma / 10 * 10;
	t.steady = t.renew = steady;
	t.cut_ms = 0;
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

/* Every 100 ms while it is not off. */
static void
watch(void)
{
	uint8_t timer = 0;
	if (t.state == Stuck) {
		if (off(t.why) && !--t.retries) {
			WUJI_LOG("wuji torch: STILL NOT OFF, given up: write off, or restart\n");
		}
		return;
	}
	const char *why = fault(&timer);
	const uint64_t now = now_ns();
	if (!why && timer == TIMED_OUT && t.fresh && !t.cut_ms) {
		t.cut_ms = (uint32_t)((now - t.fired_at) / MS);
		WUJI_LOG("wuji torch: the hardware's timer has ended it, seen %u ms after the last trigger\n", t.cut_ms);
	}
	why = why ? why : forbidden();
	if (!why && now >= t.until) {
		why = "time";
		if (!t.steady && t.fresh) {
			t.proved = t.cut_ms >= 1000 && t.cut_ms <= 1700;
			t.armed &= t.proved;
			WUJI_LOG("wuji torch: pulse: the hardware's timer %s\n", t.proved ? "works" : "is NOT PROVED");
		}
	}
	if (!why && t.steady) {
		why = timer ? "timer" : t.renew && now - t.fired_at >= RENEW_NS ? fire(true) : NULL;
	}
	if (why) {
		(void)off(why);
	}
}

static void
watcher(__unused void *arg, __unused wait_result_t wait)
{
	thread_set_thread_name(current_thread(), "wuji torch");
	lck_mtx_lock(&torch_lock);
	t.ready = true;
	thread_wakeup(&t.ready);
	for (;;) {
		if (t.state == Off || (t.state == Stuck && !t.retries)) {
			(void)lck_mtx_sleep(&torch_lock, LCK_SLEEP_DEFAULT, &t, THREAD_UNINT);
			continue;
		}
		uint64_t until;
		clock_interval_to_deadline(WATCH_MS, 1000 * 1000, &until);
		(void)lck_mtx_sleep_deadline(&torch_lock, LCK_SLEEP_DEFAULT, &t, THREAD_UNINT, until);
		if (t.state != Off) {
			watch();
		}
	}
}

/* No light without somebody who watches it. Gives the lock up while it waits. */
static int
watched(void)
{
	thread_t thread;
	uint64_t until;
	if (!t.started) {
		if (kernel_thread_start(watcher, NULL, &thread) != KERN_SUCCESS) {
			return ENOMEM;
		}
		thread_deallocate(thread);
		t.started = true;
	}
	clock_interval_to_deadline(1000, 1000 * 1000, &until);
	while (!t.ready) {
		if (lck_mtx_sleep_deadline(&torch_lock, LCK_SLEEP_DEFAULT, &t.ready, THREAD_UNINT, until) == THREAD_TIMED_OUT) {
			return ETIMEDOUT;
		}
	}
	return 0;
}

static int
want(unsigned ma, bool steady)
{
	int err;
	if (ma < MIN_MA || ma > MAX_MA) {
		return EINVAL;
	}
	if (!t.armed && (steady || ma > FIRST_MA)) {
		return EPERM;
	}
	if (forbidden()) {
		return EBUSY;
	}
	if ((err = watched())) {
		return err;
	}
	const uint64_t now = now_ns();
	if (t.state == Lit && t.steady && steady) {          /* another current: its time is still the first light's */
		const uint64_t on_at = t.on_at, until = t.until;
		if (ma / 10 * 10 == t.ma) {
			return 0;
		}
		if ((err = off("another current"))) {
			return err;
		}
		t.on_at = on_at;
		t.until = until;
	} else if (t.state != Off) {
		return EBUSY;
	} else if (now < t.rest) {
		return EAGAIN;
	} else {
		t.on_at = now;
		t.until = now + (steady ? STEADY_NS : PULSE_NS);
	}
	err = light(ma, steady);
	thread_wakeup(&t);
	return err;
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
	unsigned ma;
	int err = look();
	if (err) {
		return err;
	}
	if (t.refused) {
		return ENOTSUP;
	}
	if (!strncmp(text, "off", 4)) {
		return t.state == Off ? 0 : off("asked");
	}
	if (!strncmp(text, "hold", 5)) {
		if (t.state != Lit || !t.steady) {
			return EINVAL;
		}
		t.renew = false;
		return 0;
	}
	if (!strncmp(text, "arm", 4)) {
		if (!t.proved) {
			return EPERM;
		}
		t.armed = true;
		return 0;
	}
	if (!strncmp(text, "pulse ", 6)) {
		err = number(text + 6, &ma);
		return err ? err : want(ma, false);
	}
	if (!strncmp(text, "on ", 3)) {
		err = number(text + 3, &ma);
		return err ? err : want(ma, true);
	}
	return EINVAL;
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
		err = command(text);
		lck_mtx_unlock(&torch_lock);
		return err;
	}
	if (!req->oldptr) {
		return SYSCTL_OUT(req, NULL, sizeof(text));
	}
	lck_mtx_lock(&torch_lock);
	err = look();
	const size_t n = err ? 0 : describe(text, sizeof(text));
	lck_mtx_unlock(&torch_lock);
	return err ? err : SYSCTL_OUT(req, text, n + 1);
}

/* ---- the others ---- */
/* The machine's sleep. Before the first look nothing of this boot has written to the lamp, and the sleep does not begin to read it. */
bool
wuji_torch_busy(void)
{
	lck_mtx_lock(&torch_lock);
	const bool busy = t.state != Off;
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
	if (__atomic_load_n(&t.state, __ATOMIC_SEQ_CST) == Off || !t.wr) {
		return;
	}
	for (unsigned n = 0; n < 3; n++) {
		store(STROBE, 0);
		(void)br_wait(t.wr);
		store(MODULE, 0);
		(void)br_wait(t.wr);
		IODelay(50);                                 /* and that one's store is in by now */
		if (!br_read8(t.rd, &ours, 0, STROBE, &strobe) && !br_read8(t.rd, &ours, 0, MODULE, &module) && !(strobe & CHANNELS) && !(module & MODULE_ON)) {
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
	.oid_descr = "Rear flash LED: pulse MA, off; after a pulse that its timer ended: arm, on MA, hold; read the state",
	.oid_version = SYSCTL_OID_VERSION,
};

/* wuji-torch=1. The arbiter is mapped by the buttons' thread, a little later than this one starts. */
static void
boot_off(__unused void *arg, __unused wait_result_t wait)
{
	int err = EAGAIN;
	for (unsigned n = 0; err && n < 300; n++) {
		lck_mtx_lock(&torch_lock);
		err = look();
		if (!err && !t.refused && t.state != Off) {
			(void)off("boot");
		}
		lck_mtx_unlock(&torch_lock);
		if (err) {
			IOSleep(200);
		}
	}
}

void
wuji_torch_init(void)
{
	uint32_t clear = 0;
	thread_t thread;
	sysctl_register_oid(&torch_oid);
	if (PE_parse_boot_argn("wuji-torch", &clear, sizeof(clear)) && clear == 1 && kernel_thread_start(boot_off, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
