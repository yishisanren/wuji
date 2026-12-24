/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji's torch: the yellow one of the rear flash LEDs, channels 0 and 3 of the PMH0101's flash block, macOS only. kern.wuji_torch: anybody
 * reads, which writes no register. Only with the boot-arg wuji-torch=1 there is a torch at all, and root writes:
 *   pulse MA   one light that the hardware's timer has to end after 1.28 s, never triggered again; the software's off comes at 3 s, late enough to
 *              be told from the timer's by eye
 *   on MA      triggered again every half second, for 10 s at most
 *   off
 * MA: both channels together, 10 to 60, rounded down to steps of 10. Once off, it stays off for as long as it was on. A lamp found on at boot is
 * switched off, its registers in the log before. Without the boot-arg: no thread, no write, and the machine's sleep and a restart ask nothing.
 *
 * Light begins in fire() alone, which reads the status, the resolution, both currents and the timers back before every trigger. Should both
 * resolution bits be lost after that, 60 mA become 150. From before the first register is written until both switches were written and read as
 * off, the machine does not sleep. A panic does nothing about it: the hardware's timer ends the light.
 *
 * Sources: wuji's Android devicetree (led-controller@ee00); the register facts as in Linux drivers/leds/flash/leds-qcom-flash.c (no code of it);
 * the order of switching off from UniXNU-OPPO 0.5.1 Opd2515Flash.cpp. Steps on the tablet: docs/2026-12-24-torch-step1.md of the port's workspace.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "BootResetCore.h"
#include "WujiLog.h"
#include "WujiSleep.h"

int wuji_spmi_open(uint32_t ppid, volatile uint32_t **read, volatile uint32_t **write, uint32_t *owner, uint32_t *claims);   /* ButtonProbe.cpp */
bool wuji_display_lit(uint32_t *offs);       /* WujiDisplayStandby.cpp */
void wuji_torch_init(void);                  /* LegacyDisplayProbe.cpp, once */
bool wuji_torch_busy(void);                  /* WujiSleep.cpp */
void wuji_torch_restart(void);               /* BootReset.c */

#define PPID      0x1eeu                     /* SID 1, 0xee00 */
enum { TYPE = 0x04, SUBTYPE = 0x05, STATUS1 = 0x06, STATUS2 = 0x07, STATUS3 = 0x09, TIMER = 0x3e, CURRENT = 0x42, MODULE = 0x46,
       RESOLUTION = 0x49, SELECT = 0x4a, STROBE = 0x4e };
enum { A = 0, B = 3 };                       /* the two channels in parallel */
#define OURS      0x09u                      /* their bits in RESOLUTION and STROBE */
#define CHANNELS  0x0fu
#define MODULE_ON 0x80u
#define TIMED_OUT 0x41u                      /* STATUS3, theirs */

#define MIN_MA    10u
#define MAX_MA    60u                        /* codes of 5 at 5 mA: Android's torch at its brightest; 150 mA with both resolution bits lost */
#define MS        1000000ull
#define PULSE_NS  (3000 * MS)
#define STEADY_NS (10000 * MS)               /* shortcut: 10 s, longer once the temperature at the LED has been measured */
#define RENEW_NS  (500 * MS)
#define TIMER_NS  (1400 * MS)                /* no trigger later than this before the end: the hardware's timer is over by then too */
#define WATCH_NS  (100 * MS)
#define TEXT      320u

static struct step { uint8_t reg, mask, value; } steps[] = {        /* in this order, each read back before the next */
	{RESOLUTION, OURS, OURS},            /* 5 mA a step, else 12.5 */
	{CURRENT + A, 0x7f, 0}, {CURRENT + B, 0x7f, 0},
	{TIMER + A, 0xff, 0xff}, {TIMER + B, 0xff, 0xff},           /* on, 1.28 s */
	{SELECT + A, 0x7f, 0x01}, {SELECT + B, 0x7f, 0x01},         /* by software */
	{MODULE, MODULE_ON, MODULE_ON},
};
#define STEPS (sizeof(steps) / sizeof(steps[0]))

/* Found: on, and not by us; Lit: may be lit; Stuck: could not be read as off. From Lit on it is ours to write. */
enum { Unknown, Off, Found, Lit, Stuck };
static const char *const states[] = {"NOT KNOWN", "off", "FOUND ON", "lit", "NOT KNOWN TO BE OFF"};
static const char other_chip[] = "REFUSED: another chip";
static bool enabled;                         /* wuji-torch=1 */
static struct {
	volatile uint32_t *rd, *wr;          /* the arbiter's channels, mapped for good; no wr: not ours to write */
	uint32_t owner, claims;
	const char *refused;                 /* why nothing is written in this boot, NULL: it is the chip we know, and ours */
	bool known;                          /* the chip has been read */
	bool sampled;                        /* the two switches, as last read together: */
	uint8_t module, strobe;
	bool ready;                          /* the thread that watches */
	bool steady;
	uint8_t timer;                       /* the timer's bits so far */
	unsigned state, ma, retries;
	uint32_t offs;                       /* how often the screen had been asked to go dark when this light began */
	uint64_t on_at, fired_at, until, rest;
	const char *why;                     /* the last off's */
} t = {.why = "-"};
LCK_GRP_DECLARE(torch_grp, "wuji_torch");
LCK_MTX_DECLARE(torch_lock, &torch_grp);     /* for all of it */

static uint64_t
now_ns(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}

/*
 * ---- registers: a read that failed is sent again, as ButtonProbe.cpp does; a write is not, the world may have changed. Whoever reads the strobe
 * and finds another lamp in it: nothing is written from there on ----
 */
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
	if (!rc && reg == STROBE && !t.refused && (*value & CHANNELS & ~OURS)) {
		t.refused = "REFUSED: another lamp is on";
	}
	return rc ? EIO : 0;
}

static int
put(uint8_t reg, uint8_t value)
{
	t.wr[BR_WDATA0 / 4] = value;
	__asm__ volatile("dmb oshst" ::: "memory");
	t.wr[BR_CMD / 4] = br_cmd(BR_OP_EXT_WRITEL, reg, 0);
	__asm__ volatile("dsb osh" ::: "memory");
	return br_wait(t.wr) ? EIO : 0;
}

static int
set(uint8_t reg, uint8_t mask, uint8_t value)
{
	uint8_t was = 0, is = 0;
	int err = get(reg, &was);
	err = err ? err : t.refused ? ENOTSUP : put(reg, (uint8_t)((was & ~mask) | value));
	err = err ? err : get(reg, &is);
	err = err ? err : (is & mask) != value ? EIO : 0;
	if (err) {
		WUJI_LOG("wuji torch: %#x: bits %#x to %#x: was %#x, reads %#x: %d\n", reg, mask, value, was, is, err);
	}
	return err;
}

/* The switches as sample() read them, everything else as it is now. */
static size_t
describe(char *text, size_t size)
{
	static const uint8_t regs[] = {TYPE, SUBTYPE, STATUS1, STATUS2, STATUS3, TIMER, TIMER + 1, TIMER + 2, TIMER + 3, CURRENT, CURRENT + 1, CURRENT + 2,
		CURRENT + 3, MODULE, RESOLUTION, SELECT, SELECT + 1, SELECT + 2, SELECT + 3, STROBE, 0x78, 0x7a, 0xed};     /* the last three: thermal limits, clamp */
	size_t n = (size_t)scnprintf(text, size, "%s, %u mA, last off: %s; %s; owner %u, channels %u; registers", states[t.sampled ? t.state : Unknown],
	    t.state < Lit ? 0 : t.ma, t.why, t.refused ? t.refused : t.known ? "chip ok" : "CHIP NOT READ", t.owner, t.claims);
	for (unsigned i = 0; i < sizeof(regs); i++) {
		uint8_t v = regs[i] == MODULE ? t.module : t.strobe;
		const bool bad = regs[i] == MODULE || regs[i] == STROBE ? !t.sampled : get(regs[i], &v);
		n += (size_t)(bad ? scnprintf(text + n, size - n, " %02x=??", regs[i]) : scnprintf(text + n, size - n, " %02x=%02x", regs[i], v));
	}
	return n;
}

static bool
switched_on(void)
{
	return (t.strobe & CHANNELS) || (t.module & MODULE_ON);
}

/*
 * The two switches, before anybody says or writes anything about them. EIO: not read. ENOTSUP: not ours to write; with another lamp on that holds
 * for this boot, and for a light of our own too, which its timer ends. The state is what they say, unless the lamp is ours.
 */
static int
sample(void)
{
	char text[TEXT];
	const unsigned was = t.state;
	t.sampled = !get(MODULE, &t.module) && !get(STROBE, &t.strobe);
	if (t.state < Lit || t.refused) {
		t.state = !t.sampled ? Unknown : t.refused != other_chip && (t.strobe & CHANNELS) && (t.module & MODULE_ON) ? Found : Off;
	}
	if (t.sampled && t.state != was) {
		(void)describe(text, sizeof(text));
		WUJI_LOG("wuji torch: %s\n", text);
	}
	return t.refused ? ENOTSUP : t.sampled ? 0 : EIO;
}

/* Reads only. As sample(), or no way to the chip yet. */
static int
look(void)
{
	uint8_t type, subtype;
	if (!t.rd) {
		const int rc = wuji_spmi_open(PPID, &t.rd, &t.wr, &t.owner, &t.claims);
		if (rc) {
			return rc == -1 ? EAGAIN : ENXIO;
		}
	}
	if (!t.known) {
		if (get(TYPE, &type) || get(SUBTYPE, &subtype)) {
			return EIO;
		}
		t.refused = type != 0x18 || subtype != 0x07 ? other_chip : t.owner ? "REFUSED: not ours to write" : t.claims != 1 ? "REFUSED: more than one channel" : NULL;
		t.known = true;
	}
	return sample();
}

/* ---- light ---- */
/* Waits for no hardware, only for a lock nobody sleeps with. What cannot be asked is a no. A screen that was asked to go dark ends this light, even if that was taken back. */
static const char *
forbidden(void)
{
	uint32_t offs;
	return !wuji_display_lit(&offs) || offs != t.offs ? "screen" : wuji_sleep_holds() ? "sleep" : NULL;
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
fire(void)
{
	uint8_t v, timer = 0;
	const char *why = sample() || set(STROBE, CHANNELS, 0) ? "trigger" : fault(&timer);      /* dark first: what is lost from here on is lost in the dark */
	if (!why && t.steady && timer) {
		why = "timer";
	}
	for (unsigned i = 0; !why && i < STEPS; i++) {
		if (get(steps[i].reg, &v) || (v & steps[i].mask) != steps[i].value) {
			why = "setup lost";
		}
	}
	t.timer = timer;
	why = why ? why : sample() ? "trigger" : forbidden();
	t.fired_at = now_ns();                       /* nothing between this and the trigger */
	why = why ? why : t.fired_at + TIMER_NS > t.until ? "time" : NULL;
	return why ? why : put(STROBE, OURS) || get(STROBE, &v) || (v & CHANNELS) != OURS ? "trigger" : NULL;
}

/*
 * 0: both switches were written and read as off. EIO: Stuck, nothing is lit any more, and the thread tries again, which is why == NULL. ENOTSUP:
 * another lamp is on, so neither is written; the state is what they say.
 */
static int
off(const char *why)
{
	int err, failed = EIO;
	unsigned n = 0;
	t.state = Stuck;
	while ((err = sample()) != ENOTSUP && (err || failed || switched_on()) && n < 3) {       /* not read: ours all the same */
		failed = put(STROBE, 0);
		failed |= put(MODULE, 0);        /* whatever became of the first */
		n++;
	}
	if (err == ENOTSUP) {
		return err;
	}
	const bool dark = !err && !failed && !switched_on();
	t.retries = why ? 50 : t.retries - 1;
	t.why = why ? why : t.why;
	int left = put(CURRENT + A, 0);
	left |= put(CURRENT + B, 0);
	if (dark || why || !t.retries) {
		WUJI_LOG("wuji torch: %s (%s), %u ms after the first light, written %u times, strobe %#x, module %#x%s%s\n", dark ? "off" : why ? "DOES NOT GO OFF" :
		    "STILL NOT OFF, given up: write off, or restart", t.why, t.on_at ? (uint32_t)((now_ns() - t.on_at) / MS) : 0, n, t.strobe, t.module,
		    err ? " before, now not read" : "", left ? ", the currents were not cleared" : "");
	}
	if (!dark) {
		return EIO;
	}
	if (t.on_at) {
		const uint64_t now = now_ns();
		t.rest = now + (now - t.on_at);
		t.on_at = 0;
	}
	t.state = Off;
	return 0;
}

static int
light(unsigned long ma, bool steady)
{
	const char *why = NULL;
	if (ma < MIN_MA || ma > MAX_MA) {
		return EINVAL;
	}
	if (t.state != Off || switched_on() || wuji_sleep_holds() || !wuji_display_lit(&t.offs)) {
		return EBUSY;
	}
	const uint64_t now = now_ns();
	if (!t.ready || now < t.rest) {
		return EAGAIN;
	}
	t.ma = (unsigned)ma / 10 * 10;
	t.steady = steady;
	t.on_at = now;
	t.until = now + (steady ? STEADY_NS : PULSE_NS);
	steps[1].value = steps[2].value = (uint8_t)(ma / 10 - 1);     /* half of it each, 5 mA a step, 0 is the first */
	t.state = Lit;
	for (unsigned i = 0; !why && i < STEPS; i++) {
		if (set(steps[i].reg, steps[i].mask, steps[i].value)) {
			why = "setup";
		}
	}
	why = why ? why : fire();
	if (why) {
		(void)off(why);
		return EIO;
	}
	WUJI_LOG("wuji torch: %u mA, %s\n", t.ma, steady ? "renewed" : "one pulse");
	return 0;
}

/* Every 100 ms while it is ours and not off, and as its time is up. */
static void
watch(void)
{
	uint8_t timer = 0;
	if (t.state == Stuck) {
		(void)off(NULL);
		return;
	}
	const char *why = fault(&timer);
	why = why ? why : forbidden();
	const uint64_t now = now_ns();
	if (timer & ~t.timer) {
		WUJI_LOG("wuji torch: the hardware's timer: bits %#x, 0x1 and 0x40 are ours, seen %u ms after the last trigger\n", timer, (uint32_t)((now - t.fired_at) / MS));
		t.timer |= timer;
	}
	why = why ? why : now >= t.until ? "time" : t.steady && timer ? "timer" : NULL;
	if (!why && t.steady && now - t.fired_at >= RENEW_NS && now + TIMER_NS <= t.until) {
		why = fire();
	}
	if (why) {
		(void)off(why);
	}
}

/* From boot on, so that no light has to wait for somebody who watches it. The arbiter is mapped by the buttons' thread, a little later. */
static void
watcher(__unused void *arg, __unused wait_result_t wait)
{
	int err;
	thread_set_thread_name(current_thread(), "wuji torch");
	lck_mtx_lock(&torch_lock);
	for (unsigned n = 0; (err = look()) && err != ENOTSUP && n < 300; n++) {
		lck_mtx_unlock(&torch_lock);
		IOSleep(200);
		lck_mtx_lock(&torch_lock);
	}
	if (!err && t.state == Found) {
		(void)off("boot");
	}
	t.ready = true;
	for (;;) {
		if (t.state < Lit || (t.state == Stuck && !t.retries)) {
			(void)lck_mtx_sleep(&torch_lock, LCK_SLEEP_DEFAULT, &t, THREAD_UNINT);
			continue;
		}
		uint64_t until = now_ns() + WATCH_NS;
		nanoseconds_to_absolutetime(t.state == Lit ? MIN(until, t.until) : until, &until);
		(void)lck_mtx_sleep_deadline(&torch_lock, LCK_SLEEP_DEFAULT, &t, THREAD_UNINT, until);
		if (t.state >= Lit) {
			watch();
		}
	}
}

/* With the lock held. */
static int
command(const char *text)
{
	const bool pulse = !strncmp(text, "pulse ", 6), dark = !strncmp(text, "off", 4);
	char *end;
	if (dark && t.state >= Lit) {
		return off("asked");                 /* ours: whatever else can or cannot be read */
	}
	const int err = look();
	if (err || dark) {
		return err || !switched_on() ? err : off("asked");
	}
	if (!pulse && strncmp(text, "on ", 3)) {
		return EINVAL;
	}
	const unsigned long ma = strtoul(text + (pulse ? 6 : 3), &end, 10);
	return *end ? EINVAL : light(ma, !pulse);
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
		thread_wakeup(&t);
		lck_mtx_unlock(&torch_lock);
		return err;
	}
	if (!req->oldptr) {
		return SYSCTL_OUT(req, NULL, sizeof(text));
	}
	lck_mtx_lock(&torch_lock);
	err = look();
	err = t.rd ? 0 : err;                        /* what cannot be read is ?? in the text */
	const size_t n = err ? 0 : describe(text, sizeof(text));
	lck_mtx_unlock(&torch_lock);
	return err ? err : SYSCTL_OUT(req, text, n + 1);
}

/* ---- the others ---- */
/* The machine's sleep. Somebody at the lamp, a lamp that is on, or switches that cannot be read: busy. */
bool
wuji_torch_busy(void)
{
	if (!enabled) {
		return false;
	}
	if (!lck_mtx_try_lock(&torch_lock)) {
		return true;
	}
	if (t.state < Lit) {
		(void)look();
	}
	const bool busy = t.state != Off;
	lck_mtx_unlock(&torch_lock);
	return busy;
}

/* An ordinary restart or power off, never a panic. Only a light of ours, and only if nobody is at it: else its timer ends it. */
void
wuji_torch_restart(void)
{
	if (enabled && lck_mtx_try_lock(&torch_lock)) {
		if (t.state >= Lit) {
			(void)off("restart");
		}
		lck_mtx_unlock(&torch_lock);
	}
}

SYSCTL_DECL(_kern);
static struct sysctl_oid torch_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = "wuji_torch",
	.oid_handler = torch_sysctl,
	.oid_fmt = "A",
	.oid_descr = "Rear flash LED: pulse MA, on MA, off; read the state",
	.oid_version = SYSCTL_OID_VERSION,
};

void
wuji_torch_init(void)
{
	uint32_t wanted = 0;
	thread_t thread;
	enabled = PE_parse_boot_argn("wuji-torch", &wanted, sizeof(wanted)) && wanted == 1;
	if (enabled) {
		torch_oid.oid_kind |= CTLFLAG_WR;
		if (kernel_thread_start(watcher, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		} else {
			WUJI_LOG("wuji torch: NOBODY WATCHES IT, so it is never lit, and an off that fails is not tried again\n");
		}
	}
	sysctl_register_oid(&torch_oid);
}
