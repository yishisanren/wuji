/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * WujiHaptic.c and the real GeniI2c.c on a model of the clocks, the pins, SE6 and the two chips (wuji_haptic_host.sh). Time is simulated; the worker and
 * whoever writes and reads kern.wuji_haptic are two tasks that change only where one of them waits, so that every such place can be met on purpose.
 * Checked at every access: no lock held; not once a sleep has had its no; no SE6 without its clocks, which have to be looked at right before a transfer
 * starts, is polled or is cancelled; no register but those meant; nothing to a chip in reset; no GO unless both levels are 28 at most, without boost, in
 * CONT mode, with small counts, both chips asked for faults just before, and none seen.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ucontext.h>

/* ---- the kernel ---- */
typedef uintptr_t vm_offset_t, vm_size_t;
typedef int wait_result_t, kern_return_t, thread_t, lck_mtx_t;
struct sysctl_req {void *oldptr, *newptr; size_t oldlen, newlen, out;};
struct sysctl_oid {void *oid_parent; int oid_number; unsigned oid_kind; const char *oid_name;
	int (*oid_handler)(struct sysctl_oid *, void *, int, struct sysctl_req *); const char *oid_fmt, *oid_descr; int oid_version;};
#define SYSCTL_DECL(p) static int sysctl_##p##_children
#define CTLFLAG_RW 0xc0000000u
#define CTLFLAG_ANYBODY 0x10000000u
enum {OID_AUTO = -1, CTLTYPE_STRING = 3, CTLFLAG_LOCKED = 0x800000, CTLFLAG_OID2 = 0x400000, SYSCTL_OID_VERSION = 1, KERN_SUCCESS = 0, VM_WIMG_IO = 7,
	LCK_SLEEP_DEFAULT = 0, THREAD_UNINT = 0};
#undef __unused
#define __unused __attribute__((unused))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define LCK_GRP_DECLARE(n, s) extern int n
#define LCK_MTX_DECLARE(n, g) static lck_mtx_t n
#define scnprintf fake_scnprintf
#define WUJI_LOG(...) snprintf(W.log, sizeof W.log, __VA_ARGS__)

#define CHECK(x) ((x) ? (void)++checks : fail(__LINE__, #x))
static unsigned long checks, scenarios;
static const char *scenario = "";
static uint64_t arg1, arg2;
static void fail(int line, const char *what)
{
	printf("FAIL %s(%llu, %llu): line %d: %s\n", scenario, (unsigned long long)arg1, (unsigned long long)arg2, line, what);
	exit(1);
}

enum {Vote_, Core2x, Core_, Mahb, Sahb, Se6, Cfg, Dfs, Level0, GccWords};
struct chip {uint8_t r[256]; uint64_t up, until, asked; bool high, playing; uint8_t left, lost, mute, state; unsigned stretch, goes;};      /* asked: when for faults */
static struct {
	uint64_t us, dead;                              /* the time; when SE6's clock stops, 0 never */
	uint32_t gcc[GccWords], pin[217], out[217], se[0x4000 / 4];
	struct chip chip[2];                            /* left, right */
	unsigned writes, reads, commands, cancels, resets, bad, maps, noMap;       /* bad: this command, counted from 1, ... */
	enum {Fine, Hangs, HangsForGood, Nack} how;     /* ... does this */
	bool noReset, noThread, noRoot;
	bool looked, asleep, woke, gone, faulty;        /* the clocks, just now; a sleep has had its no; no look since one; GO is out; a fault has been read */
	uint64_t darkFrom, darkTo, go, i2c, gap, low;   /* the screen; when the last GO was let go; when the last transfer ended; from there to a reset, and when */
	unsigned offs, states, low_line;                /* STATE pairs since GO; a line that is held down */
	uint64_t lateAt, lateTo; unsigned late;         /* the first wait of the worker that ends after this lasts so much longer, to then */
	struct {bool on; unsigned chip; uint8_t bits; uint64_t at;} fault;
	int arg;                                        /* the boot-arg, -1: none */
	/* the command under way */
	unsigned op, to, got, words;
	uint8_t bytes[8], pointer;
	uint64_t done;
	uint32_t status, rx;
	char log[200], order[4096];
} W;
static void note(const char *f, ...) {va_list a; const size_t n = strlen(W.order); va_start(a, f); vsnprintf(W.order + n, sizeof W.order - n, f, a); va_end(a);}

/* two tasks */
static ucontext_t task[2]; static uint64_t wake[2]; static int current; static bool locked, worker_there; static char stack[262144];
static void (*worker_code)(void *, wait_result_t);
static void run(void) {worker_code(NULL, 0);}
static void wait_until(uint64_t t)
{
	const int me = current, other = !me;
	CHECK(!locked);
	if (me) {
		W.looked = false;
		if (W.late && t > W.lateAt) {W.lateTo = t += W.late; W.late = 0;}
	}
	wake[me] = t;
	if (worker_there && wake[other] <= t) {
		if (wake[other] > W.us) W.us = wake[other];
		current = other;
		swapcontext(&task[me], &task[other]);
	} else {
		if (t == UINT64_MAX) fail(__LINE__, "nobody is left to run");
		if (t > W.us) W.us = t;
	}
}
static void delay(unsigned us) {wait_until(W.us + us);}
static void IOSleep(unsigned ms) {delay(ms * 1000);}
static uint64_t mach_absolute_time(void) {return W.us;}
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t * 1000;}
static void lck_mtx_lock(lck_mtx_t *m) {(void)m; CHECK(!locked); locked = true;}
static void lck_mtx_unlock(lck_mtx_t *m) {(void)m; CHECK(locked); locked = false;}
static bool taken;                                      /* somebody else is at the lock */
static bool lck_mtx_try_lock(lck_mtx_t *m) {if (taken) return false; lck_mtx_lock(m); return true;}
static int lck_mtx_sleep(lck_mtx_t *m, int a, void *e, int i) {(void)a; (void)e; (void)i; lck_mtx_unlock(m); wait_until(UINT64_MAX); lck_mtx_lock(m); return 0;}
static void thread_wakeup(void *e) {(void)e; if (wake[1] == UINT64_MAX) wake[1] = W.us;}
static kern_return_t kernel_thread_start(void (*f)(void *, wait_result_t), void *a, thread_t *t)
{
	(void)a;
	if (W.noThread) return 1;
	*t = 1;
	worker_code = f;
	getcontext(&task[1]);
	task[1].uc_stack.ss_sp = stack;
	task[1].uc_stack.ss_size = sizeof stack;
	makecontext(&task[1], run, 0);
	wake[1] = W.us;
	worker_there = true;
	return KERN_SUCCESS;
}
static void thread_deallocate(thread_t t) {(void)t;}
static int PE_parse_boot_argn(const char *n, void *to, size_t size) {CHECK(!strcmp(n, "wuji-haptic") && size == 4); if (W.arg < 0) return 0; memcpy(to, &W.arg, 4); return 1;}
static int kauth_cred_get(void) {return 0;}
static int kauth_cred_issuser(int c) {(void)c; return !W.noRoot;}
static int SYSCTL_IN(struct sysctl_req *r, void *p, size_t n) {CHECK(!locked); memcpy(p, r->newptr, n); return 0;}
static int SYSCTL_OUT(struct sysctl_req *r, const void *p, size_t n) {CHECK(!locked); if (r->oldptr) memcpy(r->oldptr, p, n); r->out = n; return 0;}
static struct sysctl_oid *oid;
static void sysctl_register_oid(struct sysctl_oid *o) {oid = o;}
static int fake_scnprintf(char *to, size_t size, const char *f, ...) {va_list a; va_start(a, f); const int n = vsnprintf(to, size, f, a); va_end(a); CHECK((size_t)n < size); return n;}
volatile uint32_t wuji_sleep_hold;
static bool dark(void) {return W.us >= W.darkFrom && W.us < W.darkTo;}
bool wuji_display_lit(uint32_t *offs)
{
	CHECK(!locked);
	if (current) W.go = W.us;
	*offs = W.offs + (W.us >= W.darkFrom);
	return !dark();
}
enum event {W0, W123, Look_, Busy1, Busy2, HoldOn, HoldOff, WakeGood, WakeBad, Done, Overdue, ClockStops, Fault, Events};
static void hit(enum event e);
static unsigned long still;                             /* STATE pairs in time that said: still playing */

/* ---- the chips ---- */
static const uint8_t may_write[] = {0x08, 0x09, 0x1d, 0x1e, 0x1f, 0x20, 0x21, 0x22, 0x4e};
static void fresh(struct chip *c)                       /* the datasheet's values after a reset */
{
	static const uint8_t v[][2] = {{0x02, 0x10}, {0x06, 0x11}, {0x08, 0x14}, {0x18, 0x1e}, {0x1c, 0x58}, {0x1d, 0xff}, {0x1e, 0x50}, {0x1f, 4}, {0x20, 6}, {0x21, 8}, {0x22, 0x0c}, {0x4e, 0x24}};
	memset(c->r, 0, sizeof c->r);
	for (unsigned i = 0; i < sizeof v / 2; i++) c->r[v[i][0]] = v[i][1];
	c->r[0x57] = 0x93;
	c->r[0x58] = 0x70;
	c->until = 0;
	c->playing = false;
}
static void faults_come(void) {if (W.fault.on && W.us >= W.fault.at) {W.chip[W.fault.chip].r[0x02] |= W.fault.bits; W.fault.on = false;}}
static uint64_t ends(const struct chip *c) {return c->until;}
static uint8_t chip_read(struct chip *c, uint8_t reg)
{
	uint8_t v = c->r[reg];
	faults_come();
	if (reg == 0x3f) {
		c->state = v = W.us < ends(c) ? (ends(c) - W.us > c->r[0x21] * 2940u ? 0xf6 : 0xfb) : 0xf0 | c->left;
		if (W.gone && c == &W.chip[1] && ++W.states > 1) {      /* both are read; the first pair, 2 ms after GO, is no question of the end */
			if (W.us - W.go > 60000) hit(Overdue);
			else if (!((W.chip[0].state | v) & 15)) hit(Done);
			else still++;
		}
	}
	if (reg == 0x02) {
		v = c->r[0x02];
		if (c->playing && W.us >= ends(c)) {v |= 1; c->playing = false;}         /* once for each GO */
		c->r[0x02] = 0;
		c->asked = W.us;
		W.faulty |= !!(v & 0x26);
	}
	return v;
}
static void chip_write(unsigned n, uint8_t reg, uint8_t v)
{
	struct chip *c = &W.chip[n];
	CHECK(memchr(may_write, reg, sizeof may_write));
	note(" %u:%02x=%02x", n, reg, v);
	if (c->lost && c->lost == reg) {W.gone |= reg == 0x09; return;}
	if (reg != 0x09) {
		CHECK(W.us >= ends(c));                 /* not while it plays */
		c->r[reg] = v;
		return;
	}
	CHECK(v == 1 && W.us >= ends(c) && !(c->r[0x06] & 0x60) && c->r[0x08] == 0x16 && !(c->r[0x4c] & 0x40));
	for (unsigned i = 0; i < 2; i++) CHECK(W.chip[i].r[0x1d] >> 7 && (W.chip[i].r[0x1d] & 0x7f) <= 28 && W.chip[i].r[0x1e] <= 28 && W.chip[i].r[0x1d] - 0x80 == W.chip[i].r[0x1e]);
	CHECK(c->r[0x1f] + c->r[0x20] == 6 && c->r[0x21] == 4 && c->r[0x22] == 15 && (c->r[0x4e] & 7) == 2);
	faults_come();
	CHECK(!W.faulty && (n || (W.us - W.go < 1000 && W.us - W.chip[0].asked < 3000 && W.us - W.chip[1].asked < 3000)));     /* the left one is the first */
	W.gone = c->playing = true;
	W.states = 0;
	c->goes++;
	c->until = W.us + 1000 + 10 * 2940ull * (100 + c->stretch) / 100;
}

/* ---- the pins ---- */
static void pin_out(unsigned n, uint32_t control, int out)
{
	W.pin[n] = control;
	if (out >= 0) W.out[n] = out ? 2 : 0;
	if (n < 215) return;
	struct chip *c = &W.chip[n == 215];
	const bool high = W.out[n] & 2;
	if (!high) W.gap = W.us - W.i2c, W.low = W.us;
	if (!high && c->high) faults_come();
	if (!high && !W.noReset) fresh(c);
	if (high && !c->high) c->up = W.us;
	if (high != c->high) W.resets += !high;
	c->high = high;
}
static struct {unsigned n; enum {Usual, Stuck, NoOutput, Unclaimed, NeverHigh, Taken} how;} odd;       /* this pin is not as it is set */
void wuji_audio_gpio(unsigned n, unsigned func, unsigned pull, unsigned ma, int out)
{
	uint32_t control = (W.pin[n] & ~0x3ffu) | pull | func << 2 | (ma / 2 - 1) << 6 | (out >= 0 ? 0x200 : 0);
	CHECK(!locked && !W.asleep && current && (n == 56 || n == 57 || n == 215 || n == 216));
	CHECK(n > 57 ? !func && out >= 0 : func == 1 && pull == 3 && out < 0);
	W.writes++;
	note(" gpio%u=%d", n, out);
	if (control >> 11 & 1) control |= 1u << 12;
	if (odd.n == n) switch (odd.how) {
	case Stuck: return;
	case NoOutput: control &= ~0x200u; break;
	case Unclaimed: control = (control | 1u << 11) & ~(1u << 12); break;
	case NeverHigh: out = 0; break;
	case Taken: control |= 8; break;
	default: break;
	}
	pin_out(n, control, out);
}

/* ---- the registers ---- */
static const uint32_t pages[] = {0x152000, 0x123000, 0x118000, 0xa98000, 0xf138000, 0xf139000, 0xf1d7000, 0xf1d8000};
static vm_offset_t ml_io_map_unmappable(vm_offset_t pa, vm_size_t size, unsigned how)
{
	bool known = false;
	for (unsigned i = 0; i < sizeof pages / sizeof pages[0]; i++) known = known || pages[i] == pa;
	CHECK(known && !locked && how == VM_WIMG_IO && size == (pa == 0xa98000 ? 0x4000 : 0x1000));
	return ++W.maps == W.noMap ? 0 : pa;
}
static bool clocked(void)
{
	if (W.dead && W.us >= W.dead) W.gcc[Se6] |= 1u << 31;
	bool on = (W.gcc[Vote_] & 0x103c0000) == 0x103c0000;
	for (unsigned i = Core2x; i <= Se6; i++) on = on && !(W.gcc[i] >> 31);
	return on;
}
static void finish(void)                                /* the command, once its time has come */
{
	if (!W.op || W.us < W.done) return;
	struct chip *c = W.to == 0x5a ? &W.chip[0] : &W.chip[1];
	CHECK(W.to == 0x5a || W.to == 0x5b);
	if (c->high || !W.noReset) CHECK(c->high && W.us - c->up >= 4000);
	const unsigned op = W.op, n = (unsigned)(c - W.chip);
	W.op = 0;
	W.i2c = W.done;
	if (c->mute || (W.how == Nack && W.commands == W.bad)) {
		W.status |= 1u << 10 | 1u << 3 | 1;
		return;
	}
	if (op == 1) {
		W.pointer = W.bytes[0];
		if (W.got == 2) chip_write(n, W.bytes[0], W.bytes[1]);
	} else {
		W.rx = 0;
		for (unsigned i = 0; i < W.se[0x270 / 4]; i++) W.rx |= (uint32_t)chip_read(c, W.pointer++) << 8 * i;
		W.words = 1;
	}
	W.status |= 1;
}
static uint32_t mmio_read(uintptr_t a)
{
	const uint32_t page = a >= 0xa98000 && a < 0xa9c000 ? 0xa98000 : a & ~0xfffu, off = (uint32_t)a - page;
	static const struct {uint32_t a; unsigned n;} gcc[] = {{0x152008, Vote_}, {0x12315c, Core2x}, {0x123148, Core_}, {0x123140, Mahb}, {0x123144, Sahb}, {0x118644, Se6},
		{0x118658, Cfg}, {0x118668, Dfs}, {0x118670, Level0}};
	CHECK(!locked && worker_there && current == 1 && !W.asleep);
	W.reads++;
	const bool on = clocked();
	if (a == 0x118644) W.looked = on;
	for (unsigned i = 0; i < sizeof gcc / sizeof gcc[0]; i++) if (a == gcc[i].a) return W.gcc[gcc[i].n];
	if (page >= 0xf100000) {
		const unsigned n = (page - 0xf100000) >> 12;
		CHECK((n == 56 || n == 57 || n == 215 || n == 216) && off <= 4);
		return off ? n > 57 ? W.out[n] | W.out[n] >> 1 : W.low_line != n : W.pin[n];
	}
	CHECK(page == 0xa98000);
	CHECK(on);
	finish();
	if (off == 0x610 || off == 0xe1c) CHECK(W.looked);
	if (off == 0x610) {W.looked = false; return W.status;}
	if (off == 0x804) return W.words;
	if (off == 0x780) {CHECK(W.words); W.words = 0; return W.rx;}
	return W.se[off / 4];
}
static void mmio_write(uintptr_t a, uint32_t v)
{
	const uint32_t off = (uint32_t)a - 0xa98000;
	CHECK(!locked && current == 1 && !W.asleep && a >= 0xa98000 && off < 0x4000 && off != 0x48 && off != 0x278 && off != 0x7c);
	CHECK(clocked());
	if (off == 0x26c) {CHECK(W.looked); W.looked = false;}
	finish();
	W.writes++;
	W.se[off / 4] = v;
	if (off == 0x618) W.status &= ~v;
	if (off == 0x600) {
		CHECK(!W.op && !W.words);
		W.op = v >> 27;
		W.to = v >> 9 & 0x7f;
		W.got = 0;
		W.done = W.op == 2 ? W.us + 46 * (1 + W.se[0x270 / 4]) : UINT64_MAX;
		W.commands++;
		CHECK((W.op == 1 && (W.se[0x26c / 4] == 1 ? v & 4 : W.se[0x26c / 4] == 2 && !(v & 4))) || (W.op == 2 && W.se[0x270 / 4] <= 2));
		if (W.commands == W.bad && (W.how == Hangs || W.how == HangsForGood)) W.done = UINT64_MAX - 1;
	}
	if (off == 0x80c && v && W.op == 1) W.status |= 1u << 30;
	if (off == 0x700) {
		CHECK(W.op == 1);
		for (W.got = 0; W.got < W.se[0x26c / 4]; W.got++) W.bytes[W.got] = (uint8_t)(v >> 8 * W.got);
		if (W.done == UINT64_MAX) W.done = W.us + 46 * (1 + W.got);
	}
	if (off == 0x604) {
		CHECK(v == 4);                          /* cancelled, never aborted */
		W.cancels++;
		if (W.how == Hangs) {W.op = 0; W.status |= 1u << 4;}
	}
}

#include "haptic.inc"

/* ---- the tests ---- */
/* What everything has to be, not taken from the driver */
static const struct {const char *name; unsigned pin; int gcc, se; uint32_t mask, good;} from[] = {{"sda", 56, -1, 0, 0x38, 0}, {"scl", 57, -1, 0, 0x38, 0}, {"rst_r", 215, -1, 0, 0x3c, 0},
	{"rst_l", 216, -1, 0, 0x3c, 0}, {"vote", 0, Vote_, 0, 0x103c0000, 0x103c0000}, {"core2x", 0, Core2x, 0, 1u << 31, 0}, {"core", 0, Core_, 0, 1u << 31, 0}, {"m_ahb", 0, Mahb, 0, 1u << 31, 0},
	{"s_ahb", 0, Sahb, 0, 1u << 31, 0}, {"se6", 0, Se6, 0, 1u << 31, 0}, {"dfs", 0, Dfs, 0, 1, 1}, {"level0", 0, Level0, 0, 0x371e, 0}, {"sel", 0, -1, 0x7c, 7, 0}, {"fw", 0, -1, 0x68, 0xff00, 0x300},
	{"ifdis", 0, -1, 0x64, 1, 0}, {"status", 0, -1, 0x40, 0x1001, 0}, {"div", 0, -1, 0x48, ~0u, 0x21}, {"timing", 0, -1, 0x278, ~0u, 0x302c16}, {"gsi", 0, -1, 0xe18, 0xf, 0}};
enum {From = sizeof from / sizeof from[0]};
static uint32_t *value_of(unsigned i) {return from[i].pin ? &W.pin[from[i].pin] : from[i].gcc >= 0 ? &W.gcc[from[i].gcc] : &W.se[from[i].se / 4];}
static bool all_good(void) {(void)clocked(); for (unsigned i = 0; i < From; i++) if ((*value_of(i) & from[i].mask) != from[i].good) return false; return true;}

/* The table of report.md: states by what they do, each with and without a sleep's hold, with the screen lit and dark */
enum {New, Looked, Open, Waiting, Playing, Ending, Asked, Broken, States};
static unsigned long hits[Events][States][2][2];
static unsigned now_in(void) {return h.state == Off ? strcmp(h.why, "asked for") ? Broken : Asked : h.off ? Ending : h.asked ? W.gone ? Playing : Waiting : h.state;}
static void hit(enum event e) {hits[e][now_in()][wuji_sleep_hold][dark()]++;}
static bool can_be(enum event e, unsigned s, unsigned hold)
{
	switch (e) {
	case Busy2: return hold && (s == New || s >= Asked);            /* after a no nothing begins until the hold is over */
	case HoldOn: return !hold;
	case HoldOff: return hold;
	case WakeGood: case WakeBad: return !hold && s == New;
	case Done: case Overdue: return s == Playing || s == Ending;
	default: return true;
	}
}

static void boot(const char *name, uint64_t a, uint64_t b)
{
	scenario = name; arg1 = a; arg2 = b; scenarios++;
	memset(&W, 0, sizeof W);
	memset(&h, 0, sizeof h); memset(&now, 0, sizeof now); memset(io, 0, sizeof io); memset(&bus, 0, sizeof bus); memset(&odd, 0, sizeof odd);
	opened = false; locked = worker_there = taken = false; current = 0; oid = NULL; wuji_sleep_hold = 0;
	W.us = 1000000; W.arg = 1; W.offs = 5; W.darkFrom = W.darkTo = UINT64_MAX;
	W.gcc[Vote_] = 0x5a3c0200; W.gcc[Cfg] = 0x100000; W.gcc[Dfs] = 0x21;
	W.pin[56] = W.pin[57] = 3; W.pin[215] = W.pin[216] = 0x3c3; W.out[215] = W.out[216] = 2;
	W.se[0x68 / 4] = 0x301; W.se[0x48 / 4] = 0x21; W.se[0x278 / 4] = 0x302c16; W.se[0xe24 / 4] = 0x202029e4; W.se[0xe28 / 4] = 0x20204800;
	for (unsigned i = 0; i < 2; i++) {fresh(&W.chip[i]); W.chip[i].r[0x06] = 0x2f; W.chip[i].r[0x4c] = 0x40; W.chip[i].high = true;}      /* as Android leaves them */
}
static void start(void) {wuji_haptic_init(); IOSleep(1);}
static void go_dark(void) {W.offs += W.us >= W.darkFrom; W.darkFrom = W.us; W.darkTo = UINT64_MAX;}
static void hold_on(void) {hit(HoldOn); wuji_sleep_hold = 1;}
static void hold_off(void) {hit(HoldOff); W.woke |= W.asleep; W.asleep = false; wuji_sleep_hold = 0;}
static bool busy(void)                                  /* asked by the sleep, or by the look whether one could begin */
{
	const unsigned w = W.writes, r = W.reads;
	hit(W.asleep ? Busy2 : Busy1);
	const bool yes = wuji_haptic_busy();
	CHECK(w == W.writes && r == W.reads && !(W.asleep && yes));
	W.asleep = wuji_sleep_hold && !yes;
	return yes;
}
static void sleeps(void) {hold_on(); CHECK(!busy()); IOSleep(5000); CHECK(!busy()); hold_off();}
static char text[800];
static int sys(const char *value, size_t n)
{
	struct sysctl_req r = {value ? NULL : text, (void *)(uintptr_t)value, value ? 0 : sizeof text, n, 0};
	const bool first = W.woke && now_in() == New && !wuji_sleep_hold, is_dark = dark(), good = first && all_good();
	if (!value) memset(text, 0, sizeof text);
	const uint64_t at = W.us;
	const int err = value && W.noRoot && !(oid->oid_kind & CTLFLAG_ANYBODY) ? EPERM : oid->oid_handler(oid, NULL, 0, &r);       /* sysctl_root */
	CHECK(!value || W.us == at);                    /* whoever writes never waits */
	if (first && !err && (!value || *value != '0' || opened)) {hits[good ? WakeGood : WakeBad][New][0][is_dark]++; W.woke = false;}
	return err;
}
static int put(unsigned v)                              /* with its NUL, or without */
{
	static const char *const s[] = {"0", "1", "2", "3"};
	hit(v ? W123 : W0);
	const bool idle = !under_way();
	const int err = sys(s[v], 1 + v % 2);
	if (v && !err) {CHECK(idle); W.gone = false;}
	return err;
}
static const char *get(void) {hit(Look_); CHECK(!sys(NULL, 0)); CHECK(strstr(text, " rxfifo=")); return text;}
static bool says(const char *what) {return strstr(get(), what) != NULL;}
static void settle(void) {while (under_way()) delay(1000);}
static void rest(void) {if (W.us < h.next) delay((unsigned)(h.next - W.us));}       /* another tap may come */
static bool quiet(void) {return W.us >= W.chip[0].until && W.us >= W.chip[1].until;}
static unsigned goes(void) {return W.chip[0].goes + W.chip[1].goes;}
/* Off for good, for this reason: silent, and no access any more, whatever is asked. The resets are low, or nobody has touched anything */
enum how {Untouched, Low, NotLow};
static void is_off(const char *why, enum how how)
{
	static const char *const resets[] = {"untouched", "low", "not-low"};
	char want[100]; snprintf(want, sizeof want, "state=off resets=%s looked=", resets[how]);
	CHECK(h.state == Off && !strncmp(get(), want, strlen(want)) && quiet());
	snprintf(want, sizeof want, " looked=before why=%s last=", why); CHECK(strstr(text, want));
	if (how == Low) CHECK(!(W.out[215] & 2) && !(W.out[216] & 2) && !(clocked() && W.se[0xe1c / 4] & 4) && (strcmp(why, "asked for") || W.gap >= 100));
	const unsigned w = W.writes, r = W.reads;
	for (unsigned v = 1; v < 4; v++) CHECK(put(v) == ENXIO);
	CHECK(!put(0));
	hold_on(); CHECK(!busy() && !busy() && !put(0) && put(1) == ENXIO); hold_off();
	CHECK(put(1) == ENXIO);
	IOSleep(200);
	CHECK(!strncmp(get(), "state=off", 9) && w == W.writes && r == W.reads);
}
static void taps(unsigned v)                            /* one good tap */
{
	const unsigned l = W.chip[0].goes, r = W.chip[1].goes, plays = h.seen.plays, resets = W.resets;
	CHECK(!put(v));
	const uint64_t at = W.us;
	CHECK(!strncmp(get(), "state=ready resets=- looked=before why=- ", 41));
	CHECK(quiet() && W.us - at < 80000 && h.seen.plays == plays + 1 && h.seen.tap.end_ms <= 60 && (W.resets == resets || W.gap >= 100));
	CHECK(W.chip[0].goes == l + 1 && W.chip[1].goes == r + 1 && W.chip[0].r[0x1e] == levels[v - 1] && W.chip[1].r[0x1e] == levels[v - 1]);
	CHECK(W.chip[0].until < W.chip[1].until && W.chip[1].until - W.chip[0].until < 400);
	CHECK((h.seen.tap.during[0] & 15) == 6 && (h.seen.tap.during[1] & 15) == 6 && h.seen.tap.irq[0] == 1 && h.seen.tap.irq[1] == 1);
}

static void normal(void)
{
	boot("normal", 0, 0); start();
	CHECK(oid && !W.writes && !W.reads && !W.maps);                                   /* nothing at the start */
	CHECK(says("state=checked resets=- looked=now why=- ") && says(" div=21 ") && says(" timing=302c16 ") && says(" vote=5a3c0200 ") && says(" txfifo=202029e4 ") && !W.writes);
	const unsigned reads = W.reads;
	CHECK(says(" looked=now ") && W.reads > reads && !W.writes);                      /* every time */
	taps(3);
	CHECK(!strcmp(W.order, " gpio56=-1 gpio57=-1 gpio216=0 gpio215=0 gpio216=1 gpio215=1"
	    " 0:20=02 0:21=04 0:22=0f 0:4e=22 0:08=16 1:20=02 1:21=04 1:22=0f 1:4e=22 1:08=16 0:1d=9c 0:1e=1c 1:1d=9c 1:1e=1c 0:09=01 1:09=01"));
	CHECK(strstr(text, " id=9370,9370 ") && strstr(text, " after=f0,f0 irq=1,1 ") && h.seen.tap.end_ms >= 33 && h.seen.tap.end_ms < 38);
	const unsigned writes = W.writes, commands = W.commands; CHECK(says("state=ready resets=- looked=now why=- ") && says(" plays=1 ") && W.writes == writes && W.commands == commands);
	W.order[0] = 0; const uint64_t t = W.us; taps(3);
	CHECK(!strcmp(W.order, " 0:09=01 1:09=01") && h.seen.tap.go_us < 3000 && W.us - t < 50000);    /* the same again: GO alone */
	W.order[0] = 0; taps(1); CHECK(!strcmp(W.order, " 0:1d=8e 0:1e=0e 1:1d=8e 1:1e=0e 0:09=01 1:09=01"));
	W.order[0] = 0; taps(2); CHECK(!strcmp(W.order, " 0:1d=94 0:1e=14 1:1d=94 1:1e=14 0:09=01 1:09=01"));
	CHECK(!W.cancels && W.resets == 2 && h.seen.go_max_us >= h.seen.tap.go_us);
	CHECK(!put(0)); get(); is_off("asked for", Low);
	boot("off at once", 0, 0); start(); CHECK(!put(0)); get(); CHECK(!W.writes && !W.reads); is_off("asked for", Untouched);
	boot("off after the look", 0, 0); start(); get(); const unsigned r = W.reads; CHECK(!put(0)); get(); CHECK(!W.writes && W.reads == r); is_off("asked for", Untouched);
	for (unsigned i = 1; i < 4; i++) {boot("first tap", i, 0); start(); taps(i);}
	for (unsigned i = 0; i < 4; i++) {boot("pins muxed", i, 0); W.pin[56] = i & 1 ? 7 : 3; W.pin[57] = i & 2 ? 0x207 : 3; start(); taps(1);}
	boot("eGPIO", 0, 0); for (unsigned n = 215; n < 217; n++) W.pin[n] |= 1u << 11; start(); taps(1); CHECK(W.pin[215] >> 11 == 3);
	/* the longest text there can be */
	boot("text", 0, 0); start(); taps(1); h.off = true; memset(&h.seen, 0xff, sizeof h.seen); get();
}
/* The boot-arg, the thread, who may, and what */
static void closed(void)
{
	for (int a = -1; a < 4; a++) for (int t = 0; t < 2; t++) {
		if (a == 1 && !t) continue;
		boot("not enabled", (uint64_t)a, (uint64_t)t); W.arg = a; W.noThread = t; start();
		CHECK(!oid && !wuji_haptic_busy() && !W.reads && !W.writes && !W.maps);
	}
	boot("who and what", 0, 0); start();
	static const struct {const char *s; size_t n;} bad[] = {{"", 0}, {"", 1}, {"4", 1}, {"/", 1}, {"-1", 2}, {"10", 2}, {"1\n", 2}, {"01", 2}, {"1\0\0", 3}, {"3 28", 4}, {"9", 2}};
	for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) CHECK(sys(bad[i].s, bad[i].n) == EINVAL);
	CHECK(!W.reads && !W.writes && h.state == Unchecked && !h.asked && !h.off);
	struct sysctl_req size = {NULL, NULL, 0, 0, 0}; CHECK(!oid->oid_handler(oid, NULL, 0, &size) && size.out >= 700 && !W.reads);
	taken = true; CHECK(wuji_haptic_busy()); taken = false;
	/* nobody is woken up for nothing */
	boot("woken", 0, 0); start(); taps(1); hold_on(); CHECK(put(1) == EBUSY && put(0) == EBUSY); get(); CHECK(wake[1] == UINT64_MAX); hold_off(); CHECK(!put(0)); get(); CHECK(!put(0) && put(2) == ENXIO); get(); CHECK(wake[1] == UINT64_MAX);
}
/* Every bit of every known good value the other way round, met by a read, a tap or an off, before it was ever used, after a look, once it has worked, and
 * after a sleep: the value is told, and not one thing is written. */
static void values(void)
{
	for (unsigned i = 0; i < From; i++) for (unsigned bit = 0; bit < 32; bit++) for (unsigned before = 0; before < 4; before++) for (unsigned by = 0; by < 3; by++) {
		if (!(from[i].mask >> bit & 1) || (before < 2 && by == 2)) continue;                /* off before it was ever used looks at nothing */
		boot(from[i].name, bit, 10 * before + by); start();
		if (before == 1) get();
		if (before > 1) taps(1);
		if (before == 3) sleeps();
		*value_of(i) ^= 1u << bit;
		const uint32_t bad = *value_of(i), pins[4] = {W.pin[56], W.pin[57], W.pin[215], W.pin[216]};
		const unsigned writes = W.writes, commands = W.commands;
		if (by) CHECK(!put(by == 1 ? 3 : 0));
		char want[60]; snprintf(want, sizeof want, " %s=%x ", from[i].name, bad);
		CHECK(says(want) && W.commands == commands && W.writes == writes && *value_of(i) == bad && pins[0] == W.pin[56] && pins[1] == W.pin[57] && pins[2] == W.pin[215] && pins[3] == W.pin[216]);
		CHECK(W.out[215] == 2 && W.out[216] == 2);
		is_off(from[i].name, Untouched);
	}
	boot("the first of two", 0, 0); start(); W.gcc[Vote_] = W.se[0x64 / 4] = 0; W.gcc[Sahb] = 1u << 31; CHECK(says(" why=vote ") && says(" fw=0 "));      /* SE6 not looked at */
	boot("the first of two", 1, 0); start(); W.pin[215] = 8; W.gcc[Sahb] = 1u << 31; CHECK(says(" why=rst_r ") && says(" s_ahb=80000000 "));
	boot("the first of two", 2, 0); start(); W.pin[215] = 8; W.se[0x64 / 4] = 1; CHECK(says(" why=rst_r ") && says(" ifdis=1 "));
	for (unsigned i = 1; i <= Windows; i++) for (unsigned way = 0; way < 2; way++) {
		boot("mapping", i, way); W.noMap = i; start(); if (way) CHECK(!put(1)); get(); CHECK(!W.writes && !W.reads); is_off("mapping", Untouched);
	}
}
/* A pin that is not as it is set, as it is set; and one that is no more as we have left it: that is not ours, so nothing is written */
static void pins(void)
{
	for (unsigned n = 56; n < 58; n++) {
		boot("SE6's pin stays", n, 0); start(); odd.n = n; odd.how = Stuck; CHECK(!put(1)); get(); CHECK(!W.commands); is_off("bus pins", Low);
		boot("SE6's pin, taken", n, 0); start(); odd.n = n; odd.how = Taken; CHECK(!put(1)); get(); CHECK(!W.commands); is_off("bus pins", Low);
		boot("SE6's pin, unclaimed", n, 0); start(); odd.n = n; odd.how = Unclaimed; CHECK(!put(1)); get(); CHECK(!W.commands); is_off("bus pins", Low);
		boot("a line held down", n, 0); start(); W.low_line = n; CHECK(!put(1)); get(); CHECK(!W.commands); is_off("bus pins", Low);
	}
	for (unsigned n = 215; n < 217; n++) for (int how = Stuck; how <= Taken; how++) {
		boot("a reset", n, (uint64_t)how); start(); odd.n = n; odd.how = (typeof(odd.how))how; CHECK(!put(1)); get(); CHECK(!W.commands && W.resets == (how == Stuck ? 1u : how == NeverHigh ? 3u : 2u));
		is_off("reset pins", how == NeverHigh ? Low : NotLow);
		if (how == NeverHigh) continue;
		boot("a reset, at the end", n, (uint64_t)how); start(); taps(1); odd.n = n; odd.how = (typeof(odd.how))how; CHECK(!put(0)); get(); CHECK(strstr(W.log, "resets not-low")); is_off("asked for", NotLow);
	}
	static const struct {unsigned n; uint32_t control; bool level;} gone[] = {{56, 4, false}, {57, 4, false}, {56, 0, true}, {57, 0, true}, {56, 1u << 11, false}, {215, 0x200, false},
		{216, 0x200, false}, {215, 1u << 11, false}, {216, 1u << 11, false}, {215, 0, true}, {216, 0, true}};
	for (unsigned i = 0; i < sizeof gone / sizeof gone[0]; i++) for (unsigned by = 0; by < 3; by++) {
		boot("not as we left it", i, by); start(); taps(1);
		W.pin[gone[i].n] ^= gone[i].control; if (gone[i].level && gone[i].n < 58) W.low_line = gone[i].n; else if (gone[i].level) W.out[gone[i].n] = 0;
		const uint32_t was = W.pin[gone[i].n]; const unsigned writes = W.writes, commands = W.commands;
		if (by) CHECK(!put(by == 1 ? 3 : 0));
		get(); CHECK(W.writes == writes && W.commands == commands && W.pin[gone[i].n] == was); is_off("pins", Untouched);
	}
}
/* Each command of the first tap, and of a later one, fails in each way. And SE6's clock stops around the time at which it would be cancelled */
static void transfers(void)
{
	static const char *const why[] = {"", "timeout", "timeout", "no answer"};
	unsigned seen[2] = {0, 0};
	for (unsigned later = 0; later < 2; later++) {
		boot("count", later, 0); start(); if (later) taps(1);
		const unsigned before = W.commands; taps(3); const unsigned all = W.commands - before; CHECK(all > 20);
		for (unsigned n = 1; n <= all; n++) for (int how = Hangs; how <= Nack; how++) {
			boot("transfer", n, (uint64_t)how + 10 * later); start(); if (later) taps(1);
			W.bad = W.commands + n; W.how = (typeof(W.how))how;
			CHECK(!put(3)); settle(); CHECK(W.commands == W.bad && W.cancels == (how != Nack));       /* the last command; cancelled once */
			is_off(why[how], Low);
		}
		for (unsigned n = 1; n <= all; n += later ? 1 : 3) for (unsigned at = 4900; at <= 5400; at += 20) {
			boot("no clock for the cancel", n, at + 10000 * later); start(); if (later) taps(1);
			W.bad = W.commands + n; W.how = Hangs;
			CHECK(!put(3)); while (W.commands != W.bad) delay(10);
			W.dead = W.us + at; settle(); CHECK(W.cancels <= 1 && (W.cancels || !strcmp(h.why, "se6")));
			seen[W.cancels]++; is_off(strcmp(h.why, "se6") ? "timeout" : "se6", Low);
		}
	}
	CHECK(seen[0] > 100 && seen[1] > 100);
}
/* SE6's clock stops at any time of a tap */
static void clock_stops(void)
{
	for (unsigned later = 0; later < 2; later++) for (unsigned at = 0; at < 52000; at += at < 20000 || at > 34000 ? 20 : 500) {
		boot("clock", at, later); start(); if (later) taps(1);
		W.dead = W.us + at + 1;
		CHECK(!put(3)); settle();
		if (h.state == Off) {is_off("se6", Low); continue;}
		if (W.us < W.dead) delay((unsigned)(W.dead - W.us));                           /* it was over already: the next one sees it */
		rest(); const unsigned writes = W.writes; CHECK(!put(1)); settle(); CHECK(W.writes == writes); is_off("se6", Untouched);
	}
}
/* The chips: another one, one that was not reset, a register that does not take its value */
static void chips(void)
{
	static const uint8_t regs[] = {0x20, 0x21, 0x22, 0x4e, 0x08, 0x1d, 0x1e};
	for (unsigned c = 0; c < 2; c++) {
		for (unsigned i = 0; i < sizeof regs; i++) {
			boot("not taken", c, regs[i]); W.chip[c].lost = regs[i]; start(); CHECK(!put(3)); settle(); CHECK(!goes()); is_off("not taken", Low);
		}
		boot("no GO", c, 0); W.chip[c].lost = 0x09; start(); CHECK(!put(3)); CHECK(says("state=ready ") && !(h.seen.tap.irq[c] & 1) && (h.seen.tap.irq[!c] & 1));       /* seen, and harmless */
		boot("no GO the second time", c, 0); start(); taps(1); W.chip[c].lost = 0x09; CHECK(!put(3)); CHECK(says("state=ready ") && !(h.seen.tap.irq[c] & 1) && (h.seen.tap.irq[!c] & 1));
		/* no register of either is written unless both are what they should be */
		boot("mute", c, 0); W.chip[c].mute = 1; start(); CHECK(!put(3)); settle(); CHECK(!strchr(W.order, ':')); is_off("no answer", Low);
		for (unsigned id = 0; id < 17; id++) {
			boot("another chip", c, id); W.noReset = true; for (unsigned k = 0; k < 2; k++) fresh(&W.chip[k]);
			if (id < 16) W.chip[c].r[id < 8 ? 0x57 : 0x58] ^= (uint8_t)(1 << id % 8); else W.chip[c].r[0x58] = 0x80;
			start(); CHECK(!put(3)); settle(); CHECK(!strchr(W.order, ':') && !goes()); is_off("chip", Low);
		}
		static const uint8_t left[][2] = {{0x06, 0x2f}, {0x06, 0x51}, {0x4c, 0x40}, {0x18, 0x3e}, {0x18, 0x5e}, {0x18, 0x9e}, {0x3f, 1}, {0x3f, 6}};
		for (unsigned i = 0; i < sizeof left / 2; i++) {
			boot("not reset", c, i); W.noReset = true; for (unsigned k = 0; k < 2; k++) fresh(&W.chip[k]);
			if (left[i][0] == 0x3f) W.chip[c].left = left[i][1]; else W.chip[c].r[left[i][0]] = left[i][1];
			start(); CHECK(!put(3)); settle(); CHECK(!strchr(W.order, ':') && !goes()); is_off("not reset", Low);
		}
	}
}
/* 60 ms from before the first GO, by the clock: whatever takes the time. In time it is known to be over, or the resets are low right after */
static void in_time(void)
{
	const uint64_t end = MAX(W.chip[0].until, W.chip[1].until);
	settle();
	if (h.state != Off) {CHECK(h.state == Ready && h.seen.tap.end_ms <= 60 && end - W.go <= 60000 && W.i2c - W.go < 61500); return;}
	CHECK(!strcmp(h.why, "does not stop") && !W.cancels && W.low - W.go > 60000 && W.low < MAX(W.go + 61500, W.lateTo + 5000) && (W.lateTo || end - W.go > 58500));
	is_off("does not stop", Low);
}
static void deadline(void)
{
	unsigned long good = 0, over = 0;
	for (unsigned c = 1; c < 4; c++) for (unsigned stretch = 0; stretch <= 300; stretch += stretch < 90 || stretch > 120 ? 5 : 1) {
		boot("does not stop", c, stretch); start(); for (unsigned i = 0; i < 2; i++) if (c >> i & 1) W.chip[i].stretch = stretch;
		CHECK(!put(2)); while (!W.gone || W.us - W.go < 1000) delay(100);
		in_time(); if (h.state == Off) over++; else {good++; W.chip[0].stretch = W.chip[1].stretch = 0; taps(1);}
	}
	static const unsigned late[] = {3, 10, 20, 22, 24, 25, 26, 27, 28, 30, 40, 100, 510};
	for (unsigned at = 0; at < 38; at++) for (unsigned i = 0; i < sizeof late / sizeof late[0]; i++) {       /* the worker is not let run for so long */
		boot("late", at, late[i]); start(); taps(1); CHECK(!put(2)); while (!W.gone) delay(20);
		W.lateAt = W.go + at * 1000; W.late = late[i] * 1000;
		in_time(); if (h.state == Off) over++; else good++;
	}
	CHECK(good > 200 && over > 50);
	for (unsigned c = 0; c < 2; c++) for (unsigned left = 1; left < 16; left++) {
		boot("never idle", c, left); start(); taps(1); CHECK(!put(1)); while (!W.gone) delay(20);
		W.chip[c].left = (uint8_t)left; settle(); CHECK(W.low - W.go < 61500); is_off("does not stop", Low);
	}
	for (unsigned at = 0; at < 18; at++) {boot("late before GO", at, 0); start(); W.lateAt = W.us + at * 1000; W.late = 510000; CHECK(!put(1)); settle(); CHECK(h.state == Ready && h.seen.plays == 1);}
}
/* Each bit of SYSINT, of either chip, at any time: before the reset it is cleared with it; seen before GO there is none; else after the tap, or before the next */
static void chip_faults(void)
{
	unsigned long none = 0, after = 0, next = 0;
	for (unsigned later = 0; later < 2; later++) for (unsigned c = 0; c < 2; c++) for (unsigned bit = 0; bit < 8; bit++) for (unsigned at = 0; at < 60000; at += at < 24000 ? 170 : 1900) {
		boot("fault", at, 100 * later + 10 * c + bit); start(); if (later) taps(1);
		const unsigned before = goes(); const bool bad = 0x26 >> bit & 1;
		W.fault.on = true; W.fault.chip = c; W.fault.bits = (uint8_t)(1 << bit); W.fault.at = W.us + at;
		CHECK(!put(1)); settle();
		CHECK((h.state == Off) == W.faulty && (bad || !W.faulty));                     /* and no GO behind one that was seen: at each GO */
		if (h.state == Off) {if (goes() == before) none++; else after++; is_off("voltage, current or heat", Low); continue;}
		if (!bad) continue;
		if (W.us < W.fault.at) IOSleep(60);
		const unsigned n = goes(); faults_come(); const bool there = W.chip[c].r[0x02] & 0x26; CHECK(!put(2)); settle();
		CHECK(there == (h.state == Off) && goes() == n + (there ? 0 : 2)); if (there) {next++; is_off("voltage, current or heat", Low);}
	}
	CHECK(none > 100 && after > 20 && next > 20);
}
/* The screen goes dark at any time of a tap, for good or for 1 ms: before GO there is none, and that is no fault; behind it the tap ends as always */
static void screen(void)
{
	unsigned long none = 0, all = 0;
	for (unsigned later = 0; later < 2; later++) for (unsigned blink = 0; blink < 2; blink++) for (unsigned at = 0; at < 60000; at += at < 24000 ? 90 : 1900) {
		boot("screen", at, 10 * later + blink); start(); if (later) taps(1);
		const unsigned before = goes(), plays = h.seen.plays;
		CHECK(!put(3)); W.darkFrom = W.us + at; if (blink) W.darkTo = W.darkFrom + 1000;
		settle();
		const bool dropped = goes() == before; dropped ? none++ : all++;
		CHECK(h.state == Ready && !h.why && h.seen.plays == plays + !dropped && dropped == (W.darkFrom <= W.go) && (dropped || goes() == before + 2));
		if (W.us < W.darkFrom + 1000) IOSleep(60);
		const unsigned r = W.reads; if (!blink) {CHECK(put(1) == EBUSY && W.reads == r); W.darkTo = W.us;}
		W.gone = false; rest(); taps(1);
	}
	CHECK(none > 100 && all > 20);
}
/* Somebody else writes, reads, or the machine goes to sleep, at any time of a tap; and what comes after */
static void others(void)
{
	for (unsigned later = 0; later < 2; later++) for (unsigned what = 0; what < 7; what++) for (unsigned at = 0; at < 54000; at += at < 13000 || at > 32000 ? 90 : 700) {
		boot("others", at, what + 10 * later); start(); if (later) taps(1);
		CHECK(!put(3)); const uint64_t asked = W.us; delay(at);
		const bool on = under_way(); const unsigned n = goes();
		if (what > 4) {
			hold_on(); CHECK(busy() == on && h.state == (on ? later ? Ready : Unchecked : Unchecked));
			for (unsigned v = 0; v < 4; v++) CHECK(put(v) == EBUSY);
			const bool was = under_way(); CHECK(!strncmp(get(), was ? "state=ready" : "state=unchecked", 11) && strstr(text, " looked=before "));
			CHECK(!busy() && h.state == Unchecked);                            /* asked again, as before the cores stop */
			for (unsigned v = 0; v < 4; v++) CHECK(put(v) == EBUSY);
			get(); IOSleep(20); CHECK(!busy()); hold_off();                    /* and until here there was no access: W.asleep */
			W.order[0] = 0; const unsigned resets = W.resets, writes = W.writes;
			if (what == 6) {CHECK(!put(0)); settle(); CHECK(!strcmp(W.order, " gpio216=0 gpio215=0") && W.resets == resets + 2 && W.writes > writes); is_off("asked for", Low); continue;}
			taps(3); CHECK(W.resets == resets + 2 && strstr(W.order, " gpio216=0 gpio215=0 gpio216=1 gpio215=1 "));
			continue;
		}
		if (what == 4) {CHECK(!strncmp(get(), "state=ready", 11)); rest(); taps(1); continue;}
		if (what && !on && W.us < asked + 40000) {CHECK(put(what) == EAGAIN && !under_way()); delay((unsigned)(asked + 40000 - W.us));}
		CHECK(put(what) == (what && on ? EBUSY : 0));
		if (what && on) {CHECK(says("state=ready ")); IOSleep(100); CHECK(goes() == 2 + 2 * later); continue;}       /* nothing is kept for later */
		if (what) {CHECK(says("state=ready ") && goes() == n + 2); continue;}
		for (unsigned v = 1; v < 4; v++) CHECK(put(v) == ENXIO);
		CHECK(!put(0)); settle(); CHECK(goes() == 2 + 2 * later); is_off("asked for", Low);       /* behind the tap */
	}
	boot("a sleep before anything", 0, 0); start(); sleeps(); CHECK(says("state=checked ")); taps(3);
	boot("a sleep called off right after a tap", 0, 0); start(); CHECK(!put(1)); while (under_way()) delay(1); hold_on(); CHECK(!busy()); hold_off(); CHECK(!put(1)); settle(); CHECK(W.gap >= 100 && W.gap < 200 && goes() == 4);
	boot("off in the look", 0, 0); start(); hit(Look_); h.asked = Look; thread_wakeup(&h); CHECK(!put(0)); settle(); CHECK(!W.writes); is_off("asked for", Untouched);
	/* a round that was called off before it came to us */
	boot("no sleep", 0, 0); start(); taps(1); hold_on(); CHECK(put(1) == EBUSY && says("state=ready resets=- looked=before ")); hold_off();
	W.order[0] = 0; taps(1); CHECK(!strcmp(W.order, " 0:09=01 1:09=01"));
}

/* Every cell of the table. A state is built, the event comes, and then it runs to its end */
static const unsigned ways[States] = {2, 2, 1, 3, 1, 3, 2, 2};
static void build(unsigned s, unsigned way)
{
	start();
	if (s == Broken && !way) W.se[0x64 / 4] = 1;
	if (s >= Open ? !(s == Asked && !way) && !(s == Broken && !way) && !(s == Waiting && way == 2) : way) taps(1);
	if (s <= Looked && way) sleeps();                       /* opened once: the resets are high, by us */
	if (s == Looked || (s == Broken && !way)) get();
	if (s == Broken && way) W.chip[1].stretch = 300;
	if (s == Waiting || s == Playing || (s == Ending && way != 1) || (s == Broken && way)) CHECK(!put(3));
	if ((s == Waiting && way) || (s == Ending && way == 2)) delay(300);
	if (s == Playing || (s == Ending && !way)) while (!W.gone || W.us - W.go < 5000) delay(100);
	if (s == Ending || s == Asked) CHECK(!put(0));
	if (s == Asked || s == Broken) settle();
}
static void cell(unsigned s, unsigned way, unsigned hold, unsigned is_dark, enum event e, unsigned by)
{
	boot("cell", 1000 * s + 100 * way + 10 * hold + is_dark, 10 * (unsigned)e + by);
	build(s, way);
	if ((e == WakeGood || e == WakeBad) && !W.woke) sleeps();
	if (is_dark) go_dark();
	if (hold) hold_on();
	CHECK(now_in() == s);
	const unsigned w = W.writes, r = W.reads, n = goes(), plays = h.seen.plays, resets = W.resets;
	const bool ours = opened, begun = s == Playing || (s == Ending && !way), plays_on = begun || (((s == Waiting) || (s == Ending && way == 2)) && !is_dark);
	unsigned to = s <= Open ? s : s <= Playing ? Open : s <= Asked ? Asked : Broken, more = plays_on && !begun ? 2 : 0;       /* by itself */
	const char *why = s == Broken ? way ? "does not stop" : "ifdis" : "asked for";
	enum how how = s == Broken ? way ? Low : Untouched : ours || s == Waiting ? Low : Untouched;
	bool nothing = true, tapped = plays_on;                 /* the event by itself touches nothing and changes nothing */
	int err;
	switch (e) {
	case W0:
		err = put(0); CHECK(err == (hold && s < Ending ? EBUSY : 0));
		if (!err && s < Ending) {to = Asked; nothing = false; CHECK(now_in() == Ending);}
		break;
	case W123:
		err = put(by); CHECK(err == (s >= Ending ? ENXIO : s >= Waiting || hold || is_dark ? EBUSY : 0));
		if (!err) {to = Open; more = 2; nothing = false; tapped = true; CHECK(now_in() == Waiting);}
		break;
	case Look_: {
		const bool fresh_ = s < Waiting && !hold;
		get(); CHECK(strstr(text, fresh_ ? " looked=now " : " looked=before "));
		if (s < Waiting) CHECK(W.writes == w && (W.reads > r) == fresh_ && W.commands == (ours ? W.commands : 0));
		if (fresh_ && s == New) to = Looked;
		nothing = !fresh_ && (s < Waiting || s > Ending);
		if (s >= Waiting && s <= Ending) CHECK(!under_way());
		break;
	}
	case Busy1:
		CHECK(busy() == (s >= Waiting && s <= Ending)); if (s < Waiting) {to = New; nothing = false; CHECK(W.reads == r && W.writes == w && now_in() == New);}
		break;
	case Busy2: CHECK(!busy()); CHECK(!busy()); break;
	case HoldOn: hold_on(); hold = 1; break;
	case HoldOff: hold_off(); hold = 0; break;
	case WakeGood:
		nothing = false; if (by == 1) {to = Open; more = 2; tapped = true; CHECK(!put(1));} else if (by) {to = Asked; CHECK(!put(0));} else {to = Looked; get(); CHECK(W.writes == w);}
		break;
	case WakeBad:
		nothing = false; to = Broken; why = "timing"; how = Untouched; W.se[0x278 / 4]++;
		if (by) CHECK(!put(by == 1 ? 1 : 0)); else get();
		break;
	case Done: nothing = false; break;
	case Overdue: nothing = false; to = Broken; why = "does not stop"; how = Low; tapped = false; W.chip[1].stretch = 300; if (begun) W.chip[1].until += 100000; if (begun) more = 0; break;
	case ClockStops:
		hit(ClockStops); W.gcc[Se6] |= 1u << 31;
		if (s < Waiting) {
			if (hold) {get(); CHECK(W.reads == r); hold_off(); hold = 0;}
			CHECK(now_in() == s); get(); CHECK(W.writes == w);
		}
		if (s <= Ending) {nothing = false; tapped = false; more = 0; to = Broken; why = "se6"; how = s < Waiting || (s == Waiting && !way) || (s == Ending && way == 1) ? Untouched : Low;}
		break;
	case Fault:
		hit(Fault); W.chip[1].r[0x02] |= 0x20;
		if (s < Waiting) {
			if (hold) {hold_off(); hold = 0;}
			CHECK(now_in() == s && W.reads == r); W.darkTo = W.us; nothing = false;
			if (s == Open) {CHECK(!put(1)); to = Broken; more = 0; why = "voltage, current or heat"; how = Low;} else {taps(1); to = Open; more = 2; tapped = true;}
		} else if (s <= Ending && !(s == Ending && way == 1)) {nothing = false; to = Broken; tapped = false; more = 0; why = "voltage, current or heat"; how = Low;}
		break;
	default: break;
	}
	if (nothing) CHECK(now_in() == s && W.reads == r && W.writes == w);
	settle();
	if (hold) hold_off();
	CHECK(now_in() == to && goes() == n + more && h.seen.plays == plays + tapped);
	if (to < Waiting) CHECK(W.resets == resets + (more && s != Open && !(s == Waiting && way < 2) && s != Playing ? 2 : 0) || (s == Waiting && way == 2));
	else is_off(why, how);
}
static void cells(void)
{
	for (unsigned e = 0; e < Events; e++) for (unsigned s = 0; s < States; s++) for (unsigned way = 0; way < ways[s]; way++) for (unsigned hold = 0; hold < 2; hold++)
		for (unsigned d = 0; d < 2; d++) for (unsigned by = 0; by < 4; by++) {
			if (!can_be((enum event)e, s, hold)) continue;
			if (e == W123 ? !by : e == WakeGood || e == WakeBad ? by > 2 || (by == 1 && d) || (by == 2 && !way) : by) continue;       /* these would not look */
			if ((e == Done || e == Overdue) && s == Ending && (way == 1 || (way == 2 && d))) continue;                                /* without a tap */
			cell(s, way, hold, d, (enum event)e, by);
		}
}

/* Who asks, for what, in which state, with and without a hold, lit and dark, with the taps used up or not. Whatever is refused changes nothing at all, and
 * wakes nobody; nobody but root is told anything */
enum {Tap, Zero, Read, Size, Garbage, Asks};
static unsigned long asks[2][Asks][States][2][2];
static void who(void)
{
	static const struct {const char *s; size_t n; unsigned what;} say[] = {{"1", 1, Tap}, {"1", 2, Tap}, {"2", 1, Tap}, {"2", 2, Tap}, {"3", 1, Tap}, {"3", 2, Tap}, {"0", 1, Zero}, {"0", 2, Zero},
		{NULL, 1, Read}, {NULL, 0, Size}, {"", 1, Garbage}, {"4", 1, Garbage}, {"/", 1, Garbage}, {"-1", 2, Garbage}, {"10", 2, Garbage}, {"1\n", 2, Garbage}, {"01", 2, Garbage}, {" 1", 2, Garbage},
		{"1\0\0", 3, Garbage}, {"3 28", 4, Garbage}, {"off", 3, Garbage}, {"off", 4, Garbage}, {"check", 5, Garbage}, {"\1", 1, Garbage}};
	for (unsigned s = 0; s < States; s++) for (unsigned way = 0; way < ways[s]; way++) for (unsigned i = 0; i < 64; i++) for (unsigned k = 0; k < sizeof say / sizeof say[0]; k++) {
		const unsigned user = i & 1, hold = i >> 1 & 1, is_dark = i >> 2 & 1, used = i >> 3 & 3, both_ = i >> 5, what = say[k].what;
		if (both_ && what > Zero && what != Garbage) continue;                               /* a write that would like to read, too */
		boot("who", 1000 * s + 100 * way + k, i);
		build(s, way);
		if (is_dark) go_dark();
		if (hold) hold_on();
		CHECK(now_in() == s);
		h.next = W.us + (used == 1); h.again[h.oldest] = W.us + (used == 2);               /* 3: as 0 */
		const int want = what == Garbage ? EINVAL : user && what != Tap ? EPERM : what == Read || what == Size ? 0 : what == Zero ? s < Ending && hold ? EBUSY : 0 :
		    s >= Ending ? ENXIO : s >= Waiting || hold || is_dark ? EBUSY : used == 1 || used == 2 ? EAGAIN : 0;
		static typeof(h) was; memcpy(&was, &h, sizeof h);
		const unsigned w = W.writes, r = W.reads, n = goes(); const uint64_t at = W.us, sleeps_to = wake[1];
		memset(text, 0, sizeof text); W.log[0] = 0; W.noRoot = user;
		struct sysctl_req q = {what == Size || (!both_ && say[k].s) ? NULL : text, (void *)(uintptr_t)say[k].s, what == Size ? 0 : sizeof text, say[k].s ? say[k].n : 0, 0};
		const int err = say[k].s && user && !(oid->oid_kind & CTLFLAG_ANYBODY) ? EPERM : oid->oid_handler(oid, NULL, 0, &q);
		CHECK(err == want && !text[0] == (err || what != Read) && (q.out == 0) == (err || what < Read));
		asks[user][what][s][hold][is_dark]++;
		if (what != Read || err) CHECK(W.us == at && W.reads == r && W.writes == w);
		if (err || what == Size) CHECK(!memcmp(&was, &h, sizeof h) && wake[1] == sleeps_to && !W.log[0]);
		else if (what == Tap) CHECK(h.asked == (unsigned)(say[k].s[0] - '0') && !h.off && h.at == at && h.next == at + 40000);
		else if (what == Read) CHECK(!memcmp(&was.next, &h.next, sizeof h - offsetof(typeof(h), next)));                       /* not a tap */
		if (!err && what == Read) CHECK(strstr(text, s < Waiting && !hold ? " looked=now " : " looked=before "));
		if (!err && what == Tap) {W.gone = false; settle(); CHECK(goes() == n + 2 && now_in() == Open);}
	}
}
/* Somebody writes all the time, for 25 s, root, others, or both in turn: there is a tap whenever there may be one, counted here, and no other */
static void limit(void)
{
	static const unsigned every[] = {500, 1000, 7000, 10000, 13000, 39999, 40000, 40001, 99000, 99999, 100000, 101000, 250000};
	for (unsigned e = 0; e < sizeof every / sizeof every[0]; e++) for (unsigned by = 0; by < 3; by++) {
		boot("limit", every[e], by); start();
		static uint64_t taps_[4000]; unsigned n = 0, answers[2][3] = {{0}};
		const uint64_t from = W.us;
		for (unsigned i = 0; W.us < from + 25000000; i++, delay(every[e])) {
			const bool on = under_way(); unsigned recent = 0;
			for (unsigned k = n; k-- && W.us - taps_[k] < 10000000;) recent++;
			const bool may = (!n || W.us - taps_[n - 1] >= 40000) && recent < 100;
			CHECK(recent <= 100);
			W.noRoot = by == 1 || (by == 2 && i % 2);
			const int err = put(1 + i % 3);
			CHECK(err == (on ? EBUSY : may ? 0 : EAGAIN));
			if (!err) taps_[n++] = W.us;
			answers[W.us >= from + 10000000][!err ? 0 : err == EBUSY ? 1 : 2]++;
		}
		settle();
		CHECK(goes() == 2 * n && h.seen.plays == n && h.state == Ready && !W.log[0] && (every[e] > 13000 || (n > 290 && n <= 300)) && (every[e] < 100000 || n == 25000000 / every[e] + !!(25000000 % every[e])));
		if (every[e] == 10000) {CHECK(answers[0][0] == 100 && answers[0][0] + answers[0][1] + answers[0][2] == 1000);
			if (!by) printf("1000 writes in 10 s: %u taps, %u EBUSY, %u EAGAIN\n", answers[0][0], answers[0][1], answers[0][2]);}
	}
}

/* What kern.wuji_haptic says, for whoever has to read it: a name, a tab and the text */
static void say(const char *name) {printf("%s\t%s\n", name, get());}
static void texts(void)
{
	boot("text", 0, 0); start(); hold_on(); say("unchecked"); hold_off(); say("checked"); hold_on(); say("checked-before"); hold_off();
	W.lateAt = 0; W.late = 510000; delay(1); CHECK(!put(1)); say("tap1-busy"); settle(); say("tap1-late");
	boot("text", 0, 0); start(); get();
	for (unsigned i = 1; i < 4; i++) {CHECK(!put(i)); char name[12]; snprintf(name, sizeof name, "tap%u", i); say(name); strcat(name, "-now"); say(name);}
	CHECK(!put(0)); say("off");
	boot("text", 1, 0); start(); CHECK(!put(0)); say("off-unopened");
	boot("text", 2, 0); W.se[0x64 / 4] = 1; start(); say("no-fifo"); say("no-fifo-before");
	boot("text", 3, 0); start(); W.chip[1].stretch = 300; CHECK(!put(1)); say("stuck");
	boot("text", 4, 0); start(); W.chip[1].lost = 9; CHECK(!put(1)); say("no-go");
	boot("text", 5, 0); start(); W.bad = 9; W.how = Hangs; CHECK(!put(1)); say("timeout");
	boot("text", 6, 0); start(); taps(1); odd.n = 215; odd.how = Stuck; CHECK(!put(0)); say("not-low");
	boot("text", 7, 0); start(); get(); W.gcc[Se6] |= 1u << 31; say("no-clock");
	boot("text", 8, 0); start(); CHECK(!put(1)); go_dark(); say("dropped");
	boot("text", 9, 0); start(); taps(1); sleeps(); W.pin[215] = 0x208; CHECK(!put(0)); say("off-not-ours");
}

int main(int argc, char **argv)
{
	if (argc > 1 && !strcmp(argv[1], "texts")) {texts(); return 0;}
	const bool table = argc > 1 && !strcmp(argv[1], "hits"); if (table) argc = 1;
	static const struct {const char *name; void (*f)(void);} parts[] = {{"normal", normal}, {"closed", closed}, {"values", values}, {"pins", pins}, {"transfers", transfers}, {"clock", clock_stops},
		{"chips", chips}, {"deadline", deadline}, {"faults", chip_faults}, {"screen", screen}, {"others", others}, {"cells", cells}, {"who", who}, {"limit", limit}};
	setvbuf(stdout, NULL, _IOLBF, 0);
	for (unsigned i = 0; i < sizeof parts / sizeof parts[0]; i++) if (argc < 2 || !strcmp(argv[1], parts[i].name)) {
		const unsigned long s = scenarios, c = checks; parts[i].f(); if (!table) printf("%-9s %lu scenarios, %lu checks\n", parts[i].name, scenarios - s, checks - c);
	}
	if (argc > 1) return 0;
	static const char *const events[] = {"write 0", "write 1-3", "read", "busy?", "busy again?", "hold", "hold over", "woke, good", "woke, bad", "done", "overdue", "clock stops", "fault"};
	unsigned wrong = 0;
	for (unsigned e = 0; e < Events; e++) {
		printf(table ? "%s" : "%-12s", events[e]);
		for (unsigned s = 0; s < States; s++) {
			char t[60]; snprintf(t, sizeof t, "%lu/%lu/%lu/%lu", hits[e][s][0][0], hits[e][s][0][1], hits[e][s][1][0], hits[e][s][1][1]); printf(table ? "\t%s" : " %-19s", t);
			for (unsigned i = 0; i < 4; i++) if (!hits[e][s][i / 2][i % 2] == can_be((enum event)e, s, i / 2)) {wrong++; printf("<-");}
		}
		putchar('\n');
	}
	static const char *const what[] = {"1-3", "0", "read", "size", "else"};
	for (unsigned i = 0; i < 2 * Asks; i++) {
		printf(table ? "%s %s" : "%-5s%-7s", i < Asks ? "root" : "user", what[i % Asks]);
		for (unsigned s = 0; s < States; s++) {
			const unsigned long (*n)[2] = asks[i / Asks][i % Asks][s];
			char t[60]; snprintf(t, sizeof t, "%lu/%lu/%lu/%lu", n[0][0], n[0][1], n[1][0], n[1][1]); printf(table ? "\t%s" : " %-19s", t);
			for (unsigned k = 0; k < 4; k++) if (!n[k / 2][k % 2]) {wrong++; printf("<-");}
		}
		putchar('\n');
	}
	unsigned met = 0, none = 0;
	for (unsigned i = 0; i < Events * States * 4; i++) if (can_be((enum event)(i / (States * 4)), i / 4 % States, i / 2 % 2)) met++; else none++;
	if (wrong) {printf("FAIL %u cells were never met, or cannot be and were\n", wrong); return 1;}
	if (!table) printf("%u cells met, %u cannot be and were not, %u of who asks met; still playing, in time: %lu\nPASS %lu scenarios, %lu checks\n", met, none, 2 * Asks * States * 4, still, scenarios, checks);
	return 0;
}
