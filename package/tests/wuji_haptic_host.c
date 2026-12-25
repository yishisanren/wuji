/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * WujiHaptic.c and the real GeniI2c.c on a model of the clocks, the pins, SE6 and the two chips (wuji_haptic_host.sh). Time is simulated; the worker and
 * whoever writes and reads kern.wuji_haptic are two tasks that change only where one of them waits, so that every such place can be met on purpose.
 * Checked at every access: no lock held; no SE6 without its clocks; no register but those meant; nothing to a chip in reset; no GO unless both levels
 * are 28 at most, without boost, in CONT mode, with small counts.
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
enum {OID_AUTO = -1, CTLTYPE_STRING = 3, CTLFLAG_LOCKED = 0x800000, CTLFLAG_OID2 = 0x400000, SYSCTL_OID_VERSION = 1, KERN_SUCCESS = 0, VM_WIMG_IO = 7,
	LCK_SLEEP_DEFAULT = 0, THREAD_UNINT = 0};
#undef __unused
#define __unused __attribute__((unused))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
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
struct chip {uint8_t r[256]; uint64_t up, until; bool high; uint8_t left, lost, mute; unsigned stretch, goes;};
static struct {
	uint64_t us, dead;                              /* the time; when SE6's clock stops, 0 never */
	uint32_t gcc[GccWords], pin[217], out[217], se[0x4000 / 4];
	struct chip chip[2];                            /* left, right */
	unsigned writes, reads, commands, cancels, resets, bad, maps, noMap;       /* bad: this command, counted from 1, ... */
	enum {Fine, Hangs, HangsForGood, Nack} how;     /* ... does this */
	bool noReset, noThread, noRoot;
	int arg;                                        /* the boot-arg, -1: none */
	/* the command under way */
	unsigned op, to, got, words;
	uint8_t bytes[8], pointer;
	uint64_t done;
	uint32_t status, rx;
	unsigned hits[4][16];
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
}
static uint64_t ends(const struct chip *c) {return c->until;}
static uint8_t chip_read(struct chip *c, uint8_t reg)
{
	uint8_t v = c->r[reg];
	if (reg == 0x3f) v = W.us < ends(c) ? (ends(c) - W.us > c->r[0x21] * 2940u ? 0xf6 : 0xfb) : 0xf0 | c->left;
	if (reg == 0x02) {
		if (c->goes && W.us >= ends(c)) v |= 1;
		c->r[0x02] = 0;
	}
	return v;
}
static void chip_write(unsigned n, uint8_t reg, uint8_t v)
{
	struct chip *c = &W.chip[n];
	CHECK(memchr(may_write, reg, sizeof may_write));
	note(" %u:%02x=%02x", n, reg, v);
	if (c->lost && c->lost == reg) return;
	if (reg != 0x09) {
		CHECK(W.us >= ends(c));                 /* not while it plays */
		c->r[reg] = v;
		return;
	}
	CHECK(v == 1 && W.us >= ends(c) && !(c->r[0x06] & 0x60) && c->r[0x08] == 0x16 && !(c->r[0x4c] & 0x40));
	for (unsigned i = 0; i < 2; i++) CHECK(W.chip[i].r[0x1d] >> 7 && (W.chip[i].r[0x1d] & 0x7f) <= 28 && W.chip[i].r[0x1e] <= 28 && W.chip[i].r[0x1d] - 0x80 == W.chip[i].r[0x1e]);
	CHECK(c->r[0x1f] + c->r[0x20] == 6 && c->r[0x21] == 4 && c->r[0x22] == 15 && (c->r[0x4e] & 7) == 2);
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
	if (!high && !W.noReset) fresh(c);
	if (high && !c->high) c->up = W.us;
	if (high != c->high) W.resets += !high;
	c->high = high;
}
static int stuck_pin;                                   /* this one does not move any more */
void wuji_audio_gpio(unsigned n, unsigned func, unsigned pull, unsigned ma, int out)
{
	CHECK(!locked && (n == 56 || n == 57 || n == 215 || n == 216));
	CHECK(n > 57 ? !func && out >= 0 : func == 1 && pull == 3 && out < 0);
	W.writes++;
	note(" gpio%u=%d", n, out);
	if (stuck_pin != (int)n) pin_out(n, pull | func << 2 | (ma / 2 - 1) << 6 | (out >= 0 ? 0x200 : 0), out);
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
	CHECK(!locked && worker_there && current == 1);
	W.reads++;
	const bool on = clocked();
	for (unsigned i = 0; i < sizeof gcc / sizeof gcc[0]; i++) if (a == gcc[i].a) return W.gcc[gcc[i].n];
	if (page >= 0xf100000) {
		const unsigned n = (page - 0xf100000) >> 12;
		CHECK((n == 56 || n == 57 || n == 215 || n == 216) && off <= 4);
		return off ? n > 57 ? W.out[n] | W.out[n] >> 1 : 1 : W.pin[n];
	}
	CHECK(page == 0xa98000);
	CHECK(on);
	finish();
	if (off == 0x610) return W.status;
	if (off == 0x804) return W.words;
	if (off == 0x780) {CHECK(W.words); W.words = 0; return W.rx;}
	return W.se[off / 4];
}
static void mmio_write(uintptr_t a, uint32_t v)
{
	const uint32_t off = (uint32_t)a - 0xa98000;
	CHECK(!locked && current == 1 && a >= 0xa98000 && off < 0x4000 && off != 0x48 && off != 0x278 && off != 0x7c);
	CHECK(clocked());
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
enum event {W0, W1, W2, W3, Read, Done, NotYet, Overdue, Timeout, Sleep, Wake, Events};
static unsigned long hits[4][Events];
static const char *const state_names[] = {"unchecked", "usable", "busy", "off"};
static unsigned now_in(void) {return h.state == Off ? 3 : under_way() ? 2 : h.state == Unchecked ? 0 : 1;}
static void hit(enum event e) {hits[now_in()][e]++;}

static void boot(const char *name, uint64_t a, uint64_t b)
{
	scenario = name; arg1 = a; arg2 = b; scenarios++;
	memset(&W, 0, sizeof W);
	memset(&h, 0, sizeof h); memset(&now, 0, sizeof now); memset(io, 0, sizeof io); memset(&bus, 0, sizeof bus);
	driven = false; locked = worker_there = taken = false; current = 0; oid = NULL; wuji_sleep_hold = 0; stuck_pin = 0;
	W.us = 1000000; W.arg = 1;
	W.gcc[Vote_] = 0x5a3c0200; W.gcc[Cfg] = 0x100000; W.gcc[Dfs] = 0x21;
	W.pin[56] = W.pin[57] = 3; W.pin[215] = W.pin[216] = 0x3c3; W.out[215] = W.out[216] = 2;
	W.se[0x68 / 4] = 0x301; W.se[0x48 / 4] = 0x11; W.se[0x278 / 4] = 0x130ec62; W.se[0xe24 / 4] = 0x202029e4; W.se[0xe28 / 4] = 0x20204800;
	for (unsigned i = 0; i < 2; i++) {fresh(&W.chip[i]); W.chip[i].r[0x06] = 0x2f; W.chip[i].r[0x4c] = 0x40; W.chip[i].high = true;}      /* as Android leaves them */
}
static void start(void) {wuji_haptic_init(); IOSleep(1);}
static char text[800];
static int sys(const char *value, size_t n)
{
	struct sysctl_req r = {value ? NULL : text, (void *)(uintptr_t)value, value ? 0 : sizeof text, n, 0};
	if (!value) memset(text, 0, sizeof text);
	return oid->oid_handler(oid, NULL, 0, &r);
}
static int put(unsigned v) {static const char *const s[] = {"0", "1", "2", "3"}; hit((enum event)v); return sys(s[v], 1 + v % 2);}       /* with its NUL, or without */
static const char *get(void) {hit(Read); CHECK(!sys(NULL, 0)); CHECK(strstr(text, " rxfifo=")); return text;}
static bool says(const char *what) {return strstr(get(), what) != NULL;}
static bool quiet(void) {return W.us >= W.chip[0].until && W.us >= W.chip[1].until;}
/* Off for good: silent, low, no access any more, whatever is asked */
static void is_off(bool touched)
{
	CHECK(h.state == Off && !strncmp(get(), "state=off why=", 14));
	if (touched) CHECK(!(W.out[215] & 2) && !(W.out[216] & 2) && quiet() && !(clocked() && W.se[0xe1c / 4] & 4));
	const unsigned w = W.writes, r = W.reads;
	for (unsigned v = 1; v < 4; v++) CHECK(put(v) == ENXIO);
	CHECK(!put(0));
	hit(Sleep); wuji_sleep_hold = 1; CHECK(!wuji_haptic_busy()); wuji_sleep_hold = 0; hit(Wake);
	CHECK(put(1) == ENXIO);
	IOSleep(200);
	CHECK(!strncmp(get(), "state=off", 9) && w == W.writes && r == W.reads);
}
static void taps(unsigned v, unsigned more)             /* one good tap */
{
	const unsigned l = W.chip[0].goes, r = W.chip[1].goes, plays = h.seen.plays;
	CHECK(!put(v));
	const uint64_t from = W.us;
	CHECK(!strncmp(get(), "state=ready why=- ", 18));
	hits[2][Done]++;
	CHECK(quiet() && W.us - from < 80000 + more && h.seen.plays == plays + 1);
	CHECK(W.chip[0].goes == l + 1 && W.chip[1].goes == r + 1 && W.chip[0].r[0x1e] == levels[v - 1] && W.chip[1].r[0x1e] == levels[v - 1]);
	CHECK(W.chip[0].until < W.chip[1].until && W.chip[1].until - W.chip[0].until < 400);
	CHECK((h.seen.during[0] & 15) == 6 && (h.seen.during[1] & 15) == 6);
}

static void normal(void)
{
	boot("normal", 0, 0); start();
	CHECK(oid && !W.writes && !W.reads && !W.maps);                                   /* nothing at the start */
	CHECK(says("state=checked why=- ") && says(" div=11 ") && says(" timing=130ec62 ") && says(" vote=5a3c0200 ") && says(" txfifo=202029e4 ") && !W.writes);
	const unsigned reads = W.reads;
	get(); CHECK(W.reads == reads);                                                   /* cached */
	taps(3, 0);
	CHECK(!strcmp(W.order, " gpio56=-1 gpio57=-1 gpio216=0 gpio215=0 gpio216=1 gpio215=1"
	    " 0:20=02 0:21=04 0:22=0f 0:4e=22 0:08=16 1:20=02 1:21=04 1:22=0f 1:4e=22 1:08=16 0:1d=9c 0:1e=1c 1:1d=9c 1:1e=1c 0:09=01 1:09=01"));
	CHECK(strstr(text, " id=9370,9370 ") && strstr(text, " after=f0,f0 irq=1,1 ") && h.seen.end_ms >= 33 && h.seen.end_ms < 38);
	W.order[0] = 0; const uint64_t t = W.us; taps(3, 0);
	CHECK(!strcmp(W.order, " 0:09=01 1:09=01") && h.seen.go_us < 2000 && W.us - t < 50000);        /* the same again: GO alone */
	W.order[0] = 0; taps(1, 0); CHECK(!strcmp(W.order, " 0:1d=8e 0:1e=0e 1:1d=8e 1:1e=0e 0:09=01 1:09=01"));
	W.order[0] = 0; taps(2, 0); CHECK(!strcmp(W.order, " 0:1d=94 0:1e=14 1:1d=94 1:1e=14 0:09=01 1:09=01"));
	CHECK(!W.cancels && W.resets == 2 && h.seen.go_max_us >= h.seen.go_us);
	CHECK(!put(0)); CHECK(says("why=asked for ")); is_off(true);
	boot("off at once", 0, 0); start(); CHECK(!put(0)); CHECK(says("why=asked for ") && !W.writes && !W.reads); is_off(false);
	boot("off after the look", 0, 0); start(); get(); CHECK(!put(0)); CHECK(says("why=asked for ") && !W.writes); is_off(false);
	boot("tap without a look", 0, 0); start(); taps(2, 0);
	for (unsigned i = 1; i < 4; i++) {boot("first tap", i, 0); start(); taps(i, 0);}
	for (unsigned i = 0; i < 4; i++) {boot("pins muxed", i, 0); W.pin[56] = i & 1 ? 7 : 3; W.pin[57] = i & 2 ? 7 : 3; start(); taps(1, 0);}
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
	W.noRoot = true; CHECK(sys(NULL, 0) == EPERM && sys("1", 1) == EPERM && sys("0", 1) == EPERM); W.noRoot = false;
	static const struct {const char *s; size_t n;} bad[] = {{"", 0}, {"", 1}, {"4", 1}, {"/", 1}, {"-1", 2}, {"10", 2}, {"1\n", 2}, {"01", 2}, {"1\0\0", 3}, {"3 28", 4}, {"9", 2}};
	for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) CHECK(sys(bad[i].s, bad[i].n) == EINVAL);
	CHECK(!W.reads && !W.writes && h.state == Unchecked && !h.asked && !h.off);
	struct sysctl_req size = {NULL, NULL, 0, 0, 0}; CHECK(!oid->oid_handler(oid, NULL, 0, &size) && size.out >= 700 && !W.reads);
	taken = true; CHECK(wuji_haptic_busy()); taken = false;
}
/* Every bit of every known good value the other way round, by a read, by a tap, and before a tap once it has worked. Nothing is written the first times */
static void values(void)
{
	static const struct {const char *name; unsigned pin; int gcc, se; uint32_t mask;} from[] = {{"sda", 56, -1, 0, 0x38}, {"scl", 57, -1, 0, 0x38}, {"rst_r", 215, -1, 0, 0x3c},
		{"rst_l", 216, -1, 0, 0x3c}, {"vote", 0, Vote_, 0, 0x103c0000}, {"core2x", 0, Core2x, 0, 1u << 31}, {"core", 0, Core_, 0, 1u << 31}, {"m_ahb", 0, Mahb, 0, 1u << 31},
		{"s_ahb", 0, Sahb, 0, 1u << 31}, {"se6", 0, Se6, 0, 1u << 31}, {"dfs", 0, Dfs, 0, 1}, {"level0", 0, Level0, 0, 0x371e}, {"sel", 0, -1, 0x7c, 7}, {"fw", 0, -1, 0x68, 0xff00},
		{"ifdis", 0, -1, 0x64, 1}, {"status", 0, -1, 0x40, 0x1001}, {"div", 0, -1, 0x48, ~0u}, {"timing", 0, -1, 0x278, ~0u}, {"gsi", 0, -1, 0xe18, 0xf}};
	for (unsigned i = 0; i < sizeof from / sizeof from[0]; i++) for (unsigned way = 0; way < 3; way++) {
		for (unsigned bit = 0; bit < 32; bit++) {
			if (!(from[i].mask >> bit & 1)) continue;
			boot(from[i].name, bit, way); start();
			if (way == 2) taps(1, 0);
			uint32_t *const v = from[i].pin ? &W.pin[from[i].pin] : from[i].gcc >= 0 ? &W.gcc[from[i].gcc] : &W.se[from[i].se / 4];
			*v ^= 1u << bit;
			const unsigned writes = W.writes, commands = W.commands;
			if (way) CHECK(!put(3));
			char want[40]; snprintf(want, sizeof want, "state=off why=%s ", from[i].name);
			CHECK(says(want) && W.commands == commands && (way == 2 || W.writes == writes));
			is_off(way == 2);
		}
	}
	boot("the first of two", 0, 0); start(); W.gcc[Vote_] = W.se[0x64 / 4] = 0; W.gcc[Sahb] = 1u << 31; CHECK(says("why=vote ") && says(" fw=0 "));      /* SE6 not looked at */
	boot("the first of two", 1, 0); start(); W.pin[215] = 8; W.gcc[Sahb] = 1u << 31; CHECK(says("why=rst_r ") && says(" s_ahb=80000000 "));
	boot("the first of two", 2, 0); start(); W.pin[215] = 8; W.se[0x64 / 4] = 1; CHECK(says("why=rst_r ") && says(" ifdis=1 "));
	for (unsigned i = 1; i <= Windows; i++) for (unsigned way = 0; way < 2; way++) {
		boot("mapping", i, way); W.noMap = i; start(); if (way) CHECK(!put(1)); CHECK(says("why=mapping ") && !W.writes && !W.reads); is_off(false);
	}
}
/* Each command of the first tap, and of a later one, fails in each way */
static void transfers(void)
{
	static const char *const why[] = {"", "why=timeout ", "why=timeout ", "why=no answer "};
	for (unsigned later = 0; later < 2; later++) {
		boot("count", later, 0); start(); if (later) taps(1, 0);
		const unsigned before = W.commands; taps(3, 0); const unsigned all = W.commands - before; CHECK(all > 20);
		for (unsigned n = 1; n <= all; n++) for (int how = Hangs; how <= Nack; how++) {
			boot("transfer", n, (uint64_t)how + 10 * later); start(); if (later) taps(1, 0);
			W.bad = W.commands + n; W.how = (typeof(W.how))how;
			CHECK(!put(3));
			while (h.asked && !W.cancels && how != Nack) delay(20);
			if (how != Nack) hit(Timeout);
			CHECK(says(why[how]) && W.commands == W.bad && W.cancels == (how != Nack));       /* the last command; cancelled once */
			is_off(true);
		}
	}
}
/* SE6's clock stops at any time of a tap */
static void clock_stops(void)
{
	for (unsigned later = 0; later < 2; later++) for (unsigned at = 0; at < 52000; at += at < 20000 || at > 34000 ? 20 : 500) {
		boot("clock", at, later); start(); if (later) taps(1, 0);
		W.dead = W.us + at + 1;
		CHECK(!put(3));
		get();
		if (h.state == Off) {CHECK(strstr(text, "why=se6 ")); is_off(driven);}
		else {                                                                         /* it was over already: the next one sees it */
			CHECK(!strncmp(text, "state=ready why=- ", 18));
			if (W.us < W.dead) delay((unsigned)(W.dead - W.us));
			CHECK(!put(1)); CHECK(says("why=se6 ")); is_off(true);
		}
	}
}
/* The chips: another one, one that was not reset, a register that does not take its value, one that does not stop, a fault */
static void chips(void)
{
	static const uint8_t regs[] = {0x20, 0x21, 0x22, 0x4e, 0x08, 0x1d, 0x1e};
	for (unsigned c = 0; c < 2; c++) {
		for (unsigned i = 0; i < sizeof regs; i++) {
			boot("not taken", c, regs[i]); W.chip[c].lost = regs[i]; start(); CHECK(!put(3)); CHECK(says("why=not taken ") && !W.chip[0].goes && !W.chip[1].goes);
			is_off(true);
		}
		boot("no GO", c, 0); W.chip[c].lost = 0x09; start(); CHECK(!put(3)); CHECK(says("state=ready ") && (h.seen.irq[c] & 1) == 0 && (h.seen.irq[!c] & 1));       /* seen, and harmless */
		boot("mute", c, 0); W.chip[c].mute = 1; start(); CHECK(!put(3)); CHECK(says("why=no answer ")); is_off(true);
		for (unsigned irq = 0; irq < 8; irq++) {
			boot("fault", c, irq); start(); taps(1, 0); CHECK(!put(1)); IOSleep(10); W.chip[c].r[0x02] = (uint8_t)(1 << irq); get();
			CHECK((h.state == Off) == (irq == 1 || irq == 2 || irq == 5) && (h.state == Off) == !!strstr(text, "why=voltage, current or heat ") && h.seen.plays == 2u - (h.state == Off));
			if (h.state == Off) is_off(true);
		}
		for (unsigned stretch = 0; stretch <= 300; stretch += 5) {
			boot("does not stop", c, stretch); start(); W.chip[c].stretch = stretch; const uint64_t from = W.us; CHECK(!put(2));
			while (h.asked) {if (h.asked && W.chip[c].until && W.us > W.chip[c].until - 1000 && stretch > 10) hit(NotYet); delay(1000);}
			get(); CHECK(h.state == (1000 + 294ull * (100 + stretch) <= 59000 ? Ready : 1000 + 294ull * (100 + stretch) > 70000 ? Off : h.state));
			if (h.state == Off) {hits[2][Overdue]++; CHECK(strstr(text, "why=does not stop ") && W.cancels == 0 && W.us - from < 90000); is_off(true);}
			else {W.chip[c].stretch = 0; taps(1, 0);}
		}
		for (unsigned left = 1; left < 16; left++) {boot("never idle", c, left); start(); taps(1, 0); W.chip[c].left = (uint8_t)left; CHECK(!put(1)); CHECK(says("why=does not stop ")); hits[2][Overdue]++; is_off(true);}
		for (unsigned id = 0; id < 16; id++) {
			boot("another chip", c, id); W.noReset = true; for (unsigned k = 0; k < 2; k++) {fresh(&W.chip[k]);} W.chip[c].r[id < 8 ? 0x57 : 0x58] ^= (uint8_t)(1 << id % 8);
			start(); CHECK(!put(3)); CHECK(says("why=chip ") && !strstr(W.order, "=16") + c); CHECK(!W.chip[0].goes && !W.chip[1].goes); is_off(true);
		}
		static const uint8_t left[][2] = {{0x06, 0x2f}, {0x06, 0x51}, {0x4c, 0x40}, {0x18, 0x3e}, {0x18, 0x5e}, {0x18, 0x9e}};
		for (unsigned i = 0; i < sizeof left / 2; i++) {
			boot("not reset", c, i); W.noReset = true; for (unsigned k = 0; k < 2; k++) fresh(&W.chip[k]); W.chip[c].r[left[i][0]] = left[i][1];
			start(); CHECK(!put(3)); CHECK(says("why=not reset ") && !W.chip[0].goes && !W.chip[1].goes); is_off(true);
		}
		boot("a pin that stays", c, 0); start(); stuck_pin = c ? 215 : 216; CHECK(!put(1)); CHECK(says("why=reset pins ") && !W.commands); CHECK(!put(0));
		boot("a pin that stays high", c, 0); start(); taps(1, 0); stuck_pin = c ? 215 : 216; CHECK(!put(0)); CHECK(says("why=asked for ") && strstr(W.log, "NOT LOW") && says(c ? " rst_rio=3 " : " rst_lio=3 "));
	}
}
/* Somebody else writes, reads, or the machine goes to sleep, at any time of a tap; and what comes after */
static void others(void)
{
	for (unsigned later = 0; later < 2; later++) for (unsigned what = 0; what < 6; what++) for (unsigned at = 0; at < 54000; at += at < 13000 || at > 32000 ? 90 : 700) {
		boot("others", at, what + 10 * later); start(); if (later) taps(1, 0);
		CHECK(!put(3)); delay(at);
		const bool on = under_way(); const unsigned goes = W.chip[1].goes;
		if (what == 5) {
			wuji_sleep_hold = 1; hit(Sleep); CHECK(wuji_haptic_busy() == on && h.state == (on ? later ? Ready : Unchecked : Unchecked));
			for (unsigned v = 1; v < 4; v++) CHECK(put(v) == EBUSY);
			const unsigned reads = W.reads; const bool was = under_way(); CHECK(!strncmp(get(), was ? "state=ready" : "state=unchecked", 11) && (was || W.reads == reads));
			CHECK(!wuji_haptic_busy() && h.state == Unchecked);                /* asked again, as before the cores stop */
			wuji_sleep_hold = 0; hit(Wake);
			W.order[0] = 0; const unsigned resets = W.resets; taps(3, 0); CHECK(W.resets == resets + 2 && strstr(W.order, " gpio216=0 gpio215=0 gpio216=1 gpio215=1 "));
			continue;
		}
		if (what == 4) {get(); CHECK(!strncmp(text, "state=ready", 11)); taps(1, 0); continue;}
		CHECK(put(what) == (what && on ? EBUSY : 0));
		if (what && on) {CHECK(says("state=ready ")); IOSleep(100); CHECK(W.chip[1].goes == 1 + later && W.chip[0].goes == 1 + later); continue;}       /* nothing is kept for later */
		if (what) {CHECK(says("state=ready ") && W.chip[1].goes == goes + 1); continue;}
		for (unsigned v = 1; v < 4; v++) CHECK(put(v) == ENXIO);
		CHECK(!put(0)); CHECK(says("why=asked for ") && W.chip[0].goes == 1 + later && W.chip[1].goes == 1 + later); is_off(true);    /* behind the tap */
	}
	/* a sleep before anything, after the look, and one whose wake left SE6 without a clock, or with another setting */
	for (unsigned i = 0; i < 6; i++) {
		boot("sleeps", i, 0); start(); if (i) get(); if (i > 1) taps(1, 0);
		wuji_sleep_hold = 1; hit(Sleep); CHECK(!wuji_haptic_busy()); IOSleep(5000);
		const unsigned reads = W.reads, writes = W.writes;
		CHECK(says("state=unchecked ") && put(2) == EBUSY && W.reads == reads && W.writes == writes);
		if (i == 3) W.gcc[Se6] |= 1u << 31;
		if (i == 4) W.se[0x278 / 4] = 0;
		if (i == 5) for (unsigned c = 0; c < 2; c++) fresh(&W.chip[c]);
		wuji_sleep_hold = 0; hit(Wake);
		if (i == 3 || i == 4) {const unsigned n = W.commands; CHECK(!put(1)); CHECK(says(i == 3 ? "why=se6 " : "why=timing ") && W.commands == n); is_off(true);}
		else if (i == 2) {CHECK(says("state=checked ") && W.writes == writes); taps(3, 0);}
		else taps(3, 0);
	}
	/* a round that was called off before it came to us */
	boot("no sleep", 0, 0); start(); taps(1, 0); wuji_sleep_hold = 1; hit(Sleep); CHECK(put(1) == EBUSY && says("state=ready ")); wuji_sleep_hold = 0; hit(Wake);
	W.order[0] = 0; taps(1, 0); CHECK(!strcmp(W.order, " 0:09=01 1:09=01"));
	/* off is asked for while the machine goes to sleep */
	boot("off in a sleep", 0, 0); start(); taps(1, 0); wuji_sleep_hold = 1; CHECK(!wuji_haptic_busy()); CHECK(!put(0) && wuji_haptic_busy()); get(); CHECK(!wuji_haptic_busy()); wuji_sleep_hold = 0; is_off(true);
	/* the longest text there can be */
	boot("text", 0, 0); start(); taps(1, 0); memset(&h.seen, 0xff, sizeof h.seen); get();
}

/* What kern.wuji_haptic says, for whoever has to read it: a name, a tab and the text */
static void texts(void)
{
	boot("text", 0, 0); start(); wuji_sleep_hold = 1; printf("unchecked\t%s\n", get()); wuji_sleep_hold = 0; printf("checked\t%s\n", get());
	for (unsigned i = 1; i < 4; i++) {taps(i, 0); printf("tap%u\t%s\n", i, text);}
	CHECK(!put(0)); printf("off\t%s\n", get());
	boot("text", 1, 0); start(); CHECK(!put(0)); printf("off-unopened\t%s\n", get());
	boot("text", 2, 0); W.se[0x64 / 4] = 1; start(); printf("no-fifo\t%s\n", get());
	boot("text", 3, 0); start(); W.chip[1].stretch = 300; CHECK(!put(1)); printf("stuck\t%s\n", get());
	boot("text", 4, 0); start(); W.chip[1].lost = 9; CHECK(!put(1)); printf("no-go\t%s\n", get());
	boot("text", 5, 0); start(); W.bad = 9; W.how = Hangs; CHECK(!put(1)); printf("timeout\t%s\n", get());
	boot("text", 6, 0); start(); taps(1, 0); stuck_pin = 215; CHECK(!put(0)); printf("not-low\t%s\n", get());
}

int main(int argc, char **argv)
{
	if (argc > 1 && !strcmp(argv[1], "texts")) {texts(); return 0;}
	static const struct {const char *name; void (*f)(void);} parts[] = {{"normal", normal}, {"closed", closed}, {"values", values}, {"transfers", transfers}, {"clock", clock_stops}, {"chips", chips}, {"others", others}};
	setvbuf(stdout, NULL, _IOLBF, 0);
	for (unsigned i = 0; i < sizeof parts / sizeof parts[0]; i++) if (argc < 2 || !strcmp(argv[1], parts[i].name)) {
		const unsigned long s = scenarios, c = checks; parts[i].f(); printf("%-9s %lu scenarios, %lu checks\n", parts[i].name, scenarios - s, checks - c);
	}
	if (argc > 1) return 0;
	static const char *const events[] = {"write 0", "write 1", "write 2", "write 3", "read", "done", "not yet", "overdue", "timeout", "sleep", "wake"};
	printf("%-8s", "");
	for (unsigned s = 0; s < 4; s++) printf(" %10s", state_names[s]);
	putchar('\n');
	unsigned empty = 0;
	for (unsigned e = 0; e < Events; e++) {
		printf("%-8s", events[e]);
		for (unsigned s = 0; s < 4; s++) if (s != 2 && e >= Done && e <= Timeout) printf(" %10s", "-"); else if (s == 2 && e == Wake) printf(" %10s", "-"); else {printf(" %10lu", hits[s][e]); empty += !hits[s][e];}
		putchar('\n');
	}
	if (empty) {printf("FAIL %u cells were never met\n", empty); return 1;}
	printf("PASS %lu scenarios, %lu checks\n", scenarios, checks);
	return 0;
}
