#!/usr/bin/env python3
"""Host check of the CPU governor in bsd/dev/wuji_cpu.c, of kern.wuji_smooth (macos-0112) and of its slower looks in the dark (macos-0120).

usage: check-cpu-governor-host.py XNU_TREE [--mutate] [--before XNU_TREE_WITHOUT_0112]

Compiles the whole file as it is in the tree, only the barriers and the clock-measuring loop left out, and runs cpu_governor() itself: the
real tables, temperature steps and floors, with a clock, idle counters, sensors, GPU submissions and pictures of our own. The pictures and
the darkness go through this repository's own display code: the functions of package/WujiDisplayStandby.cpp and LegacyDisplayProbe.cpp that
publish them. One line per case, exit 1 when one is wrong. --mutate breaks each rule once and expects a failure. --before runs the same
random hour on both files with the switch and 16 of kern.wuji_idle off and expects the same levels in every window."""
import concurrent.futures, pathlib, re, subprocess, sys, tempfile

PACKAGE = pathlib.Path(__file__).resolve().parents[1] / "package"
DISPLAY = r'''
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#define WUJI_LOG(...) ((void)0)
#define XNU_TARGET_OS_OSX 1
typedef void *event_t; typedef int IOReturn; struct IOLock; enum {kIOReturnSuccess = 0, SHENG_DISP_MODE_SOFT = 2, SHENG_DISP_STATE_AWAKE = 0, SHENG_DISP_STATE_ASLEEP, SHENG_DISP_STATE_FAULTED, THREAD_UNINT = 0, THREAD_CONTINUE_NULL = 0, kModeMax = 2, kWaitAwakeMs = 1500, kQuiesceMs = 500, kBase = 120, kLinkOdd = 1};
#define DC(s) (s)
static unsigned held_; static void IOLockLock(IOLock *) {held_++;} static void IOLockUnlock(IOLock *) {held_--;}
static uint64_t ticks; static uint64_t mach_absolute_time() {return ticks += 1000000;} static uint64_t deadlineIn(unsigned ms) {return ticks + ms * 1000000ull;}
static void thread_wakeup(event_t) {} static void assert_wait_deadline(event_t, int, uint64_t) {} static void IOSleep(int) {}
static uint32_t blanks_; static uint32_t blankFrames() {return blanks_;} static bool dsiReady() {return true;}
static bool wuji_dpout_busy() {return false;} static bool early = true; static bool native_legacy_freeze(); static void native_legacy_push() {} static void gpuCopyOver(bool) {} static void native_legacy_swap_stage(int) {}
extern "C" void wuji_display_frame(void) {}
static uint32_t native_legacy_transfer_calls, native_legacy_prepare_reason, native_legacy_prepare_attempts; static int native_legacy_transfer_status; static uint64_t native_legacy_transfer_request, native_legacy_transfer_bytes; static void (*boot_progress_stage)(const char *);
// what the same functions use where the resolution, the refresh rate and what waits for a picture are merged: here none of it does anything
static struct {IOLock *lock;} gpuFreeze; static volatile uint32_t native_legacy_picture[3], wuji_dpu_survey; static uint32_t native_legacy_drawing, gThawId, gCopyId;
@@TURNS@@
extern "C" {extern int32_t wuji_idle; bool wuji_dark(int32_t bit);} static void wuji_idle_look() {}
@@IDLE@@
@@COUNT@@
@@STATE@@
static StandbyState *volatile gState; static bool native_legacy_freeze() {early &= wuji_display_turns & 1; return true;}      // dark as soon as the machine is to sleep
static void thread_block(int) {StandbyState *st = gState; st->state = st->wantOff || st->inSystemSleep ? SHENG_DISP_STATE_ASLEEP : SHENG_DISP_STATE_AWAKE; st->still = true;}      // the worker
@@CODE@@
// every way the panel is asked to go dark (OFF) and light again
enum {WAYS = 9};
extern "C" unsigned ways(void) {return WAYS;}
extern "C" void display_starts(void) {static StandbyState s; s = {}; s.mode = 2; s.workerStarted = s.active = true; s.lock = (IOLock *)&s; gState = &s; turnLocked(&s); wuji_display_turns = 0;}
extern "C" void arrives(void) {native_legacy_transfer_observed(kIOReturnSuccess, nullptr, 4096);}
extern "C" bool turns(unsigned way, bool off) {
    switch (way) {
    case 0: sheng_display_standby_notify(off); break;                                                                   // power state 0 and 1
    case 1: if (off) {blanks_++; arrives();} sheng_display_standby_notify(off); break;                                   // a frame filled with black; one with a surface
    case 2: wuji_display_standby_hint(2, off); break;                                                                   // the backlight alone
    case 3: wuji_display_standby_hint(1, off); wuji_display_standby_hint(2, off); break;                                  // macOS: a frame without layers, and the backlight
    case 4: if (off) wuji_display_sleep(4000); else wuji_display_wake(); break;                                          // the machine
    case 5: if (off) sheng_display_standby_sleep_quiesce(); else sheng_display_standby_wake_async(); break;
    case 6: if (off) sheng_display_standby_notify(true); else standbyWaitAwakeSlow(gState); break;                        // a frame that lights it itself
    case 7: if (off) sheng_display_standby_notify(true); else sheng_display_standby_control(1, 1), sheng_display_standby_control(1, 2); break;
    case 8: if (off) wuji_display_standby_hint(2, true); else wuji_display_standby_hint(2, false), wuji_display_standby_hint(1, true); break;     // a frame without layers alone is not dark
    }
    return !held_ && early;
}
'''
HOST = r'''
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uintptr_t vm_offset_t; typedef size_t vm_size_t; typedef void *processor_t, *thread_t; typedef int wait_result_t, kern_return_t; typedef int boolean_t;
#define __unused __attribute__((unused))
#define NSEC_PER_MSEC 1000000ull
#define NSEC_PER_SEC 1000000000ull
#define KERN_SUCCESS 0
#define THREAD_CONTINUE_NULL 0
#define PROCESSOR_NULL ((processor_t)0)
typedef struct {unsigned cpu_id, phys_id, cluster_id; int cluster_type;} ml_topology_cpu_t;
typedef struct {unsigned cluster_id; int cluster_type; unsigned num_cpus, first_cpu_id; unsigned long long cpu_mask;} ml_topology_cluster_t;
typedef struct {unsigned num_cpus, num_clusters; ml_topology_cpu_t *cpus, *boot_cpu; ml_topology_cluster_t *clusters;} ml_topology_info_t;
static uint64_t now_ns = 5000000000ull; static uint8_t area[8][0x20000]; static unsigned areas;
static const char *args[2][2] = {{0, 0}, {0, 0}};
static uint64_t mach_absolute_time(void) {return now_ns += 100;}
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) {*t = ns;}
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t;}
static void clock_interval_to_deadline(uint32_t n, uint64_t unit, uint64_t *t) {(void)n; (void)unit; *t = now_ns + 1000;}
vm_offset_t ml_io_map(vm_offset_t pa, vm_size_t n) {(void)pa; (void)n; return (vm_offset_t)area[areas++ % 8];}
static int PE_parse_boot_argn(const char *k, void *p, int n) {(void)n; for (int i = 0; i < 2; i++) if (args[i][0] && !strcmp(k, args[i][0])) {*(int *)p = atoi(args[i][1]); return 1;} return 0;}
processor_t thread_bind(processor_t p) {return p;}
static int kernel_thread_start(void *f, void *a, thread_t *t) {(void)f; (void)a; (void)t; return 1;}
static void thread_deallocate(thread_t t) {(void)t;}
static const ml_topology_info_t *ml_get_topology_info(void) {return 0;}
bool pandora_cpu_inited(int c) {(void)c; return true;}
static void thread_block(int c) {(void)c;}
static processor_t cpu_to_processor(int c) {(void)c; return 0;}
static bool ml_set_interrupts_enabled(bool e) {return e;}
static int cpu_number(void) {return 0;}
void pandora_idle_start(void) {} void pandora_idle_log(void) {}
volatile int wuji_reboot_held; volatile uint32_t wuji_exit_ring_next; void wuji_snapshot(void) {}
static uint64_t recommended = 0xff; void pandora_cpu_recommend(uint64_t c) {recommended = c;}
static uint64_t idle_ns[8]; uint64_t pandora_cpu_idle_mach(int c) {return idle_ns[c];}
static char lines[16][600]; static unsigned line_n; static int host_out(const char *f, ...) {char b[600]; va_list a; va_start(a, f); vsnprintf(b, sizeof b, f, a); va_end(a); if (strstr(b, "smooth ")) strcpy(lines[line_n++ % 16], b); return 0;}
void IOSleep(unsigned ms); static void heat(void); bool wuji_dark(int32_t bit); void wuji_nap(int32_t bit, unsigned lit, unsigned dark_ms);
enum {ROUNDS = 260000};
static uint8_t acts[ROUNDS]; static unsigned round_;     // what cpu_activity() said in each window
#define printf host_out
@@FILE@@
#undef printf
volatile int32_t wuji_touch_frames[8]; static uint32_t issued; uint32_t pandora_gpu_issued(void) {return issued;}
extern volatile uint32_t native_legacy_transfer_good, wuji_display_turns; bool turns(unsigned, bool); unsigned ways(void); void display_starts(void); void arrives(void);
static unsigned way; static bool dark, locks_ok = true; static void darken(bool on) {if (on != dark) locks_ok &= turns(way, on); dark = on;}
@@SMOOTH@@
enum {HZ120 = 8333333, MS = 1000000};
static uint8_t lv[2][ROUNDS]; static jmp_buf done; static unsigned rounds; static void (*step)(unsigned); static int busy[8], bad;
static uint32_t fast[2];
// a picture every PERIOD ns, up to JITTER early or late, from 5 s on; each with two submissions 8 ms apart when TWICE. A window takes WAIT ns.
static uint64_t period, jitter, picture_n, picture_from, wait_ns; static bool twice; static uint32_t seed; static uint32_t rnd(uint32_t n) {seed = seed * 1103515245u + 12345u; return (seed >> 8) % n;}
static uint64_t picture_at; static void next_picture(void) {picture_at = picture_from + ++picture_n * period + (jitter ? rnd((uint32_t)(2 * jitter)) - jitter : 0);}
static void pictures(uint64_t ns, uint64_t j) {period = ns; jitter = j; picture_n = 0; picture_from = now_ns; if (ns) next_picture();}
static void temp(int domain, int tenths) {for (int s = 0; s < 12; s++) wr32(cpu_tsens_va[domain], 0xa0 + s * 4, 1u << 21 | ((uint32_t)tenths & 0xfff));}
extern int32_t wuji_idle; static uint8_t took[ROUNDS]; static uint64_t heat_at, heat_gap; static unsigned heats;      // ms of each window, the temperatures' longest wait
static void heat(void) {if (heat_at && now_ns - heat_at > heat_gap) heat_gap = now_ns - heat_at; heat_at = now_ns; heats++;}
static void window(uint64_t ns, int32_t bit) {
    if (round_) {lv[0][round_ - 1] = (uint8_t)cpu_dom[0].level; lv[1][round_ - 1] = (uint8_t)cpu_dom[1].level;}
    if (round_ == rounds) longjmp(done, 1);
    step(round_++);                       // what happens in this window
    if (bit && !wuji_dark(bit)) ns = MS;  // the screen or the switch ends the wait
    took[round_ - 1] = (uint8_t)(ns / MS);
    for (int c = 0; c < 8; c++) idle_ns[c] += (uint64_t)((long long)ns * (1000 - busy[c]) / 1000);
    const uint64_t before = now_ns; now_ns += ns;
    while (period && picture_at <= now_ns) {arrives(); issued++; next_picture();}
    if (period && twice && (before - picture_from) / 8000000 != (now_ns - picture_from) / 8000000) issued++;
}
void IOSleep(unsigned ms) {if (ms == 16) window(wait_ns, 0); else now_ns += ms * 1000000ull;}
void wuji_nap(int32_t bit, unsigned lit, unsigned dark_ms) {if (wuji_dark(bit)) window(dark_ms * 1000000ull, bit); else IOSleep(lit);}      // WujiDisplayStandby.cpp's
static void run(unsigned n, void (*f)(unsigned)) {
    heat_at = heat_gap = heats = 0;
    round_ = 0; rounds = n; step = f; memset(acts, 9, sizeof acts); memset(&cpu_act, 0, sizeof cpu_act); @@FRESH@@ line_n = 0; dark = twice = false; display_starts(); wuji_cpu_slept = 0; pictures(0, 0); if (!wait_ns) wait_ns = 16000000; cpu_t_out = 0; recommended = 0xff; wuji_smooth = 0;
    for (int d = 0; d < 2; d++) {cpu_dom[d].method = 2; cpu_dom[d].fast = (vm_offset_t)&fast[d]; cpu_dom[d].quiet = cpu_dom[d].down_windows = 0; cpu_tcap[d] = cpu_bcap[d] = ~0u;}
    for (int c = 0; c < 8; c++) busy[c] = 100;
    for (int g = 0; g < 4; g++) if (!cpu_tsens_va[g]) cpu_tsens_va[g] = ml_io_map(0, 0);
    if (!cpu_mbox) {cpu_mbox = ml_io_map(0, 0); cpu_shmem = ml_io_map(0, 0);}
    for (int g = 0; g < 4; g++) temp(g, 500);
    if (!setjmp(done)) cpu_governor();
}
// the levels in windows A to B - 1, lowest and highest
static int low(int d, unsigned a, unsigned b) {int v = 99; for (; a < b; a++) v = lv[d][a] < v ? lv[d][a] : v; return v;}
static int high(int d, unsigned a, unsigned b) {int v = -1; for (; a < b; a++) v = lv[d][a] > v ? lv[d][a] : v; return v;}
static void must(const char *what, bool ok) {printf("%s %s\n", ok ? "ok  " : "BAD ", what); if (!ok) {bad++; for (int d = 0; d < 2; d++) {printf("     domain %d:", d); for (unsigned i = 0; i < 90 && i < rounds; i++) printf(" %d", lv[d][i]); printf("\n");}}}

static void draws(unsigned r) {if (!r) pictures(HZ120, 0);}
static void steady(unsigned r) {wuji_smooth = 1; draws(r);}
static void steady_off(unsigned r) {draws(r);}
static void counts_only(unsigned r) {wuji_smooth = 2; draws(r);}
static void submits(unsigned r) {wuji_smooth = 1; issued++; (void)r;}
static void stops(unsigned r) {wuji_smooth = 1; draws(r); if (r == 100) pictures(0, 0); for (int c = 0; c < 8; c++) busy[c] = r < 100 ? 100 : 20;}
static void still(unsigned r) {wuji_smooth = 1; for (int c = 0; c < 8; c++) busy[c] = 20; (void)r;}
static void toggled(unsigned r) {wuji_smooth = r >= 100 && r < 200; draws(r);}
static void flicked(unsigned r) {steady(r); if (r >= 100 && r < 103) wuji_smooth = 0;}
static void touched(unsigned r) {issued += r < 200; wuji_touch_frames[5] += r == 50;}
static void touched_on(unsigned r) {wuji_smooth = 1; touched(r);}
static void darkens(unsigned r) {steady(r); darken(r >= 100 && r < 200);}
static void blinks(unsigned r) {steady(r); if (r == 100) darken(true), darken(false);}      // between two looks
static void sleeps(unsigned r) {wuji_smooth = 1; if (!r) pictures(HZ120, 0); if (r == 100) pictures(0, 0), wuji_cpu_slept = 1; if (r == 101) arrives();}
static void falls_behind(unsigned r) {steady(r); if (r == 100) now_ns += 250 * MS;}
static void counted(unsigned r) {wuji_smooth = r < 100 ? 0 : r < 300 ? 1 : r < 500 ? 2 : r < 600 ? 1 : 0; if (r == 150 || r == 350) pictures(HZ120, 0); if (r == 250 || r == 450) pictures(0, 0); wuji_touch_frames[5] += r == 270;}
static void hot_96(unsigned r) {steady(r); if (r == 200) temp(0, 960), temp(1, 960); if (r == 400) temp(0, 930), temp(1, 930);}
static void hot_113(unsigned r) {steady(r); if (r == 200) temp(0, 1130);}
static void hot_115(unsigned r) {steady(r); if (r == 200) temp(1, 1150);}
static void body(unsigned r) {steady(r); if (r == 200) pandora_cpu_body_cap(1000000, 1400000);}
static void full(unsigned r) {steady(r); for (int c = 0; c < 8; c++) busy[c] = 1000;}
static void anything(unsigned r) {
    if (r == 0) seed = 7;
    static unsigned rate; if (!rnd(60)) rate = rnd(5); if (rate && !rnd(rate)) {issued++; for (uint32_t n = rnd(3); n--;) arrives();} darken(dark ? rnd(50) != 0 : !rnd(3000)); wuji_touch_frames[5] += !rnd(400);
    if (!rnd(30)) for (int c = 0; c < 8; c++) busy[c] = (int)rnd(1001);
    if (!rnd(200)) temp((int)rnd(2), 700 + (int)rnd(460)); if (!rnd(900)) pandora_cpu_body_cap(rnd(2) ? 800000 + rnd(2500000) : 0, rnd(2) ? 800000 + rnd(3000000) : 0);
}
static bool any(int a, unsigned x, unsigned y) {for (; x < y; x++) if (acts[x] == a) return true; return false;}
static bool all(int a, unsigned x, unsigned y) {for (; x < y; x++) if (acts[x] != a) return false; return true;}
static void fresh(void) {memset(&cpu_act, 0, sizeof cpu_act); @@FRESH@@ dark = false; display_starts(); cpu_activity_start(); now_ns += 1000 * MS;}
// cpu_activity() by itself: what it says for every way the last windows can have gone
static void patterns(void) {
    unsigned wrong = 0, yes = 0;
    for (unsigned bits = 0; bits < 16; bits++) {              // submissions in the last four windows, the newest is bit 0
        fresh(); wuji_smooth = 1; for (int i = 3; i >= 0; i--) {now_ns += 16 * MS; issued += bits >> i & 1; (void)cpu_activity(now_ns);}
        wrong += (cpu_act.frame_at == now_ns) != (__builtin_popcount(bits) >= 2);
    }
    must("the old floors: each of the 16 ways two of the last four windows can have new submissions, and no other", !wrong);
    static const uint32_t waits[] = {16000, 16880, 20000, 24000}; wrong = 0;
    for (unsigned w = 0; w < 4; w++) for (unsigned code = 0; code < 729; code++) {      // 0, 1 or 2 new pictures in each of the last six windows
        fresh(); wuji_smooth = 1; int act = 0; unsigned n = 0; for (int i = 0; i < 9; i++) {now_ns += waits[w] * 1000ull; act = (int)cpu_activity(now_ns);}
        for (unsigned i = 0, k = code; i < 6; i++, k /= 3) {now_ns += waits[w] * 1000ull; for (unsigned m = k % 3; m--;) arrives(); n += k % 3; act = (int)cpu_activity(now_ns);}
        const bool want = n >= 5 && n * 1000000ull > 45ull * 6 * waits[w]; yes += want; wrong += (act == 2) != want;
        wuji_touch_frames[5]++; now_ns += 16 * MS; wrong += cpu_activity(now_ns) != 2;                                                  // and a touch counts whatever they did
    }
    must("the new ones: each of the 729 ways six windows can have 0, 1 or 2 new pictures, looked at every 16, 16.88, 20 and 24 ms", !wrong && yes > 1000 && yes < 2500);
}
// N pictures arrive, then the next look MS later
static unsigned look(unsigned n, uint64_t ns) {while (n--) arrives(); now_ns += ns; return cpu_activity(now_ns);}
static void dark_ways(void) {
    unsigned wrong[4] = {0};
    for (way = 0; way < ways(); way++) {
        // four pictures, dark, light again before the next look: only what comes afterwards counts, and it takes five
        fresh(); wuji_smooth = 1; look(0, 16 * MS); for (int i = 0; i < 4; i++) wrong[0] += look(1, 16 * MS) == 2;
        darken(true); darken(false); wrong[0] += look(1, 16 * MS) == 2; for (int i = 0; i < 4; i++) wrong[0] += look(1, 16 * MS) == 2; wrong[0] += look(1, 16 * MS) != 2;
        // dark at a look: nothing while it is, and the copy that ends in the dark is not one of the five
        fresh(); wuji_smooth = 1; look(0, 16 * MS); for (int i = 0; i < 4; i++) look(1, 16 * MS);
        darken(true); wrong[1] += look(0, 16 * MS) == 2; for (int i = 0; i < 12; i++) wrong[1] += look(2, 16 * MS) == 2;
        arrives(); darken(false); for (int i = 0; i < 5; i++) wrong[2] += look(1, 16 * MS) == 2; wrong[2] += look(1, 16 * MS) != 2;
        // four pictures and the black one that ends them: no higher floors at the look after it
        fresh(); wuji_smooth = 1; look(0, 16 * MS); for (int i = 0; i < 4; i++) look(1, 16 * MS); darken(true); wrong[3] += look(way == 1 ? 0 : 1, 16 * MS) == 2;
        darken(false);
    }
    way = 0; must("each way the panel goes dark and light between two looks: a new history", !wrong[0]); must("each way, dark at a look: never the higher floors", !wrong[1] && !wrong[3]);
    must("each way, and a copy that ended in the dark: five new pictures all the same", !wrong[2]);
    bool ok = true; for (uint64_t ns = 98 * MS; ns <= 102 * MS; ns += 500000) {fresh(); wuji_smooth = 1; look(0, 16 * MS); ok = ok && (look(5, ns) == 2) == (ns < 100 * MS);}
    must("five pictures in one wait: up to 99.5 ms they count, from 100 ms on they begin a new history", ok); must("no display lock is left held, and a machine that goes to sleep is dark at once", locks_ok);
}
struct req {bool newptr; int value;}; static int old_value; static int sysctl_handle_int(void *o, int *v, int n, struct req *q) {(void)o; (void)n; old_value = *v; if (q->newptr) *v = q->value; return 0;}
#define SYSCTL_HANDLER_ARGS (void *oidp, void *arg1, int arg2, struct req *req)
@@SYSCTL@@
static void values(void) {
    bool ok = true; for (int v = -2; v < 6; v++) {struct req q = {true, v}, read_ = {false, 9}; wuji_smooth = 1; const int e = wuji_smooth_rw(0, 0, 0, &q); ok = ok && (v >= 0 && v <= 2 ? !e && wuji_smooth == v : e == 22 && wuji_smooth == 1) && !wuji_smooth_rw(0, 0, 0, &read_) && old_value == wuji_smooth;}
    must("kern.wuji_smooth takes 0, 1 and 2 and refuses the rest", ok);
}
static uint32_t test_hz, test_jitter; static void draws_at(unsigned r) {wuji_smooth = 1; if (!r) twice = true, pictures(1000000000ull / test_hz, test_jitter * 100000ull);}
static void rates(void) {
    static const uint32_t waits[] = {16000, 16880, 20000}; bool slow = true, fast_ = true; seed = 1;
    for (int w = 0; w < 3; w++) for (int j = 0; j <= 80; j += 20) {
        wait_ns = waits[w] * 1000ull; test_jitter = (uint32_t)j;
        for (test_hz = 24; test_hz <= 30; test_hz += 1) {run(6000, draws_at); slow = slow && !any(2, 0, 6000) && high(0, 20, 6000) <= 11 && high(1, 20, 6000) <= 8;}
        for (test_hz = 60; j <= 40 && test_hz <= 120; test_hz += 30) {run(6000, draws_at); fast_ = fast_ && all(2, 9, 6000) && low(0, 20, 6000) == 17;}
    }
    wait_ns = 0; must("24 to 30 pictures a second, up to 8 ms early or late, two submissions each, looked at every 16, 16.88 and 20 ms: never", slow);
    must("60, 90 and 120 pictures a second, up to 4 ms early or late: in every window from the tenth on", fast_);
}
// the dark. Quiet, then all cores busy for ten looks, quiet again; the light at 200 and dark once more at 250
static bool every(unsigned ms, unsigned a, unsigned b) {for (; a < b; a++) if (took[a] != ms) return false; return true;}
static void quiet_dark(unsigned r) {for (int c = 0; c < 8; c++) busy[c] = r >= 100 && r < 110 ? 1000 : 20; darken(r >= 40 && (r < 200 || r >= 250));}
static void quiet_lit(unsigned r) {quiet_dark(r); darken(false);}
static void written(unsigned r) {for (int c = 0; c < 8; c++) busy[c] = 20; darken(true); if (r == 100) wuji_idle = 38; if (r == 150) wuji_idle = 54;}
static void heats_up(unsigned r) {for (int c = 0; c < 8; c++) busy[c] = 20; darken(true); if (r == 60) temp(0, 1130), temp(1, 1150);}
static void one_busy(unsigned r) {static const int8_t on[2] = {0, 7}; for (int c = 0; c < 8; c++) busy[c] = c == on[r >= 100] ? 1000 : 20; darken(true);}
static unsigned long long looks[2][2][2]; static bool honest = true;      // [the switch][dark][100 ms]
static void anything_dark(unsigned r) {
    if (r > 1) {const bool long_ = took[r - 1] == 100; looks[wuji_idle >> 4 & 1][dark][long_]++; honest &= !long_ || (!lv[0][r - 2] && !lv[1][r - 2]);}      // the levels after the look before it
    static bool off; anything(r); if (!rnd(300)) off = !off; darken(off); if (!rnd(30)) for (int c = 0; c < 8; c++) busy[c] = rnd(2) ? 10 : busy[c]; if (!rnd(400)) wuji_idle ^= 16;
}
static void in_the_dark(void) {
    run(300, quiet_dark);
    must("dark and quiet: 100 ms from the look at which both domains are at their lowest level", every(16, 0, 40) && !high(0, 30, 40) && !high(1, 30, 40) && every(100, 41, 100));
    must("busy in the dark: a level up at the look after it, 16 ms until both are down again, then 100", lv[0][100] > 0 && lv[1][100] > 0 && every(16, 101, 111) && every(100, 150, 200));
    must("the light ends the wait at once, then 16 ms", took[200] == 1 && every(16, 201, 250) && took[250] == 16 && every(100, 251, 300));
    must("the temperatures are looked at as often as while it is lit, one wait of 180 ms at the change", heat_gap <= 181ull * MS);
    run(300, quiet_lit); const unsigned lit_heats = heats; must("lit: 16 ms, the temperatures at every sixth look", every(16, 0, 300) && lit_heats == 50 && heat_gap <= 97ull * MS);
    wuji_idle = 38; run(300, quiet_dark); must("16 of kern.wuji_idle off: the dark is as the light", every(16, 0, 300) && heats == lit_heats); wuji_idle = 54;
    run(200, written); must("the switch written in the dark: 16 ms at once, and 100 again", every(100, 5, 100) && took[100] == 1 && every(16, 101, 150) && took[150] == 16 && every(100, 151, 200)); wuji_idle = 54;
    run(200, heats_up); must("113 and 115 C in the dark: the big cores leave the scheduler at the next look", recommended == 0x3f && heat_gap <= 181ull * MS);
    run(200, one_busy); must("one busy core of either domain keeps the 16 ms", every(16, 0, 100) && every(16, 105, 200));
    wuji_idle = 54; run(200000, anything_dark); wuji_idle = 54;
    printf("     looks: switch on, dark %llu of 16 ms and %llu of 100, lit %llu; off, dark %llu, lit %llu\n", looks[1][1][0], looks[1][1][1], looks[1][0][0], looks[0][1][0], looks[0][0][0]);
    must("anything at all: 100 ms only in the dark with the switch on and both at their lowest level; the temperatures never later than 200 ms", honest && !looks[0][0][1] && !looks[0][1][1] && !looks[1][0][1] && looks[1][1][1] > 1000 && looks[1][1][0] > 1000 && looks[0][1][0] > 1000 && heat_gap < 200ull * MS);
}
int main(int c, char **v) {
    if (c > 1 && !strcmp(v[1], "hour")) {wuji_idle = 38; run(225000, anything); fwrite(lv[0], 1, 225000, stdout); fwrite(lv[1], 1, 225000, stdout); return 0;}
    run(300, steady_off); must("switch off: nothing is looked at, counted or logged", !NOTHING && !line_n); must("switch off, 120 pictures a second: the old floors, 11 and 8", all(1, 20, 300) && low(0, 20, 300) == 11 && high(0, 20, 300) == 11 && low(1, 20, 300) == 8 && high(1, 20, 300) == 8);
    run(300, steady); must("switch on: asked for from the fourth window with a picture on, 17 and 14, and they stay", all(2, 4, 300) && low(0, 20, 300) == 17 && high(0, 20, 300) == 17 && low(1, 20, 300) == 14 && high(1, 20, 300) == 14);
    run(300, counts_only); must("switch at 2: the old floors", all(1, 20, 300) && high(0, 20, 300) == 11 && high(1, 20, 300) == 8);
    run(300, submits); must("the GPU works in every window and nothing reaches the screen: the old floors", all(1, 20, 300) && high(0, 20, 300) == 11 && high(1, 20, 300) == 8);
    run(200, stops); must("it stops: given up within 5 windows, the levels within 9 (0.15 s), every floor within 35 (0.56 s)", all(2, 4, 100) && !any(2, 105, 200) && high(0, 109, 200) <= 11 && high(1, 109, 200) <= 8 && high(0, 135, 200) == 0 && high(1, 135, 200) == 0);
    run(300, still); must("nothing is drawn: no floor, the lowest levels", all(0, 0, 300) && high(0, 20, 300) == 0 && high(1, 20, 300) == 0);
    run(300, darkens); must("a dark screen: none, whatever arrives, and a new history afterwards", !any(2, 100, 202) && all(2, 205, 300));
    run(300, blinks); must("dark and light again between two looks: a new history", acts[99] == 2 && !any(2, 100, 103) && all(2, 105, 300));
    run(200, sleeps); must("the machine slept: one picture after it and those before it are not enough", all(2, 4, 100) && !any(2, 101, 200));
    run(200, falls_behind); must("a quarter of a second without a look: a new history", acts[99] == 2 && !any(2, 100, 103) && all(2, 105, 200));
    run(300, toggled); must("switched on and off while it runs: its own five pictures first, then no longer, down within 8 windows", !any(2, 0, 103) && all(2, 105, 200) && !any(2, 200, 300) && high(0, 20, 100) == 11 && low(0, 108, 200) == 17 && low(1, 108, 200) == 14 && high(0, 208, 300) == 11 && high(1, 208, 300) == 8);
    run(200, flicked); must("off for three windows and on again: its own five pictures", acts[99] == 2 && !any(2, 100, 105) && all(2, 107, 200));
    run(300, touched); must("a touch with the switch off: 600 ms of the higher floors, as before", all(2, 50, 87) && !any(2, 89, 300) && low(0, 52, 86) == 17 && high(0, 95, 200) == 11);
    run(300, touched_on); must("a touch with the switch on and no pictures: the same", all(2, 50, 87) && !any(2, 89, 300) && low(0, 52, 86) == 17 && high(0, 95, 200) == 11);
    run(700, counted); {
        unsigned hits = 0, n, touches; for (unsigned i = 100; i < 300; i++) hits += acts[i] == 2;
        unsigned long long a, b; int v; bool ok = line_n == 3;
        ok = ok && sscanf(strstr(lines[0], "smooth"), "smooth %d from %llu to %llu ms: pictures ran on in %u of 200 windows, a touch boost in %u", &v, &a, &b, &n, &touches) == 5 && v == 1 && b - a > 3195 && b - a < 3205 && touches > 25 && touches < 40 && n > 95 && n < 105 && n + touches == hits;
        ok = ok && sscanf(strstr(lines[1], "smooth"), "smooth %d from %llu to %llu ms: pictures ran on in %u of 200 windows, a touch boost in %u", &v, &a, &b, &n, &touches) == 5 && v == 2 && n > 95 && n < 105 && !any(2, 310, 500) && strstr(lines[2], "smooth 1 from ") && strstr(lines[2], " in 0 of 100 windows, a touch boost in 0\n");
        must("every change of the switch from 1 or 2 logs what held since the last one, pictures and touches apart", ok);
    }
    run(600, hot_96); must("96 C: the cap goes under the floor and wins, a level every 100 ms; at 93 C it stays", high(0, 330, 400) < 6 && high(1, 330, 400) < 4 && high(0, 400, 600) <= high(0, 330, 400));
    run(400, hot_113); must("113 C on the little cores: their lowest level, the big ones keep the floor", high(0, 212, 400) == 0 && low(1, 212, 400) == 14);
    run(400, hot_115); must("115 C on the big cores: lowest level and both leave the scheduler", high(1, 212, 400) == 0 && recommended == 0x3f);
    run(400, body); must("the body's caps of 1.0 and 1.4 GHz win over the floors", high(0, 206, 400) == 5 && high(1, 206, 400) == 5);
    run(400, full); must("all cores busy: never above the firmware's sustained levels 27 and 26", high(0, 0, 400) == 27 && high(1, 0, 400) == 26);
    args[0][0] = "wuji-f"; args[0][1] = "33554432"; run(300, steady); must("static floors (wuji-f 0x2000000): the switch does nothing", all(1, 0, 300) && high(0, 20, 300) == 11); args[0][0] = 0;
    args[0][0] = "wuji-smooth"; args[0][1] = "1"; run(300, steady_off); must("wuji-smooth=1 at boot turns it on", all(2, 4, 300) && low(0, 20, 300) == 17 && wuji_smooth == 1);
    args[0][1] = "3"; run(300, steady_off); must("wuji-smooth=3 at boot is not taken", all(1, 20, 300) && wuji_smooth == 0); args[0][0] = 0;
    patterns(); rates(); dark_ways(); values(); in_the_dark();
    return bad != 0;
}
'''


def once(s, change):
    old, new = change
    if s.count(old) != 1: sys.exit(f"--mutate: {s.count(old)} times in the file: {old!r}")
    return s.replace(old, new)


def text(tree, change=None):
    s = (pathlib.Path(tree) / "bsd/dev/wuji_cpu.c").read_text()
    if change: s = once(s, change)
    s = re.sub(r"(?m)^#include .*$", "", s).replace("__attribute__((section(\"__DATA_CONST,__const\")))", "")
    s = re.sub(r"__asm__ volatile \(.*?\);", ";", s, flags=re.S)
    # another file defines this: there it is weak, and the compiler here must not put the empty one in place
    s = re.sub(r"__attribute__\(\(weak\)\) \w+\npandora_gpu_issued\(void\)\n\{\n\treturn \w+;\n\}\n", "", s)
    s, n = re.subn(r"(const uint32_t act = )(cpu_activity\(now\);)", r"\1acts[round_ - 1] = \2", s); assert n == 1
    s, n = re.subn(r"cpu_thermal\(\);   /\* 0213", "heat(); cpu_thermal();   /* 0213", s); assert n == 1
    new = "int32_t wuji_smooth;" in s
    host = HOST.replace("@@SMOOTH@@", "" if new else "static int32_t wuji_smooth;").replace("@@FRESH@@", "memset(&cpu_pic, 0, sizeof cpu_pic);" if new else "")
    handler = (PACKAGE / "BootDiagExport.c").read_text()
    host = host.replace("NOTHING", "(cpu_pic.looks | cpu_pic.windows | cpu_pic.steady | cpu_pic.touch)" if new else "0").replace("@@SYSCTL@@", part(handler, "static int wuji_smooth_rw ").replace("EINVAL", "22"))
    return host.replace("@@FILE@@", s)


def part(s, start):
    if s.count(start) != 1: sys.exit(f"{s.count(start)} times in the package: {start!r}")
    i = s.index(start); return s[i:s.index("\n}", i) + 2] + ("\n" if s[s.index("\n}", i) + 2] != ";" else ";\n")


def display(change=None):
    s, probe = ((PACKAGE / n).read_text() for n in ("WujiDisplayStandby.cpp", "LegacyDisplayProbe.cpp"))
    if change: s = once(s, change)
    line = lambda t, k: next(l for l in t.splitlines() if k in l and l.startswith('extern "C" {volatile')) + "\n"
    parts = [part(s, k) for k in ("__attribute__((noinline)) void turnLocked(", "void standbyWaitAwakeSlow(", 'extern "C" int sheng_display_standby_control(', "static bool wantLocked(", 'extern "C" void sheng_display_standby_notify(',
        'extern "C" void wuji_display_standby_hint(', 'extern "C" bool wuji_display_dark(', 'extern "C" void sheng_display_standby_sleep_quiesce(', 'extern "C" void sheng_display_standby_wake_async(', 'extern "C" int wuji_display_sleep(', 'extern "C" void wuji_display_wake(')]
    rate = "".join(l + "\n" for l in s.splitlines() if l.startswith("enum RateStep ")) + (part(s, "struct Rate {") if "struct Rate {" in s else "")      # in StandbyState once the refresh rate is merged
    return (DISPLAY.replace("@@TURNS@@", line(s, "wuji_display_turns")).replace("@@IDLE@@", next(l for l in s.splitlines() if l.startswith("int32_t wuji_idle = ")) + "\n" + part(s, "__attribute__((noinline)) bool wuji_dark(")).replace("@@COUNT@@", line(probe, "native_legacy_transfer_good")).replace("@@STATE@@", part(s, "struct Audit {") + rate + part(s, "struct StandbyState {"))
        .replace("@@CODE@@", "".join(parts) + part(probe, "__attribute__((noinline)) void native_legacy_transfer_observed(")))


def play(tree, change=None, *arguments):
    shown_by = change if change and change[0] == "display" else None
    with tempfile.TemporaryDirectory() as d:
        c, p = pathlib.Path(d) / "t.c", pathlib.Path(d) / "d.cpp"
        c.write_text(text(tree, None if shown_by else change)); p.write_text(display(shown_by and shown_by[1:]))
        checks = ["-O1", "-w", "-fsanitize=undefined,bounds", "-fno-sanitize-recover=all"]
        for build in (["clang", "-std=gnu11", *checks, "-c", "-o", f"{d}/t.o", c], ["clang++", "-std=gnu++20", *checks, "-o", f"{d}/t", p, f"{d}/t.o"]):
            r = subprocess.run(build, capture_output=True, text=True)
            if r.returncode: sys.exit(r.stderr[:3000])
        r = subprocess.run([f"{d}/t", *arguments], capture_output=True, timeout=50)
        return r.returncode, r.stdout, r.stderr


MUTANTS = {
    "four pictures are enough": ("n >= 5", "n >= 4"), "five are not": ("n >= 5", "n >= 6"), "no rate": ("n >= 5 && n * cpu_pic.picture > now - cpu_pic.look[first].at", "n >= 5"),
    "30 a second are enough": ("NSEC_PER_SEC / 45", "NSEC_PER_SEC / 29"), "60 are not": ("NSEC_PER_SEC / 45", "NSEC_PER_SEC / 61"),
    "a shorter history": ("(i > 6 ? i - 6 : 0)", "(i > 4 ? i - 4 : 0)"), "a longer history": ("(i > 6 ? i - 6 : 0)", "(i > 7 ? i - 7 : 0)"),
    "the newest window must have a picture": ("return n >= 5", "return shown != cpu_pic.look[(i + 7) % 8].shown && n >= 5"),
    "the window before it must": ("return n >= 5", "return cpu_pic.look[(i + 7) % 8].shown != cpu_pic.look[(i + 6) % 8].shown && n >= 5"),
    "a dark screen is not looked at": ("if (turns & 1) {", "if (0) {"),
    "a darkness between two looks is not seen": ("turns != cpu_pic.turns || ", ""), "it is seen every time": ("	cpu_pic.turns = turns;\n", ""),
    "a gap is not looked at": (" || now - cpu_pic.look[(cpu_pic.looks - 1) % 8].at >= cpu_pic.gap", ""), "100 ms are no gap": (">= cpu_pic.gap", "> cpu_pic.gap"),
    "the sleep is not looked at": ("cpu_pic.looks = 0;   /*", "/*"), "the GPU's submissions instead": ("shown = __atomic_load_n(&native_legacy_transfer_good, __ATOMIC_ACQUIRE)", "shown = pandora_gpu_issued()"),
    "2 asks for the floors too": ("return steady && smooth == 1;", "return steady;"), "at 0 it looks and counts all the same": ("	if (!smooth) {\n		return false;\n	}\n", ""),
    "a history from before the switch": ("cpu_pic.touch = cpu_pic.looks = 0;", "cpu_pic.touch = 0;"), "a count of 0 is logged": ("		if (cpu_pic.smooth) {", "		if (1) {"),
    "any value at boot": ("(value == 1 || value == 2)", "value"),
    "a touch no longer counts": ("cpu_smooth(now, boost) || boost ? 2", "cpu_smooth(now, boost) ? 2"), "it hides a touch while on": ("cpu_smooth(now, boost) || boost ? 2", "cpu_smooth(now, boost) || (boost && cpu_pic.smooth != 1) ? 2"),
    "the old floors: 1011 left out": (">= 2) {\n		cpu_act.frame_at", ">= 2 && w != 0xb) {\n		cpu_act.frame_at"), "the old floors: not when the newest window is empty": (">= 2) {\n		cpu_act.frame_at", ">= 2 && (w & 1)) {\n		cpu_act.frame_at"),
    "submissions counted twice": ("cpu_act.gpu_seen = gpu;", ""),
    "the count goes on over a change": ("cpu_pic.windows = cpu_pic.steady = cpu_pic.touch = cpu_pic.looks = 0;", "cpu_pic.looks = 0;"), "the count names the new value": ("in %u\\n\", cpu_pic.smooth,", "in %u\\n\", smooth,"),
    "touches counted as pictures": ("cpu_pic.steady += steady;", "cpu_pic.steady += steady || touch;"), "the stretch begins at the start": ("		cpu_pic.since = now;\n", ""),
    "the floor goes over the caps": ("floor = floor < top ? floor : top;", ";"), "no temperature cap": ("uint32_t top = cpu_tcap[d] < dm->top ? cpu_tcap[d] : dm->top;", "uint32_t top = dm->top;"),
    "no body cap": ("top = bcap < top ? bcap : top;", ";"), "the boot argument is not read": ("if (PE_parse_boot_argn(smooth", "if (0 && PE_parse_boot_argn(smooth"),
    "slow with the little cores up": ("const bool slow = !cpu_dom[0].level && ", "const bool slow = "), "slow with the big cores up": ("!cpu_dom[1].level && wuji_dark", "wuji_dark"),
    "slow while it is lit": (" && wuji_dark(16);", ";"), "slow by the other switch": ("&& wuji_dark(16)", "&& wuji_dark(32)"), "a wait the light does not end": ("wuji_nap(slow ? 16 : 0, 16, 100)", "wuji_nap(slow ? 4 : 0, 16, 100)"),
    "never slow": ("wuji_nap(slow ? 16 : 0, 16, 100)", "IOSleep(16)"), "the temperatures at every sixth slow look": ("if (slow || round % 6 == 0)", "if (round % 6 == 0)"),
    "the static floors get it too": ("	if (!cpu_act.on) {\n		cpu_act.floor_windows++;\n		return 1;", "	if (!cpu_act.on) {\n		cpu_act.floor_windows++;\n		return wuji_smooth ? 2 : 1;"),
}
# and the display's side: each place that changes what the panel is to do must say so
STEP = "    turnLocked(st);\n"
MUTANTS |= {f"not published: {n}": ("display", a + "    " * deep + STEP, a) for n, deep, a in (
    ("a frame that waits", 0, "    st->inSystemSleep = false;\n    st->offRequestedAt = 0;\n"), ("the mode", 1, "        st->wantOff = false;\n        st->offRequestedAt = 0;\n"), ("power and black frames", 0, "    st->wantOff = off;\n"),
    ("macOS's hints", 0, "changed = (off || was) && wantLocked(st, off);\n"), ("the platform's sleep", 0, "    }\n    st->inSystemSleep = true;\n"), ("its end", 0, "    IOLockLock(st->lock);\n    st->inSystemSleep = false;\n"),
    ("the machine's sleep", 0, "    __atomic_store_n(&st->held, true, __ATOMIC_SEQ_CST);\n"), ("its wake", 0, "    __atomic_store_n(&st->held, false, __ATOMIC_SEQ_CST);\n"))}
WHOLE = "dark = st->wantOff || st->inSystemSleep || st->held || (st->hints & 2u);"
MUTANTS |= {"dark: not " + n: ("display", WHOLE, WHOLE.replace(a, "")) for n, a in (("power", "st->wantOff || "), ("the machine", " || st->held"), ("the backlight", " || (st->hints & 2u)"))}
MUTANTS["dark: a frame without layers alone"] = ("display", "(st->hints & 2u)", "(st->hints & 3u)")
if __name__ == "__main__":
    a = sys.argv[1:]
    if not a: sys.exit(__doc__)
    code, out, err = play(a[0]); print(out.decode(), err.decode()[:2000], sep="", end="")
    if "--before" in a:
        same = [play(t, None, "hour")[1] for t in (a[0], a[a.index("--before") + 1])]
        ok = same[0] == same[1] and len(same[0]) == 450000; code |= not ok
        print("ok  " if ok else "BAD ", f"an hour of anything with the switch off: the same {len(same[0])} levels as before, {len(set(same[0]))} different ones")
    if "--mutate" in a:
        with concurrent.futures.ThreadPoolExecutor(6) as pool:
            for name, r in zip(MUTANTS, pool.map(lambda m: play(a[0], m), MUTANTS.values())):
                bad = [l[5:] for l in r[1].decode().splitlines() if l.startswith("BAD")]; code |= not bad
                print("caught" if bad else "MISSED", name + ":", bad[0][:90] if bad else "")
    sys.exit(code)
