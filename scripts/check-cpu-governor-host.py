#!/usr/bin/env python3
"""Host check of the CPU governor in bsd/dev/wuji_cpu.c, and of kern.wuji_smooth (macos-0112).

usage: check-cpu-governor-host.py XNU_TREE [--mutate] [--before XNU_TREE_WITHOUT_0112]

Compiles the whole file as it is in the tree, only the barriers and the clock-measuring loop left out, and runs cpu_governor() itself: the
real tables, temperature steps and floors, with a clock, idle counters, sensors, GPU submissions and pictures of our own. One line per case, exit 1
when one is wrong. --mutate breaks each rule once and expects a failure. --before runs the same random hour on both files with the switch
off and expects the same levels in every window."""
import concurrent.futures, pathlib, re, subprocess, sys, tempfile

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
void IOSleep(unsigned ms);
enum {ROUNDS = 260000};
static uint8_t acts[ROUNDS]; static unsigned round_;     // what cpu_activity() said in each window
#define printf host_out
@@FILE@@
#undef printf
volatile int32_t wuji_touch_frames[8]; static uint32_t issued; uint32_t pandora_gpu_issued(void) {return issued;}
volatile uint32_t native_legacy_transfer_good; static bool dark; bool wuji_display_dark(void) {return dark;}
#define shown native_legacy_transfer_good
@@SMOOTH@@
static uint8_t lv[2][ROUNDS]; static jmp_buf done; static unsigned rounds; static void (*step)(unsigned); static int busy[8], bad;
static uint32_t fast[2];
// a picture every PERIOD ns, up to JITTER early or late, from 5 s on; each with two submissions 8 ms apart when TWICE. A window takes WAIT ns.
static uint64_t period, jitter, picture_n, picture_from, wait_ns; static bool twice; static uint32_t seed; static uint32_t rnd(uint32_t n) {seed = seed * 1103515245u + 12345u; return (seed >> 8) % n;}
static uint64_t picture_at; static void next_picture(void) {picture_at = picture_from + ++picture_n * period + (jitter ? rnd((uint32_t)(2 * jitter)) - jitter : 0);}
static void pictures(uint64_t ns, uint64_t j) {period = ns; jitter = j; picture_n = 0; picture_from = now_ns; if (ns) next_picture();}
static void temp(int domain, int tenths) {for (int s = 0; s < 12; s++) wr32(cpu_tsens_va[domain], 0xa0 + s * 4, 1u << 21 | ((uint32_t)tenths & 0xfff));}
void IOSleep(unsigned ms) {
    if (ms != 16) {now_ns += ms * 1000000ull; return;}
    if (round_) {lv[0][round_ - 1] = (uint8_t)cpu_dom[0].level; lv[1][round_ - 1] = (uint8_t)cpu_dom[1].level;}
    if (round_ == rounds) longjmp(done, 1);
    step(round_++);                       // what happens in this window
    for (int c = 0; c < 8; c++) idle_ns[c] += (uint64_t)((long long)wait_ns * (1000 - busy[c]) / 1000);
    const uint64_t before = now_ns; now_ns += wait_ns;
    while (period && picture_at <= now_ns) {shown++; issued++; next_picture();}
    if (period && twice && (before - picture_from) / 8000000 != (now_ns - picture_from) / 8000000) issued++;
}
static void run(unsigned n, void (*f)(unsigned)) {
    round_ = 0; rounds = n; step = f; memset(acts, 9, sizeof acts); memset(&cpu_act, 0, sizeof cpu_act); @@FRESH@@ line_n = 0; dark = twice = false; wuji_cpu_slept = 0; pictures(0, 0); if (!wait_ns) wait_ns = 16000000; cpu_t_out = 0; recommended = 0xff; wuji_smooth = 0;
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

enum {HZ120 = 8333333, MS = 1000000};
static void draws(unsigned r) {if (!r) pictures(HZ120, 0);}
static void steady(unsigned r) {wuji_smooth = 1; draws(r);}
static void steady_off(unsigned r) {draws(r);}
static void other_bits(unsigned r) {wuji_smooth = 6; draws(r);}
static void submits(unsigned r) {wuji_smooth = 1; issued++; (void)r;}
static void stops(unsigned r) {wuji_smooth = 1; draws(r); if (r == 100) pictures(0, 0); for (int c = 0; c < 8; c++) busy[c] = r < 100 ? 100 : 20;}
static void still(unsigned r) {wuji_smooth = 1; for (int c = 0; c < 8; c++) busy[c] = 20; (void)r;}
static void toggled(unsigned r) {wuji_smooth = r >= 100 && r < 200; draws(r);}
static void touched(unsigned r) {issued += r < 200; wuji_touch_frames[5] += r == 50;}
static void touched_on(unsigned r) {wuji_smooth = 1; touched(r);}
static void darkens(unsigned r) {steady(r); dark = r >= 100 && r < 200;}
static void sleeps(unsigned r) {wuji_smooth = 1; if (!r) pictures(HZ120, 0); if (r == 100) pictures(0, 0), wuji_cpu_slept = 1; if (r == 101) shown++;}
static void falls_behind(unsigned r) {steady(r); if (r == 100) now_ns += 250 * MS;}
static void counted(unsigned r) {wuji_smooth = r < 100 ? 0 : r < 300 ? 1 : r < 500 ? 2 : r < 600 ? 3 : 0; if (r == 150 || r == 350) pictures(HZ120, 0); if (r == 250 || r == 450) pictures(0, 0); wuji_touch_frames[5] += r == 270;}
static void hot_96(unsigned r) {steady(r); if (r == 200) temp(0, 960), temp(1, 960); if (r == 400) temp(0, 930), temp(1, 930);}
static void hot_113(unsigned r) {steady(r); if (r == 200) temp(0, 1130);}
static void hot_115(unsigned r) {steady(r); if (r == 200) temp(1, 1150);}
static void body(unsigned r) {steady(r); if (r == 200) pandora_cpu_body_cap(1000000, 1400000);}
static void full(unsigned r) {steady(r); for (int c = 0; c < 8; c++) busy[c] = 1000;}
static void anything(unsigned r) {
    if (r == 0) seed = 7;
    static unsigned rate; if (!rnd(60)) rate = rnd(5); if (rate && !rnd(rate)) issued++, shown += rnd(3); dark = dark ? rnd(50) != 0 : !rnd(3000); wuji_touch_frames[5] += !rnd(400);
    if (!rnd(30)) for (int c = 0; c < 8; c++) busy[c] = (int)rnd(1001);
    if (!rnd(200)) temp((int)rnd(2), 700 + (int)rnd(460)); if (!rnd(900)) pandora_cpu_body_cap(rnd(2) ? 800000 + rnd(2500000) : 0, rnd(2) ? 800000 + rnd(3000000) : 0);
}
static bool any(int a, unsigned x, unsigned y) {for (; x < y; x++) if (acts[x] == a) return true; return false;}
static bool all(int a, unsigned x, unsigned y) {for (; x < y; x++) if (acts[x] != a) return false; return true;}
static void fresh(void) {memset(&cpu_act, 0, sizeof cpu_act); @@FRESH@@ dark = false; cpu_activity_start(); now_ns += 1000 * MS;}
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
        for (unsigned i = 0, k = code; i < 6; i++, k /= 3) {now_ns += waits[w] * 1000ull; shown += k % 3; n += k % 3; act = (int)cpu_activity(now_ns);}
        const bool want = n >= 5 && n * 1000000ull > 45ull * 6 * waits[w]; yes += want; wrong += (act == 2) != want;
        wuji_touch_frames[5]++; now_ns += 16 * MS; wrong += cpu_activity(now_ns) != 2;                                                  // and a touch counts whatever they did
    }
    must("the new ones: each of the 729 ways six windows can have 0, 1 or 2 new pictures, looked at every 16, 16.88, 20 and 24 ms", !wrong && yes > 1000 && yes < 2500);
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
int main(int c, char **v) {
    if (c > 1 && !strcmp(v[1], "hour")) {run(225000, anything); fwrite(lv[0], 1, 225000, stdout); fwrite(lv[1], 1, 225000, stdout); return 0;}
    run(300, steady_off); must("switch off, 120 pictures a second: the old floors, 11 and 8", all(1, 20, 300) && low(0, 20, 300) == 11 && high(0, 20, 300) == 11 && low(1, 20, 300) == 8 && high(1, 20, 300) == 8);
    run(300, steady); must("switch on: asked for from the fourth window with a picture on, 17 and 14, and they stay", all(2, 4, 300) && low(0, 20, 300) == 17 && high(0, 20, 300) == 17 && low(1, 20, 300) == 14 && high(1, 20, 300) == 14);
    run(300, other_bits); must("another bit of the switch does nothing", all(1, 20, 300) && high(0, 20, 300) == 11 && high(1, 20, 300) == 8);
    run(300, submits); must("the GPU works in every window and nothing reaches the screen: the old floors", all(1, 20, 300) && high(0, 20, 300) == 11 && high(1, 20, 300) == 8);
    run(200, stops); must("it stops: given up within 5 windows, the levels within 9 (0.15 s), every floor within 35 (0.56 s)", all(2, 4, 100) && !any(2, 105, 200) && high(0, 109, 200) <= 11 && high(1, 109, 200) <= 8 && high(0, 135, 200) == 0 && high(1, 135, 200) == 0);
    run(300, still); must("nothing is drawn: no floor, the lowest levels", all(0, 0, 300) && high(0, 20, 300) == 0 && high(1, 20, 300) == 0);
    run(300, darkens); must("a dark screen: none, whatever arrives, and a new history afterwards", !any(2, 100, 202) && all(2, 205, 300));
    run(200, sleeps); must("the machine slept: one picture after it and those before it are not enough", all(2, 4, 100) && !any(2, 101, 200));
    run(200, falls_behind); must("a quarter of a second without a look: a new history", acts[99] == 2 && !any(2, 100, 103) && all(2, 105, 200));
    run(300, toggled); must("switched on and off while it runs: asked for at once and no longer, down within 8 windows", !any(2, 0, 100) && all(2, 100, 200) && !any(2, 200, 300) && high(0, 20, 100) == 11 && low(0, 103, 200) == 17 && low(1, 103, 200) == 14 && high(0, 208, 300) == 11 && high(1, 208, 300) == 8);
    run(300, touched); must("a touch with the switch off: 600 ms of the higher floors, as before", all(2, 50, 87) && !any(2, 89, 300) && low(0, 52, 86) == 17 && high(0, 95, 200) == 11);
    run(300, touched_on); must("a touch with the switch on and no pictures: the same", all(2, 50, 87) && !any(2, 89, 300) && low(0, 52, 86) == 17 && high(0, 95, 200) == 11);
    run(700, counted); {
        unsigned hits = 0, n, touches; for (unsigned i = 100; i < 300; i++) hits += acts[i] == 2;
        unsigned long long a, b; int v; bool ok = line_n == 4 && strstr(lines[0], "smooth 0 from ") && strstr(lines[0], " in 0 of 100 windows, a touch boost in 0\n");
        ok = ok && sscanf(strstr(lines[1], "smooth"), "smooth %d from %llu to %llu ms: pictures ran on in %u of 200 windows, a touch boost in %u", &v, &a, &b, &n, &touches) == 5 && v == 1 && b - a > 3195 && b - a < 3205 && touches > 25 && touches < 40 && n > 95 && n < 105 && n + touches == hits;
        ok = ok && sscanf(strstr(lines[2], "smooth"), "smooth %d from %llu to %llu ms: pictures ran on in %u of 200 windows, a touch boost in %u", &v, &a, &b, &n, &touches) == 5 && v == 2 && n > 95 && n < 105 && !any(2, 310, 500) && strstr(lines[3], "smooth 3 from ") && strstr(lines[3], " in 0 of 100 windows, a touch boost in 0\n");
        must("every change of the switch logs what held since the last one, pictures and touches apart, also with the floors left alone", ok);
    }
    run(600, hot_96); must("96 C: the cap goes under the floor and wins, a level every 100 ms; at 93 C it stays", high(0, 330, 400) < 6 && high(1, 330, 400) < 4 && high(0, 400, 600) <= high(0, 330, 400));
    run(400, hot_113); must("113 C on the little cores: their lowest level, the big ones keep the floor", high(0, 212, 400) == 0 && low(1, 212, 400) == 14);
    run(400, hot_115); must("115 C on the big cores: lowest level and both leave the scheduler", high(1, 212, 400) == 0 && recommended == 0x3f);
    run(400, body); must("the body's caps of 1.0 and 1.4 GHz win over the floors", high(0, 206, 400) == 5 && high(1, 206, 400) == 5);
    run(400, full); must("all cores busy: never above the firmware's sustained levels 27 and 26", high(0, 0, 400) == 27 && high(1, 0, 400) == 26);
    args[0][0] = "wuji-f"; args[0][1] = "33554432"; run(300, steady); must("static floors (wuji-f 0x2000000): the switch does nothing", all(1, 0, 300) && high(0, 20, 300) == 11); args[0][0] = 0;
    args[0][0] = "wuji-smooth"; args[0][1] = "1"; run(300, steady_off); must("wuji-smooth=1 at boot turns it on", all(2, 4, 300) && low(0, 20, 300) == 17 && wuji_smooth == 1); args[0][0] = 0;
    patterns(); rates();
    return bad != 0;
}
'''


def text(tree, change=None):
    s = (pathlib.Path(tree) / "bsd/dev/wuji_cpu.c").read_text()
    if change:
        old, new = change
        if s.count(old) != 1: sys.exit(f"--mutate: {s.count(old)} times in the file: {old!r}")
        s = s.replace(old, new)
    s = re.sub(r"(?m)^#include .*$", "", s).replace("__attribute__((section(\"__DATA_CONST,__const\")))", "")
    s = re.sub(r"__asm__ volatile \(.*?\);", ";", s, flags=re.S)
    # another file defines these: there they are weak, and the compiler here must not put the empty one in place
    s = re.sub(r"__attribute__\(\(weak\)\) \w+\n(pandora_gpu_issued|wuji_display_dark)\(void\)\n\{\n\treturn \w+;\n\}\n", "", s)
    s, n = re.subn(r"(const uint32_t act = )(cpu_activity\(now\);)", r"\1acts[round_ - 1] = \2", s); assert n == 1
    new = "int32_t wuji_smooth;" in s
    host = HOST.replace("@@SMOOTH@@", "" if new else "static int32_t wuji_smooth;").replace("@@FRESH@@", "memset(&cpu_pic, 0, sizeof cpu_pic);" if new else "")
    return host.replace("@@FILE@@", s)


def play(tree, change=None, *arguments):
    with tempfile.TemporaryDirectory() as d:
        c = pathlib.Path(d) / "t.c"; c.write_text(text(tree, change))
        r = subprocess.run(["clang", "-std=gnu11", "-O1", "-w", "-fsanitize=undefined,bounds", "-fno-sanitize-recover=all", "-o", f"{d}/t", c], capture_output=True, text=True)
        if r.returncode: sys.exit(r.stderr[:3000])
        r = subprocess.run([f"{d}/t", *arguments], capture_output=True, timeout=50)
        return r.returncode, r.stdout, r.stderr


MUTANTS = {
    "four pictures are enough": ("n >= 5", "n >= 4"), "five are not": ("n >= 5", "n >= 6"), "no rate": ("n >= 5 && n * cpu_pic.picture > now - cpu_pic.look[first].at", "n >= 5"),
    "30 a second are enough": ("NSEC_PER_SEC / 45", "NSEC_PER_SEC / 29"), "60 are not": ("NSEC_PER_SEC / 45", "NSEC_PER_SEC / 61"),
    "a shorter history": ("(i > 6 ? i - 6 : 0)", "(i > 4 ? i - 4 : 0)"), "a longer history": ("(i > 6 ? i - 6 : 0)", "(i > 7 ? i - 7 : 0)"),
    "the newest window must have a picture": ("return n >= 5", "return shown != cpu_pic.look[(i + 7) % 8].shown && n >= 5"),
    "the window before it must": ("return n >= 5", "return cpu_pic.look[(i + 7) % 8].shown != cpu_pic.look[(i + 6) % 8].shown && n >= 5"),
    "a dark screen is not looked at": ("wuji_display_dark() || now", "now"), "a gap is not looked at": (" || now - cpu_pic.look[(cpu_pic.looks - 1) % 8].at > cpu_pic.gap", ""),
    "the sleep is not looked at": ("cpu_pic.looks = 0;   /*", "/*"), "the GPU's submissions instead": ("shown = native_legacy_transfer_good", "shown = pandora_gpu_issued()"),
    "the switch is not looked at": ("return steady && (smooth & 1);", "return steady;"), "any bit turns it on": ("(smooth & 1)", "smooth"),
    "a touch no longer counts": ("cpu_smooth(now, boost) || boost ? 2", "cpu_smooth(now, boost) ? 2"), "it hides a touch while on": ("cpu_smooth(now, boost) || boost ? 2", "cpu_smooth(now, boost) || (boost && !(cpu_pic.smooth & 1)) ? 2"),
    "the old floors: 1011 left out": (">= 2) {\n		cpu_act.frame_at", ">= 2 && w != 0xb) {\n		cpu_act.frame_at"), "the old floors: not when the newest window is empty": (">= 2) {\n		cpu_act.frame_at", ">= 2 && (w & 1)) {\n		cpu_act.frame_at"),
    "submissions counted twice": ("cpu_act.gpu_seen = gpu;", ""),
    "the count goes on over a change": ("cpu_pic.windows = cpu_pic.steady = cpu_pic.touch = 0;", ""), "the count names the new value": ("in %u\\n\", cpu_pic.smooth,", "in %u\\n\", smooth,"),
    "touches counted as pictures": ("cpu_pic.steady += steady;", "cpu_pic.steady += steady || touch;"), "the stretch begins at the start": ("		cpu_pic.since = now;\n", ""),
    "the floor goes over the caps": ("floor = floor < top ? floor : top;", ";"), "no temperature cap": ("uint32_t top = cpu_tcap[d] < dm->top ? cpu_tcap[d] : dm->top;", "uint32_t top = dm->top;"),
    "no body cap": ("top = bcap < top ? bcap : top;", ";"), "the boot argument is not read": ("(void)PE_parse_boot_argn(smooth", "if (0) (void)PE_parse_boot_argn(smooth"),
    "the static floors get it too": ("	if (!cpu_act.on) {\n		cpu_act.floor_windows++;\n		return 1;", "	if (!cpu_act.on) {\n		cpu_act.floor_windows++;\n		return wuji_smooth ? 2 : 1;"),
}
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
