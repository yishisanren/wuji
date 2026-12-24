#!/usr/bin/env python3
"""Host check of the CPU governor in bsd/dev/wuji_cpu.c, and of kern.wuji_smooth (macos-0112).

usage: check-cpu-governor-host.py XNU_TREE [--mutate] [--before XNU_TREE_WITHOUT_0112]

Compiles the whole file as it is in the tree, only the barriers and the clock-measuring loop left out, and runs cpu_governor() itself: the
real tables, temperature steps and floors, with a clock, idle counters, sensors and GPU submissions of our own. One line per case, exit 1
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
static char last_line[600]; static int host_out(const char *f, ...) {char b[600]; va_list a; va_start(a, f); vsnprintf(b, sizeof b, f, a); va_end(a); if (strstr(b, "smooth")) strcpy(last_line, b); return 0;}
void IOSleep(unsigned ms);
#define printf host_out
@@FILE@@
#undef printf
volatile int32_t wuji_touch_frames[8]; static uint32_t issued; uint32_t pandora_gpu_issued(void) {return issued;}
@@SMOOTH@@
enum {ROUNDS = 260000};
static uint8_t lv[2][ROUNDS]; static jmp_buf done; static unsigned round_, rounds; static void (*step)(unsigned); static int busy[8], bad;
static uint32_t fast[2];
static void temp(int domain, int tenths) {for (int s = 0; s < 12; s++) wr32(cpu_tsens_va[domain], 0xa0 + s * 4, 1u << 21 | ((uint32_t)tenths & 0xfff));}
void IOSleep(unsigned ms) {
    if (ms != 16) {now_ns += ms * 1000000ull; return;}
    if (round_) {lv[0][round_ - 1] = (uint8_t)cpu_dom[0].level; lv[1][round_ - 1] = (uint8_t)cpu_dom[1].level;}
    if (round_ == rounds) longjmp(done, 1);
    step(round_++);                       // what happens in this window
    for (int c = 0; c < 8; c++) idle_ns[c] += (uint64_t)(16000000ll * (1000 - busy[c]) / 1000);
    now_ns += 16000000;
}
static void run(unsigned n, void (*f)(unsigned)) {
    round_ = 0; rounds = n; step = f; memset(&cpu_act, 0, sizeof cpu_act); cpu_t_out = 0; recommended = 0xff; wuji_smooth = 0;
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
static int every(unsigned r, unsigned x100) {return (r + 1) * 100 / x100 != r * 100 / x100;}   // true once in X100 / 100 windows

static void steady(unsigned r) {wuji_smooth = 1; issued++; (void)r;}
static void steady_off(unsigned r) {issued++; (void)r;}
static void other_bits(unsigned r) {wuji_smooth = 6; issued++; (void)r;}
static void slow_11(unsigned r) {wuji_smooth = 1; issued += every(r, 568);}
static void slow_30(unsigned r) {wuji_smooth = 1; issued += every(r, 208);}
static void film_60(unsigned r) {wuji_smooth = 1; issued += every(r, 104);}
static void stops(unsigned r) {wuji_smooth = 1; issued += r < 100; for (int c = 0; c < 8; c++) busy[c] = r < 100 ? 100 : 20;}
static void still(unsigned r) {wuji_smooth = 1; for (int c = 0; c < 8; c++) busy[c] = 20; (void)r;}
static void toggled(unsigned r) {wuji_smooth = r >= 100 && r < 200; issued++;}
static void touched(unsigned r) {issued += r < 200; wuji_touch_frames[5] += r == 50;}
static void hot_96(unsigned r) {steady(r); if (r == 200) temp(0, 960), temp(1, 960); if (r == 400) temp(0, 930), temp(1, 930);}
static void hot_113(unsigned r) {steady(r); if (r == 200) temp(0, 1130);}
static void hot_115(unsigned r) {steady(r); if (r == 200) temp(1, 1150);}
static void body(unsigned r) {steady(r); if (r == 200) pandora_cpu_body_cap(1000000, 1400000);}
static void full(unsigned r) {steady(r); for (int c = 0; c < 8; c++) busy[c] = 1000;}
static uint32_t seed; static uint32_t rnd(uint32_t n) {seed = seed * 1103515245u + 12345u; return (seed >> 8) % n;}
static void anything(unsigned r) {
    if (r == 0) seed = 7;
    static unsigned rate; if (!rnd(60)) rate = rnd(5); issued += rate && !rnd(rate); wuji_touch_frames[5] += !rnd(400);
    if (!rnd(30)) for (int c = 0; c < 8; c++) busy[c] = (int)rnd(1001);
    if (!rnd(200)) temp((int)rnd(2), 700 + (int)rnd(460)); if (!rnd(900)) pandora_cpu_body_cap(rnd(2) ? 800000 + rnd(2500000) : 0, rnd(2) ? 800000 + rnd(3000000) : 0);
}
int main(int c, char **v) {
    if (c > 1 && !strcmp(v[1], "hour")) {run(225000, anything); fwrite(lv[0], 1, 225000, stdout); fwrite(lv[1], 1, 225000, stdout); return 0;}
    run(300, steady_off); must("switch off, a picture in every window: the old floors, 11 and 8", low(0, 20, 300) == 11 && high(0, 20, 300) == 11 && low(1, 20, 300) == 8 && high(1, 20, 300) == 8);
    run(300, steady); must("switch on: 17 and 14 from the third window with a picture on, and they stay", low(0, 20, 300) == 17 && high(0, 20, 300) == 17 && low(1, 20, 300) == 14 && high(1, 20, 300) == 14);
    run(300, other_bits); must("another bit of the switch does nothing", high(0, 20, 300) == 11 && high(1, 20, 300) == 8);
    run(600, slow_11); must("11 pictures a second: never more than the old floors", high(0, 20, 600) <= 11 && high(1, 20, 600) <= 8);
    run(600, slow_30); must("30 pictures a second: never more than the old floors", high(0, 20, 600) <= 11 && high(1, 20, 600) <= 8);
    run(600, film_60); must("60 pictures a second get the higher floors", low(0, 20, 600) == 17 && low(1, 20, 600) == 14);
    run(200, stops); must("it stops: the higher floors are gone within 8 windows (0.13 s), every floor within 35 (0.56 s)", low(0, 20, 100) == 17 && high(0, 108, 200) <= 11 && high(1, 108, 200) <= 8 && high(0, 135, 200) == 0 && high(1, 135, 200) == 0);
    run(300, still); must("nothing is drawn: no floor, the lowest levels", high(0, 20, 300) == 0 && high(1, 20, 300) == 0);
    run(300, toggled); must("switched on and off while it runs: up at once, down within 8 windows", high(0, 20, 100) == 11 && low(0, 103, 200) == 17 && low(1, 103, 200) == 14 && high(0, 208, 300) == 11 && high(1, 208, 300) == 8);
    run(300, touched); must("a touch with the switch off: 600 ms of the higher floors, as before", low(0, 52, 86) == 17 && high(0, 95, 200) == 11);
    run(600, hot_96); must("96 C: the cap goes under the floor and wins, a level every 100 ms; at 93 C it stays", high(0, 330, 400) < 6 && high(1, 330, 400) < 4 && high(0, 400, 600) <= high(0, 330, 400));
    run(400, hot_113); must("113 C on the little cores: their lowest level, the big ones keep the floor", high(0, 212, 400) == 0 && low(1, 212, 400) == 14);
    run(400, hot_115); must("115 C on the big cores: lowest level and both leave the scheduler", high(1, 212, 400) == 0 && recommended == 0x3f);
    run(400, body); must("the body's caps of 1.0 and 1.4 GHz win over the floors", high(0, 206, 400) == 5 && high(1, 206, 400) == 5);
    run(400, full); must("all cores busy: never above the firmware's sustained levels 27 and 26", high(0, 0, 400) == 27 && high(1, 0, 400) == 26);
    args[0][0] = "wuji-f"; args[0][1] = "33554432"; run(300, steady); must("static floors (wuji-f 0x2000000): the switch does nothing", high(0, 20, 300) == 11); args[0][0] = 0;
    args[0][0] = "wuji-smooth"; args[0][1] = "1"; run(300, steady_off); must("wuji-smooth=1 at boot turns it on", low(0, 20, 300) == 17 && wuji_smooth == 1); args[0][0] = 0;
    args[0][0] = "pandora_cpu_log"; args[0][1] = "2"; run(300, steady); must("the governor's line says how often it was used", strstr(last_line, "smooth 1: 100% of windows")); args[0][0] = 0;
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
    s = re.sub(r"__attribute__\(\(weak\)\) uint32_t\npandora_gpu_issued\(void\)\n\{\n\treturn 0;\n\}\n", "", s)
    return HOST.replace("@@FILE@@", s).replace("@@SMOOTH@@", "" if "int32_t wuji_smooth;" in s else "static int32_t wuji_smooth;")


def play(tree, change=None, *arguments):
    with tempfile.TemporaryDirectory() as d:
        c = pathlib.Path(d) / "t.c"; c.write_text(text(tree, change))
        r = subprocess.run(["clang", "-std=gnu11", "-O1", "-w", "-fsanitize=undefined,bounds", "-fno-sanitize-recover=all", "-o", f"{d}/t", c], capture_output=True, text=True)
        if r.returncode: sys.exit(r.stderr[:3000])
        r = subprocess.run([f"{d}/t", *arguments], capture_output=True, timeout=50)
        return r.returncode, r.stdout, r.stderr


MUTANTS = {
    "one picture in four windows is enough": ("drawn >= 3", "drawn >= 1"), "two are enough": ("drawn >= 3", "drawn >= 2"), "four pictures are not enough": ("drawn >= 3", "drawn >= 5"),
    "the switch is not looked at": (" && (__atomic_load_n(&wuji_smooth, __ATOMIC_RELAXED) & 1)", ""), "any bit turns it on": ("__ATOMIC_RELAXED) & 1)", "__ATOMIC_RELAXED))"),
    "it keeps on after the last picture": ("const bool steady = drawn", "static bool steady; steady = steady || drawn"),
    "a touch no longer counts": ("const bool boost = steady || (cpu_act.touch_at", "const bool boost = steady || (0 && cpu_act.touch_at"),
    "the floor goes over the caps": ("floor = floor < top ? floor : top;", ";"), "no temperature cap": ("uint32_t top = cpu_tcap[d] < dm->top ? cpu_tcap[d] : dm->top;", "uint32_t top = dm->top;"),
    "no body cap": ("top = bcap < top ? bcap : top;", ";"), "the boot argument is not read": ("(void)PE_parse_boot_argn(smooth", "if (0) (void)PE_parse_boot_argn(smooth"),
    "the static floors get it too": ("	if (!cpu_act.on) {\n		cpu_act.floor_windows++;\n		return 1;", "	if (!cpu_act.on) {\n		cpu_act.floor_windows++;\n		return wuji_smooth ? 2 : 1;"),
    "submissions counted twice": ("cpu_act.gpu_seen = gpu;", ""),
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
