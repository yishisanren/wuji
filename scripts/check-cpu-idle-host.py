#!/usr/bin/env python3
"""Host check of the cores' retention state in osfmk/arm/wuji_cpu_idle.c (0074, macos-0103) and of the big cores' in the dark (macos-0121).

usage: check-cpu-idle-host.py XNU_TREE [--before XNU_TREE_WITHOUT_0121] [--mutate]

Compiles the whole file as it is in the tree, only the three functions that hold an SMC replaced, and wuji_dark() as it is in package/WujiDisplayStandby.cpp.
1 every state (on or off, held, dark, switch, core, distance of the next timer) times one idle: retention or WFI, and what is counted.
2 every state (nothing stopped, the big cores stopped, all stopped) times every way out of retention, per kind of core, up to its limit.
3 random hours against a model of the rules; how often each rule was met is printed.
4 --before: with 64 of kern.wuji_idle off, or lit, the same hours give the same calls, counts and log as the file without macos-0121.
--mutate breaks each rule once and expects a failure."""
import concurrent.futures, pathlib, re, subprocess, sys, tempfile

PACKAGE = pathlib.Path(__file__).resolve().parents[1] / "package"
HOST = r'''
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define XNU_TARGET_OS_OSX 1
#define __improbable(x) (x)
#define os_atomic_inc(p, o) ((void)++*(p))
#define os_atomic_andnot(p, v, o) ((void)(*(p) &= ~(v)))
#define REASON_CLPC_SYSTEM 0
#define PROCESSOR_NULL ((processor_t)0)
#define THREAD_NULL ((thread_t)0)
#define SIGPdisabled 1u
enum {PROCESSOR_IDLE = 1, PROCESSOR_RUNNING = 4};
struct recount_usage {int x;}; typedef struct thread *thread_t;
typedef struct processor {int state; int pr_recount; thread_t idle_thread;} *processor_t;
typedef struct {thread_t cpu_active_thread; struct {uint64_t deadline;} rtclock_timer; int cpu_running; struct {uint64_t irq_ex_cnt, ipi_cnt, timer_cnt;} cpu_stat; uint32_t cpu_signal;} cpu_data_t;
static struct {void *cpu_data_vaddr;} CpuDataEntries[8];
static processor_t cpu_to_processor(int c) {(void)c; return 0;} static int ml_get_max_cpu_number(void) {return 7;} static uint64_t thread_tid(thread_t t) {(void)t; return 0;}
static void recount_processor_usage(int *r, struct recount_usage *u, uint64_t *i) {(void)r; (void)u; *i = 0;} static void sched_perfcontrol_update_recommended_cores_reason(uint64_t c, int r, int f) {(void)c; (void)r; (void)f;}
/* 24 MHz, as the tablet */
static uint64_t now_; static uint64_t mach_absolute_time(void) {return now_;}
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) {*t = ns * 24 / 1000;} static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t * 1000 / 24;}
static uint32_t flags_ = 0x400000; static int PE_parse_boot_argn(const char *n, void *v, int s) {if (strcmp(n, "wuji-f")) return 0; memcpy(v, &flags_, s); return 1;}
static unsigned cpu_; static uint64_t rsr(const char *n) {return strcmp(n, "MPIDR_EL1") ? exit(3), 0 : cpu_ < 6 ? cpu_ << 8 : 1u << 16 | (cpu_ - 6) << 8;}
#define __builtin_arm_rsr64 rsr
static char said_[8192]; static size_t len_; static int say(const char *f, ...) {va_list a; va_start(a, f); len_ += vsnprintf(said_ + len_, sizeof said_ - len_, f, a); va_end(a); return 0;}
#define printf say
/* one idle: how long it lasts, whichever way; what the firmware says */
static uint64_t lasts_; static int32_t says_; static unsigned rets_, wfis_, in_; static uint64_t state_;
static void wfi_(void) {wfis_++; now_ += lasts_;}
#define __builtin_arm_wfi wfi_
static int32_t suspend_(uint64_t s); static int32_t psci_(uint64_t f, uint64_t a) {(void)f; (void)a; return 0;}
uint32_t wuji_display_turns; volatile uint32_t sheng_sigp_recovered;
@@IDLE@@
@@DARK@@
@@FILE@@
#undef printf
static int32_t suspend_(uint64_t s) {rets_++; state_ = s; in_ += pidle_cpu[cpu_].in_ret; if (!says_) now_ += lasts_; return says_;}
#define US 24ull
static unsigned bad_; static unsigned long cells_; static const char *where_ = "";
#define must(x) do {cells_++; if (!(x)) {if (bad_++ < 5) printf("WRONG %s, line %d: %s (cpu %u)\n", where_, __LINE__, #x, cpu_);}} while (0)
static void fresh(int on) {
    memset(pidle_cpu, 0, sizeof pidle_cpu); pidle_error = 0; pidle_held = 0; memset(&pidle_late_stops, 0, sizeof pidle_late_stops); flags_ = on ? 0x400000 : 0; len_ = 0; now_ = 1000000000; pandora_idle_start();
}
/* 1: retention, else 0; the counters of the core and nobody else's have to fit */
static int idle(unsigned cpu, uint64_t pop, uint64_t lasts, int32_t says) {
    cpu_ = cpu; lasts_ = lasts; says_ = says; rets_ = wfis_ = in_ = 0; state_ = 0; struct pidle_cpu old[8]; memcpy(old, pidle_cpu, sizeof old); const struct pidle_cpu *n = &pidle_cpu[cpu & 7], *o = &old[cpu & 7];
    pandora_idle_wfi(cpu, pop); if (cpu > 7) {must(!rets_ && wfis_ == 1 && !memcmp(old, pidle_cpu, sizeof old)); return 0;}
    must(rets_ <= 1 && wfis_ == !(rets_ && !says) && in_ == rets_ && (!rets_ || state_ == 4) && !n->in_ret);
    must(n->ret == o->ret + (rets_ && !says) && n->ret_time == o->ret_time + (rets_ && !says ? lasts : 0) && n->wfi == o->wfi + wfis_ && n->fail == o->fail + (rets_ && says));
    for (unsigned c = 0; c < 8; c++) if (c != cpu) must(!memcmp(&old[c], &pidle_cpu[c], sizeof old[c]));
    return rets_;
}
static const uint64_t NONE = ~0ull;
static unsigned long hits_[2][2][2][2][3][2];     /* on, held, dark, switch, core, retention */
static void table(void) {
    static const int32_t switches[] = {0, 54, 64, 118, -65, -1}; where_ = "table";
    for (int on = 0; on < 2; on++) for (int held = 0; held < 2; held++) for (int dark = 0; dark < 2; dark++) for (unsigned w = 0; w < 6; w++) for (unsigned c = 0; c < 9; c++) for (int d = 0; d < 7; d++) {
        fresh(on); wuji_cpu_idle_hold(held); wuji_display_turns = 6 + dark; wuji_idle = switches[w]; const int kind = c == 0 || c == 8 ? 0 : c < 6 ? 1 : 2;
        const uint64_t need = (kind == 2 ? 686 : 560) * US, pops[] = {now_ - 5, now_, now_ + 1, now_ + need - 1, now_ + need, now_ + 100000 * US, NONE};
        const int may = on && !held && (kind == 1 || (kind == 2 && dark && (switches[w] & 64))), want = may && d >= 4; const uint64_t near = pidle_cpu[c & 7].near;
        const int got = idle(c, pops[d], 5, 0); must(got == want); must(pidle_cpu[c & 7].near == near + (may && !want));
        if (got) must(pidle_cpu[c].shortr == 1);
        hits_[on][held][dark][switches[w] >> 6 & 1][kind][got]++;
    }
    wuji_idle = 54;
}
/* every way out of retention, per kind of core, until it stops: who is stopped then, and who is not */
static unsigned long outs_[2][8];
static void ways(void) {
    enum {FINE, SHORT, EDGE, LATE, LATE50, VERY, NOPOP, REFUSED}; where_ = "ways out";
    for (int kind = 0; kind < 2; kind++) for (int way = 0; way < 8; way++) for (int both = 0; both < 3; both++) {
        fresh(1); wuji_display_turns = 7; wuji_idle = 118; const uint64_t need = (kind ? 686 : 560) * US, far = 5000 * US;
        if (both == 1) for (unsigned c = kind ? 6 : 1, i = 0; i < 2; i++) must(idle(c, now_ + far, far + 60000 * US, 0));      /* two late ones already */
        if (both == 2) for (unsigned c = kind ? 1 : 6, i = 0; i < 2; i++) must(idle(c, now_ + far, far + 60000 * US, 0));      /* two of the others' */
        const uint64_t lasts[] = {need, need - 1, far + 1000 * US, far + 1000 * US + 1, far + 50000 * US, far + 50000 * US + 1, 3600000000ull * US, 0};
        unsigned n = 0; const unsigned stop = way == VERY ? (both == 1 ? 1 : 3) : way == REFUSED ? 8 : 0;
        for (; n < 40; n++) {
            const unsigned c = way == REFUSED ? (kind ? 7 : 5) : kind ? 6 + n % 2 : 1 + n % 5; const struct pidle_cpu o = pidle_cpu[c]; const int went = idle(c, way == NOPOP ? NONE : now_ + far, lasts[way], way == REFUSED ? -2 : 0);
            must(went == (!stop || n < stop)); if (!went) break; outs_[kind][way]++; const struct pidle_cpu *p = &pidle_cpu[c];
            must(p->shortr == o.shortr + (way == SHORT)); must(p->late_ret == o.late_ret + (way == LATE || way == LATE50 || way == VERY)); must(way == REFUSED ? pidle_error == -2 : !pidle_error);
            if (way == LATE || way == LATE50 || way == VERY) must(p->late_max >= lasts[way] - far);
        }
        must(n == (stop ? stop : 40)); if (!stop) continue;
        /* a stopped small core stops all, as it did; a big one the two big ones */
        for (unsigned c = 1; c < 8; c++) must(idle(c, now_ + far, need, 0) == (kind && c < 6));
        len_ = 0; pandora_idle_log(); must(strstr(said_, kind ? "| mode 3," : "| mode 0,")); must(!!strstr(said_, "| late stops 0") == (way == REFUSED && !both));
    }
    fresh(1); len_ = 0; pandora_idle_log(); must(strstr(said_, "| mode 1, refused 0")); fresh(0); len_ = 0; pandora_idle_log(); must(strstr(said_, "| mode 0,"));
}
static uint64_t seed_; static uint32_t rnd(uint32_t n) {seed_ = seed_ * 6364136223846793005ull + 1442695040888963407ull; return (uint32_t)(seed_ >> 33) % n;}
static unsigned long met_[8];     /* a small one's, a big one's retention; a big one's WFI lit, switch off, held; the big ones stopped, all stopped; switched off in the dark, then WFI */
static uint64_t trace_ = 14695981039346656037ull; static void note(const void *p, size_t n) {for (size_t i = 0; i < n; i++) trace_ = (trace_ ^ ((const uint8_t *)p)[i]) * 1099511628211ull;}
/* old: only what the file without macos-0121 has as well */
static void hours(unsigned n, int old) {
    where_ = "hours"; static const int32_t switches[] = {54, 118, 118, 64, 0};
    for (unsigned h = 0; h < n; h++) {
        seed_ = h + 1; fresh(1); int all = 0, two = 0, held = 0, was = 0; unsigned late[2] = {0}, fail[8] = {0}; wuji_idle = old ? 54 : 118; const unsigned rare = rnd(3) ? 400 : 30; char text[sizeof said_];
        for (unsigned i = 0; i < 3000; i++) {
            if (!rnd(40)) wuji_display_turns++;
            if (!rnd(60)) {const int32_t w = old && (wuji_display_turns & 1) ? 54 : switches[rnd(5)]; was = (wuji_display_turns & 1) && (wuji_idle & 64) && !(w & 64); wuji_idle = w;}
            if (old && (wuji_display_turns & 1)) wuji_idle &= ~64;
            if (!rnd(200)) wuji_cpu_idle_hold(held = !held);
            now_ += rnd(2000) * US; const unsigned c = rnd(8), big = c > 5; const uint64_t need = (big ? 686 : 560) * US, pop = rnd(9) ? now_ + rnd(4) * (need / 2) + rnd(3) : rnd(2) ? NONE : now_ + 40000 * US;
            const int far = pop > now_ && pop - now_ >= need, dark = wuji_display_turns & 1, want = far && c && !all && !held && (!big || (dark && (wuji_idle & 64) && !two));
            uint64_t lasts = rnd(3) ? rnd(3000) * US : far && pop != NONE ? pop - now_ : 5; const int32_t says = rnd(rare) ? 0 : -(int)rnd(4) - 1; if (!rnd(rare) && far && pop != NONE) lasts = pop - now_ + (rnd(2) ? 50000 * US + 1 : 50000 * US);
            const uint64_t from = now_; const int got = idle(c, pop, lasts, says); must(got == want); const int32_t r[] = {got, (int32_t)c, pidle_error}; note(r, sizeof r);
            if (got && says && ++fail[c] >= 8) *(big ? &two : &all) = 1;
            if (got && !says && pop != NONE && from + lasts > pop + 50000 * US && ++late[big] >= 3) *(big ? &two : &all) = 1;
            met_[0] += got && !big; met_[1] += got && big; if (big && far && !all && !two && !got) met_[held ? 4 : !dark ? 2 : 3]++; if (big && far && was && !got) met_[7]++; if (got) was = 0;
            if (!rnd(300)) {len_ = 0; pandora_idle_log(); memcpy(text, said_, len_); note(text, len_); char mode[16]; snprintf(mode, sizeof mode, "| mode %d,", !all | two << 1); must(strstr(said_, mode)); }
        }
        met_[5] += two; met_[6] += all; note(pidle_cpu, sizeof pidle_cpu);
    }
}
int main(int argc, char **argv) {
    if (argc > 1) {hours(400, 1); printf("%016llx\n", (unsigned long long)trace_); return 0;}      /* what is printed is compared, not judged: the older file has no model here */
    table(); printf("states x one idle: WFI, retention (0: core 0 and no such core, 1: cores 1-5, 2: cores 6-7)\n");
    for (int k = 0; k < 3; k++) for (int i = 0; i < 16; i++) printf("%s%s %s %-4s 64=%d %5lu %5lu%s", i % 4 ? "   " : k == 0 ? "0  " : k == 1 ? "1  " : "2  ", i & 8 ? "on " : "off", i & 4 ? "held" : "free", i & 2 ? "dark" : "lit", i & 1,
        hits_[i >> 3][i >> 2 & 1][i >> 1 & 1][i & 1][k][0], hits_[i >> 3][i >> 2 & 1][i >> 1 & 1][i & 1][k][1], i % 4 == 3 ? "\n" : "");
    ways(); static const char *const names[] = {"in time", "short", "1 ms late", "just over 1 ms", "50 ms late", "over 50 ms", "no timer", "refused"}; printf("ways out of retention, cores 1-5 and 6-7:"); for (int w = 0; w < 8; w++) printf(" %s %lu %lu%s", names[w], outs_[0][w], outs_[1][w], w < 7 ? "," : "\n");
    hours(2000, 0); static const char *const what[] = {"retention 1-5", "6-7", "6-7 WFI for the light", "for the switch", "for the hold", "big ones stopped", "all stopped", "switched off in the dark, WFI at the next idle"}; printf("random:"); for (int i = 0; i < 8; i++) {printf(" %s %lu%s", what[i], met_[i], i < 7 ? "," : "\n"); must(met_[i]);}
    printf("%s %lu comparisons, %u wrong\n", bad_ ? "NOT ok" : "ok ", cells_, bad_); return bad_ != 0;
}
'''

def body(text, name):
    """from its return type to the closing brace in the first column"""
    at = re.search(r"^static [a-z0-9_]+\n" + name + r"\(", text, re.M).start()
    return text[at:text.index("\n}\n", at) + 3]

def source(tree, change=None):
    text = (pathlib.Path(tree) / "osfmk/arm/wuji_cpu_idle.c").read_text()
    if change:
        assert text.count(change[0]) == 1, (text.count(change[0]), change[0])
        text = text.replace(*change)
    for name, now in ("pidle_cpu_suspend", "static int32_t\npidle_cpu_suspend(uint64_t state)\n{\n\treturn suspend_(state);\n}\n"), ("pidle_psci", "static int32_t\npidle_psci(uint64_t fn, uint64_t arg)\n{\n\treturn psci_(fn, arg);\n}\n"), \
            ("wuji_wdt_smc", "static uint64_t\nwuji_wdt_smc(uint64_t fid, uint64_t a1, uint64_t a2)\n{\n\treturn fid * 0 + a1 * 0 + a2 * 0;\n}\n"):
        old = body(text, name)
        assert '__asm__ volatile' in old and 'smc #0' in old
        text = text.replace(old, now)
    assert "__asm__" not in text
    text = re.sub(r"^#include .*$", "", text, flags=re.M).replace('__attribute__((section("__DATA_CONST,__const")))', "")
    package = (PACKAGE / "WujiDisplayStandby.cpp").read_text()
    dark = re.search(r"^__attribute__\(\(noinline\)\) bool wuji_dark\(.*?\n\}\n", package, re.M | re.S)[0]
    switch = re.search(r"^int32_t wuji_idle = \d+;", package, re.M)[0]
    return HOST.replace("@@IDLE@@", switch).replace("@@DARK@@", dark).replace("@@FILE@@", text)

def build(tree, where, change=None, san=True):
    c = pathlib.Path(where) / "t.c"
    c.write_text(source(tree, change))
    flags = ["-fsanitize=undefined,address", "-fno-sanitize-recover=all"] if san else []
    r = subprocess.run(["clang", "-std=gnu11", "-O1" if san else "-O2", "-Wall", "-Werror", "-Wno-unused-function", "-Wno-unused-variable", "-Wno-unused-const-variable", "-Wno-format", *flags, str(c), "-o", str(c.with_suffix(""))], capture_output=True, text=True)
    if r.returncode:
        raise SystemExit(("does not compile: " + str(change) if change else "does not compile") + "\n" + r.stderr[:1500])
    return str(c.with_suffix(""))

MUTANTS = [
    ("the big cores in the light as well", "(!big || wuji_dark(64))", "(!big || 1)"),
    ("another bit's switch", "wuji_dark(64)", "wuji_dark(16)"),
    ("all cores only in the dark", "(!big || wuji_dark(64))", "wuji_dark(64)"),
    ("the hold forgotten", "!__atomic_load_n(&pidle_held, __ATOMIC_ACQUIRE)", "1"),
    ("the mask forgotten", "(__atomic_load_n(&pidle_mask, __ATOMIC_RELAXED) & (1u << cpu))", "1"),
    ("the mask without the big cores", "pidle_mask = PIDLE_MASK | PIDLE_BIG;", "pidle_mask = PIDLE_MASK;"),
    ("core 0 in the mask", "#define PIDLE_MASK              0x3eu", "#define PIDLE_MASK              0x3fu"),
    ("one big core only", "#define PIDLE_BIG               0xc0u", "#define PIDLE_BIG               0x40u"),
    ("big and small mixed up", "& 0xff) != 0;   /* Aff2 1: cpu 6-7 */", "& 0xff) == 0;   /* Aff2 1: cpu 6-7 */"),
    ("the big cores' failure stops all", "\t\t__atomic_and_fetch(&pidle_mask, ~PIDLE_BIG, __ATOMIC_RELAXED);", "\t\t__atomic_store_n(&pidle_mode, 0, __ATOMIC_RELAXED);"),
    ("the small cores' failure stops the big ones", "\t\t__atomic_store_n(&pidle_mode, 0, __ATOMIC_RELAXED);", "\t\t__atomic_and_fetch(&pidle_mask, ~PIDLE_BIG, __ATOMIC_RELAXED);"),
    ("a failure stops the small cores alone", "~PIDLE_BIG, __ATOMIC_RELAXED", "~PIDLE_MASK, __ATOMIC_RELAXED"),
    ("late wake-ups in one count", "&pidle_late_stops[big]", "&pidle_late_stops[0]"),
    ("two late wake-ups", "1u, __ATOMIC_RELAXED) >= 3)", "1u, __ATOMIC_RELAXED) >= 2)"),
    ("four late wake-ups", "1u, __ATOMIC_RELAXED) >= 3)", "1u, __ATOMIC_RELAXED) > 3)"),
    ("late does not stop", "\t\t\t\t\t\tpidle_stop(big);        /* the timer did not wake it */\n", "\t\t\t\t\t\t;\n"),
    ("nine refusals", "++pc->fail >= 8", "++pc->fail > 8"),
    ("refusals do not stop", "\t\t\t\tpidle_stop(big);                /* refused */\n", ""),
    ("one threshold for both", "pop - now >= pidle_res[big]", "pop - now >= pidle_res[0]"),
    ("the threshold itself is too near", "pop - now >= pidle_res[big]", "pop - now > pidle_res[big]"),
    ("a big core's threshold as a small one's", "nanoseconds_to_absolutetime(686 * 1000ull", "nanoseconds_to_absolutetime(560 * 1000ull"),
    ("a timer in the past", "pop > now && pop - now", "pop - now"),
    ("another state", "#define PIDLE_STATE_RET         0x4u", "#define PIDLE_STATE_RET         0x1000054u"),
    ("no WFI after a refusal", "\tpc->wfi++;\n\t__builtin_arm_wfi();", "\tpc->wfi++;\n\tif (!pc->fail) __builtin_arm_wfi();"),
    ("the log hides that the big cores were stopped", "pidle_mode | (pidle_mask & PIDLE_BIG ? 0 : 2)", "pidle_mode"),
    ("the log forgets their late stops", "pidle_late_stops[0] + pidle_late_stops[1]", "pidle_late_stops[0]"),
]

def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    tree, before = args[0], args[1] if "--before" in sys.argv else None
    with tempfile.TemporaryDirectory(dir=str(pathlib.Path.home() / ".cache")) as tmp:
        def place(name):
            d = pathlib.Path(tmp) / name
            d.mkdir()
            return d
        with concurrent.futures.ThreadPoolExecutor(3) as pool:
            jobs = {san: pool.submit(lambda s: subprocess.run([build(tree, place("san" if s else "fast"), san=s)], capture_output=True, text=True), san) for san in (True, False)}
            old = pool.submit(lambda: subprocess.run([build(before, place("before")), "hours"], capture_output=True, text=True)) if before else None
            runs = {san: j.result() for san, j in jobs.items()}
            print(runs[True].stdout + runs[True].stderr[:2000], end="")
            bad = runs[True].returncode or runs[False].returncode or runs[True].stdout != runs[False].stdout
            print("NOT ok: with and without the sanitizers" if bad else "ok  the same with the sanitizers and at -O2 without")
            if before:
                now = subprocess.run([str(pathlib.Path(tmp) / "san/t"), "hours"], capture_output=True, text=True)
                same = now.returncode == 0 and now.stdout == old.result().stdout and len(now.stdout) > 10
                print("ok  64 off or lit: 400 random hours give the same calls, counts and log as before macos-0121" if same else "NOT ok: differs from before: " + now.stdout + old.result().stdout + old.result().stderr[:500])
                bad = bad or not same
            if "--mutate" in sys.argv and not bad:      # what is broken fails for its own sake
                def one(i):
                    r = subprocess.run([build(tree, place(f"m{i}"), MUTANTS[i][1:], san=False)], capture_output=True, text=True)
                    return r.returncode != 0
                caught = list(pool.map(one, range(len(MUTANTS))))
                for m, c in zip(MUTANTS, caught):
                    if not c:
                        print("MISSED " + m[0])
                print(f"{sum(caught)} of {len(MUTANTS)} broken rules noticed")
                bad = bad or not all(caught)
    sys.exit(bool(bad))

main()
