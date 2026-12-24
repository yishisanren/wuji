// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the panel's refresh rate (kern.wuji_panel_hz): WujiDisplayStandby.cpp as it is, with the parts of WujiDpu.c, WujiDpuPresent.cpp,
// WujiBacklight.cpp and BootDiagExport.c it works with (cut out by wuji_rate_host.sh), on a made-up panel, tear check and clock. Every register access, lock and wait is a
// place where another thread may go on, drawn from the seed: a run can be repeated. usage: t SCENARIO SEEDS | t trace | t list
#include <errno.h>
#include <signal.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <ucontext.h>
#include <unistd.h>
#include <functional>
#include <string>
#include <vector>

// ---- the threads: one at a time, on a clock that only moves when all of them wait ----
static uint64_t gNow = 1000000000;
static unsigned gSwitch;                      // of 1000 places, how many let another thread go on
static uint32_t gSeed = 1;
static bool gTrace;
static uint32_t gStall = 400;
static std::string gLog;
static uint32_t rnd(uint32_t n) {gSeed ^= gSeed << 13; gSeed ^= gSeed >> 17; gSeed ^= gSeed << 5; return gSeed % n;}
[[noreturn]] static void failed(int line, const char *what) {
    fprintf(stderr, "%s", gLog.size() > 2500 ? gLog.c_str() + gLog.size() - 2500 : gLog.c_str());
    fprintf(stderr, "line %d at %llu ms: FAILED %s\n", line, (unsigned long long)(gNow / 1000000), what);
    _exit(1);
}
static std::string (*gText)();
#define CHECK(x) do {if (!(x)) {if (gText) fprintf(stderr, "%s\n", gText().c_str()); failed(__LINE__, #x);}} while (0)
struct IOLock;
struct Thread {
    ucontext_t c; std::function<void()> f; char *stack = nullptr;
    enum {Ready, Sleep, Wait, Locked, Dead} state = Ready;
    uint64_t until = 0; const void *event = nullptr; bool woken = false; IOLock *lock = nullptr; int holds = 0;
};
static std::vector<Thread *> gThreads{new Thread};
static Thread *me = gThreads[0];
struct IOLock {Thread *by = nullptr;};
static bool canRun(Thread *t) {
    switch (t->state) {
    case Thread::Ready: return true;
    case Thread::Sleep: return gNow >= t->until;
    case Thread::Wait: return t->woken || gNow >= t->until;
    case Thread::Locked: return !t->lock->by;
    default: return false;
    }
}
static void schedule() {
    for (;;) {
        std::vector<Thread *> can;
        for (auto *t : gThreads) if (canRun(t)) can.push_back(t);
        if (can.empty()) {
            uint64_t next = ~0ull;
            for (auto *t : gThreads) if ((t->state == Thread::Sleep || t->state == Thread::Wait) && t->until < next) next = t->until;
            if (next == ~0ull) failed(__LINE__, "a deadlock");
            gNow = next;
            continue;
        }
        Thread *to = can[gTrace ? 0 : rnd((uint32_t)can.size())], *from = me;
        to->state = Thread::Ready;
        if (to != from) {me = to; swapcontext(&from->c, &to->c);}
        return;
    }
}
static void spend(uint64_t ns) {me->state = Thread::Sleep; me->until = gNow + ns; schedule();}
static void place() {                         // now and then it is a while until this one goes on
    if (gTrace || rnd(1000) >= gSwitch) return;
    if (rnd(gStall)) schedule(); else spend(rnd(12000000));
}
static void entry() {me->f(); me->state = Thread::Dead; schedule(); abort();}
static Thread *start(std::function<void()> f) {
    auto *t = new Thread;
    t->f = std::move(f);
    getcontext(&t->c);
    t->c.uc_stack.ss_sp = t->stack = (char *)malloc(256 << 10);
    t->c.uc_stack.ss_size = 256 << 10;
    t->c.uc_link = nullptr;
    makecontext(&t->c, entry, 0);
    gThreads.push_back(t);
    return t;
}

// ---- the kernel ----
typedef int IOReturn, kern_return_t, wait_result_t;
typedef const void *event_t;
typedef Thread *thread_t;
typedef uintptr_t vm_offset_t;
enum {kIOReturnSuccess, KERN_SUCCESS = 0, THREAD_UNINT = 0};
#define THREAD_CONTINUE_NULL nullptr
#define NSEC_PER_MSEC 1000000ull
#define NSEC_PER_SEC 1000000000ull
#define ml_at_interrupt_context() false
uint64_t mach_absolute_time() {return gNow;}
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t;}
void nanoseconds_to_absolutetime(uint64_t t, uint64_t *at) {*at = t;}
void IOLogv(const char *format, va_list ap) {
    char t[1024];
    vsnprintf(t, sizeof t, format, ap);
    char at[32];
    snprintf(at, sizeof at, "%9.3f ", (double)gNow / 1e6);
    gLog += std::string(at) + t;
}
void IOSleep(unsigned ms) {CHECK(!me->holds); spend(ms * 1000000ull);}
void delay(unsigned us) {spend(us * 1000ull);}
IOLock *IOLockAlloc() {return new IOLock;}
void *IOMallocZero(size_t n) {return calloc(1, n);}
void IOLockLock(IOLock *l) {
    place();
    CHECK(l->by != me);
    while (l->by) {me->lock = l; me->state = Thread::Locked; schedule();}
    l->by = me;
    ++me->holds;
}
bool IOLockTryLock(IOLock *l) {place(); if (l->by) return false; l->by = me; ++me->holds; return true;}
void IOLockUnlock(IOLock *l) {CHECK(l->by == me); l->by = nullptr; --me->holds; place();}
void assert_wait_deadline(event_t e, int, uint64_t until) {me->event = e; me->until = until; me->woken = false;}
void thread_block(void *) {CHECK(!me->holds); place(); me->state = Thread::Wait; schedule(); me->event = nullptr;}
void thread_wakeup(event_t e) {for (auto *t : gThreads) if (t->event == e) t->woken = true;}
kern_return_t kernel_thread_start(void (*f)(void *, wait_result_t), void *arg, thread_t *t) {*t = start([=] {f(arg, 0);}); return 0;}
void thread_deallocate(thread_t) {}
void thread_terminate(thread_t t) {t->state = Thread::Dead; schedule();}
thread_t current_thread() {return me;}
void thread_set_thread_name(thread_t, const char *) {}
static uint32_t gRates = 15;
static bool gNoRates;
bool PE_parse_boot_argn(const char *name, void *to, size_t n) {
    CHECK(n == 4);
    const bool rates = !strcmp(name, "wuji-rates");
    if (rates ? gNoRates : strcmp(name, "disp-standby") != 0) return false;
    memcpy(to, rates ? &gRates : (const uint32_t[]) {2}, 4);
    return true;
}

// ---- the panel, its tear effect and INTF1 ----
struct Timing {uint32_t hz, reg, count;};
static const Timing kTimings[] = {{120, 7, 60}, {144, 5, 50}, {165, 0, 44}, {60, 6, 60}};   // the devicetree; count: 19200000 / (lines x hz)
static const uint32_t kLines[] = {2626, 2642, 2642, 5250};
static struct {
    uint32_t ar = 0x80000002, sync = 0x18003c, frames = 5000, tes = 0xff00;
    uint32_t hz = 120, level = 0x400;
    bool on = true, lit = true;
    uint64_t next = 0, ends = 0;
    uint32_t skipped = 0;
    std::string seq;                          // the last switch commands
    std::string rates;                        // every rate the panel has been on
    // what goes wrong
    bool wrong = false;                       // from here on a transfer may run at a count that is not the panel's
    uint64_t stuck = 0;                       // a transfer does not end before
    unsigned refuse = 0;                      // of the switch commands, a bit for each from now on that is not done
    unsigned garble = 0;                      // so many writes of the count arrive as another one
    bool drift = false;                       // the count is another one after the first transfer at another rate
    uint32_t mute = 0, off = 0, deaf = 0;     // at this rate: no tear effect; one of 10 % fewer; 120 is not taken: 1 until it was off, 2 for good
    uint64_t away = 0, awayMs = 0;            // since when it is not on 120
} hw;
static uint32_t countOf(uint32_t hz) {for (auto &t : kTimings) if (t.hz == hz) return t.count; return 0;}
static uint64_t period() {return 1000000000ull / hw.hz * (hw.off == hw.hz ? 11 : 10) / 10;}
static void advance() {
    if (!hw.next) hw.next = gNow + period();
    for (; hw.next <= gNow; hw.next += period()) {
        if (!hw.on || hw.mute == hw.hz) continue;
        ++hw.tes;
        if (!(hw.ar >> 31) || !(hw.sync & 1u << 20) || hw.ends > hw.next || hw.stuck > hw.next || ++hw.skipped < (hw.ar & 0xffffu)) continue;
        hw.skipped = 0;
        ++hw.frames;
        if ((hw.sync & 0x7ffffu) != countOf(hw.hz) && !hw.wrong) failed(__LINE__, "a transfer at another rate's count");
        if (hw.drift && hw.hz != 120) {hw.drift = false; hw.wrong = true; hw.sync ^= 1;}
        hw.ends = hw.next + 2560ull * (hw.sync & 0x7ffffu) * 1000000000ull / 19200000ull;
    }
}
static bool moving() {advance(); return gNow < hw.ends || gNow < hw.stuck;}
constexpr uint32_t kIntf1 = 0x1000 + 0x18d000 + 0x1000;
static uint32_t hwRead(uint32_t off) {
    place();
    advance();
    uint32_t v = 0;
    switch (off - kIntf1) {
    case 0xac: v = hw.frames; break;
    case 0x284: v = 1; break;
    case 0x288: v = hw.sync; break;
    case 0x294: v = 2560; break;
    case 0x298: v = hw.tes << 16 | 0x123; break;
    case 0x2b0: v = gNow < hw.stuck ? 100 : gNow < hw.ends ? 2560 - (uint32_t)((hw.ends - gNow) * 192 / 10000 / (hw.sync & 0x7ffffu)) : 2560; break;
    case 0x2b4: v = hw.ar; break;
    default: failed(__LINE__, "a register nobody reads");
    }
    if (gTrace) printf("%llu r %x\n", (unsigned long long)gNow, off - kIntf1);
    return v;
}
static void hwWrite(uint32_t off, uint32_t v) {
    place();
    if (gTrace) printf("%llu w %x %x\n", (unsigned long long)gNow, off - kIntf1, v);
    const bool runs = moving();
    if (off - kIntf1 == 0x288) {
        if (hw.garble && (v ^ hw.sync) & 0x7ffffu) {--hw.garble; v ^= 2; hw.wrong = true;}
        if ((v ^ hw.sync) & 0x7ffffu) CHECK(!runs && !(hw.ar >> 31));   // never under a transfer
        hw.sync = v;
    } else if (off - kIntf1 == 0x2b4) hw.ar = v;
    else failed(__LINE__, "a register nobody writes");
}
#define dpu_rd hwRead
#define dpu_wr hwWrite

static void panel(uint8_t c, uint8_t v, unsigned length, bool lowPower) {
    if (c == 0x38 || c == 0x2f) CHECK(!moving() && !(hw.ar >> 31) && lowPower);
    char t[16];
    snprintf(t, sizeof t, length == 1 ? "%02x " : "%02x%02x ", c, v);
    hw.seq += t;
    if (hw.seq.size() > 18) hw.seq.erase(0, hw.seq.size() - 18);
    if (c == 0x2f) {
        CHECK(hw.seq.compare(0, 14, "fe00 38 fe00 2") == 0 || hw.wrong);
        for (auto &m : kTimings) if (m.reg == v && !(hw.deaf && m.hz == 120)) {
            advance();
            if (hw.hz == 120 && m.hz != 120) hw.away = gNow;
            if (hw.hz != 120 && m.hz == 120) hw.awayMs = (gNow - hw.away) / 1000000;
            if (m.hz != hw.hz) {hw.rates += std::to_string(m.hz) + " "; hw.next = gNow + 1000000;}
            hw.hz = m.hz;
            hw.level = ~0u;                   // the worst case: a changed rate takes the brightness with it, so it has to be sent once more
        }
    }
    if (c == 0x28) {CHECK((hw.hz == 120 && (hw.sync & 0x7ffffu) == 60) || hw.wrong); hw.lit = false;}   // the wake knows only 120
    if (c == 0x10) {advance(); hw.on = false; if (hw.deaf == 1) hw.deaf = 0;}
    if (c == 0x11) {advance(); hw.on = true;}
    if (c == 0x29) hw.lit = true;
}

// ---- WujiBacklight.cpp's commands and gate, and the rest of the package ----
#include "WujiLog.h"
#define DC(text) text
constexpr uint32_t kGateAsleep = 1u << 30, kGateKept = 1u << 31, kMaxLevel = 0xfff, kDefaultLevel = 0x200;
extern "C" {
volatile int32_t native_backlight_stats[16] = {3, 0, 0x400, 5};
extern volatile uint32_t native_legacy_swapstat[16] __attribute__((weak));
volatile uint32_t native_legacy_swapstat[16];
}
static bool gDsi = true, gCmdMode = true, gStalled;
static IOLock *gFifo = new IOLock;
static uint32_t gGate;
static unsigned gCommands;
static uint32_t rd(uint32_t) {return 5;}
static bool fifoKick(const uint32_t *w, unsigned count, uint32_t, bool lowPower) {
    CHECK(count == 2 && gFifo->by == me);
    if (gTrace) printf("%llu dcs %x %x %d\n", (unsigned long long)gNow, w[0], w[1], lowPower);
    const bool shortOne = (w[0] >> 16 & 0x3f) == 5;
    const uint8_t c = shortOne ? w[0] & 0xff : w[1] & 0xff;
    bool done = true;
    if (c == 0x38 || c == 0x2f || (c == 0xfe && lowPower && hw.refuse)) {++gCommands; done = !(hw.refuse & 1); hw.refuse >>= 1; if (!done) hw.wrong = true;}
    if (c == 0x51) hw.level = (w[1] >> 8 & 0xff) << 8 | (w[1] >> 16 & 0xff);
    else if (done) panel(c, shortOne ? 0 : w[1] >> 8 & 0xff, shortOne ? 1 : 2, lowPower);
    spend(100000);
    return done;
}
static bool sendLevel(uint32_t level, bool last);
#include "backlight.inc"
#undef DC
#define kMaxLevel kPanelMaxLevel              // WujiDisplayStandby.cpp has its own
static void setLevel(uint32_t level) {(void)sendLevel(level, true);}
static bool gBusy;                            // an external display
static bool gHangs;                           // which does not stop
static unsigned gQuiesced, gResumed;
static IOLock gOut;
extern "C" bool wuji_dpout_busy(void) {IOLockLock(&gOut); const bool b = gBusy; IOLockUnlock(&gOut); return b;}
extern "C" int wuji_dpout_quiesce(uint32_t ms) {CHECK(!me->holds); if (gHangs) {spend(ms * 1000000ull); return ETIMEDOUT;} ++gQuiesced; return 0;}
extern "C" void wuji_dpout_resume(void) {++gResumed;}
extern "C" int wuji_clocks_take(uint32_t) {return 0;}
extern "C" void wuji_clocks_give(void) {}
extern "C" bool native_legacy_freeze(void) {return true;}
extern "C" void native_legacy_thaw(void) {}
extern "C" void native_legacy_redraw(void) {}
extern "C" void native_legacy_push(void) {}
extern "C" void wuji_cam_stream_dark(bool) {}
extern "C" void sheng_wifi_wake(void) {}

// ---- the kernel's files ----
static vm_offset_t dpu_va = 1;
static struct {bool ready;} sc;
static uint32_t dpu_te_hz;
static void dpu_next(const char *, uint64_t) {IOSleep(1200);}
#define DPU_NEXT(what, pa) dpu_next(what, pa)
extern "C" {
#include "dpu.inc"
}
#include "WujiDisplayStandby.cpp"

#ifndef OLD
// WujiDpuPresent.cpp's survey thread around WujiDpu.c's real change to one transfer per tear effect.
struct PE_Video {unsigned long v_baseAddr, v_rowBytes, v_width, v_height, v_depth;};
static int PE_current_console(PE_Video *v) {*v = {1, 6400, 1600, 2560, 32}; return 0;}
#define WUJI_F_DISPLAY120 8u
#define WUJI_F_DPU_SCANOUT 0x40000u
static uint32_t wuji_dpu_flags() {return WUJI_F_DISPLAY120;}
static void wuji_dpu_probe(uint64_t) {IOSleep(3000); dpu_autorefresh_120();}
static int wuji_dpu_scanout_init(uint64_t, uint64_t, uint32_t, uint32_t) {return ENXIO;}
static uint32_t wuji_dpu_te_hz() {return dpu_te_hz;}
static void worker(void *, wait_result_t) {}
static void *IOMallocZeroData(size_t n) {return calloc(1, n);}
constexpr unsigned kMaxPages = 1, kSurveyDelayMs = 4000;
static struct {int shown, previous; uint32_t flags, panelW, panelH; IOLock *lock; uint64_t *pages; bool on;} g;
#include "present.inc"
// BootDiagExport.c's reader of what is written.
struct sysctl_req {void *newptr; size_t newlen; std::string out;};
#define SYSCTL_HANDLER_ARGS (void *oidp, void *arg1, int arg2, sysctl_req *req)
#define SYSCTL_OUT(req, p, n) (req->out.assign(p, n), 0)
#define SYSCTL_IN(req, p, n) (memcpy(p, req->newptr, n), 0)
#include "sysctl.inc"
static int sysctlWrite(const char *text, size_t n) {sysctl_req r{(void *)text, n, {}}; return wuji_panel_hz(nullptr, nullptr, 0, &r);}
static std::string sysctlRead() {sysctl_req r{}; CHECK(!wuji_panel_hz(nullptr, nullptr, 0, &r)); return r.out.c_str();}

// ---- the scenarios ----
static bool gAnimate = true;
static bool gQuit, gLevels = true;
static uint32_t gLevel = 0x400;               // asked for last
static Rate rate() {IOLockLock(gState->lock); const Rate r = gState->rate; IOLockUnlock(gState->lock); return r;}
static bool until(std::function<bool()> f, unsigned ms) {for (const uint64_t end = gNow + ms * 1000000ull; gNow < end;) {if (f()) return true; spend(500000);} return f();}
#define WAIT(x, ms) do {if (!until([&] {return (x);}, ms)) {fprintf(stderr, "%s\n", sysctlRead().c_str()); failed(__LINE__, "in " #ms " ms: " #x);}} while (0)
static bool idle() {const Rate r = rate(); return r.step == kRateIdle && r.id == r.doing;}
static bool home() {advance(); return hw.hz == 120 && (hw.sync & 0x7ffffu) == 60;}
static uint32_t transfers(unsigned ms) {advance(); const uint32_t f = hw.frames; spend(ms * 1000000ull); advance(); return hw.frames - f;}
static bool near(uint32_t have, uint32_t want) {return have + want / 25 + 2 >= want && have <= want + want / 25 + 2;}
static void frame() {sheng_display_standby_wait_awake(); place(); wuji_display_frame();}
static void lights() {gAnimate = true; sheng_display_standby_notify(false); frame();}

// macOS: frames with pauses between them, and the backlight now and then.
static void macOS() {
    start([] {while (!gQuit) {if (gAnimate) for (unsigned n = rnd(80); n-- && gAnimate && !gQuit;) {frame(); spend(8333333);} spend((1 + rnd(400)) * 1000000ull);}});
    start([] {while (!gQuit) {spend((1 + rnd(300)) * 1000000ull); if (!gQuit && gLevels) setLevel(gLevel = 1 + rnd(0xfff));}});
}
static void boot(bool survey = true) {
    if (survey) wuji_dpu_start();
    sheng_display_standby_probe();
    macOS();
}
static void booted() {gText = sysctlRead; boot(); WAIT(wuji_dpu_survey == 2, 20000);}
static void settle() {                        // nothing is going on any more: all as it was before
    gAnimate = false;
    WAIT(idle(), 24000);
    if (!rate().good) {                       // ended before anything was sent
        CHECK(hw.rates.empty() && rate().why);
        CHECK(!wuji_panel_rate(120));
        WAIT(idle(), 7000);
    }
    CHECK(rate().set == 120 && rate().good == 120 && home());
    gQuit = true;
    spend(2700000000);                        // a look every 2 s while it stands still, and 250 ms after the last frame
    advance();
    CHECK(home() && hw.sync == 0x18003c && !(hw.ar >> 31) && dpu_kept == 0x80000001 && !gState->shut && !gState->cycle);   // a still picture stops the transfers again
    CHECK(hw.level == gLevel && native_backlight_stats[2] == (int32_t)gLevel);
    frame();
    CHECK(near(transfers(200), 24));
}
static uint32_t pick() {return kTimings[1 + rnd(3)].hz;}
static void held(uint32_t hz) {
    CHECK(!wuji_panel_rate(hz));
    WAIT(rate().step == kRateHeld && rate().good == hz, 9000);
    CHECK(rate().why == kWhyNone && rate().at == hz && near(rate().frames, hz * rate().ms / 1000) && near(rate().te, rate().frames));
}

static void trial() {                         // a rate is there, and leaves by itself after 20 s, asked for again or not
    booted();
    const uint32_t hz = pick();
    held(hz);
    CHECK(hw.hz == hz && near(transfers(2000), 2 * hz));
    while (rate().until > gNow + 1000000000) {CHECK(!wuji_panel_rate(hz)); CHECK(rate().id == 1); spend(rnd(900) * 1000000ull);}
    settle();
    CHECK(rate().why == kWhyNone && hw.awayMs >= 19000 && hw.awayMs <= 20200);
    CHECK(hw.rates == std::to_string(hz) + " 120 ");
}
static void survey() {                        // the boot's change holds although the picture is still; what is asked for early waits for its end
    gAnimate = rnd(2);
    boot();
    CHECK(wuji_dpu_survey == 1);
    spend(rnd(5000) * 1000000ull);
    const bool early = rnd(2);
    const uint32_t hz = pick();
    if (early) CHECK(!wuji_panel_rate(hz));
    WAIT(wuji_dpu_survey == 2, 20000);
    advance();
    CHECK((hw.ar >> 31 ? hw.ar : dpu_kept) == 0x80000001 && gCommands == 0);
    if (early) WAIT(rate().good == hz, 9000); else held(hz);
    settle();
}
static void baseline() {                      // two tear effects a transfer: all of 120 is sent before anything else is
    hw.ar = 0x80000002;
    boot(false);
    wuji_dpu_survey = 2;
    CHECK(!wuji_panel_rate(120));
    WAIT(idle() && rate().good == 120, 9000);
    CHECK(gCommands == 2 && hw.rates.empty() && rate().ms >= 5000 && near(rate().frames, 600));
    settle();
}
static void noBaseline() {                    // a 120 that is not there: no other rate is tried
    booted();
    const uint32_t hz = pick();
    (rnd(2) ? hw.mute : hw.off) = 120;
    CHECK(!wuji_panel_rate(hz));
    WAIT(idle(), 3000);
    CHECK(gCommands == 0 && rate().good == 0 && rate().want == 120 && rate().why == (hw.mute ? kWhyFrames : kWhyNumber));
    hw.mute = hw.off = 0;
    CHECK(!wuji_panel_rate(120));
    WAIT(idle() && rate().good == 120, 9000);
    settle();
}
static void badBaseline() {                   // two tear effects a transfer, and 120 is not there after it was sent either: no other rate, and that is said
    hw.ar = 0x80000002;
    hw.off = 120;
    boot(false);
    wuji_dpu_survey = 2;
    CHECK(!wuji_panel_rate(pick()));
    WAIT(rate().step == kRateFault, 9000);
    CHECK(hw.rates.empty() && rate().good == 0 && rate().why == kWhyNumber && gState->audit.sleeps == 1);
}
static void darkens() {                       // the screen goes off in the middle: back on 120 before it does, measured when it is lit
    booted();
    CHECK(!wuji_panel_rate(pick()));
    if (!rnd(3)) {WAIT(rate().step == kRateBack && rate().t0, 30000); spend(rnd(450) * 1000000ull);}
    else spend(rnd(rnd(2) ? 2000 : 24000) * 1000000ull);
    gAnimate = false;
    spend(20000000);
    const bool early = rate().step == kRateBase && rate().t0 && gNow - rate().t0 < 450000000;
    sheng_display_standby_notify(true);
    const bool brief = !rnd(4);
    if (!brief) {
        WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
        CHECK(home() && !hw.on && rate().set == 120);
        CHECK(wuji_panel_rate(144) == EAGAIN && wuji_panel_rate(120) == EAGAIN);
        spend(rnd(9000) * 1000000ull);
        CHECK(!hw.on && home());
    } else spend(rnd(400) * 1000000ull);
    lights();
    WAIT(gState->state == SHENG_DISP_STATE_AWAKE && hw.lit, 2500);
    settle();
    CHECK((rate().why == kWhyNone || rate().why == kWhyDark) && gState->audit.sleeps <= 1);
    if (early) CHECK(hw.rates.empty());
}
static void levels() {                        // the backlight is set while the panel is being switched, and once more right after
    booted();
    gLevels = false;
    spend(400000000);
    CHECK(!wuji_panel_rate(pick()));
    WAIT(rate().step == kRateBase && rate().t0, 200);
    const unsigned times = 1 + rnd(2);
    while (!gGate) spend(20000);
    setLevel(gLevel = 1 + rnd(0xfff));
    if (times == 2) {while (gGate) {place(); if (gGate) spend(1000);} setLevel(gLevel = 1 + rnd(0xfff));}
    spend(20000000);
    CHECK(hw.level == gLevel && native_backlight_stats[2] == (int32_t)gLevel);
    settle();
}
static void prompt() {                        // asked for while the transfers are being stopped for a still picture: looked at now, not 2 s later
    booted();
    gAnimate = false;
    spend(3000000000);
    frame();
    WAIT(!(hw.sync & 1u << 20), 3000);
    CHECK(!wuji_panel_rate(120));
    WAIT(rate().doing == 1, 200);
    settle();
}
static void races() {                         // frames from three sides, each of which may stand still at any place, while the panel is switched
    booted();
    gSwitch = 300;
    for (unsigned n = 0; n < 3; ++n) start([] {while (!gQuit && gStall < 400) {frame(); spend(rnd(3000000));}});
    CHECK(!wuji_panel_rate(pick()));
    WAIT(rate().step == kRateBase && rate().t0, 200);
    spend(470000000);
    gStall = 6;
    spend(150000000);
    CHECK(!wuji_panel_rate(120));
    spend(150000000);
    gStall = 400;
    settle();
}
static void numbers() {                       // 3 % and one frame, either way
    booted();
    for (unsigned n = 0; n < 4; ++n)          // the counts, from the timings' lines
        CHECK(kTimings[n].count == 19200000 / (kLines[n] * kTimings[n].hz) && rateRow(kTimings[n].hz)->count == kTimings[n].count && rateRow(kTimings[n].hz)->timing == kTimings[n].reg);
    gAnimate = false;
    IOLockLock(gState->lock);
    static const struct {unsigned ms, frames; uint32_t why;} kCases[] = {
             {500, 60, kWhyNone}, {500, 62, kWhyNone}, {500, 58, kWhyNone}, {500, 63, kWhyNumber}, {500, 57, kWhyNumber}, {500, 30, kWhyNumber}, {500, 0, kWhyFrames},
             {5000, 600, kWhyNone}, {5000, 619, kWhyNone}, {5000, 581, kWhyNone}, {5000, 620, kWhyNumber}, {5000, 580, kWhyNumber}, {5500, 660, kWhyNone}};
    for (const auto &[ms, frames, why] : kCases) {
        Rate r = {};
        unsigned left = 0;
        uint32_t got = 99;
        gSwitch = 0;
        r.t0 = gNow - ms * 1000000ull;
        r.f0 = wuji_dpu_transfers() - frames;
        CHECK(!rateMeasure(r, 120, ms > 1000 ? 5000 : 500, &left, &got) && got == why && r.frames == frames && !r.t0);
    }
    Rate r = {};
    r.t0 = gNow - 499999999;
    unsigned left = 0;
    uint32_t got = 99;
    CHECK(rateMeasure(r, 120, 500, &left, &got) && left == 1 && got == 99);
    IOLockUnlock(gState->lock);
}
static void sleeps() {                        // the machine's sleep in the middle, within its time
    booted();
    CHECK(!wuji_panel_rate(pick()));
    spend(rnd(rnd(2) ? 2000 : 24000) * 1000000ull);
    CHECK(wuji_display_sleep(1500) == 0);
    CHECK(home() && !hw.on && !(hw.ar >> 31) && !moving());
    const uint32_t f = hw.frames;
    spend(rnd(9000) * 1000000ull);
    advance();
    CHECK(hw.frames == f && home());
    wuji_display_wake();
    WAIT(hw.lit && wuji_display_shown(), 2500);
    settle();
}
static void relights() {                      // a level asked for in the dark is the panel's after the wake, and still after a change of rate
    booted();
    gLevels = false;
    spend(400000000);
    CHECK(wuji_display_sleep(1500) == 0);
    setLevel(gLevel = 1 + rnd(0xfff));
    wuji_display_wake();
    if (rnd(2)) {spend(rnd(250) * 1000000ull); setLevel(gLevel = 1 + rnd(0xfff));}
    WAIT(hw.lit && wuji_display_shown(), 2500);
    spend(50000000);
    CHECK(hw.level == gLevel);
    WAIT(wuji_panel_rate(pick()) == 0, 1000);
    WAIT(hw.hz != 120, 9000);
    spend(20000000);
    CHECK(hw.level == gLevel);
    settle();
}
static void changes() {                       // another rate is asked for in the middle: 120 in between, measured, and nothing of the first counts
    booted();
    const uint32_t a = pick();
    uint32_t b = pick();
    CHECK(!wuji_panel_rate(a));
    spend(rnd(8000) * 1000000ull);
    const uint64_t from = gNow;
    const bool tried = hw.hz == a;
    CHECK(!wuji_panel_rate(b));
    if (a == b) {settle(); return;}
    WAIT(rate().good == b && rate().step == kRateHeld, 14000);
    CHECK(rate().at == b && near(rate().frames, b * 5) && gNow - from > 5500000000ull);
    CHECK(hw.rates == (tried || hw.rates.size() > 5 ? std::to_string(a) + " 120 " + std::to_string(b) + " " : std::to_string(b) + " "));
    WAIT(rate().step != kRateHeld, 20000);
    settle();
    CHECK(hw.awayMs >= 19000 && hw.awayMs <= 20200);
}
static void stops() {                         // 120 asked for in the middle: at once
    booted();
    CHECK(!wuji_panel_rate(pick()));
    spend(rnd(9000) * 1000000ull);
    CHECK(!wuji_panel_rate(120));
    WAIT(idle() && home() && rate().good == 120, 9000);
    settle();
    CHECK(rate().why == kWhyNone && hw.awayMs < 9000);
}
static void refused() {                       // one of the four commands is not done: as if none had been
    booted();
    const uint32_t hz = pick();
    hw.refuse = 1u << rnd(4);
    CHECK(!wuji_panel_rate(hz));
    WAIT(idle(), 5000);
    CHECK(rate().why == kWhyCommand && home() && rate().good == 120 && rate().want == 120 && gState->audit.sleeps == 0);
    hw.wrong = false;
    settle();
}
static void refusedTwice() {                  // nor is one of those back to 120: once more behind the panel's off and on
    booted();
    hw.refuse = 1u << rnd(4);
    hw.refuse |= 1u << (rnd(4) + (hw.refuse == 8 ? 4 : hw.refuse == 4 ? 3 : hw.refuse));
    CHECK(!wuji_panel_rate(pick()));
    WAIT(idle(), 6000);
    CHECK(rate().why == kWhyCommand && home() && rate().good == 120 && gState->audit.sleeps == 1 && hw.lit && gQuiesced == 1);
    WAIT(gResumed == 1, 2100);
    hw.wrong = false;
    settle();
}
static void neverStill() {                    // a transfer that does not end: nothing is sent, and the picture goes on
    booted();
    CHECK(!wuji_panel_rate(pick()));
    WAIT(rate().step == kRateBase && rate().t0, 100);
    spend(480000000);
    gAnimate = false;
    advance();
    hw.stuck = gNow + 200000000;
    spend(20000000 + rnd(100000000));
    frame();                                  // the last one for a while: it is shown all the same
    WAIT(gNow > hw.stuck && idle(), 3000);
    CHECK(transfers(100) > 4);
    CHECK(rate().why == kWhyMoving || rate().why == kWhyNumber);   // the last: seen by the measurement before it
    CHECK(gCommands == 0 && rate().good == 0 && rate().set == 120 && gState->audit.sleeps == 0);
    spend(200000000);
    settle();
}
static void garbled() {                       // the count reads back as another one
    booted();
    hw.garble = 1 + rnd(2);
    const bool twice = hw.garble == 2;
    CHECK(!wuji_panel_rate(rnd(2) ? 144 : 165));   // those with a count of their own
    WAIT(idle(), 7000);
    CHECK(rate().why == kWhyCount && home() && rate().good == 120 && gState->audit.sleeps == (twice ? 1u : 0u));
    hw.wrong = false;
    settle();
}
static void drifts() {                        // right when written, right by the number, and yet not what was written
    booted();
    hw.drift = true;
    CHECK(!wuji_panel_rate(pick()));
    WAIT(idle(), 7000);
    CHECK(rate().why == kWhyCount && home() && rate().good == 120 && gState->audit.sleeps == 0);
    hw.wrong = false;
    settle();
}
static void wrongNumber() {                   // the panel takes the rate and sends no tear effect, or fewer
    booted();
    const uint32_t hz = pick();
    const bool mute = rnd(2);
    (mute ? hw.mute : hw.off) = hz;
    CHECK(!wuji_panel_rate(hz));
    WAIT(idle(), 5000);
    CHECK(rate().why == (mute ? kWhyFrames : kWhyNumber) && home() && rate().good == 120 && hw.awayMs < 1000);
    settle();
}
static void deafOnce() {                      // 120 does not come back before the panel has been off
    booted();
    held(pick());
    hw.deaf = 1;
    hw.wrong = true;
    WAIT(idle(), 30000);
    CHECK(home() && rate().good == 120 && gState->audit.sleeps == 1 && gState->audit.wakes == 1 && hw.lit);
    CHECK(rate().why == kWhyNumber);
    hw.wrong = false;
    settle();
}
static void deafForGood() {                   // nor then: that is said, and nothing is tried again
    booted();
    const uint32_t hz = pick();
    held(hz);
    hw.deaf = 2;
    hw.wrong = true;
    WAIT(rate().step == kRateFault, 30000);
    CHECK(rate().good == 0 && gState->audit.sleeps == 1 && hw.lit && gState->state == SHENG_DISP_STATE_AWAKE);
    const unsigned n = gCommands;
    CHECK(wuji_panel_rate(120) == EIO && wuji_panel_rate(hz) == EIO);
    CHECK(sysctlRead().find("good=0 step=fault") != std::string::npos);
    gAnimate = true;
    spend(3000000000);
    frame();
    CHECK(transfers(100) > 4);                // the picture goes on all the same
    gAnimate = false;
    sheng_display_standby_notify(true);
    WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
    frame();
    WAIT(hw.lit, 2500);
    CHECK(rate().step == kRateFault && gCommands == n);
}
static void cannotGoOff() {                   // the external display does not stop: no off and on, and it does not try for ever
    booted();
    held(pick());
    hw.deaf = 1;
    hw.wrong = gHangs = true;
    WAIT(rate().step == kRateFault, 45000);
    CHECK(gState->audit.sleeps == 0 && hw.lit && !gState->cycle);
}
static void doors() {                         // who is not let in
    gNoRates = rnd(2);
    if (!gNoRates) gRates = rnd(3) ? 1 : 5;
    CHECK(wuji_panel_rate(120) == ENXIO);
    booted();
    CHECK(wuji_panel_rate(0) == EINVAL && wuji_panel_rate(30) == EINVAL && wuji_panel_rate(90) == EINVAL);
    CHECK(wuji_panel_rate(144) == ENOTSUP && wuji_panel_rate(60) == ENOTSUP);
    if (gNoRates || gRates == 1) CHECK(wuji_panel_rate(165) == ENOTSUP);
    gBusy = true;
    if (!gNoRates && gRates == 5) CHECK(wuji_panel_rate(165) == EBUSY);
    CHECK(rate().id == 0 && gCommands == 0);
    CHECK(!wuji_panel_rate(120));             // measured all the same
    WAIT(idle() && rate().good == 120, 9000);
    CHECK(gCommands == 0 && hw.rates.empty());
    gBusy = false;
    sheng_display_standby_control(1, 1);
    CHECK(wuji_panel_rate(120) == ENXIO);
    sheng_display_standby_control(1, 2);
    sc.ready = true;                          // the pipes read the programs' surfaces themselves
    CHECK(!wuji_panel_rate(120));
    WAIT(idle(), 1000);
    CHECK(rate().why == kWhyState && gCommands == 0);
}
static void plugged() {                       // an external display comes during the first measurement
    booted();
    CHECK(!wuji_panel_rate(pick()));
    spend(rnd(400) * 1000000ull);
    gBusy = true;
    WAIT(idle(), 2000);
    CHECK(rate().why == kWhyBusy && gCommands == 0 && rate().good == 120);
    settle();
}
static void texts() {                         // kern.wuji_panel_hz
    booted();
    CHECK(sysctlWrite("", 0) == EINVAL && sysctlWrite("x", 1) == EINVAL && sysctlWrite("\0", 1) == EINVAL && sysctlWrite("12 ", 3) == EINVAL &&
          sysctlWrite("00165", 5) == EINVAL && sysctlWrite("9999", 4) == EINVAL && sysctlWrite("165x", 4) == EINVAL && sysctlWrite("5:", 2) == EINVAL);
    CHECK(sysctlRead() == "want=120 sent=120 good=0 step=idle try=0 why=none at=0 fps=0.0 frames=0 te=0 ms=0 left=0 id=0/0 rates=15");
    CHECK(sysctlWrite("165\0", 4) == 0);
    WAIT(rate().step == kRateHeld, 9000);
    std::string t = sysctlRead();
    unsigned want, sent, good, tried, at, whole, tenth, frames, te, ms, left, doing, id, rates;
    char step[16], why[16];
    CHECK(sscanf(t.c_str(), "want=%u sent=%u good=%u step=%15s try=%u why=%15s at=%u fps=%u.%u frames=%u te=%u ms=%u left=%u id=%u/%u rates=%u",
                 &want, &sent, &good, step, &tried, why, &at, &whole, &tenth, &frames, &te, &ms, &left, &doing, &id, &rates) == 16);
    CHECK(want == 165 && sent == 165 && good == 165 && tried == 165 && at == 165 && !strcmp(step, "held") && !strcmp(why, "none") && left >= 13 && left <= 14);
    CHECK(near(whole, 165) && near(frames, 825) && near(te, 825) && ms >= 5000 && doing == 1 && id == 1);
    CHECK(sysctlWrite("60", 2) == 0);
    WAIT(rate().good == 60, 9000);
    settle();
}
static void many() {                          // whatever comes, in whatever order, without anything being broken
    booted();
    for (unsigned n = 6 + rnd(10); n--;) {
        const unsigned what = rnd(8);
        if (what < 5) {const int e = wuji_panel_rate(kTimings[rnd(4)].hz); CHECK(!e || e == EAGAIN || e == EBUSY);}
        else if (what == 5) {gAnimate = false; spend(10000000); sheng_display_standby_notify(true); spend(rnd(2500) * 1000000ull); lights();}
        else if (what == 6) {CHECK(!wuji_display_sleep(1500)); spend(rnd(500) * 1000000ull); wuji_display_wake();}
        else {gBusy = true; spend(rnd(900) * 1000000ull); gBusy = false;}
        spend(rnd(rnd(3) ? 700 : 9000) * 1000000ull);
    }
    frame();
    WAIT(idle(), 32000);
    if (rate().good != 120) {CHECK(!wuji_panel_rate(120)); WAIT(idle(), 9000);}
    settle();
    CHECK(gState->audit.dcs_tx_fail == 0 && gState->state == SHENG_DISP_STATE_AWAKE);
}
static const struct {const char *name; void (*run)();} kScenarios[] = {
#define S(f) {#f, f}
    S(trial), S(survey), S(baseline), S(noBaseline), S(badBaseline), S(darkens), S(levels), S(prompt), S(races), S(numbers), S(sleeps), S(relights), S(changes), S(stops), S(refused), S(refusedTwice), S(neverStill), S(garbled), S(drifts),
    S(wrongNumber), S(deafOnce), S(deafForGood), S(cannotGoOff), S(doors), S(plugged), S(texts), S(many),
};
#else
struct {const char *name; void (*run)();} kScenarios[] = {{"", nullptr}};
#endif

// Everything the panel and INTF1 see while no rate is asked for: the same with this change as before it.
static void trace() {
    gTrace = true;
    hw.ar = 0x80000001;
#ifndef OLD
    wuji_dpu_survey = 2;
#endif
    sheng_display_standby_probe();
    auto play = [](unsigned n, unsigned ms) {while (n--) {sheng_display_standby_wait_awake(); spend(2000000); wuji_display_frame(); spend(ms * 1000000ull - 2000000);}};
    for (unsigned round = 0; round < 4; ++round) {
        play(200, 8);
        play(20, 100 + 61 * round);           // the picture stands still between them, or not
        play(5, 700);
        sheng_display_standby_notify(true);
        spend((300 + 400 * round) * 1000000ull);
        sheng_display_standby_notify(false);
        play(30, 16);
        sheng_display_standby_notify(true);
        spend(3000000000);
        play(10, 8);
        printf("sleep %d\n", wuji_display_sleep(1500));
        spend(4000000000);
        wuji_display_wake();
        spend(900000000);
        wuji_idle = round & 1 ? 6 : 2;
        play(10, 30);
        spend(5000000000);
    }
}

int main(int argc, char **argv) {
    if (argc == 2 && !strcmp(argv[1], "trace")) {trace(); return 0;}
    if (argc == 2) {for (auto &s : kScenarios) puts(s.name); return 0;}
    if (argc < 3) return 2;
    for (auto &s : kScenarios) if (!strcmp(s.name, argv[1])) {
        const unsigned from = argc > 3 ? (unsigned)atoi(argv[3]) : 1, n = (unsigned)atoi(argv[2]);
        for (unsigned seed = from; seed < from + n; ++seed) {
            const pid_t child = fork();
            if (!child) {
                alarm(20);
                gSeed = seed * 2654435761u | 1u;
                for (int k = 0; k < 8; ++k) (void)rnd(2);
                gSwitch = (const unsigned[]) {0, 20, 200, 700}[seed % 4];
                gNow += rnd(20000000);
                s.run();
                if (getenv("SHOW")) fputs(gLog.c_str(), stderr);
                _exit(0);
            }
            int status = 0;
            waitpid(child, &status, 0);
            if (status) {fprintf(stderr, "%s, seed %u: %s\n", s.name, seed, WIFSIGNALED(status) ? strsignal(WTERMSIG(status)) : "failed"); return 1;}
        }
        printf("ok  %s: %u seeds\n", s.name, n);
        return 0;
    }
    return 2;
}
