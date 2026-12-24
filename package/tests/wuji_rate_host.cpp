// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the panel's refresh rate (kern.wuji_panel_hz): WujiDisplayStandby.cpp as it is, with the parts of WujiDpu.c, WujiDpuPresent.cpp,
// WujiBacklight.cpp and BootDiagExport.c it works with (cut out by wuji_rate_host.sh) and WujiMdpClock.c, on a made-up panel, tear check and clock. Every register access, lock and wait is a
// place where another thread may go on, drawn from the seed: a run can be repeated. usage: t SCENARIO SEEDS | t trace [wuji-rates] | t list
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
#include <algorithm>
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
static const char *gLogStops;                 // whoever logs this stands still for a while, once
static uint32_t rnd(uint32_t n) {gSeed ^= gSeed << 13; gSeed ^= gSeed >> 17; gSeed ^= gSeed << 5; return gSeed % n;}
[[noreturn]] static void failed(int line, const char *what) {
    fprintf(stderr, "%s", gLog.size() > 2500 ? gLog.c_str() + gLog.size() - 2500 : gLog.c_str());
    fprintf(stderr, "line %d at %llu ms: FAILED %s\n", line, (unsigned long long)(gNow / 1000000), what);
    _exit(1);
}
static std::string (*gText)();
#define CHECK(x) do {if (!(x)) {if (auto text = gText) {gText = nullptr; fprintf(stderr, "line %d: %s\n", __LINE__, #x); fprintf(stderr, "%s\n", text().c_str());} failed(__LINE__, #x);}} while (0)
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
typedef uintptr_t vm_offset_t, vm_size_t;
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
    if (gLogStops && strstr(t, gLogStops)) {gLogStops = nullptr; spend(9000000);}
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
    place();
}
bool IOLockTryLock(IOLock *l) {place(); if (l->by) return false; l->by = me; ++me->holds; return true;}
static IOLock *gPause;                        // whoever lets go of this one stands still for a while, once
void IOLockUnlock(IOLock *l) {
    CHECK(l->by == me);
    l->by = nullptr;
    --me->holds;
    if (gPause == l && me == gThreads[0]) {gPause = nullptr; spend(12000000);}
    place();
}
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
    if (gTrace && rates && !gRates) return false;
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
    uint64_t next = 0, ends = 0, last = 0;    // the next tear effect, the end of the transfer, the last tear effect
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
    bool halves = false;                      // 60 is not taken, and from then on it is one transfer in two tear effects all the same
    bool half = false;
    bool blind = false;                       // the counter of the tear effects counts something else
    unsigned lost = 0;                        // so many starts of the transfers do nothing
    unsigned dimmed = 0, offs = 0, ons = 0;   // so many of the next brightness writes, display off, display on time out
    bool torn = false;                        // a switch was begun and not finished
    unsigned starts = 0;                      // of the transfers
    uint64_t away = 0, awayMs = 0;            // since when it is not on 120
} hw;
static bool (*gUnknown)() = [] {return false;};   // the driver says that it does not know the rate
static uint32_t countOf(uint32_t hz) {for (auto &t : kTimings) if (t.hz == hz) return t.count; return 0;}
static uint64_t period() {return 1000000000ull / hw.hz * (hw.off == hw.hz ? 11 : 10) / 10;}
static void advance() {
    if (!hw.next) hw.next = gNow + period();
    for (; hw.next <= gNow; hw.next += period()) {
        if (!hw.on || hw.mute == hw.hz) continue;
        ++hw.tes;
        hw.last = hw.next;
        if (hw.half && (hw.tes & 1)) continue;
        if (!(hw.ar >> 31) || !(hw.sync & 1u << 20) || hw.ends > hw.next || hw.stuck > hw.next || ++hw.skipped < (hw.ar & 0xffffu)) continue;
        hw.skipped = 0;
        ++hw.frames;
        if ((hw.sync & 0x7ffffu) != countOf(hw.hz) && !hw.wrong) failed(__LINE__, "a transfer at another rate's count");
        if (hw.torn) failed(__LINE__, "a transfer to a panel whose rate is not known");
        if (!hw.lit && hw.hz != 120 && !hw.wrong) failed(__LINE__, "a transfer at another rate before the panel is lit");
        if (hw.drift && hw.hz != 120) {hw.drift = false; hw.wrong = true; hw.sync ^= 1;}
        hw.ends = hw.next + 2560ull * (hw.sync & 0x7ffffu) * 1000000000ull / 19200000ull;
    }
}
static bool moving() {advance(); return gNow < hw.ends || gNow < hw.stuck;}
constexpr uint32_t kIntf1 = 0x1000 + 0x18d000 + 0x1000;
static bool gNoReads;
static bool (*gReplay)(uint32_t off, uint32_t *v);
static uint32_t hwRead(uint32_t off) {
    if (gNoReads) failed(__LINE__, "a look at INTF1");
    place();
    advance();
    uint32_t v = 0;
    if (gReplay && gReplay(off - kIntf1, &v)) return v;
    switch (off - kIntf1) {
    case 0xac: v = hw.frames; break;
    case 0x284: v = 1; break;
    case 0x288: v = hw.sync; break;
    case 0x294: v = 2560; break;
    case 0x298: v = (hw.blind ? hw.frames / 7 : hw.tes) << 16 |
                    (uint32_t)std::min<uint64_t>(0xffff, 2560 + (gNow - hw.last) * 192 / 10000 / (hw.sync & 0x7ffffu)); break;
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
        if (hw.garble && (v ^ hw.sync) & 0x7ffffu) {--hw.garble; v ^= 2;}
        if ((v ^ hw.sync) & 0x7ffffu) CHECK(!runs && !(hw.ar >> 31));   // never under a transfer
        hw.sync = v;
    } else if (off - kIntf1 == 0x2b4) {
        if (v >> 31) ++hw.starts;
        if (v >> 31 && hw.lost && gUnknown()) --hw.lost; else hw.ar = v;   // elsewhere it is as it always was
    }
    else failed(__LINE__, "a register nobody writes");
}
#define dpu_rd hwRead
#define dpu_wr hwWrite

static uint32_t gCtrl = 5;                    // DSI0 is on, in command mode
static void panel(uint8_t c, uint8_t v, unsigned length, bool lowPower) {
    if (c == 0x38 || c == 0x2f) CHECK((gCtrl & 5) == 5 && !moving() && !(hw.ar >> 31) && lowPower);
    char t[16];
    snprintf(t, sizeof t, length == 1 ? "%02x " : "%02x%02x ", c, v);
    hw.seq += t;
    if (hw.seq.size() > 18) hw.seq.erase(0, hw.seq.size() - 18);
    if (c == 0x2f) {
        CHECK(hw.seq.compare(0, 14, "fe00 38 fe00 2") == 0);
        hw.torn = false;
        advance();
        hw.half = hw.halves && v == 6;
        if (!hw.half) for (auto &m : kTimings) if (m.reg == v && !(hw.deaf && m.hz == 120)) {
            advance();
            if (hw.hz == 120 && m.hz != 120) hw.away = gNow;
            if (hw.hz != 120 && m.hz == 120) hw.awayMs = (gNow - hw.away) / 1000000;
            if (m.hz != hw.hz) {hw.rates += std::to_string(m.hz) + " "; hw.next = gNow + 1000000;}
            hw.hz = m.hz;
            hw.level = ~0u;                   // the worst case: a changed rate takes the brightness with it, so it has to be sent once more
        }
    }
    if (c == 0x28) {CHECK((hw.hz == 120 && (hw.sync & 0x7ffffu) == 60) || hw.wrong || gUnknown()); hw.lit = false;}   // the wake knows only 120
    if (c == 0x10) {advance(); hw.on = false; if (hw.deaf == 1) hw.deaf = 0;}
    if (c == 0x11) {advance(); hw.on = true;}
    if (c == 0x29) {advance(); hw.lit = true;}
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
[[maybe_unused]] static bool gWritten = true; // as if 0x400 had been
static unsigned gCommands, gLevelWrites;
static uint32_t rd(uint32_t off) {if (gTrace) printf("%llu dsi %x\n", (unsigned long long)gNow, off); return gCtrl;}
static bool fifoKick(const uint32_t *w, unsigned count, uint32_t, bool lowPower) {
    CHECK(count == 2 && gFifo->by == me);
    if (gTrace) printf("%llu dcs %x %x %d\n", (unsigned long long)gNow, w[0], w[1], lowPower);
    const bool shortOne = (w[0] >> 16 & 0x3f) == 5;
    const uint8_t c = shortOne ? w[0] & 0xff : w[1] & 0xff;
    bool done = true;
    if (c == 0x38 || c == 0x2f || (c == 0xfe && lowPower && hw.refuse)) {++gCommands; done = !(hw.refuse & 1); hw.refuse >>= 1; if (!done && (c != 0xfe || (hw.seq.size() > 2 && !hw.seq.compare(hw.seq.size() - 3, 3, "38 ")))) {advance(); hw.torn = true;}}   // the wake sends fe00, too
    for (auto [what, left] : {std::pair{0x51, &hw.dimmed}, {0x28, &hw.offs}, {0x29, &hw.ons}}) if (c == what && *left) {--*left; spend(50000000); return false;}
    if (c == 0x51) ++gLevelWrites, hw.level = (w[1] >> 8 & 0xff) << 8 | (w[1] >> 16 & 0xff);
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
#ifndef OLD
// ---- DISP_CC's MDP clock, and the voltage under it ----
static bool gStream;                          // the external display's
static struct {
    uint32_t cfg = 0x100105, wanted = 0x100105;   // as it runs, as it was written last
    uint64_t busy = 0;                        // the update ends
    bool updating = false, stuck = false, off = false, forced = false, unlocked = false, deaf = false;   // deaf: the update ends and changes nothing
    unsigned touched = 0, maps = 0, votes = 0, changes = 0;
    int refuse = 0;                           // the next vote's errno
    unsigned slow = 0;                        // ms, each of them
    bool top = false;                         // the voltage was voted up
    bool clean = true;                        // whatever is written, it must not be
} cc;
static uint32_t ccKhz() {return 2022000 / ((cc.cfg & 0x1f) + 1);}
static void ccRuns() {
    if (!cc.updating || cc.stuck || gNow < cc.busy) return;
    cc.updating = false;
    if (cc.deaf) {cc.wanted = cc.cfg; return;}
    cc.cfg = cc.wanted;
    CHECK(cc.top || ccKhz() <= 337000);       // the voltage first
}
static uint32_t ccRead(uint32_t at) {
    place();
    ccRuns();
    CHECK(cc.maps == 1);
    ++cc.touched;
    switch (at) {
    case 0: return cc.unlocked ? 0x60000005 : 0xe0000005;
    case 4: return 1;
    case 0x10: return 52;
    case 0x14: return 0xa800;
    case 0x18: return 9;
    case 0x8164: return (cc.off ? 1u << 31 : 0) | (cc.wanted != cc.cfg ? 1u << 4 : 0) | (cc.forced ? 2 : 0) | (cc.updating ? 1 : 0);
    case 0x8168: return cc.wanted;
    default: failed(__LINE__, "a register of DISP_CC nobody reads");
    }
}
static void ccWrite(uint32_t at, uint32_t v) {
    place();
    ccRuns();
    CHECK(cc.clean && !(hw.ar >> 31) && !moving() && !gStream && !cc.updating);   // neither display takes anything from it now
    ++cc.touched;
    if (at == 0x8168) {CHECK((v & ~7u) == 0x100100 && (v & 7) >= 3 && (v & 7) <= 5); cc.wanted = v;}
    else if (at == 0x8164) {CHECK(v & 1 && !(v >> 31) && (v & 2) == (cc.forced ? 2u : 0u)); cc.updating = true; cc.busy = gNow + 1000 * rnd(400); ++cc.changes;}
    else failed(__LINE__, "a register of DISP_CC nobody writes");
}
vm_offset_t ml_io_map(vm_offset_t pa, vm_size_t n) {CHECK(pa == 0x9ba2000 && n >= 0x816c); ++cc.maps; return 0x1000;}
static void *IOMallocZeroData(size_t n) {return calloc(1, n);}
static void IOFreeData(void *p, size_t) {free(p);}
static void IOLockFree(IOLock *l) {delete l;}
extern "C" bool wuji_dpout_busy(void);
#include "Sm8850Platform/Sm8850Rpmh.h"
extern "C" int wuji_rpmh_vote(enum rpmh_user user, const char *name, uint32_t level) {
    CHECK(user == RpmhDisplay && !strcmp(name, "mmcx.lvl") && (!level || level == UINT32_MAX));
    ccRuns();
    CHECK(level || (!cc.updating && ccKhz() == 337000));   // the voltage last
    spend(cc.slow * 1000000ull + rnd(cc.refuse ? 100000000 : 200000));
    ++cc.votes;
    if (cc.refuse) {const int e = cc.refuse; cc.refuse = 0; return e;}
    cc.top = level != 0;
    return 0;
}
#include "mdp.inc"
#elif OLD == 2
extern "C" {volatile uint32_t wuji_dpu_survey; bool wuji_dpu_survey_end(void) {return true;}}
#endif
#include "WujiDisplayStandby.cpp"

#ifndef OLD
// WujiDpuPresent.cpp's survey thread around WujiDpu.c's real change to one transfer per tear effect.
struct PE_Video {unsigned long v_baseAddr, v_rowBytes, v_width, v_height, v_depth;};
static int PE_current_console(PE_Video *v) {*v = {1, 6400, 1600, 2560, 32}; return 0;}
#define WUJI_F_DISPLAY120 8u
#define WUJI_F_DPU_SCANOUT 0x40000u
static uint32_t wuji_dpu_flags() {return WUJI_F_DISPLAY120;}
static bool gNoIntf1;                         // the survey finds no CTL that drives it
static uint64_t gSurveyHangs;                 // the survey stands still that long, in the middle of its second measurement
static void wuji_dpu_probe(uint64_t) {IOSleep(3000); dpu_intf1 = !gNoIntf1; if (gSurveyHangs) spend(gSurveyHangs); if (dpu_intf1) dpu_autorefresh_120();}
static int wuji_dpu_scanout_init(uint64_t, uint64_t, uint32_t, uint32_t) {return ENXIO;}
static uint32_t wuji_dpu_te_hz() {return dpu_te_hz;}
static void worker(void *, wait_result_t) {}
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
static void surveyed() {boot(false); dpu_intf1 = true; wuji_dpu_survey = 2;}
static void quiet() {gSwitch = 0; gAnimate = gLevels = false; booted();}
static void note(const char *what) {          // NOTE=1: how it stands
    if (!getenv("NOTE")) return;
    advance();
    fprintf(stderr, "%s ms=%llu %s HW(hz=%u on=%u lit=%u level=%x cached=%x ar=%08x kept=%08x sync=%08x) standby(state=%u unlit=%u cycle=%u held=%u still=%u shut=%u) rates=[%s]\n",
            what, (unsigned long long)(gNow / 1000000), sysctlRead().c_str(), hw.hz, hw.on, hw.lit, hw.level, (unsigned)native_backlight_stats[2], hw.ar, dpu_kept, hw.sync,
            gState->state, gState->unlit, gState->cycle, gState->held, gState->still, gState->shut, hw.rates.c_str());
}
static void settle() {                        // nothing is going on any more: all as it was before
    gAnimate = false;
    WAIT(idle(), 24000);
    if (!rate().good) {                       // ended before anything was sent for it
        CHECK(rate().why);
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
    WAIT(rate().set == hz, 3000);
    CHECK(!rate().good);                      // that of 120 is over
    WAIT(rate().step == kRateHeld && rate().good == hz, 9000);
    CHECK(rate().why == kWhyNone && rate().at == hz && near(rate().frames, hz * rate().ms / 1000) && near(rate().te, rate().frames) && rate().panel == hz);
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
static void again() {                         // asked for once more on its way back to 120: that is a new one
    booted();
    const uint32_t hz = pick();
    held(hz);
    WAIT(rate().step == kRateBack, 24000);
    if (rnd(2)) {                             // the screen is to go off, and stays lit after all: nothing is measured between the two
        WAIT(rate().t0, 200);
        gAnimate = false;
        spend(20000000);
        sheng_display_standby_notify(true);
        spend(100000000);
        CHECK(hw.lit && rate().step == kRateBack && !rate().t0);
        lights();
    }
    CHECK(!wuji_panel_rate(hz) && rate().id == 2);
    WAIT(rate().step == kRateHeld && rate().good == hz, 9000);
    settle();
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
    gBusy = rnd(2);                           // an external display is no reason against 120
    surveyed();
    CHECK(!wuji_panel_rate(120));
    WAIT(idle() && rate().good == 120, 9000);
    CHECK(gCommands == 2 && hw.rates.empty() && rate().ms >= 5000 && near(rate().frames, 600) && !rate().panel);   // nothing to compare the tear effects with yet
    settle();
}
static void noBaseline() {                    // a 120 that is not there, or not for long: no other rate is tried
    booted();
    const unsigned what = rnd(3);
    if (what) {CHECK(!wuji_panel_rate(120)); WAIT(rate().step == (what == 1 ? kRateLong : kRateBase) && rate().t0, 2000);}
    if (what == 2) gCtrl = 0;                 // seen before the long one begins
    else (rnd(2) ? hw.mute : hw.off) = 120;
    if (!what) CHECK(!wuji_panel_rate(pick()));
    WAIT(idle(), 6000);
    CHECK(gCommands == 0 && rate().good == 0 && rate().want == 120 && rate().why == (what == 2 ? kWhyState : rate().frames ? kWhyNumber : kWhyFrames));
    hw.mute = hw.off = 0;
    gCtrl = 5;
    CHECK(!wuji_panel_rate(120));
    WAIT(idle() && rate().good == 120, 9000);
    settle();
}
static void badBaseline() {                   // two tear effects a transfer, and 120 is not there after it was sent either: no other rate, and that is said
    hw.ar = 0x80000002;
    hw.off = 120;
    surveyed();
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
    CHECK(!gCommands);                        // that they stood still is nothing to mend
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
static void numbers() {                       // 3 %, either way, and one frame more in the short one
    booted();
    for (unsigned n = 0; n < 4; ++n)          // the counts, from the timings' lines
        CHECK(kTimings[n].count == 19200000 / (kLines[n] * kTimings[n].hz) && rateRow(kTimings[n].hz)->count == kTimings[n].count && rateRow(kTimings[n].hz)->timing == kTimings[n].reg);
    gAnimate = false;
    IOLockLock(gState->lock);
    static const struct {unsigned ms, frames; uint32_t why;} kCases[] = {
             {500, 60, kWhyNone}, {500, 62, kWhyNone}, {500, 58, kWhyNone}, {500, 63, kWhyNumber}, {500, 57, kWhyNumber}, {500, 30, kWhyNumber}, {500, 0, kWhyFrames},
             {5000, 600, kWhyNone}, {5000, 618, kWhyNone}, {5000, 582, kWhyNone}, {5000, 619, kWhyNumber}, {5000, 581, kWhyNumber}, {5500, 660, kWhyNone}};
    for (const auto &[ms, frames, why] : kCases) {
        Rate &r = gState->rate;
        unsigned left = 0;
        uint32_t got = 99;
        gSwitch = 0;
        r.t0 = gNow - ms * 1000000ull;
        r.f0 = wuji_dpu_transfers() - frames;
        CHECK(!rateMeasure(gState, 120, ms < 1000, &left, &got) && got == why && r.frames == frames && !r.t0);
    }
    Rate &r = gState->rate;
    r.t0 = gNow - 499999999;
    unsigned left = 0;
    uint32_t got = 99;
    CHECK(rateMeasure(gState, 120, true, &left, &got) && left == 1 && got == 99);
    IOLockUnlock(gState->lock);
}
// The machine is to sleep. EAGAIN: a trial or the way back is under way, and nothing was touched.
static int sleepOnce() {
    const bool dead = rate().dead, before = idle(), frozen = gState->frozen;   // the last wake may not be over yet
    const int e = wuji_display_sleep(1500);
    if (e == EAGAIN) {
        CHECK((dead || !before) && !gState->held && (frozen || !gState->frozen) && !gState->inSystemSleep);
        return e;
    }
    CHECK(!dead);
    if (!e) CHECK(home() && !hw.on && !(hw.ar >> 31) && !moving() && !hw.torn && idle());
    spend(rnd(500) * 1000000ull);
    wuji_display_wake();
    return e;
}
static void sleeps() {                        // the machine does not sleep in the middle, and does before and after
    booted();
    if (rnd(2)) CHECK(!sleepOnce());
    WAIT(!wuji_panel_rate(pick()), 1000);
    CHECK(sleepOnce() == EAGAIN);             // it has only been asked for
    spend(rnd(rnd(2) ? 2000 : 19000) * 1000000ull);
    CHECK(sleepOnce() == EAGAIN);
    if (rnd(2)) {                             // the platform's own way asks nobody: the panel goes off with 120
        gAnimate = false;
        spend(20000000);
        sheng_display_standby_sleep_quiesce();
        WAIT(!hw.on, 1000);
        CHECK(home());
        sheng_display_standby_wake_async();
        WAIT(gState->state == SHENG_DISP_STATE_AWAKE && hw.lit, 2500);
    }
    settle();
    CHECK(wuji_display_sleep(1500) == 0);
    const uint32_t f = hw.frames;
    spend(rnd(9000) * 1000000ull);
    advance();
    CHECK(hw.frames == f && home() && !hw.on);
    wuji_display_wake();
    WAIT(hw.lit && wuji_display_shown(), 2500);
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
    const bool lost = rnd(2);                 // and the start after it gets lost: the next frame has what to start them with
    hw.lost = lost;
    spend(20000000 + rnd(100000000));
    frame();                                  // the last one for a while: it is shown all the same
    WAIT(gNow > hw.stuck && idle(), 3000);
    if (lost) {hw.lost = 0; frame();}
    CHECK(transfers(100) > 4);
    CHECK(rate().why == kWhyMoving || rate().why == kWhyNumber);   // the last: seen by the measurement before it
    CHECK(gCommands == 0 && rate().good == 0 && rate().set == 120 && gState->audit.sleeps == 0);
    spend(200000000);
    settle();
}
static void garbled() {                       // the count reads back as another one
    booted();
    hw.garble = 1 + rnd(2);
    const bool twice = hw.garble == 2;         // and no transfer runs meanwhile: advance()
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
static void garbledForGood() {                // nor when it goes back to 120, nor behind the panel's off and on: that is said, and the levels go out again
    booted();
    gLevels = false;
    held(rnd(2) ? 144 : 165);
    hw.garble = 2;
    WAIT(rate().step == kRateFault, 24000);
    CHECK(rate().why == kWhyCount && !rate().good && gState->audit.sleeps == 1 && rate().lost == 2 && gState->shut);
    setLevel(gLevel = 1 + rnd(0xfff));
    CHECK(hw.level == gLevel);
    frame();
    CHECK(!transfers(200));
}
static void dsiOff() {                        // DSI0 is not what it was, in the middle of it: nothing is sent, and no transfer goes to a panel half way
    booted();
    const uint32_t hz = pick();
    const bool half = rnd(2);
    if (half) hw.refuse = 2;                  // a switch that was begun
    gLogStops = half ? "): command" : nullptr;
    CHECK(!wuji_panel_rate(hz));
    if (half) {
        WAIT(hw.torn, 1500);
        gCtrl = 0;
        WAIT(!gLogStops, 100);
        gLogStops = "): not-set-up";
    } else {
        WAIT(rate().step == kRateFirst && hw.hz == hz && rate().t0, 1500);
        gCtrl = 4;
    }
    WAIT(gState->audit.sleeps == 1, 3000);
    CHECK(rate().why == (half ? kWhyCommand : kWhyState) && !rate().good && !rate().panel && rate().lost == 1);
    gCtrl = 5;
    WAIT(idle(), 3000);
    CHECK(rate().good == 120 && home() && rate().lost == 1);
    settle();
}
static void lateFrame() {                     // a frame that has looked at the door stands still while the panel is switched
    booted();
    gLevels = false;
    CHECK(!wuji_panel_rate(165));
    WAIT(rate().step == kRateBase && rate().t0, 200);
    gAnimate = false;
    spend(485000000 + rnd(25000000));
    gPause = gState->lock;
    frame();
    WAIT(idle() || rate().step == kRateHeld, 7000);
    settle();
}
static void deafOnce() {                      // 120 does not come back before the panel has been off
    booted();
    held(pick());
    hw.deaf = 1;
    hw.wrong = true;
    WAIT(rate().lost, 30000);
    spend(20000000);
    advance();
    const uint32_t f = hw.frames;
    while (gState->cycle) {wuji_display_frame(); spend(8333333); advance(); CHECK(hw.frames == f || !gState->cycle);}   // nor while it is on its way off
    WAIT(idle(), 3000);
    CHECK(home() && rate().good == 120 && gState->audit.sleeps == 1 && gState->audit.wakes == 1 && hw.lit);
    CHECK(rate().why == kWhyNumber);
    hw.wrong = false;
    settle();
}
static void deafForGood() {                   // nor then: that is said, the picture stands still, and only 120 is tried again, when the panel is lit again
    booted();
    const uint32_t hz = pick();
    held(hz);
    hw.deaf = 2;
    hw.wrong = true;
    WAIT(rate().step == kRateFault, 30000);
    CHECK(rate().good == 0 && gState->audit.sleeps == 1 && hw.lit && gState->state == SHENG_DISP_STATE_AWAKE);
    const unsigned n = gCommands;
    CHECK(wuji_panel_rate(120) == EIO && wuji_panel_rate(hz) == EIO);
    CHECK(sysctlRead().find("good=0 panel=0 step=fault") != std::string::npos);
    gAnimate = true;
    __atomic_store_n(&wuji_idle, rnd(2) ? 6 : 0, __ATOMIC_RELAXED);
    spend(3000000000);
    frame();
    CHECK(!transfers(100) && gCommands == n && wuji_display_sleep(1500) == EAGAIN && !gState->frozen);
    gAnimate = false;
    for (unsigned more = 1; more < 4; ++more) {
        sheng_display_standby_notify(true);
        WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
        if (more == 3) hw.deaf = 0;           // it had only been slow to wake up
        frame();
        WAIT(hw.lit, 2500);
        WAIT(gCommands == n + 2 * more && rate().step == kRateFault && (more == 3 ? rate().good == 120 : gState->shut), 2500);
        CHECK(gState->audit.sleeps == 1 + more && wuji_panel_rate(hz) == EIO);
    }
    hw.wrong = false;
    CHECK(home() && wuji_display_shown() && sysctlRead().find("good=120 panel=120 step=fault") != std::string::npos);
    frame();
    CHECK(near(transfers(100), 12));          // the picture goes again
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
    CHECK(rate().why == kWhyState && gCommands == 0 && !rate().good);
}
static void plugged() {                       // an external display comes during the first measurement
    booted();
    CHECK(!wuji_panel_rate(pick()));
    spend(rnd(400) * 1000000ull);
    gBusy = true;
    WAIT(idle(), 2000);
    CHECK(rate().why == kWhyBusy && gCommands == 0 && rate().set == 120);
    settle();
}
static void texts() {                         // kern.wuji_panel_hz
    booted();
    CHECK(sysctlWrite("", 0) == EINVAL && sysctlWrite("x", 1) == EINVAL && sysctlWrite("\0", 1) == EINVAL && sysctlWrite("12 ", 3) == EINVAL &&
          sysctlWrite("00165", 5) == EINVAL && sysctlWrite("9999", 4) == EINVAL && sysctlWrite("165x", 4) == EINVAL && sysctlWrite("5:", 2) == EINVAL);
    CHECK(sysctlRead() == "want=120 sent=120 good=0 panel=0 step=idle try=0 why=none at=0 fps=0.0 frames=0 te=0 ms=0 left=0 id=0/0 lost=0 rates=15");
    CHECK(sysctlWrite("165\0", 4) == 0);
    WAIT(rate().step == kRateHeld, 9000);
    std::string t = sysctlRead();
    unsigned want, sent, good, seen, lost, tried, at, whole, tenth, frames, te, ms, left, doing, id, rates;
    char step[16], why[16];
    CHECK(sscanf(t.c_str(), "want=%u sent=%u good=%u panel=%u step=%15s try=%u why=%15s at=%u fps=%u.%u frames=%u te=%u ms=%u left=%u id=%u/%u lost=%u rates=%u",
                 &want, &sent, &good, &seen, step, &tried, why, &at, &whole, &tenth, &frames, &te, &ms, &left, &doing, &id, &lost, &rates) == 18);
    CHECK(want == 165 && sent == 165 && good == 165 && seen == 165 && !lost && tried == 165 && at == 165 && !strcmp(step, "held") && !strcmp(why, "none") && left >= 13 && left <= 14);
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
        else if (what == 6) (void)sleepOnce();
        else {gBusy = true; spend(rnd(900) * 1000000ull); gBusy = false;}
        spend(rnd(rnd(3) ? 700 : 9000) * 1000000ull);
    }
    frame();
    WAIT(idle(), 32000);
    if (rate().good != 120) {CHECK(!wuji_panel_rate(120)); WAIT(idle(), 9000);}
    settle();
    CHECK(gState->audit.dcs_tx_fail == 0 && gState->state == SHENG_DISP_STATE_AWAKE);
}

// ---- what may go wrong on the way (the first twenty: work/t288/probes.py, with what is right now) ----
// The transfers are being stopped for the first command. false: this thread was asleep then. true: it goes on without a pause until goOn, and is in time.
static unsigned gSwitched;
static bool stopping() {
    if (!until([] {return hw.hz == 120 && rate().step == kRateFirst && gState->shut && !(hw.sync & 1u << 20);}, 1500)) return false;
    gSwitched = gSwitch;
    gSwitch = 0;
    return true;
}
static void goOn() {gSwitch = gSwitched;}
static void lostResume() {                    // the start of the transfers gets lost, once or more often: 120 all the same, or it stands still and says so
    booted();
    const unsigned n = getenv("NOTE") ? 1 : 1 + rnd(4);
    CHECK(!wuji_panel_rate(165));
    if (!stopping()) return;
    hw.lost = n;
    gAnimate = false;
    goOn();
    const bool frames = !getenv("NOTE") && rnd(2);   // which would start them again, and nobody would know
    WAIT(({if (frames) frame();
           CHECK(gState->lock->by || gState->shut || gState->rate.step == kRateIdle || dpu_kept || hw.ar >> 31);   // no open door with nothing to start behind it
           rate().step == kRateFault || idle();}), 5000);
    note("lostResume");
    CHECK(rate().why == kWhyResume && home() && gState->audit.sleeps == (n > 1) && rate().lost == (n > 2 ? 2 : n - 1));
    CHECK(rate().step == (n > 2 ? kRateFault : kRateIdle) && rate().good == (n > 2 ? 0 : 120));
    if (n < 3) {settle(); return;}
    frame();
    CHECK(!transfers(200) && gState->shut && !(hw.ar >> 31));
    CHECK(wuji_display_sleep(1500) == EAGAIN);
    sheng_display_standby_notify(true);
    WAIT(!hw.on, 2500);
    hw.lost = 0;
    frame();
    WAIT(rate().good == 120 && wuji_display_shown(), 2500);
    frame();
    CHECK(home() && near(transfers(200), 24) && rate().step == kRateFault);
}
static void badWakeCycle() {                  // the panel's own off and on for 120 does not light it: that is no 120
    booted();
    held(165);
    hw.deaf = 1; hw.wrong = true; hw.ons = 3;
    WAIT(idle() || rate().step == kRateFault, 25000);
    note("badWakeCycle");
    CHECK(!hw.lit && rate().step == kRateFault && !rate().good && rate().why == kWhyUnlit && wuji_panel_rate(144) == EIO && gState->shut);
}
static void badWakeDark() {                   // nor does macOS's: all of 120 once more with the next light, measured, whether the panel had taken it or not
    if (!getenv("NOTE") && rnd(2)) {          // and what was asked for before it is not looked at
        gText = sysctlRead;
        const bool asked = rnd(2);
        boot();
        gAnimate = gLevels = false;
        if (asked) CHECK(!wuji_panel_rate(pick()));
        hw.ons = 3;
        sheng_display_standby_notify(true);
        WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
        sheng_display_standby_notify(false);
        WAIT(gState->unlit, 3500);
        setLevel(0x321);                      // goes out, whatever the panel makes of it
        CHECK(hw.level == 0x321);
        WAIT(wuji_dpu_survey == 2 && idle(), 20000);
        spend(1000000000);
        CHECK(idle() && !rate().good && !rate().at && rate().why == (asked ? kWhyDark : kWhyNone) && !gCommands);
        return;
    }
    booted();
    held(pick());
    hw.ons = 3;
    if (!getenv("NOTE") && rnd(2)) {hw.deaf = 1; hw.wrong = true;}
    gAnimate = false;
    spend(20000000);
    sheng_display_standby_notify(true);
    WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
    sheng_display_standby_notify(false);
    WAIT(idle() || rate().step == kRateFault, 3500);
    note("badWakeDark");
    CHECK(!hw.lit && rate().step == kRateFault && !rate().good && rate().why == kWhyUnlit && wuji_panel_rate(144) == EIO);
    sheng_display_standby_notify(true);
    WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
    const unsigned n = gCommands;
    frame();
    WAIT(rate().good == 120, 2500);
    hw.wrong = false;
    frame();
    CHECK(near(transfers(200), 24) && home() && wuji_display_shown() && gCommands == n + 2 && rate().step == kRateFault && !gState->shut);
    CHECK(wuji_panel_rate(144) == EIO && wuji_display_sleep(1500) == EAGAIN);
}
static void badWakeIdle() {                   // the same long after a trial: nothing was measured on a panel that is dark
    booted();
    gAnimate = false;
    held(pick());
    WAIT(idle(), 23000);
    CHECK(rate().good == 120 && rate().panel == 120);
    hw.ons = 3;
    sheng_display_standby_notify(true);
    WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
    sheng_display_standby_notify(false);
    WAIT(gState->unlit && !rate().good && !rate().panel, 3500);
    CHECK(idle() && wuji_panel_rate(144) == EIO);
}
static void badCount() {                      // the count reads back as another one, and whoever sees that stands still for a while: no transfer (advance)
    quiet();
    gLogStops = "): count";
    hw.garble = 1;
    CHECK(!wuji_panel_rate(165));
    WAIT(idle(), 4000);
    note("badCount");
    CHECK(home() && rate().why == kWhyCount && rate().good == 120 && !gLogStops);
}
static void latePlug() {                      // an external display that comes later ends nothing: the trial's own end does
    quiet();
    held(165);
    gBusy = true;
    spend(6000000000);
    note("latePlug+6s");
    CHECK(rate().step == kRateHeld);
    WAIT(idle(), 18000);
    note("latePlugFinal");
    CHECK(!rate().why && hw.awayMs > 19000 && hw.awayMs < 20200 && rate().good == 120);
}
static void earlyOff() {                      // it is to go dark after the transfers were stopped and before the first command: none is sent
    booted();
    CHECK(!wuji_panel_rate(pick()));
    if (!stopping()) return;
    const bool off = getenv("NOTE") || rnd(2);
    const uint32_t had = dpu_kept;
    gAnimate = gLevels = false;
    if (!getenv("NOTE")) hw.lost = rnd(2);    // and the start after that gets lost: what they go on with is not
    const bool lost = hw.lost;
    const unsigned writes = gLevelWrites;
    if (off) sheng_display_standby_notify(true); else gBusy = true;
    goOn();
    WAIT(idle(), 3000);
    CHECK(gLevelWrites == writes || off);     // the panel has its level
    if (off) WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 3000);
    note("earlyOff");
    CHECK(hw.rates.empty() && !gCommands && rate().why == (off ? kWhyDark : kWhyBusy) && rate().set == 120 && !hw.lost);
    if (off) {sheng_display_standby_notify(false); WAIT(hw.lit && wuji_display_shown(), 2500);}
    frame();
    CHECK(near(transfers(200), 24) && hw.ar == 0x80000001);
    if (lost) gBusy = false;
    settle();
}
static void switchPending() {                 // another rate is asked for at that moment: the first one is not switched to
    booted();
    CHECK(!wuji_panel_rate(144));
    if (!stopping()) return;
    CHECK(!wuji_panel_rate(60));
    goOn();
    WAIT(rate().step == kRateHeld, 10000);
    note("switchPending");
    CHECK(hw.rates == "60 ");
    settle();
}
static void levelRace() {                     // whoever writes a level stands still right after: the change of rate sends that one, not the one before
    quiet();
    CHECK(!wuji_panel_rate(165) && stopping());
    if (!getenv("NOTE")) spend(rnd(9000000));
    gPause = gFifo;
    setLevel(gLevel = 0x777);
    spend(10000000);
    note("levelRace");
    CHECK(!gPause && hw.level == 0x777 && native_backlight_stats[2] == 0x777);
    settle();
}
static void lightTimeout() {                  // the level after the switch does not get out: back to 120, with the level
    booted();
    gLevels = false;
    spend(400000000);
    CHECK(!wuji_panel_rate(pick()));
    if (!stopping()) return;
    hw.dimmed = getenv("NOTE") ? 1 : 1 + rnd(2);
    const bool twice = hw.dimmed == 2;
    goOn();
    if (!getenv("NOTE")) gLogStops = "): command";
    WAIT(({CHECK(gFifo->by || gGate || (int32_t)hw.level == native_backlight_stats[2]); idle();}), 8000);   // nothing says it has a level that it has not
    note("lightTimeout");
    CHECK(hw.level == gLevel && native_backlight_stats[2] == (int32_t)gLevel && rate().why == kWhyCommand && gState->audit.sleeps == twice);
    settle();
}
static void lateLevel() {                     // a level asked for while the panel sleeps or wakes, and the write of it times out: once more, not forgotten
    booted();
    gLevels = gAnimate = false;
    spend(400000000);
    sheng_display_standby_notify(true);
    WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
    sheng_display_standby_notify(false);
    WAIT(hw.on, 500);                         // the level it is lit with has been written
    setLevel(gLevel = 1 + rnd(0xfff));
    hw.dimmed = 1;
    WAIT(gState->state == SHENG_DISP_STATE_AWAKE, 2500);
    CHECK(hw.level == gLevel && native_backlight_stats[2] == (int32_t)gLevel && !gState->unlit && gState->audit.wake_retries == 1);
    hw.dimmed = 1;                            // and with the panel lit: the next change of rate has it
    setLevel(gLevel = 1 + rnd(0xfff));
    CHECK(hw.level != gLevel);
    CHECK(!wuji_panel_rate(pick()));
    WAIT(hw.hz != 120, 3000);
    spend(20000000);
    CHECK(hw.level == gLevel);
    settle();
}
static void zeroCached() {                    // no level was ever written, or 0 was: the one is not the other
    quiet();
    const bool zero = !getenv("NOTE") && rnd(2);
    if (zero) setLevel(gLevel = 0);
    else {native_backlight_stats[2] = 0; gWritten = false; hw.level = gLevel = kDefaultLevel;}
    held(144);
    note("zeroCached");
    CHECK(rate().good == 144 && hw.level == gLevel);
    settle();
}
static void surveySleep() {                   // the machine does not sleep under the boot's survey, and nothing of it was touched
    gText = sysctlRead;
    boot();
    spend((getenv("NOTE") ? 8000 : rnd(9000)) * 1000000ull);
    CHECK(wuji_dpu_survey);
    int err;
    while ((err = wuji_display_sleep(1500)) == EAGAIN) {
        note("surveySleep");
        CHECK(!gState->held && !gState->frozen && !gState->inSystemSleep && wuji_dpu_survey != 2);
        spend(rnd(300) * 1000000ull);
    }
    CHECK(!err && wuji_dpu_survey == 2);
    advance();
    const unsigned n = hw.starts;
    spend(9000000000);
    note("surveySleep+9s");
    CHECK(hw.starts == n && !(hw.ar >> 31) && dpu_kept == 0x80000001);
    wuji_display_wake();
    WAIT(hw.lit && wuji_display_shown(), 2500);
    CHECK(!wuji_panel_rate(pick()));
    settle();
}
static void surveyTimeout() {                 // a survey that does not end: what waits is told, a still picture stops again, and it writes nothing when it goes on
    gText = sysctlRead;
    gAnimate = gLevels = false;
    gSurveyHangs = 180000000000;
    boot();
    CHECK(!wuji_panel_rate(165));
    WAIT(rate().id == rate().doing, 32000);
    CHECK(gNow > 29000000000 && idle() && rate().why == kWhySurvey && rate().want == 120 && wuji_dpu_survey == 3 && !gCommands);
    CHECK(wuji_panel_rate(165) == ENXIO && wuji_panel_rate(120) == ENXIO && wuji_display_sleep(1500) == EAGAIN);
    spend(3000000000);
    note("surveyTimeout");
    CHECK(!(hw.ar >> 31) && dpu_kept == 0x80000002);
    advance();
    const unsigned n = hw.starts;
    const bool frames = !getenv("NOTE") && rnd(2);
    if (frames) start([] {while (!gQuit) {frame(); spend(50000000);}});
    WAIT(!wuji_dpu_survey, 160000);
    CHECK((hw.ar | dpu_kept) == 0x80000002 && wuji_panel_rate(165) == ENXIO);
    if (!frames) CHECK(hw.starts == n && !(hw.ar >> 31));
    gQuit = true;
    frame();
    CHECK(near(transfers(200), 12));
    CHECK(!wuji_display_sleep(1500));
}
static void surveyWrites() {                  // its time runs out while it writes: it finishes that first
    gText = sysctlRead;
    gAnimate = gLevels = false;
    boot();
    WAIT(wuji_dpu_survey == 4, 20000);
    surveyUntil = gNow;
    hw.mute = 120;                            // no transfer: it would put the old one back
    WAIT(wuji_dpu_survey == 3, 2000);
    WAIT(!wuji_dpu_survey, 5000);
    CHECK((hw.sync & 0x1fffff) == 0x18003c && (hw.ar | dpu_kept) == 0x80000001);
}
static void surveyLate() {                    // it ends when its time has just run out, and nobody has looked since: it did not end in time
    gSwitch = 0;
    gAnimate = gLevels = false;
    gText = sysctlRead;
    gSurveyHangs = 20500000000 + rnd(1000000000);
    boot();
    spend(rnd(250) * 1000000ull);
    const bool asked = rnd(4);                // which moves the looks of the standby's thread away from the end of the time
    if (asked) CHECK(!wuji_panel_rate(165));
    while (wuji_dpu_survey == 1 || wuji_dpu_survey == 4) spend(500000);
    CHECK(wuji_dpu_survey != 2 || gNow < surveyUntil + 500000);
    if (wuji_dpu_survey == 2) return;
    WAIT(!wuji_dpu_survey, 2500);
    CHECK(wuji_panel_rate(165) == ENXIO);
    WAIT(idle(), 300);
    CHECK(!gCommands && rate().why == (asked ? kWhySurvey : kWhyNone));
}
static void noIntf1() {                       // the survey has not seen INTF1 in use: not one look at it, for a still picture neither
    gText = sysctlRead;
    gNoIntf1 = gNoReads = true;
    gLevels = false;
    gAnimate = rnd(2);
    boot();
    WAIT(wuji_dpu_survey == 2, 20000);
    spend(4000000000);
    CHECK(wuji_display_sleep(1500) == ETIMEDOUT);   // nothing can say that the transfers are over
    wuji_display_wake();
    WAIT(hw.lit && wuji_display_shown(), 2500);
    CHECK(!wuji_dpu_transfers() && !wuji_panel_rate(rnd(2) ? 120 : 165));
    WAIT(idle(), 1000);
    CHECK(rate().why == kWhyState && !gCommands && !rate().good);
    gQuit = true;
}
static void manual120() {
    quiet();
    held(165);
    note("manualHeld");
    CHECK(!wuji_panel_rate(120));
    WAIT(idle(), 9000);
    note("manualFinal");
    CHECK(hw.awayMs < 8000 && rate().doing == 2);
}
static void failBack() {                      // the second request does not wipe out what became of the first one's end
    quiet();
    held(165);
    note("failedBackHeld");
    hw.deaf = 1; hw.wrong = true;
    CHECK(!wuji_panel_rate(120));
    WAIT(idle(), 11000);
    note("failedBackFinal");
    CHECK(gState->audit.sleeps == 1 && rate().why == kWhyNone && rate().lost == 1);
}
static void absentFlag() {                    // without wuji-rates 120 is measured as it is, right or not
    gNoRates = rnd(2);
    gRates = 1;
    hw.ar = 0x80000002;
    gText = sysctlRead;
    surveyed();
    CHECK(!wuji_panel_rate(120));
    WAIT(idle(), 8000);
    note("absentFlag");
    WAIT((hw.ar | dpu_kept) == 0x80000002, 100);   // neither for a moment, while they are being stopped
    CHECK(!gCommands && rate().why == kWhyNumber && !rate().good && !gState->audit.sleeps);
}
static void passiveLost() {                   // nor does it get another configuration when a start gets lost
    gNoRates = true;
    hw.ar = 0x80000002;
    gText = sysctlRead;
    gAnimate = gLevels = false;
    surveyed();
    spend(3000000000);
    CHECK(!(hw.ar >> 31) && dpu_kept == 0x80000002);
    gUnknown = [] {return true;};
    hw.lost = 1;
    CHECK(!wuji_panel_rate(120));
    WAIT(idle(), 8000);
    CHECK(rate().why == kWhyResume && !hw.lost && !hw.ar && dpu_kept == 0x80000002 && !gCommands);
    frame();
    CHECK(hw.ar == 0x80000002 && near(transfers(200), 12));
}
static void lifetime() {                      // nothing at all comes from the panel any more, and it stays dark
    quiet();
    held(165);
    hw.deaf = 1; hw.wrong = true; hw.ons = 3; hw.mute = 120;
    WAIT(rate().step == kRateFault, 25000);
    note("failDark");
    CHECK(!hw.lit && rate().why == kWhyUnlit && !rate().good);
}
static void half() {                          // 60 is not taken, and the transfers are 60 all the same: the tear effects tell
    booted();
    hw.halves = true;
    CHECK(!wuji_panel_rate(60));
    WAIT(rate().step >= kRateHeld || idle(), 7000);
    CHECK(rate().step == kRateBack && hw.hz == 120);
    note("half");
    WAIT(idle(), 3000);
    note("halfFinal");
    CHECK(rate().why == kWhyTear && home() && !gState->audit.sleeps && !rate().lost);
    settle();
}
static void blind() {                         // that counter counts something else: the transfers count, what is not known is said, and nothing goes dark for it
    booted();
    hw.blind = true;
    const uint32_t hz = pick();
    CHECK(!wuji_panel_rate(hz));
    WAIT(rate().step == kRateHeld, 7000);
    note("blind");
    CHECK(rate().good == hz && !rate().panel && rate().why == kWhyNone);
    settle();
    CHECK(!rate().panel && !gState->audit.sleeps && !rate().lost);
}
static void lostAsleep() {                    // the screen goes off and 120 does not get out: macOS has it dark, and 120 comes with the next light
    booted();
    held(pick());
    hw.garble = rnd(2);
    if (!hw.garble) hw.refuse = 1u << rnd(4);
    gAnimate = false;
    spend(20000000);
    sheng_display_standby_notify(true);
    WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
    const bool lost = gState->shut;           // 60 has the count of 120: nothing to garble
    spend(rnd(9000) * 1000000ull);
    CHECK(!hw.on && lost == (rate().lost == 1));
    lights();
    WAIT(idle() && hw.lit, 3500);
    CHECK(home() && rate().good == 120 && rate().why == kWhyDark && gState->audit.sleeps == 1);
    hw.garble = 0;
    settle();
}
static void toler() {                         // 5 s: 3 % and no more
    quiet();
    Rate &r = gState->rate;
    unsigned left = 0;
    uint32_t why = 99;
    hw.ar = 0x80000001;
    IOLockLock(gState->lock);
    r.t0 = gNow - 5000000000; r.f0 = wuji_dpu_transfers() - 310;
    CHECK(!rateMeasure(gState, 60, false, &left, &why) && why == kWhyNumber && r.frames == 310);
    IOLockUnlock(gState->lock);
    note("toler");
}
// The rate that System Settings has chosen (wuji-rates with 32 in it).
static bool gInside;                            // the display's gate: macOS's change of mode, and every frame
static void inGate(std::function<void()> f) {while (gInside) spend(20000); gInside = true; f(); gInside = false;}
static void choose(uint32_t hz) {inGate([=] {native_legacy_panel_run(hz);});}
static void offered() {gRates = 47; booted();}
static void stays(uint32_t hz, unsigned ms) { // there, measured, with nothing going on, and for as long as it is wanted
    WAIT(idle() && rate().set == hz && (rate().good == hz || hz == 120), ms);   // nobody measures a 120 that was there all along
    CHECK(hw.hz == hz && rate().want == hz && rate().why == kWhyNone && !gState->shut);
    frame();
    const uint32_t f = transfers(200);
    CHECK(near(f, hz / 5));
}
static void done() {
    choose(120);
    WAIT(idle() && rate().set == 120, 9000);
    if (!rate().good) {CHECK(!wuji_panel_rate(120)); WAIT(idle(), 7000);}
    settle();
}
static void chosen() {                        // one after the other: there within 1.5 s, for good, and a still picture stops the transfers as ever
    offered();
    std::string all;
    uint32_t was = 120;
    for (unsigned n = 2 + rnd(5); n--;) {
        const uint32_t hz = kTimings[rnd(4)].hz;
        choose(hz);
        stays(hz, 1800);
        if (hz != was) all += (was != 120 && hz != 120 ? "120 " : "") + std::to_string(hz) + " ";   // by way of 120, as a trial
        was = hz;
        if (rnd(2)) spend(rnd(25000) * 1000000ull);
        CHECK(hw.hz == hz && hw.rates == all && rate().set == hz && idle());
    }
    gAnimate = false;
    spend(2700000000);
    advance();
    CHECK(!(hw.ar >> 31) && dpu_kept == 0x80000001 && hw.hz == was);
    done();
    CHECK(!gState->audit.sleeps && !rate().lost);
}
static void chosenEarly() {                   // macOS sets its mode as it comes up: before the survey begins (1.2 s, on the tablet), under it, or with the panel dark. A second one replaces the first
    gRates = 47;
    gText = sysctlRead;
    gAnimate = rnd(2);
    native_legacy_panel_run(144);             // nobody there yet
    const bool before = rnd(2);
    boot(!before);
    spend(rnd(7000) * 1000000ull);
    const bool dark = rnd(2);
    if (dark) {gAnimate = false; spend(20000000); sheng_display_standby_notify(true); WAIT(!hw.on, 2500);}
    choose(pick());
    const uint32_t hz = kTimings[rnd(4)].hz;
    choose(hz);
    choose(hz);
    if (before) {
        spend((200 + rnd(5000)) * 1000000ull);
        CHECK(idle() && home() && !gCommands && rate().keep == hz && !rate().why);   // it waits, and is in nobody's way
        wuji_dpu_start();
    }
    if (dark) {WAIT(wuji_dpu_survey == 2, 20000); spend(rnd(3000) * 1000000ull); CHECK(home() && !gCommands); lights();}
    WAIT(wuji_dpu_survey == 2, 20000);
    if (hz == 120) spend(2000000000); else stays(hz, 2500);
    CHECK(hw.rates == (hz == 120 ? "" : std::to_string(hz) + " "));
    done();
}
static void chosenUnsurveyed() {              // no survey, or one that takes too long: then it is over, and that is said
    gRates = 47;
    gText = sysctlRead;
    gAnimate = gLevels = false;
    const bool none = rnd(2);
    if (!none) gSurveyHangs = 180000000000;
    boot(!none);
    spend(rnd(3000) * 1000000ull);
    const uint32_t hz = pick();
    choose(hz);
    if (none) {
        spend(290000000000);
        CHECK(idle() && rate().keep == hz && !rate().why && sleepOnce() == ETIMEDOUT);   // as ever: INTF1 is not known
        WAIT(hw.lit && wuji_display_shown(), 2500);
    }
    WAIT(rate().why == kWhySurvey, 32000);
    CHECK(idle() && rate().keep == 120 && rate().want == 120 && home() && !gCommands && gNow > (none ? 300000000000 : 29000000000));
    WAIT(!wuji_dpu_survey, 160000);
    choose(hz);
    if (gNow > 300000000000) WAIT(idle() && rate().keep == 120 && rate().why == kWhySurvey, 200);
    else spend(200000000);
    CHECK(sleepOnce() == (none ? ETIMEDOUT : 0) && !gCommands);
}
static void chosenBriefly() {                 // and 120 again soon after: the machine may sleep a moment later, whether the other one was there by then or not
    offered();
    const uint32_t hz = pick();
    choose(hz);
    CHECK(sysctlRead().find("want=" + std::to_string(hz) + " ") == 0);
    if (rnd(3)) spend(rnd(1400) * 1000000ull); else WAIT(rate().step == kRateFirst, 1500);   // just before its first command, as a rule
    choose(120);
    spend(750000000);
    CHECK(idle() && home() && !rate().why && (hw.rates.empty() || hw.rates == std::to_string(hz) + " 120 "));
    CHECK(!sleepOnce());
    WAIT(hw.lit && wuji_display_shown(), 2500);
    done();
}
static void chosenBack() {                    // the way back to 120 fails as the screen goes off: the panel goes off, on and off for that one wish, and the machine may sleep
    offered();
    const uint32_t hz = pick();
    choose(hz);
    stays(hz, 1800);
    gAnimate = false;
    spend(20000000);
    hw.refuse = 1u << rnd(4);
    if (rnd(2)) {
        sheng_display_standby_notify(true);
        WAIT(rate().lost, 1000);
        if (rnd(2)) {spend(rnd(900) * 1000000ull); CHECK(sleepOnce() == EAGAIN);}
        else if (rnd(2)) {                    // or it is dark in the middle all the same: from the beginning, then
            WAIT(rate().step == kRateBack && rate().t0, 1500);
            sheng_display_standby_sleep_quiesce();
            sheng_display_standby_wake_async();
        }
        if (rnd(3)) {
            WAIT(gState->state == SHENG_DISP_STATE_ASLEEP && idle(), 3000);
            const uint32_t n = gState->audit.sleeps;
            CHECK(n == 2 || n == 3);
            spend(rnd(9000) * 1000000ull);
            CHECK(!hw.on && idle() && gState->audit.sleeps == n && !sleepOnce());
        }
        lights();
    } else {                                  // or the whole machine's sleep: not over a panel at another rate. What has been stopped by then goes on with the wake
        CHECK(wuji_display_sleep(1500) == EIO && gState->frozen);
        spend(rnd(500) * 1000000ull);
        wuji_display_wake();
    }
    WAIT(hw.lit && wuji_display_shown() && idle(), 3500);
    CHECK(home() && rate().lost == 1 && rate().good == 120 && !sleepOnce());
    WAIT(hw.lit && wuji_display_shown(), 2500);
    lights();
    spend(3000000000);
    CHECK(home() && idle() && rate().keep == 120 && rate().lost == 1);   // not again by itself
    choose(hz);
    stays(hz, 1800);
    done();
}
static void chosenDark() {                    // it leaves with 120, the machine may sleep at once, and the chosen one is back after the light
    offered();
    const uint32_t hz = pick();
    choose(hz);
    if (rnd(3)) stays(hz, 1800); else spend(rnd(1500) * 1000000ull);
    for (unsigned n = 1 + rnd(3); n--;) {
        gAnimate = false;
        spend(20000000);
        sheng_display_standby_notify(true);
        if (rnd(5)) {
            WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
            CHECK(home() && rate().set == 120 && idle());
            if (rnd(2)) {
                CHECK(!wuji_display_sleep(1500));
                spend(rnd(3000) * 1000000ull);
                CHECK(home() && !hw.on && !moving() && !(hw.ar >> 31));
                wuji_display_wake();
                WAIT(hw.lit && wuji_display_shown(), 2500);
            }
        } else spend(rnd(499) * 1000000ull);  // and it stays lit after all
        lights();
        WAIT(gState->state == SHENG_DISP_STATE_AWAKE, 2500);
        stays(hz, 2500);
    }
    done();
    CHECK(!rate().lost);
}
static void chosenSleep() {                   // the machine sleeps from under it, screen on, and is back with it
    offered();
    const uint32_t hz = pick();
    choose(hz);
    stays(hz, 1800);
    for (unsigned n = 2; n--;) {
        CHECK(!sleepOnce());
        WAIT(hw.lit && wuji_display_shown(), 2500);
        lights();
        stays(hz, 2500);
    }
    done();
    CHECK(gState->audit.sleeps == 2 && !rate().lost);
}
static void chosenFails() {                   // back to 120, and not again by itself: not after a while, not with the next light. Chosen again, it is tried again
    offered();
    const uint32_t hz = pick();
    const unsigned what = rnd(4);
    if (what == 0) hw.mute = hz; else if (what == 1) hw.off = hz; else if (what == 2) hw.refuse = 1u << rnd(4);
    else {gLevels = false; spend(400000000); hw.dimmed = 0;}
    choose(hz);
    if (what == 3) {if (!stopping()) return; hw.lost = 1; goOn();}
    WAIT(idle() && rate().doing == 1, 5000);
    CHECK(home() && rate().good == 120 && rate().want == 120 && rate().why == (what == 0 ? kWhyFrames : what == 1 ? kWhyNumber : what == 2 ? kWhyCommand : kWhyResume));
    const unsigned n = gCommands;
    spend(9000000000);
    gAnimate = false;
    spend(20000000);
    sheng_display_standby_notify(true);
    WAIT(!hw.on, 2500);
    lights();
    spend(9000000000);
    CHECK(gCommands == n && home() && idle());
    hw.mute = hw.off = 0;
    hw.wrong = false;
    choose(120);
    choose(hz);
    stays(hz, 1800);
    done();
}
static void chosenTrial() {                   // a trial over it: 120 first, then that one for 20 s, then the chosen one again. 120 asked for ends the choice
    offered();
    const uint32_t hz = pick();
    uint32_t other;
    do other = pick(); while (other == hz);
    choose(hz);
    const bool there = rnd(3);
    if (there) stays(hz, 1800); else if (rnd(2)) spend(rnd(1400) * 1000000ull); else WAIT(rate().step == kRateFirst && gState->shut, 1500);   // on its way
    if (rnd(3)) held(other);
    else {                                    // or it fails at once: that says nothing about the chosen one
        hw.mute = other;
        CHECK(!wuji_panel_rate(other));
        WAIT(rate().hz == other && rate().why == kWhyFrames, 3000);
        hw.mute = 0;
    }
    if (rnd(2)) choose(hz); else gBusy = rnd(2);
    stays(hz, 24000);
    const std::string mine = std::to_string(hz) + " ", tried = std::to_string(other) + " 120 " + mine;
    CHECK(hw.rates == mine + "120 " + tried || (!there && hw.rates == tried));
    gBusy = false;
    if (rnd(2)) CHECK(!wuji_panel_rate(other));
    spend(rnd(3000) * 1000000ull);
    CHECK(!wuji_panel_rate(120));
    WAIT(idle() && rate().good == 120 && home(), 9000);
    spend(5000000000);
    CHECK(home() && idle());
    settle();
}
static void chosenRaces() {                   // frames from three sides, in the gate as they are, while macOS changes the mode there: nobody waits for ever
    offered();
    gSwitch = 300;
    for (unsigned n = 0; n < 3; ++n) start([] {while (!gQuit && gStall < 400) {inGate(frame); spend(rnd(3000000));}});
    uint32_t hz = 120;
    gStall = 6;
    for (unsigned n = 3 + rnd(5); n--;) {
        const uint64_t from = gNow;
        choose(hz = kTimings[rnd(4)].hz);
        CHECK(gNow - from < 100000000);       // the call does not wait for the panel
        spend(rnd(900) * 1000000ull);
    }
    gStall = 400;
    stays(hz, 2500);
    done();
}
static void chosenPlugged() {                 // an external display is no reason against it: macOS paces its frames at the chosen rate already
    offered();
    gBusy = true;
    const uint32_t hz = pick();
    choose(hz);
    stays(hz, 1800);
    CHECK(wuji_panel_rate(hz) == EBUSY);
    gBusy = false;
    done();
}
static void chosenDeaf() {                    // 120 was not taken as the screen went off: seen with the next light, the panel goes off and on once, and 120 it stays
    offered();
    choose(144);
    stays(144, 1800);
    gAnimate = false;
    spend(20000000);
    hw.deaf = 2;
    hw.wrong = true;
    sheng_display_standby_notify(true);
    WAIT(!hw.on, 2500);
    hw.deaf = 1;
    hw.on = true; hw.hz = 144; hw.on = false; // it comes back with what it had
    lights();
    WAIT(rate().lost == 1, 2500);
    WAIT(rate().good == 120 && idle(), 5000);
    hw.wrong = false;
    spend(5000000000);
    CHECK(gState->audit.sleeps == 2 && hw.lit && home() && rate().why == kWhyNumber);
    settle();
}
static void chosenDead() {                    // and not then either: a wish for the dark before it was measured, twice, waits for the end of that, and nothing is chosen any more
    offered();
    choose(144);
    stays(144, 1800);
    hw.deaf = 2;
    hw.wrong = true;
    choose(120);
    WAIT(rate().cycled && !gState->cycle && !gState->shut, 5000);
    for (unsigned n = 0; n < 2; ++n) {
        gAnimate = false;
        spend(rnd(300) * 1000000ull);
        sheng_display_standby_notify(true);
        WAIT(!hw.on, 2500);
        CHECK(rate().step == kRateFault && rate().dead && !rate().good && rate().lost == 2 + n && wuji_display_sleep(1500) == EAGAIN);
        lights();
        WAIT(hw.lit && rate().step == kRateBack && !gState->shut, 2500);   // with each light once more
    }
    WAIT(rate().step == kRateFault, 1000);
    const unsigned c = gCommands;
    choose(165);
    spend(3000000000);
    CHECK(gCommands == c && rate().step == kRateFault && wuji_panel_rate(120) == EIO);
}
static void offers() {                        // what System Settings lists: nothing without 32, whatever else is allowed
    booted();
    for (gRates = 0; gRates < 64; ++gRates) for (unsigned k = 0; k < 9; ++k)
        CHECK(native_legacy_panel_rate(k) == (k < 4 && gRates & 32 && gRates >> k & 1 ? kTimings[k].hz : 0));
    gNoRates = true;
    for (unsigned k = 0; k < 9; ++k) CHECK(!native_legacy_panel_rate(k));
    choose(90);
    choose(0);
    CHECK(!rate().id && rate().keep == 120);
}
static void chosenMany() {                    // everything at once
    offered();
    uint32_t hz = 120;
    for (unsigned n = 6 + rnd(10); n--;) {
        const unsigned what = rnd(8);
        if (what < 4) choose(hz = kTimings[rnd(4)].hz);
        else if (what == 4) {const int e = wuji_panel_rate(pick()); CHECK(!e || e == EAGAIN || e == EBUSY);}
        else if (what == 5) {gAnimate = false; spend(10000000); sheng_display_standby_notify(true); spend(rnd(2500) * 1000000ull); lights();}
        else if (what == 6) (void)sleepOnce();
        else {gBusy = true; spend(rnd(900) * 1000000ull); gBusy = false;}
        spend(rnd(rnd(3) ? 700 : 9000) * 1000000ull);
    }
    lights();
    WAIT(({if (rate().step == kRateHeld) lights(); idle() && rate().set == hz && rate().good == (hz == 120 ? rate().good : hz);}), 32000);
    done();
    CHECK(gState->audit.dcs_tx_fail == 0 && gState->state == SHENG_DISP_STATE_AWAKE && !rate().lost);
}
static void offFailures() {                   // the panel does not go off, three times: the standby gives up, and so does this
    quiet();
    held(165);
    hw.offs = 3;
    sheng_display_standby_notify(true);
    WAIT(gState->state == SHENG_DISP_STATE_FAULTED, 4500);
    sheng_display_standby_notify(false);
    WAIT(rate().step == kRateFault, 1000);
    note("offFailures");
    CHECK(rate().why == kWhyUnlit && !rate().good && wuji_panel_rate(120) == EIO && home() && hw.lit);
    frame();
    CHECK(near(transfers(200), 24));
}
// wuji_dpu_pace: work/t344/ours-1160.txt, 144 Hz over the boot loader's link: 8 tear effects are 7 periods, a transfer is longer than one, so every other is lost.
extern "C" void wuji_dpu_pace(uint32_t p[5]);
static void paceReplay() {
    static uint64_t t0, gapAt[3];
    static bool gaps, close;
    static const uint32_t kT[] = {5134, 12072, 18965, 25911, 32829, 39759, 46705, 53622}, kS[] = {5134, 19010, 32829, 46705}, kE[] = {12207, 26091, 39937, 53800};
    gaps = gSwitch, close = rnd(2);           // close: 165 Hz, and a transfer begins 20 us after the one before
    gSwitch = 0;
    dpu_va = 1;
    dpu_intf1 = true;
    t0 = gNow;
    for (auto &g : gapAt) g = gaps ? t0 + rnd(60000000) : ~0ull;   // nobody looks for a while: before one of the two counters, or before the clock
    gReplay = [](uint32_t off, uint32_t *v) {
        const bool after = off == 0x2b0 && rnd(2);
        const auto wait = [] {for (auto &g : gapAt) if (gNow >= g) {g = ~0ull; spend(400000 + rnd(4400000));}};
        if (!after && off != 0xac) wait();
        const uint32_t us = (uint32_t)((gNow - t0) / 1000);
        uint32_t t = 0, n = 0, line = 2560;
        if (close) {
            t = us / 6060 * 6060;
            n = us / 6060 + 1;
            if (us - t < 6040) line = 1 + (us - t) * 2558 / 6040;
        } else {
            for (const uint32_t x : kT) if (x <= us) t = x;
            for (unsigned k = 0; k < 4; ++k) if (kS[k] <= us) {++n; if (us < kE[k]) line = 1 + (us - kS[k]) * 2558 / (kE[k] - kS[k]);}
        }
        if (after) wait();
        if (off == 0x298) *v = t || close ? 2560 + (us - t) * 384 / 1000 : 3240 + us * 384 / 1000;
        else if (off == 0x2b0) *v = line;
        else if (off == 0xac) *v = n;
        else return false;
        return true;
    };
    uint32_t p[5];
    wuji_dpu_pace(p);
    if (gaps) CHECK((!p[1] || (p[1] + 25 >= (close ? 6060 : 6926) && p[1] <= (close ? 6085 : 6951))) && (!p[3] || (p[3] + 60 >= (close ? 6040 : 7090) && p[3] <= (close ? 6100 : 7150))));
    else if (close) CHECK(p[0] == 9 && p[1] >= 6050 && p[1] <= 6070 && p[2] == 8 && p[3] >= 6000 && p[3] <= 6080 && p[4] == 9);
    else CHECK(p[0] == 8 && p[1] >= 6920 && p[1] <= 6934 && p[2] == 4 && p[3] >= 7060 && p[3] <= 7120 && p[4] == 4);
    if (!gaps) CHECK(gNow - t0 < 61000000);
}
static void pace() {                          // whatever comes between two looks: what is said is right
    booted();
    const uint32_t hz = kTimings[rnd(4)].hz;
    if (hz != 120) held(hz);
    WAIT(idle() || rate().step == kRateHeld, 9000);
    gAnimate = true;
    start([] {while (!gQuit) {frame(); spend(4000000);}});
    spend(300000000);
    uint32_t p[5];
    const uint32_t send = 2560000 * countOf(hz) / 19200;
    const uint64_t from = gNow;
    wuji_dpu_pace(p);
    CHECK(gNow - from < 200000000 && (gSwitch || p[1]));
    if (p[1]) CHECK(p[1] >= 990000 / hz && p[1] <= 1010000 / hz && p[0] >= 3 && p[4] + 1 >= p[0] && p[4] <= p[0] + 1);   // 1 %
    if (p[2]) CHECK(p[3] + 250 >= send && p[3] <= send + 250);
    if (!gSwitch) CHECK(p[0] >= 60 * hz / 1000 && p[0] <= 60 * hz / 1000 + 1 && p[2] + 2 >= p[0] && p[2] <= p[0] && p[3] + 45 >= send && p[3] <= send + 45);
    gQuit = true;
    if (hz != 120) return;
    hw.half = true;                           // a transfer with every other of them, or with none, or no tear effect
    spend(20000000);
    (void)wuji_dpu_refresh(true);
    wuji_dpu_pace(p);
    CHECK(p[4] <= p[0] / 2 + 1 && p[2] <= p[4]);
    hw.half = false;
    (void)wuji_dpu_refresh(false);
    wuji_dpu_pace(p);
    if (!gSwitch) CHECK(p[0] >= 7 && !p[2] && !p[3] && !p[4]);
    hw.mute = 120;
    wuji_dpu_pace(p);
    CHECK(!p[0] && !p[1] && !p[2] && !p[4]);
    wuji_display_frame();
}
// The MDP clock (WujiMdpClock.h). WujiDp.cpp's way: busy first, then whether the panel is on; for more with its stream stopped, for less after it.
static bool plug() {gBusy = true; if (wuji_display_on()) return true; gBusy = false; return false;}
static void mdpNever() {                      // whoever is content with what there is changes nothing, and nothing is looked at
    booted();
    CHECK(!wuji_mdp_clock(MdpExternal, 0) && !wuji_mdp_clock(MdpPanel, 337000) && !wuji_mdp_clock(MdpExternal, 337000) && !wuji_mdp_clock(MdpPanel, 0));
    CHECK(wuji_mdp_clock(MdpExternal, 505501) == ERANGE && wuji_mdp_clock(MdpUsers, 0) == EINVAL);
    CHECK(!wuji_mdp_state() && !wuji_mdp_due() && !mdp && !cc.maps && !cc.touched && !cc.votes);
    CHECK(sysctlRead().find("mdp=") == std::string::npos);
}
static void mdpExternal() {                   // for a while, by way of more and less; the picture goes on
    booted();
    if (rnd(2)) {CHECK(!wuji_panel_rate(pick())); spend(rnd(9000) * 1000000ull);}   // whatever is being tried or measured begins again or ends
    WAIT(plug(), 100);
    static const uint32_t kNeeds[] = {390000, 404000, 404400, 404401, 505500}, kGets[] = {404400, 404400, 404400, 505500, 505500};
    uint32_t has = 337000;
    for (unsigned n = 1 + rnd(3); n--;) {
        const unsigned k = rnd(5);
        const uint64_t from = gNow;
        CHECK(!wuji_mdp_clock(MdpExternal, kNeeds[k]));
        CHECK(gNow - from < (gSwitch ? 200000000 : 40000000));
        has = kGets[k] > has ? kGets[k] : has;   // less has to wait until it is over
        CHECK(ccKhz() == has && cc.top && !cc.updating);
        gStream = true;
        frame();
        CHECK(near(transfers(500), hw.hz / 2));
        gStream = false;
    }
    CHECK(sysctlRead().find(" mdp=" + std::to_string(has / 1000) + "/1/0") != std::string::npos);
    gStream = true;                           // less while it is still running: it is told so, and nothing happens
    const unsigned changes = cc.changes;
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    spend(rnd(3000) * 1000000ull);
    CHECK(cc.changes == changes && ccKhz() == has);
    gStream = gBusy = false;
    WAIT(ccKhz() == 337000 && !cc.top, 2200);
    WAIT(sysctlRead().find(" mdp=337/0/0") != std::string::npos, 200);
    CHECK(!wuji_mdp_due() && cc.changes == changes + 1);
    gAnimate = false;                         // a still picture stops the transfers as ever
    done();
    CHECK(!gState->audit.sleeps && !rate().lost);
}
static void mdpFails() {                      // each step may fail: that is said, it is no slower than before, and it can be asked again
    quiet();
    CHECK(plug());
    const unsigned what = rnd(6);
    const bool more = rnd(2);                 // it had some already
    if (more) CHECK(!wuji_mdp_clock(MdpExternal, 404000));
    const uint32_t had = ccKhz();
    if (what == 0) {if (more) return; cc.refuse = ETIMEDOUT;}
    if (what == 1) cc.forced = cc.stuck = true;
    if (what == 2) cc.deaf = true;
    if (what == 3) {cc.updating = cc.stuck = true; cc.clean = false;}
    if (what == 4) {cc.off = true; cc.clean = false;}
    if (what == 5) {cc.unlocked = true; cc.clean = false;}
    const unsigned votes = cc.votes;
    CHECK(wuji_mdp_clock(MdpExternal, 505500) == (what < 3 ? ETIMEDOUT : what == 3 ? EBUSY : ENXIO));
    CHECK(ccKhz() == had && mdp->want[MdpExternal] == (more ? 404000 : 0) && !mdp->ask);
    if (what >= 3) CHECK(cc.votes == votes);
    CHECK(sysctlRead().find(" mdp=" + std::to_string(had / 1000) + (more || what < 3 ? "/1/" : "/0/") + std::to_string(what < 3 ? ETIMEDOUT : what == 3 ? EBUSY : ENXIO)) != std::string::npos);
    CHECK(near(transfers(500), hw.ar >> 31 ? 60 : 0));
    if (what != 1 || rnd(2)) {cc.updating = false; cc.wanted = cc.cfg;}   // or it comes later, after all
    cc.stuck = cc.deaf = cc.off = cc.unlocked = false;
    cc.clean = true;
    spend(1000000);
    CHECK(!wuji_mdp_clock(MdpExternal, 505500) && ccKhz() == 505500 && cc.top);
    if (rnd(2)) {                             // nor back down: once is enough, and what it is then is looked at before it counts for anything
        const bool late = rnd(2);
        if (late) cc.stuck = true; else cc.off = true, cc.clean = false;
        CHECK(!wuji_mdp_clock(MdpExternal, 0));
        gBusy = false;
        spend(2200000000);
        const unsigned touched = cc.touched;
        spend(4500000000);
        CHECK(cc.touched == touched && cc.top && !wuji_mdp_due());
        cc.stuck = cc.off = false;
        cc.clean = true;
        ccRuns();
        CHECK(ccKhz() == (late ? 337000 : 505500));
        CHECK(plug() && !wuji_mdp_clock(MdpExternal, 404400) && ccKhz() == 404400);
    }
    cc.refuse = rnd(2) ? ETIMEDOUT : 0;       // the voltage stays up: no harm
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    gBusy = false;
    WAIT(ccKhz() == 337000, 2200);
    spend(200000000);
    CHECK(!wuji_mdp_due());
}
static void mdpNotNow() {                     // nothing is touched while the survey runs, in the dark, or with a transfer that does not end
    gText = sysctlRead;
    gLevels = false;
    boot();
    gBusy = true;
    spend(rnd(3000) * 1000000ull);
    const auto notNow = [] {const uint64_t from = gNow; CHECK(wuji_mdp_clock(MdpExternal, 404000) == EAGAIN && !cc.touched && !cc.votes); return gNow - from < 500000000;};
    CHECK(notNow());                          // it is told at once
    WAIT(wuji_dpu_survey == 2, 20000);
    gAnimate = false;
    spend(500000000);
    frame();
    advance();
    hw.stuck = gNow + 400000000;
    CHECK(notNow());
    WAIT(gNow > hw.stuck, 500);
    sheng_display_standby_notify(true);
    WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
    CHECK(notNow());
    lights();
    WAIT(hw.lit && wuji_display_shown(), 2500);
    CHECK(!wuji_mdp_clock(MdpExternal, 404000) && ccKhz() == 404400);
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    gAnimate = false;
    spend(20000000);
    sheng_display_standby_notify(true);
    gBusy = false;
    WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
    CHECK(!wuji_display_sleep(1500));         // it may be left for later: the machine sleeps all the same
    uint32_t touched = cc.touched;
    spend(5000000000);
    CHECK(cc.touched == touched);
    wuji_display_wake();
    WAIT(ccKhz() == 337000 && !cc.top, 5000);
    WAIT(hw.lit && wuji_display_shown(), 2500);
    spend(2500000000);
    gHangs = true;                            // that thread waits for something else: whoever has given up gets nothing later
    sheng_display_standby_notify(true);
    spend(700000000);
    gBusy = true;
    touched = cc.touched;
    const uint64_t from = gNow;
    CHECK(wuji_mdp_clock(MdpExternal, 404000) == EAGAIN && gNow - from >= 1000000000 && gNow - from < 1300000000);
    gHangs = false;
    lights();
    spend(6000000000);
    CHECK(cc.touched == touched && hw.lit);
}
static void mdpFrame() {                      // the last picture for a while comes just then: it is shown. And a measurement does not count the gap
    offered();
    CHECK(plug());
    cc.slow = 60;
    const bool measured = rnd(2);
    if (measured) {
        choose(144);
        WAIT(rate().step == (rnd(2) ? kRateBase : kRateFirst) && rate().t0, 1800);
    } else {
        gAnimate = false;
        spend(1000000000);
        advance();
        CHECK(!(hw.ar >> 31));
    }
    static bool ok;
    start([] {ok = !wuji_mdp_clock(MdpExternal, 404000);});
    WAIT(gState->moving, 1000);
    CHECK(!wuji_display_on());
    spend(rnd(50000000));
    const uint32_t f = hw.frames;
    frame();
    CHECK(hw.frames == f);
    WAIT(ok && !gState->moving, 100);
    if (measured) stays(144, 1800); else CHECK(transfers(50) > 3);
    cc.slow = 0;
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    gBusy = false;
    done();
}
static void mdpAgain() {                      // it goes and comes back at once, while the clock is on its way down: one of the two waits. Nor does the machine sleep then
    booted();
    for (unsigned n = 0; n < 4; ++n) {
        WAIT(plug(), 100);
        CHECK(!wuji_mdp_clock(MdpExternal, 404000) && ccKhz() == 404400);
        cc.slow = n == 3 ? 60 : 0;
        CHECK(!wuji_mdp_clock(MdpExternal, 0));
        gBusy = false;
        if (n == 3) {
            WAIT(gState->moving, 2200);
            CHECK(wuji_display_sleep(1500) == EAGAIN && !gState->held && !gState->frozen);
        }
        while (ccKhz() != 337000 || cc.top) {
            if (plug()) {gStream = true; spend(rnd(3000000)); gStream = gBusy = false;}
            spend(rnd(20000000));
        }
    }
    done();
}
static void mdpShut() {                       // the transfers stand still because 120 Hz did not come back: they stay so
    booted();
    held(165);
    hw.garble = 2;
    WAIT(rate().step == kRateFault, 24000);
    CHECK(gState->shut && plug() && !wuji_mdp_clock(MdpExternal, 404000) && ccKhz() == 404400);
    frame();
    CHECK(gState->shut && !transfers(200));
}
static void mdpPanel() {                      // the panel's half of it: the higher of the two holds, and the external display's stream is never touched
    booted();
    gAnimate = false;
    spend(20000000);
    IOLockLock(gState->lock);                 // as the standby's thread would, with the transfers stopped
    gState->shut = true;
    IOLockUnlock(gState->lock);
    (void)wuji_dpu_refresh(false);
    CHECK(wuji_dpu_still());
    CHECK(!wuji_mdp_clock(MdpPanel, 404000) && ccKhz() == 404400);
    CHECK(plug() && !wuji_mdp_clock(MdpExternal, 390000) && cc.changes == 1);
    gStream = true;
    CHECK(!wuji_mdp_clock(MdpPanel, 0) && ccKhz() == 404400 && cc.changes == 1);
    CHECK(!wuji_mdp_clock(MdpPanel, 404000) && cc.changes == 1);
    CHECK(wuji_mdp_clock(MdpPanel, 505500) == EAGAIN && mdp->want[MdpPanel] == 404000 && cc.changes == 1);
    gStream = false;
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    gBusy = false;
    spend(2200000000);
    CHECK(ccKhz() == 404400 && !wuji_mdp_due());
    gBusy = gStream = true;                   // one that never asked for anything: it runs from it all the same
    CHECK(!wuji_mdp_clock(MdpPanel, 0) && ccKhz() == 404400 && cc.changes == 1);
    CHECK(!wuji_mdp_clock(MdpPanel, 404000));
    gBusy = gStream = false;
    if (rnd(2)) {                             // that it does not go down is no reason to stop anything
        cc.off = true;
        cc.clean = false;
        CHECK(!wuji_mdp_clock(MdpPanel, 0) && ccKhz() == 404400 && wuji_mdp_state() == (404u | 1u << 16 | (uint32_t)ENXIO << 24));
        return;
    }
    CHECK(!wuji_mdp_clock(MdpPanel, 0) && ccKhz() == 337000 && !cc.top);
}
static void mdpMany() {                       // an external display comes and goes while the rates change, the screen goes off and the machine sleeps
    offered();
    start([] {
        while (!gQuit) {
            spend(rnd(2000) * 1000000ull);
            if (!plug()) continue;
            const uint32_t need = rnd(3) ? 390000 + rnd(100000) : 0;
            const int err = need ? wuji_mdp_clock(MdpExternal, need) : 0;
            CHECK(!err || err == EAGAIN);
            if (!err) {
                gStream = true;
                for (unsigned n = rnd(2000); n--;) {CHECK(!need || (ccKhz() >= need && cc.top && !cc.updating)); spend(1000000);}
                gStream = false;
                if (need) CHECK(!wuji_mdp_clock(MdpExternal, 0));
            }
            gBusy = false;
        }
    });
    for (unsigned n = 6 + rnd(10); n--;) {
        const unsigned what = rnd(6);
        if (what < 2) choose(kTimings[rnd(4)].hz);
        else if (what == 2) {const int e = wuji_panel_rate(pick()); CHECK(!e || e == EAGAIN || e == EBUSY);}
        else if (what == 3) {gAnimate = false; spend(10000000); sheng_display_standby_notify(true); spend(rnd(2500) * 1000000ull); lights();}
        else {
            const int e = wuji_display_sleep(1500);
            CHECK(!e || e == EAGAIN || e == EBUSY);
            if (!e) {const unsigned t = cc.touched; spend(rnd(900) * 1000000ull); CHECK(cc.touched == t); wuji_display_wake(); WAIT(hw.lit && wuji_display_shown(), 2500);}
        }
        spend(rnd(rnd(3) ? 700 : 5000) * 1000000ull);
    }
    lights();
    gQuit = true;
    WAIT(!gBusy, 4500);
    WAIT(ccKhz() == 337000 && !cc.top, 4500);
    CHECK(gState->audit.dcs_tx_fail == 0 && gState->state == SHENG_DISP_STATE_AWAKE && !rate().lost);
}
static void torch() {                         // a lock that is taken is no dark screen, and a dark screen is one
    booted();
    gSwitch = 300;
    for (unsigned n = 0; n < 3; ++n) start([] {while (!gQuit) {frame(); spend(rnd(200000));}});
    uint32_t offs = 0, now = 0;
    CHECK(wuji_display_lit(&offs));
    for (unsigned n = 0; n < 2000; ++n) {CHECK(wuji_display_lit(&now) && now == offs); spend(rnd(100000));}
    gQuit = true;
    spend(500000000);
    sheng_display_standby_notify(true);
    CHECK(!wuji_display_lit(&now) && now == offs + 1);
}
static void chaos() {                         // anything may fail at any time: no transfer to a panel whose rate is not known, nor at another's count, no sleep
    const bool all = rnd(2);                  // that is not one, and in the end the picture goes on at 120, or it is said that it does not
    if (all) gRates = 47;
    booted();
    for (unsigned n = 5 + rnd(8); n--;) {
        if (all && rnd(2)) choose(kTimings[rnd(4)].hz);
        switch (rnd(9)) {
        case 0: hw.refuse = rnd(256); break;
        case 1: hw.garble = rnd(3); break;
        case 2: hw.lost = rnd(3); break;
        case 3: hw.dimmed = rnd(3); break;
        case 4: hw.offs = rnd(3); break;
        case 5: hw.ons = rnd(4); break;
        default: hw.refuse = hw.garble = hw.lost = hw.dimmed = hw.offs = hw.ons = 0;
        }
        const unsigned what = rnd(8);
        if (what < 4) {const int e = wuji_panel_rate(kTimings[rnd(4)].hz); CHECK(!e || e == EAGAIN || e == EIO);}
        else if (what < 6) {gAnimate = false; spend(10000000); sheng_display_standby_notify(true); spend(rnd(2500) * 1000000ull); lights();}
        else {
            const int e = sleepOnce();
            CHECK(!e || e == EIO || e == ETIMEDOUT || e == EAGAIN);
        }
        spend(rnd(rnd(3) ? 700 : 9000) * 1000000ull);
    }
    hw.refuse = hw.garble = hw.lost = hw.dimmed = hw.offs = hw.ons = 0;
    choose(120);
    gAnimate = gLevels = false;
    spend(50000000);
    frame();
    WAIT(idle() || rate().step == kRateFault, 32000);
    if (rate().step == kRateFault || gState->unlit) CHECK(wuji_panel_rate(120) == EIO);
    if (gState->state != SHENG_DISP_STATE_FAULTED) {   // the screen off and on, as a hand would
        spend(300000000);
        sheng_display_standby_notify(true);
        WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 3000);
        lights();
        gAnimate = false;
        WAIT(hw.lit && wuji_display_shown(), 3000);
        spend(700000000);
        frame();
        CHECK(home() && near(transfers(200), 24));
    } else CHECK(home() || gState->shut);
    setLevel(gLevel = 0x123);
    CHECK(hw.level == 0x123);
}
static const struct {const char *name; void (*run)();} kScenarios[] = {
#define S(f) {#f, f}
    S(trial), S(again), S(survey), S(baseline), S(noBaseline), S(badBaseline), S(darkens), S(levels), S(prompt), S(races), S(numbers), S(sleeps), S(relights), S(changes), S(stops), S(refused), S(refusedTwice), S(neverStill), S(garbled), S(garbledForGood), S(dsiOff), S(lateFrame), S(drifts),
    S(lostResume), S(badWakeCycle), S(badWakeDark), S(badCount), S(latePlug), S(earlyOff), S(levelRace), S(lightTimeout), S(surveySleep), S(surveyTimeout), S(manual120),
    S(failBack), S(absentFlag), S(lifetime), S(half), S(badWakeIdle), S(passiveLost), S(surveyLate), S(zeroCached), S(toler), S(offFailures), S(offers), S(chosen), S(chosenEarly), S(chosenUnsurveyed), S(chosenBriefly), S(chosenBack),
    S(chosenDark), S(chosenSleep), S(chosenFails), S(chosenTrial), S(chosenRaces), S(chosenPlugged), S(chosenDeaf), S(chosenDead), S(chosenMany), S(switchPending),
    S(surveyWrites), S(noIntf1), S(blind), S(lateLevel), S(lostAsleep), S(torch), S(chaos), S(paceReplay), S(pace), S(mdpNever), S(mdpExternal), S(mdpFails), S(mdpNotNow), S(mdpFrame), S(mdpAgain), S(mdpShut), S(mdpPanel), S(mdpMany),
    S(wrongNumber), S(deafOnce), S(deafForGood), S(cannotGoOff), S(doors), S(plugged), S(texts), S(many),
};
#else
struct {const char *name; void (*run)();} kScenarios[] = {{"", nullptr}};
#endif

// Everything the panel and INTF1 see while no rate is asked for: the same with this change as before it.
static void trace(const char *rates) {
    gTrace = true;
    gRates = rates ? (uint32_t)atoi(rates) : 15;
    hw.ar = 0x80000001;
#if OLD != 1
    wuji_dpu_survey = 2;
    dpu_intf1 = true;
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
#if OLD != 1
        // 60 Hz and 120, chosen and tried, an external display, the lights off in the middle.
        static const uint32_t kAsk[] = {60, 144, 120, 60};
        if (!rates) continue;
        printf("ask %d\n", wuji_panel_rate(kAsk[round]));
        play(300, 8);
        native_legacy_panel_run(round & 1 ? 120 : 60);
        play(300, 8);
        gBusy = round == 2;
        printf("ask %d lit %d\n", wuji_panel_rate(round == 3 ? 120 : 60), wuji_display_on());
        play(900, 8);
        gBusy = false;
        sheng_display_standby_notify(true);
        spend(2000000000);
        play(30, 16);
        char text[256];
        printf("%zu %s\n", wuji_panel_rate_text(text, sizeof text), text);
#endif
    }
}

int main(int argc, char **argv) {
    if (argc >= 2 && !strcmp(argv[1], "trace")) {trace(argc > 2 ? argv[2] : nullptr); return 0;}
    if (argc == 2) {for (auto &s : kScenarios) puts(s.name); return 0;}
    if (argc < 3) return 2;
#ifndef OLD
    gUnknown = [] {return gState && gState->shut;};
#endif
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
