// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the panel's refresh rate (kern.wuji_panel_hz): WujiDisplayStandby.cpp as it is, with the parts of WujiDpu.c, WujiDpuPresent.cpp,
// WujiBacklight.cpp and BootDiagExport.c it works with (cut out by wuji_rate_host.sh), WujiMdpClock.c and WujiDsiLink.c, on a made-up panel, tear check, clock and link. Every register access, lock and wait is a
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
    fprintf(stderr, "%s", gLog.size() > 2500 && !getenv("SHOW") ? gLog.c_str() + gLog.size() - 2500 : gLog.c_str());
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
enum {kIOReturnSuccess, KERN_SUCCESS = 0, THREAD_UNINT = 0, THREAD_AWAKENED = 0};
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
static unsigned gHog;                         // so many of the looks at the transfers' pace come late
void delay(unsigned us) {if (gHog && us == 40) {--gHog; us = 6000;} spend(us * 1000ull);}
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
void thread_block(void *) {CHECK(!me->holds); const uint64_t until = me->until; place(); me->until = until; me->state = Thread::Wait; schedule(); me->event = nullptr;}
void thread_wakeup(event_t e) {for (auto *t : gThreads) if (t->event == e) t->woken = true;}
void assert_wait_timeout(event_t e, int, uint32_t n, uint64_t scale) {place(); assert_wait_deadline(e, 0, gNow + n * scale);}
void clear_wait(thread_t t, int) {t->event = nullptr; t->woken = true;}
static uint32_t gLooks;                       // wuji_idle_look's: WujiSns.c is told, too
extern "C" void wuji_sns_look(void);
static void (*gTold)();
void wuji_sns_look(void) {++gLooks; if (gTold) gTold();}
kern_return_t kernel_thread_start(void (*f)(void *, wait_result_t), void *arg, thread_t *t) {*t = start([=] {f(arg, 0);}); return 0;}
void thread_deallocate(thread_t) {}
void thread_terminate(thread_t t) {t->state = Thread::Dead; schedule();}
thread_t current_thread() {return me;}
void thread_set_thread_name(thread_t, const char *) {}
static uint32_t gRates = 79;                  // the link, too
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
    unsigned dropped = 0;                     // so many times the tear effects are not connected again
    unsigned bent = 0;                        // so many starts are one after 257 tear effects
    unsigned dimmed = 0, offs = 0, ons = 0;   // so many of the next brightness writes, display off, display on time out
    bool torn = false;                        // a switch was begun and not finished
    unsigned starts = 0;                      // of the transfers
    unsigned pictures = 0;
    uint64_t away = 0, awayMs = 0;            // since when it is not on 120
} hw;
static bool gHandsOff;                        // the panel's link is lost: nobody touches any of it
static unsigned gStep;                        // of the link's change (wuji_link_model.h)
static bool gUnseen;                          // the machine has slept, and nobody has looked at the link yet
static bool (*gUnknown)() = [] {return false;};   // the driver says that it does not know the rate
static uint32_t countOf(uint32_t hz) {for (auto &t : kTimings) if (t.hz == hz) return t.count; return 0;}
// What is wrong with the transfers over the panel's link: at the new rate, or at both.
enum Bad {kGood, kSlow, kHalf, kFew, kMute, kOffTear, kError, kUnlocked, kDrift, kApart, kBads};   // kFew: 18 out of 20; kApart: the panel's lines begin each 8.9 ms
static Bad gBad;
static bool gBadBoth;
static bool bad(Bad what);
static uint64_t period() {return 1000000000ull / hw.hz * (hw.off == hw.hz || bad(kOffTear) ? 11 : 10) / 10;}
#ifdef OLD
static uint64_t pictureNs() {return 2560ull * 2770;}   // at 1160 Mbit/s
static bool linkClocked() {return true;}
static bool bad(Bad) {return false;}
static void linkStepped(unsigned) {}
static void ccRuns() {}
#else
static uint64_t pictureNs();                  // by the link and the MDP clock, whatever the panel's rate
static bool linkClocked();
static void linkStepped(unsigned step);
static void ccRuns();                         // the MDP clock takes what has been written, if it is time
#endif
static void advance() {
    ccRuns();
    if (!hw.next) hw.next = gNow + period();
    for (; hw.next <= gNow; hw.next += period()) {
        if (!hw.on || hw.mute == hw.hz || bad(kMute)) continue;
        ++hw.tes;
        hw.last = hw.next;
        if ((hw.half || bad(kHalf)) && (hw.tes & 1)) continue;
        if (bad(kFew) && hw.tes % 20 < 2) continue;
        if (!(hw.ar >> 31) || !(hw.sync & 1u << 20) || hw.ends > hw.next || hw.stuck > hw.next || ++hw.skipped < (hw.ar & 0xffffu)) continue;
        hw.skipped = 0;
        ++hw.frames;
        if ((hw.sync & 0x7ffffu) != countOf(hw.hz) && !hw.wrong) failed(__LINE__, "a transfer at another rate's count");
        if (hw.torn) failed(__LINE__, "a transfer to a panel whose rate is not known");
        if (!hw.lit && hw.hz != 120 && !hw.wrong) failed(__LINE__, "a transfer at another rate before the panel is lit");
        if (hw.drift && hw.hz != 120) {hw.drift = false; hw.wrong = true; hw.sync ^= 1;}
        hw.ends = hw.next + pictureNs();
        if (hw.hz > 120 && !hw.wrong && hw.ends > hw.next + period()) failed(__LINE__, "a rate at which a picture does not get out in time");
        if (gUnseen) failed(__LINE__, "a transfer over a link that nobody has looked at since the machine slept");
        ++hw.pictures;
    }
}
static bool moving() {advance(); return gNow < hw.ends || gNow < hw.stuck;}
constexpr uint32_t kIntf1 = 0x1000 + 0x18d000 + 0x1000;
constexpr unsigned kStarts = 4;               // so many writes that get lost are one start that does, with wuji_dpu_sure
static void (*gStarts)();                     // as the transfers are started
static void (*gStops)();                      // or stopped, once
static bool gNoReads;
static bool (*gReplay)(uint32_t off, uint32_t *v);
static uint32_t hwRead(uint32_t off) {
    if (gNoReads) failed(__LINE__, "a look at INTF1");
    place();
    CHECK(linkClocked() && !gUnseen && !gHandsOff);
    advance();
    uint32_t v = 0;
    if (gReplay && gReplay(off - kIntf1, &v)) return v;
    switch (off - kIntf1) {
    case 0xac: v = hw.frames; break;
    case 0x284: v = 1; break;
    case 0x288: v = hw.sync; break;
    case 0x294: v = 2560; break;
    case 0x298: v = (hw.blind ? hw.frames / 7 : hw.tes) << 16 |
                    (uint32_t)std::min<uint64_t>(0xffff, 2560 + (bad(kApart) ? gNow % 8900000 : gNow - hw.last) * 192 / 10000 / (hw.sync & 0x7ffffu)); break;
    case 0x2b0: v = gNow < hw.stuck ? 100 : gNow < hw.ends ? 2560 - (uint32_t)std::min<uint64_t>(2560, ((hw.ends - gNow) * 2560 + pictureNs() - 1) / pictureNs()) : 2560; break;
    case 0x2b4: v = hw.ar; break;
    default: failed(__LINE__, "a register nobody reads");
    }
    if (gTrace) printf("%llu r %x\n", (unsigned long long)gNow, off - kIntf1);
    return v;
}
static void hwWrite(uint32_t off, uint32_t v) {
    place();
    CHECK(linkClocked() && !gHandsOff);
    if (gTrace) printf("%llu w %x %x\n", (unsigned long long)gNow, off - kIntf1, v);
    const bool runs = moving();
    if (off - kIntf1 == 0x288) {
        if (hw.garble && (v ^ hw.sync) & 0x7ffffu) {--hw.garble; v ^= 2;}
        if ((v ^ hw.sync) & 0x7ffffu) CHECK(!runs && !(hw.ar >> 31));   // never under a transfer
        if (hw.dropped && v & ~hw.sync & 1u << 20) {--hw.dropped; return;}
        hw.sync = v;
    } else if (off - kIntf1 == 0x2b4) {
        if (v >> 31) ++hw.starts;
        if (v >> 31 && gStarts) gStarts();
        if (v >> 31 && (gStep == 11 || gStep == 12)) linkStepped(13);
        if (!v && gStops) {auto f = gStops; gStops = nullptr; f();}
        if (v >> 31 && hw.lost) --hw.lost; else if (v >> 31 && hw.bent) {--hw.bent; hw.ar = v ^ 0x100;} else hw.ar = v;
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
static bool gSending;                          // a command is on its way
static uint32_t gErrors;                      // DSI0's
static bool gStuckDsi;                        // it never is idle
static uint32_t rd(uint32_t off) {
    if (gTrace) printf("%llu dsi %x\n", (unsigned long long)gNow, off);
    CHECK(linkClocked() && !gUnseen && !gHandsOff);
    if (off == 8 && (gStep == 1 || gStep == 13) && !(hw.ar >> 31)) linkStepped(2);
    if (bad(kError)) gErrors |= 0x100;        // it stays
    return off == 4 ? gCtrl : off == 8 ? gSending || gStuckDsi : off == 0xb4 ? gErrors : off < 0x100 && off != 0x3c ? 0 : gCtrl;
}
static bool fifoKick(const uint32_t *w, unsigned count, uint32_t, bool lowPower) {
    CHECK(count == 2 && gFifo->by == me && linkClocked() && !gUnseen && !gHandsOff);
    struct Sends {Sends() {gSending = true;} ~Sends() {gSending = false;}} sends;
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
#ifndef OLD
static volatile uint64_t gRequest;
#endif
#include "backlight.inc"
#undef DC
#define kMaxLevel kPanelMaxLevel              // WujiDisplayStandby.cpp has its own
static void setLevel(uint32_t level) {
#ifndef OLD
    IOLockLock(gFifo);
    noteGoal(level);
    gRetired = false;
#endif
    (void)sendLevel(level, true);
}
static bool gBusy;                            // an external display
static bool gHangs;                           // which does not stop
static unsigned gQuiesced, gResumed;
static IOLock gOut;
extern "C" bool wuji_dpout_busy(void) {IOLockLock(&gOut); const bool b = gBusy; IOLockUnlock(&gOut); return b;}
extern "C" int wuji_dpout_quiesce(uint32_t ms) {CHECK(!me->holds); if (gHangs) {spend(ms * 1000000ull); return ETIMEDOUT;} ++gQuiesced; return 0;}
extern "C" void wuji_dpout_resume(void) {++gResumed;}
static unsigned gTaken, gReading;             // the census' permit; so many tries of getting it run out of time
static void (*gTakes)();                      // while somebody waits for it
extern "C" int wuji_clocks_take(uint32_t ms) {CHECK(!me->holds && !gTaken); if (gTakes) gTakes(); if (gReading) {--gReading; spend(ms * 1000000ull); return ETIMEDOUT;} ++gTaken; return 0;}
extern "C" void wuji_clocks_give(void) {CHECK(gTaken == 1); --gTaken;}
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
    uint64_t takes = 0;                       // an update, 0: some 100 us
    unsigned looks = 0;                       // it ends just before so many looks at whether it has, whatever else
    bool lies = false, lie = false;           // the next one is done, and reads back as another one, once
    bool given = false;                       // the driver has given up waiting for the last one: it may come whenever it likes
    unsigned loses = 0, starts = 0;           // after the next change so many starts of the transfers do nothing; how many there were before it
    unsigned touched = 0, maps = 0, votes = 0, changes = 0;
    int refuse = 0;                           // the next vote's errno
    unsigned slow = 0;                        // ms, each of them
    bool top = false;                         // the voltage was voted up
    uint32_t level = 0;                       // so far
    bool sh = false, mc = false;              // the way to the memory, too
    uint32_t l = 52, alpha = 0xa800, to[2] = {52, 0xa800}, latch = 0;   // PLL0: as it runs, as it was written last
    uint64_t locks = 0;                       // from then on it is
    unsigned unheard = 0, relocks = 0;        // so many times it does not take the new rate; how often it did
    const char *refuses = "mmcx.lvl";         // whose vote it is that is refused
    bool there = false;                       // the vote that gets no answer is there all the same
    unsigned step = 0, fails = 0;             // the step of a change that does not do, and how (ccStep)
    char how = 0, back = 0;                   // back: the step after that one's way back
    uint32_t never = 0;                       // PLL0 does not lock with this L; ~0: with none
    bool clean = true;                        // whatever is written, it must not be
} cc;
static uint32_t ccPll() {return uint32_t(19200ull * (cc.l * 65536 + cc.alpha) / 65536);}
static uint32_t ccKhz() {return ccPll() * 2 / ((cc.cfg & 0x1f) + 1);}
static void ccVoted() {                       // never faster than what has been voted for, nor than the vendor has it
    const uint32_t khz = ccKhz();
    CHECK(khz <= 650000 && cc.level >= (khz <= 337000 ? 0 : khz <= 505500 ? UINT32_MAX : khz <= 600000 ? 320 : 384) && (khz <= 505500 || (cc.sh && cc.mc)));
}
static void ccRuns() {
    if (!cc.updating || cc.stuck || gNow < cc.busy) return;
    cc.updating = false;
    if (cc.deaf) {cc.wanted = cc.cfg; cc.deaf = cc.how != 'd'; return;}
    cc.lie = cc.lies;
    cc.lies = false;
    if (!cc.given) CHECK(!(hw.ar >> 31) && gNow >= hw.ends && gNow >= hw.stuck && !gStream);   // just then nobody takes a picture from it
    cc.cfg = cc.wanted;
    ccVoted();                                // the voltage first
}
static uint32_t ccRead(uint32_t at) {
    place();
    ccRuns();
    CHECK(cc.maps == 1 && !gHandsOff);
    ++cc.touched;
    switch (at) {
    case 0: return (cc.unlocked || gNow < cc.locks || cc.never == ~0u || cc.never == cc.l ? 0x60000005 : 0xe0000005) | cc.latch;
    case 4: return 1;
    case 0x10: return 0x440000 | cc.to[0];
    case 0x14: return cc.to[1];
    case 0x18: return 9;
    case 0x8164: if (cc.looks && cc.updating && !--cc.looks) {cc.busy = 0; ccRuns();} return (cc.off ? 1u << 31 : 0) | (cc.wanted != cc.cfg ? 1u << 4 : 0) | (cc.forced ? 2 : 0) | (cc.updating ? 1 : 0);
    case 0x8168: {const bool lie = cc.lie; cc.lie = false; return cc.wanted ^ lie;}
    default: failed(__LINE__, "a register of DISP_CC nobody reads");
    }
}
static void ccStep() {                        // d, D: a divider that is not taken, once or for good; l: it is, and reads back as another; s: the update does not end. u, U: PLL0's rate
    const char how = ++cc.step == cc.fails ? cc.how : cc.fails && cc.step == cc.fails + 2 ? cc.back : 0;   // is not taken; n: it does not lock at that; N: at none
    if (how == 'd' || how == 'D') cc.deaf = true;
    if (how == 'l') cc.lies = true;
    if (how == 's') cc.stuck = true;
    if (how == 'u' || how == 'U') cc.unheard = how == 'u' ? 1 : 9;
    if (how == 'n' || how == 'N') cc.never = how == 'n' ? cc.to[0] : ~0u;
}
static void ccWrite(uint32_t at, uint32_t v) {
    place();
    ccRuns();
    CHECK(cc.clean && !(hw.ar >> 31) && !moving() && !gStream && !cc.updating);   // neither display takes anything from it now
    ++cc.touched;
    if (at == 0x8168) {CHECK((v & ~7u) == 0x100100 && (v & 7) >= 3 && (v & 7) <= 5); cc.wanted = v;}
    else if (at == 0x8164) {CHECK(v & 1 && !(v >> 31) && (v & 2) == (cc.forced ? 2u : 0u)); ccStep(); cc.updating = true; cc.busy = gNow + (cc.takes ? cc.takes : 1000 * rnd(400)); ++cc.changes; cc.starts = hw.starts; if (cc.loses) {hw.lost = cc.loses; cc.loses = 0;}}
    else if (at == 0x10) {CHECK(v >> 16 == 0x44); cc.to[0] = v & 0xffff;}
    else if (at == 0x14) cc.to[1] = v;
    else if (at == 0) {
        CHECK((v & 0x7fff9fff) == 0x60000005 && (cc.cfg & 0x1f) == 5 && cc.cfg == cc.wanted);   // it divides by 3 all the while
        if (!(v & 0x4000)) {cc.latch = 0; return;}
        ccStep();
        if (cc.unheard) {--cc.unheard; cc.latch = 0x4000; return;}
        cc.latch = 0x6000;
        cc.l = cc.to[0];
        cc.alpha = cc.to[1];
        cc.locks = gNow + 1000 * rnd(1400);
        ++cc.relocks;
        ccVoted();
    } else failed(__LINE__, "a register of DISP_CC nobody writes");
}
static bool linkIdle() {return hw.hz == 120 && !(hw.ar >> 31) && !moving() && !gSending && gGate & kGateAsleep && !gStream;}
#include "wuji_link_model.h"
extern "C" vm_offset_t ml_io_map(vm_offset_t pa, vm_size_t n) {if (const vm_offset_t va = linkMap(pa, n)) return va; CHECK(pa == 0x9ba2000 && n >= 0x816c); ++cc.maps; return 0x1000;}
static bool bad(Bad what) {return gBad == what && (gBadBoth || linkColumn() == 1489) && (gStep == 13 || !(gGate & kGateAsleep));}   // that is, once the transfers go again
static uint64_t pictureNs() {return 2560ull * std::max(linkMbps() == 1489 ? 2160u : 2770u, 800000000 / ccKhz()) + (bad(kSlow) ? 600000 : 0);}
static unsigned gGuard, gGuards, gGuardFails;   // seconds, 0: none; how often it was set; so many times it is not
static bool linkSeen();                       // somebody has had a first look at it
extern "C" int boot_reset_guard(unsigned which, uint32_t seconds) {
    CHECK(which == 5);
    if (linkSeen()) linkStepped(seconds ? 1 : 0);
    if (seconds && gGuardFails) {--gGuardFails; return 6;}
    gGuards += seconds != 0;
    gGuard = seconds;
    return 0;
}
static void *IOMallocZeroData(size_t n) {return calloc(1, n);}
static void IOFreeData(void *p, size_t) {free(p);}
static void IOLockFree(IOLock *l) {delete l;}
extern "C" bool wuji_dpout_busy(void);
#include "Sm8850Platform/Sm8850Rpmh.h"
extern "C" int wuji_rpmh_vote(enum rpmh_user user, const char *name, uint32_t level) {
    const bool volts = !strcmp(name, "mmcx.lvl");
    CHECK(user == RpmhDisplay && (volts || !strcmp(name, "SH0") || !strcmp(name, "MC0")) && (!level || level == UINT32_MAX || (volts && (level == 320 || level == 384))));
    ccRuns();
    CHECK(level || (volts ? !cc.updating && ccKhz() <= 337000 : ccKhz() <= 505500));   // the voltage last
    spend(cc.slow * 1000000ull + rnd(cc.refuse ? 100000000 : 200000));
    ++cc.votes;
    const int e = cc.refuse && !strcmp(name, cc.refuses) ? cc.refuse : 0;
    if (e) cc.refuse = 0;
    if (e && !cc.there) return e;
    if (!volts) {(*name == 'S' ? cc.sh : cc.mc) = level != 0; return e;}
    cc.level = level;
    cc.top = level != 0;
    ccVoted();
    return e;
}
#include "mdp.inc"
extern "C" {
#include "link.inc"
}
#elif OLD == 2
extern "C" {volatile uint32_t wuji_dpu_survey; bool wuji_dpu_survey_end(void) {return true;}}
#endif
#include "WujiDisplayStandby.cpp"

#ifndef OLD
// Between the two the deep sleep may have the display without power: nobody touches any of it.
static int displaySleeps(uint32_t ms) {
    const int e = wuji_display_sleep(ms);
    if (!e) gHandsOff = true;
    return e;
}
static void displayWakes() {gHandsOff = false; wuji_display_wake();}
#define wuji_display_sleep displaySleeps
#define wuji_display_wake displayWakes
static bool linkSeen() {return gState->rate.link;}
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
static unsigned gCase;                        // of a scenario that has a list of them: the seed is the place in it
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
static bool linked() {
    IOLockLock(gState->lock);
    Rate &r = gState->rate;
    if (gSwitch && r.link == 1160 && r.linkWant == 1160 && r.want == 120 && !gState->moving && !gState->shut) r.linkWant = 1489;   // a thread that stands still all the time cannot measure: once more; at 60 it does not matter
    const bool there = !r.linkWant || r.link == r.linkWant;
    IOLockUnlock(gState->lock);
    return there;
}
static void booted() {gText = sysctlRead; boot(); WAIT(wuji_dpu_survey == 2 && linked(), 40000);}
static void surveyed() {boot(false); dpu_intf1 = true; wuji_dpu_survey = 2; WAIT(linked() || gBusy || rate().step == kRateFault, 20000);}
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
    CHECK(!gGuard && !gTaken && !gState->moving && !gState->check && linkMbps() == (rate().link ? rate().link : 1160));
    gQuit = true;
    spend(2700000000);                        // a look every 2 s while it stands still, and 250 ms after the last frame
    advance();
    CHECK(home() && hw.sync == 0x18003c && !(hw.ar >> 31) && dpu_kept == 0x80000001 && !gState->shut && !gState->cycle);   // a still picture stops the transfers again
    CHECK(hw.level == gLevel && native_backlight_stats[2] == (int32_t)gLevel);
    frame();
    CHECK(near(transfers(200), 24));
}
static unsigned gSwitched;
static void goOn() {gSwitch = gSwitched;}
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
    const uint32_t hz = early ? 60 : pick();
    if (early) CHECK(wuji_panel_rate(rnd(2) ? 144 : 165) == EAGAIN && !wuji_panel_rate(hz));   // those need the link, and that the survey
    WAIT(wuji_dpu_survey == 2, 20000);
    advance();
    CHECK((hw.ar >> 31 ? hw.ar : dpu_kept) == 0x80000001 && gCommands == 0);
    if (!early) WAIT(linked(), 15000);
    if (early) WAIT(rate().good == hz, 14000); else held(hz);
    settle();
}
static void baseline() {                      // two tear effects a transfer: all of 120 is sent before anything else is, the link's change too
    hw.ar = 0x80000002;
    if (rnd(2)) gRates = 15;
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
    const bool link = rnd(2);                 // which changes nothing either then
    if (!link) gRates = 15;
    surveyed();
    if (!link) CHECK(!wuji_panel_rate(60));
    WAIT(rate().step == kRateFault, 9000);
    CHECK(!lk.writes && gGuards == link && !gGuard);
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
    WAIT(!rate().t0, 700);                    // it looks at the pace, and then it stops them
    gAnimate = false;
    advance();
    hw.stuck = ~0ull;
    WAIT(gState->shut, 400);
    const bool lost = rnd(2);                 // and the start after it gets lost: the next frame has what to start them with
    hw.lost = lost ? kStarts : 0;
    hw.stuck = gNow + 200000000;
    frame();                                  // the last one for a while: it is shown all the same
    WAIT(gNow > hw.stuck && idle(), 3000);
    if (lost) {hw.lost = 0; frame();}
    CHECK(transfers(100) > 4);
    CHECK(rate().why == kWhyMoving);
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
    if (!gNoRates) gRates = rnd(3) ? 1 : 69;
    CHECK(wuji_panel_rate(120) == ENXIO);
    booted();
    CHECK(wuji_panel_rate(0) == EINVAL && wuji_panel_rate(30) == EINVAL && wuji_panel_rate(90) == EINVAL);
    CHECK(wuji_panel_rate(144) == ENOTSUP && wuji_panel_rate(60) == ENOTSUP);
    if (gNoRates || gRates == 1) CHECK(wuji_panel_rate(165) == ENOTSUP);
    gBusy = true;
    if (!gNoRates && gRates == 69) CHECK(wuji_panel_rate(165) == EBUSY && wuji_panel_rate(1160) == EBUSY);
    else CHECK(wuji_panel_rate(1160) == ENOTSUP && wuji_panel_rate(1489) == ENOTSUP);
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
    unsigned send, period;
    if (rnd(3)) booted(); else {              // without the link it says what it always did, and nobody has looked at it
        gRates = 15;
        booted();
        CHECK(sysctlRead() == "want=120 sent=120 good=0 panel=0 step=idle try=0 why=none at=0 fps=0.0 frames=0 te=0 ms=0 left=0 id=0/0 lost=0 rates=15");
        CHECK(wuji_panel_rate(144) == ENOTSUP && wuji_panel_rate(165) == ENOTSUP && wuji_panel_rate(1489) == ENOTSUP && !lk.ccMaps && !lk.phyMaps && !cc.maps && !gGuards);
        return;
    }
    CHECK(sysctlWrite("", 0) == EINVAL && sysctlWrite("x", 1) == EINVAL && sysctlWrite("\0", 1) == EINVAL && sysctlWrite("12 ", 3) == EINVAL &&
          sysctlWrite("000165", 6) == EINVAL && sysctlWrite("9999", 4) == EINVAL && sysctlWrite("165x", 4) == EINVAL && sysctlWrite("5:", 2) == EINVAL);
    std::string t = sysctlRead();
    CHECK(t.find("want=120 sent=120 good=120 panel=0 step=idle try=0 why=none at=120 fps=1") == 0 && t.find(" left=0 id=0/0 lost=0 rates=79 link=1489 send=60") != std::string::npos);
    CHECK(sscanf(t.c_str() + t.find("send="), "send=%u period=%u", &send, &period) == 2 && send > 6000 && send < 6400 && period > 8300 && period < 8366);
    CHECK(sysctlWrite("165\0", 4) == 0);
    WAIT(rate().step == kRateHeld, 9000);
    t = sysctlRead();
    unsigned want, sent, good, seen, lost, tried, at, whole, tenth, frames, te, ms, left, doing, id, rates;
    char step[16], why[16];
    CHECK(sscanf(t.c_str(), "want=%u sent=%u good=%u panel=%u step=%15s try=%u why=%15s at=%u fps=%u.%u frames=%u te=%u ms=%u left=%u id=%u/%u lost=%u rates=%u",
                 &want, &sent, &good, &seen, step, &tried, why, &at, &whole, &tenth, &frames, &te, &ms, &left, &doing, &id, &lost, &rates) == 18);
    CHECK(want == 165 && sent == 165 && good == 165 && seen == 165 && !lost && tried == 165 && at == 165 && !strcmp(step, "held") && !strcmp(why, "none") && left >= 13 && left <= 14);
    CHECK(near(whole, 165) && near(frames, 825) && near(te, 825) && ms >= 5000 && doing == 1 && id == 1);
    CHECK(sysctlWrite("60\0", 3) == 0);         // as sysctl(8) sends them: the NUL is counted
    WAIT(rate().good == 60, 9000);
    for (const char *to : {"1160", "1489"}) {
        CHECK(sysctlWrite(to, 5) == 0 && rate().linkWant == (uint32_t)atoi(to));
        WAIT(idle() && rate().link == rate().linkWant, 20000);
    }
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
static bool stopping() {
    if (!until([] {return hw.hz == 120 && rate().step == kRateFirst && gState->shut && !(hw.sync & 1u << 20);}, 1500)) return false;
    gSwitched = gSwitch;
    gSwitch = 0;
    return true;
}
static void lostResume() {                    // the start of the transfers gets lost, once or more often: 120 all the same, or it stands still and says so
    booted();
    const unsigned n = getenv("NOTE") ? 1 : 1 + rnd(4);
    CHECK(!wuji_panel_rate(165));
    if (!stopping()) return;
    hw.lost = n * kStarts;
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
        if (asked) CHECK(!wuji_panel_rate(60));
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
    if (!getenv("NOTE")) hw.lost = rnd(2) * kStarts;   // and the start after that gets lost: what they go on with is not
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
        CHECK(!gState->held && !gState->frozen && !gState->inSystemSleep && (wuji_dpu_survey != 2 || !linked()));   // nor under the link's change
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
    WAIT(linked(), 15000);
    CHECK(!wuji_panel_rate(pick()));
    settle();
}
static void surveyTimeout() {                 // a survey that does not end: what waits is told, a still picture stops again, and it writes nothing when it goes on
    gText = sysctlRead;
    gAnimate = gLevels = false;
    gSurveyHangs = 180000000000;
    boot();
    CHECK(!wuji_panel_rate(60));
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
    if (asked) CHECK(!wuji_panel_rate(60));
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
    CHECK(!wuji_dpu_transfers() && !lk.ccMaps && !wuji_panel_rate(rnd(2) ? 120 : 60));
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
    WAIT(hw.ar == 0x80000002, 100);           // as there
    CHECK(near(transfers(200), 12));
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
    hw.blind = gSwitch <= 20 && rnd(2);       // or, if that counter says nothing, their period, for whoever is not held up all the time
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
static void offered() {gRates = 111; booted();}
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
    gRates = 111;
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
    WAIT(linked(), 15000);
    if (hz == 120) spend(2000000000); else stays(hz, 2500);
    CHECK(hw.rates == (hz == 120 ? "" : std::to_string(hz) + " "));
    done();
}
static void chosenUnsurveyed() {              // no survey, or one that takes too long: then it is over, and that is said
    gRates = 111;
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
    spend(1000000000);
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
    if (what == 3) {if (!stopping()) return; hw.lost = kStarts; goOn();}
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
    if (there) stays(hz, 1800); else if (rnd(2)) spend(rnd(1400) * 1000000ull); else (void)until([] {return rate().step == kRateFirst && gState->shut;}, 1500);   // on its way: a few ms, which it may miss
    if (rnd(3)) held(other);
    else {                                    // or it fails at once: that says nothing about the chosen one
        hw.mute = other;
        CHECK(!wuji_panel_rate(other));
        WAIT(rate().hz == other && rate().why == kWhyFrames, 3000);
        hw.mute = 0;
    }
    if (rnd(2)) choose(hz); else gBusy = hz != 165 && rnd(2);   // which would keep the clock for that one down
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
static void chosenPlugs() {                   // the external display comes while 165 is on its way and before its clock is: not now, but the choice stays
    offered();
    choose(165);
    WAIT(rate().step == kRateBase && rate().t0, 1500);
    gBusy = true;
    WAIT(idle() && rate().why == kWhyBusy, 2000);
    CHECK(home() && rate().keep == 165 && hw.rates.empty() && !cc.touched);
    gBusy = false;
    stays(165, 4000);
    done();
}
static void chosenPlugged() {                 // an external display is no reason against it: macOS paces its frames at the chosen rate already. But 165 needs its clock
    offered();
    const uint32_t hz = pick();
    const bool there = rnd(2);                // before it comes
    if (there) {choose(hz); stays(hz, 1800);}
    gBusy = true;
    choose(hz);
    if (hz == 165 && !there) {
        spend(rnd(9000) * 1000000ull);
        CHECK(home() && rate().keep == 165 && !gCommands && !cc.touched && idle());
        CHECK(sysctlRead().find("want=120 sent=120 good=120 panel=0 step=idle try=0 why=external-display ") == 0);
        gBusy = false;                        // and it goes there by itself then
        stays(hz, 4000);
        gBusy = true;
    }
    stays(hz, 1800);
    CHECK(ccKhz() == (hz == 165 ? 404400 : 337000));
    CHECK(wuji_panel_rate(hz) == EBUSY);
    gBusy = false;
    done();
    CHECK(ccKhz() == 337000 && !cc.top);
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
    for (gRates = 0; gRates < 128; ++gRates) for (unsigned k = 0; k < 9; ++k)   // and above 120 Hz not without 64
        CHECK(native_legacy_panel_rate(k) == (k < 4 && gRates & 32 && gRates >> k & 1 && (k != 1 && k != 2 ? true : gRates >> 6) ? kTimings[k].hz : 0));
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
    const uint32_t send = (uint32_t)(pictureNs() / 1000);
    CHECK(send == (hz == 165 ? 5529 : 6074));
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
    CHECK(p[4] <= p[0] / 2 + 1 && p[2] <= p[4] + 1);   // the first one may just have begun when it looks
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
    CHECK(wuji_mdp_clock(MdpExternal, 650001) == ERANGE && wuji_mdp_clock(MdpUsers, 0) == EINVAL);
    CHECK(!wuji_mdp_state() && !wuji_mdp_due() && !mdp && !cc.maps && !cc.touched && !cc.votes);
    CHECK(sysctlRead().find("mdp=") == std::string::npos);
    cc.cfg = cc.wanted = 0x100104;            // the boot loader has left more: that is enough as it is, and goes when nobody needs it
    CHECK(plug() && !wuji_mdp_clock(MdpExternal, 404000) && !cc.changes && cc.top && (wuji_mdp_state() & 0xffff) == 404);
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    gBusy = false;
    WAIT(ccKhz() == 337000 && !cc.top, 2300);
}
static void mdpExternal() {                   // for a while, by way of more and less; the picture goes on
    booted();
    if (rnd(2)) {CHECK(!wuji_panel_rate(rnd(2) ? 60 : 144)); spend(rnd(9000) * 1000000ull);}   // whatever is being tried or measured begins again or ends
    WAIT(plug(), 100);
    static const uint32_t kNeeds[] = {390000, 404000, 404400, 404401, 505500, 505501, 600000, 600001, 650000}, kGets[] = {404400, 404400, 404400, 505500, 505500, 600000, 600000, 650000, 650000};
    uint32_t has = 337000;
    for (unsigned n = 1 + rnd(3); n--;) {
        const unsigned k = rnd(9);
        const uint64_t from = gNow;
        CHECK(!wuji_mdp_clock(MdpExternal, kNeeds[k]));
        CHECK(gNow - from < (gSwitch ? 200000000 : 100000000));   // a look at the pace takes 60 ms
        has = kGets[k];                       // less, too, as long as nothing runs from it
        CHECK(ccKhz() == has && cc.top && !cc.updating);
        gStream = true;
        frame();
        CHECK(near(transfers(200), hw.hz / 5));   // macOS may pause, and after 250 ms they stand still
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
    CHECK(!wuji_mdp_due() && cc.changes == changes + (has < 600000) && !cc.sh && !cc.mc);
    gAnimate = false;                         // a still picture stops the transfers as ever
    done();
    CHECK(!gState->audit.sleeps && !rate().lost);
}
// An update has not ended for as long as the transfers may stand still for it: they go on, the voltage stays, and nothing is changed on this boot any more. khz: at least.
static void stuckMdp(uint32_t khz) {
    CHECK(mdp->stuck && cc.updating && cc.top && gState->rate.step == kRateIdle && !gState->shut && !gState->moving);
    CHECK(sysctlRead().find(" mdp=" + std::to_string(khz / 1000) + "/1/" + std::to_string(ETIMEDOUT)) != std::string::npos);
    const unsigned touched = cc.touched, votes = cc.votes, starts = hw.starts, guards = gGuards;
    frame();
    CHECK(near(transfers(100), 12));
    gBusy = true;
    CHECK(!wuji_mdp_clock(MdpExternal, 0) && !wuji_mdp_clock(MdpExternal, 337000));   // one that is content with the boot loader's goes on as ever
    CHECK(wuji_mdp_clock(MdpExternal, 404000) == ETIMEDOUT && wuji_mdp_clock(MdpExternal, 505500) == ETIMEDOUT && mdp->want[MdpExternal] == 337000);
    CHECK(near(transfers(100), 12) && hw.starts - starts < 3);   // nobody is stopped for that
    cc.given = true;
    cc.stuck = false;
    frame();
    WAIT((advance(), !cc.updating), 100);     // now it comes: both were enough for whoever had one
    gBusy = false;
    spend(2200000000);
    CHECK(cc.touched == touched && cc.votes == votes && cc.top && !wuji_mdp_due() && gGuards == guards);
    CHECK(wuji_mdp_clock(MdpPanel, 505500) == ETIMEDOUT && !mdp->want[MdpPanel] && cc.touched == touched && cc.votes == votes);
    if (rnd(2)) {CHECK(!sleepOnce()); WAIT(hw.lit && wuji_display_shown(), 2500);}
    done();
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
    const int err = what < 2 ? ETIMEDOUT : what == 2 ? EIO : what == 3 ? EBUSY : ENXIO;
    CHECK(wuji_mdp_clock(MdpExternal, 505500) == err);
    CHECK(ccKhz() == had && mdp->want[MdpExternal] == (more ? 404000 : 0) && !mdp->ask);
    if (what >= 3) CHECK(cc.votes == votes);
    CHECK(sysctlRead().find(" mdp=" + std::to_string(had / 1000) + (more || what == 1 ? "/1/" : "/0/") + std::to_string(err)) != std::string::npos);
    CHECK(near(transfers(500), hw.ar >> 31 ? 60 : 0));
    if (what == 1) {stuckMdp(had); return;}
    cc.updating = false;
    cc.wanted = cc.cfg;
    cc.stuck = cc.deaf = cc.off = cc.unlocked = false;
    cc.clean = true;
    spend(1000000);
    CHECK(!wuji_mdp_clock(MdpExternal, 505500) && ccKhz() == 505500 && cc.top);
    if (rnd(2)) {                             // nor back down: once is enough, and what it is then is looked at before it counts for anything
        const bool late = rnd(2);
        if (late) cc.stuck = true; else {cc.off = true; cc.clean = false;}
        CHECK(!wuji_mdp_clock(MdpExternal, 0));
        gBusy = false;
        spend(2200000000);
        const unsigned touched = cc.touched;
        spend(4500000000);
        CHECK(cc.touched == touched && cc.top && !wuji_mdp_due());
        if (late) {stuckMdp(337000); return;}
        cc.off = false;
        cc.clean = true;
        CHECK(ccKhz() == 505500);
        CHECK(plug() && !wuji_mdp_clock(MdpExternal, 404400) && ccKhz() == 404400);
    }
    cc.refuse = rnd(2) ? ETIMEDOUT : 0;       // the voltage stays up: no harm
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    gBusy = false;
    WAIT(ccKhz() == 337000, 2200);
    spend(200000000);
    CHECK(!wuji_mdp_due());
}
static void mdpHigh() {                       // the two highest: PLL0 goes up, or not, or it does not even come back
    quiet();
    CHECK(plug());
    static const uint32_t kHad[] = {0, 404000, 505500, 600000};
    const unsigned what = rnd(5), was = rnd(4);
    if (was) CHECK(!wuji_mdp_clock(MdpExternal, kHad[was]));
    const uint32_t had = ccKhz(), votes = cc.votes, level = cc.level;
    if (what < 2 && was != 3) {cc.refuse = rnd(2) ? ETIMEDOUT : EIO; cc.refuses = what ? "MC0" : "SH0";}
    const int refuse = cc.refuse;
    if (what == 2) cc.unheard = 1;
    if (what == 3) {cc.unheard = 9; cc.given = true;}
    const int e = wuji_mdp_clock(MdpExternal, 650000);
    CHECK(e == (refuse ? refuse : what == 2 ? EIO : what == 3 ? ETIMEDOUT : 0) && mdp->khz == ccKhz() && !cc.updating && cc.latch != 0x4000);
    CHECK(ccKhz() == (!e ? 650000 : what == 3 && was != 3 ? 337000 : had) && (cc.level == (e && what < 3 ? was == 3 ? 320 : level : 384)) && cc.sh == (ccKhz() > 505500 || what == 3) && cc.mc == cc.sh);   // as fast as before, but for the one that is stuck
    if (refuse) CHECK(cc.votes <= votes + 6 && !cc.relocks && mdp->want[MdpExternal] == kHad[was]);
    frame();
    CHECK(near(transfers(200), 24) && mdp->stuck == (what == 3));
    if (what == 3) {const unsigned n = cc.touched; CHECK(wuji_mdp_clock(MdpExternal, 650000) == ETIMEDOUT); gBusy = false; spend(3000000000); CHECK(cc.touched == n); done(); return;}
    choose(165);                              // the panel's own need is what it goes back to
    CHECK(!wuji_mdp_clock(MdpExternal, 650000) && ccKhz() == 650000 && !wuji_mdp_clock(MdpExternal, 0));
    gBusy = false;
    wuji_display_look();
    WAIT(ccKhz() < 600000 && !cc.sh && !cc.mc && !gState->moving, 3000);
    stays(165, 9000);
    CHECK(ccKhz() == 404400 && cc.level == UINT32_MAX);
    choose(120);
    WAIT(ccKhz() == 337000 && !cc.top, 9000);
    done();
}
static void mdpLate() {                       // T355's: an update that takes longer ends while the transfers still stand, up and down; one that takes too long is given up
    quiet();
    CHECK(plug());
    frame();
    const uint64_t takes = (1 + rnd(18)) * 1000000ull;
    const bool down = rnd(2);
    if (!down) cc.takes = takes;
    uint64_t from = gNow;
    CHECK(!wuji_mdp_clock(MdpExternal, 491400) && ccKhz() == 505500 && hw.ar >> 31 && !cc.updating);
    CHECK(gNow - from < (gSwitch ? 200000000 : 60000000));
    cc.takes = takes;
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    gBusy = false;
    frame();
    WAIT(ccKhz() == 337000 && !cc.top && !gState->moving, 2300);
    CHECK(hw.ar >> 31 && !mdp->stuck && !mdp->error);
    CHECK(plug());
    cc.takes = rnd(2) ? 25000000 : ~0ull - gNow - 1000000000;
    from = gNow;
    gAnimate = true;
    start([] {while (!gQuit) {if (gAnimate) frame(); spend(8333333);}});
    CHECK(wuji_mdp_clock(MdpExternal, 491400) == ETIMEDOUT && gNow - from < (gSwitch ? 250000000 : 80000000));
    CHECK(gNow - from >= 20000000 && hw.ar >> 31);
    cc.given = true;                          // T355's: it comes with the next transfer under way, and is no surprise: 337 MHz at least is all that is said
    CHECK(mdp->stuck && mdp->khz == 337000 && cc.top && near(transfers(100), 12) && !gCommands);
    CHECK(wuji_mdp_clock(MdpExternal, 491400) == ETIMEDOUT && !wuji_mdp_clock(MdpExternal, 337000));
    gBusy = false;
    done();
}
static void mdpEnds() {                       // it ends between any two of the looks at whether it has: it is there, or it is given up, and never something in between
    quiet();
    CHECK(plug());
    const unsigned down = gCase & 1, looks = 1990 + gCase / 2;
    if (down) CHECK(!wuji_mdp_clock(MdpExternal, 491400));
    frame();
    gText = nullptr;                          // which looks, too
    cc.takes = ~0ull / 2;
    cc.looks = looks;
    const int e = wuji_mdp_clock(MdpExternal, down ? 0 : 491400);
    if (down) {CHECK(!e); gBusy = false; frame(); WAIT(!wuji_mdp_due() && !gState->moving, 2300);}
    const bool there = !mdp->error;
    CHECK((down || e == mdp->error) && (there || mdp->error == ETIMEDOUT) && mdp->stuck == !there && mdp->khz == (there && !down ? 505500 : 337000));
    CHECK(there ? !cc.updating && ccKhz() == mdp->khz && cc.top == !down : cc.top);
    CHECK(there == (looks <= 2003));          // the 2002nd says whether it runs, the 2003rd belongs to the look at what it is
}
static void mdpLies() {                       // it is over and reads back as another one: back to where it was, which is known then, whichever way it went
    gRates = 111;
    quiet();
    CHECK(plug());
    const bool down = rnd(2);
    if (down) CHECK(!wuji_mdp_clock(MdpExternal, 491400) && ccKhz() == 505500);
    cc.lies = true;
    CHECK(wuji_mdp_clock(MdpExternal, down ? 0 : 491400) == (down ? 0 : EIO));
    if (down) {gBusy = false; wuji_display_look(); WAIT(!gState->moving && mdp->error == EIO, 3000);}
    CHECK(!cc.lies && !cc.lie && ccKhz() == (down ? 505500 : 337000) && mdp->khz == ccKhz() && cc.top == down && sysctlRead().find((down ? " mdp=505/1/" : " mdp=337/0/") + std::to_string(EIO)) != std::string::npos);
    gBusy = true;
    CHECK(!wuji_mdp_clock(MdpExternal, 337000));   // that much there is
    gStream = true;                           // and 165 needs more, which nobody gives it now
    choose(165);
    frame();
    spend(3000000000);
    CHECK(down ? rate().set == 165 : home() && sysctlRead().find(" why=external-display ") != std::string::npos);
    gStream = gBusy = false;
    wuji_display_look();
    if (rnd(2)) stays(165, 9000);
    done();
}
// Every way from one step to another, with the panel at 120 Hz or at 165, which takes the second one, and each thing that can go wrong on it, once or for good. What is said of
// the clock is so, and nothing that it takes is missing or left voted for; the built-in display goes on with what there is.
static constexpr unsigned kTable = 5 * 5 * 2 * 15;
static void mdpTable() {
    const int least = gCase / 25 % 2, from = gCase % 5, to = gCase / 5 % 5, how = gCase / 50;   // how: six votes, four things at the first step of the way, and at the second; that one, and the way back, too
    const bool vote = how < 6, second = how >= 10, twice = how == 14, two = steps[from].l != steps[to].l && steps[from].field != steps[to].field, up = to > from;
    const int a = second ? 0 : from, b = !second && two ? 0 : to, slow = a < b ? a : b, fast = a < b ? b : a;
    if (from < least || to < least || from == to || (second && !two) || (vote && (how < 2 ? steps[to].level <= steps[from].level : to < MdpWide))) return;
    gRates = 111;
    quiet();
    if (least) {choose(165); frame(); stays(165, 9000);}
    CHECK(plug());
    const auto ask = [](int i) {return wuji_mdp_clock(MdpExternal, steps[i].khz);};
    const auto votes = [](int i) {return cc.level == steps[i].level && cc.sh == (i >= MdpWide) && cc.mc == cc.sh && mdp->level == cc.level && mdp->voted == (cc.level != 0) && mdp->wide == cc.sh;};
    if (from > least) CHECK(!ask(from));
    CHECK(ccKhz() == steps[from].khz && (!from || votes(from)));
    cc.there = how & 1;
    cc.refuses = (const char *const[]) {"mmcx.lvl", "SH0", "MC0"}[vote ? how / 2 : 0];
    cc.refuse = !vote ? 0 : how & 1 ? ETIMEDOUT : EIO;
    cc.step = 0;
    cc.fails = vote ? 0 : 1 + second;
    cc.how = vote ? 0 : (steps[a].l != steps[b].l ? "uUnN" : "dDls")[twice ? 0 : (how - 6) % 4];
    cc.back = !twice ? 0 : cc.how == 'u' ? 'd' : 'u';
    const bool stuck = cc.how && strchr("UNs", cc.how);
    const bool anew = twice && least;           // too slow for 165 Hz: 120, with that another try, which does, and 165 again
    const int at = anew ? to : twice ? 0 : from, e = ask(to), error = anew ? 0 : stuck || (vote && how & 1) ? ETIMEDOUT : EIO;
    CHECK(e == (up ? error : 0) && mdp->error == error && !cc.refuse && (stuck || cc.step == (vote ? 0u : twice ? 5u + anew : second ? 4u : 2u)));
    CHECK(mdp->stuck == stuck && mdp->khz == steps[stuck ? slow : at].khz && (stuck ? ccKhz() == steps[slow].khz || ccKhz() == steps[fast].khz : ccKhz() == mdp->khz));
    CHECK(votes(stuck ? fast : at));
    cc.deaf = cc.lies = false;
    frame();
    const uint32_t hz = !least || (stuck && !slow) ? 120 : 165;
    if (anew || (least && hz == 120)) {WAIT(idle() && rate().set == hz && hw.hz == hz && !gState->shut, 5000); frame();}
    CHECK(near(transfers(200), hz / 5));
    const unsigned touched = cc.touched;      // it is pulled: what did not go up can go down, what did not go down has had its try
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    gBusy = false;
    if (anew || (up && !stuck && !twice)) {WAIT(ccKhz() == steps[least].khz && !wuji_mdp_due(), 3000); CHECK(votes(least) && (from == least || !mdp->error));}
    else {spend(3000000000); CHECK(cc.touched == touched && !wuji_mdp_due());}
}
static void mdpLost() {                       // T355's: the start of the transfers after the change gets lost, up or down: nobody hears of success before they go
    const bool down = rnd(2), still = rnd(2);
    const unsigned loses = (const unsigned[]) {1, kStarts - 1, kStarts, kStarts + 1, 2 * kStarts, 3 * kStarts - 1}[rnd(6)];
    gRates = (const uint32_t[]) {79, 15, 0}[rnd(3)];
    quiet();
    CHECK(plug());
    if (down) CHECK(!wuji_mdp_clock(MdpExternal, 491400) && ccKhz() == 505500 && cc.changes == 1);
    if (!still) {frame(); WAIT(hw.ar >> 31, 100);}   // or stillStep was just stopping them, and has seen it
    else {spend(1000000000); CHECK(!(hw.ar >> 31));}
    cc.loses = loses;
    if (down) {
        CHECK(!wuji_mdp_clock(MdpExternal, 0));
        gBusy = false;
        WAIT(ccKhz() == 337000 && !cc.top, 2300);
    } else {
        for (unsigned n = 0;; ++n) {
            const int e = wuji_mdp_clock(MdpExternal, 491400);
            if (!e) break;
            CHECK(e == EAGAIN && loses >= 2 * kStarts && n < 99 && !mdp->want[MdpExternal] && cc.top);
            CHECK(!wuji_mdp_clock(MdpExternal, 0));   // one that is content with the boot loader's need not wait
            if (rnd(2)) spend(rnd(300) * 1000000ull);
        }
        CHECK(hw.starts > cc.starts + loses && !gState->shut && ccKhz() == 505500 && mdp->want[MdpExternal] == 491400);
    }
    frame();
    WAIT(hw.ar >> 31 && !gState->shut && rate().step == kRateIdle && !gState->moving && hw.lit, 9000);
    CHECK(!hw.lost && cc.changes == 1u + down && transfers(50) > 3);
    CHECK((gCommands == 0) == (loses < kStarts) && gState->audit.sleeps == (loses >= 2 * kStarts));
    CHECK(home() && !rate().dead);
    gBusy = true;
    if (down) CHECK(!wuji_mdp_clock(MdpExternal, 491400));
    cc.loses = 2 * kStarts * rnd(2);           // and the next time: once more off and on, if need be
    const unsigned sleeps = gState->audit.sleeps + (cc.loses != 0);
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    gBusy = false;
    WAIT(ccKhz() == 337000 && !cc.top, 2300);
    frame();
    WAIT(hw.ar >> 31 && !gState->shut && rate().step == kRateIdle && !gState->moving && hw.lit, 9000);
    CHECK(gState->audit.sleeps == sleeps && home() && !rate().dead && transfers(50) > 3);
    done();
}
static void mdpHeld() {                       // it goes down as the machine goes to sleep: nothing starts the transfers any more
    quiet();
    CHECK(plug() && !wuji_mdp_clock(MdpExternal, 505500));
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    spend(1000000000);
    gBusy = false;
    const unsigned starts = hw.starts;
    const int e = wuji_display_sleep(1500);
    if (e) {CHECK(e == EAGAIN); done(); return;}   // it was just going down
    CHECK(hw.starts == starts && ccKhz() == 337000 && !cc.top && !(hw.ar >> 31));
    wuji_display_wake();
    WAIT(hw.lit && wuji_display_shown() && hw.ar >> 31, 2500);
    done();
}
static void mdpStarts() {                     // a new picture after a still one: its start may get lost altogether, and the next one makes up for it
    quiet();
    CHECK(plug() && !wuji_mdp_clock(MdpExternal, 505500));
    spend(1000000000);
    const unsigned starts = hw.starts;
    hw.lost = rnd(kStarts + 1);
    const bool all = hw.lost == kStarts;
    wuji_display_frame();                     // frame() starts them twice
    CHECK(hw.ar >> 31 == !all && !hw.lost);
    if (all) CHECK(!transfers(100) && hw.starts == starts + kStarts);
    frame();
    CHECK(hw.ar >> 31 && near(transfers(100), 12));
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    gBusy = false;
    done();
}
static void mdpCrosses() {                    // more is asked for just as it has gone down, before anybody was told: that is another question
    quiet();
    CHECK(plug() && !wuji_mdp_clock(MdpExternal, 505500) && !wuji_mdp_clock(MdpExternal, 0));
    static bool over;
    gStarts = [] {
        if (cc.changes < 2) return;
        gStarts = nullptr;
        gBusy = true;
        start([] {CHECK(!wuji_mdp_clock(MdpExternal, 505500) && ccKhz() == 505500 && mdp->want[MdpExternal] == 505500); over = true;});
        spend(1000000);
    };
    gBusy = false;
    WAIT(over, 5000);
    CHECK(cc.changes == 3);
    CHECK(!wuji_mdp_clock(MdpExternal, 0));
    gBusy = false;
    done();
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
    gAnimate = false;
    spend(20000000);
    sheng_display_standby_notify(true);       // dark again: more is refused, and what it has is not asked for twice
    WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 2500);
    CHECK(wuji_mdp_clock(MdpExternal, 505500) == EAGAIN && !wuji_mdp_clock(MdpExternal, 404000) && ccKhz() == 404400 && cc.changes == 1);
    lights();
    WAIT(hw.lit && wuji_display_shown(), 2500);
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
    WAIT(linked(), 15000);                     // the external display was in its way
    spend(2500000000);
    CHECK(plug() && !wuji_mdp_clock(MdpExternal, 404000) && !wuji_mdp_clock(MdpExternal, 0));   // the last answer was a yes
    gBusy = false;
    WAIT(ccKhz() == 337000 && !cc.top, 2300);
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
    CHECK(gState->shut && plug() && ccKhz() == 404400);
    const unsigned starts = hw.starts;
    CHECK(!wuji_mdp_clock(MdpExternal, 505500) && ccKhz() == 505500 && hw.starts == starts);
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
    CHECK(!wuji_mdp_clock(MdpPanel, 404000)); // a vote whose withdrawal gets no answer may hold: again and again until that has one
    cc.refuse = ETIMEDOUT;
    CHECK(!wuji_mdp_clock(MdpPanel, 0) && ccKhz() == 337000 && mdp->voted);
    CHECK(!wuji_mdp_clock(MdpPanel, 0) && !mdp->voted && ccKhz() == 337000);
}
static void mdpMany() {                       // an external display comes and goes while the rates change, the screen goes off and the machine sleeps
    offered();
    start([] {
        while (!gQuit) {
            spend(rnd(2000) * 1000000ull);
            if (!plug()) continue;
            const uint32_t need = rnd(3) ? 390000 + rnd(260000) : 0;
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
    choose(120);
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
    if (all) gRates = 111;
    booted();
    for (unsigned n = 5 + rnd(8); n--;) {
        if (all && rnd(2)) choose(kTimings[rnd(4)].hz);
        switch (rnd(9)) {
        case 0: hw.refuse = rnd(256); break;
        case 1: hw.garble = rnd(3); break;
        case 2: hw.lost = rnd(3) * kStarts; break;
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
// ---- the panel's link: each of its steps, all that fails in it, and who comes just then (work/t349/steps.md) ----
enum Comes {kNobody, kDark, kSleeps, kPlugs, kAsksBack, kChooses, kComers};
static struct {Comes who; unsigned step, round; bool back, came, over;} gCome;
static uint32_t seenLater(uint32_t at, uint32_t v) {
    if (at == 0x6b0) gUnseen = false;
    return at == 0x6b0 && bad(kUnlocked) ? 0x10 : at == 0x5e4 && bad(kDrift) ? v ^ 1 : v;
}
static bool lost() {return gState->lost;}
static uint32_t gGates;                       // the hardware's, as they were
// Whoever comes: nothing of it happens while the link is being changed, and all of it does after that.
static void comes() {
    CHECK(gState->moving && gState->shut && !lost());
    switch (gCome.who) {
    case kDark:
        sheng_display_standby_notify(true);
        WAIT(gState->state == SHENG_DISP_STATE_ASLEEP || lost(), 9000);
        if (!lost()) CHECK(!gState->moving && home() && !hw.on && !gStep);
        spend(rnd(1500) * 1000000ull);
        lights();
        break;
    case kSleeps: {
        CHECK(wuji_display_sleep(1500) == EAGAIN && !gState->held && !gState->frozen && !gState->inSystemSleep && !gState->check);
        int e = 0;
        WAIT(lost() || (!gState->moving && !(e = wuji_display_sleep(1500))), 20000);
        if (e) CHECK(lost());
        if (lost()) break;
        CHECK(home() && !hw.on && !(hw.ar >> 31) && !moving() && !gStep && gState->check);
        spend(rnd(500) * 1000000ull);
        gUnseen = true;
        wuji_display_wake();
        WAIT(hw.lit && wuji_display_shown() && !gUnseen, 2500);
        break;
    }
    case kPlugs:                                 // WujiDp.cpp's take: its word first, then the question; else once more a little later
        CHECK(!plug());
        WAIT(lost() || (spend(30000000), plug()), 20000);
        if (lost()) break;
        gStream = true;                          // from here on nobody touches the link (linkIdle)
        CHECK(!gState->moving && !gStep);
        spend(700000000);
        gStream = gBusy = false;
        break;
    case kAsksBack: CHECK(!wuji_panel_rate(gCome.back ? 1489 : 1160)); break;
    default: choose(144); CHECK(gState->moving);
    }
}
static void stepped() {
    if (gStep != gCome.step || gRound != gCome.round || gCome.came || !gCome.who) return;
    gCome.came = true;
    start([] {comes(); gCome.over = true;});
    spend(rnd(2) ? rnd(3000000) : 0);         // it has that long before the next thing is touched
}
static void comesAt(Comes who, unsigned step, unsigned round, bool back = false) {gCome = {who, step, round, back, false, false}; gStepped = stepped;}
// Whoever reads the panel's numbers from elsewhere, all the time.
static void readers() {
    start([] {
        uint32_t n = 0, was = 0;
        char row[256];
        while (!gQuit) {
            const uint32_t is = wuji_display_transfers();
            CHECK(is >= was);
            was = is;
            (void)wuji_display_lit(&n);
            CHECK(sheng_display_standby_diag_row(rnd(3), row, sizeof row));
            spend(rnd(3000000));
        }
    });
}
static void linkBoot() {gGates = lk.gate; gSwitch = gSwitch ? 20 : 0; gText = sysctlRead; gSeen = seenLater; gAnimate = gCome.who != kDark; boot(); readers();}
static bool over() {const Rate r = rate(); return lost() || (r.link && r.link == r.linkWant && !gState->moving && !gState->check && r.step == kRateIdle && r.id == r.doing);}
static bool lineHas(const char *text) {return sysctlRead().find(text) != std::string::npos;}
// The link works at neither rate: all doors are closed, at once, nobody waits, and nothing is touched any more.
static void gone() {
    WAIT(lost() && !gState->moving && !gState->frozen && (!gCome.came || gCome.over), 3000);
    CHECK(!gStep && !gGuard && !gTaken);
    const unsigned writes = lk.writes, starts = hw.starts, changes = cc.changes;
    gHandsOff = true;
    CHECK(gGate & kGateAsleep && (!(hw.ar >> 31) || lk.off || gBad == kUnlocked));   // whose clocks stand still sends nothing, and nobody may touch it to stop it
    for (unsigned n = 0; n < 2; ++n) {
        const uint64_t from = gNow;
        uint32_t offs;
        frame();
        CHECK(!wuji_display_on() && !wuji_display_lit(&offs) && !wuji_display_shown());
        CHECK(wuji_display_sleep(1500) == EAGAIN && !gState->held && !gState->frozen);
        for (const uint32_t hz : {120, 144, 165, 60, 1160, 1489}) CHECK(wuji_panel_rate(hz) == EIO);
        for (const int mode : {0, 1, 2}) CHECK(sheng_display_standby_control(1, mode) == -3);
        choose(kTimings[rnd(4)].hz);
        setLevel(gLevel = 1 + rnd(0xfff));
        CHECK(!plug());
        CHECK(gNow - from < 200000000);
        sheng_display_standby_notify(true);
        spend(1500000000);
        CHECK(lineHas("sent=0 good=0 panel=0 step=fault ") && lineHas(" why=link ") && lineHas(" link=lost "));
        sheng_display_standby_sleep_quiesce();
        sheng_display_standby_wake_async();
        lights();
        spend(3000000000);
        wuji_display_standby_hint(3, true);
        wuji_display_standby_hint(3, false);
        const int e = wuji_mdp_clock(MdpExternal, 404000);
        CHECK((e == EAGAIN || (!e && ccKhz() > 404000)) && cc.changes == changes);
    }
    CHECK(lk.writes == writes && hw.starts == starts && lost() && !gGuard && !gTaken);
}
// It is at this rate, the picture goes on at 120 Hz, or at the one chosen meanwhile, and it goes to the other rate by hand.
static void linkStands(uint32_t mbps) {
    WAIT(over() && (!gCome.came || gCome.over), 20000);
    CHECK(!lost() && !gStep && !gGuard && !gTaken && !gState->shut);
    CHECK(rate().link == mbps && linkMbps() == mbps && lk.gate == gGates);
    CHECK(lineHas(mbps == 1489 ? " link=1489 " : " link=1160 "));
    lights();
    if (gCome.came && gCome.who == kChooses) {
        if (mbps == 1489) stays(144, 9000); else {CHECK(rate().keep == 144 && lineHas(" why=link "));}
        choose(120);
        WAIT(idle() && rate().set == 120, 3000);
    }
    CHECK(home() && near(transfers(200), 24));
    if (mbps == 1160) CHECK(wuji_panel_rate(144) == ENOTSUP && wuji_panel_rate(165) == ENOTSUP);
}
static void byHand(uint32_t mbps) {           // whatever the last try left behind
    lk.fault = kFine;
    gBad = kGood;
    hw.dimmed = hw.lost = 0;
    gStepped = [] {};
    gCome.came = false;
    CHECK(!wuji_panel_rate(mbps));
    WAIT(over() && rate().link == mbps && linkMbps() == mbps, 9000);
}
static void atEnd() {
    if (rnd(4)) {const uint32_t to = rate().link == 1489 ? 1160 : 1489; byHand(to); linkStands(to); if (to == 1489) {const uint32_t hz = pick(); held(hz); CHECK(hw.hz == hz);}}
    settle();
}
static void linkSetUp() {lk.sleepy = gCase >> 1 & 1; lk.wipes = gCase >> 2 & 1; if (gCase & 1) lk.gate |= 0x2a0;}

constexpr unsigned kSteps = 13;
static void linkSteps() {                     // at each step, there and back, somebody comes: it goes on to its end, and then it is their turn
    const Comes who = (Comes)(gCase % kComers);
    const unsigned step = 1 + gCase / kComers % kSteps;
    const bool back = gCase / kComers / kSteps & 1;
    linkSetUp();
    lk.gate |= 0x2a0;                         // else there is no step 12
    if (!back) comesAt(who, step, 1);
    linkBoot();
    WAIT(over(), 40000);
    if (back) {
        if (who == kDark) gAnimate = false;
        comesAt(who, step, 1, true);
        CHECK(!wuji_panel_rate(1160));
        WAIT(gCome.came || !who, 9000);
    }
    CHECK(gCome.came == (who != kNobody));
    linkStands(back == (who == kAsksBack) ? 1489 : 1160);
    atEnd();
}
constexpr unsigned kFaultCases = kLeftCount * 3 * kComers;
static void linkFaults() {                    // each step fails, once, too late, or for good, and somebody comes at any step of it, on the way there or back
    const auto &row = kLeft[gCase % kLeftCount];
    const unsigned how = gCase / kLeftCount % 3;
    linkSetUp();
    lk.sleepy = lk.sleepy || row.fault == kByteForce || row.fault == kPixelForce;
    comesAt((Comes)(gCase / kLeftCount / 3 % kComers), 1 + rnd(kSteps), 1 + rnd(2));
    if (row.fault == kGateStays || row.fault == kGateBack) lk.gate |= 0x2a0;
    lk.fault = row.fault;
    lk.first = how == 2 ? ~0u : 1;
    lk.late = how == 1;
    linkBoot();
    WAIT(over(), 40000);
    CHECK(lk.met);
    const int left = how == 0 ? row.once : how == 1 ? row.late : row.always;
    if (left == EFAULT) {gone(); return;}
    const size_t first = gLog.find("1160 -> 1489 in ");
    const bool in = how == 1 && first != std::string::npos && gLog.compare(gLog.find(": ", first), 6, ": done") == 0;   // too late, and yet in time: whoever came was slower
    const bool there = (in || (left == 2 && how != 2)) && !(gCome.came && gCome.who == kAsksBack);   // a lane that stops a moment later is no fault
    linkStands(there ? 1489 : 1160);
    if (left == EIO && !in) CHECK(gLog.find("back to 1160: done") != std::string::npos);
    atEnd();
}
static void linkBad() {                       // it is changed, and the transfers over it are not right: back, once; and if they are not then either it is lost
    constexpr unsigned kinds = kBads + 2;     // kBads: the level does not get out, kBads + 1: the transfers do not start, kBads + 2: DSI0 stays busy after half of them
    const unsigned what = 1 + gCase % kinds;
    const bool both = gCase / kinds & 1 || what == kBads + 2;
    linkSetUp();
    comesAt((Comes)(gCase / kinds / 2 % kComers), 1 + rnd(kSteps), 1 + rnd(2));
    static unsigned kind;
    kind = what;
    gBadBoth = both;
    gStepped = [] {
        if (gStep == 13 && gRound == 1 && kind < kBads) gBad = (Bad)kind;
        if (gStep == 11 && gRound == 1) {if (kind == kBads) hw.dimmed = gBadBoth ? 2 : 1; if (kind == kBads + 1) hw.lost = gBadBoth ? ~0u : 99;}
        if (gStep == 13 && gRound == 1 && kind == kBads + 2) gBad = kHalf;
        if (gStep == 2 && gRound > 1 && kind == kBads + 2) gStuckDsi = true;
        if (gStep == 2 && gRound > 1 && kind == kBads + 1 && !gBadBoth) hw.lost = 0;
        stepped();
    };
    linkBoot();
    WAIT(over() && (gRound > 1 || what == kUnlocked), 40000);
    if (what == kUnlocked) {CHECK(gRound == 1); gone(); return;}   // no lock is no clock
    if (both && what != kSlow && what != kError && what != kApart) {gone(); return;}   // 1160 may be slow, nobody looks at its pace, and an error that stays says nothing more
    linkStands(1160);
    atEnd();
}
// The link's clocks stand still by themselves just before somebody looks whether they run: from then on nobody asks DSI0 or INTF1 anything, and it is lost.
constexpr unsigned kStopPlaces = 14, kStopWhats = 9;
static void linkStops() {
    static unsigned what, way, place, round;
    what = gCase / kStopPlaces % kStopWhats;  // lk.off's bit
    place = gCase % kStopPlaces;
    way = place < 6 ? place % 3 : (place - 6) % 4;   // 0 to 1489 after the boot, 1 back to 1160 by hand, 2 up again by hand, 3 back by itself
    place = place < 3 ? 0 : place < 6 ? 1 : place < 10 ? 2 : 3;   // when all is quiet, when it does not get quiet, while the transfers are counted again, after that
    round = way == 3 ? 2 : 1;
    linkSetUp();
    if (rnd(2)) comesAt((Comes)rnd(kComers), 1 + rnd(kSteps), 1 + rnd(2), way == 1);
    static bool armed;
    static void (*arms)();
    arms = [] {
        if (way == 3 && gStep == 13 && gRound == 1) gBad = kFew;
        if (place == 1 && gStep == 2) gStuckDsi = true;
        armed = gRound == round && gStep == (place < 2 ? 2 : 13);
        stepped();
    };
    linkBoot();
    if (way == 0 || way == 3) gStepped = arms;
    static unsigned looks;
    looks = rnd(2);                           // the first or the second look while they are counted
    gSeen = [](uint32_t at, uint32_t v) {
        v = seenLater(at, v);
        if (!armed || (at == 0x6b0) != (place != 3) || (place == 2 && looks && looks--)) return v;
        armed = false;
        lk.off = 1u << what;
        start([] {for (unsigned i = 0; i < 40; ++i) {setLevel(0x122 + i); spend(16000000);}});   // somebody dims it just then
        return v;
    };
    if (way == 1 || way == 2) {
        gCome.came = true;                    // not yet
        gStepped = [] {};
        WAIT(over() && rate().link == 1489, 40000);
        if (way == 2) byHand(1160);
        gCome.came = false;
        gStepped = arms;
        CHECK(!wuji_panel_rate(way == 1 ? 1160 : 1489));
    }
    WAIT(lk.off, 40000);
    gone();
    CHECK(gLog.find("the panel's link is LOST") != std::string::npos && linkMbps() == 0);
}
// What INTF1 swallows while it is busy, wherever the transfers are stopped and go on: a start, the tear effects' connection, or a start arrives as another
// one. Up to three times nobody notices; four times is one try that fails, and what comes then makes up for it.
constexpr unsigned kGoes = 17;
static bool whole() {advance(); return hw.sync == (0x180000 | countOf(hw.hz)) && hw.ar == 0x80000001;}
static void restores() {
    static unsigned place, kind, n;
    place = gCase % kGoes;
    kind = gCase / kGoes % 3;
    n = (const unsigned[]) {1, kStarts - 1, kStarts, kStarts + 1}[gCase / kGoes / 3 % 4];
    static void (*swallows)();
    swallows = [] {(kind == 0 ? hw.lost : kind == 1 ? hw.dropped : hw.bent) = n;};
    const bool all = n >= kStarts, link = place > 3 && place < 12, changes = place > 6 && place < 10;
    gRates = link || place == 16 ? 79 : (const uint32_t[]) {15, 0, 79}[rnd(place == 15 ? 2 : 3)];
    if (changes) {
        linkSetUp();
        gStepped = [] {
            if (place == 7 && gStep == 1) swallows();
            if (place == 9 && gStep == 13 && gRound == 1) {gBad = kFew; if (kind == 1) swallows();}
            if (place == 9 && gStep == 2 && gRound == 2 && kind != 1) swallows();
        };
        start([] {while (!gQuit) {if (gState && gState->lock && gAnimate) frame(); spend(8000000);}});   // they never stand still by themselves
        linkBoot();
        WAIT(over(), 40000);
        if (place == 8) {
            gStepped = [] {if (gStep == 1) swallows();};
            CHECK(rate().link == 1489 && !wuji_panel_rate(1160));
            WAIT(over() && gStep == 0 && gRound, 20000);
        }
        if (place == 9 && all) {gone(); return;}
        CHECK(gRound == (place == 9 || all ? 2 : 1));
        linkStands((place == 7) == !all ? 1489 : 1160);
        CHECK(!gState->audit.sleeps);
        gAnimate = false;
        done();
        return;
    }
    if (place == 16) swallows();
    quiet();
    if (place == 16 && kind == 1 && n == 1) CHECK(gLog.find(" us): intf1 60 transfers/s") != std::string::npos);   // what the survey puts back goes
    if (!link && place > 3 && place < 16) {   // it is read back from here on
        CHECK(plug() && !wuji_mdp_clock(MdpExternal, 491400) && !wuji_mdp_clock(MdpExternal, 0));
        gBusy = false;
        WAIT(ccKhz() == 337000 && !cc.top && !gState->moving, 2300);
    }
    if (place < 4) CHECK(plug());
    if (place == 1) CHECK(!wuji_mdp_clock(MdpExternal, 491400));
    frame();
    WAIT(hw.ar >> 31, 100);
    if (place < 16) {
        CHECK(whole());
        swallows();
    }
    const unsigned commands = gCommands, sleeps = gState->audit.sleeps;
    const auto ask = [] {int e; for (unsigned k = 0; (e = wuji_mdp_clock(MdpExternal, 491400)) == EAGAIN; ++k) {CHECK(k < 99); spend(20000000);} return e;};
    switch (place) {
    case 0: CHECK(!ask() && whole() && ccKhz() == 505500); break;
    case 1: CHECK(!wuji_mdp_clock(MdpExternal, 0)); gBusy = false; frame(); WAIT(ccKhz() == 337000 && !cc.top, 2300); break;
    case 2: {cc.refuse = ETIMEDOUT; const int e = ask(); CHECK(e == ETIMEDOUT || (all && !e && ccKhz() == 505500)); break;}   // nobody hears of it before they go, and until then it is asked again
    case 3: cc.deaf = true; CHECK(ask() == EIO && ccKhz() == 337000); cc.deaf = false; break;
    case 4:
        CHECK(!wuji_panel_rate(144));
        if (n == 1 || (!all && kind != 1)) {WAIT(rate().step == kRateHeld, 9000); CHECK(whole() && hw.hz == 144);} else {WAIT(idle(), 9000); CHECK(rate().why == (kind == 1 ? kWhyCount : kWhyResume));}   // the second one it swallows is the new count
        break;
    case 5:
        gStops = [] {gBusy = true;};
        CHECK(!wuji_panel_rate(144));
        WAIT(!gStops && idle(), 9000);
        CHECK(rate().why == kWhyBusy && hw.rates.empty());
        gBusy = false;
        break;
    case 6:
        spend(3000000000);
        CHECK(!(hw.ar >> 31) && !wuji_panel_rate(144));
        if (n >= kStarts + (kind == 1)) {WAIT(idle(), 9000); CHECK(rate().why == kWhyResume && (kind == 1 || gCommands == commands));} else {   // without the tear effects all of 120 goes first
            WAIT(rate().step == kRateHeld, 9000); CHECK(whole() && hw.hz == 144);}
        break;
    case 10:
        spend(3000000000);
        CHECK(!(hw.ar >> 31));
        gReading = !(kind == 1 && all);       // that one goes off and on first, which takes the turn itself
        CHECK(!wuji_panel_rate(1160));
        if (!gReading) {WAIT(over(), 9000); break;}
        WAIT(!gReading, 1000);
        CHECK(!plug() && gState->shut);
        gBusy = true;
        frame();
        CHECK(kind == 1 || !(hw.ar >> 31));   // without the tear effects all of 120 has gone first
        WAIT(!gState->moving, 1000);
        break;
    case 11: case 15:
        CHECK(!wuji_display_sleep(1500) && !(hw.ar >> 31));
        spend(rnd(500) * 1000000ull);
        wuji_display_wake();
        WAIT(hw.lit && wuji_display_shown() && !gState->check, 2500);
        break;
    case 12:
        spend(3000000000);
        CHECK(!(hw.ar >> 31));
        wuji_display_frame();                 // frame() starts them twice
        CHECK(whole() == !all);
        break;
    case 13:                                  // a picture comes while they are being stopped for the last one
        gStops = [] {wuji_display_frame();};
        WAIT(!gStops, 3000);
        spend(20000000);                      // the last one ends first
        CHECK(whole() == !all);
        break;
    case 14:
        wuji_idle = 7;
        sheng_display_standby_notify(true);
        WAIT(gState->state == SHENG_DISP_STATE_ASLEEP, 3000);
        sheng_display_standby_notify(false);
        WAIT(hw.lit && wuji_display_shown(), 2500);
        break;
    }
    if (!all && place != 4 && place != 6) {WAIT(whole(), 200); CHECK(gCommands == commands + (place == 10 && kind == 1 ? 2 : 0) && gState->audit.sleeps == sleeps + (place == 14 || place == 11 || place == 15));}
    WAIT(!gState->moving && !gState->shut, 9000);
    frame();
    WAIT(whole(), 200);
    CHECK(near(transfers(100), hw.hz / 10) && !hw.lost && !hw.dropped && !hw.bent && !rate().dead);
    if (place == 10) {gBusy = false; WAIT(over() && rate().link == 1160, 9000);}
    gBusy = false;
    if (place < 4) CHECK(!wuji_mdp_clock(MdpExternal, 0));
    done();
}
static void unsure() {                        // without the link and with the MDP clock as it was a start is written once, and what it goes on with is as before
    gRates = 15;
    quiet();
    if (gCase & 1) {                          // the tear effects are not connected while they go: that is no command mode, and nothing is sent
        frame();
        WAIT(hw.ar >> 31, 100);
        hw.sync &= ~(1u << 20);
        CHECK(!wuji_panel_rate(120));
        WAIT(idle(), 9000);
        CHECK(rate().why == kWhyState && !gCommands && !rate().good && !(hw.sync & 1u << 20));
        return;
    }
    gStops = [] {hw.dropped = 2;};            // the steps' own, and the new count's
    CHECK(!wuji_panel_rate(60));
    WAIT(idle() && !hw.dropped, 9000);
    CHECK(rate().why == kWhyCount && home());
    settle();
}
static void linkLater() {                     // not now: nothing is touched, and it goes there by itself as soon as it may
    const unsigned what = gCase % 14;
    linkSetUp();
    if (what == 11) {gReading = 1; start([] {WAIT(!gReading, 60000); gBusy = true;});}   // an external display takes the turn
    if (what == 0) gReading = 1 + rnd(3);
    if (what == 1 && gCase / 14 & 1) gGuardFails = 1;   // no watchdog: not even a look, and not by itself; or it is there for the look and not for the change
    else if (what == 1) gMayRead = [] {gGuardFails = !linkSeen(); return gGuard || linkSeen();};
    if (what == 2 && gCase / 14 & 1) gTakes = [] {if (gState->moving) {gTakes = nullptr; gBusy = true;}};   // while it waits for the census
    else if (what == 2) gBusy = true;
    if (what == 3) {gAnimate = false; start([] {WAIT(gState && gState->workerStarted, 9000); WAIT(wuji_dpu_survey == 2, 40000); sheng_display_standby_notify(true);});}
    if (what == 4) start([] {WAIT(gState && gState->workerStarted, 9000); CHECK(!sheng_display_standby_control(1, 1));});
    if (what == 5 && gCase / 14 & 1) gReading = 9;   // and the screen goes off while it waits for that, in vain or not
    else if (what == 5) gTakes = [] {if (gState->moving) {gTakes = nullptr; gAnimate = false; start([] {sheng_display_standby_notify(true);}); spend(3000000);}};
    if (what == 6) gCtrl = 0;
    if (what == 7) gStepped = [] {if (gStep == 13) gHog = 60;};                      // the looks at the pace are held up twice: a third time
    if (what == 10) gStepped = [] {if (gStep == 13) gHog = ~0u;};                    // all of them are: that is no yes to the new rate, and no no to the old one
    if (what == 8) gStepped = [] {gStuckDsi = gStep == 2;};                          // DSI0 stays busy: nothing of the clocks is touched, and all of 120 Hz goes out once more
    if (what == 12) gStepped = [] {if (gStep == 1) hw.stuck = gNow + 150000000;};     // a transfer does not end in time: the same, behind the panel's off and on
    if (what == 13) gStepped = [] {if (gStep == 13 && gRound == 1) gReplay = [](uint32_t off, uint32_t *v) {*v = 2560; return off == 0x2b0 && hw.ar >> 31;}; else gReplay = nullptr;};   // no picture is seen going out
    linkBoot();
    if (what == 3 || what == 5) gAnimate = false;
    WAIT(wuji_dpu_survey == 2, 40000);
    if (what == 0) {WAIT(over(), 20000); CHECK(!gReading);}
    if (what == 1) {
        const bool seen = !(gCase / 14 & 1);
        WAIT(seen ? over() : !rate().linkWant && !gState->moving, 9000);
        CHECK(gGuards == seen && !gGuardFails && !lk.writes && !gCommands && rate().link == (seen ? 1160 : 0) && rate().linkWant == rate().link && !rate().good);
        CHECK(seen || (!lk.phyMaps && !lk.ccMaps && lineHas(" link=unread ")));
        spend(9000000000);
        CHECK(gGuards == seen && home() && wuji_panel_rate(144) == ENOTSUP);
        lights();
        held(60);
        CHECK(!wuji_panel_rate(120));
        WAIT(idle(), 9000);
        byHand(1489);
    }
    if (what == 7) {WAIT(over(), 9000); CHECK(!gHog && gRound == 1);}
    if (what == 8 || what == 12) {
        WAIT(over(), 9000);
        CHECK(!lk.writes && rate().link == 1160 && gCommands == 2 && rate().good == 120 && home());
        gStuckDsi = false;
        gStepped = [] {};
        byHand(1489);
    }
    if (what == 10 || what == 13) {
        WAIT(over(), 9000);
        CHECK(gRound == 2 && (gHog || what == 13));
        gHog = 0;
        linkStands(1160);
        byHand(1489);
    }
    if (what == 9) {                          // by hand, with a still picture; an external display takes the turn, and the frame that comes meanwhile is shown
        WAIT(over(), 9000);
        gAnimate = false;
        spend(3000000000);
        WAIT(!(hw.ar >> 31), 3000);
        gReading = 1;
        CHECK(!wuji_panel_rate(1160));
        WAIT(!gReading, 1000);
        CHECK(!plug() && gState->shut);
        gBusy = true;
        frame();
        CHECK(!(hw.ar >> 31));
        WAIT(!gState->moving, 1000);
        spend(20000000);
        CHECK(near(transfers(100), 12) && rate().link == 1489);
        gBusy = false;
        WAIT(over() && rate().link == 1160, 9000);
        byHand(1489);
    }
    if (what == 11) {                         // it is unplugged with a still picture, and the turn does not come at once: the frame that comes meanwhile is shown all the same
        WAIT(gBusy, 9000);
        gAnimate = false;
        spend(3000000000);
        WAIT(!(hw.ar >> 31), 3000);
        CHECK(rate().link == 1160 && rate().linkWant == 1489 && !lk.writes);
        spend(200000000);
        gReading = 2;
        gBusy = false;
        WAIT(gReading == 1, 3000);
        frame();
        CHECK(gState->shut && !(hw.ar >> 31));
        WAIT(!gReading, 600);
        CHECK(hw.ar >> 31);
        WAIT(over(), 9000);
        gAnimate = true;
    }
    if (what > 1 && what < 7) {
        if (what == 5) {WAIT(gReading < 9 && !gTakes, 9000); gAnimate = false; sheng_display_standby_notify(true);}
        spend(6000000000);
        CHECK(!lk.writes && gGuards == (rate().link != 0) && !gGuard && home() && rate().linkWant == 1489 && rate().link != 1489);
        CHECK(wuji_panel_rate(144) == (what == 2 ? EBUSY : what == 4 ? ENXIO : EAGAIN));
        gReading = 0;
        if (what == 2) {gAnimate = false; spend(3000000000); WAIT(!(hw.ar >> 31), 3000);}
        gBusy = false;
        if (what == 2 && !rate().link) {WAIT(gState->moving, 3000); frame(); CHECK(hw.ar >> 31 && !rate().link);}   // the first look takes more than a second, and stops nothing
        gCtrl = 5;
        if (what == 4) CHECK(!sheng_display_standby_control(1, 2));
        lights();
        WAIT(over(), 9000);
    }
    linkStands(1489);
    atEnd();
}
static void linkHand() {                      // from a rate above 120 by hand: that one ends first, clock and all, and is back with the link, if macOS wants it
    const uint32_t hz = (const uint32_t[]) {144, 165, 60}[gCase % 3];   // 60 is well at either
    const bool chosen = gCase / 3 & 1, soon = gCase / 6 & 1;
    gRates = 111;
    linkSetUp();
    linkBoot();
    WAIT(over(), 40000);
    if (chosen) {choose(hz); if (soon) spend(rnd(900) * 1000000ull); else stays(hz, 3000);} else if (soon) {CHECK(!wuji_panel_rate(hz)); spend(rnd(3000) * 1000000ull);} else held(hz);
    CHECK(!wuji_panel_rate(1160));
    if (hz != 60) CHECK(wuji_panel_rate(hz) == ENOTSUP);   // from now on, not from when it is there
    WAIT(over() && rate().link == 1160, 9000);
    if (chosen && hz == 60) {stays(60, 9000); CHECK(!wuji_panel_rate(1489)); WAIT(over() && rate().link == 1489, 9000); stays(60, 9000); done(); return;}
    CHECK(linkMbps() == 1160 && home() && ccKhz() == 337000 && !cc.top && !lost());
    spend(3000000000);
    CHECK(home() && rate().link == 1160 && lineHas(chosen ? " why=link " : " why=none "));
    CHECK(!wuji_panel_rate(1489));
    if (rnd(2) && hz != 60) CHECK(wuji_panel_rate(hz) == EAGAIN);
    WAIT(over() && rate().link == 1489, 9000);
    if (chosen) stays(hz, 9000); else {spend(3000000000); CHECK(home());}
    done();
}
static void linkLooks() {                     // what is there after the machine's sleep is not what was there before it, or it is; and a boot that is at neither rate
    const unsigned what = gCase % 10;
    const bool slow = gCase / 10 & 1;
    linkSetUp();
    if (what == 9) {                          // something else has changed it just before the first write: hands off, and 120 Hz as ever
        static unsigned had;
        static bool whole;                    // all of it: that is the other rate
        whole = gCase / 20 & 1;
        if (slow) {linkBoot(); WAIT(over(), 40000);}
        gStepped = [] {if (gStep == 2) {if (whole) {memcpy(lk.phy, linkColumn() == 1489 ? gBoot : gFast, sizeof lk.phy); lk.lock = 0;} else lk.phy[0x5e4 / 4] ^= 1; had = lk.writes; gStepped = [] {};}};
        if (!slow) linkBoot(); else CHECK(!wuji_panel_rate(1160));
        WAIT(rate().link == 1 && over(), 40000);
        spend(5000000000);
        CHECK(lk.writes == had && !gStep && !gGuard && !gTaken && !lost() && lineHas(" link=none ") && home() && rate().good == 120);
        CHECK(wuji_panel_rate(1489) == ENXIO && wuji_panel_rate(144) == ENOTSUP);
        lights();
        spend(rnd(100000000));
        CHECK(transfers(1000) > 60);          // macOS stands still for a while now and then
        return;
    }
    if (what == 8) {                          // no write, no rate above 120, and the others as ever
        lk.phy[0x5e4 / 4] ^= 1;
        linkBoot();
        WAIT(rate().link == 1 && !gState->moving, 40000);
        spend(5000000000);
        CHECK(!lk.writes && gGuards == 1 && !gGuard && lineHas(" link=none ") && home());
        CHECK(wuji_panel_rate(1489) == ENXIO && wuji_panel_rate(1160) == ENXIO && wuji_panel_rate(144) == ENOTSUP);
        held(60);
        CHECK(!wuji_panel_rate(120));
        WAIT(idle(), 9000);
        CHECK(!sleepOnce());                  // and nothing to compare it with
        WAIT(hw.lit && wuji_display_shown() && home(), 2500);
        CHECK(!lost() && !lk.writes);
        return;
    }
    linkBoot();
    WAIT(over(), 40000);
    if (slow) byHand(1160);
    const uint32_t mbps = slow ? 1160 : 1489;
    CHECK(!wuji_display_sleep(1500) && gState->check);
    if (what > 1) CHECK(!lost());
    spend(rnd(3000) * 1000000ull);
    gUnseen = true;
    (void)wuji_display_transfers();           // somebody asks before anybody has looked
    CHECK(!wuji_display_on());
    const unsigned maps = lk.ccMaps;
    switch (what) {
    case 0: case 1: break;                    // as it was
    case 2: lk.phy[0x748 / 4] ^= 0x10; break;
    case 3: memcpy(lk.phy, slow ? gFast : gBoot, sizeof lk.phy); lk.lock = 0; break;   // the other rate's
    case 4: lk.lock = ~0ull; break;
    case 5: memset(lk.phy, 0, sizeof lk.phy); break;
    case 6: lk.branch[rnd(3)].on = false; break;
    case 7: lk.root[rnd(2)].updating = true; for (auto &r : lk.root) r.ends = ~0ull; break;
    }
    if (what == 1) {                          // it sleeps again before anybody has looked, or while somebody does
        static bool looks;
        looks = rnd(2);
        if (looks) gSeen = [](uint32_t at, uint32_t v) {looks = false; gSeen = seenLater; spend(3000000); return seenLater(at, v);};
        wuji_display_wake();
        if (looks) WAIT(!looks, 2500); else spend(rnd(400000));
        int e = 0;
        WAIT(!(e = wuji_display_sleep(1500)), 9000);
        gUnseen = true;
        spend(300000000);
        CHECK(gState->check);
    }
    if (rnd(2)) {wuji_display_wake(); if (rnd(2)) sheng_display_standby_notify(true);} else {wuji_display_wake(); frame();}
    if (what > 1) {gone(); CHECK(!gSending && lk.ccMaps == maps); return;}
    lights();
    WAIT(hw.lit && wuji_display_shown() && !gUnseen && !gState->check, 2500);
    linkStands(mbps);
    atEnd();
}
static void linkAwake() {                     // the machine does not get to sleep, for an external display that does not stop: the panel has stayed on, and what came meanwhile is shown
    linkSetUp();
    linkBoot();
    WAIT(over(), 40000);
    gAnimate = false;
    spend(3000000000);
    WAIT(!(hw.ar >> 31), 3000);
    gHangs = true;
    CHECK(wuji_display_sleep(1500) == ETIMEDOUT && gState->check && hw.lit);
    wuji_display_frame();
    CHECK(!(hw.ar >> 31));                    // not before somebody has looked at the link
    wuji_display_wake();
    gHangs = false;
    WAIT(!gState->check, 4500);               // it still waits for that display
    WAIT(hw.ar >> 31, 100);
    lights();
    linkStands(1489);
    atEnd();
}
static void withoutLink() {                     // without 64 nobody looks at the link, whatever else happens
    gRates = (const uint32_t[]) {0, 1, 9, 15, 47}[gCase % 5];
    gNoRates = !gRates;
    booted();
    readers();
    CHECK(wuji_panel_rate(144) == ENOTSUP && wuji_panel_rate(165) == ENOTSUP && wuji_panel_rate(1160) == ENOTSUP && wuji_panel_rate(1489) == ENOTSUP);
    for (unsigned n = 0; n < 4; ++n) CHECK(native_legacy_panel_rate(n) == (gRates == 47 && kTimings[n].hz <= 120 ? kTimings[n].hz : 0));
    if (gRates & 8) held(60); else CHECK(wuji_panel_rate(60) == ENOTSUP);
    choose(kTimings[rnd(4)].hz);
    spend(3000000000);
    CHECK(hw.hz <= 120);
    choose(120);
    CHECK(!wuji_panel_rate(120));
    WAIT(idle(), 9000);
    CHECK(!sleepOnce());
    settle();
    CHECK(!lk.ccMaps && !lk.phyMaps && !cc.maps && !gGuards && !rate().link && !lineHas("link=") && !lineHas("mdp="));
}
static void linkOnly() {                      // 64 alone: the link, and no rate
    gRates = 64;
    linkSetUp();
    linkBoot();
    linkStands(1489);
    CHECK(wuji_panel_rate(144) == ENOTSUP && wuji_panel_rate(165) == ENOTSUP && wuji_panel_rate(60) == ENOTSUP && !native_legacy_panel_rate(0) && !native_legacy_panel_rate(1));
    byHand(1160);
    linkStands(1160);
    byHand(1489);
    settle();
    CHECK(hw.rates.empty() && !cc.changes);
}
static void linkMany() {                      // whatever comes and whatever fails, in whatever order: it is right in the end, or lost and says so
    gRates = 111;
    linkSetUp();
    gSeen = seenLater;
    const bool fails = rnd(3);
    booted();
    readers();
    for (unsigned n = 8 + rnd(12); n-- && !lost();) {
        if (fails && !rnd(3)) {lk.fault = (LinkFault)(1 + rnd(kLinkFaults - 1)); lk.met = 0; lk.first = 1 + rnd(3); lk.late = rnd(2);} else if (!rnd(3)) lk.fault = kFine;
        const unsigned what = rnd(9);
        if (what < 3) {const int e = wuji_panel_rate(rnd(2) ? 1489 : 1160); CHECK(!e || e == EAGAIN || e == EBUSY || (e == EIO && lost()));}
        else if (what == 3) {const int e = wuji_panel_rate(kTimings[rnd(4)].hz); CHECK(!e || e == EAGAIN || e == EBUSY || e == ENOTSUP || (e == EIO && lost()));}
        else if (what == 4) choose(kTimings[rnd(4)].hz);
        else if (what == 5) {gAnimate = false; spend(rnd(10000000)); sheng_display_standby_notify(true); spend(rnd(2500) * 1000000ull); lights();}
        else if (what == 6) {
            const int e = wuji_display_sleep(1500);
            if (!e) {spend(rnd(500) * 1000000ull); gUnseen = rate().link > 1; wuji_display_wake();} else {CHECK(e == EAGAIN); CHECK(lost() || !gState->held);}
        } else if (what == 7) {if (plug()) {gStream = true; spend(rnd(900) * 1000000ull); gStream = false;} gBusy = false;}
        else (void)wuji_mdp_clock(MdpExternal, rnd(2) ? 404000 : 0);
        spend(rnd(rnd(3) ? 300 : 4000) * 1000000ull);
    }
    lk.fault = kFine;
    (void)wuji_mdp_clock(MdpExternal, 0);
    lights();
    choose(120);
    WAIT(lost() || (over() && idle()), 40000);
    if (lost()) {CHECK(fails); gone(); return;}
    WAIT(home() && !gStep, 9000);
    if (rate().good != 120) {CHECK(!wuji_panel_rate(120)); WAIT(idle(), 9000);}
    settle();
    CHECK(gState->audit.dcs_tx_fail == 0 && gState->state == SHENG_DISP_STATE_AWAKE);
}
// ---- what waits longer in the dark (WujiIdle.h) ----
static uint64_t gLight[33], gTurn;            // when the light, or the switch, last ended it, for each bit; and when either changed at all
static bool gWasDark[33];
static uint32_t gNaps[3][5];                  // for each of the three below: lit, dark to its end, ended early, begun lit and ended dark, the switch off in the dark
static bool isDark(int bit) {return (wuji_display_turns & 1) && (wuji_idle & bit);}
static void told() {gTurn = gNow; for (int bit : {16, 32}) {const bool now = isDark(bit); if (gWasDark[bit] && !now) gLight[bit] = gNow; gWasDark[bit] = now;}}
static void naps() {                          // three waits of different length, while the screen goes dark and light in every way and the switch is written
    const uint64_t late = gSwitch ? 80000000 : 0;    // how long a thread may stand still between two places
    gStall = 4;
    gText = sysctlRead;
    CHECK(wuji_idle == 54 && !wuji_dark(16) && !wuji_dark(32));
    boot();
    gTold = told;
    static const struct {int bit; unsigned lit, dark;} kNaps[] = {{16, 16, 100}, {32, 250, 1000}, {0, 1, 50}};
    for (unsigned i = 0; i < 3; ++i) start([i, late] {
        const auto [bit, lit, dark] = kNaps[i];
        while (!gQuit) {
            const uint64_t from = gNow;
            const bool was = isDark(bit), off = !was && (wuji_display_turns & 1) && bit;
            wuji_nap(bit, lit, dark);
            const uint64_t took = gNow - from;
            const bool now = isDark(bit), ended = bit && gLight[bit] >= from, turned = gTurn >= from;      // a change that leaves it dark only gives a look too many
            CHECK(took >= lit * 1000000ull || turned);                                              // never shorter than while it is lit, but for the light
            CHECK(took <= dark * 1000000ull + late);
            if (!was && !now && !turned) CHECK(took <= lit * 1000000ull + late);                     // lit all the time: as before
            if (was && now && !turned) CHECK(took >= dark * 1000000ull);                             // dark all the time
            if (ended && !now) CHECK(gNow - gLight[bit] <= lit * 1000000ull + late);                // light: over at once, or, begun in it, after a lit wait
            if (ended && !now && was && !gSwitch) CHECK(gNow == gLight[bit]);
            for (int b = 1; b < 64; b <<= 1) CHECK(wuji_dark(b) == isDark(b));
            ++gNaps[i][off ? 4 : !was && now ? 3 : ended ? 2 : was ? 1 : 0];
        }
    });
    for (unsigned n = 60; n--;) {
        const uint32_t looks = gLooks;
        const bool dark = wuji_display_turns & 1;
        switch (rnd(6)) {
        case 0: gAnimate = false; sheng_display_standby_notify(true); break;
        case 1: lights(); break;
        case 2: wuji_display_standby_hint(2, true); break;
        case 3: wuji_display_standby_hint(2, false); lights(); break;
        case 4: wuji_idle = (const int32_t[]) {54, 54, 22, 38, 6}[rnd(5)]; wuji_idle_look(); break;  // BootDiagExport.c wuji_idle_switch
        case 5: if (!wuji_display_sleep(1500)) spend(rnd(2000) * 1000000ull); wuji_display_wake(); lights(); break;
        }
        if (dark != (wuji_display_turns & 1)) CHECK(gLooks > looks);
        spend(rnd(rnd(3) ? 300 : 4000) * 1000000ull);
    }
    gQuit = true;
    if (getenv("HITS")) for (unsigned i = 0; i < 3; ++i) printf("HITS %u %u %u %u %u %u\n", kNaps[i].bit, gNaps[i][0], gNaps[i][1], gNaps[i][2], gNaps[i][3], gNaps[i][4]);
    fflush(stdout);
}
static const struct {const char *name; void (*run)(); unsigned cases = 0;} kScenarios[] = {   // cases: so many seeds at least
#define S(f) {#f, f}
    S(trial), S(again), S(survey), S(baseline), S(noBaseline), S(badBaseline), S(darkens), S(levels), S(prompt), S(races), S(numbers), S(sleeps), S(relights), S(changes), S(stops), S(refused), S(refusedTwice), S(neverStill), S(garbled), S(garbledForGood), S(dsiOff), S(lateFrame), S(drifts),
    S(lostResume), S(badWakeCycle), S(badWakeDark), S(badCount), S(latePlug), S(earlyOff), S(levelRace), S(lightTimeout), S(surveySleep), S(surveyTimeout), S(manual120),
    S(failBack), S(absentFlag), S(lifetime), S(half), S(badWakeIdle), S(passiveLost), S(surveyLate), S(zeroCached), S(toler), S(offFailures), S(offers), S(chosen), S(chosenEarly), S(chosenUnsurveyed), S(chosenBriefly), S(chosenBack),
    S(chosenDark), S(chosenSleep), S(chosenFails), S(chosenTrial), S(chosenRaces), S(chosenPlugged), S(chosenPlugs), S(chosenDeaf), S(chosenDead), S(chosenMany), S(switchPending),
    S(surveyWrites), S(noIntf1), S(blind), S(lateLevel), S(lostAsleep), S(torch), S(chaos), S(paceReplay), S(pace), S(mdpNever), S(mdpExternal), S(mdpHigh), {"mdpTable", mdpTable, kTable}, S(mdpFails), S(mdpLate), {"mdpEnds", mdpEnds, 50}, S(mdpLies), S(mdpLost), S(mdpHeld), S(mdpStarts), S(mdpCrosses), S(mdpNotNow), S(mdpFrame), S(mdpAgain), S(mdpShut), S(mdpPanel), S(mdpMany),
    S(wrongNumber), S(deafOnce), S(deafForGood), S(cannotGoOff), S(doors), S(plugged), S(texts), S(many),
    {"linkSteps", linkSteps, 2 * kSteps * kComers}, {"linkFaults", linkFaults, kFaultCases}, {"linkBad", linkBad, 2 * (kBads + 2) * kComers}, {"linkStops", linkStops, kStopPlaces * kStopWhats}, {"restores", restores, kGoes * 3 * 4}, {"unsure", unsure, 2}, {"linkLater", linkLater, 28}, {"linkHand", linkHand, 24}, {"linkLooks", linkLooks, 40},
    S(linkAwake), S(withoutLink), S(linkOnly), S(linkMany), {"naps", naps, 200},
};
#else
struct {const char *name; void (*run)(); unsigned cases;} kScenarios[] = {{"", nullptr, 0}};
static unsigned gCase;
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
#ifndef OLD
    noteGoal(gLevel);   // the 0x400 already on the panel at the start of each scenario
    linkLoad(REF);
    linkReset();
    gMayRead = [] {return gGuard || linkSeen();};
    gUnknown = [] {return gState && gState->shut;};
#endif
    if (argc >= 2 && !strcmp(argv[1], "trace")) {trace(argc > 2 ? argv[2] : nullptr); return 0;}
    if (argc == 2) {for (auto &s : kScenarios) puts(s.name); return 0;}
    if (argc < 3) return 2;
    for (auto &s : kScenarios) if (!strcmp(s.name, argv[1])) {
        const unsigned from = argc > 3 ? (unsigned)atoi(argv[3]) : 1, n = std::max((unsigned)atoi(argv[2]), argc > 3 ? 0 : s.cases);
        for (unsigned seed = from; seed < from + n; ++seed) {
            const pid_t child = fork();
            if (!child) {
                alarm(20);
                gSeed = seed * 2654435761u | 1u;
                for (int k = 0; k < 8; ++k) (void)rnd(2);
                gSwitch = (const unsigned[]) {0, 20, 200, 700}[seed % 4];
                gNow += rnd(20000000);
                gCase = seed - 1;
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
