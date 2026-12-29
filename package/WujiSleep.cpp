// SPDX-License-Identifier: BSD-2-Clause-Patent
// The whole machine's timed sleep: kern.wuji_sleep, only with the boot-arg wuji-sleep=1 or 2. "N" (5..7200) puts the system to sleep for N
// seconds; the hypervisor's timer wakes it. "hang" is the same sleep, 10 s of it, without that timer: does the hypervisor's watchdog still end
// it, when no core runs? The power key ends a sleep as well. "key 1" or "key 2" (2 from the start with wuji-sleep=2): the machine sleeps by itself once the
// display is dark (autoSleep), until the key is pressed or kAutoS is over (kLowS with little charge), and then again; with 1 the computer has to confirm
// each round like any other, with 2 the round does so itself, for a tablet in use has no computer beside it. "key 3" only says when it would. "key 0": never.
// "try N SECONDS" is "key N SECONDS" for kTries rounds and kTryS besides, whatever becomes of the computer, which may read along; then it is "key 0".
// The rules are WujiSleepCore.h's; this file is who calls whom.
//   the sysctl's writer     checks that nothing needs the machine, arms the reset (BR_GUARD_SLEEP), hands the request to the root domain
//   sleepWake               the root domain's last word to kernel clients: answered once the worker has stopped the drivers
//   the worker              stops the drivers one after the other, starts them again, looks whether each one works. The only thread that
//                           does either, so the two can never overlap
//   pmHook                  xnu patch macos-0095, on the power manager's work loop. Enter: programs are suspended, all cores still run:
//                           the last looks and the disk; its 0 leaves the cores alone and goes through the wake as it is
//   waitBegins/Tick/Ends    ArmCpu's board calls: the boot core with interrupts off and no other core running: no lock, no log
// kern.wuji_deep is such a round too, with the depth its writer asks for: at the places WujiDeepComponent.h lists it goes through WujiDeep.cpp.
// Every failure before the cores stop starts the drivers again. What cannot be trusted afterwards (a core, the interrupt enables, the disk, the
// signals between the cores) stops the watchdog's pings: the hypervisor resets the tablet 30 s later.
// From before the first driver stops until the disk is back and resume calls have returned, or everything is after a round given up, a shutdown waits (wuji_sleep_own):
// 20 s, then it asks for a reset instead (macos-0095).
// One round owns the machine from the request until everything is known to be back and none of its threads is left (wuji_sleep_hold): until then
// no other round begins, and the drivers refuse to start what the sleep does not stop. The reset armed at the start is only ever shortened. It is
// taken away in two places, both under the lock and before the round is over: when the cores never stopped and everything is back, and by "ok"
// from the computer with the number this file prints after the wake. Anything else is Failed, and the reset comes.
#ifdef WUJI_SLEEP_HOST_TEST
#include "fake.h"
#else
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/random.h>
#include "WujiLog.h"
#endif
#include "BootResetCore.h"
#include "Sm8850Platform/Sm8850Rpmh.h"
#include "WujiDeepComponent.h"
#include "WujiDp.h"
#include "WujiPmicGlink.h"
#include "WujiSleep.h"
#include "WujiSleepCore.h"
#include "WujiSns.h"
#include "WujiUsbCdc.h"
// A kernel that writes an image and turns itself off, or whose sleep path is a stub, must not come out of the build.
#if !CONFIG_SLEEP || HIBERNATION
#error "the timed sleep needs CONFIG_SLEEP=1 and HIBERNATION=0"
#endif

// ArmCpuSleep.h's layout, declared here: the board does not build against the driver's headers (as ShengSleep.cpp).
struct armcpu_sleep_board {
    void (*prepare)(void);
    int (*should_wake)(uint32_t intid);
    void (*restore)(void);
    const uint32_t *wake_spis;
    uint32_t wake_spi_count;
    void (*tick)(void);
    uint32_t tick_s;
};
struct armcpu_sleep_stats {
    uint32_t phase, entries, spurious, last_intid, last_reason, cpu_off_failures;
    uint64_t asleep_ticks;
    uint32_t masked, ticks, unarmed;
};
static_assert(sizeof(armcpu_sleep_board) == 56, "armcpu_sleep_board differs from ArmCpuSleep.h");
static_assert(sizeof(armcpu_sleep_stats) == 48, "armcpu_sleep_stats differs from ArmCpuSleep.h");
constexpr uint32_t kWokeByLine = 1, kWokeByTimer = 2;   // ArmcpuWakeSource, ArmcpuWakeTimer

extern "C" {
// ArmCpu (patches/ArmCpu/wuji-sleep-timed.patch)
int armcpu_sleep_register(const struct armcpu_sleep_board *);
int armcpu_sleep_set_seconds(uint32_t);
extern void (*armcpu_sleep_fault_hook)(uint32_t);
extern bool (*armcpu_sleep_power_hook)(bool, int32_t, uint32_t, uint32_t);
extern int32_t (*armcpu_sleep_deep_hook)(void);
extern volatile struct armcpu_sleep_stats armcpu_sleep_stats;
extern volatile uint32_t armcpu_sleep_stage[8], armcpu_sleep_on[8], armcpu_sleep_wfi_count;
extern volatile int32_t armcpu_sleep_off_rc[8], armcpu_sleep_on_rc[8];
extern volatile uint32_t armcpu_core_timer[8], armcpu_smp_step[8], armcpu_cpu_init_completed;
int armcpu_sleep_self_ipi(void);
// xnu: macos-0095, 0096, 0098
extern int (*wuji_sleep_pm_hook)(int, uint32_t);
extern uint32_t wuji_sleep_bound;
IOReturn wuji_sleep_submit(uint32_t round);
void wuji_sleep_revoke(uint32_t round);
bool wuji_sleep_own(void);
void wuji_sleep_disown(void);
void boot_reset_finish(int off) __attribute__((noreturn));        // BootReset.c: does not touch the disk
int wuji_ufs_sleep_quiesce(uint32_t ms);
int wuji_ufs_sleep_resume(void);
boolean_t wuji_ufs_sleep_free(void);
extern volatile uint32_t wuji_cpu_slept;
int wuji_sync_volumes(void);
boolean_t IOPMRootDomainGetWillShutdown(void);
unsigned int cpu_broadcast_xcall_simple(boolean_t self, void (*func)(void *), void *parm);
processor_t cpu_to_processor(int cpu);
processor_t thread_bind(processor_t);
int cpu_number(void);
kern_return_t thread_terminate(thread_t);
// the board
void boot_reset_watchdog_stop(void);
int boot_reset_watchdog_ping(void), boot_reset_watchdog_alive(uint32_t s);
int boot_reset_guard(unsigned which, uint32_t seconds);
uint32_t boot_reset_guard_left(unsigned which), boot_reset_deadline_left(void), boot_reset_watchdog_ago(void);
bool native_legacy_freeze_init(void);
int wuji_display_sleep(uint32_t limit);
void wuji_display_wake(void);
bool wuji_display_shown(void), wuji_display_dark(void), wuji_dpu_scanout_on(void), wuji_ext_busy(void);
uint64_t native_legacy_copying(void);                          // LegacyDisplayProbe.cpp
int wuji_touch_sleep(uint32_t limit), wuji_touch_woke(void);
void wuji_touch_wake(void);
bool wuji_wifi_idle(void), wuji_wifi_still(void), wuji_awdl_there(void);
int wuji_wifi_sleep(uint32_t limit), wuji_wifi_woke(void);     // WujiWifiPark.h
void wuji_wifi_wake(void);
uint64_t wuji_wifi_bytes(void);                                // WifiNet.cpp
bool wuji_audio_busy(void), wuji_audio_still(void);
int wuji_audio_sleep(uint32_t limit), wuji_audio_woke(void);
void wuji_audio_resume(void);
extern volatile uint64_t native_audio_requests[17];
void wuji_gpu_hold(bool on);
bool wuji_gpu_quiet(void), wuji_gpu_woke(void), wuji_gpu_up(void), wuji_gpu_worked(void);
void wuji_gpu_slept(void);
int wuji_gpu_there(void);
bool wuji_video_busy(void), wuji_cam_busy(void), wuji_torch_busy(void), wuji_haptic_busy(void);
bool wuji_mpss_runs(void), wuji_mpss_idle(void), wuji_mpss_still(void);
int wuji_mpss_sleep(uint32_t limit), wuji_mpss_woke(void);     // WujiMpss.c
void wuji_mpss_wake(void);
uint64_t wuji_cell_bytes(void);
int wuji_battery_sleep(uint32_t limit);
void wuji_battery_wake(void), wuji_soccp_look(void);
bool wuji_usb_idle(void), wuji_usb_settled(void);
int wuji_usb_restart(uint32_t limit);
extern volatile uint32_t wuji_usb_stats[8];
extern volatile uint32_t native_legacy_picture[3];             // LegacyDisplayProbe.cpp
}

namespace {
#define SC(literal) ([]() -> const char * { \
    static const char wuji_sleep_words[] __attribute__((section("__DATA_CONST,__const"))) = literal; \
    return wuji_sleep_words; \
}())
#define SL_CONST __attribute__((section("__DATA_CONST,__const")))

enum {PmCancelled = 1, PmEnter, PmWoke, PmHaltDisk, PmDevicesHeld};                       // macos-0095
enum Part {Cores, Modem, Wifi, Display, Touch, Sensors, Audio, Battery, Files, Gpu, Usb, Disk, Parts};
constexpr char kParts[Parts][8] SL_CONST = {"cores", "modem", "wifi", "display", "touch", "sensors", "audio", "battery", "files", "gpu", "usb", "disk"};
constexpr char kStages[WslStages][12] SL_CONST = {"idle", "queued", "quieting", "quiet", "entering", "asleep", "waking", "restoring", "awake",
                                                  "done", "cancelled", "failed"};
// How long each part may take to stop, ms; and all of them, from the root domain's notice on: under the 28 s asked of it (it gives at most 30).
constexpr uint16_t kStopMs[Parts] SL_CONST = {2000, 6000, 5000, 3000, 1000, 2500, 3000, 2500, 5000, 1000, 500, 0};
constexpr uint32_t kStopAllMs = 26000;
// By itself (autoSleep): so long after the display went dark, for so long, and after a round that came to nothing or was refused no sooner than that.
constexpr uint32_t kAskedMs = 5000, kDarkMs = 60000, kClaimMs = 10000, kAutoS = 3600, kLowS = 600, kAgainMs = 300000, kThriceMs = 1800000, kRefusedMs = 10000;
constexpr uint32_t kTries = 2, kTryS = 900;                    // on top of the seconds of each
constexpr uint32_t kDeepBackMs = 20000, kPortMs = 8000;        // before kBackMs begins: awakeS(); for the computer to open the port again
constexpr uint32_t kAckUs = 28000000, kDiskMs = 3000, kUsbRestartMs = 10000, kGpuMs = 500, kLinesMs = 1000, kUndoMs = 2000 /* matches WujiDeepDisplay.c UndoMs */, kPmMs = 35000;
static_assert(kGpuMs + kDiskMs + kDeepBackMs + kPortMs + kLinesMs + 2500 <= kPmMs, "XNU would panic before the reset");
static_assert(kStopAllMs + kUndoMs + kDiskMs + kDeepBackMs + kPortMs + kLinesMs <= kAckUs / 1000 + kPmMs, "the same, nobody having answered in time");
static_assert(kStopAllMs + 2000 <= kAckUs / 1000, "the root domain would not wait for the last part");
static_assert(WSL_QUEUE_MS + kStopAllMs + WSL_QUIET_MS + WSL_GUARD_ENTER_S * 1000 < WSL_GUARD_S * 1000, "a round that takes all of its time would not sleep");
// And to work again. They start together, so they all have until the same moment, kBackMs after that: a tablet that is reset without need is worse
// than one that stays stuck a little longer, which the power key held down ends as well. What is good, what brings the reset, what is only noted:
//   cores     each has signalled itself and all eight     one does not                                -
//   watchdog  takes a ping, within kFedMs                 takes none (it would bite soon)             -
//   usb       its thread runs, a computer listens         broken or silent after one restart, unless  the key's own round: broken or silent
//                                                         nobody but a computer could say "ok"
//   display   the panel is lit, and the copy that was     the panel does not light, or one and the    no new picture yet, whether one was asked
//             with the GPU then has ended                 same copy takes kStuckMs                    for and anybody listened ("picture")
//   gpu       no fault, and nothing has been submitted    a fault, or of what was submitted since     -
//             since or some of it is done                 nothing is done kStuckMs later
//   touch     the chip answers                            it does not                                 -
//   battery   all of its values have come                 they do not                                 -
//   sensors, audio   the DSP answers                      it does not                                 a round of its own: it does not
//   wifi      the chip is as it was left and the radio    nobody can say that it keeps off the        a round of its own: no Wi-Fi until the
//             is as the user has it                       memory, or nothing is said in 15 s          next boot, but the chip is shut out
//   modem     its thread goes on: the network is its    -                                         no mobile network until the next boot, or
//             own to see to, and nobody waits for it                                              nothing is said in kStuckMs
//   files     the write-out has ended                     it does not                                 -
//   disk      no command is lost or still out             one is                                      -
// kStuckMs counts for one and the same copy or submission, from its own beginning, and is on top of kBackMs; so is the USB's restart.
constexpr uint32_t kBackMs = 60000, kFedMs = 5000, kStuckMs = 5000, kFilesMs = 10000;
static_assert(kBackMs + 2 * kUsbRestartMs + 5 * kStuckMs + kFilesMs < WSL_GUARD_AWAKE_S * 1000, "the reset would come before the last look");

struct Clocks {uint64_t counter, mach, continuous;};
struct Ping {uint32_t at_ms; int32_t rc;};
constexpr uint32_t kPings = 8;
// The stretch of dark that autoSleep waits in, and then the round's: the first two are what it is for. The worker's own, and nobody writes it while a round
// is on; written with the lock held, for the reader.
struct Dark {
    uint32_t spell, inputs;                                    // wuji_dark_spell, 0: none; wuji_inputs, as they were when it began to count
    uint32_t wait, givenUp;                                    // ms; rounds in a row that came to nothing
    uint64_t from, after;                                      // quiet since; not before
    const char *why;                                           // what is in the way
    int32_t minutes;                                           // as claimed() has read them, -1: it could not
    uint32_t rate;                                             // bytes a second
    bool cpu, serial;
};
// The Wi-Fi's bytes since then, a look every second.
constexpr uint32_t kLooks = 64;
struct Traffic {uint64_t bytes[kLooks], at[kLooks]; uint32_t n;};
struct Power {
    unsigned mode, active, ok, failed, downRetries, upRetries;
    int32_t rc, claim, down, up;
};
struct State {
    unsigned powerMode;                                       // "power 0..4", latched once for a round
    Power power;
    bool deep;                                                 // kern.wuji_deep's round
    wuji_deep_ask ask;                                         // all 0 for any other
    IOLock *lock, *deepLock;
    wsl w;
    bool registered, ackOwed, slept, hang, deepGone;
    volatile uint32_t faults;                                  // the cores (ArmCpu's bits), 0x100 the disk, 0x200 the USB, 0x400 IPIs, 0x800 DDR, 0x1000 what the deep sleep took
    void *ackRef;
    const char *why;                                           // what refused or failed, for the reader
    int32_t stopped[Parts], back[Parts];                       // -1: not asked
    uint32_t stoppedMs[Parts], backMs[Parts];
    uint32_t number;                                           // what "ok" has to say, printed once
    uint32_t batteryAsk, usbPasses, timers[8];
    Clocks before, after;
    // the wait's own, written on the boot core only
    wsl_feed feed;
    Ping begin, end, first, ping[kPings];                      // first: of those that were not taken
    uint32_t pings, bad;
    bool diskHeld;
    // by itself, and the power key
    uint32_t keyMode, keyMost;                                 // "key N [SECONDS]"
    bool alone, own;                                           // autoSleep has begun the round, and it confirms itself
    bool trying;                                               // "try": a computer that reads along is there on purpose
    bool keyAtEnd;                                             // the key had been pressed as the wait ended, whatever ended it
    uint64_t tryUntil;                                         // no round by itself lasts beyond that, contMs(); 0: no limit
    uint32_t tries;                                            // rounds since
    const char *keyOff;                                        // why it no longer sleeps by itself, until the next boot
    Dark dark;
    Traffic traffic;
    uint64_t audioAsks;                                        // native_audio_requests as the round began
    uint32_t noise;                                            // interrupts of its line without a press, each within a second of the last
    uint64_t noiseAt;
    uint32_t raised;                                           // all the interrupts of its line, this round
};
State *gS;
volatile uint32_t gSyncBusy, gCrossBusy, gCrossed[8];
volatile int32_t gSyncError, gSelf[8];                         // of each core's signal to itself: 0, an errno, -1 not tried

#ifndef WUJI_SLEEP_HOST_TEST
uint64_t counter() {uint64_t v; __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(v)); return v;}
uint64_t counterHz() {uint64_t v; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v)); return v ? v : 19200000;}
void waitOn() {__asm__ volatile("dsb sy\n\twfi" ::: "memory");}
#endif
uint64_t absMs(uint64_t t) {uint64_t ns; absolutetime_to_nanoseconds(t, &ns); return ns / 1000000;}
uint64_t nowMs() {return absMs(mach_absolute_time());}
uint64_t contMs() {return absMs(mach_continuous_time());}      // the sleeps too
Clocks clocks() {return {counter(), mach_absolute_time(), mach_continuous_time()};}

// "try", and everything on an image that goes back by itself soon, from its start on: so many rounds and so much time, which no "key" takes away, only
// begins anew. Both with the lock held.
void allow(uint32_t seconds, bool trying) {
    unsigned reset = 0;
    const bool trial = PE_parse_boot_argn(SC("wuji-autoreset"), &reset, sizeof reset) && reset && reset <= 7200;
    gS->tries = 0;
    gS->trying = trying;
    gS->tryUntil = trying || trial ? contMs() + (kTries * (seconds ? seconds : kAutoS) + kTryS) * 1000ull : 0;
}
bool spent(uint32_t seconds) {return gS->tryUntil && contMs() + seconds * 1000ull >= gS->tryUntil;}   // for a round of so many more

// The reset no later than so many seconds from now. BR_GUARD_OVER: it has run out, and the watchdog gets no more pings.
int guardShrink(uint32_t seconds) {
    const uint32_t left = boot_reset_guard_left(BR_GUARD_SLEEP);
    return !left ? (int)BR_GUARD_OVER : left > seconds ? boot_reset_guard(BR_GUARD_SLEEP, seconds) : 0;
}
uint32_t awakeS() {return WSL_GUARD_AWAKE_S + (gS->deep ? kDeepBackMs / 1000 : 0);}
// Seconds to the first reset that somebody else has armed, 0: none. It comes in the sleep too: from then on the watchdog gets no pings.
uint32_t otherReset() {
    uint32_t first = 0;
    for (unsigned g = 0; g < BR_GUARDS; ++g) {
        const uint32_t left = g == BR_GUARD_SLEEP ? 0 : boot_reset_guard_left(g);
        if (left && (!first || left < first)) first = left;
    }
    return first;
}
bool resetWithin(uint32_t seconds) {const uint32_t left = otherReset(); return left && left < seconds;}
void untrusted(uint32_t bits) {(void)__atomic_fetch_or(&gS->faults, bits, __ATOMIC_ACQ_REL); boot_reset_watchdog_stop();}

// ---- the wait: the boot core, interrupts off ----
void notePing(Ping *p, bool allowed) {
    State *s = gS;
    *p = {(uint32_t)((counter() - s->feed.from) * 1000 / counterHz()), allowed ? boot_reset_watchdog_ping() : -1};
    if (p->rc && !s->bad++) s->first = *p;
}
// Called only in the verified single-core wait, with IRQs masked. A timed-out low
// trigger could still land after another TCS restored the votes. Never resume then.
bool waitPower(bool enter, int32_t rc, uint32_t ok, uint32_t failed) {
    Power &p = gS->power;
    if (gS->deep) {
        if (enter) return !wuji_deep_enter();
        (void)wuji_deep_leave();
        return true;
    }
    if (enter) {
        if (p.mode >= 2) p.down = wuji_ddr_write(0, &p.downRetries);
        if (p.mode == 1 || !p.down) {p.active = p.mode; return true;}
        if (p.down != ETIMEDOUT) return false;                   // not triggered; leave the wait
    } else {
        p.rc = rc;
        p.ok = ok;
        p.failed = failed;
        if (p.active < 2) return true;
        p.up = wuji_ddr_write(1, &p.upRetries);
        if (!p.up) return true;
    }
    untrusted(0x800);
    for (;;) waitOn();                                         // no CPU_ON, disk or drivers before reset
}
void waitBegins() {
    State *s = gS;
    const uint32_t most = s->w.seconds + s->ask.backup;
    const bool ok = wsl_feed_begin(&s->feed, most, counter(), counterHz());
    notePing(&s->begin, !guardShrink(most + WSL_GUARD_ENTER_S) && ok);
}
void waitTick() {
    State *s = gS;
    const bool ok = wsl_feed_tick(&s->feed, counter(), counterHz());
    notePing(&s->ping[s->pings % kPings], ok);
    s->pings++;
}
void waitEnds() {
    State *s = gS;
    const bool ok = wsl_feed_end(&s->feed, counter());
    notePing(&s->end, !guardShrink(awakeS()) && ok);
    // The key's line is off by now: a press since the wait last looked has woken the machine as well, and is not told to macOS either.
    if (wuji_key_state == 1) s->keyAtEnd = wuji_key_wakes();
    // Before a thread runs again: the governors begin anew instead of taking the sleep for load or idleness.
    __atomic_store_n(&wuji_cpu_slept, 1u, __ATOMIC_RELEASE);
    wuji_gpu_slept();
}
// The only line that wakes it. One that goes on without a press ends the sleep too: ArmCpu would turn it off, and the key could wake nothing any more.
constexpr uint32_t kNoise = 100;
int wakes(uint32_t intid) {
    State *s = gS;
    if (intid != WUJI_KEY_INTID) return 0;
    s->raised++;
    if (wuji_key_wakes() || (s->deep && wuji_deep_alarm())) return 1;
    const uint64_t now = counter();
    s->noise = now - s->noiseAt < counterHz() ? s->noise + 1 : 1;
    s->noiseAt = now;
    return s->noise >= kNoise;
}
constexpr uint32_t kLines[] SL_CONST = {WUJI_KEY_INTID};
const armcpu_sleep_board kBoard SL_CONST = {waitBegins, wakes, waitEnds, kLines, 1, waitTick, WSL_TICK_S};
// "hang": ArmCpu's wait as ever, begun with the same ping, but its timer is 136 years away and nothing ticks. Whatever ends that wait all the same (a
// storm of interrupts), this core waits on, its timer and its interrupts off, and nobody pings. Only a fault before the wait comes back: the
// pings have stopped then, and a round that slept and was not woken by the timer is Failed.
constexpr uint32_t kNever = UINT32_MAX;
void stays() {
    for (;;) {
        waitOn();
        armcpu_sleep_wfi_count = armcpu_sleep_wfi_count + 1;
    }
}
const armcpu_sleep_board kHang SL_CONST = {waitBegins, wakes, stays, nullptr, 0, nullptr, 0};
void cpuFault(uint32_t faults) {if (gS) untrusted(faults);}            // also on the boot core with interrupts off

// Until that moment (nowMs) at the least; the last look is after it, however late this thread runs again.
template <class Done> int waitFor(uint64_t until, Done done, unsigned step = 20) {
    for (;;) {
        const bool last = nowMs() >= until;
        if (done()) return 0;
        if (last) return ETIMEDOUT;
        IOSleep(step);
    }
}

// ---- parts that need a thread of their own ----
void syncThread(void *, wait_result_t) {
    gSyncError = wuji_sync_volumes();
    __atomic_store_n(&gSyncBusy, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}
void crossNote(void *mask) {(void)__atomic_fetch_or(static_cast<volatile uint32_t *>(mask), 1u << (cpu_number() & 31), __ATOMIC_RELAXED);}
// Each core signals itself, then all of them. A core that no longer takes its signals holds this thread, not the worker.
void crossThread(void *, wait_result_t) {
    for (int c = 0; c < 8; ++c) {
        const processor_t p = cpu_to_processor(c);
        if (!p) continue;
        (void)thread_bind(p);
        thread_block(THREAD_CONTINUE_NULL);
        IOSleep(2);                                            // this core's own timer
        gSelf[c] = armcpu_sleep_self_ipi();
        (void)cpu_broadcast_xcall_simple(TRUE, crossNote, const_cast<uint32_t *>(&gCrossed[c]));
    }
    (void)thread_bind(PROCESSOR_NULL);
    __atomic_store_n(&gCrossBusy, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}
// One at a time; ETIMEDOUT leaves it running, and the next call then finds it busy.
int onThread(volatile uint32_t *busy, thread_continue_t run, uint64_t until) {
    if (__atomic_exchange_n(busy, 1u, __ATOMIC_ACQ_REL)) return EBUSY;
    thread_t t = nullptr;
    if (kernel_thread_start(run, nullptr, &t) != KERN_SUCCESS) {__atomic_store_n(busy, 0u, __ATOMIC_RELEASE); return ENOMEM;}
    thread_deallocate(t);
    return waitFor(until, [busy] {return !__atomic_load_n(busy, __ATOMIC_ACQUIRE);}, 5);
}
// All eight, or the kernel cannot be trusted to stop or start anything: a signal that never arrives holds whoever sent it, for good.
int crossed(uint64_t until) {
    if (__atomic_load_n(&gCrossBusy, __ATOMIC_ACQUIRE)) return EBUSY;
    for (unsigned c = 0; c < 8; ++c) {gCrossed[c] = 0; gSelf[c] = -1;}
    int err = onThread(&gCrossBusy, crossThread, until);
    if (err == ENOMEM) return err;
    for (unsigned c = 0; c < 8 && !err; ++c) if (gCrossed[c] != 0xff) err = EIO;
    if (err) {untrusted(0x400); return err;}
    for (unsigned c = 0; c < 8; ++c) if (gSelf[c]) return EIO;
    return 0;
}

// ---- what the drivers are asked ----
// The debug channel to the computer. EIO: the controller or its thread is broken; ENOTCONN: they work, no computer listens (set up, and DTR); EBUSY: its
// lock is never free (never EAGAIN: this kernel's sysctl asks again and again for that).
int usbState() {
    wuji_usb_cdc_link l;
    for (unsigned n = 0; !wuji_usb_cdc_get_link(&l); ++n) {
        if (n == 20) return EBUSY;
        IOSleep(1);
    }
    return wuji_usb_stats[0] != 3 || l.failed ? EIO : l.ready ? 0 : ENOTCONN;
}
// A round that confirms itself needs no computer.
int usbNeeded(bool own) {
    const int err = usbState();
    return err == ENOTCONN && own ? 0 : err;
}
// woke: 1 back, 0 not yet, -1 lost.
int waitWoke(uint64_t until, int (*woke)()) {
    int now = 0;
    const int err = waitFor(until, [&] {return (now = woke()) != 0;});
    return err ? err : now < 0 ? EIO : 0;
}
// The GPU has had one copy for longer than any copy takes.
bool copyStuck() {
    const uint64_t now = mach_absolute_time(), since = native_legacy_copying();
    return since && now > since && absMs(now - since) >= kStuckMs;
}
// Pictures may come one behind the other: only the copy under way now has to end.
int copyEnds() {
    const uint64_t copy = native_legacy_copying();
    while (copy && native_legacy_copying() == copy) {
        if (copyStuck()) return ETIMEDOUT;
        IOSleep(20);
    }
    return 0;
}
int stopPart(unsigned part, uint32_t limit) {
    switch (part) {
    case Cores: return crossed(nowMs() + limit);
    case Modem: return wuji_mpss_sleep(limit);
    case Wifi: return wuji_wifi_sleep(limit);
    case Display: return wuji_display_sleep(limit);
    case Touch: return wuji_touch_sleep(limit);
    case Sensors: return wuji_sns_sleep(limit);
    case Audio: return wuji_audio_sleep(limit);
    case Battery: return wuji_battery_sleep(limit);
    case Files: {
        const int err = onThread(&gSyncBusy, syncThread, nowMs() + limit);
        return err ? err : gSyncError;
    }
    case Gpu:
        if (const int none = gS->deep ? wuji_gpu_there() : 0) return none;   // or its silence after the wake would pass for "it works"
        wuji_gpu_hold(true);
        return waitFor(nowMs() + limit, wuji_gpu_quiet);
    case Usb: {
        const uint32_t passes = wuji_usb_stats[6];
        IOSleep(200);
        return wuji_usb_stats[6] == passes ? EIO : usbNeeded(gS->own);
    }
    default: return 0;
    }
}
// What a part answers: 0 stopped; ENOTSUP this image does not have it; ENXIO it never came up and EAGAIN it is still on its way up, nothing was
// touched; the rest: something was, and it has to show that it works again. -1: given up before its turn came. The disk is asked in every round: its
// commands may have been lost while the files were written, or since the wake looked at it (diskBack), which says enough where it found it bad.
bool asked(unsigned part) {
    const int32_t rc = gS->stopped[part];
    return part == Disk ? gS->back[Disk] <= 0 : rc != -1 && rc != ENOTSUP && rc != ENXIO && rc != EAGAIN;
}
// Started all at once, in the order the machine needs them; none of these waits.
void startParts() {
    State *s = gS;
    IOLockLock(s->lock);
    for (unsigned c = 0; c < 8; ++c) s->timers[c] = armcpu_core_timer[c];
    IOLockUnlock(s->lock);
    s->usbPasses = wuji_usb_stats[6];
    if (asked(Gpu)) wuji_gpu_hold(false);                      // the display's first picture is made by it
    if (asked(Display)) wuji_display_wake();
    if (asked(Touch)) wuji_touch_wake();
    if (asked(Wifi)) wuji_wifi_wake();
    if (asked(Modem)) wuji_mpss_wake();
    if (s->slept) wuji_soccp_look();
    if (asked(Battery)) {
        wuji_battery_wake();
        s->batteryAsk = wuji_pmic_ask();
    }
    if (asked(Sensors)) wuji_sns_wake();
    if (asked(Audio)) wuji_audio_resume();
}
bool batteryBack() {
    const int in = wuji_pmic_answered(gS->batteryAsk);
    if (in < 0) gS->batteryAsk = wuji_pmic_ask();              // a part of it never came: the whole of it again
    return in > 0;
}
bool usbBack() {return wuji_usb_stats[6] != gS->usbPasses && !usbNeeded(gS->own);}
bool usbKnown() {return usbBack() || usbState() == EIO;}
bool diskFree() {return wuji_ufs_sleep_free();}                  // no command was ever lost, and none from before a failed stop is still out
bool filesBack() {return !__atomic_load_n(&gSyncBusy, __ATOMIC_ACQUIRE);}
int partBack(unsigned part, uint64_t until) {
    switch (part) {
    case Cores: return crossed(until);
    case Display: {
        const int err = waitFor(until, wuji_display_shown);
        return err ? err : copyEnds();
    }
    case Modem: return waitWoke(nowMs() + kStuckMs, wuji_mpss_woke);
    case Wifi: return waitWoke(until, wuji_wifi_woke);
    case Touch: return waitWoke(until, wuji_touch_woke);
    case Sensors: return waitWoke(until, wuji_sns_woke);
    case Audio: return waitWoke(until, wuji_audio_woke);
    case Battery: return waitFor(until, batteryBack);
    case Files: return waitFor(until, filesBack);
    case Disk: return waitFor(until, diskFree);
    // No fault says nothing of a GPU that stands still, and a copy may be the CPU's.
    case Gpu: {
        if (!wuji_gpu_woke()) return EIO;
        const int err = waitFor(nowMs() + kStuckMs, wuji_gpu_worked);
        return err ? err : wuji_gpu_woke() ? 0 : EIO;          // what is done takes no fault away
    }
    case Usb: {
        int err = waitFor(until, usbKnown);                    // a broken controller does not mend itself: no waiting for that
        if (usbBack()) return 0;
        // A computer that is asleep or gone: nothing to mend, the armed reset decides.
        if (err && usbState() != EIO && wuji_usb_stats[6] != gS->usbPasses) return err;
        err = wuji_usb_restart(kUsbRestartMs);
        gS->usbPasses = wuji_usb_stats[6];
        const uint64_t again = nowMs() + kUsbRestartMs;
        if (!err && !(err = waitFor(again > until ? again : until, usbBack))) return 0;
        if (!gS->own) untrusted(0x200);                        // nobody could ever say ok
        return err;
    }
    default: return 0;
    }
}

// ---- the worker ----
IOReturn sleepWake(void *, void *, natural_t, IOService *, void *, vm_size_t);
int confirm(uint32_t round, uint32_t number);
int calledOff();
void because(const char *why) {                                // the first of a round
    IOLockLock(gS->lock);
    if (!gS->why) gS->why = why;
    IOLockUnlock(gS->lock);
}
// The round is over: the drivers may start what they like, another round may begin. With the lock held, once its stage says so.
void release() {__atomic_store_n(&wuji_sleep_hold, 0u, __ATOMIC_SEQ_CST);}
uint32_t faults() {return __atomic_load_n(&gS->faults, __ATOMIC_ACQUIRE);}
void record(int32_t *rc, uint32_t *ms, unsigned part, int32_t value, uint64_t from) {
    IOLockLock(gS->lock);
    __atomic_store_n(&rc[part], value, __ATOMIC_RELAXED);      // the Wi-Fi's thread may look just then (calledOff)
    ms[part] = (uint32_t)(nowMs() - from);
    IOLockUnlock(gS->lock);
}
void acknowledge() {
    State *s = gS;
    IOLockLock(s->lock);
    void *ref = s->ackOwed ? s->ackRef : nullptr;
    const bool owed = s->ackOwed;
    s->ackOwed = false;
    IOLockUnlock(s->lock);
    if (owed) acknowledgeSleepWakeNotification(ref);
}
// What the deep sleep took comes back before the disk goes on and before any driver touches it: on the power manager's thread, which holds the disk, or,
// for a round that got no further than its first steps, on the worker's. If it does not come back nothing goes on, neither a driver nor the disk: a reset.
bool ours(uint32_t round) {
    State *s = gS;
    IOLockLock(s->lock);
    const bool is = s->deep && round == s->w.round && s->w.stage >= WslQuieting && s->w.stage <= WslRestoring;
    IOLockUnlock(s->lock);
    return is;
}
void freeze() {
    if (!gS->diskHeld && (__atomic_exchange_n(&gSyncBusy, 1u, __ATOMIC_ACQ_REL) || wuji_ufs_sleep_quiesce(kDiskMs))) boot_reset_finish(0);
}
__attribute__((minsize, noinline)) void deepBack(uint32_t round) {
    State *s = gS;
    if (!round && !s->deep) return;
    IOLockLock(s->deepLock);
    const char *lost = nullptr;
    int err = 0;
    if (!round || ours(round)) {
        if (s->deepGone) freeze();
        err = wuji_deep_back(kDeepBackMs, &lost);
        if (s->deepGone && !err) err = EIO;
    }
    if (!err) {IOLockUnlock(s->deepLock); return;}
    because(lost);
    untrusted(0x1000);
    WUJI_LOG("wuji sleep: round %u: %s did not come back: %d: a reset, without the disk\n", gS->w.round, lost ? lost : SC("-"), err);
    if (!s->deepGone) freeze();
    (void)waitFor(nowMs() + kPortMs, [] {return !usbState();});
    IOSleep(kLinesMs);                                         // the console's last lines
    boot_reset_finish(0);
}
void startAgain() {
    State *s = gS;
    const bool own = s->own, alone = s->alone;                 // the next round's, once this one is over
    (void)guardShrink(awakeS());                               // one that never slept as well: what is wrong now is not to be found out two hours later
    deepBack(0);
    startParts();
    if (s->slept) wuji_sleep_disown();  // After diskBack and all wake requests, before waiting for the display.
    const uint64_t began = nowMs(), until = began + kBackMs;
    // The watchdog bites 30 s after the last ping that was taken, whatever else is back. What is not on the disk yet goes there first. After a fault it
    // is meant to.
    const bool fed = !s->slept || faults() || !waitFor(nowMs() + kFedMs, [] {return !boot_reset_watchdog_ping();});
    if (!fed) {
        because(SC("watchdog"));
        WUJI_LOG("wuji sleep: round %u: the watchdog takes no ping: %u s since the last\n", s->w.round, boot_reset_watchdog_ago());
        (void)onThread(&gSyncBusy, syncThread, nowMs() + kFilesMs);
    }
    // The Wi-Fi early, whose word is late after 15 s. The display and the GPU late, to see as much of what they do as can be; the disk last, when the
    // files' own writes are over: nothing comes between its answer and the guard. The display again after the GPU: another copy may be under way by now,
    // and the reset may go away right here.
    static const uint8_t order[] SL_CONST = {Cores, Wifi, Usb, Touch, Battery, Sensors, Audio, Modem, Files, Display, Gpu, Display, Disk};
    bool good = fed;
    for (const uint8_t part : order) {
        if (!asked(part)) continue;
        const int err = partBack(part, until);
        if (err || s->back[part] < 0) record(s->back, s->backMs, part, err, began);
        // A tablet in somebody's hands is not reset for what it can be used without; it only sleeps by itself no more. The modem costs nobody anything
        // but the mobile network, and it is never what is wrong with the round.
        const bool spared = err && ((part == Modem && !s->deep) || (own && (part == Usb || part == Sensors || part == Audio || (part == Wifi && wuji_wifi_woke() == -1))));
        if (spared && part != Modem) {
            IOLockLock(s->lock);
            s->keyOff = kParts[part];
            IOLockUnlock(s->lock);
        }
        good = good && (!err || spared);
        if (!err) continue;
        if (!spared || part != Modem) because(kParts[part]);
        WUJI_LOG("wuji sleep: round %u: %s is not back: %d\n", s->w.round, kParts[part], err);
    }
    uint32_t number = 0;
    IOLockLock(s->lock);
    good = good && !faults() && !__atomic_load_n(&gSyncBusy, __ATOMIC_ACQUIRE) && !__atomic_load_n(&gCrossBusy, __ATOMIC_ACQUIRE);
    if (good && asked(Gpu) && !wuji_gpu_woke()) {              // once more: the last copy has taken its time
        good = false;
        if (!s->why) s->why = kParts[Gpu];
    }
    // The machine never stopped: nothing for the computer to judge. A reset that has run out stays, and so does the round.
    if (good) {
        good = s->slept ? boot_reset_guard_left(BR_GUARD_SLEEP) != 0 : !boot_reset_guard(BR_GUARD_SLEEP, 0);
        if (!good && !s->why) s->why = SC("time");
    }
    wsl_restored(&s->w, s->slept, good, nowMs());
    const wsl w = s->w;
    if (s->deep) {
        const wuji_deep_wake wake = {armcpu_sleep_stats.last_reason, armcpu_sleep_stats.last_intid, s->keyAtEnd};
        wuji_deep_end(w.stage == WslAwake ? WujiDeepAwake : w.stage == WslCancelled ? WujiDeepCancelled : WujiDeepFailed, w.result, s->why, s->slept ? &wake : nullptr);
    }
    const bool down = s->slept;                                // the next round, which clears it, may begin once this one is over
    if (w.stage == WslAwake) {
        do read_random(&number, sizeof number); while (!number);
        s->number = number;
    }
    wuji_sleep_disown();                                       // a round that slept has let go already (startParts)
    if (w.stage == WslCancelled) release();
    IOLockUnlock(s->lock);
    WUJI_LOG("wuji sleep: round %u %s: result %d, drivers %s, faults %#x, reset in %u s\n", w.round, kStages[w.stage], w.result,
             good ? SC("back") : SC("NOT all back"), faults(), boot_reset_guard_left(BR_GUARD_SLEEP));
    if (down && !native_legacy_picture[0])
        WUJI_LOG("wuji sleep: round %u: no new picture yet: asked=%u heard=%u\n", w.round, native_legacy_picture[1], native_legacy_picture[2]);
    // Only here: a computer that writes it back has read what this port sends after the wake.
    if (number && !own) WUJI_LOG("wuji sleep: round %u number %08X\n", w.round, number);
    // The timer's wake, and it is to sleep again: the display goes dark again, for nobody is there. Not after an input since the round began.
    const bool timer = own && number && !confirm(w.round, number) && armcpu_sleep_stats.last_reason == kWokeByTimer;
    IOLockLock(s->lock);
    if (alone && w.stage == WslCancelled && w.result != ECANCELED) s->dark.after = nowMs() + (++s->dark.givenUp < 3 ? kAgainMs : kThriceMs);
    s->dark.spell = 0;                                         // that one is over, even if it stays dark
    const bool again = timer && s->keyMode && !s->keyOff && !spent(s->w.seconds);
    IOLockUnlock(s->lock);
    if (again && !wuji_key_news(false)) {                      // nor when the key cannot be read: it could not light it
        // WindowServer lights the display, a moment after the first picture perhaps.
        (void)waitFor(nowMs() + kAskedMs, [] {return !wuji_display_dark();});
        wuji_power_ask(s->dark.inputs);
    }
    // The reset is coming, and somebody was using it: what is not on the disk yet.
    if (own && w.stage == WslFailed && !(faults() & 0x100)) (void)onThread(&gSyncBusy, syncThread, nowMs() + kFilesMs);
}
void stopAll() {
    State *s = gS;
    // The modem and the Wi-Fi early: they are the likeliest to say no, and then little has to be started again.
    static const uint8_t order[] SL_CONST = {Cores, Modem, Wifi, Display, Touch, Sensors, Audio, Battery, Files, Gpu, Usb};
    const uint64_t until = s->w.since + kStopAllMs;
    int err = 0;
    if (!wuji_sleep_own()) {because(SC("shutdown")); err = ECANCELED;}
    for (const uint8_t part : order) {
        if (err || (err = calledOff())) break;
        const uint64_t from = nowMs();
        // It could not be brought to its end. Without a modem there is nothing to bring.
        if (from + kStopMs[part] > until && (part != Modem || wuji_mpss_runs())) {because(SC("time")); err = ETIMEDOUT; break;}
        err = stopPart(part, kStopMs[part]);
        record(s->stopped, s->stoppedMs, part, err, from);
        if (err == ENOTSUP) err = 0;                           // not on this image: nothing to stop
        if (err == EBUSY && calledOff() == ECANCELED) err = ECANCELED;
        if (err) because(kParts[part]);
    }
    if (!err && s->deep) {
        const char *why = nullptr;
        IOLockLock(s->deepLock);
        const uint64_t now = nowMs();
        err = wuji_deep_rest(now < until ? (uint32_t)(until - now) : 0, &why);
        s->deepGone = err == EIO;
        IOLockUnlock(s->deepLock);
        if (err) because(why);
    }
    if (!err && nowMs() > until) {because(SC("time")); err = ETIMEDOUT;}
    IOLockLock(s->lock);
    err = wsl_stopped(&s->w, err, nowMs());
    IOLockUnlock(s->lock);
    if (err) {
        WUJI_LOG("wuji sleep: round %u given up: %s: %d\n", s->w.round, s->why ? s->why : SC("asked"), err);
        wuji_sleep_revoke(s->w.round);
        if (s->deep) (void)guardShrink(awakeS());
        deepBack(0);
    } else {
        WUJI_LOG("wuji sleep: round %u: drivers stopped\n", s->w.round);
    }
    acknowledge();
    if (err) startAgain();
}
// A still screen is drawn again when the display asks for it (native_legacy_redraw) if QuartzCore and SkyLight have registered for that, and they do so with
// this boot-arg only, which they read from the NVRAM's property as WindowServer starts. Nothing keeps it: this tablet has no NVRAM controller.
bool drawsWhenAsked() {
    IORegistryEntry *options = IORegistryEntry::fromPath(SC("/options"), gIODTPlane);
    if (!options) return false;
    OSObject *was = options->copyProperty(SC("boot-args"));
    const OSString *words = OSDynamicCast(OSString, was);
    const bool done = (!words || !words->getLength()) && options->setProperty(SC("boot-args"), SC("force-esd-support=1"));
    OSSafeReleaseNULL(was);
    options->release();
    return done;
}
void ring() {IOLockWakeup(gS->lock, &gS->w, false);}           // with the lock held

// The root domain's notifications, on its work loop: never waits. The priority kind comes once every program has answered. The plain kind comes
// together with theirs: WindowServer then waited for a frame that the stopped display never finished (5 s), or in the held GPU (28 s).
IOReturn sleepWake(void *, void *, natural_t message, IOService *, void *argument, vm_size_t) {
    State *s = gS;
    if (message != kIOMessageSystemWillSleep || !argument) return kIOReturnSuccess;
    auto *change = static_cast<IOPowerStateChangeNotification *>(argument);
    IOLockLock(s->lock);
    if (wsl_will_sleep(&s->w, __atomic_load_n(&wuji_sleep_bound, __ATOMIC_ACQUIRE) & 0x7fff, nowMs())) {
        s->ackRef = change->powerRef;
        s->ackOwed = true;
        change->returnValue = kAckUs;
        ring();
    }
    IOLockUnlock(s->lock);
    return kIOReturnSuccess;
}

// ---- the power manager's hook ----
// What the sleep does not stop: none of it may be on. Asked as a round begins, when wuji_sleep_hold is up already, and again before the cores stop.
int32_t stopped(Part part) {return wuji_sleep_holds() ? __atomic_load_n(&gS->stopped[part], __ATOMIC_RELAXED) : -1;}   // the last round's do not count
// Stopped, the audio still takes requests, and serves them after the wake: one that comes meanwhile ends the round, even if it is over again.
bool needAudio() {
    return wuji_audio_busy() || (!stopped(Audio) && !wuji_audio_still()) || (wuji_sleep_holds() && native_audio_requests[16] != gS->audioAsks);
}
// Stopped by its own word, and nothing has come from the DSP or is owed to it since.
bool needSensors() {return !stopped(Sensors) && !wuji_sns_still();}
bool needUsbHost() {return !wuji_usb_idle();}
// Stopped, the registers have to say so still: nobody else looks after the chip by now.
bool needWifi() {return stopped(Wifi) == -1 ? !wuji_wifi_idle() : !stopped(Wifi) && !wuji_wifi_still();}
// So with the modem, whose thread stands still by then.
bool needModem() {return stopped(Modem) ? !wuji_mpss_idle() : !wuji_mpss_still();}
bool needTypec() {return !wuji_pmic_idle() || !wuji_usb_settled();}
struct Need {char name[8]; bool (*on)();};
constexpr Need kNeeds[] SL_CONST = {{"modem", needModem}, {"camera", wuji_cam_busy}, {"video", wuji_video_busy}, {"audio", needAudio},
                                    {"usbhost", needUsbHost}, {"screen2", wuji_ext_busy}, {"dpout", wuji_dpout_busy}, {"wifi", needWifi},
                                    {"awdl", wuji_awdl_there}, {"typec", needTypec}, {"sensors", needSensors}, {"scanout", wuji_dpu_scanout_on},
                                    {"torch", wuji_torch_busy}, {"haptic", wuji_haptic_busy}};    // last: its no means that it looks at everything anew after the sleep
const char *needed() {
    for (const Need &n : kNeeds) if (n.on()) return n.name;
    return nullptr;
}
// Does a program use it? Only a round that begins by itself asks. What programs have said (caffeinate, a player, a backup, a terminal in use) powerd puts
// together: the minutes until an idle system sleeps are 0 meanwhile (as with "never" in the settings), or the assertion for the CPU is up.
const char *claimed(Dark *d) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    unsigned long minutes = 0;
    d->minutes = root && root->getAggressiveness(kPMMinutesToSleep, &minutes) == kIOReturnSuccess ? (int32_t)minutes : -1;
    d->cpu = root && root->getPMAssertionLevel(kIOPMDriverAssertionCPUBit) == kIOPMDriverAssertionLevelOn;
    return d->minutes < 0 ? SC("unread") : !d->minutes ? SC("no-idle-sleep") : d->cpu ? SC("assertion") : nullptr;
}
// One that has said nothing is seen by what it moves: so many bytes a second over the last 2, 10 or 60 s, for it may have just begun, be held to a few KB/s, or
// come in bursts. Less than that is the network's and the system's own.
constexpr uint32_t kBusy = 3000;
uint32_t busiest() {
    static const uint16_t spans[] SL_CONST = {2000, 10000, 60000};
    Traffic *const t = &gS->traffic;
    IOLockLock(gS->lock);
    const uint64_t bytes = wuji_wifi_bytes() + wuji_cell_bytes(), now = nowMs();
    uint32_t most = 0;
    for (const uint16_t span : spans) {
        uint32_t i = t->n > kLooks ? t->n - kLooks : 0;
        while (i < t->n && now - t->at[i % kLooks] > span) ++i;
        const uint64_t ms = i < t->n ? now - t->at[i % kLooks] : 0;
        const uint32_t rate = ms >= 1000 ? (uint32_t)((bytes - t->bytes[i % kLooks]) * 1000 / ms) : 0;
        if (rate > most) most = rate;
    }
    if (!t->n || now - t->at[(t->n - 1) % kLooks] >= 1000) {
        t->at[t->n % kLooks] = now;
        t->bytes[t->n % kLooks] = bytes;
        t->n++;
    }
    IOLockUnlock(gS->lock);
    return most;
}
// A computer reads along: "key 2" waits for it to go, unless somebody has pressed the key.
bool readAlong(uint32_t spell, bool trying) {return !(spell & 1) && !trying && !usbState();}
// Once the round is on its way: 0, or an errno and why it goes no further. Asked before each part stops, by the Wi-Fi's thread before it cuts the network
// and while the modem is parked (wuji_sleep_called_off), and before the cores stop. One that began by itself is for its own stretch of dark without an
// input since, and for a machine nobody uses. What programs say or move counts no more, as in macOS itself: its own (timed, apsd, searchpartyd) answer the
// word that it will sleep with "do not sleep", for a moment each, in every round, and with a few KB now and then. A transfer that had begun before kept
// the round from starting.
int calledOff() {
    if (IOPMRootDomainGetWillShutdown()) {because(SC("shutdown")); return ECANCELED;}
    State *s = gS;
    IOLockLock(s->lock);
    const int abort = s->w.abort;
    const bool reads = s->own, trying = s->trying, late = spent(s->w.seconds);   // not the key's mode: that is 0 already in a trial's last round
    const uint32_t inputs = s->dark.inputs, spell = s->dark.spell;
    IOLockUnlock(s->lock);
    if (abort) return abort;
    const char *what = nullptr;
    if (s->alone) {
        if (__atomic_load_n(&wuji_inputs, __ATOMIC_ACQUIRE) != inputs || __atomic_load_n(&wuji_dark_spell, __ATOMIC_ACQUIRE) != spell) {
            because(SC("input"));
            return ECANCELED;
        }
        if (late) what = SC("time");
        if (!what && reads && readAlong(spell, trying)) what = SC("serial");
    }
    if (!what && !(what = needed())) return 0;
    because(what);
    return EBUSY;
}
// How many of these seconds the battery may be left to itself, 0: none, nor without all of its values. On a charger too, which may be pulled. Not while it
// is low: rounds a few seconds apart would keep the low-battery guard from ever getting to its end.
uint32_t batteryLasts(uint32_t seconds) {
    struct wuji_cell cell = {};
    const int32_t age = wuji_battery_cell(&cell);
    if (age < 0 || age > 90 || cell.low || cell.temperature > 4500 || cell.percent < 20) return 0;
    const uint32_t most = cell.percent > 40 ? kAutoS : kLowS;
    return seconds < most ? seconds : most;
}
// The key is up and nobody has pressed it since it was cleared: now, or as it was released.
int keyQuiet(bool clear) {
    const int news = wuji_key_news(clear);
    return news > 0 ? ECANCELED : -news;
}
int lastLooks() {
    State *s = gS;
    if (!boot_reset_watchdog_alive(15)) {because(SC("watchdog")); return ENXIO;}
    if (boot_reset_guard_left(BR_GUARD_SLEEP) < s->w.seconds + WSL_GUARD_ENTER_S || resetWithin(s->w.seconds + WSL_GUARD_ENTER_S)) {because(SC("time")); return ETIMEDOUT;}
    if (waitFor(nowMs() + kGpuMs, wuji_gpu_quiet)) {because(kParts[Gpu]); return EBUSY;}
    if (const int err = s->deep && wuji_usb_stats[0] == 5 ? 0 : usbNeeded(s->own)) {because(kParts[Usb]); return err;}      // 5: WujiDeepUsb.c has switched it off
    const uint64_t from = nowMs();
    // Share the sync worker's interlock until diskBack. Shutdown can take it even
    // while other drivers are waiting, and retains it through the final flush.
    if (__atomic_exchange_n(&gSyncBusy, 1u, __ATOMIC_ACQ_REL)) {because(SC("shutdown")); return ECANCELED;}
    const int err = wuji_ufs_sleep_quiesce(kDiskMs);
    record(s->stopped, s->stoppedMs, Disk, err, from);
    if (err) {
        __atomic_store_n(&gSyncBusy, 0u, __ATOMIC_RELEASE);
        because(kParts[Disk]); return err;
    }
    s->diskHeld = true;
    // Last of all, for all of this took its time. A shutdown that has come meanwhile waits for this round to end.
    if (IOPMRootDomainGetWillShutdown()) {because(SC("shutdown")); return ECANCELED;}
    const uint32_t lasts = batteryLasts(s->w.seconds);
    if (!lasts || (!s->alone && lasts < s->w.seconds)) {because(kParts[Battery]); return EBUSY;}
    if (const int off = calledOff()) return off;
    IOLockLock(s->lock);
    s->w.seconds = lasts;                                      // it may have come down to fewer since
    IOLockUnlock(s->lock);
    if (const int key = keyQuiet(false)) {because(SC("key")); return key;}   // from here on it is the wait that finds it
    if (s->power.mode >= 2) {
        s->power.claim = wuji_ddr_claim(s->power.mode);
        if (s->power.claim) {because(SC("ddr")); return s->power.claim;}
    }
    const char *why = nullptr;
    if (const int err = s->deep ? wuji_deep_last(&why) : 0) {because(why); return err;}
    armcpu_sleep_stats.last_reason = 0;                        // the last round's
    if (armcpu_sleep_set_seconds(s->hang ? kNever : s->w.seconds + s->ask.backup) || (s->hang && armcpu_sleep_register(&kHang))) {because(kParts[Cores]); return ENXIO;}
    if (s->deep) __atomic_store_n(&armcpu_sleep_deep_hook, &wuji_deep_wait, __ATOMIC_RELEASE);
    if (s->power.mode || s->deep) __atomic_store_n(&armcpu_sleep_power_hook, &waitPower, __ATOMIC_RELEASE);
    // PmWoke also runs for a declined entry and releases the DDR claim before diskBack.
    if (IOPMRootDomainGetWillShutdown()) {because(SC("shutdown")); return ECANCELED;}
    return 0;
}
void diskBack() {
    State *s = gS;
    if (!s->diskHeld) return;
    s->diskHeld = false;
    const uint64_t from = nowMs();
    const int err = wuji_ufs_sleep_resume();
    __atomic_store_n(&gSyncBusy, 0u, __ATOMIC_RELEASE);
    record(s->back, s->backMs, Disk, err, from);
    if (err) untrusted(0x100);
}
int pmHook(int event, uint32_t round) {
    if (event == PmDevicesHeld) return wuji_sleep_holds();
    if (event == PmHaltDisk) {
        // A held halt is terminal. Its independent 13.5 s timer bounds this wait.
        while (__atomic_exchange_n(&gSyncBusy, 1u, __ATOMIC_ACQ_REL)) IOSleep(5);
        return 1;
    }
    State *s = gS;
    if (!s) return event == PmWoke;
    if (event == PmCancelled) {
        IOLockLock(s->lock);
        wsl_give_up(&s->w, round, ECANCELED);
        ring();
        IOLockUnlock(s->lock);
        return 0;
    }
    if (event == PmEnter) {
        IOLockLock(s->lock);
        int err = wsl_enter(&s->w, round, nowMs());
        ring();
        IOLockUnlock(s->lock);
        if (err) return 0;
        err = lastLooks();
        IOLockLock(s->lock);
        s->before = clocks();
        wsl_entered(&s->w, err, nowMs());
        s->slept = !err;
        IOLockUnlock(s->lock);
        return !err;
    }
    // Woke: also after an Enter that answered 0. Whatever happened, a person's wake: the screen, not the dark one.
    const Clocks after = clocks();
    if (s->diskHeld && (s->power.mode || s->deep)) {
        __atomic_store_n(&armcpu_sleep_power_hook, nullptr, __ATOMIC_RELEASE);
        __atomic_store_n(&armcpu_sleep_deep_hook, nullptr, __ATOMIC_RELEASE);
        if (!s->power.claim) wuji_ddr_release();                // also if ArmCpu never reached its wait
    }
    if (ours(round)) deepBack(round);
    diskBack();
    IOLockLock(s->lock);
    const uint32_t reason = armcpu_sleep_stats.last_reason;
    if (s->noise >= kNoise) s->keyOff = SC("noise");
    // A deep state that the firmware refused ends the wait without a reason: nothing is lost, and WujiDeep.cpp calls the round what it is.
    if (wsl_woke(&s->w, round, reason == kWokeByTimer || reason == kWokeByLine || (s->deep && !reason), nowMs())) {
        s->after = after;
        ring();
    }
    const bool pressed = s->slept && s->keyAtEnd;
    IOLockUnlock(s->lock);
    if (pressed) (void)wuji_user_input();
    return 1;
}

// 0, or an errno and what stands in the way.
// The reset of wuji-autoreset comes 30 s before the deadline, and the time asleep does not count.
int admission(uint32_t seconds, bool alone, bool own, const char **why) {
    *why = SC("setup");
    if (!__atomic_load_n(&gS->registered, __ATOMIC_ACQUIRE) || faults()) return ENXIO;
    *why = SC("watchdog");
    if (!boot_reset_watchdog_alive(15)) return ENXIO;
    *why = SC("time");
    if (boot_reset_deadline_left() < WSL_GUARD_S + 30 || resetWithin(seconds + WSL_GUARD_S)) return ETIMEDOUT;
    *why = kParts[Cores];
    unsigned up = 1;                                           // the boot core
    for (unsigned c = 1; c < 8; ++c) up += armcpu_smp_step[c] == 7;
    if (up != 8 || !armcpu_cpu_init_completed) return ENXIO;   // the latter: boot-arg armcpu-edge=1, without it IOCPUSleepKernel panics
    if ((*why = needed())) return EBUSY;
    // A round that confirms itself has to see a finger and a picture work again.
    *why = kParts[Touch];
    if (own && wuji_touch_woke() < 0) return ENXIO;
    *why = kParts[Gpu];
    if (own && !wuji_gpu_up()) return ENXIO;
    *why = kParts[Usb];
    if (const int err = usbNeeded(own)) return err;
    *why = kParts[Disk];
    if (!diskFree()) return EIO;                               // a round could only end in the reset
    *why = kParts[Battery];
    if (batteryLasts(seconds) < seconds) return EBUSY;
    // The last: from here on a press is kept until somebody looks. autoSleep has cleared it, and what came since is a new one.
    *why = SC("key");
    if (const int err = keyQuiet(!alone)) return err;
    *why = nullptr;
    return 0;
}
int begin(uint32_t seconds, bool hang, bool alone, bool own, const wuji_deep_ask *deep = nullptr) {
    State *s = gS;
    // The round's from here on: the drivers start nothing that admission has looked at. One that is not over, or ended badly, keeps its story.
    uint32_t none = 0;
    if (!__atomic_compare_exchange_n(&wuji_sleep_hold, &none, 1u, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) return EBUSY;
    IOLockLock(s->lock);
    if (deep && s->powerMode) {release(); IOLockUnlock(s->lock); return EBUSY;}
    for (unsigned i = 0; i < Parts; ++i) {s->stopped[i] = s->back[i] = -1; s->stoppedMs[i] = s->backMs[i] = 0;}
    s->alone = alone;
    s->own = own;
    s->noise = s->raised = 0;
    s->audioAsks = native_audio_requests[16];
    IOLockUnlock(s->lock);
    const char *why = nullptr;
    int err = admission(seconds, alone, own, &why);
    if (deep) {                                                // it keeps a refusal's story too
        IOLockLock(s->deepLock);
        s->deepGone = false;
        const int no = wuji_deep_begin(deep, s->w.round >= WSL_ROUNDS ? 1 : s->w.round + 1, err, &why);
        IOLockUnlock(s->deepLock);
        if (!err) err = no;
    }
    IOLockLock(s->lock);
    s->why = why;
    s->deep = deep != nullptr;
    s->ask = deep ? *deep : wuji_deep_ask{};
    if (!err) err = wsl_begin(&s->w, seconds, nowMs());
    if (err) {
        release();
        IOLockUnlock(s->lock);
        WUJI_LOG("wuji sleep: %u s refused: %s: %d\n", seconds, why ? why : SC("-"), err);
        return err;
    }
    const uint32_t round = s->w.round;
    s->before = s->after = Clocks{};
    s->feed = wsl_feed{};
    s->begin = s->end = s->first = Ping{0, -1};
    s->pings = s->bad = s->number = s->batteryAsk = 0;
    s->slept = s->keyAtEnd = false;
    s->hang = hang;
    s->power = Power{hang ? 0u : s->powerMode, 0, 0, 0, 0, 0, 0, -1, -1, -1};
    // Under the lock: a round that fails here is over before anyone hears of it.
    err = boot_reset_guard(BR_GUARD_SLEEP, seconds + WSL_GUARD_S);
    bool armed = err == BR_GUARD_OVER;                         // some reset is on its way: nothing takes it back
    if (err) {
        s->why = SC("watchdog");
    } else if (wuji_sleep_submit(round) != kIOReturnSuccess) {
        err = EBUSY;
        s->why = SC("power manager");
        armed = boot_reset_guard(BR_GUARD_SLEEP, 0) != BR_GUARD_DONE;
    }
    if (err) {
        wsl_refused(&s->w, err, armed, nowMs());
        if (deep) wuji_deep_end(WujiDeepCancelled, err, s->why, nullptr);
        if (!armed) release();
    }
    ring();
    IOLockUnlock(s->lock);
    if (hang) WUJI_LOG("wuji sleep: round %u is not to wake\n", round);
    WUJI_LOG("wuji sleep: round %u: %u s asked: %d\n", round, seconds, err);
    return err;
}
int confirm(uint32_t round, uint32_t number) {
    State *s = gS;
    (void)copyEnds();                                          // the one under way: it ends, or is stuck below
    IOLockLock(s->lock);
    int err = wsl_confirm(&s->w, round, number == s->number, faults(), boot_reset_guard_left(BR_GUARD_SLEEP));
    const int lost = err ? Parts : !diskFree() ? Disk : !wuji_gpu_woke() ? Gpu : copyStuck() ? Display : Parts;
    if (lost != Parts) {                                       // since startAgain: the reset stays
        err = EIO;
        if (!s->why) s->why = kParts[lost];
    }
    if (!err) {
        err = boot_reset_guard(BR_GUARD_SLEEP, 0);
        wsl_confirmed(&s->w, err, nowMs());
        if (!err && s->deep) wuji_deep_end(WujiDeepConfirmed, 0, nullptr, nullptr);
        if (!err) release();
    }
    IOLockUnlock(s->lock);
    WUJI_LOG("wuji sleep: round %u confirmed: %d\n", round, err);
    return err;
}
// ---- by itself ----
// The worker's, twice a second. The machine sleeps kAskedMs after the display went dark because the power key was pressed or a round of its own is over,
// kDarkMs after it did so by itself; and always kDarkMs after an input or whatever admission() minds. What a program says holds it for as long as it is said
// and kClaimMs more, no minute anew: macOS's own services say so for a second or two every half minute, all night. The display goes dark first, for as long
// as it is lit the system itself is in use.
void autoSleep() {
    State *s = gS;
    if (wuji_sleep_holds()) return;
    IOLockLock(s->lock);
    uint32_t seconds = s->keyMost ? s->keyMost : kAutoS;
    if (spent(seconds)) s->keyMode = 0;
    const uint32_t mode = s->keyOff ? 0 : s->keyMode;
    const bool trying = s->trying;
    IOLockUnlock(s->lock);
    if (const uint32_t lasts = batteryLasts(seconds)) seconds = lasts;
    Dark d = s->dark;
    const char *const was = d.why;
    const uint32_t spell = __atomic_load_n(&wuji_dark_spell, __ATOMIC_ACQUIRE), inputs = __atomic_load_n(&wuji_inputs, __ATOMIC_ACQUIRE);
    const uint64_t now = nowMs();
    const bool on = mode && spell, own = mode != 1;
    bool due = false;
    d.why = nullptr;
    if (!on) {
        d.spell = 0;
    } else {
        if (inputs != d.inputs) d.givenUp = 0, d.after = 0;
        if (spell != d.spell || inputs != d.inputs) {
            d.spell = spell;
            d.inputs = inputs;
            d.from = now;
            d.wait = spell & 1 ? kAskedMs : kDarkMs;
            s->traffic.n = 0;
        }
        d.rate = busiest();
        d.serial = own && readAlong(spell, trying);
        const char *const said = claimed(&d);
        if (admission(seconds, true, own, &d.why) || (d.why = d.serial && mode == 2 ? SC("serial") : nullptr) || (d.why = said)) {   // last: it is the one that does not begin the minute anew
            if (wuji_key_news(false) > 0) (void)wuji_key_news(true);
            if (said && d.why == said) {
                if (d.after < now + kClaimMs) d.after = now + kClaimMs;
            } else {
                d.from = now;
                d.wait = kDarkMs;
            }
        }
        due = !d.why && now - d.from >= d.wait && now >= d.after;
        if (due && d.rate >= kBusy) {
            due = false;
            d.why = SC("traffic");
        }
        if (due && mode == 3) {
            WUJI_LOG("wuji sleep: %u s now, were it not for \"key 3\": serial %d, %u bytes/s\n", seconds, d.serial, d.rate);
            d.from = now;
            d.wait = kDarkMs;
        }
    }
    IOLockLock(s->lock);
    s->dark = d;
    IOLockUnlock(s->lock);
    if (d.why && d.why != was) WUJI_LOG("wuji sleep: dark, but not by itself: %s\n", d.why);
    if (!due || mode == 3) return;
    const int err = begin(seconds, false, true, own);
    IOLockLock(s->lock);
    if (err) s->dark.after = now + kRefusedMs;
    else if (s->tryUntil && ++s->tries >= kTries) s->keyMode = 0;   // the last one: after it the display stays lit
    IOLockUnlock(s->lock);
}
void worker(void *, wait_result_t) {
    State *s = gS;
    thread_set_thread_name(current_thread(), SC("wuji sleep"));
    // The probes run before ArmCpu and the root domain have started: a minute for each.
    IONotifier *notifier = nullptr;
    int rc = -1;
    bool draws = false;
    for (unsigned n = 0; n < 480 && (rc || !notifier); ++n) {
        if (!draws) draws = drawsWhenAsked();
        if (rc) rc = armcpu_sleep_register(&kBoard);
        if (!rc && !notifier && IOService::getPMRootDomain()) notifier = registerPrioritySleepWakeInterest(sleepWake, nullptr, nullptr);
        if (rc || !notifier) IOSleep(250);
    }
    WUJI_LOG("wuji sleep: %s (ArmCpu %d, notifications %d, redraw %d)\n", !rc && notifier ? SC("ready") : SC("NOT ready"), rc, notifier != nullptr, draws);
    // The hook stays in every case: a system that cannot sleep as asked does not sleep at all.
    if (rc || !notifier) return;
    if ((rc = armcpu_sleep_set_seconds(0))) {WUJI_LOG("wuji sleep: NOT ready: this ArmCpu has no timed sleep (%d)\n", rc); return;}
    IOLockLock(s->lock);
    __atomic_store_n(&s->registered, true, __ATOMIC_RELEASE);
    for (;;) {
        IOLockUnlock(s->lock);
        autoSleep();
        IOLockLock(s->lock);
        const enum wsl_turn turn = wsl_turn(&s->w, nowMs());
        if (turn == WslNothing) {
            uint64_t deadline;
            clock_interval_to_deadline(500, kMillisecondScale, &deadline);
            const bool waits = (s->w.stage >= WslQueued && s->w.stage <= WslWaking) || (s->keyMode && !s->keyOff);
            if (waits) (void)IOLockSleepDeadline(s->lock, &s->w, deadline, THREAD_UNINT);
            else (void)IOLockSleep(s->lock, &s->w, THREAD_UNINT);
            continue;
        }
        IOLockUnlock(s->lock);
        if (turn == WslStop) {
            stopAll();
        } else {
            if (turn == WslGiveUp) {
                WUJI_LOG("wuji sleep: round %u given up: %d\n", s->w.round, s->w.result);
                wuji_sleep_revoke(s->w.round);
            }
            startAgain();
        }
        IOLockLock(s->lock);
    }
}
struct Text {char *p; size_t size, n;};
void put(Text *t, const char *format, ...) {
    va_list ap;
    va_start(ap, format);
    const int n = vsnprintf(t->p + t->n, t->size - t->n, format, ap);
    va_end(ap);
    t->n = n < 0 ? t->n : t->n + (size_t)n < t->size ? t->n + (size_t)n : t->size - 1;
}
void putParts(Text *t, const char *name, const int32_t *rc, const uint32_t *ms) {
    put(t, SC("%s"), name);
    for (unsigned i = 0; i < Parts; ++i) if (rc[i] != -1) put(t, SC(" %s=%d:%u"), kParts[i], rc[i], ms[i]);
    put(t, SC("\n"));
}
}  // namespace

extern "C" int wuji_sleep_command(const char *text) {
    if (!gS) return ENOTSUP;
    uint32_t value = 0, number = 0;
    if (!strncmp(text, SC("power "), 6)) {
        if (text[6] < '0' || text[6] > '4' || (text[7] && (text[7] != '\n' || text[8]))) return EINVAL;
        IOLockLock(gS->lock);
        const int err = wuji_sleep_holds() ? EBUSY : 0;
        if (!err) gS->powerMode = text[6] - '0';
        IOLockUnlock(gS->lock);
        return err;
    }
    const int what = wsl_parse(text, &value, &number);
    if (what >= 4) {
        IOLockLock(gS->lock);
        gS->keyMode = value;
        gS->keyMost = number;
        allow(number, what == 5);
        ring();
        IOLockUnlock(gS->lock);
        if (!value) (void)wuji_user_input();
    }
    return !what ? EINVAL : what >= 4 ? 0 : what == 2 ? confirm(value, number) : begin(value, what == 3, false, false);
}

// kern.wuji_deep: 0, the round is on its way as with "N"; "ok" goes to kern.wuji_sleep.
extern "C" int wuji_deep_command(const char *text) {
    wuji_deep_ask ask;
    if (const int err = wuji_deep_parse(text, &ask)) return err;
    return !gS ? ENOTSUP : begin(ask.seconds, false, false, false, &ask);
}
extern "C" int wuji_deep_show(char *text, size_t size, size_t *length) {
    Text t = {text, size, wuji_deep_text(text, size, gS && __atomic_load_n(&gS->registered, __ATOMIC_ACQUIRE))};
    if (!t.n) put(&t, SC("deep v=1 ready=0 component=0 tag=0 passed_timer=0 passed_rtc=0\nend\n"));
    *length = t.n;
    return 0;
}

// ---- for the Wi-Fi's thread and the modem's parking, and for wuji_user_input() ----
extern "C" bool wuji_sleep_called_off(void) {return calledOff() != 0;}
extern "C" bool wuji_sleep_give_up(void) {
    State *s = gS;
    if (!s) return false;
    IOLockLock(s->lock);
    const uint32_t stage = s->w.stage;
    if (stage >= WslQueued && stage <= WslQuiet) {
        wsl_give_up(&s->w, s->w.round, ECANCELED);
        if (!s->why) s->why = SC("input");
        ring();
    }
    IOLockUnlock(s->lock);
    return stage >= WslQueued && stage <= WslRestoring;
}

// One "name=value" a word, for sleep-trial.sh and wake-check.sh. Parts are errno:milliseconds, pings answer@milliseconds into the wait.
extern "C" int wuji_sleep_text(char *text, size_t size, size_t *length) {
    State *s = gS;
    if (!s) return ENOTSUP;
    Text t = {text, size, 0};
    const uint64_t hz = counterHz();
    IOLockLock(s->lock);
    put(&t, SC("round=%u stage=%s seconds=%u result=%d why=%s ready=%d hold=%u reset_in=%u faults=%#x\n"), s->w.round, kStages[s->w.stage], s->w.seconds,
        s->w.result, s->why ? s->why : SC("-"), s->registered, wuji_sleep_hold, boot_reset_guard_left(BR_GUARD_SLEEP), faults());
    if (s->after.counter && s->before.counter)
        put(&t, SC("slept counter_ms=%llu mach_ms=%llu continuous_ms=%llu wait_ms=%llu reason=%u intid=%u waits=%u\n"),
            (s->after.counter - s->before.counter) * 1000 / hz, absMs(s->after.mach - s->before.mach),
            absMs(s->after.continuous - s->before.continuous), armcpu_sleep_stats.asleep_ticks * 1000 / hz, armcpu_sleep_stats.last_reason,
            armcpu_sleep_stats.last_intid, armcpu_sleep_wfi_count);
    put(&t, SC("pings begin=%d@%u end=%d@%u ticks=%u refused=%u failed=%u first=%d@%u last"), s->begin.rc, s->begin.at_ms, s->end.rc, s->end.at_ms, s->feed.ticks,
        s->feed.refused, s->bad, s->bad ? s->first.rc : 0, s->first.at_ms);
    for (uint32_t i = s->pings > kPings ? s->pings - kPings : 0; i < s->pings; ++i) put(&t, SC(" %d@%u"), s->ping[i % kPings].rc, s->ping[i % kPings].at_ms);
    put(&t, SC("\n"));
    for (unsigned c = 0; c < 8; ++c)
        put(&t, SC("cpu%u off=%u off_rc=%d on=%u on_rc=%d timer=%u self=%d ipi=%#x\n"), c, armcpu_sleep_stage[c], armcpu_sleep_off_rc[c],
            armcpu_sleep_on[c], armcpu_sleep_on_rc[c], armcpu_core_timer[c] - s->timers[c], gSelf[c], gCrossed[c]);
    putParts(&t, SC("stopped"), s->stopped, s->stoppedMs);
    putParts(&t, SC("back"), s->back, s->backMs);
    put(&t, SC("key mode=%u off=%s line=%d own=%d noise=%u raised=%u other_reset=%u\n"), s->keyMode, s->keyOff ? s->keyOff : SC("-"), wuji_key_state, s->own,
        s->noise, s->raised, otherReset());
    put(&t, SC("dark spell=%u quiet_ms=%llu wait_ms=%u later_ms=%llu given_up=%u inputs=%u most=%u minutes=%d cpu=%d serial=%d rate=%u why=%s\n"), wuji_dark_spell, s->dark.spell ? nowMs() - s->dark.from : 0,
        s->dark.wait, s->dark.after > nowMs() ? s->dark.after - nowMs() : 0, s->dark.givenUp, wuji_inputs, s->keyMost, s->dark.minutes,
        s->dark.cpu, s->dark.serial, s->dark.rate, s->dark.why ? s->dark.why : SC("-"));
    put(&t, SC("picture fresh=%u asked=%u heard=%u\n"), native_legacy_picture[0], native_legacy_picture[1], native_legacy_picture[2]);
    const Power &p = s->power;
    put(&t, SC("power=%u active=%u psci_rc=%d psci_ok=%u psci_fail=%u ddr_claim=%d ddr_down=%d ddr_up=%d down_retry=%u up_retry=%u\n"),
        s->powerMode, p.active, p.rc, p.ok, p.failed, p.claim, p.down, p.up, p.downRetries, p.upRetries);
    IOLockUnlock(s->lock);
    *length = t.n;
    return 0;
}

extern "C" void wuji_sleep_probe(void) {
    unsigned on = 0;
    if (gS || !PE_parse_boot_argn(SC("wuji-sleep"), &on, sizeof on) || (on != 1 && on != 2)) return;
    State *s = static_cast<State *>(IOMallocZero(sizeof(State)));
    if (s) s->power.claim = s->power.down = s->power.up = -1;
    if (s && on == 2) s->keyMode = 2;
    if (s && (s->lock = IOLockAlloc()) && (s->deepLock = IOLockAlloc()) && native_legacy_freeze_init()) gS = s;
    armcpu_sleep_fault_hook = cpuFault;
    __atomic_store_n(&wuji_sleep_pm_hook, pmHook, __ATOMIC_RELEASE);   // from here on nothing but a round can put the system to sleep
    if (!gS) return;
    allow(0, false);
    thread_t t = nullptr;
    if (kernel_thread_start(worker, nullptr, &t) == KERN_SUCCESS) thread_deallocate(t);
}
