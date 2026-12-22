// SPDX-License-Identifier: BSD-2-Clause-Patent
// The whole machine's timed sleep: kern.wuji_sleep, only with the boot-arg wuji-sleep=1. "N" (5..7200) puts the system to sleep for N
// seconds; the hypervisor's timer wakes it. The rules are WujiSleepCore.h's; this file is who calls whom.
//   the sysctl's writer     checks that nothing needs the machine, arms the reset (BR_GUARD_SLEEP), hands the request to the root domain
//   sleepWake               the root domain's last word to kernel clients: answered once the worker has stopped the drivers
//   the worker              stops the drivers one after the other, starts them again, looks whether each one works. The only thread that
//                           does either, so the two can never overlap
//   pmHook                  xnu patch macos-0095, on the power manager's work loop. Enter: programs are suspended, all cores still run:
//                           the last looks and the disk; its 0 leaves the cores alone and goes through the wake as it is
//   waitBegins/Tick/Ends    ArmCpu's board calls: the boot core with interrupts off and no other core running: no lock, no log
// Every failure before the cores stop starts the drivers again. What cannot be trusted afterwards (a core, the interrupt enables, the disk)
// stops the watchdog's pings: the hypervisor resets the tablet 30 s later.
// The reset armed at the start is only ever shortened, and only "ok ROUND" from the computer takes it away after a sleep.
#ifdef WUJI_SLEEP_HOST_TEST
#include "fake.h"
#else
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include "WujiLog.h"
#endif
#include "BootResetCore.h"
#include "WujiSensors.h"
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
constexpr uint32_t kWokeByTimer = 2;   // ArmcpuWakeTimer

extern "C" {
// ArmCpu (patches/ArmCpu/wuji-sleep-timed.patch)
int armcpu_sleep_register(const struct armcpu_sleep_board *);
int armcpu_sleep_set_seconds(uint32_t);
extern void (*armcpu_sleep_fault_hook)(uint32_t);
extern volatile struct armcpu_sleep_stats armcpu_sleep_stats;
extern volatile uint32_t armcpu_sleep_faults, armcpu_sleep_stage[8], armcpu_sleep_wfi_count;
extern volatile int32_t armcpu_sleep_off_rc[8], armcpu_smp_psci_rc[8];
extern volatile uint32_t armcpu_core_timer[8];
// xnu: macos-0095, 0096, 0098
extern int (*wuji_sleep_pm_hook)(int, uint32_t);
IOReturn wuji_sleep_submit(uint32_t round);
void wuji_sleep_revoke(uint32_t round);
int wuji_ufs_sleep_quiesce(uint32_t ms);
int wuji_ufs_sleep_resume(void);
extern volatile uint32_t wuji_cpu_slept;
int sync(void *p, void *uap, int32_t *retval);   // bsd/vfs/vfs_syscalls.c: every mount, MNT_NOWAIT
unsigned int cpu_broadcast_xcall_simple(boolean_t self, void (*func)(void *), void *parm);
processor_t cpu_to_processor(int cpu);
processor_t thread_bind(processor_t);
int cpu_number(void);
kern_return_t thread_terminate(thread_t);
// the board
void boot_reset_watchdog_stop(void);
int boot_reset_watchdog_ping(void), boot_reset_watchdog_alive(uint32_t s);
int boot_reset_guard(unsigned which, uint32_t seconds);
uint32_t boot_reset_guard_left(unsigned which);
int wuji_display_sleep(uint32_t limit);
void wuji_display_wake(void);
bool wuji_display_awake(void), wuji_dpu_busy(void);
int wuji_touch_sleep(uint32_t limit), wuji_touch_woke(void);
void wuji_touch_wake(void);
int wuji_wifi_sleep(uint32_t limit);
void wuji_wifi_resume(void);
bool wuji_wifi_ready(void);
bool wuji_audio_busy(void);
int wuji_audio_sleep(uint32_t limit);
void wuji_audio_resume(void);
bool wuji_gpu_quiet(void), wuji_gpu_woke(void);
bool wuji_video_busy(void), wuji_cam_stream_busy(void), wuji_mpss_busy(void);
int32_t wuji_battery_age(void);
extern volatile uint64_t native_battery_at;
extern volatile uint32_t native_legacy_transfer_calls;   // LegacyDisplayProbe.cpp: pictures handed over
void wuji_battery_ask(void), wuji_soccp_look(void);
extern volatile int32_t native_battery_stats[16];
extern volatile uint32_t wuji_usb_stats[8];
}
// The build script says whether WujiUsbCdc.c has it: arm64e links no weak import without a target. 0: it is being rebuilt.
#if WUJI_USB_RESTART
extern "C" int wuji_usb_cdc_restart(void);
#else
static int wuji_usb_cdc_restart(void) {return ENXIO;}
#endif

namespace {
#define SC(literal) ([]() -> const char * { \
    static const char wuji_sleep_words[] __attribute__((section("__DATA_CONST,__const"))) = literal; \
    return wuji_sleep_words; \
}())
#define SL_CONST __attribute__((section("__DATA_CONST,__const")))

enum {PmCancelled = 1, PmEnter, PmWoke};                       // macos-0095
enum Part {Cores, Display, Touch, Sensors, Wifi, Audio, Files, Gpu, Usb, Battery, Disk, Parts};
constexpr char kParts[Parts][8] SL_CONST = {"cores", "display", "touch", "sensors", "wifi", "audio", "files", "gpu", "usb", "battery", "disk"};
constexpr char kStages[WslStages][12] SL_CONST = {"idle", "queued", "quieting", "quiet", "entering", "asleep", "waking", "restoring", "awake",
                                                  "done", "cancelled"};
// How long each part may take to stop, ms: 21 s together, under the 28 s asked of the root domain (it gives at most 30).
constexpr uint16_t kStopMs[Parts] SL_CONST = {2000, 3000, 1000, 2500, 3000, 3000, 5000, 1000, 500, 0, 0};
constexpr uint32_t kAckUs = 28000000, kDiskMs = 3000;
// And to work again. The reset comes WSL_GUARD_AWAKE_S after the wait, the computer's answer included.
constexpr uint16_t kBackMs[Parts] SL_CONST = {5000, 20000, 4500, 8000, 10000, 0, 0, 0, 15000, 8000, 0};

struct Clocks {uint64_t counter, mach, continuous;};
struct Ping {uint32_t at_ms; int32_t rc;};
constexpr uint32_t kPings = 8;
struct State {
    IOLock *lock;
    wsl w;
    bool registered, ackOwed, slept, streaming;
    volatile uint32_t faults;                                  // the cores (ArmCpu's bits), 0x100 the disk, 0x200 the USB
    void *ackRef;
    const char *why;                                           // what refused or failed, for the reader
    int32_t stopped[Parts], back[Parts];                       // -1: not asked
    uint32_t stoppedMs[Parts], backMs[Parts];
    uint32_t cores, pictures, samples, usbPasses, timers[8];
    uint64_t batteryAt;
    Clocks before, after;
    // the wait's own, written on the boot core only
    wsl_feed feed;
    Ping begin, end, ping[kPings];
    uint32_t pings;
    bool diskHeld;
};
State *gS;
volatile uint32_t gSyncBusy, gCrossBusy, gCrossed[8];

#ifndef WUJI_SLEEP_HOST_TEST
uint64_t counter() {uint64_t v; __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(v)); return v;}
uint64_t counterHz() {uint64_t v; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v)); return v ? v : 19200000;}
#endif
uint64_t absMs(uint64_t t) {uint64_t ns; absolutetime_to_nanoseconds(t, &ns); return ns / 1000000;}
uint64_t nowMs() {return absMs(mach_absolute_time());}
Clocks clocks() {return {counter(), mach_absolute_time(), mach_continuous_time()};}

void guardShrink(uint32_t seconds) {if (boot_reset_guard_left(BR_GUARD_SLEEP) > seconds) (void)boot_reset_guard(BR_GUARD_SLEEP, seconds);}
void untrusted(uint32_t bits) {(void)__atomic_fetch_or(&gS->faults, bits, __ATOMIC_ACQ_REL); boot_reset_watchdog_stop();}

// ---- the wait: the boot core, interrupts off ----
void notePing(Ping *p, bool allowed) {*p = {(uint32_t)((counter() - gS->feed.from) * 1000 / counterHz()), allowed ? boot_reset_watchdog_ping() : -1};}
void waitBegins() {
    guardShrink(gS->w.seconds + WSL_GUARD_ENTER_S);
    const bool ok = wsl_feed_begin(&gS->feed, gS->w.seconds, counter(), counterHz());
    notePing(&gS->begin, ok);
}
void waitTick() {
    const bool ok = wsl_feed_tick(&gS->feed, counter(), counterHz());
    notePing(&gS->ping[gS->pings % kPings], ok);
    gS->pings++;
}
void waitEnds() {
    guardShrink(WSL_GUARD_AWAKE_S);
    const bool ok = wsl_feed_end(&gS->feed, counter());
    notePing(&gS->end, ok);
}
int wakes(uint32_t) {return 0;}                                // no line wakes it: only the timer
const armcpu_sleep_board kBoard SL_CONST = {waitBegins, wakes, waitEnds, nullptr, 0, waitTick, WSL_TICK_S};
void cpuFault(uint32_t faults) {untrusted(faults);}            // also on the boot core with interrupts off

// ---- parts that need a thread of their own ----
void syncThread(void *, wait_result_t) {
    (void)sync(nullptr, nullptr, nullptr);
    __atomic_store_n(&gSyncBusy, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}
void crossNote(void *mask) {(void)__atomic_fetch_or(static_cast<volatile uint32_t *>(mask), 1u << (cpu_number() & 31), __ATOMIC_RELAXED);}
// From every core to every core, itself included. A core that no longer takes its signals holds this thread, not the worker.
void crossThread(void *, wait_result_t) {
    for (int c = 0; c < 8; ++c) {
        const processor_t p = cpu_to_processor(c);
        if (!p) continue;
        (void)thread_bind(p);
        thread_block(THREAD_CONTINUE_NULL);
        IOSleep(2);                                            // this core's own timer
        (void)cpu_broadcast_xcall_simple(TRUE, crossNote, const_cast<uint32_t *>(&gCrossed[c]));
    }
    (void)thread_bind(PROCESSOR_NULL);
    __atomic_store_n(&gCrossBusy, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}
// One at a time; ETIMEDOUT leaves it running, and the next call then finds it busy.
int onThread(volatile uint32_t *busy, thread_continue_t run, uint32_t limit) {
    if (__atomic_exchange_n(busy, 1u, __ATOMIC_ACQ_REL)) return EBUSY;
    thread_t t = nullptr;
    if (kernel_thread_start(run, nullptr, &t) != KERN_SUCCESS) {__atomic_store_n(busy, 0u, __ATOMIC_RELEASE); return ENOMEM;}
    thread_deallocate(t);
    for (uint32_t ms = 0; __atomic_load_n(busy, __ATOMIC_ACQUIRE); ms += 5) {
        if (ms >= limit) return ETIMEDOUT;
        IOSleep(5);
    }
    return 0;
}
// want 0: takes the cores that answer now as those that have to answer after the sleep.
int crossed(uint32_t *want, uint32_t limit) {
    if (__atomic_load_n(&gCrossBusy, __ATOMIC_ACQUIRE)) return EBUSY;
    for (volatile uint32_t &m : gCrossed) m = 0;
    if (const int err = onThread(&gCrossBusy, crossThread, limit)) return err;
    if (!*want) *want = gCrossed[cpu_number() & 7];
    for (unsigned c = 0; c < 8; ++c) if (gCrossed[c] != (*want >> c & 1 ? *want : 0)) return EIO;
    return *want ? 0 : EIO;
}

// ---- what the drivers are asked ----
// The debug channel to the computer: the controller runs, its thread too, and the computer has set it up.
int usbState() {
    wuji_usb_cdc_link l;
    wuji_usb_cdc_get_link(&l);
    return wuji_usb_stats[0] != 3 || l.failed ? EIO : l.configured ? 0 : ENOTCONN;
}
int waitFor(uint32_t limit, bool (*done)()) {
    for (uint32_t ms = 0; !done(); ms += 20) {
        if (ms >= limit) return ETIMEDOUT;
        IOSleep(20);
    }
    return 0;
}
int stopPart(unsigned part, uint32_t limit) {
    State *s = gS;
    switch (part) {
    case Cores: s->cores = 0; return crossed(&s->cores, limit);
    case Display: return wuji_display_sleep(limit);
    case Touch: return wuji_touch_sleep(limit);
    case Sensors: s->streaming = wuji_sensors_streaming() != 0; return wuji_sns_sleep(limit);
    case Wifi: return wuji_wifi_sleep(limit);
    case Audio: return wuji_audio_sleep(limit);
    case Files: return onThread(&gSyncBusy, syncThread, limit);
    case Gpu: return waitFor(limit, wuji_gpu_quiet);
    case Usb: {
        const uint32_t passes = wuji_usb_stats[6];
        IOSleep(200);
        return wuji_usb_stats[6] == passes ? EIO : usbState();
    }
    default: return 0;
    }
}
// Given up before the part's turn came: it never stopped, and has nothing to show for being back.
bool asked(unsigned part) {return part == Battery ? gS->slept : gS->stopped[part] != -1;}
// Started all at once, in the order the machine needs them; none of these waits.
void startParts() {
    State *s = gS;
    IOLockLock(s->lock);
    for (unsigned c = 0; c < 8; ++c) s->timers[c] = armcpu_core_timer[c];
    IOLockUnlock(s->lock);
    __atomic_store_n(&wuji_cpu_slept, 1u, __ATOMIC_RELEASE);
    s->usbPasses = wuji_usb_stats[6];
    s->pictures = native_legacy_transfer_calls;
    wuji_display_wake();
    if (asked(Touch)) wuji_touch_wake();
    wuji_soccp_look();
    s->batteryAt = __atomic_load_n(&native_battery_at, __ATOMIC_ACQUIRE);   // Mach time stood still: the age says nothing
    wuji_battery_ask();
    s->samples = (uint32_t)wuji_sensors_accel[3];
    wuji_sns_wake();
    wuji_audio_resume();
    wuji_wifi_resume();
}
bool displayBack() {return wuji_display_awake() && native_legacy_transfer_calls != gS->pictures;}
bool touchBack() {return wuji_touch_woke() != 0;}
bool samplesBack() {return (uint32_t)wuji_sensors_accel[3] != gS->samples;}
bool batteryBack() {const uint64_t at = __atomic_load_n(&native_battery_at, __ATOMIC_ACQUIRE); return at && at != gS->batteryAt;}
bool usbBack() {return wuji_usb_stats[6] != gS->usbPasses && !usbState();}
int partBack(unsigned part, uint32_t limit) {
    State *s = gS;
    switch (part) {
    case Cores: return s->cores ? crossed(&s->cores, limit) : 0;
    case Display: return waitFor(limit, displayBack);
    case Touch: return waitFor(limit, touchBack) ? ETIMEDOUT : wuji_touch_woke() < 0 ? EIO : 0;
    case Sensors: return s->streaming ? waitFor(limit, samplesBack) : 0;
    case Wifi: return waitFor(limit, wuji_wifi_ready);
    case Gpu: return wuji_gpu_woke() ? 0 : EIO;
    case Battery: return native_battery_stats[0] < 4 ? 0 : waitFor(limit, batteryBack);
    case Usb: {
        const int err = waitFor(limit, usbBack);
        if (!err || usbState() != EIO) return err;             // a computer that is asleep or gone: the armed reset decides
        if (!wuji_usb_cdc_restart()) return waitFor(limit, usbBack);
        untrusted(0x200);                                      // nobody could ever say ok
        return EIO;
    }
    default: return 0;
    }
}

// ---- the worker ----
IOReturn sleepWake(void *, void *, natural_t, IOService *, void *, vm_size_t);
void because(const char *why) {IOLockLock(gS->lock); gS->why = why; IOLockUnlock(gS->lock);}
uint32_t faults() {return __atomic_load_n(&gS->faults, __ATOMIC_ACQUIRE);}
void record(int32_t *rc, uint32_t *ms, unsigned part, int32_t value, uint64_t from) {
    IOLockLock(gS->lock);
    rc[part] = value;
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
void startAgain() {
    State *s = gS;
    startParts();
    static const uint8_t order[] SL_CONST = {Cores, Usb, Display, Touch, Gpu, Battery, Sensors, Audio, Wifi};
    bool good = true;
    for (const uint8_t part : order) {
        if (!asked(part)) continue;
        const uint64_t from = nowMs();
        const int err = partBack(part, kBackMs[part]);
        record(s->back, s->backMs, part, err, from);
        good = good && !err;
        if (err) WUJI_LOG("wuji sleep: round %u: %s is not back: %d\n", s->w.round, kParts[part], err);
    }
    IOLockLock(s->lock);
    wsl_restored(&s->w, nowMs());
    const wsl w = s->w;
    const bool slept = s->slept;
    IOLockUnlock(s->lock);
    if (!slept && good && !faults()) (void)boot_reset_guard(BR_GUARD_SLEEP, 0);   // the machine never stopped: nothing for the computer to judge
    WUJI_LOG("wuji sleep: round %u %s: result %d, drivers %s, faults %#x, reset in %u s\n", w.round, kStages[w.stage], w.result,
             good ? SC("back") : SC("NOT all back"), faults(), boot_reset_guard_left(BR_GUARD_SLEEP));
}
void stopAll() {
    State *s = gS;
    static const uint8_t order[] SL_CONST = {Cores, Display, Touch, Sensors, Wifi, Audio, Files, Gpu, Usb};
    int err = 0;
    for (const uint8_t part : order) {
        IOLockLock(s->lock);
        err = s->w.abort;
        IOLockUnlock(s->lock);
        if (err) break;
        const uint64_t from = nowMs();
        err = stopPart(part, kStopMs[part]);
        record(s->stopped, s->stoppedMs, part, err, from);
        if (err) {because(kParts[part]); break;}
    }
    IOLockLock(s->lock);
    err = wsl_stopped(&s->w, err, nowMs());
    IOLockUnlock(s->lock);
    if (err) {
        WUJI_LOG("wuji sleep: round %u given up: %s: %d\n", s->w.round, s->why ? s->why : SC("asked"), err);
        wuji_sleep_revoke(s->w.round);
    } else {
        WUJI_LOG("wuji sleep: round %u: drivers stopped (cores %#x)\n", s->w.round, s->cores);
    }
    acknowledge();
    if (err) startAgain();
}
void worker(void *, wait_result_t) {
    State *s = gS;
    thread_set_thread_name(current_thread(), SC("wuji sleep"));
    // The probes run before ArmCpu and the root domain have started: a minute for each.
    IONotifier *notifier = nullptr;
    int rc = -1;
    for (unsigned n = 0; n < 480 && (rc || !notifier); ++n) {
        if (rc) rc = armcpu_sleep_register(&kBoard);
        if (!rc && !notifier && IOService::getPMRootDomain()) notifier = registerSleepWakeInterest(sleepWake, nullptr, nullptr);
        if (rc || !notifier) IOSleep(250);
    }
    WUJI_LOG("wuji sleep: %s (ArmCpu %d, notifications %d)\n", !rc && notifier ? SC("ready") : SC("NOT ready"), rc, notifier != nullptr);
    if (rc || !notifier) return;                               // the hook stays: no sleep at all on this boot
    IOLockLock(s->lock);
    s->registered = true;
    for (;;) {
        const enum wsl_turn turn = wsl_turn(&s->w, nowMs());
        if (turn == WslNothing) {
            uint64_t deadline;
            clock_interval_to_deadline(500, kMillisecondScale, &deadline);
            const bool waits = s->w.stage >= WslQueued && s->w.stage <= WslWaking;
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
void ring() {IOLockWakeup(gS->lock, &gS->w, false);}           // with the lock held

// The root domain's notifications, on its work loop: never waits.
IOReturn sleepWake(void *, void *, natural_t message, IOService *, void *argument, vm_size_t) {
    State *s = gS;
    if (message != kIOMessageSystemWillSleep || !argument) return kIOReturnSuccess;
    auto *change = static_cast<IOPowerStateChangeNotification *>(argument);
    IOLockLock(s->lock);
    if (wsl_will_sleep(&s->w, nowMs())) {
        s->ackRef = change->powerRef;
        s->ackOwed = true;
        change->returnValue = kAckUs;
        ring();
    }
    IOLockUnlock(s->lock);
    return kIOReturnSuccess;
}

// ---- the power manager's hook ----
int lastLooks() {
    State *s = gS;
    if (!boot_reset_watchdog_alive(15)) {because(SC("watchdog")); return ENXIO;}
    if (boot_reset_guard_left(BR_GUARD_SLEEP) < s->w.seconds + 30) {because(SC("time")); return ETIMEDOUT;}
    if (wuji_dpu_busy()) {because(kParts[Display]); return EBUSY;}
    if (waitFor(500, wuji_gpu_quiet)) {because(kParts[Gpu]); return EBUSY;}
    if (const int err = usbState()) {because(kParts[Usb]); return err;}
    const uint64_t from = nowMs();
    int err = wuji_ufs_sleep_quiesce(kDiskMs);
    record(s->stopped, s->stoppedMs, Disk, err, from);
    if (err) {because(kParts[Disk]); return err;}
    s->diskHeld = true;
    armcpu_sleep_stats.last_reason = 0;                        // the last round's
    if ((err = armcpu_sleep_set_seconds(s->w.seconds))) {because(kParts[Cores]); return ENXIO;}
    return 0;
}
void diskBack() {
    State *s = gS;
    if (!s->diskHeld) return;
    s->diskHeld = false;
    const uint64_t from = nowMs();
    const int err = wuji_ufs_sleep_resume();
    record(s->back, s->backMs, Disk, err, from);
    if (err) untrusted(0x100);
}
int pmHook(int event, uint32_t round) {
    State *s = gS;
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
    diskBack();
    IOLockLock(s->lock);
    s->after = after;
    if (s->w.stage == WslAsleep && armcpu_sleep_stats.last_reason != kWokeByTimer) s->w.result = EIO;
    wsl_woke(&s->w, nowMs());
    ring();
    IOLockUnlock(s->lock);
    return 1;
}

// What needs the machine now. 0, or an errno and its name.
int admission(uint32_t seconds, const char **why) {
    State *s = gS;
    *why = SC("setup");
    if (!s->registered || faults()) return ENXIO;
    *why = SC("watchdog");
    if (!boot_reset_watchdog_alive(15)) return ENXIO;
    *why = SC("modem");
    if (wuji_mpss_busy()) return EBUSY;
    *why = SC("camera");
    if (wuji_cam_stream_busy()) return EBUSY;
    *why = SC("video");
    if (wuji_video_busy()) return EBUSY;
    *why = kParts[Audio];
    if (wuji_audio_busy()) return EBUSY;
    *why = kParts[Usb];
    if (usbState()) return EBUSY;
    *why = kParts[Battery];
    // Nobody looks after the battery meanwhile: a longer sleep needs a fresh reading, 20 % or a charger, and under 45 degrees.
    const int32_t age = wuji_battery_age(), flags = native_battery_stats[5];
    if (seconds >= 60 && (age < 0 || age > 90 || (native_battery_stats[1] < 20 && !(flags & 2)) || native_battery_stats[4] > 4500)) return EBUSY;
    *why = nullptr;
    return 0;
}
int begin(uint32_t seconds) {
    State *s = gS;
    const char *why = nullptr;
    int err = admission(seconds, &why);
    IOLockLock(s->lock);
    if (!wsl_free(&s->w)) {err = EBUSY; why = nullptr;}         // the round under way keeps its own story
    else s->why = why;
    if (!err) err = wsl_begin(&s->w, seconds, nowMs());
    if (err) {IOLockUnlock(s->lock); return err;}
    const uint32_t round = s->w.round;
    for (unsigned i = 0; i < Parts; ++i) {s->stopped[i] = s->back[i] = -1; s->stoppedMs[i] = s->backMs[i] = 0;}
    s->before = s->after = Clocks{};
    s->feed = wsl_feed{};
    s->begin = s->end = Ping{0, -1};
    s->pings = 0;
    s->slept = false;
    // Under the lock: a round that fails here is over before anyone hears of it.
    err = boot_reset_guard(BR_GUARD_SLEEP, seconds + WSL_GUARD_S);
    if (err) s->why = SC("watchdog");
    else if (wuji_sleep_submit(round) != kIOReturnSuccess) {err = EBUSY; s->why = SC("power manager"); (void)boot_reset_guard(BR_GUARD_SLEEP, 0);}
    if (err) wsl_refused(&s->w, err, nowMs());
    ring();
    IOLockUnlock(s->lock);
    WUJI_LOG("wuji sleep: round %u: %u s asked: %d\n", round, seconds, err);
    return err;
}
int confirm(uint32_t round) {
    State *s = gS;
    IOLockLock(s->lock);
    const int err = wsl_confirm(&s->w, round, boot_reset_guard_left(BR_GUARD_SLEEP), faults(), nowMs());
    if (!err) (void)boot_reset_guard(BR_GUARD_SLEEP, 0);
    IOLockUnlock(s->lock);
    WUJI_LOG("wuji sleep: round %u confirmed: %d\n", round, err);
    return err;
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
    uint32_t value = 0;
    const int what = wsl_parse(text, &value);
    return !what ? EINVAL : what == 1 ? begin(value) : confirm(value);
}

// One "name=value" a word, for sleep-trial.sh and wake-check.sh. Parts are errno:milliseconds, pings answer@milliseconds into the wait.
extern "C" int wuji_sleep_text(char *text, size_t size, size_t *length) {
    State *s = gS;
    if (!s) return ENOTSUP;
    Text t = {text, size, 0};
    const uint64_t hz = counterHz();
    IOLockLock(s->lock);
    put(&t, SC("round=%u stage=%s seconds=%u result=%d why=%s ready=%d reset_in=%u faults=%#x\n"), s->w.round, kStages[s->w.stage], s->w.seconds,
        s->w.result, s->why ? s->why : SC("-"), s->registered, boot_reset_guard_left(BR_GUARD_SLEEP), faults());
    if (s->after.counter && s->before.counter)
        put(&t, SC("slept counter_ms=%llu mach_ms=%llu continuous_ms=%llu wait_ms=%llu reason=%u intid=%u waits=%u\n"),
            (s->after.counter - s->before.counter) * 1000 / hz, absMs(s->after.mach - s->before.mach),
            absMs(s->after.continuous - s->before.continuous), armcpu_sleep_stats.asleep_ticks * 1000 / hz, armcpu_sleep_stats.last_reason,
            armcpu_sleep_stats.last_intid, armcpu_sleep_wfi_count);
    put(&t, SC("pings begin=%d@%u end=%d@%u ticks=%u refused=%u last"), s->begin.rc, s->begin.at_ms, s->end.rc, s->end.at_ms, s->feed.ticks,
        s->feed.refused);
    for (uint32_t i = s->pings > kPings ? s->pings - kPings : 0; i < s->pings; ++i) put(&t, SC(" %d@%u"), s->ping[i % kPings].rc, s->ping[i % kPings].at_ms);
    put(&t, SC("\n"));
    for (unsigned c = 0; c < 8; ++c)
        put(&t, SC("cpu%u stage=%u off=%d on=%d timer=%u ipi=%#x\n"), c, armcpu_sleep_stage[c], armcpu_sleep_off_rc[c], armcpu_smp_psci_rc[c],
            armcpu_core_timer[c] - s->timers[c], gCrossed[c]);
    putParts(&t, SC("stopped"), s->stopped, s->stoppedMs);
    putParts(&t, SC("back"), s->back, s->backMs);
    IOLockUnlock(s->lock);
    *length = t.n;
    return 0;
}

extern "C" void wuji_sleep_probe(void) {
    unsigned on = 0;
    if (gS || !PE_parse_boot_argn(SC("wuji-sleep"), &on, sizeof on) || on != 1) return;
    State *s = static_cast<State *>(IOMallocZero(sizeof(State)));
    if (!s || !(s->lock = IOLockAlloc())) return;
    gS = s;
    armcpu_sleep_fault_hook = cpuFault;
    __atomic_store_n(&wuji_sleep_pm_hook, pmHook, __ATOMIC_RELEASE);   // from here on nothing but a round can put the system to sleep
    thread_t t = nullptr;
    if (kernel_thread_start(worker, nullptr, &t) == KERN_SUCCESS) thread_deallocate(t);
}
