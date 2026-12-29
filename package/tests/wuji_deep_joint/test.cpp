// Joint host test: REAL WujiSleep.cpp + REAL WujiDeep.cpp + REAL QcomSmem.c + fake devices.
// Covers single-device rounds ("0 10 display", "1 10 display"), rest=EIO (normal & 28 s timeout), back failure,
// lastLooks failure before disk freeze, and depth-4 sound 8999 ms / 4999..9000 ms (+ +/-1 us) cancellation with
// gpu & radio stopped (reverse recovery, zero ack/thaw/startParts before recovery completes, and recovery failure/re-entry).
#include <functional>
#include <map>
#include <memory>
#include <sys/wait.h>
#include "WujiSleep.cpp"
#define WUJI_DEEP_HOST_TEST 1
#define WUJI_JOINT_HAVE_ERRNO 1
#include "WujiDeep.h"
#include "QcomSmem.h"
#include "Sm8850Platform/Sm8850RpmhSleep.h"

#if defined(__has_feature)
#if __has_feature(thread_sanitizer)
extern "C" {
#define NOTE(n) void __tsan_volatile_read##n(void *) {} void __tsan_volatile_write##n(void *) {} \
    void __tsan_unaligned_volatile_read##n(void *) {} void __tsan_unaligned_volatile_write##n(void *) {}
NOTE(1) NOTE(2) NOTE(4) NOTE(8) NOTE(16)
}
#endif
#endif

extern "C" void joint_deep_allow_all(void);

#ifndef FAST
#define FAST 40
#endif

static std::atomic<int> gBad{0}, gChecks{0};
static const char *gCase = "";
#define CHECK(c) do {gChecks++; if (!(c)) {gBad++; fprintf(stderr, "FAIL %s:%d: %s\n", gCase, __LINE__, #c);}} while (0)
#define EQ(a, b) do {gChecks++; long long x_ = (long long)(a), y_ = (long long)(b); if (x_ != y_) {gBad++; fprintf(stderr, "FAIL %s:%d: %s=%lld != %lld\n", gCase, __LINE__, #a, x_, y_);}} while (0)

// ---- Shared world & time ----
struct Region {uint64_t pa; std::vector<uint32_t> words;};
struct FakeDev {
    std::atomic<int> restRc{0}, offRc{0}, backRc{0};
    std::atomic<bool> down{false};
    std::atomic<uint32_t> restLimit{0}, backLimit{0}, restCalls{0}, offCalls{0}, backCalls{0};
    std::atomic<uint32_t> restSleepMs{0}, backSleepMs{0};
    std::atomic<uint64_t> restVirtUs{0};
    std::function<void(uint32_t)> onRest, onBack;
    std::function<void(int)> onBackDone;
};

static struct JointWorld {
    // Clock: real accelerated clock by default, plus optional deterministic virtual-tick freeze/advance during rest budget tests
    std::atomic<uint64_t> jumpNs{0}, awakeBaseNs{0};
    std::atomic<bool> virtClock{false}, armFreezeAtGpu{false}, freezeOnUsbStop{false};
    std::atomic<uint64_t> virtTicks{1000ull * 19200000ull};
    // Hardware regions for WujiDeep.cpp
    std::vector<std::unique_ptr<Region>> regions;
    std::map<std::string, uint32_t> rpmhNames;
    std::map<uint32_t, uint32_t> rpmhSeen;
    std::vector<uint32_t> rpmhOrder;
    std::atomic<bool> rpmhClaimed{false};
    uint8_t pmic[256] = {};
    // Sleep / PM / drivers
    std::atomic<int> gpuQuiet{1}, diskRc{0}, finish{0}, acks{0}, sleeps{0}, diskHeld{0}, startPartsSeen{0};
    std::atomic<uint32_t> guardLeft{0};
    std::atomic<int> backInside{0}, backTwice{0};
    std::atomic<bool> pmUnanswered{false};
    std::mutex pmSyncM; std::condition_variable pmSyncCv;
    std::mutex tm, logm;
    std::vector<std::string> trace;
    std::string log;
    FakeDev devs[6];                                            // 0:gpu, 1:radio, 2:sound, 3:media, 4:display, 5:usb
    volatile uint32_t *at(uint64_t pa) {
        for (auto &r : regions) if (pa >= r->pa && pa < r->pa + 4 * r->words.size()) return &r->words[(pa - r->pa) / 4];
        return nullptr;
    }
    void set(uint64_t pa, uint32_t v) {*at(pa) = v;}
    uint32_t get(uint64_t pa) {return *at(pa);}
    void region(uint64_t pa, size_t bytes) {regions.emplace_back(new Region{pa, std::vector<uint32_t>(bytes / 4)});}
} JW;

static void mark(const char *w) {std::lock_guard<std::mutex> g(JW.tm); JW.trace.push_back(w);}
static std::string traced() {
    std::lock_guard<std::mutex> g(JW.tm);
    std::string s;
    for (auto &t : JW.trace) {s += t; s += ' ';}
    return s;
}
static bool hasBefore(const std::string &t, const char *a, const char *b) {
    const size_t ia = t.find(a), ib = t.find(b);
    return ia != std::string::npos && ib != std::string::npos && ia < ib;
}

static uint64_t wallNs() {timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;}
static const uint64_t gT0 = wallNs();
static uint64_t realAwakeNs() {return (wallNs() - gT0) * FAST + 100000000000ull + JW.awakeBaseNs.load(std::memory_order_acquire);}
static uint64_t awakeNs() {
    if (JW.virtClock.load(std::memory_order_acquire)) return JW.virtTicks.load(std::memory_order_acquire) * 125ull / 3ull * 5ull / 4ull; // ticks*1e9/19.2e6 = ticks*625/12
    return realAwakeNs();
}
static uint64_t allNs() {return awakeNs() + JW.jumpNs.load(std::memory_order_acquire);}
static void freezeClockNow() {
    JW.virtTicks.store((uint64_t)((__uint128_t)(realAwakeNs() + JW.jumpNs.load(std::memory_order_acquire)) * 19200000ull / 1000000000ull), std::memory_order_release);
    JW.virtClock.store(true, std::memory_order_release);
}
static void unfreezeClockNow() {
    const uint64_t curVirtNs = awakeNs();
    const uint64_t baseRaw = (wallNs() - gT0) * FAST + 100000000000ull;
    if (curVirtNs > baseRaw) JW.awakeBaseNs.store(curVirtNs - baseRaw, std::memory_order_release);
    JW.virtClock.store(false, std::memory_order_release);
}

uint64_t counterHz() {return 19200000;}
uint64_t counter() {
    if (JW.virtClock.load(std::memory_order_acquire)) return JW.virtTicks.load(std::memory_order_acquire);
    return (uint64_t)((__uint128_t)allNs() * 19200000ull / 1000000000ull);
}
uint64_t rings() {return counter() + 19200000ull * 10;}
void waitOn() {JW.jumpNs += 10000000000ull;}
uint64_t mach_absolute_time() {return awakeNs() * 3 / 125;}
uint64_t mach_continuous_time() {return allNs() * 3 / 125;}
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t * 125 / 3;}
void clock_interval_to_deadline(uint32_t n, uint32_t scale, uint64_t *d) {*d = mach_absolute_time() + (uint64_t)n * scale * 3 / 125;}
extern "C" void IOSleep(unsigned ms) {
    if (JW.virtClock.load(std::memory_order_acquire)) {JW.virtTicks += (uint64_t)ms * 19200ull; return;}
    timespec t = {(time_t)(ms / FAST / 1000), (long)((uint64_t)ms * 1000000 / FAST % 1000000000)};
    nanosleep(&t, nullptr);
}
extern "C" void IODelay(unsigned us) {
    if (JW.virtClock.load(std::memory_order_acquire)) {JW.virtTicks += ((uint64_t)us * 96ull + 4ull) / 5ull; return;}
    usleep(us / FAST + 1);
}

uint32_t rd(volatile uint32_t *at) {return *at;}
void wr(volatile uint32_t *at, uint32_t v) {*at = v;}

// ---- Locks & threads ----
IOLock *IOLockAlloc() {return new IOLock;}
void IOLockLock(IOLock *l) {pthread_mutex_lock(&l->m);}
void IOLockUnlock(IOLock *l) {pthread_mutex_unlock(&l->m);}
int IOLockSleep(IOLock *l, void *, int) {return pthread_cond_wait(&l->c, &l->m);}
int IOLockSleepDeadline(IOLock *l, void *, uint64_t d, int) {
    const uint64_t now = mach_absolute_time(), ns = d > now ? (d - now) * 125 / 3 / FAST : 0;
    timespec t; clock_gettime(CLOCK_REALTIME, &t);
    const uint64_t at = (uint64_t)t.tv_nsec + (ns < 50000000ull ? ns : 50000000ull);
    t.tv_sec += (time_t)(at / 1000000000); t.tv_nsec = (long)(at % 1000000000);
    return pthread_cond_timedwait(&l->c, &l->m, &t);
}
void IOLockWakeup(IOLock *l, void *, bool) {pthread_cond_broadcast(&l->c);}
void *IOMallocZero(size_t n) {return calloc(1, n);}
thread_t current_thread() {return (void *)(uintptr_t)pthread_self();}
kern_return_t kernel_thread_start(thread_continue_t f, void *a, thread_t *out) {
    pthread_t t;
    struct Arg {thread_continue_t f; void *a;};
    auto *p = new Arg{f, a};
    pthread_create(&t, nullptr, [](void *v) -> void * {auto *q = (Arg *)v; auto fn = q->f; auto arg = q->a; delete q; fn(arg, 0); return nullptr;}, p);
    pthread_detach(t);
    if (out) *out = (void *)(uintptr_t)t;
    return KERN_SUCCESS;
}
void thread_deallocate(thread_t) {}
int thread_block(void *) {return 0;}
void thread_set_thread_name(thread_t, const char *) {}

extern "C" {
void IOLog(const char *fmt, ...) {
    char buf[512]; va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    std::lock_guard<std::mutex> g(JW.logm); JW.log += buf;
}
int PE_parse_boot_argn(const char *name, void *val, int bytes) {
    if (bytes != 4) return 0;
    int v = 0;
    if (!strcmp(name, "wuji-sleep") || !strcmp(name, "wuji-deep")) v = 1;
    else if (!strcmp(name, "wuji-autoreset")) v = 86400;
    else return 0;
    memcpy(val, &v, 4);
    return 1;
}
void read_random(void *p, unsigned n) {static std::atomic<uint32_t> s{0x12345678u}; uint32_t v = ++s; memcpy(p, &v, n < 4 ? n : 4);}
void *wuji_registers(uint64_t pa, size_t) {return const_cast<uint32_t *>(JW.at(pa));}
void boot_reset_finish(int off) {
    CHECK(!off);
    mark("reset");
    JW.finish = 1;
    for (;;) usleep(100000);
}
int64_t armcpu_psci_call(uint64_t fn, uint64_t a, uint64_t, uint64_t) {
    if (fn == 0x8400000a) return 3;
    if (fn == 0x8400000f) return 0;
    (void)a;
    JW.jumpNs += 10000000000ull;
    return 0;
}
int64_t wuji_scm_call(uint64_t fn, uint64_t, uint64_t, uint64_t, uint64_t *v) {if (fn == 0x42000501 && v) *v = 0; return 0;}
int wuji_spmi_read8(uint32_t ppid, uint8_t reg, uint8_t *v) {
    if (ppid == 0x61) {const uint32_t s = (uint32_t)(5000 + counter() / 19200000ull); *v = (uint8_t)(s >> (8 * (reg - 0x48))); return 0;}
    *v = JW.pmic[reg]; return 0;
}
int wuji_spmi_write8(uint32_t ppid, uint8_t reg, uint8_t v) {
    (void)ppid;
    if (reg == 0x15) JW.pmic[0x15] |= v;
    else if (reg == 0x16) JW.pmic[0x15] &= (uint8_t)~v;
    else if (reg != 0x14 && reg != 0x48) JW.pmic[reg] = v;
    return 0;
}
int wuji_spmi_open(uint32_t, volatile uint32_t **r, volatile uint32_t **w, uint32_t *o, uint32_t *c) {
    *r = nullptr; *w = JW.at(0xc940000); *o = 0; *c = 1; return 0;
}
int wuji_rpmh_find(const char *name, QcomRpmhResource *out) {
    if (!JW.rpmhNames.count(name)) return ENOENT;
    *out = {}; out->address = JW.rpmhNames[name]; out->level_count = (out->address >> 16 & 7) == 3 ? 13 : 0; return 0;
}
int wuji_rpmh_write(const uint32_t *a, const uint32_t *v, unsigned, unsigned *) {
    if (!JW.rpmhSeen.count(*a)) JW.rpmhOrder.push_back(*a);
    JW.rpmhSeen[*a] = *v;
    return 0;
}
int wuji_rpmh_sleep_claim(struct wuji_rpmh_sleep *out) {
    JW.rpmhClaimed = true; *out = {};
    out->rsc = JW.at(0x16520000); out->tcs_block = 0xd00; out->sets = 8; out->commands = 16;
    out->layout = {672, 24, 0x04, 0x08, 0x20, 0x24, 0x28, 0x2c, 0x34, 0x38, 0x3c};
    for (uint32_t a : JW.rpmhOrder) out->seen[out->count++] = {a, JW.rpmhSeen[a]};
    return 0;
}
void wuji_rpmh_sleep_release(void) {JW.rpmhClaimed = false;}

// ---- Fake devices wired into real WujiDeep.cpp ----
#define JDEV(N, NAME) \
static int j_rest_##NAME(uint32_t limit, wuji_deep_look *l) { \
    auto &d = JW.devs[N]; d.restCalls++; d.restLimit = limit; l->step = 2; \
    mark("rest:" #NAME); \
    if (d.onRest) d.onRest(limit); \
    if (uint32_t ms = d.restSleepMs) IOSleep(ms); \
    if (uint64_t us = d.restVirtUs) JW.virtTicks += (us * 96ull) / 5ull; \
    const int rc = d.restRc; \
    if (!rc) d.down = true; \
    return rc; \
} \
static int j_off_##NAME(void) {auto &d = JW.devs[N]; d.offCalls++; mark("off:" #NAME); return d.offRc;} \
static int j_back_##NAME(uint32_t limit, wuji_deep_look *l) { \
    auto &d = JW.devs[N]; d.backCalls++; d.backLimit = limit; l->step = 10; \
    if (JW.backInside++) JW.backTwice++; \
    mark("back:" #NAME); \
    if (d.onBack) d.onBack(limit); \
    if (uint32_t ms = d.backSleepMs) IOSleep(ms); \
    const int rc = d.backRc; \
    if (!rc) d.down = false; \
    if (d.onBackDone) d.onBackDone(rc); \
    mark("back-done:" #NAME); \
    JW.backInside--; \
    return rc; \
} \
const wuji_deep_device wuji_deep_##NAME = {#NAME, j_rest_##NAME, j_off_##NAME, j_back_##NAME};
JDEV(0, gpu) JDEV(1, radio) JDEV(2, sound) JDEV(3, media) JDEV(4, display) JDEV(5, usb)

// ---- Stubs for WujiSleep.cpp's surrounding drivers & PM ----
volatile uint32_t wuji_sleep_hold = 0, wuji_cpu_slept = 0;
uint32_t wuji_sleep_bound = 0;
volatile uint32_t wuji_dark_spell = 0, wuji_inputs = 0;
volatile int32_t wuji_key_state = 1;
volatile uint32_t wuji_usb_stats[8] = {3, 0, 0, 0, 0, 0, 1, 0};
volatile uint32_t native_legacy_picture[3] = {1, 0, 0};
volatile uint64_t native_audio_requests[17] = {};
volatile struct armcpu_sleep_stats armcpu_sleep_stats = {};
volatile uint32_t armcpu_sleep_stage[8] = {1,5,5,5,5,5,5,5}, armcpu_sleep_on[8] = {7,7,7,7,7,7,7,7}, armcpu_sleep_wfi_count = 0;
volatile int32_t armcpu_sleep_off_rc[8] = {}, armcpu_sleep_on_rc[8] = {};
volatile uint32_t armcpu_core_timer[8] = {}, armcpu_smp_step[8] = {7,7,7,7,7,7,7,7}, armcpu_cpu_init_completed = 1;
void (*armcpu_sleep_fault_hook)(uint32_t) = nullptr;
bool (*armcpu_sleep_power_hook)(bool, int32_t, uint32_t, uint32_t) = nullptr;
int32_t (*armcpu_sleep_deep_hook)(void) = nullptr;
int (*wuji_sleep_pm_hook)(int, uint32_t) = nullptr;

static const armcpu_sleep_board *gBoard = nullptr;
int armcpu_sleep_register(const struct armcpu_sleep_board *b) {gBoard = b; return 0;}
int armcpu_sleep_set_seconds(uint32_t) {return 0;}
int armcpu_sleep_self_ipi(void) {return 0;}
static std::mutex gPmM; static std::condition_variable gPmCv; static bool gAcked = false; static void *gAckRef = nullptr;
static IOServiceInterestHandler gPmHandler = nullptr; static IONotifier gNote; static IOPMrootDomain gRoot;
static std::atomic<uint32_t> gPermit{0}; static std::mutex gPmLoop;

}  // extern "C"

IOReturn acknowledgeSleepWakeNotification(void *ref) {
    std::lock_guard<std::mutex> g(gPmM); CHECK(ref == gAckRef); gAcked = true; JW.acks++; mark("ack"); gPmCv.notify_all(); return 0;
}
extern "C" {
static void pmRun(uint32_t reason) {
    std::lock_guard<std::mutex> lk(gPmLoop);
    if (gPermit != reason) {wuji_sleep_pm_hook(1, reason & 0x7fff); return;}
    const uint32_t round = reason & 0x7fff;
    __atomic_store_n(&wuji_sleep_bound, reason, __ATOMIC_RELEASE);
    IOPowerStateChangeNotification n = {nullptr, 0};
    {std::lock_guard<std::mutex> g(gPmM); gAcked = false; gAckRef = n.powerRef = (void *)(uintptr_t)(0x1000 + round);}
    gPmHandler(nullptr, nullptr, kIOMessageSystemWillSleep, nullptr, &n, sizeof n);
    if (n.returnValue) {
        const uint64_t pmStart = awakeNs(), pmLimit = (uint64_t)n.returnValue * 1000ull;
        std::unique_lock<std::mutex> g(gPmM);
        while (!gAcked && awakeNs() - pmStart < pmLimit)
            gPmCv.wait_for(g, std::chrono::milliseconds(1), [] {return gAcked;});
        if (!gAcked) {
            mark("UNANSWERED");
            {std::lock_guard<std::mutex> sg(JW.pmSyncM); JW.pmUnanswered = true;}
            JW.pmSyncCv.notify_all();
        }
        gAcked = false;
    }
    uint32_t mine = reason;
    const bool good = gPermit.compare_exchange_strong(mine, 0);
    if (wuji_sleep_pm_hook(good ? 2 : 1, round) && good) {
        JW.sleeps++;
        if (gBoard) gBoard->prepare();
        if (!armcpu_sleep_power_hook || armcpu_sleep_power_hook(true, 0, 0, 0)) {
            if (armcpu_sleep_deep_hook) (void)armcpu_sleep_deep_hook();
            if (armcpu_sleep_power_hook) (void)armcpu_sleep_power_hook(false, 0, 1, 0);
        }
        armcpu_sleep_stats.last_reason = 2; armcpu_sleep_stats.last_intid = 27;
        if (gBoard) gBoard->restore();
    }
    __atomic_store_n(&wuji_sleep_bound, 0u, __ATOMIC_RELEASE);
    CHECK(wuji_sleep_pm_hook(3, round) == 1);
    mark("THAW");
}
IOReturn wuji_sleep_submit(uint32_t round) {
    uint32_t none = 0;
    if (!gPermit.compare_exchange_strong(none, 0x8000u | round)) return kIOReturnBusy;
    std::thread(pmRun, 0x8000u | round).detach();
    return 0;
}
void wuji_sleep_revoke(uint32_t round) {uint32_t m = 0x8000u | round; gPermit.compare_exchange_strong(m, 0);}
bool wuji_sleep_own(void) {return true;}
void wuji_sleep_disown(void) {}
int wuji_ufs_sleep_quiesce(uint32_t) {mark("-disk"); if (JW.diskRc) return JW.diskRc; JW.diskHeld = 1; return 0;}
int wuji_ufs_sleep_resume(void) {mark("+disk"); JW.diskHeld = 0; return 0;}
boolean_t wuji_ufs_sleep_free(void) {return 1;}
int wuji_sync_volumes(void) {return 0;}
boolean_t IOPMRootDomainGetWillShutdown(void) {return 0;}
unsigned int cpu_broadcast_xcall_simple(boolean_t, void (*fn)(void *), void *p) {for (int c = 0; c < 8; ++c) {static_cast<volatile uint32_t *>(p)[0] |= 1u << c; (void)fn;} return 8;}
static Cpu gCpus[8];
processor_t cpu_to_processor(int c) {return &gCpus[c];}
processor_t thread_bind(processor_t) {return PROCESSOR_NULL;}
int cpu_number(void) {return 0;}
kern_return_t thread_terminate(thread_t) {return KERN_SUCCESS;}
void boot_reset_watchdog_stop(void) {}
int boot_reset_watchdog_ping(void) {return 0;}
int boot_reset_watchdog_alive(uint32_t) {return 1;}
int boot_reset_guard(unsigned which, uint32_t s) {if (which == BR_GUARD_SLEEP) JW.guardLeft = s; return BR_GUARD_DONE;}
uint32_t boot_reset_guard_left(unsigned which) {return which == BR_GUARD_SLEEP ? JW.guardLeft.load() : 0;}
uint32_t boot_reset_deadline_left(void) {return 86400;}
uint32_t boot_reset_watchdog_ago(void) {return 1;}
bool native_legacy_freeze_init(void) {return true;}
int wuji_display_sleep(uint32_t) {return 0;}
void wuji_display_wake(void) {JW.startPartsSeen++; mark("+display");}
bool wuji_display_shown(void) {return true;}
bool wuji_display_dark(void) {return false;}
bool wuji_dpu_scanout_on(void) {return false;}
bool wuji_ext_busy(void) {return false;}
uint64_t native_legacy_copying(void) {return 0;}
int wuji_touch_sleep(uint32_t) {return 0;}
int wuji_touch_woke(void) {return 1;}
void wuji_touch_wake(void) {}
bool wuji_wifi_idle(void) {return true;}
bool wuji_wifi_still(void) {return true;}
bool wuji_awdl_there(void) {return false;}
int wuji_wifi_sleep(uint32_t) {return 0;}
int wuji_wifi_woke(void) {return 1;}
void wuji_wifi_wake(void) {}
uint64_t wuji_wifi_bytes(void) {return 0;}
bool wuji_audio_busy(void) {return false;}
bool wuji_audio_still(void) {return true;}
int wuji_audio_sleep(uint32_t) {return 0;}
int wuji_audio_woke(void) {return 1;}
void wuji_audio_resume(void) {}
void wuji_gpu_hold(bool on) {
    if (on) {if (JW.armFreezeAtGpu.exchange(false, std::memory_order_acq_rel)) JW.freezeOnUsbStop.store(true, std::memory_order_release);}
    else {JW.startPartsSeen++; mark("+gpu");}
}
bool wuji_gpu_quiet(void) {return JW.gpuQuiet.load() != 0;}
bool wuji_gpu_woke(void) {return true;}
bool wuji_gpu_up(void) {return true;}
bool wuji_gpu_worked(void) {return true;}
void wuji_gpu_slept(void) {}
int wuji_gpu_there(void) {return 0;}
bool wuji_video_busy(void) {return false;}
bool wuji_cam_busy(void) {return false;}
bool wuji_torch_busy(void) {return false;}
bool wuji_haptic_busy(void) {return false;}
bool wuji_mpss_runs(void) {return false;}
bool wuji_mpss_idle(void) {return true;}
bool wuji_mpss_still(void) {return true;}
int wuji_mpss_sleep(uint32_t) {return ENOTSUP;}
int wuji_mpss_woke(void) {return 1;}
void wuji_mpss_wake(void) {}
uint64_t wuji_cell_bytes(void) {return 0;}
int wuji_battery_sleep(uint32_t) {return 0;}
void wuji_battery_wake(void) {}
void wuji_soccp_look(void) {}
int32_t wuji_battery_cell(struct wuji_cell *c) {*c = {80, 3000, false}; return 10;}
bool wuji_pmic_idle(void) {return true;}
uint32_t wuji_pmic_ask(void) {return 1;}
int wuji_pmic_answered(uint32_t) {return 1;}
int wuji_sns_sleep(uint32_t) {return 0;}
int wuji_sns_still(void) {return 1;}
void wuji_sns_wake(void) {}
int wuji_sns_woke(void) {return 1;}
bool wuji_dpout_busy(void) {return false;}
bool wuji_usb_idle(void) {return true;}
bool wuji_usb_settled(void) {return true;}
int wuji_usb_restart(uint32_t) {return 0;}
int wuji_usb_cdc_get_link(struct wuji_usb_cdc_link *l) {
    if (wuji_sleep_hold && JW.freezeOnUsbStop.exchange(false, std::memory_order_acq_rel)) freezeClockNow();
    *l = {}; l->ready = 1; return 1;
}
int wuji_key_news(bool) {return 0;}
bool wuji_key_wakes(void) {return false;}
bool wuji_user_input(void) {return false;}
void wuji_power_ask(uint32_t) {}
int wuji_ddr_claim(unsigned) {return 0;}
int wuji_ddr_write(int, unsigned *) {return 0;}
void wuji_ddr_release(void) {}
}  // extern "C"

IOPMrootDomain *IOService::getPMRootDomain() {return &gRoot;}
void IOPMrootDomain::requestUserActive(IOService *, const char *) {}
IOReturn IOPMrootDomain::getAggressiveness(unsigned long, unsigned long *m) {*m = 1; return 0;}
int IOPMrootDomain::getPMAssertionLevel(int) {return 0;}
IORegistryEntry *IORegistryEntry::fromPath(const char *, const char *) {return nullptr;}
OSObject *IORegistryEntry::copyProperty(const char *) {return nullptr;}
bool IORegistryEntry::setProperty(const char *, const char *) {return true;}
IONotifier *registerSleepWakeInterest(IOServiceInterestHandler, void *, void *) {return &gNote;}
IONotifier *registerPrioritySleepWakeInterest(IOServiceInterestHandler h, void *, void *) {gPmHandler = h; return &gNote;}

// ---- Setup helpers ----
static void initDeepHw() {
    JW.region(0x100000, 0x1f0000);   // GCC
    JW.region(0x1d84000, 0x3000);    // UFS
    JW.region(0x15000000, 0x100000); // SMMU
    JW.region(0x0c3f0000, 0x1000);   // AOP
    JW.region(0x81d00000, 0x200000); // SMEM
    JW.region(0x16520000, 0x10000);  // RSC
    JW.region(0x0c940000, 0x200);    // SPMI
    // AOP counter magics
    JW.set(0x0c3f0000 + 0x48, 'a' | 'o' << 8 | 's' << 16 | 'd' << 24);
    JW.set(0x0c3f0000 + 0x68, 'c' | 'x' << 8 | 's' << 16 | 'd' << 24);
    JW.set(0x0c3f0000 + 0x88, 'd' | 'd' << 8 | 'r' << 16 | ' ' << 24);
    // SMEM global partition with APSS item 631
    const uint64_t SMEM = 0x81d00000;
    const QcomSmem s = {(volatile uint8_t *)JW.at(SMEM), 0x200000};
    auto word = [&](uint32_t o, uint32_t v) {JW.set(SMEM + o, v);};
    const uint32_t toc = 0x200000 - 0x1000, e = toc + 32, hosts = 0xfffe | (0xfffeu << 16);
    word(toc, 0x434f5424); word(toc + 4, 1); word(toc + 8, 1);
    word(e, 0x1000); word(e + 4, 0x1000); word(e + 12, hosts); word(e + 16, 8);
    word(0x1000, 0x54525024); word(0x1004, hosts); word(0x1008, 0x1000); word(0x100c, 32); word(0x1010, 0x1000);
    QcomSmemPartition p;
    CHECK(!qcom_smem_partition(&s, 0xfffe, 0xfffe, &p));
    CHECK(!qcom_smem_alloc(&s, &p, 631, 48));
    uint32_t o = 0, bytes = 0;
    CHECK(!qcom_smem_find(&s, &p, 631, &o, &bytes));
    word(o, 'a' | 'p' << 8 | 's' << 16 | 's' << 24);
    // RPMh cmd-db resources (needed for depth 4 voteFirst)
    uint32_t bcm = 0x50000;
    for (const char *n : {"MC0","SH0","SN4","MM1","CO0","MM0","QUP0","QUP1","QUP2","QUP3","QUP4","QPC0","SN2","SN3","SN0","CN1","CN0","SH1","CE0","LP0","ACV"}) JW.rpmhNames[n] = bcm += 4;
    JW.rpmhNames["cx.lvl"] = 0x30000; JW.rpmhNames["mx.lvl"] = 0x30010; JW.rpmhNames["mxc.lvl"] = 0x300a0; JW.rpmhNames["mmcx.lvl"] = 0x30080; JW.rpmhNames["xo.lvl"] = 0x300e0;
    JW.pmic[0x13] = 2;
    // Start WujiSleep worker and wait ready
    wuji_sleep_probe();
    for (int i = 0; i < 20000; ++i) {
        char b[WUJI_SLEEP_TEXT]; size_t len = 0;
        if (!wuji_sleep_text(b, sizeof b, &len) && strstr(b, "ready=1")) break;
        usleep(500);
    }
    // Keep USB passes advancing in background thread so stopPart(Usb) and partBack(Usb) succeed
    std::thread([] {for (;;) {wuji_usb_stats[6] = wuji_usb_stats[6] + 1; usleep(1000);}}).detach();
}

static std::string sleepText() {char b[WUJI_SLEEP_TEXT]; size_t n = 0; CHECK(!wuji_sleep_text(b, sizeof b, &n)); return b;}
static std::string deepText() {char b[WUJI_SLEEP_TEXT]; size_t n = 0; CHECK(!wuji_deep_show(b, sizeof b, &n)); return b;}
static std::string stage() {const std::string t = sleepText(); size_t a = t.find("stage="); return a == std::string::npos ? "" : t.substr(a + 6, t.find(' ', a) - a - 6);}
static bool waitStage(const char *want, int ms = 10000) {
    for (int i = 0; i < ms * 2; ++i) {if (stage() == want) return true; usleep(500);}
    std::string l; {std::lock_guard<std::mutex> g(JW.logm); l = JW.log;}
    fprintf(stderr, "never reached stage %s (is %s)\ntrace: %s\nsleep: %s\nlog:\n%s\n", want, stage().c_str(), traced().c_str(), sleepText().c_str(), l.c_str());
    return false;
}
static int confirmNow() {
    std::string l; {std::lock_guard<std::mutex> g(JW.logm); l = JW.log;}
    size_t p = l.rfind("number ");
    if (p == std::string::npos) return -1;
    uint32_t r = 0;
    const std::string t = sleepText();
    sscanf(t.c_str(), "round=%u", &r);
    char c[64]; snprintf(c, sizeof c, "ok %u %.8s", r, l.c_str() + p + 7);
    return wuji_sleep_command(c);
}

static const char *gOnly = nullptr;
static void runOne(const char *name, std::function<void()> fn) {
    if (gOnly && strcmp(gOnly, name)) return;
    fflush(stdout); fflush(stderr);
    pid_t pid = fork();
    if (!pid) {
        alarm(30);
        gCase = name;
        initDeepHw();
        fn();
        printf("ok   %s (%d checks)\n", name, gChecks.load());
        fflush(stdout);
        _exit(gBad != 0);
    }
    int st = 0;
    waitpid(pid, &st, 0);
    if (st) {fprintf(stderr, "FAIL %s (status %d)\n", name, st); exit(1);}
}

int main(int argc, char **argv) {
    if (argc > 1) gOnly = argv[1];
    // 1. Single-device rounds: 0 10 display -> ok, then 1 10 display -> ok
    runOne("single-ok", [] {
        EQ(wuji_deep_command("0 10 display"), 0);
        CHECK(waitStage("awake"));
        EQ(JW.devs[4].restCalls.load(), 1); EQ(JW.devs[4].offCalls.load(), 1); EQ(JW.devs[4].backCalls.load(), 1);
        CHECK(!JW.devs[4].down);
        CHECK(deepText().find("state=good rc=0 why=-") != std::string::npos);
        EQ(confirmNow(), 0);
        CHECK(waitStage("done"));
        // Depth 1 single device requires depth 0 timer passed first
        EQ(wuji_deep_command("0 10"), 0); CHECK(waitStage("awake")); EQ(confirmNow(), 0); CHECK(waitStage("done"));
        EQ(wuji_deep_command("1 10 display"), 0); CHECK(waitStage("awake"));
        EQ(JW.devs[4].restCalls.load(), 2); EQ(JW.devs[4].backCalls.load(), 2);
        EQ(confirmNow(), 0); CHECK(waitStage("done"));
    });

    // 2. rest=EIO on 1 10 display: -disk BEFORE deep:back (no ack, no THAW, no startParts/+gpu, reset)
    runOne("rest-eio", [] {
        joint_deep_allow_all();
        JW.devs[4].restRc = EIO;
        EQ(wuji_deep_command("1 10 display"), 0);
        for (int i = 0; i < 40000 && !JW.finish; ++i) usleep(500);
        const std::string t = traced();
        EQ(JW.finish.load(), 1);
        EQ(JW.acks.load(), 0);
        EQ(JW.startPartsSeen.load(), 0);
        CHECK(t.find("+gpu") == std::string::npos);
        CHECK(t.find("THAW") == std::string::npos);
        CHECK(hasBefore(t, "rest:display", "-disk"));
        CHECK(hasBefore(t, "-disk", "reset"));
        CHECK(sleepText().find("faults=0x1000") != std::string::npos);
    });

    // 3. rest=EIO colliding with 28 s reply timeout (PmWoke): -disk before back, no THAW, no startParts/+gpu, reset
    runOne("rest-eio-late-ack", [] {
        joint_deep_allow_all();
        JW.devs[4].restRc = EIO;
        JW.devs[4].restSleepMs = 29000;
        EQ(wuji_deep_command("1 10 display"), 0);
        for (int i = 0; i < 40000 && !JW.finish; ++i) usleep(500);
        const std::string t = traced();
        EQ(JW.finish.load(), 1);
        EQ(JW.startPartsSeen.load(), 0);
        CHECK(t.find("+gpu") == std::string::npos);
        CHECK(t.find("THAW") == std::string::npos);
        CHECK(t.find("+disk") == std::string::npos);
        CHECK(hasBefore(t, "-disk", "reset"));
        CHECK(sleepText().find("faults=0x1000") != std::string::npos);
    });

    // 4. back failure on 1 10 display: no +disk, no +gpu/+display, reset with faults=0x1000
    runOne("back-fail", [] {
        joint_deep_allow_all();
        JW.devs[4].backRc = ETIMEDOUT;
        EQ(wuji_deep_command("1 10 display"), 0);
        for (int i = 0; i < 40000 && !JW.finish; ++i) usleep(500);
        const std::string t = traced();
        EQ(JW.finish.load(), 1);
        EQ(JW.startPartsSeen.load(), 0);
        CHECK(t.find("+gpu") == std::string::npos);
        CHECK(t.find("THAW") == std::string::npos);
        CHECK(t.find("+disk") == std::string::npos);
        CHECK(hasBefore(t, "back-done:display", "reset"));
        CHECK(sleepText().find("faults=0x1000") != std::string::npos);
    });

    // 5. lastLooks failure before disk freeze (gpuQuiet=0): PmWoke finishes restoring display BEFORE THAW, +gpu, and +display
    runOne("fail-before-disk", [] {
        joint_deep_allow_all();
        JW.devs[4].backSleepMs = 200;
        JW.devs[4].onRest = [](uint32_t) {JW.gpuQuiet = 0;};
        EQ(wuji_deep_command("1 10 display"), 0);
        CHECK(waitStage("cancelled"));
        for (int i = 0; i < 2000 && traced().find("THAW") == std::string::npos; ++i) usleep(500);
        const std::string t = traced();
        EQ(JW.finish.load(), 0);
        CHECK(t.find("-disk") == std::string::npos);
        CHECK(!JW.devs[4].down);
        CHECK(hasBefore(t, "back:display", "back-done:display"));
        CHECK(hasBefore(t, "back-done:display", "THAW"));
        CHECK(hasBefore(t, "back-done:display", "+gpu"));
        CHECK(hasBefore(t, "back-done:display", "+display"));
    });

    // 6. Depth-4 sound exact 8999 ms cancellation through full wuji_deep_command("4 10") chain:
    //    sound receives EXACT 4999 ms (< 5000 ms), refuses ETIMEDOUT with zero writes; reverse recovery radio -> gpu;
    //    ZERO ack, ZERO THAW, ZERO startParts (+gpu/+display) both at entry AND after sleep/down=false completion; then clean cancel.
    runOne("sound-8999-cancel", [] {
        joint_deep_allow_all();
        // Activate virtual-clock freeze once stopPart(Usb) reaches wuji_usb_settled() (after admission's first wuji_usb_settled)
        JW.devs[0].onRest = nullptr;
        JW.devs[1].onRest = [](uint32_t limit) {
            // radio has behind=5 (reserve 5000 ms) so remaining at radio share() == limit + 5000 ms (exact under frozen clock).
            // Advance virtual ticks so exact remaining at sound share() (behind=4, reserve 4000 ms) is 8999 ms -> sound gets EXACT 4999 ms.
            const uint32_t rem = limit + 5000;
            CHECK(rem > 8999);
            JW.virtTicks += (uint64_t)(rem - 8999) * 19200ull;
        };
        JW.devs[2].onRest = [](uint32_t limit) {
            EQ(limit, 4999);
            unfreezeClockNow();
            JW.devs[2].restRc = ETIMEDOUT;
        };
        JW.devs[1].backSleepMs = 400;
        JW.devs[0].backSleepMs = 400;
        auto assertQuiet = [](uint32_t) {EQ(JW.acks.load(), 0); EQ(JW.startPartsSeen.load(), 0); CHECK(traced().find("THAW") == std::string::npos);};
        auto assertQuietDone = [](int) {EQ(JW.acks.load(), 0); EQ(JW.startPartsSeen.load(), 0); CHECK(traced().find("THAW") == std::string::npos);};
        JW.devs[1].onBack = assertQuiet; JW.devs[1].onBackDone = assertQuietDone;
        JW.devs[0].onBack = assertQuiet; JW.devs[0].onBackDone = assertQuietDone;
        JW.armFreezeAtGpu.store(true, std::memory_order_release);
        EQ(wuji_deep_command("4 10"), 0);
        CHECK(waitStage("cancelled"));
        for (int i = 0; i < 2000 && traced().find("THAW") == std::string::npos; ++i) usleep(500);
        const std::string t = traced();
        EQ(JW.finish.load(), 0);
        EQ(JW.devs[0].restCalls.load(), 1); EQ(JW.devs[1].restCalls.load(), 1); EQ(JW.devs[2].restCalls.load(), 1);
        EQ(JW.devs[2].restLimit.load(), 4999);
        EQ(JW.devs[3].restCalls.load(), 0); EQ(JW.devs[4].restCalls.load(), 0); EQ(JW.devs[5].restCalls.load(), 0);
        EQ(JW.devs[2].offCalls.load(), 0); EQ(JW.devs[2].backCalls.load(), 0);
        EQ(JW.devs[1].backCalls.load(), 1); EQ(JW.devs[0].backCalls.load(), 1);
        CHECK(!JW.devs[0].down && !JW.devs[1].down);
        CHECK(hasBefore(t, "back:radio", "back-done:radio"));
        CHECK(hasBefore(t, "back-done:radio", "back:gpu"));
        CHECK(hasBefore(t, "back:gpu", "back-done:gpu"));
        CHECK(hasBefore(t, "back-done:gpu", " ack "));
        CHECK(hasBefore(t, "back-done:gpu", "THAW"));
        CHECK(hasBefore(t, "back-done:gpu", "+gpu"));
        CHECK(hasBefore(t, "back-done:gpu", "+display"));
        CHECK(JW.devs[1].backLimit + JW.devs[0].backLimit > 0 && JW.devs[1].backLimit <= 20000 && JW.devs[0].backLimit <= 20000);
    });

    // 7a. Sound 8999 ms cancel where radio.back fails -> first error "radio", gpu skipped, -disk, reset, zero ack/THAW/startParts/+gpu
    runOne("sound-8999-radio-back-fail", [] {
        joint_deep_allow_all();
        JW.devs[2].restRc = ETIMEDOUT;
        JW.devs[1].backRc = EIO;
        EQ(wuji_deep_command("4 10"), 0);
        for (int i = 0; i < 40000 && !JW.finish; ++i) usleep(500);
        const std::string t = traced();
        EQ(JW.finish.load(), 1); EQ(JW.acks.load(), 0); EQ(JW.startPartsSeen.load(), 0);
        CHECK(t.find("+gpu") == std::string::npos);
        EQ(JW.devs[1].backCalls.load(), 1); EQ(JW.devs[0].backCalls.load(), 0);
        CHECK(t.find("THAW") == std::string::npos); CHECK(t.find("+disk") == std::string::npos);
        CHECK(hasBefore(t, "back-done:radio", "-disk")); CHECK(hasBefore(t, "-disk", "reset"));
        {std::lock_guard<std::mutex> g(JW.logm); CHECK(JW.log.find("radio did not come back") != std::string::npos);}
        CHECK(sleepText().find("faults=0x1000") != std::string::npos);
    });

    // 7b. Sound 8999 ms cancel where gpu.back fails -> first error "gpu", -disk, reset, zero ack/THAW/startParts/+gpu
    runOne("sound-8999-gpu-back-fail", [] {
        joint_deep_allow_all();
        JW.devs[2].restRc = ETIMEDOUT;
        JW.devs[0].backRc = ETIMEDOUT;
        EQ(wuji_deep_command("4 10"), 0);
        for (int i = 0; i < 40000 && !JW.finish; ++i) usleep(500);
        const std::string t = traced();
        EQ(JW.finish.load(), 1); EQ(JW.acks.load(), 0); EQ(JW.startPartsSeen.load(), 0);
        CHECK(t.find("+gpu") == std::string::npos);
        CHECK(t.find("THAW") == std::string::npos); CHECK(t.find("+disk") == std::string::npos);
        CHECK(hasBefore(t, "back-done:radio", "back:gpu")); CHECK(hasBefore(t, "back-done:gpu", "-disk"));
        {std::lock_guard<std::mutex> g(JW.logm); CHECK(JW.log.find("gpu did not come back") != std::string::npos);}
        CHECK(sleepText().find("faults=0x1000") != std::string::npos);
    });

    // 7c. Sound exact 4999 ms cancel + 28 s PM timeout re-entry STRICTLY INSIDE radio.back ->
    //     serialized (no TWICE), UNANSWERED occurs between back:radio and back-done:radio, single back call each, THAW/+gpu/+display after back-done:gpu
    runOne("sound-8999-pm-reentry", [] {
        joint_deep_allow_all();
        JW.devs[1].onRest = [](uint32_t limit) {
            const uint32_t rem = limit + 5000;
            CHECK(rem > 8999);
            JW.virtTicks += (uint64_t)(rem - 8999) * 19200ull;
        };
        JW.devs[2].onRest = [](uint32_t limit) {
            EQ(limit, 4999);
            unfreezeClockNow();
            JW.devs[2].restRc = ETIMEDOUT;
        };
        JW.devs[1].onBack = [](uint32_t) {
            // Hold radio.back until PM's 28 s wait times out and logs UNANSWERED, then give PM time to block on deepLock in PmWoke(3, round)
            std::unique_lock<std::mutex> lk(JW.pmSyncM);
            CHECK(JW.pmSyncCv.wait_for(lk, std::chrono::seconds(5), [] {return JW.pmUnanswered.load();}));
            lk.unlock();
            usleep(20000);
            EQ(JW.startPartsSeen.load(), 0);
            CHECK(traced().find("THAW") == std::string::npos);
        };
        JW.devs[0].backSleepMs = 400;
        JW.devs[0].onBackDone = [](int) {EQ(JW.startPartsSeen.load(), 0); CHECK(traced().find("THAW") == std::string::npos);};
        JW.armFreezeAtGpu.store(true, std::memory_order_release);
        EQ(wuji_deep_command("4 10"), 0);
        CHECK(waitStage("cancelled"));
        for (int i = 0; i < 2000 && traced().find("THAW") == std::string::npos; ++i) usleep(500);
        const std::string t = traced();
        EQ(JW.finish.load(), 0); EQ(JW.backTwice.load(), 0);
        EQ(JW.devs[2].restLimit.load(), 4999);
        EQ(JW.devs[1].backCalls.load(), 1); EQ(JW.devs[0].backCalls.load(), 1);
        CHECK(hasBefore(t, "back:radio", "UNANSWERED"));
        CHECK(hasBefore(t, "UNANSWERED", "back-done:radio"));
        CHECK(hasBefore(t, "back-done:radio", "back:gpu"));
        CHECK(hasBefore(t, "back:gpu", "back-done:gpu"));
        CHECK(hasBefore(t, "back-done:gpu", "THAW"));
        CHECK(hasBefore(t, "back-done:gpu", "+gpu"));
        CHECK(hasBefore(t, "back-done:gpu", "+display"));
    });

    // 7d. Sound 8999 ms cancel where radio.back exhausts 20 s budget -> gpu gets limit=0 -> ETIMEDOUT -> first error "gpu" -> reset
    runOne("sound-8999-budget-exhaust", [] {
        joint_deep_allow_all();
        JW.devs[2].restRc = ETIMEDOUT;
        JW.devs[1].backSleepMs = 20500;
        EQ(wuji_deep_command("4 10"), 0);
        for (int i = 0; i < 40000 && !JW.finish; ++i) usleep(500);
        const std::string t = traced();
        EQ(JW.finish.load(), 1); EQ(JW.acks.load(), 0); EQ(JW.startPartsSeen.load(), 0);
        CHECK(t.find("+gpu") == std::string::npos);
        EQ(JW.devs[1].backCalls.load(), 1); EQ(JW.devs[0].backCalls.load(), 0);
        CHECK(t.find("THAW") == std::string::npos); CHECK(t.find("+disk") == std::string::npos);
        {std::lock_guard<std::mutex> g(JW.logm); CHECK(JW.log.find("gpu did not come back") != std::string::npos);}
        CHECK(sleepText().find("faults=0x1000") != std::string::npos);
    });

    // 7e. Depth-4 USB rest=EIO -> -disk BEFORE back, zero ack/THAW/startParts/+gpu, reset
    runOne("usb-rest-eio", [] {
        joint_deep_allow_all();
        JW.devs[5].restRc = EIO;
        EQ(wuji_deep_command("4 10"), 0);
        for (int i = 0; i < 40000 && !JW.finish; ++i) usleep(500);
        const std::string t = traced();
        EQ(JW.finish.load(), 1); EQ(JW.acks.load(), 0); EQ(JW.startPartsSeen.load(), 0);
        CHECK(t.find("+gpu") == std::string::npos);
        CHECK(t.find("THAW") == std::string::npos); CHECK(t.find("+disk") == std::string::npos);
        CHECK(hasBefore(t, "rest:usb", "-disk")); CHECK(hasBefore(t, "-disk", "reset"));
        CHECK(sleepText().find("faults=0x1000") != std::string::npos);
    });

    // 8. Exact sound allocation point in joint binary (4999/5000/8999/9000 ms and 9000 ms +/- 1 us via deterministic virtual clock)
    runOne("sound-exact-us", [] {
        joint_deep_allow_all();
        const auto checkRem = [&](uint64_t remUs, bool wantCall, uint32_t wantLimit) {
            for (auto &d : JW.devs) {d.restRc = 0; d.backRc = 0; d.down = false; d.restLimit = 0; d.backLimit = 0; d.restCalls = 0; d.backCalls = 0; d.restSleepMs = 0; d.restVirtUs = 0; d.onRest = nullptr; d.onBack = nullptr;}
            JW.virtClock = true;
            JW.virtTicks = 1000ull * 19200000ull;
            wuji_deep_ask a = {4, 10, 0, 0, 0};
            const char *why = nullptr;
            EQ(wuji_deep_begin(&a, 1, 0, &why), 0);
            // Total rest budget 20000 ms = 20,000,000 us. gpu consumes 1000 us, radio consumes (20,000,000 - 1000 - remUs) us.
            JW.devs[0].restVirtUs = 1000;
            JW.devs[1].onRest = [&](uint32_t) {
                const uint64_t consumedUs = 20000000ull - remUs - 1000ull;
                uint64_t ticks = (consumedUs * 96ull + 4ull) / 5ull;
                while (ticks * 5ull / 96ull > consumedUs) --ticks;
                while (ticks * 5ull / 96ull < consumedUs) ++ticks;
                JW.virtTicks += ticks;
            };
            JW.devs[2].restRc = ETIMEDOUT;
            const int rc = wuji_deep_rest(20000, &why);
            EQ(rc, ETIMEDOUT);
            CHECK(why && !strcmp(why, "sound"));
            if (!wantCall) {EQ(JW.devs[2].restCalls.load(), 0); EQ(JW.devs[2].restLimit.load(), 0);}
            else {EQ(JW.devs[2].restCalls.load(), 1); EQ(JW.devs[2].restLimit.load(), wantLimit);}
            EQ(wuji_deep_back(20000, &why), 0);
            EQ(JW.devs[1].backCalls.load(), 1); EQ(JW.devs[0].backCalls.load(), 1);
            wuji_deep_end(WujiDeepCancelled, rc, why, nullptr);
            JW.virtClock = false;
        };
        checkRem(4999000, false, 0);
        checkRem(5000000, true, 1000);
        checkRem(8999000, true, 4999);
        checkRem(9000000, true, 5000);
        checkRem(8999999, true, 4999);
        checkRem(9000000, true, 5000);
        checkRem(9000001, true, 5000);
    });

    printf("joint: all right\n");
    return 0;
}
