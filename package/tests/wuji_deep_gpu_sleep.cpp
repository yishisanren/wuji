// SPDX-License-Identifier: BSD-2-Clause-Patent
// Real WujiSleep.cpp + real WujiDeep.cpp + real WujiDeepGpu.c + real WujiGpu.c/WujiGpuPerf.c GPU callbacks.
// Covers U8R #8: shallow sleep disabled (level 0 & -1), deep sleep disabled ENXIO, deep sleep started GPU refusal,
// lock-held OFF/READY lastLooks (vs RUN+held EBUSY negative control), booting/TLBI refusal, and post-wake fault.
#include <functional>
#include <map>
#include <memory>
#include <sys/wait.h>
#include "WujiSleep.cpp"
#define WUJI_DEEP_HOST_TEST 1
#define WUJI_JOINT_HAVE_ERRNO 1
#include "WujiDeep.h"
#include "WujiDeepGpuPort.h"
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

extern "C" {
void joint_deep_allow_all(void);
void sleep_gpu_init(int boot_level, bool full);
void sleep_gpu_set_fsr(uint32_t v);
void sleep_gpu_set_inaccessible(bool on);
void sleep_gpu_lock_take(void);
void sleep_gpu_lock_give(void);
int sleep_gpu_transition(uint32_t from, uint32_t to);
uint32_t sleep_gpu_state(void);
void sleep_gpu_latch_tlbi(void);
void sleep_gpu_force_stuck_work(void);
void sleep_gpu_retire_work(void);
}

#ifndef FAST
#define FAST 40
#endif

static std::atomic<int> gBad{0}, gChecks{0};
static const char *gCase = "";
#define CHECK(c) do {gChecks++; if (!(c)) {gBad++; fprintf(stderr, "FAIL %s:%d: %s\n", gCase, __LINE__, #c);}} while (0)
#define EQ(a, b) do {gChecks++; long long x_ = (long long)(a), y_ = (long long)(b); if (x_ != y_) {gBad++; fprintf(stderr, "FAIL %s:%d: %s=%lld != %lld\n", gCase, __LINE__, #a, x_, y_);}} while (0)

struct Region {uint64_t pa; std::vector<uint32_t> words;};
static struct SleepWorld {
    std::atomic<uint64_t> jumpNs{0};
    std::atomic<int> gpuBootLevel{15};
    std::vector<std::unique_ptr<Region>> regions;
    std::map<std::string, uint32_t> rpmhNames;
    std::map<uint32_t, uint32_t> rpmhSeen;
    std::vector<uint32_t> rpmhOrder;
    uint8_t pmic[256] = {};
    std::atomic<int> finish{0}, sleeps{0}, diskQuiesces{0};
    std::atomic<uint32_t> guardLeft{0};
    std::mutex tm, logm;
    std::vector<std::string> trace;
    std::string log;
    std::function<void()> onBeforeLastLooks, onAfterDiskQuiesce, onDuringSleep;
    volatile uint32_t *at(uint64_t pa) {
        for (auto &r : regions) if (pa >= r->pa && pa < r->pa + 4 * r->words.size()) return &r->words[(pa - r->pa) / 4];
        return nullptr;
    }
    void set(uint64_t pa, uint32_t v) {*at(pa) = v;}
    void region(uint64_t pa, size_t bytes) {regions.emplace_back(new Region{pa, std::vector<uint32_t>(bytes / 4)});}
} SW;

static void mark(const char *w) {std::lock_guard<std::mutex> g(SW.tm); SW.trace.push_back(w);}
static uint64_t wallNs() {timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;}
static const uint64_t gT0 = wallNs();
static uint64_t awakeNs() {return (wallNs() - gT0) * FAST + 100000000000ull;}
static uint64_t allNs() {return awakeNs() + SW.jumpNs.load(std::memory_order_acquire);}

uint64_t counterHz() {return 19200000;}
uint64_t counter() {return (uint64_t)((__uint128_t)allNs() * 19200000ull / 1000000000ull);}
uint64_t rings() {return counter() + 19200000ull * 10;}
void waitOn() {SW.jumpNs += 10000000000ull;}
uint64_t mach_absolute_time() {return awakeNs() * 3 / 125;}
uint64_t mach_continuous_time() {return allNs() * 3 / 125;}
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t * 125 / 3;}
void clock_interval_to_deadline(uint32_t n, uint32_t scale, uint64_t *d) {*d = mach_absolute_time() + (uint64_t)n * scale * 3 / 125;}
extern "C" uint64_t ticks(void) {return counter();}
extern "C" void IOSleep(unsigned ms) {
    timespec t = {(time_t)(ms / FAST / 1000), (long)((uint64_t)ms * 1000000 / FAST % 1000000000)};
    nanosleep(&t, nullptr);
}
extern "C" void IODelay(unsigned us) {usleep(us / FAST + 1);}
uint32_t rd(volatile uint32_t *at) {return *at;}
void wr(volatile uint32_t *at, uint32_t v) {*at = v;}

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
    std::lock_guard<std::mutex> g(SW.logm); SW.log += buf;
}
int PE_parse_boot_argn(const char *name, void *val, int bytes) {
    if (bytes != 4) return 0;
    int v = 0;
    if (!strcmp(name, "wuji-sleep") || !strcmp(name, "wuji-deep")) v = 1;
    else if (!strcmp(name, "wuji-autoreset")) v = 86400;
    else if (!strcmp(name, "pudding_gpu")) v = SW.gpuBootLevel.load(std::memory_order_acquire);
    else return 0;
    memcpy(val, &v, 4);
    return 1;
}
void read_random(void *p, unsigned n) {static std::atomic<uint32_t> s{0x22334455u}; uint32_t v = ++s; memcpy(p, &v, n < 4 ? n : 4);}
void *wuji_registers(uint64_t pa, size_t) {return const_cast<uint32_t *>(SW.at(pa));}
void boot_reset_finish(int) {SW.finish = 1; for (;;) usleep(100000);}
int64_t armcpu_psci_call(uint64_t fn, uint64_t, uint64_t, uint64_t) {
    if (fn == 0x8400000a) return 3;
    if (fn == 0x8400000f) return 0;
    SW.jumpNs += 10000000000ull;
    return 0;
}
int64_t wuji_scm_call(uint64_t fn, uint64_t, uint64_t, uint64_t, uint64_t *v) {if (fn == 0x42000501 && v) *v = 0; return 0;}
int wuji_spmi_read8(uint32_t ppid, uint8_t reg, uint8_t *v) {
    if (ppid == 0x61) {const uint32_t s = (uint32_t)(5000 + counter() / 19200000ull); *v = (uint8_t)(s >> (8 * (reg - 0x48))); return 0;}
    *v = SW.pmic[reg]; return 0;
}
int wuji_spmi_write8(uint32_t, uint8_t reg, uint8_t v) {
    if (reg == 0x15) SW.pmic[0x15] |= v;
    else if (reg == 0x16) SW.pmic[0x15] &= (uint8_t)~v;
    else if (reg != 0x14 && reg != 0x48) SW.pmic[reg] = v;
    return 0;
}
int wuji_spmi_open(uint32_t, volatile uint32_t **r, volatile uint32_t **w, uint32_t *o, uint32_t *c) {
    *r = nullptr; *w = SW.at(0xc940000); *o = 0; *c = 1; return 0;
}
int wuji_rpmh_find(const char *name, QcomRpmhResource *out) {
    if (!SW.rpmhNames.count(name)) return ENOENT;
    *out = {}; out->address = SW.rpmhNames[name]; out->level_count = (out->address >> 16 & 7) == 3 ? 13 : 0; return 0;
}
int wuji_rpmh_write(const uint32_t *a, const uint32_t *v, unsigned, unsigned *) {
    if (!SW.rpmhSeen.count(*a)) SW.rpmhOrder.push_back(*a);
    SW.rpmhSeen[*a] = *v;
    return 0;
}
int wuji_rpmh_sleep_claim(struct wuji_rpmh_sleep *out) {
    *out = {};
    out->rsc = SW.at(0x16520000); out->tcs_block = 0xd00; out->sets = 8; out->commands = 16;
    out->layout = {672, 24, 0x04, 0x08, 0x20, 0x24, 0x28, 0x2c, 0x34, 0x38, 0x3c};
    for (uint32_t a : SW.rpmhOrder) out->seen[out->count++] = {a, SW.rpmhSeen[a]};
    return 0;
}
void wuji_rpmh_sleep_release(void) {}

// Other deep devices are simple pass-through fakes; wuji_deep_gpu is the REAL WujiDeepGpu.c!
static int ok_rest(uint32_t, wuji_deep_look *l) {if (l) l->step = 2; return 0;}
static int ok_off(void) {return 0;}
static int ok_back(uint32_t, wuji_deep_look *l) {if (l) l->step = 10; return 0;}
const wuji_deep_device wuji_deep_radio = {"radio", ok_rest, ok_off, ok_back};
const wuji_deep_device wuji_deep_sound = {"sound", ok_rest, ok_off, ok_back};
const wuji_deep_device wuji_deep_media = {"media", ok_rest, ok_off, ok_back};
const wuji_deep_device wuji_deep_display = {"display", ok_rest, ok_off, ok_back};
const wuji_deep_device wuji_deep_usb = {"usb", ok_rest, ok_off, ok_back};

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
static std::mutex gBoardM; // models single-CPU IRQs-off window between prepare() and restore()
} // extern "C"

IOReturn acknowledgeSleepWakeNotification(void *ref) {
    std::lock_guard<std::mutex> g(gPmM); CHECK(ref == gAckRef); gAcked = true; gPmCv.notify_all(); return 0;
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
        std::unique_lock<std::mutex> g(gPmM);
        gPmCv.wait_for(g, std::chrono::nanoseconds((uint64_t)n.returnValue * 1000 / FAST), [] {return gAcked;});
        gAcked = false;
    }
    uint32_t mine = reason;
    const bool good = gPermit.compare_exchange_strong(mine, 0);
    if (good && SW.onBeforeLastLooks) SW.onBeforeLastLooks();
    if (wuji_sleep_pm_hook(good ? 2 : 1, round) && good) {
        SW.sleeps++;
        {
            std::lock_guard<std::mutex> bg(gBoardM);
            if (gBoard) gBoard->prepare();
            if (SW.onDuringSleep) SW.onDuringSleep();
            if (!armcpu_sleep_power_hook || armcpu_sleep_power_hook(true, 0, 0, 0)) {
                if (armcpu_sleep_deep_hook) (void)armcpu_sleep_deep_hook();
                if (armcpu_sleep_power_hook) (void)armcpu_sleep_power_hook(false, 0, 1, 0);
            }
            armcpu_sleep_stats.last_reason = 2; armcpu_sleep_stats.last_intid = 27;
            if (gBoard) gBoard->restore();
        }
    }
    __atomic_store_n(&wuji_sleep_bound, 0u, __ATOMIC_RELEASE);
    CHECK(wuji_sleep_pm_hook(3, round) == 1);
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
int wuji_ufs_sleep_quiesce(uint32_t) {SW.diskQuiesces++; mark("-disk"); if (SW.onAfterDiskQuiesce) SW.onAfterDiskQuiesce(); return 0;}
int wuji_ufs_sleep_resume(void) {mark("+disk"); return 0;}
boolean_t wuji_ufs_sleep_free(void) {return 1;}
int wuji_sync_volumes(void) {return 0;}
boolean_t IOPMRootDomainGetWillShutdown(void) {return 0;}
unsigned int cpu_broadcast_xcall_simple(boolean_t, void (*)(void *), void *p) {for (int c = 0; c < 8; ++c) static_cast<volatile uint32_t *>(p)[0] |= 1u << c; return 8;}
static Cpu gCpus[8];
processor_t cpu_to_processor(int c) {return &gCpus[c];}
processor_t thread_bind(processor_t) {return PROCESSOR_NULL;}
int cpu_number(void) {return 0;}
kern_return_t thread_terminate(thread_t) {return KERN_SUCCESS;}
void boot_reset_watchdog_stop(void) {}
int boot_reset_watchdog_ping(void) {return 0;}
int boot_reset_watchdog_alive(uint32_t) {return 1;}
int boot_reset_guard(unsigned which, uint32_t s) {if (which == BR_GUARD_SLEEP) SW.guardLeft = s; return BR_GUARD_DONE;}
uint32_t boot_reset_guard_left(unsigned which) {return which == BR_GUARD_SLEEP ? SW.guardLeft.load() : 0;}
uint32_t boot_reset_deadline_left(void) {return 86400;}
uint32_t boot_reset_watchdog_ago(void) {return 1;}
bool native_legacy_freeze_init(void) {return true;}
int wuji_display_sleep(uint32_t) {return 0;}
void wuji_display_wake(void) {}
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
// NOTE: NO wuji_gpu_* fakes here! All wuji_gpu_* calls resolve to REAL WujiGpu.c!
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
int wuji_usb_cdc_get_link(struct wuji_usb_cdc_link *l) {*l = {}; l->ready = 1; return 1;}
int wuji_key_news(bool) {return 0;}
bool wuji_key_wakes(void) {return false;}
bool wuji_user_input(void) {return false;}
void wuji_power_ask(uint32_t) {}
int wuji_ddr_claim(unsigned) {return 0;}
int wuji_ddr_write(int, unsigned *) {return 0;}
void wuji_ddr_release(void) {}
} // extern "C"

IOPMrootDomain *IOService::getPMRootDomain() {return &gRoot;}
void IOPMrootDomain::requestUserActive(IOService *, const char *) {}
IOReturn IOPMrootDomain::getAggressiveness(unsigned long, unsigned long *m) {*m = 1; return 0;}
int IOPMrootDomain::getPMAssertionLevel(int) {return 0;}
IORegistryEntry *IORegistryEntry::fromPath(const char *, const char *) {return nullptr;}
OSObject *IORegistryEntry::copyProperty(const char *) {return nullptr;}
bool IORegistryEntry::setProperty(const char *, const char *) {return true;}
IONotifier *registerSleepWakeInterest(IOServiceInterestHandler, void *, void *) {return &gNote;}
IONotifier *registerPrioritySleepWakeInterest(IOServiceInterestHandler h, void *, void *) {gPmHandler = h; return &gNote;}

static void initWorld(int bootLevel, bool full) {
    SW.gpuBootLevel = bootLevel;
    sleep_gpu_init(bootLevel, full);
    SW.region(0x100000, 0x1f0000);   // GCC (includes 0x71004 & 0x77000 UFS clocks)
    SW.region(0x3d99080, 0x20);      // GPUCC CX GDSC (0x9080 + 0x9094)
    SW.region(0x1d84000, 0x3000);    // UFS
    SW.region(0x15000000, 0x100000); // SMMU
    SW.region(0x0c3f0000, 0x1000);   // AOP
    SW.region(0x81d00000, 0x200000); // SMEM
    SW.region(0x16520000, 0x10000);  // RSC
    SW.region(0x0c940000, 0x200);    // SPMI
    // UFS + SMMU + RSC TCS baseline so depth-4 deep sleep completes cleanly
    for (const uint32_t c : {0x06cu, 0x030u, 0x0d8u, 0x02cu, 0x07cu, 0x0bcu, 0x018u, 0x0f0u, 0x028u})
        SW.set(0x100000 + 0x77000 + c, 1);
    SW.set(0x100000 + 0x77068, 0x100); SW.set(0x100000 + 0x770ec, 0x200); SW.set(0x100000 + 0x77058, 0x300);
    const std::pair<uint32_t, uint32_t> hc[] = {
        {0x18, 0x1003}, {0x24, 0xfff}, {0x30, 0x10f}, {0x34, 1}, {0x50, 0x8000000}, {0x54, 8},
        {0x60, 1}, {0x70, 0x8001000}, {0x74, 8}, {0x80, 1}, {0xdc, 0x05000006}, {0x2700, 5}, {0x270c, 5}
    };
    for (const auto &[o, v] : hc) SW.set(0x1d84000 + o, v);
    SW.set(0x15000000 + 0x20, 64); SW.set(0x15000000 + 0x24, 2u << 28);
    SW.set(0x15000000 + 0x800 + 4 * 5, (1u << 31) | 0x60); SW.set(0x15000000 + 0xc00 + 4 * 5, 2);
    for (const uint32_t o : {0x0u, 0x10u, 0x20u, 0x24u, 0x30u, 0x38u}) SW.set(0x15000000 + (8 + 2) * 0x1000 + o, 0x11110000 + o);
    for (uint32_t t = 0; t < 8; ++t) SW.set(0x16520000 + 0xd00 + 672 * t + 0x28, 1);
    SW.set(0x16520000 + 0xd00 + 672 * 3 + 0x2c, 3);
    SW.set(0x16520000 + 0xd00 + 672 * 3 + 0x34, 0x10008); SW.set(0x16520000 + 0xd00 + 672 * 3 + 0x38, 0x30000); SW.set(0x16520000 + 0xd00 + 672 * 3 + 0x3c, 4);
    SW.set(0x16520000 + 0xd00 + 672 * 3 + 0x34 + 24, 0x10008); SW.set(0x16520000 + 0xd00 + 672 * 3 + 0x38 + 24, 0x50030); SW.set(0x16520000 + 0xd00 + 672 * 3 + 0x3c + 24, 0x60004001);
    SW.set(0x0c3f0000 + 0x48, 'a' | 'o' << 8 | 's' << 16 | 'd' << 24);
    SW.set(0x0c3f0000 + 0x68, 'c' | 'x' << 8 | 's' << 16 | 'd' << 24);
    SW.set(0x0c3f0000 + 0x88, 'd' | 'd' << 8 | 'r' << 16 | ' ' << 24);
    const uint64_t SMEM = 0x81d00000;
    const QcomSmem s = {(volatile uint8_t *)SW.at(SMEM), 0x200000};
    auto word = [&](uint32_t o, uint32_t v) {SW.set(SMEM + o, v);};
    const uint32_t toc = 0x200000 - 0x1000, e0 = toc + 32, e1 = toc + 80;
    const uint32_t h_all = 0xfffe | (0xfffeu << 16), h_soccp = 0 | (19u << 16);
    word(toc, 0x434f5424); word(toc + 4, 1); word(toc + 8, 2);
    word(e0, 0x1000); word(e0 + 4, 0x1000); word(e0 + 12, h_all); word(e0 + 16, 8);
    word(0x1000, 0x54525024); word(0x1004, h_all); word(0x1008, 0x1000); word(0x100c, 32); word(0x1010, 0x1000);
    word(e1, 0x2000); word(e1 + 4, 0x1000); word(e1 + 12, h_soccp); word(e1 + 16, 8);
    word(0x2000, 0x54525024); word(0x2004, h_soccp); word(0x2008, 0x1000); word(0x200c, 32); word(0x2010, 0x1000);
    QcomSmemPartition p;
    CHECK(!qcom_smem_partition(&s, 0xfffe, 0xfffe, &p));
    CHECK(!qcom_smem_alloc(&s, &p, 631, 48));
    uint32_t o = 0, bytes = 0;
    CHECK(!qcom_smem_find(&s, &p, 631, &o, &bytes));
    word(o, 'a' | 'p' << 8 | 's' << 16 | 's' << 24);
    CHECK(!qcom_smem_partition(&s, 0, 19, &p));
    CHECK(!qcom_smem_alloc(&s, &p, 607, 48));
    CHECK(!qcom_smem_find(&s, &p, 607, &o, &bytes));
    word(o + 4, 3); word(o + 8, 20); word(o + 16, 10); word(o + 24, 5); // soccp asleep
    uint32_t bcm = 0x50000;
    for (const char *n : {"MC0","SH0","SN4","MM1","CO0","MM0","QUP0","QUP1","QUP2","QUP3","QUP4","QPC0","SN2","SN3","SN0","CN1","CN0","SH1","CE0","LP0","ACV"}) SW.rpmhNames[n] = bcm += 4;
    SW.rpmhNames["cx.lvl"] = 0x30000; SW.rpmhNames["mx.lvl"] = 0x30010; SW.rpmhNames["mxc.lvl"] = 0x300a0; SW.rpmhNames["mmcx.lvl"] = 0x30080; SW.rpmhNames["xo.lvl"] = 0x300e0;
    SW.pmic[0x13] = 2;
    wuji_sleep_probe();
    for (int i = 0; i < 20000; ++i) {
        char b[WUJI_SLEEP_TEXT]; size_t len = 0;
        if (!wuji_sleep_text(b, sizeof b, &len) && strstr(b, "ready=1")) break;
        usleep(500);
    }
    std::thread([] {for (;;) {wuji_usb_stats[6] = wuji_usb_stats[6] + 1; usleep(1000);}}).detach();
}

static std::string sleepText() {std::lock_guard<std::mutex> bg(gBoardM); char b[WUJI_SLEEP_TEXT]; size_t n = 0; CHECK(!wuji_sleep_text(b, sizeof b, &n)); return b;}
static std::string stage() {const std::string t = sleepText(); size_t a = t.find("stage="); return a == std::string::npos ? "" : t.substr(a + 6, t.find(' ', a) - a - 6);}
static bool waitStage(const char *want, int ms = 10000) {
    for (int i = 0; i < ms * 2; ++i) {if (stage() == want) return true; usleep(500);}
    fprintf(stderr, "never reached stage %s (is %s)\n%s\n", want, stage().c_str(), sleepText().c_str());
    return false;
}
static int confirmNow() {
    std::string l; {std::lock_guard<std::mutex> g(SW.logm); l = SW.log;}
    size_t p = l.rfind("number ");
    if (p == std::string::npos) return -1;
    uint32_t r = 0;
    sscanf(sleepText().c_str(), "round=%u", &r);
    char c[64]; snprintf(c, sizeof c, "ok %u %.8s", r, l.c_str() + p + 7);
    return wuji_sleep_command(c);
}

static void runOne(const char *name, int bootLevel, bool full, std::function<void()> fn) {
    fflush(stdout); fflush(stderr);
    pid_t pid = fork();
    if (!pid) {
        alarm(30);
        gCase = name;
        initWorld(bootLevel, full);
        fn();
        printf("ok   %s (%d checks)\n", name, gChecks.load());
        fflush(stdout);
        _exit(gBad != 0);
    }
    int st = 0;
    waitpid(pid, &st, 0);
    if (st) {fprintf(stderr, "FAIL %s (status %d)\n", name, st); exit(1);}
}

int main() {
    // 1. Shallow sleep (!s->deep) with GPU disabled (level=0 and level=-1): full stopAll->lastLooks->wake->partBack->confirm
    for (int lvl : {0, -1}) {
        runOne(lvl == 0 ? "shallow-disabled-0" : "shallow-disabled-neg1", lvl, false, [] {
            EQ(wuji_sleep_command("10"), 0);
            CHECK(waitStage("awake"));
            EQ(SW.sleeps.load(), 1);
            EQ(confirmNow(), 0);
            CHECK(waitStage("done"));
        });
    }

    // 2. Deep sleep with GPU disabled + gcc bit0=1 & bit31=0 + both domain halves off -> real WujiDeepGpu.c returns ENXIO -> completes
    runOne("deep-disabled-enxio", 0, false, [] {
        joint_deep_allow_all();
        SW.set(0x100000 + 0x71004, 1u);
        SW.set(0x3d99080, 0u);
        SW.set(0x3d99080 + 0x14, 0u);
        EQ(wuji_deep_command("4 10"), 0);
        CHECK(waitStage("awake"));
        EQ(SW.sleeps.load(), 1);
        EQ(confirmNow(), 0);
        CHECK(waitStage("done"));
    });

    // 2b. Deep sleep with GPU disabled but gcc=0 (bus clock not enabled) -> real WujiDeepGpu.c refuses ENOTSUP -> cancels on why=gpu
    runOne("deep-disabled-gcc0-refused", 0, false, [] {
        joint_deep_allow_all();
        SW.set(0x100000 + 0x71004, 0u);
        SW.set(0x3d99080, 0u);
        SW.set(0x3d99080 + 0x14, 0u);
        EQ(wuji_deep_command("4 10"), 0);
        CHECK(waitStage("cancelled"));
        EQ(SW.sleeps.load(), 0);
        CHECK(sleepText().find("why=gpu") != std::string::npos);
    });

    // 3. Deep sleep with started GPU (level=15, full=true): real WujiDeepGpu.c refuses ENOTSUP -> cancels cleanly & hold(false) restores RUN
    runOne("deep-started-refused", 15, true, [] {
        joint_deep_allow_all();
        SW.set(0x100000 + 0x71004, 1u);
        SW.set(0x3d99080, 0u);
        SW.set(0x3d99080 + 0x14, 0u);
        EQ(wuji_deep_command("4 10"), 0);
        CHECK(waitStage("cancelled"));
        EQ(SW.sleeps.load(), 0);
        CHECK(wuji_gpu_up() && sleep_gpu_state() == WUJI_GPU_RUN);
    });

    // 4. Lock-held OFF in real WujiSleep.cpp:lastLooks(): fixture moves real GPU to OFF and holds gpu_lock > 500 ms -> lastLooks succeeds!
    runOne("lock-held-off-lastlooks", 15, true, [] {
        std::atomic<bool> holdLock{false}, locked{false}, releaseLock{false};
        std::thread locker;
        SW.onBeforeLastLooks = [&] {
            EQ(sleep_gpu_transition(WUJI_GPU_RUN, WUJI_GPU_PARKING), 0);
            EQ(sleep_gpu_transition(WUJI_GPU_PARKING, WUJI_GPU_OFF), 0);
            sleep_gpu_set_inaccessible(true);
            holdLock = true;
            locker = std::thread([&] {
                sleep_gpu_lock_take();
                locked = true;
                while (!releaseLock.load(std::memory_order_acquire)) usleep(1000);
                sleep_gpu_lock_give();
            });
            while (!locked.load(std::memory_order_acquire)) usleep(500);
        };
        SW.onAfterDiskQuiesce = [&] {
            // Reached -disk: real WujiSleep.cpp:lastLooks() succeeded WITHOUT blocking on gpu_lock!
            // Keep OFF state until after sleep so we also check OFF keeps door closed on wake (or move via READY in next case).
            releaseLock = true;
        };
        EQ(wuji_sleep_command("10"), 0);
        // Because GPU stayed OFF (no restore path yet), partBack(Gpu) sees !wuji_gpu_woke() and fails stage=failed after sleep!
        CHECK(waitStage("failed"));
        if (locker.joinable()) locker.join();
        EQ(SW.diskQuiesces.load(), 1);
        EQ(SW.sleeps.load(), 1);
        EQ(sleep_gpu_state(), WUJI_GPU_OFF);
    });

    // 5. Lock-held READY in real WujiSleep.cpp:lastLooks() -> passes lastLooks, then hold(false) reopens READY->RUN -> confirm succeeds!
    runOne("lock-held-ready-full-round", 15, true, [] {
        std::atomic<bool> locked{false}, releaseLock{false};
        std::thread locker;
        SW.onBeforeLastLooks = [&] {
            EQ(sleep_gpu_transition(WUJI_GPU_RUN, WUJI_GPU_PARKING), 0);
            EQ(sleep_gpu_transition(WUJI_GPU_PARKING, WUJI_GPU_READY), 0);
            sleep_gpu_set_inaccessible(true);
            locker = std::thread([&] {
                sleep_gpu_lock_take();
                locked = true;
                while (!releaseLock.load(std::memory_order_acquire)) usleep(1000);
                sleep_gpu_lock_give();
            });
            while (!locked.load(std::memory_order_acquire)) usleep(500);
        };
        SW.onAfterDiskQuiesce = [&] {
            sleep_gpu_set_inaccessible(false);
            releaseLock = true;
        };
        EQ(wuji_sleep_command("10"), 0);
        CHECK(waitStage("awake"));
        if (locker.joinable()) locker.join();
        EQ(SW.diskQuiesces.load(), 1);
        EQ(SW.sleeps.load(), 1);
        EQ(sleep_gpu_state(), WUJI_GPU_RUN);
        EQ(confirmNow(), 0);
        CHECK(waitStage("done"));
    });

    // 6. Negative control: lock held > 500 ms while GPU is still in RUN+held -> real WujiSleep.cpp:lastLooks() fails (EBUSY, why=gpu)!
    runOne("lock-held-run-fails-lastlooks", 15, true, [] {
        std::atomic<bool> locked{false}, releaseLock{false};
        std::thread locker;
        SW.onBeforeLastLooks = [&] {
            locker = std::thread([&] {
                sleep_gpu_lock_take();
                locked = true;
                while (!releaseLock.load(std::memory_order_acquire)) usleep(1000);
                sleep_gpu_lock_give();
            });
            while (!locked.load(std::memory_order_acquire)) usleep(500);
            // Hold lock past 500 ms virtual lastLooks budget (~700 ms / FAST = 18 ms real, hold 60 ms real)
            std::thread([&] { usleep(60000); releaseLock = true; }).detach();
        };
        EQ(wuji_sleep_command("10"), 0);
        CHECK(waitStage("cancelled"));
        releaseLock = true;
        if (locker.joinable()) locker.join();
        EQ(SW.diskQuiesces.load(), 0);
        EQ(SW.sleeps.load(), 0);
        CHECK(sleepText().find("why=gpu") != std::string::npos);
    });

    // 7. Booting (!gpu_full): deep sleep cancels cleanly (there()==ENXIO -> asked(Gpu)=false); shallow sleep fails partBack(Gpu)
    runOne("booting-deep-cancelled", 15, false, [] {
        joint_deep_allow_all();
        EQ(wuji_deep_command("4 10"), 0);
        CHECK(waitStage("cancelled"));
        EQ(SW.sleeps.load(), 0);
        CHECK(sleepText().find("why=gpu") != std::string::npos);
        CHECK(sleepText().find("gpu=6:") != std::string::npos);
    });
    runOne("booting-shallow-failed", 15, false, [] {
        EQ(wuji_sleep_command("10"), 0);
        CHECK(waitStage("failed"));
        EQ(SW.sleeps.load(), 0);
        CHECK(sleepText().find("why=gpu") != std::string::npos);
        CHECK(sleepText().find("gpu=60:") != std::string::npos);
    });

    // 8. TLBI quarantine: deep sleep cancels cleanly (there()==ENXIO); shallow sleep fails partBack(Gpu)
    runOne("tlbi-deep-cancelled", 15, true, [] {
        joint_deep_allow_all();
        sleep_gpu_latch_tlbi();
        EQ(wuji_deep_command("4 10"), 0);
        CHECK(waitStage("cancelled"));
        EQ(SW.sleeps.load(), 0);
        CHECK(sleepText().find("why=gpu") != std::string::npos);
        CHECK(sleepText().find("gpu=6:") != std::string::npos);
    });
    runOne("tlbi-shallow-failed", 15, true, [] {
        sleep_gpu_latch_tlbi();
        EQ(wuji_sleep_command("10"), 0);
        CHECK(waitStage("failed"));
        EQ(SW.sleeps.load(), 0);
        CHECK(sleepText().find("why=gpu") != std::string::npos);
        CHECK(sleepText().find("gpu=60:") != std::string::npos);
    });

    // 9. Post-wake fault detected by real partBack(Gpu) / wuji_gpu_woke() -> stage=failed
    runOne("post-wake-fault", 15, true, [] {
        SW.onDuringSleep = [] { sleep_gpu_set_fsr(0x402); };
        EQ(wuji_sleep_command("10"), 0);
        CHECK(waitStage("failed"));
        EQ(SW.sleeps.load(), 1);
        CHECK(sleepText().find("why=gpu") != std::string::npos);
    });

    printf("sleep: all right\n");
    return 0;
}
