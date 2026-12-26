// SPDX-License-Identifier: BSD-2-Clause-Patent
// Power and volume buttons of wuji (boot argument buttons=1), sent as the Consumer Power, Volume Increment and Volume Decrement bits
// of the HID input device's report 2 (drivers/ShengHidInput), as UniXNU-sheng's package/ButtonProbe.cpp sends them: its sink,
// statistics word layout, synthetic press and boot argument are kept. Only the hardware side differs, because the SM8850 is not
// the SM8550:
// - The SPMI arbiter is version 8 ("qcom,canoe-spmi-pmic-arb", Linux drivers/spmi/spmi-pmic-arb.c v8), as wuji's live devicetree
//   (Android: arbiter@c400000 reg core/chnls/obsrvr/chnl_map) and data-a-live's pandora keys driver for the same SoC
//   (xnu/patches/0128-pandora-keys-spmi-v8-tlmm.patch, 0130) give it: core 0x0c400000 (FEATURES +4: bus 0 APID count, 13 bits),
//   APID to PPID map "chnl_map" 0x0c403000 + 4n (PPID bits 12:0), bus 0 owner table "chnl_owner" 0x0c42a000 + 4n (bits 2:0),
//   observer channels 0x0c4c0000 + 0x20 * APID for EE 0, with the CMD/STATUS/RDATA0 layout of version 7 (BootResetCore.h).
// - Power and volume down are the PMK8850 (SID 0) pon_hlos@1300: RT_STS 0x10, bit 7 power, bit 6 resin (Android: pmic_pwrkey,
//   pmic_resin under c426000.spmi:pmk8850@0:pon_hlos@1300).
// - Volume up is gpio-keys on TLMM GPIO 101, active low (Android: soc/gpio_keys/vol_up, linux,code 115, gpios <tlmm 101 1>). The
//   pins sit 0x1000 apart from 0x0f100000: the downstream pinctrl adds 0x100000 to the devicetree base, and a read at 0x0f0xxxxx
//   hangs the bus (pandora 0130). GPIO_IN_OUT at +4 bit 0.
// Read only, polled every 20 ms as pandora does while a key is down or changed in the last 10 s, every 50 ms after that (a press
// shorter than 50 ms is the only one that can be missed): sheng's interrupt path (PDC pin 1 to the GIC through armcpu_spi_attach)
// is not mapped on wuji yet. The only stores are observer EXT_READL commands; on macOS with wuji-sleep also those of the power key's
// interrupt, which ends the machine's sleep (keyReady() below).
// b10: a power report is held at least kPowerMinMs (physical presses and sheng_buttons_press alike), the iOS form of sheng's macOS
// 420 ms hold (its ButtonProbe.cpp, PR #154): iOS's IOHIDKeyboardFilter delays Consumer Power from a keyboard-conforming service
// (NativeHidInput's report 2) by kLockKeyDelayMS = 150 ms and drops the press when the release comes inside that delay
// (processLockKeyDelay), so apfs-131's 150 ms synthetic press never reached backboardd. 300 ms leaves SpringBoard a ~150 ms press,
// under its 0.4 s long-press timeout.
// [0] stage (1 mapped, 2 found, 3 polling; negatives: the step that failed), [1] polls, [2] reports, [3] pressed mask,
// [4] power APID, [5] GPIO 101 control word, [6] arbiter version, [7] bus 0 APIDs, [8] last error, [9] failed reads
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "WujiLog.h"
extern "C" {
#include "BootResetCore.h"
}
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#include <IOKit/pwr_mgt/RootDomain.h>
#include <sys/errno.h>
#include "WujiSleep.h"
extern "C" int armcpu_spi_take(uint32_t, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" int armcpu_spi_give_back(uint32_t) __attribute__((weak_import));
extern "C" int armcpu_spi_mask(uint32_t, bool) __attribute__((weak_import));
extern "C" {volatile int32_t wuji_key_state; volatile uint32_t wuji_inputs, wuji_dark_spell;}
#endif

extern "C" {volatile int32_t native_buttons_stats[10]; volatile int32_t wuji_power_lit;}
extern "C" bool wuji_display_dark(void);   // WujiDisplayStandby.cpp

namespace {
constexpr uint64_t kCore = 0x0c400000, kChnlMap = 0x0c403000, kChnlOwner = 0x0c42a000, kObsrvr = 0x0c4c0000;
constexpr uint64_t kTlmmGpio101 = 0x0f100000 + 0x1000 * 101;
constexpr uint32_t kV8Min = 0x80000000u, kMaxApids = 8192, kPonPpid = 0x013;
constexpr uint8_t kRtSts = 0x10, kPowerBit = 1u << 7, kResinBit = 1u << 6;
constexpr unsigned kSpmiTries = 3;
constexpr unsigned kPollMs = 20, kIdlePollMs = 50, kIdleAfterMs = 10000;
// The "still polling" line: every 30 s, the first 20 times only.
constexpr unsigned kBeatMs = 30000, kBeats = 20;
// Report 2 bits (NativeHidInput): 1 Power, 2 Volume Increment, 3 Volume Decrement.
constexpr uint32_t kReportPower = 1u << 1, kReportVolumeUp = 1u << 2, kReportVolumeDown = 1u << 3;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
constexpr unsigned kPowerMinMs = 420;   // loginwindow ignores a press under its 350 ms debounce (UniXNU-sheng)
constexpr uint64_t kPowerBriefNs = 1000000000, kBlindNs = 500000000, kAskNs = 5000000000, kLateNs = 10000000000;
uint64_t gPressedAt;            // when a press that may ask for a dark display began, 0: none
uint32_t gPressed;              // wuji_inputs with the last press in it and nothing after
volatile bool gBrief;           // such a press is over, and its release not reported yet
uint32_t gPressTurn;
bool gHidDown;                  // a second press can be hidden by the minimum HID hold
bool gWakeKey;                  // only wuji-sleep=1 or 2 may use the PON interrupt
IOLock *gAskLock;               // cancellation of a pending display-off also works without system sleep
uint64_t gAskedAt, gTakenBackAt;   // when the request was made, when input cancelled a live request
IOLock *gPonLock;               // the PON's channels take one command at a time
volatile bool gSwallow;         // the press that woke the machine is not told to macOS as well
// A literal of its own in __DATA_CONST: this kernel's __TEXT is full (as WujiSleep.cpp's SC).
#define KC(literal) ([]() -> const char * { \
    static const char wuji_key_words[] __attribute__((section("__DATA_CONST,__const"))) = literal; \
    return wuji_key_words; \
}())
#else
constexpr unsigned kPowerMinMs = 300;
#endif

struct Window {IOMemoryMap *map; volatile uint32_t *va;};
Window gCore, gMap, gOwner, gObs, gTlmm;
br_arbiter gArb;
int gPon = -1;
bool gVolumeUp;
void (*volatile gSink)(void *, uint32_t);
void *volatile gSinkContext;

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
void fail(int step, int error) {
    native_buttons_stats[8] = error; native_buttons_stats[0] = -step;
    IOLog("wuji buttons: step %d failed (%d)\n", step, error);
}
// Before the first access to each register region, as pandora's keys driver does: name it on the console, so a bus hang leaves
// the name as the last line.
void next(const char *what, uint64_t pa) {IOLog("wuji buttons: next: first read of %s at %#llx\n", what, pa); IOSleep(50);}

// The APID that serves ppid, as pandora picks it: the first mapping, replaced by one EE 0 owns. -1 when there is none.
int findApid(uint32_t ppid, uint32_t count) {
    int found = -1;
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t map = gMap.va[i];
        if (!map || (map & 0x1fffu) != ppid) continue;
        if (found < 0 || (gOwner.va[i] & 7u) == gArb.ee) found = (int)i;
    }
    return found;
}

// One register written through a read-write channel (wuji_spmi_write8 below).
int spmiWrite(volatile uint32_t *ch, uint32_t ppid, uint8_t reg, uint8_t value) {
    int rc = 0;
    for (unsigned n = 0; n < kSpmiTries; ++n) {     // as wuji_spmi_read8: the same byte to the same register again
        ch[0x10 / 4] = value;
        __asm__ volatile("dmb oshst" ::: "memory");
        ch[0] = ((uint32_t)reg << 4) | 0u;
        __asm__ volatile("dsb osh" ::: "memory");
        IODelay(BR_SETTLE_US);
        rc = -6;
        uint32_t st = 0;
        for (unsigned i = 0; rc == -6 && i < 1000; ++i) {
            st = ch[0x08 / 4];
            if (st & 1u) rc = (st & 0x7eu) ? -5 : 0;
            else IODelay(1);
        }
        if (rc != -5) break;                        // done, or no answer at all
        WUJI_LOG("wuji spmi: write %#x of %#x: status %#x\n", reg, ppid, st);
    }
    return rc;
}

// Every report goes out here. macOS sleeps the whole system on a short press with the display lit, and system sleep is off on wuji, so
// nothing would happen: such a press asks for a dark display (wuji_power_ask below). After the release, or the release would wake it again.
// A longer hold stays loginwindow's. The machine's own sleep (WujiSleep.cpp) follows once it is dark. The key's own events are cleared here, at the
// release; whatever comes from now on is another press.
void sendReport(void (*sink)(void *, uint32_t), uint32_t mask) {
    sink(gSinkContext, mask);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    gHidDown = mask & kReportPower;
    if (gHidDown || !gBrief) return;
    gBrief = false;
    if (wuji_power_turn() != gPressTurn) return;
    if (!gAskLock) {(void)__atomic_fetch_add(&wuji_power_lit, 1, __ATOMIC_RELAXED); return;}
    if (__atomic_load_n(&wuji_inputs, __ATOMIC_ACQUIRE) != gPressed) return;   // something else since, while the report was held back
    if (gWakeKey) (void)wuji_key_news(true);
    wuji_power_ask(gPressed);
#endif
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
uint64_t nowNs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}
// ---- a dark display because somebody asks for it ----
// kern.wuji_power_lit counts the wishes: wuji-rotated (the user's session) sleeps the display when it finds another number there, but not
// for one with this bit: that wish was taken back. If the display goes dark all the same, for the wish was under way already, it is lit again, unless there
// is another wish by then. Stop before the lock screen's own 15–20 s timeout.
constexpr int32_t kTakenBack = 1 << 30;
void takeBack() {wuji_power_lit = wuji_power_lit | kTakenBack;}                     // these two with gAskLock held
bool asking(uint64_t now) {return gAskedAt && now - gAskedAt < kAskNs;}
// What the display does, once a poll.
void darkness(bool wake = false) {
    static const char kWhy[] __attribute__((section("__DATA_CONST,__const"))) = "power key";
    static uint32_t spells;
    IOLockLock(gAskLock);
    const uint64_t now = nowNs();
    const bool dark = gWakeKey ? wuji_display_dark() : wuji_input_dark(), began = dark && !wuji_dark_spell;
    if (!dark) wuji_dark_spell = 0;
    if (began) wuji_dark_spell = ++spells << 1 | asking(now);
    if (began) gAskedAt = 0;
    else if (gAskedAt && !asking(now)) {takeBack(); gAskedAt = 0;}
    const bool light = gTakenBackAt && now - gTakenBackAt < kLateNs && (began || wuji_input_dark());
    if (began || light) gTakenBackAt = 0;
    IOLockUnlock(gAskLock);
    IOPMrootDomain *root = (light || wake) ? IOService::getPMRootDomain() : nullptr;
    if (root) root->requestUserActive(root, kWhy);
}
// The key itself, not its reports: those are held to kPowerMinMs and run two quick presses into one. A second press takes back what the first has
// asked for, and asks for nothing.
void powerMoved(bool down) {
    if (!down) {
        gBrief = gPressedAt && nowNs() - gPressedAt < kPowerBriefNs;
        gPressedAt = 0;
        return;
    }
    gPressTurn = wuji_power_turn();
    gPressed = __atomic_load_n(&wuji_inputs, __ATOMIC_ACQUIRE) + 1;
    const bool again = wuji_user_input() || gBrief;
    if (gHidDown && (gPressTurn & 1u) && gAskLock) darkness(true);
    gPressedAt = again || (gPressTurn & 1u) ? 0 : nowNs();
}
#endif

uint32_t pressed() {
    uint32_t mask = 0;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    // A failed read is no release, for so long. Then the keys are let go, and count again only once they have been seen up.
    static uint8_t last, lost;
    static uint64_t failing;
    static bool was;
    uint8_t pon = 0;
    IOLockLock(gPonLock);
    const int error = br_read8(gObs.va, &gArb, gPon, kRtSts, &pon);
    IOLockUnlock(gPonLock);
    if (error) {
        native_buttons_stats[9] = native_buttons_stats[9] + 1;
        pon = last;
        if (!failing) failing = nowNs();
        else if (nowNs() - failing >= kBlindNs) {lost |= last; gPressedAt = 0;}
    } else {
        failing = 0;
        lost &= pon;
        if (!(pon & kPowerBit)) gSwallow = false;
    }
    last = pon;
    pon &= (uint8_t)~lost;
    const bool power = (pon & kPowerBit) && !gSwallow;
    if (power != was) powerMoved(was = power);
    if (power) mask |= kReportPower;
    if (pon & kResinBit) mask |= kReportVolumeDown;
#else
    uint8_t pon = 0;
    if (!br_read8(gObs.va, &gArb, gPon, kRtSts, &pon)) {
        if (pon & kPowerBit) mask |= kReportPower;
        if (pon & kResinBit) mask |= kReportVolumeDown;
    } else {
        native_buttons_stats[9] = native_buttons_stats[9] + 1;
    }
#endif
    if (gVolumeUp && !(gTlmm.va[1] & 1u)) mask |= kReportVolumeUp;
    return mask;
}

bool setup() {
    gArb.ee = 0;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    unsigned sleeps = 0;
    gWakeKey = PE_parse_boot_argn(KC("wuji-sleep"), &sleeps, sizeof sleeps) && (sleeps == 1 || sleeps == 2);
    __atomic_store_n(&gAskLock, IOLockAlloc(), __ATOMIC_RELEASE);   // touches come from the start
    if (!(gPonLock = IOLockAlloc())) {fail(6, -12); return false;}
#endif
    if (!mapWindow(gCore, kCore, 0x1000) || !mapWindow(gMap, kChnlMap, 4 * kMaxApids) || !mapWindow(gOwner, kChnlOwner, 4 * kMaxApids) ||
        !mapWindow(gTlmm, kTlmmGpio101, 0x1000)) {
        fail(1, -12); return false;
    }
    gArb.core = gCore.va;
    next("arbiter core", kCore);
    const uint32_t version = gCore.va[0], count = gCore.va[1] & 0x1fffu;
    native_buttons_stats[6] = (int32_t)version; native_buttons_stats[7] = (int32_t)count;
    if (version < kV8Min || !count || count > kMaxApids) {fail(2, (int)version); return false;}
    if (!mapWindow(gObs, kObsrvr, ((uint64_t)BR_OBS_APID_STRIDE * count + 0xfff) & ~0xfffull)) {fail(3, -12); return false;}
    next("APID map and bus 0 owner table", kChnlMap);
    gPon = findApid(kPonPpid, count);
    native_buttons_stats[4] = gPon;
    if (gPon < 0) {fail(4, -2); return false;}
    uint8_t probe = 0;
    next("PON observer channel", kObsrvr + BR_OBS_APID_STRIDE * (uint64_t)gPon);
    if (const int rc = br_read8(gObs.va, &gArb, gPon, kRtSts, &probe)) {fail(5, rc); return false;}
    // GPIO 101 must be a GPIO input: FUNC (bits 5:2) 0, OE (bit 9) off. Otherwise volume up is withheld; the PMIC keys still work.
    next("TLMM GPIO 101", kTlmmGpio101);
    const uint32_t ctl = gTlmm.va[0];
    native_buttons_stats[5] = (int32_t)ctl;
    gVolumeUp = !(ctl & 0x3cu) && !(ctl & 0x200u);
    native_buttons_stats[0] = 2;
    IOLog("wuji buttons: arbiter %#x, %u APIDs, PON APID %d rt %#x, gpio101 ctl %#x (volume up %s); polling every %u ms\n",
          version, count, gPon, probe, ctl, gVolumeUp ? "on" : "withheld", kPollMs);
    return true;
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// ---- the power key's interrupt, for the machine's sleep only (boot-arg wuji-sleep) ----
// As Linux's spmi-pmic-arb.c and qcom-pdc.c have it: a press latches in the PON, the arbiter takes it over into IRQ_STATUS of the PON's read-write
// channel and raises SPI 746 through PDC pin 1. That line is on at the GIC only while the boot core waits (ArmCpu); awake the keys are polled as
// ever. Written: of the PON only the power key's bit in SET_TYPE, POL_HIGH, LATCHED_CLR, EN_SET and EN_CLR, of the arbiter only this channel, of the
// PDC only pin 1. All of it is gone with the power. Nothing is written before the line is ours at the GIC (armcpu_spi_take), and if a later step
// fails, everything goes back and is read again.
constexpr uint64_t kChannels = 0x0c900000, kSummary = 0x0c8c0000, kPdc = 0x0b220000;
constexpr unsigned kAccEnable = 0x100 / 4, kIrqStatus = 0x104 / 4, kIrqClear = 0x108 / 4, kPdcVersion = 0x1000 / 4, kPdcPin1 = 0x114 / 4;
constexpr uint32_t kPdc32 = 0x30200, kPdcHighOn = 0xc;   // from version 3.2 on: bit 3 on, bits 2:0 a high level
constexpr uint8_t kSetType = 0x11, kPolHigh = 0x12, kPolLow = 0x13, kLatchedClr = 0x14, kEnSet = 0x15, kEnClr = 0x16, kLatchedSts = 0x18;
constexpr unsigned kGicTries = 3000;                     // polls, 20 to 50 ms apart
Window gChannel, gSummary, gPdc;
volatile uint32_t *gKeyCh;                               // the PON's read-write channel
volatile bool gRang;                                     // the line was up as it was attached
uint8_t gKeyOn, gKeyType, gKeyHigh;                      // the PON's own enable and trigger bits as they were found
bool gKeyTyped;                                          // the trigger has been written to

// With gPonLock held.
int ponRead(uint8_t reg, uint8_t *value) {
    int rc = 1;
    for (unsigned n = 0; n < kSpmiTries && rc; ++n) rc = br_read8(gObs.va, &gArb, gPon, reg, value);
    return rc;
}
// The channel is still the one that was looked at: Linux asks before each command.
__attribute__((noinline)) bool ponOurs() {
    const uint32_t map = gMap.va[gPon];
    return map >> 31 && (map & 0x1fffu) == kPonPpid && (gOwner.va[gPon] & 7u) == gArb.ee &&
           findApid(kPonPpid, (uint32_t)native_buttons_stats[7]) == gPon;
}
// Through that channel only: were the PON to get another one meanwhile, that one is nobody's to write to.
int ponWrite(uint8_t reg) {return ponOurs() ? spmiWrite(gKeyCh, kPonPpid, reg, kPowerBit) : -EIO;}
int keyForget() {
    if (!ponOurs()) return -EIO;
    gKeyCh[kIrqClear] = kPowerBit;
    __asm__ volatile("dsb osh" ::: "memory");
    return ponWrite(kLatchedClr);
}
// A press has to latch, an edge: this tablet's loader leaves the trigger at 0, Linux sets it at every start (qpnpint_irq_set_type). The type first: a
// level of a key that is down would latch at once. What is there already is not written.
bool keyTrigger() {
    for (uint8_t reg = kSetType; reg <= kPolHigh; ++reg) {
        uint8_t now = 0;
        if (ponRead(reg, &now)) return false;
        if (now & kPowerBit) continue;
        if (!ponOurs()) return false;
        const uint8_t was = now, want = now | kPowerBit;
        gKeyTyped = true;
        const int rc = spmiWrite(gKeyCh, kPonPpid, reg, want), unread = ponRead(reg, &now);
        WUJI_LOG("wuji key: PON %#x was %#x, %#x written (%d), reads %#x (%d)\n", reg, was, want, rc, now, unread);
        if (rc || unread || now != want) return false;
    }
    return true;
}
void keyTriggerBack(uint8_t reg, uint8_t was) {
    uint8_t now = 0;
    if (gKeyTyped && (ponRead(reg, &now) || now != was) && ponOurs()) (void)spmiWrite(gKeyCh, kPonPpid, reg, was);
}
// 0: the key is up and nothing of it has been kept; 1: it is down, or has been since the last keyForget; -EIO.
int keyNews() {
    uint8_t rt = 0, latched = 0;
    if (ponRead(kRtSts, &rt) || ponRead(kLatchedSts, &latched)) return -EIO;
    return ((rt | latched | gKeyCh[kIrqStatus]) & kPowerBit) != 0;
}
// Another peripheral holds the line: it would end every sleep at once, and only its own driver may quiet it. -1: none.
int lineTakenBy() {
    for (int w = 0; w < (native_buttons_stats[7] + 31) / 32; ++w) {
        uint32_t up = gSummary.va[w];
        if (w == gPon / 32) up &= ~(1u << (gPon % 32));
        if (up) return 32 * w + __builtin_ctz(up);
    }
    return -1;
}
void keyLine(void *) {(void)armcpu_spi_mask(WUJI_KEY_INTID, true); gRang = true;}   // awake nobody serves it
// Everything as it was found, and read again. enabled: the key's own bit was set here. The step that failed, for keyReady.
int keyUndo(int step, uint32_t pin, uint32_t acc, bool enabled) {
    uint8_t on = 0, type = 0, high = 0;
    IOLockLock(gPonLock);
    const bool cleared = !enabled || !ponWrite(kEnClr);
    keyTriggerBack(kPolHigh, gKeyHigh);
    keyTriggerBack(kSetType, gKeyType);
    const bool known = !(ponRead(kSetType, &type) | ponRead(kPolHigh, &high) | ponRead(kEnSet, &on));
    if (gKeyCh[kAccEnable] != acc && ponOurs()) gKeyCh[kAccEnable] = acc;
    if (gPdc.va[kPdcPin1] != pin) gPdc.va[kPdcPin1] = pin;
    const uint32_t accNow = gKeyCh[kAccEnable], pinNow = gPdc.va[kPdcPin1];
    IOLockUnlock(gPonLock);
    const int rc = armcpu_spi_give_back(WUJI_KEY_INTID);
    const bool same = cleared && known && type == gKeyType && high == gKeyHigh && !((on ^ gKeyOn) & kPowerBit) && accNow == acc && pinNow == pin && !rc;
    WUJI_LOG("wuji key: step %d failed, %s: PON type %#x of %#x, high %#x of %#x, enable %#x of %#x%s, channel %#x of %#x, PDC pin %#x of %#x, GIC %#x\n", step,
             same ? KC("all as it was") : KC("NOT all as it was"), type, gKeyType, high, gKeyHigh, on, gKeyOn, known ? KC("") : KC(" (unknown)"), accNow,
             acc, pinNow, pin, (unsigned)rc);
    return step;
}
// 1: ready; 0: not yet, ask again at the next poll; below: the step that failed, and the machine does not sleep.
int keyReady() {
    if (!gKeyCh) {
        // Who may write to the PON and who gets its interrupts: one of its mappings, and the same. Linux would take the last that has an interrupt
        // owner; two of them are no basis for a write.
        int irq = -1, irqs = 0, ours = 0;
        for (int i = 0; i < native_buttons_stats[7]; ++i) {
            const uint32_t map = gMap.va[i];
            if ((map & 0x1fffu) != kPonPpid) continue;
            if (map >> 31) {irq = i; ++irqs;}
            ours += (gOwner.va[i] & 7u) == gArb.ee;
        }
        if (irq != gPon || irqs != 1 || ours != 1) {
            WUJI_LOG("wuji key: the PON's interrupt is APID %d's of %d, %d of ours\n", irq, irqs, ours);
            return -2;
        }
        const uint64_t pa = kChannels + 0x200ull * (uint64_t)gPon;
        if (!mapWindow(gChannel, pa & ~0xfffull, 0x1000) || !mapWindow(gSummary, kSummary, 0x1000) || !mapWindow(gPdc, kPdc, 0x2000)) return -1;
        next(KC("the PDC"), kPdc + 0x1000);
        const uint32_t version = gPdc.va[kPdcVersion], pin = gPdc.va[kPdcPin1];
        next(KC("the arbiter's summary"), kSummary);
        const int taken = lineTakenBy();
        next(KC("the PON's channel"), pa + 0x100);
        const uint32_t acc = gChannel.va[(pa & 0xfffu) / 4 + kAccEnable], status = gChannel.va[(pa & 0xfffu) / 4 + kIrqStatus];
        uint8_t type = 0, high = 0, low = 0, on = 0;
        IOLockLock(gPonLock);
        const int error = ponRead(kSetType, &type) | ponRead(kPolHigh, &high) | ponRead(kPolLow, &low) | ponRead(kEnSet, &on);
        IOLockUnlock(gPonLock);
        WUJI_LOG("wuji key: PDC %#x pin %#x, line taken by %d, channel on %#x status %#x, PON type %#x high %#x low %#x on %#x (%d)\n", version, pin,
                 taken, acc, status, type, high, low, on, error);
        if (version < kPdc32) return -3;
        if (error) return -4;
        if (taken >= 0) return -9;                            // nobody quiets it for us
        gKeyOn = on; gKeyType = type; gKeyHigh = high;
        gKeyCh = gChannel.va + (pa & 0xfffu) / 4;
    }
    static unsigned tries;
    static bool held;
    uint8_t rt = 0, on = 0;
    if (!held) {
        if (!&armcpu_spi_take || !&armcpu_spi_give_back || !&armcpu_spi_mask) return -5;
        IOLockLock(gPonLock);
        const int error = ponRead(kRtSts, &rt);
        IOLockUnlock(gPonLock);
        if (error) return -6;
        if (rt & kPowerBit) return 0;                    // still down: the press that started the tablet
        uint32_t back = 0;
        uint64_t router = 0;
        const int rc = armcpu_spi_take(WUJI_KEY_INTID, keyLine, nullptr, &back, &router);
        if (rc == (int)kIOReturnNotReady) return ++tries < kGicTries ? 0 : -5;
        WUJI_LOG("wuji key: interrupt %u: %#x, readback %#x, router %#llx\n", WUJI_KEY_INTID, (unsigned)rc, back, (unsigned long long)router);
        if (rc) return -7;                               // somebody else's, and as it was
        held = true;
        if (back != 0xa001 || router) return keyUndo(-7, gPdc.va[kPdcPin1], gKeyCh[kAccEnable], false);   // group 1, off, a level, priority 0xa0, the boot core
    }
    // The first look is some time ago: nothing is written, not even a clear, while another peripheral holds the line.
    IOLockLock(gPonLock);
    const bool taken = lineTakenBy() >= 0, latches = !taken && keyTrigger();
    const int news = !latches || keyForget() ? -EIO : keyNews();
    IOLockUnlock(gPonLock);
    if (news > 0) return 0;                              // pressed just now
    const uint32_t pin = gPdc.va[kPdcPin1], acc = gKeyCh[kAccEnable];
    if (news) return keyUndo(taken ? -9 : latches ? -6 : -10, pin, acc, false);
    gPdc.va[kPdcPin1] = (pin & ~0xfu) | kPdcHighOn;
    (void)armcpu_spi_mask(WUJI_KEY_INTID, false);
    IOSleep(1);                                          // a line that is up already rings now, and no sleep would last
    (void)armcpu_spi_mask(WUJI_KEY_INTID, true);
    if (gRang) return keyUndo(-7, pin, acc, false);
    IOLockLock(gPonLock);
    bool good = ponOurs(), enabled = false;
    if (good) {
        if (!(acc & 1)) gKeyCh[kAccEnable] = 1;
        if (!(gKeyOn & kPowerBit)) {
            // Off until now: what has latched meanwhile must not ring as it goes on.
            good = !ponWrite(kLatchedClr);
            enabled = good;
            good = good && !ponWrite(kEnSet);
        }
        good = good && !ponRead(kEnSet, &on) && (on & kPowerBit) && (gKeyCh[kAccEnable] & 1) && (gPdc.va[kPdcPin1] & 0xf) == kPdcHighOn;
    }
    IOLockUnlock(gPonLock);
    return good ? 1 : keyUndo(-8, pin, acc, enabled);
}
#endif

void buttonsThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "buttons");
    if (!setup()) return;
    native_buttons_stats[0] = 3;
    uint32_t last = 0;
    unsigned quietMs = 0, beatMs = 0, beats = 0, powerMs = 0;
    for (;;) {
        uint32_t mask = pressed();
        native_buttons_stats[1] = native_buttons_stats[1] + 1;
        if (!(mask & kReportPower) && (last & kReportPower) && powerMs < kPowerMinMs) mask |= kReportPower;   // b10: held to kPowerMinMs
        if (mask) quietMs = 0;
        if (mask != last) {
            quietMs = 0;
            last = mask;
            native_buttons_stats[3] = (int32_t)mask;
            void (*sink)(void *, uint32_t) = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
            if (sink) {sendReport(sink, mask); native_buttons_stats[2] = native_buttons_stats[2] + 1;}
            IOLog("wuji buttons: pressed %#x (sink %s)\n", mask, sink ? "yes" : "none");
        }
        const unsigned period = quietMs >= kIdleAfterMs ? kIdlePollMs : kPollMs;
        beatMs += period;
        if (beatMs >= kBeatMs) {   // still polling
            beatMs = 0;
            if (beats < kBeats) {
                beats++;
                IOLog("wuji buttons: %d polls, %d reports, %d failed reads\n", native_buttons_stats[1], native_buttons_stats[2], native_buttons_stats[9]);
            }
        }
        IOSleep(period);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        if (gAskLock) darkness();
        if (gWakeKey && gAskLock && !wuji_key_state) {
            const int state = keyReady();
            if (state) WUJI_LOG("wuji key: %s (%d)\n", state > 0 ? KC("ready") : KC("NOT ready, the machine does not sleep"), state);
            wuji_key_state = state;
        }
#endif
        powerMs = (last & kReportPower) ? powerMs + period : 0;
        if (quietMs < kIdleAfterMs) quietMs += period;
    }
}
}  // namespace

extern "C" void native_buttons_set_sink(void (*sink)(void *, uint32_t), void *context) {
    gSinkContext = context;
    __atomic_store_n(&gSink, sink, __ATOMIC_RELEASE);
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// ---- for WujiSleep.cpp, and TouchProbe.cpp the first ----
extern "C" bool wuji_user_input(void) {
    IOLock *const lock = __atomic_load_n(&gAskLock, __ATOMIC_ACQUIRE);
    if (!lock) return false;
    (void)__atomic_fetch_add(&wuji_inputs, 1u, __ATOMIC_ACQ_REL);
    IOLockLock(lock);
    const uint64_t now = nowNs();
    const bool asked = asking(now);
    if (gAskedAt) {takeBack(); gTakenBackAt = asked ? now : 0; gAskedAt = 0;}
    wuji_dark_spell = wuji_dark_spell & ~1u;
    IOLockUnlock(lock);
    const bool round = gWakeKey && wuji_sleep_give_up();
    return asked || round;
}
extern "C" void wuji_power_ask(uint32_t inputs) {
    if (!gAskLock) return;                               // no buttons
    IOLockLock(gAskLock);
    if (__atomic_load_n(&wuji_inputs, __ATOMIC_ACQUIRE) == inputs && !wuji_input_dark()) {
        gAskedAt = nowNs();
        gTakenBackAt = 0;
        wuji_power_lit = (wuji_power_lit & ~kTakenBack) + 1;
    }
    IOLockUnlock(gAskLock);
}
extern "C" int wuji_key_news(bool clear) {
    if (wuji_key_state != 1) return -ENXIO;
    IOLockLock(gPonLock);
    const int news = clear && keyForget() ? -EIO : keyNews();
    IOLockUnlock(gPonLock);
    if (news) return news;
    const int taken = gKeyCh[kIrqStatus] & ~(uint32_t)(kPowerBit | kResinBit) ? gPon : lineTakenBy();
    static int told = -1;                                // asked for twice a second in the dark
    if (__atomic_exchange_n(&told, taken, __ATOMIC_RELAXED) != taken && taken >= 0) WUJI_LOG("wuji key: APID %d has the line\n", taken);
    if (taken < 0) return 0;
    return -EBUSY;
}
// No lock and no SPMI command: a core that has stopped may hold the one and be in the middle of the other.
extern "C" bool wuji_key_wakes(void) {
    const uint32_t status = gKeyCh[kIrqStatus];
    if (status & kPowerBit) {gSwallow = true; return true;}
    if (status == kResinBit) {                           // volume down: not turned on here, but never the reason to wake
        gKeyCh[kIrqClear] = kResinBit;
        __asm__ volatile("dsb osh" ::: "memory");
    }
    return false;
}
#endif

// A synthetic press for unattended tests: the mask (report 2 bits) is held for `ms` milliseconds (power: at least kPowerMinMs), then
// released. Returns false without a sink.
extern "C" bool sheng_buttons_press(uint32_t mask, uint32_t ms) {
    void (*sink)(void *, uint32_t) = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
    if (!sink) return false;
    if ((mask & kReportPower) && ms < kPowerMinMs) ms = kPowerMinMs;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (mask & kReportPower) powerMoved(true);
#endif
    sendReport(sink, mask);
    IOSleep(ms);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (mask & kReportPower) powerMoved(false);
#endif
    sendReport(sink, 0);
    native_buttons_stats[2] = native_buttons_stats[2] + 2;
    return true;
}

extern "C" void sheng_buttons_probe(void) {
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("buttons", &enabled, sizeof enabled) || enabled != 1 || native_buttons_stats[0]) return;
    native_buttons_stats[0] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(buttonsThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else fail(7, -12);
}

// One PMIC register through this EE's observer channel, for other wuji drivers (TouchProbe.cpp reads the touch avdd switch, PMH0110
// GPIO 8). Only once the buttons thread has mapped the arbiter (stage 2 or later); -1 before, -2 for a PPID with no APID.
extern "C" int wuji_spmi_read8(uint32_t ppid, uint8_t reg, uint8_t *value) {
    if (native_buttons_stats[0] < 2 || !gObs.va || !gMap.va) return -1;
    const int apid = findApid(ppid, (uint32_t)native_buttons_stats[7]);
    if (apid < 0) return -2;
    // Now and then the bus fails a command (wuji: the first look at a pin after boot, status "failed"); the same one again goes through.
    int rc = 0;
    for (unsigned n = 0; n < kSpmiTries; ++n) {
        rc = br_read8(gObs.va, &gArb, apid, reg, value);
        if (!rc) break;
        WUJI_LOG("wuji spmi: read %#x of %#x: %d, status %#x\n", reg, ppid, rc,
                 gObs.va[(BR_OBS_APID_STRIDE * (uint32_t)apid + BR_STATUS) / 4]);
    }
    return rc;
}

// One PMIC register written, as data-a-live's pandora_spmi_write (xnu/patches/0252) does on this SoC: Linux spmi-pmic-arb
// pmic_arb_write_cmd on v8, the read-write channel "chnls" 0x0c900000 + 0x200 * APID (not v7's 0x1000), WDATA0 +0x10, the command
// at +0 (EXT_WRITEL, opcode 0: register << 4, byte count - 1), STATUS +0x08 bit 0 done, bits 1-6 failure. Only for a peripheral
// whose write owner is this EE, as Linux checks. -1 before the arbiter is mapped, -2 no APID, -3 not ours, -4 no mapping,
// -5 failed, -6 timeout.
extern "C" int wuji_spmi_write8(uint32_t ppid, uint8_t reg, uint8_t value) {
    if (native_buttons_stats[0] < 2 || !gObs.va || !gMap.va || !gOwner.va) return -1;
    const int apid = findApid(ppid, (uint32_t)native_buttons_stats[7]);
    if (apid < 0) return -2;
    if ((gOwner.va[apid] & 7u) != gArb.ee) return -3;
    const uint64_t pa = 0x0c900000ull + 0x200ull * (uint64_t)apid;
    Window page{};
    if (!mapWindow(page, pa & ~0xfffull, 0x1000)) return -4;
    const int rc = spmiWrite(page.va + (pa & 0xfffu) / 4, ppid, reg, value);
    page.map->release();
    return rc;
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// A peripheral's read and write channel for a driver that decides about every single command itself (WujiTorch.c: a trigger is never sent again):
// mapped once, for good. owner: the EE that may write it, 0 is this one; claims: how many channels name it. The
// write channel only for one that is ours alone. -1 before the arbiter is mapped, -2 no APID, -4 no mapping; nothing is filled in then.
extern "C" int wuji_spmi_open(uint32_t ppid, volatile uint32_t **read, volatile uint32_t **write, uint32_t *owner, uint32_t *claims) {
    if (native_buttons_stats[0] < 2 || !gObs.va || !gMap.va || !gOwner.va) return -1;
    const uint32_t count = (uint32_t)native_buttons_stats[7];
    const int apid = findApid(ppid, count);
    if (apid < 0) return -2;
    const uint32_t ee = gOwner.va[apid] & 7u;
    uint32_t n = 0;
    for (uint32_t i = 0; i < count; ++i) n += (gMap.va[i] & 0x1fffu) == ppid;
    Window page{};
    const uint64_t pa = 0x0c900000ull + 0x200ull * (uint64_t)apid;
    if (ee == gArb.ee && n == 1 && !mapWindow(page, pa & ~0xfffull, 0x1000)) return -4;
    *read = gObs.va + BR_OBS_APID_STRIDE * (uint32_t)apid / 4;
    *write = page.va ? page.va + (pa & 0xfffu) / 4 : nullptr;
    *owner = ee;
    *claims = n;
    return 0;
}
#endif
