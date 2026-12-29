// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji USB, milestone 1 (boot argument wuji-f bit 0x1, WujiUsb.h): the primary USB controller (DWC3 3.1 at 0x0a600000) in device
// mode as a USB serial port (CDC ACM, VID 0x1209 PID 0x316d, "Lenovo TB324ZC XNU Debug") that carries the kernel console live: on the
// Mac, /dev/cu.usbmodem* (cat or screen it). Each time a program there opens the port (DTR) it replays the console ring from its
// oldest kept line (the whole boot, up to 896 KiB back) and then follows it; nothing is sent while the port is closed. This is
// how UniXNU-pudding (scripts/pudding_usb.c, Xiaomi 17, SM8850) and data-a-live (wsl/pandora_usb.c, Xiaomi 17 Pro, SM8850) get
// their live logs, with the same core (QcomXnuUsbDebug: WujiUsbCdc.c, WujiUsbDwc3.c, WujiUsbQualify.c,
// WujiUsbBypass.c). The Apple device stack (AppleUSBXDCI, IOUSBDeviceFamily, usbmuxd, idevicesyslog) is milestone 2
// (WujiUsbXdci.cpp, wuji-f 0x100, from UniXNU-sheng's drivers/QcomDwc3): it drives the same controller and refuses to start with 0x1.
//
// Order, as pandora's pu_probe and pu_serial, one kernel thread:
//  1. Survey, each region named before its first access (TouchProbe.cpp next()): GCC USB30_PRIM (five clocks, BCR,
//     GDSC); only with clocks running, the power domain up and the reset released, the DWC3 global and device
//     registers twice 100 ms apart (an event count or state that moves means someone still runs it) and QSCRATCH; then the APPS SMMU
//     entry of stream 0x40 and its bank. The inherited-state check needs no new mappings for PHYs or their supplies.
//  2. Unless WUJI_F_USB_AUDIT: one physically contiguous, cacheable 52 KiB buffer (DMA arena + core context: no static arrays in the
//     kernel's __DATA), below 4 GiB if possible, and wuji_usb_cdc_init: the module's inherited-state checks, halt, SMMU plan (no write
//     on wuji: stream 0x40 already selects pass-through bank 4, WujiUsbSoc.h), PHY keep-awake and software VBUS, core reset, run.
//  3. A loop that feeds the console ring (osfmk/console/serial_console.c wuji_log_ring) to the transmit ring while the port is
//     open, restarting from the oldest kept line at each open (serve), and serves controller events: 1 ms passes while anything
//     moves, 10 ms when idle, 50 ms after 5 s without a host (no interrupt: the DWC3 IRQ is not ours). Interrupts are masked
//     only inside one pass (bounded by the core's own 10 ms command timeouts).
//     macOS: bring up a controller found off or left idle without its settings (WujiUsbCold.h, boot argument wuji-usb-cold).
//     A configured or active device is taken as it always was. Audit is read-only.
//  4. kern.wuji_usbhost (WujiUsb.h): the host role and the single steps towards it, done by this same thread between two passes: hostRound,
//     autoTurn. Without a request that is one load a pass.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLocks.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include "BootResetCore.h"
#include "WujiDpu.h"
#include "WujiLog.h"
#include "WujiIdle.h"
#include "WujiSleep.h"
#include "WujiUsb.h"
#include "WujiUsbBank.h"
#include "WujiUsbCdc.h"
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#include "WujiXhciHost.h"
#include "WujiPmicGlink.h"
#include "WujiPmicGlinkCore.h"
#include "WujiUsbRole.h"
#include "WujiUsbCold.h"
#include "Sm8850Platform/Sm8850Rpmh.h"
#endif

extern "C" {
volatile uint32_t wuji_usb_stats[8];
// osfmk/console/serial_console.c (wuji): every console byte, stamped per line; byte n of the stream at wuji_log_ring[n % 1 MiB].
extern char *volatile wuji_log_ring;
extern uint64_t wuji_log_ring_total;
}

extern "C" void wuji_autoreset_note_reboot(void) __attribute__((weak_import));   // 0035: reset 5 s later
extern "C" int boot_reset_guard(unsigned which, uint32_t seconds) __attribute__((weak_import));   // BootReset.c
extern "C" uint32_t boot_reset_guard_left(unsigned which) __attribute__((weak_import));
extern "C" int boot_reset_watchdog_alive(uint32_t seconds) __attribute__((weak_import));
extern "C" uint32_t boot_reset_watchdog_ago(void) __attribute__((weak_import));
extern "C" volatile int32_t boot_reset_wdt_stats[5] __attribute__((weak_import));
extern "C" uint32_t wuji_dpu_flags(void) __attribute__((weak_import));   // WujiDpu.h
extern "C" bool wuji_dpu_ready(void) __attribute__((weak_import));
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
extern "C" void wuji_cpu_idle_hold(int hold);       // patch macos-0103, wuji_cpu_idle.c: WFI only while held
extern "C" int wuji_spmi_read8(uint32_t ppid, uint8_t reg, uint8_t *value);       // ButtonProbe.cpp
extern "C" int wuji_spmi_write8(uint32_t ppid, uint8_t reg, uint8_t value);
extern "C" int wuji_next_clear(uint8_t *was);        // BootDiagExport.c
constexpr bool kAutoAtStart = true;             // true: as if "auto" had been written to kern.wuji_usbhost at the start
#endif

namespace {
// WujiUsbSoc.h's windows (that header is C11; these must stay equal to QUD_GCC_BASE/_BYTES, QUD_DWC3_*, QUD_SMMU_*).
constexpr uint64_t kGcc = 0x00139000, kGccBytes = 0x1000, kDwc = 0x0a600000, kDwcBytes = 0x100000;
constexpr uint64_t kSmmu = 0x15000000, kSmmuBytes = 0x100000;
constexpr uint32_t kSid = 0x40;
constexpr uint64_t kRingBytes = 1024 * 1024;   // serial_console.c WUJI_LOG_RING_BYTES
constexpr uint64_t kRingSlack = 64 * 1024;     // a reader this close to a full lap skips ahead
constexpr uint32_t kClkOff = 1u << 31;
constexpr uint64_t kSwitchPin = 0x0f100000 + 30 * 0x1000;   // TLMM GPIO 30: which Type-C port has the controller, 0 the middle one

// Every string argument lives in __DATA_CONST too (WujiLog.h: the kernel's __TEXT is full).
#define WUJI_USB_TEXT(name, text) const char name[] __attribute__((section("__DATA_CONST,__const"))) = text
WUJI_USB_TEXT(kWhatGcc, "GCC USB30_PRIM");
WUJI_USB_TEXT(kWhatDwc, "DWC3 global and device registers");
WUJI_USB_TEXT(kWhatSmmu, "APPS SMMU stream table");
WUJI_USB_TEXT(kWhatTakeover, "controller takeover (halt, SMMU plan, PHY keep-awake, VBUS, core reset, run)");
WUJI_USB_TEXT(kAtStart, "at start");
WUJI_USB_TEXT(kLater, "100 ms later");
WUJI_USB_TEXT(kStarted, "started");
WUJI_USB_TEXT(kRefused, "refused");
WUJI_USB_TEXT(kRunning, "running");
WUJI_USB_TEXT(kFailed, "failed");
WUJI_USB_TEXT(kStopped, "stopped");
WUJI_USB_TEXT(kConfigured, "configured the device");
WUJI_USB_TEXT(kNotConfigured, "not configured");
WUJI_USB_TEXT(kOpen, "open");
WUJI_USB_TEXT(kClosed, "closed");
WUJI_USB_TEXT(kOpenNote, "\n[wuji usb: port open %u: replaying console bytes %llu..%llu, then live]\n");
WUJI_USB_TEXT(kCommandReset, "reset");
WUJI_USB_TEXT(kCommandKey, "wuji-usb-line");
WUJI_USB_TEXT(kSkipNote, "\n[wuji usb: %llu console bytes skipped]\n");
// kern.wuji_usbhost
WUJI_USB_TEXT(kAckKey, "usbh-ack ");
WUJI_USB_TEXT(kAckFormat, "%08x %d");
WUJI_USB_TEXT(kMarkFormat, "%08x mark");
WUJI_USB_TEXT(kWhatSwitch, "TLMM GPIO 30");
WUJI_USB_TEXT(kCancel, "0");
WUJI_USB_TEXT(kStop, "stop");
WUJI_USB_TEXT(kBank, "bank");
WUJI_USB_TEXT(kLane, "lane");
WUJI_USB_TEXT(kLoad, "load");
WUJI_USB_TEXT(kNever, "no round yet; watchdog status %d, time %d, enable %d");
WUJI_USB_TEXT(kPings, "; pings %d taken, %d refused, last %d s ago");
WUJI_USB_TEXT(kOff, "off");
WUJI_USB_TEXT(kState, "#%08x round %u: %s %u: %s, result %d, %u ms%s");
WUJI_USB_TEXT(kCancelled, ", cancelled");
WUJI_USB_TEXT(kNothing, "");
WUJI_USB_TEXT(kStagePosted, "asked for");
WUJI_USB_TEXT(kStageGuard, "guard armed");
WUJI_USB_TEXT(kStageStopped, "port stopped");
WUJI_USB_TEXT(kStageBank, "bank on");
WUJI_USB_TEXT(kStageLane, "switch over");
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
WUJI_USB_TEXT(kStageLoad, "loading");
WUJI_USB_TEXT(kHost, "host");
WUJI_USB_TEXT(kAuto, "auto");
WUJI_USB_TEXT(kStageRole, "taking the host role");
WUJI_USB_TEXT(kStageDriver, "starting AppleUSBXHCI");
WUJI_USB_TEXT(kStageHosting, "host");
WUJI_USB_TEXT(kStageLeaving, "leaving");
WUJI_USB_TEXT(kEndTime, "time is up");
WUJI_USB_TEXT(kEndAsked, "asked to");
WUJI_USB_TEXT(kEndGone, "unplugged");
WUJI_USB_TEXT(kEndOther, "a device in the other port");
WUJI_USB_TEXT(kEndEmpty, "nothing on the bus");
WUJI_USB_TEXT(kNobody, "no computer in the middle port any more");
WUJI_USB_TEXT(kEndGuard, "the guard cannot be renewed");
WUJI_USB_TEXT(kEndFailed, "failed");
WUJI_USB_TEXT(kEndNone, "never");
WUJI_USB_TEXT(kOn, "on");
WUJI_USB_TEXT(kMiddle, "middle");
WUJI_USB_TEXT(kTail, "tail");
WUJI_USB_TEXT(kSerial, "serial");
WUJI_USB_TEXT(kUnknown, "unknown");
WUJI_USB_TEXT(kEmpty, "no device");
WUJI_USB_TEXT(kDevice, "device");
WUJI_USB_TEXT(kRole, "; role %s, port %s, auto %s, middle %s, tail %s, typec %d, PORTSC %08x %08x, devices %u hid %u disks %u, seen %d, "
              "last error %d at %s, returned: %s, left behind %u%s");
WUJI_USB_TEXT(kRestart, ": no host role before a restart");
WUJI_USB_TEXT(kWhatCold, "what the cold start needs");
#endif
WUJI_USB_TEXT(kStageStart, "port starting");
WUJI_USB_TEXT(kStageHost, "waiting for the host");
WUJI_USB_TEXT(kStageAck, "waiting for the answer");
WUJI_USB_TEXT(kStageDone, "done");
WUJI_USB_TEXT(kStageRefused, "refused, nothing touched");
WUJI_USB_TEXT(kStageOuter, "refused, nothing touched: kern.wuji_guard has too little left");
WUJI_USB_TEXT(kStageHeld, "GIVEN UP, waiting for the guard's reset");

struct Window {IOMemoryMap *map; volatile uint32_t *va;};
Window gGcc, gDwc, gSmmu, gSwitch;
uint32_t gFlags;
wuji_usb_cdc_platform gPlatform;

bool mapWindow(Window &w, uint64_t base, uint64_t size) {   // TouchProbe.cpp mapWindow
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
uint32_t rd(const Window &w, uint32_t off) {   // TouchProbe.cpp rd
    uint32_t v = w.va[off / 4];
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}
void wr(const Window &w, uint32_t off, uint32_t v) {     // Gunyah: not a store of the zero register
    __asm__ volatile("dsb sy\n\tstr %w0, [%1]\n\tdsb sy" :: "r"(v), "r"(w.va + off / 4) : "memory");
}
// Before the first access to each register region (TouchProbe.cpp next): a bus hang leaves the name as the last line. The long
// pause lets wuji_ufs.c copy the ring to the log file (about once a second) before a hang can stop it.
void next(const char *what, uint64_t pa, unsigned ms) {
    WUJI_LOG("wuji usb: next: first access to %s at %#llx\n", what, pa);
    IOSleep(ms);
}
void fail(int step) {wuji_usb_stats[0] = (uint32_t)-step; WUJI_LOG("wuji usb: step %d failed\n", step);}

// pandora_usb.c pu_dwc3 (offsets from 0xa600000).
void dwcDump(const char *when, bool save) {
    WUJI_LOG("wuji usb: dwc3 %s: GSNPSID %08x GCTL %08x GSTS %08x GUSB2PHYCFG %08x GUSB3PIPECTL %08x DCFG %08x DCTL %08x DEVTEN %08x "
             "DSTS %08x DALEPENA %08x GEVNT %08x:%08x size %08x count %08x HWPARAMS0 %08x HWPARAMS3 %08x\n", when,
             rd(gDwc, 0xc120), rd(gDwc, 0xc110), rd(gDwc, 0xc118), rd(gDwc, 0xc200), rd(gDwc, 0xc2c0), rd(gDwc, 0xc700),
             rd(gDwc, 0xc704), rd(gDwc, 0xc708), rd(gDwc, 0xc70c), rd(gDwc, 0xc720), rd(gDwc, 0xc404), rd(gDwc, 0xc400),
             rd(gDwc, 0xc408), rd(gDwc, 0xc40c), rd(gDwc, 0xc140), rd(gDwc, 0xc14c));
    WUJI_LOG("wuji usb: qscratch %s: GENERAL_CFG %08x HS_PHY_CTRL %08x SS_PHY_CTRL %08x PWR_EVNT_IRQ_STAT %08x\n", when,
             rd(gDwc, 0xf8808), rd(gDwc, 0xf8810), rd(gDwc, 0xf8830), rd(gDwc, 0xf8858));
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    WUJI_LOG("wuji usb: %s: GUCTL1 %08x Cgctl %08x\n", when, rd(gDwc, 0xc11c), rd(gDwc, 0xf8828));
#endif
    if (save) {
        wuji_usb_stats[1] = rd(gDwc, 0xc120); wuji_usb_stats[2] = rd(gDwc, 0xc110);
        wuji_usb_stats[3] = rd(gDwc, 0xc704); wuji_usb_stats[4] = rd(gDwc, 0xc70c);
    }
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
struct ColdIo {                         // WujiUsbCold.h
    Window own[wuji_usb_cold::Wins];
    Window &at(wuji_usb_cold::Win w) {return w == wuji_usb_cold::Gcc ? gGcc : w == wuji_usb_cold::Dwc ? gDwc : own[w];}
    bool map(wuji_usb_cold::Win w) {return at(w).va || mapWindow(at(w), wuji_usb_cold::kPlace[w].pa, wuji_usb_cold::kPlace[w].bytes);}
    uint32_t rd(wuji_usb_cold::Win w, uint32_t off) {return ::rd(at(w), off);}
    void wr(wuji_usb_cold::Win w, uint32_t off, uint32_t v) {::wr(at(w), off, v);}
    void pause(uint32_t us) {if (us < 1000) IODelay(us); else IOSleep(us / 1000);}
    void soon(uint32_t pa) {next(kWhatCold, pa, 1200);}
    int guard(uint32_t s) {return &boot_reset_guard ? boot_reset_guard(BR_GUARD_USB, s) : BR_GUARD_NOBODY;}
    int unmark(uint8_t *was) {return wuji_next_clear(was);}
    int known(const char *rail) {QcomRpmhResource r; return wuji_rpmh_find(rail, &r);}
    int vote(const char *rail, uint32_t mv) {return wuji_rpmh_vrm_on(rail, mv, 7);}     // 7: high power
    int drop(const char *rail) {return wuji_rpmh_vrm_enable(rail, 0);}
    int get(uint32_t ppid, uint8_t reg, uint8_t *v) {return wuji_spmi_read8(ppid, reg, v);}
    int put(uint32_t ppid, uint8_t reg, uint8_t v) {return wuji_spmi_write8(ppid, reg, v);}
};
wuji_usb_cold::Cold<ColdIo> gCold;      // with wuji_port0_take held
uint32_t gColdArg = 1;                  // wuji-usb-cold. 0: a controller that is off stays off; 1: it is brought up; 2, 3: test images only, Cold::off
bool gStartPort;                        // the USB thread's: wuji_usb_start took the port, before the display could
void startPortGive() {if (gStartPort) wuji_port0_give(); gStartPort = false;}
WUJI_USB_TEXT(kAfterCold, "after cold start");
int refused() {WUJI_LOG("wuji usb: handoff refused, no takeover\n"); return -2;}
#else
void startPortGive() {}
#endif

// Step 1. Returns 0 when the controller may be taken over.
bool clocksOn() {
    // pandora_usb.c pu_clk: core 0x018, iface 0x090, aggr 0x094, utmi 0x02c, sleep 0x028; BCR 0, GDSCR 4, CFG_GDSCR 8.
    const uint32_t core = rd(gGcc, 0x018), iface = rd(gGcc, 0x090), aggr = rd(gGcc, 0x094), utmi = rd(gGcc, 0x02c),
                   sleep = rd(gGcc, 0x028), bcr = rd(gGcc, 0x000), gdscr = rd(gGcc, 0x004), cfg = rd(gGcc, 0x008);
    WUJI_LOG("wuji usb: clocks core %08x iface %08x aggr %08x utmi %08x sleep %08x; BCR %08x GDSCR %08x CFG_GDSCR %08x\n",
             core, iface, aggr, utmi, sleep, bcr, gdscr, cfg);
    // pandora's gate before reading the controller, plus CFG_GDSCR.POWER_UP_COMPLETE (bit 16), which QcomUsbInspectInherited checks.
    return !((core & kClkOff) || (iface & kClkOff) || !(gdscr & (1u << 31)) || !(cfg & (1u << 16)) || (bcr & 1u));
}
__attribute__((minsize)) int survey() {
    if (!mapWindow(gGcc, kGcc, kGccBytes)) return -1;
    next(kWhatGcc, kGcc, 1200);
    bool on = clocksOn();
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    const auto power = gCold.powerState();
    if (power == gCold.Unsafe) return refused();
    on = power == gCold.Up;
    if (gStartPort && !(gFlags & WUJI_F_USB_AUDIT) && (on ? gColdArg == 2 || gColdArg == 3 : gColdArg != 0)) {
        if (!on) WUJI_LOG("wuji usb: handoff off or held in reset, cold start\n");
        gPlatform.cold = gCold.start(on ? gColdArg : 0);
        on = clocksOn() && gPlatform.cold;
    }
#endif
    if (!on) {
        WUJI_LOG("wuji usb: core or iface clock off, power domain off or reset held: the controller is not read\n");
        return -2;
    }
    if (!gDwc.va && !mapWindow(gDwc, kDwc, kDwcBytes)) return -3;
    next(kWhatDwc, kDwc + 0xc000, 1200);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (gCold.powerState() != gCold.Up) return refused();
    const bool inspect = !gPlatform.cold && !(gFlags & WUJI_F_USB_AUDIT) && gColdArg <= 1;
    const int first = inspect ? gCold.inherited() : 0;
#endif
    dwcDump(kAtStart, true);
    IOSleep(100);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (gCold.powerState() != gCold.Up) return refused();
#endif
    dwcDump(kLater, false);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    __atomic_store_n(&gCold.seen, gCold.seen | 1u << wuji_usb_cold::Dwc, __ATOMIC_RELAXED);
    if (inspect) {
        const int last = gCold.inherited();
        if (first == gCold.Invalid || last == gCold.Invalid || (first > 0 && last > 0 && first != last)) return refused();
        if (first > 0 && last > 0) {
            if (!gStartPort || !gColdArg) return refused();
            WUJI_LOG("wuji usb: handoff idle, missing settings, cold start (%d rings)\n", last);
            gPlatform.cold = gCold.start(0, last);
            if (!gPlatform.cold || !clocksOn() || gCold.powerState() != gCold.Up) return refused();
            dwcDump(kAfterCold, true);
        } else if (first == gCold.Configured && last == gCold.Configured) {
            WUJI_LOG("wuji usb: handoff configured, CDC takeover\n");
        } else {
            WUJI_LOG("wuji usb: warning: incomplete but active or changing, CDC takeover\n");
        }
    }
#endif
    if (!mapWindow(gSmmu, kSmmu, kSmmuBytes)) return -4;
    next(kWhatSmmu, kSmmu, 1200);   // as the other regions: long enough for wuji_ufs.c to copy the line before a possible hang
    // TouchProbe.cpp smmuDump: the stream match registers and the bank they select (SMMUv2: banks from (1 << (NUMPAGENDXB + 1))
    // pages; GR1 one page in: CBAR n at +4n, CBA2R n at +0x800 + 4n).
    const uint32_t cr0 = rd(gSmmu, 0), idr0 = rd(gSmmu, 0x20), idr1 = rd(gSmmu, 0x24), nsmr = idr0 & 0xffu;
    const uint64_t page = (idr1 & 0x80000000u) ? 0x10000 : 0x1000, banks = page << (((idr1 >> 28) & 7u) + 1);
    WUJI_LOG("wuji usb: smmu sCR0 %#x (USFCFG %u) IDR0 %#x IDR1 %#x sGFSR %#x\n", cr0, (cr0 >> 10) & 1u, idr0, idr1, rd(gSmmu, 0x48));
    bool matched = false;
    for (uint32_t i = 0; i < nsmr && i < 128; i++) {
        const uint32_t smr = rd(gSmmu, 0x800 + 4 * i);
        if (!(smr & 0x80000000u) || ((kSid ^ smr) & ~(smr >> 16) & 0x7fffu)) continue;
        const uint32_t s2cr = rd(gSmmu, 0xc00 + 4 * i), cb = s2cr & 0xffu;
        matched = true;
        if (((s2cr >> 16) & 3u) == 0 && cb < (idr1 & 0xffu) && banks + (cb + 1) * page <= kSmmuBytes) {
            const uint32_t o = (uint32_t)(banks + cb * page);
            WUJI_LOG("wuji usb: smmu sid %#x: SMR %u = %#x S2CR %#x -> bank %u cbar %#x cba2r %#x sctlr %#x fsr %#x\n", kSid, i, smr,
                     s2cr, cb, rd(gSmmu, (uint32_t)page + 4 * cb), rd(gSmmu, (uint32_t)page + 0x800 + 4 * cb), rd(gSmmu, o),
                     rd(gSmmu, o + 0x58));
        } else {
            WUJI_LOG("wuji usb: smmu sid %#x: SMR %u = %#x S2CR %#x\n", kSid, i, smr, s2cr);
        }
    }
    if (!matched) WUJI_LOG("wuji usb: smmu sid %#x: no stream match (the core claims a free one: WujiUsbBypass.c)\n", kSid);
    return 0;
}

void status(const char *when) {
    qcom_usb_debug_status s;
    bzero(&s, sizeof s);
    wuji_usb_cdc_get_status(&s);
    WUJI_LOG("wuji usb: serial %s: phase %u error %u core %d qcom %u restore %u dma mode %u lease %u at %#llx width %u hwparams0 %#x; "
             "smmu result %u stage %u bank %u slot %u smr %#llx s2cr %#llx; vbus %u/%#x phy %u/%u; polls %u traces %u last %u "
             "%#x/%#x; queued %llu dropped %llu io failed %u\n", when, s.phase, s.error, s.core_result, s.qcom_result,
             s.restore_result, s.dma_mode, s.dma_lease_active, s.dma_pa, s.dma_address_width, s.hwparams0, s.domain_result,
             s.domain_stage, s.domain_bank, s.domain_slot, s.domain_last_address, s.domain_last_expected, s.vbus_owned, s.vbus_saved,
             s.phy_owned, s.phy_applied, s.poll_calls, s.traces, s.last_trace, s.trace_a, s.trace_b, s.transport_pending, s.dropped,
             s.io_failed);
}

// Step 2: the arena (DMA + context), below 4 GiB first (the DWC3's address width is only known from GHWPARAMS0; the core checks it).
IOBufferMemoryDescriptor *gArena;
bool arena(wuji_usb_cdc_platform &p) {
    const uint64_t masks[2] = {0x00000000fffff000ULL, 0x0000000ffffff000ULL};
    for (uint64_t mask : masks) {
        gArena = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
            (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous, WUJI_USB_ARENA_BYTES, mask);
        if (gArena) break;
    }
    if (!gArena) return false;
    IOByteCount length = 0;
    p.arena = gArena->getBytesNoCopy();
    p.arena_pa = gArena->getPhysicalSegment(0, &length, kIOMemoryMapperNone);
    WUJI_LOG("wuji usb: arena %p pa %#llx contiguous %llu of %u bytes\n", p.arena, p.arena_pa, (unsigned long long)length,
             WUJI_USB_ARENA_BYTES);
    // Never released: a core that failed to stop may still write it (QcomXnuUsbDebug's static arena rule).
    return p.arena && p.arena_pa && length >= WUJI_USB_ARENA_BYTES;
}

void linkReport(uint32_t &last) {
    wuji_usb_cdc_link l;
    if (!wuji_usb_cdc_get_link(&l)) return;        // somebody has the core this instant: nothing was read
    const uint32_t now = (l.configured ? 1u : 0u) | (l.dtr ? 2u : 0u) | (l.opens << 2);
    wuji_usb_stats[5] = now;
    if (now == last) return;
    last = now;
    WUJI_LOG("wuji usb: host %s, port %s, opened %u times (events %u commands %u last %#x queued %u failed %d)\n",
             l.configured ? kConfigured : kNotConfigured, l.dtr ? kOpen : kClosed, l.opens, l.events, l.commands,
             l.last_event, l.queued, l.failed);
}

// Where a replay starts: as far back as the lap check in serve() leaves room for, moved up to the first line start found in the
// next 4 KiB of what the writers have finished storing ([from, done)); byte 0 is a line start.
uint64_t replayFrom(const char *ring, uint64_t total, uint64_t done) {
    constexpr uint64_t window = kRingBytes - 2 * kRingSlack;
    if (total <= window) return 0;
    const uint64_t from = total - window;
    for (uint64_t at = from; at < done && at - from < 4096; at++)
        if (ring[at % kRingBytes] == '\n') return at + 1;
    return from;
}

// kern.wuji_usbhost: what is asked for and how far it is, under gHostLock.
struct HostState {
    const char *what, *stage;       // the word, and how far
    uint32_t id, round, count;      // id: the asker's own number for it; round: ours, 0: none this boot; count: the word's number
    int32_t result;
    uint64_t begin, end;            // ms of uptime
    bool busy, cancel, named;       // named: with an ID
};
IOLock *gHostLock;                  // atomic, made before the USB thread is; none: nobody can ask, and the serial port is as ever
HostState gHost;
bool gServing, gHeld;               // gHeld: wuji_usb_hold
uint32_t gPosted;                   // atomic: what serve looks at in each pass
constexpr uint32_t kPostedRound = 1;
[[maybe_unused]] constexpr uint32_t kPostedAuto = 2;    // stays, for autoTurn
// The USB thread's own.
uint32_t gRound, gId;               // the round it is in, or was in last; 0: none this boot
char gAck[32];                      // what the host has to send back, number and result; empty: nothing has been asked, or not on this link
bool gAcked;
UsbBankRoute gRoute;                // the controller's way through the SMMU, from the first round on
#define HOST_LOG(format, ...) WUJI_LOG("wuji usbh: #%08x round %u: " format, gId, gRound, ##__VA_ARGS__)

uint64_t uptimeMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000;
}
void stage(const char *name) {
    HOST_LOG("%s\n", name);
    IOLockLock(gHostLock);
    gHost.stage = name;
    IOLockUnlock(gHostLock);
}
bool cancelled() {
    IOLockLock(gHostLock);
    const bool c = gHost.cancel;
    IOLockUnlock(gHostLock);
    return c;
}

// A line from the host, only on images with the USB console (wuji-f 0x1). "reset" goes back to the boot loader through
// wuji-autoreset (log flush, PSCI reset). Any other line becomes the IOResources property wuji-usb-line, which a bring-up job of
// the image's addon may read; without that job nothing happens.
// The acknowledgement of a kern.wuji_usbhost round is taken here as well: it has to work before any program of the system does.
uint32_t gLineUsed;
void takeInput() {
    static char line[1024];
    uint32_t &used = gLineUsed;
    char in[64];
    const size_t n = wuji_usb_cdc_read(in, sizeof in);
    for (size_t i = 0; i < n; i++) {
        if (in[i] == WUJI_USB_CDC_CUT) {used = 0; continue;}         // half a line of a program or a link that is gone
        if (in[i] != '\n' && in[i] != '\r') {
            if (used < sizeof line - 1) line[used++] = in[i];
            continue;
        }
        line[used] = 0;
        if (used && !strcmp(line, kCommandReset)) {
            if (&wuji_autoreset_note_reboot) wuji_autoreset_note_reboot();
        } else if (gRound && used && !strncmp(line, kAckKey, sizeof kAckKey - 1)) {
            const bool ours = !gAcked && gAck[0] && !strcmp(line + sizeof kAckKey - 1, gAck);
            if (ours) gAcked = true;
            HOST_LOG("answer %s\n", ours ? gAck : kRefused);
        } else if (OSString *text = used ? OSString::withCString(line) : nullptr) {
            IOService::publishResource(kCommandKey, text);
            text->release();
        }
        used = 0;
    }
}

// Step 3.
// The console ring is the bounded store of early output: nothing goes to the port until the host opens it (DTR, which is when a
// program on the Mac holds the tty; what arrives before that is thrown away there), and each new open (a DTR rising edge,
// counted by WujiUsbCdc.c core_trace) starts again from the oldest line the ring keeps (up to 896 KiB back), behind a marker
// line. So `stty -f` followed by `cat` (two opens) gets the whole boot in cat. The writers are never waited for: they only add to
// the ring (serial_console.c), and this thread reads it.
struct Serve {
    const char *ring = nullptr;
    uint64_t pos = 0, seen = 0, skipped = 0;
    uint32_t link = ~0u, hot = 0, passes = 0, quiet = 0, opens = 0;
    char note[96];                  // a marker line for the host, sent whole before any further console byte
    size_t noteBytes = 0, noteSent = 0;
    uint32_t links = 0;
    int pass();                     // one pass, with its pause; -1: the core has failed
};
int Serve::pass() {
        const bool fast = gFlags & WUJI_F_USB_FAST, live = gFlags & WUJI_F_USB_LIVE_ONLY;
        if (!ring && (ring = wuji_log_ring) != nullptr) {
            const uint64_t total = __atomic_load_n(&wuji_log_ring_total, __ATOMIC_ACQUIRE);
            pos = live ? total : replayFrom(ring, total, 0);
            seen = pos;   // the first pass only takes the total; bytes go out from the second
            WUJI_LOG("wuji usb: console ring at %p, %llu bytes so far, sending from %llu\n", ring, total, pos);
        }
        // Writers add to the total before they store their bytes (serial_console.c wuji_log_ring_raw): send only up to the total
        // seen one pass earlier, by when those stores are done. A reader the writers are about to lap skips ahead.
        const uint64_t end = seen;
        const uint64_t total = ring ? __atomic_load_n(&wuji_log_ring_total, __ATOMIC_ACQUIRE) : 0;
        uint32_t dtr = 0;
        const uint32_t opened = wuji_usb_cdc_opens(&dtr);
        if (ring && opened != opens) {
            // The marker's leading newline also ends a part line an earlier open left in the transmit ring.
            pos = live ? (end > pos ? end : pos) : replayFrom(ring, total, end);
            const int n = snprintf(note, sizeof note, kOpenNote, opened, pos, end);
            noteBytes = n > 0 ? ((size_t)n < sizeof note ? (size_t)n : sizeof note - 1) : 0;
            noteSent = 0;
            if (noteBytes > 1) WUJI_LOG("%s", note + 1);
        }
        opens = opened;
        if (ring && dtr && total - pos > kRingBytes - kRingSlack) {   // with the port closed the next open repositions anyway
            const uint64_t to = total - kRingBytes / 2;
            skipped += to - pos;
            wuji_usb_stats[7] = (uint32_t)skipped;
            const int n = snprintf(note, sizeof note, kSkipNote, to - pos);
            noteBytes = n > 0 ? ((size_t)n < sizeof note ? (size_t)n : sizeof note - 1) : 0;
            noteSent = 0;
            pos = to;
        }
        if (noteSent < noteBytes) noteSent += wuji_usb_cdc_write(note + noteSent, noteBytes - noteSent);
        const uint64_t before = pos;
        const int events = wuji_usb_cdc_service(ring, kRingBytes, &pos, noteSent < noteBytes || end < pos ? pos : end);
        seen = total;
        if (events < 0) return -1;
        if (links != wuji_usb_cdc_links()) gAck[0] = 0;         // a number of before a disconnect or a bus reset
        links = wuji_usb_cdc_links();
        takeInput();
        wuji_usb_stats[6] = ++passes;
        if (events > 0 || pos != before) hot = 256;
        if (passes % 100 == 0) {
            linkReport(link);
            quiet = (link & 1u) ? 0 : quiet + 1;
        }
        if (passes == 1000 || passes % 30000 == 0) status(kRunning);
        unsigned ms = 10;
        if (fast || hot) {ms = 1; if (hot) hot--;}
        else if (quiet > 5) ms = 50;    // no configured host for ~5 s of passes: unplugged, or a charger
        wuji_nap(ms == 1 ? 0 : 32, ms, 50);
        return events;
}

// ---- kern.wuji_usbhost ----
// One rule: from before the first thing a round touches until the host has read the round's result and sent it back with the number that
// came with it, BR_GUARD_USB is armed. It sits in the watchdog's feeding (BootReset.c) and needs nothing of this file, so whatever goes
// wrong, or stops this thread for good, ends in a reset. Nothing but that answer disarms it. What cannot be told to be right is left
// alone from then on (held): no way back is tried on a state nobody knows.
// Around it is a second one, BR_GUARD_USER: the host has armed kern.wuji_guard before it asked, or nothing begins, and takes it away after
// it has read the round's end over the port that came back. So the time before this thread takes the request, and the one behind the
// answer, end in a reset as well.
// The longest each step may take, in s; a round's guard is their sum and a minute for the host's answer.
constexpr unsigned kStopMost = 6;       // dwc3_stop: 0.5 s for the control transfer, 2000 sleeps of 1 to 2 ms for the halt
constexpr unsigned kStartMost = 2;      // startPort: 0.2 s off the bus, 0.2 s of reset
constexpr unsigned kHostWait = 60;      // from RUN to a SET_CONFIGURATION
constexpr unsigned kBackWait = 10;      // the same with the port running: the host sees it come back by itself, or never lost it
constexpr unsigned kMarkWait = 10;      // for the host's answer right before the lines go over
constexpr unsigned kLaneHold = 3, kLaneMost = kMarkWait + kLaneHold + 2, kBankMost = 4;
constexpr unsigned kLoadMost = 60;      // nobody bounds a kext's loading
constexpr unsigned kGuardRest = 60;
constexpr unsigned kOuterRest = 30;     // what kern.wuji_guard has to have left beyond the round's own guard
constexpr uint32_t kFirstBank = 4;      // the one the boot loader gives the stream
constexpr int kHeld = -1;               // of the steps below: not known to be right, touch nothing more

// The stream still goes the boot loader's way, to a bank that passes it, all as at first: wuji_usb_cdc_init then plans no write to the
// SMMU. Read under the SMMU's lock.
bool routeKept() {
    qcom_usb_debug_status st;
    bzero(&st, sizeof st);
    wuji_usb_cdc_get_status(&st);
    if (gRoute.smr == 0) gRoute = {st.domain_slot, st.domain_bank, (uint32_t)st.domain_last_address, (uint32_t)st.domain_last_expected};
    if (!st.dma_lease_active && gRoute.bank == kFirstBank && wuji_usb_bank_on(gSmmu.va, &gRoute, nullptr, true) == UsbBankOk) return true;
    const UsbBank &b = wuji_usb_bank();
    HOST_LOG("SMR %u = %#x S2CR %#x bank %u, fsr %#x, last %#x = %#x for %#x: not the boot loader's %#x %#x\n", b.route.slot, b.route.smr, b.route.s2cr,
             b.route.bank, b.oldFsr, b.at, b.seen, b.wanted, gRoute.smr, gRoute.s2cr);
    return false;
}
// Off the bus and everything given back, or held.
bool stopPort() {
    gLineUsed = 0;
    gAck[0] = 0;
    const bool stopped = wuji_usb_cdc_stop() == 1;
    status(kStopped);
    if (stopped) stage(kStageStopped);
    return stopped;
}
// runAt: when the controller was told to run.
bool startPort(Serve &s, uint64_t &runAt) {
    stage(kStageStart);
    IOSleep(200);                       // long enough off the bus for any host to have seen it
    const int up = routeKept() && wuji_usb_cdc_rearm() ? wuji_usb_cdc_init(&gPlatform) : 0;
    runAt = uptimeMs();
    status(up ? kStarted : kRefused);
    s = Serve();
    s.opens = wuji_usb_cdc_opens(nullptr);
    s.links = wuji_usb_cdc_links();
    return up;
}
uint32_t number() {                     // for one question to the host
    static uint32_t numbers;
    return ++numbers << 24 | ((uint32_t)mach_absolute_time() & 0xffffffu);
}
// Asks the host for the result, with a number of its own for each link, until the right answer is in. The host is there while the device is
// configured, by a SET_CONFIGURATION that `configs` does not count yet. False: the core has failed, or no host within `seconds` of `from`,
// or none for kHostWait after it was lost. There is no other limit: a host that has configured the device but has no program on the port is
// no reason to touch the controller, and the guard runs.
bool waitHost(Serve &s, int result, unsigned starts, uint32_t configs, uint64_t from, unsigned seconds) {
    uint64_t said = 0;
    bool there = false;
    gAcked = false;
    gAck[0] = 0;
    stage(kStageHost);
    for (;;) {
        if (s.pass() < 0) {status(kFailed); return false;}
        if (gAcked) return true;
        const uint64_t now = uptimeMs();
        uint32_t configured = 0;
        const bool here = wuji_usb_cdc_configs(&configured) != configs && configured;
        if (here && !there) {
            HOST_LOG("configured, %llu ms\n", now - from);
            stage(kStageAck);
        } else if (there && !here) {
            from = now;
            seconds = kHostWait;
            stage(kStageHost);
        }
        there = here;
        if (!there && now - from >= seconds * 1000ull) {
            HOST_LOG("no SET_CONFIGURATION in %u s\n", seconds);
            return false;
        }
        if (there && (!gAck[0] || now - said >= 5000)) {
            if (!gAck[0]) snprintf(gAck, sizeof gAck, kAckFormat, number(), result);
            said = now;
            HOST_LOG("result %d, port started %u times, answer usbh-ack %s\n", result, starts, gAck);
        }
    }
}
// The way back. up: the port runs, and a SET_CONFIGURATION that `configs` does not count has to be there within kBackWait; or it is stopped
// and has to be started. Two starts at most, each from a clean stop. False: held.
bool comeBack(Serve &s, int result, bool up, uint32_t configs) {
    uint64_t from = uptimeMs();
    unsigned seconds = kBackWait;
    for (unsigned starts = 0;;) {
        if (up && waitHost(s, result, starts, configs, from, seconds)) return true;
        if (up && (starts == 2 || !stopPort())) return false;
        starts++;
        configs = wuji_usb_cdc_configs(nullptr);
        seconds = kHostWait;
        if (!(up = startPort(s, from))) return false;
    }
}

// Asked by WujiUsbBank.cpp under the SMMU lock.
bool coreIdle() {return wuji_usb_cdc_parked();}
// As next(): the log file gets the line before a hang can stop it.
void risky(const char *what) {
    HOST_LOG("next: %s\n", what);
    IOSleep(1200);
}
// With the port stopped: the bank to the identity map for a second and back. EIO: not done or not right, but the bank is as it was.
int bankTurn() {
    risky(kStageBank);
    const UsbBank &b = wuji_usb_bank();
    const UsbBankResult on = wuji_usb_bank_on(gSmmu.va, &gRoute, coreIdle, false);
    HOST_LOG("bank %u (SMR %u = %#x S2CR %#x) ASID %u: on %d; found cba2r %#x cbar %#x tcr2 %#x tcr %#x ttbr0 %#x:%x sctlr %#x fsr %#x; last %#x read "
             "%#x for %#x\n", b.route.bank, b.route.slot, b.route.smr, b.route.s2cr, b.asid, on, b.saved[0], b.saved[1], b.saved[2], b.saved[3],
             b.saved[5], b.saved[4], b.saved[10], b.oldFsr, b.at, b.seen, b.wanted);
    if (on != UsbBankOk) return on == UsbBankClean ? EIO : kHeld;
    stage(kStageBank);
    for (unsigned i = 0; i < 10 && !cancelled(); i++) IOSleep(100);
    const UsbBankResult off = wuji_usb_bank_off(coreIdle);
    HOST_LOG("bank %u: off %d, fault status %#x address %#x:%08x; last %#x read %#x for %#x\n", b.route.bank, off, b.fsr, b.far[1], b.far[0], b.at,
             b.seen, b.wanted);
    return off != UsbBankOk ? kHeld : b.fsr & USB_BANK_FAULT ? EIO : 0;
}

// GPIO 30, TouchProbe.cpp gpio(): function [5:2], output enable [9], shared with another processor [11] and then ours [12]; its level in at bit
// 0 and out at bit 1 of the second word. The boot loader leaves it an input with a pull-down (control 0x1), so the output bit alone moves
// nothing. False: it is not ours to drive. control: as it was found.
constexpr uint32_t kPinDrive = 1u << 9;
bool switchFound(uint32_t &control) {
    if (!gSwitch.va) {
        if (!mapWindow(gSwitch, kSwitchPin, 0x1000)) return false;
        next(kWhatSwitch, kSwitchPin, 1200);
    }
    control = rd(gSwitch, 0);
    const uint32_t io = rd(gSwitch, 4);
    HOST_LOG("GPIO 30 control %#x io %#x\n", control, io);
    return !(control >> 2 & 0xfu) && (!(control & 1u << 11) || (control & 1u << 12)) && !(io & 2u);
}
// The level first, then who drives it; read back 10 ms later.
bool switchTo(uint32_t port, uint32_t control) {
    wr(gSwitch, 4, (rd(gSwitch, 4) & ~2u) | port << 1);
    wr(gSwitch, 0, control);
    IOSleep(10);
    const uint32_t now = rd(gSwitch, 4), as = rd(gSwitch, 0);
    HOST_LOG("GPIO 30 output %u: control %#x io %#x\n", port, as, now);
    return as == control && (now & 2u) == port << 1;
}
// DSTS.USBLNKST at high speed: 0 on, 3 suspended (no frame for 3 ms), 4 disconnected.
bool linkGone(wuji_usb_cdc_link &l) {
    wuji_usb_cdc_get_link(&l);
    const uint32_t state = l.dsts >> 18 & 0xfu;
    return state == 3 || state == 4;
}
// The port switch to the other port and back, the controller running. 0 only if the controller saw its lines go away meanwhile: with the
// pin's own value alone a switch that does nothing would pass. A bus that is only suspended looks the same from here: whether the device
// was gone the host says, by the time since it answered the mark. configs: once they went away the host has to configure the device again.
int laneTurn(Serve &s, uint32_t &configs) {
    uint32_t control;
    const bool ours = switchFound(control);
    wuji_usb_cdc_link l;
    const bool gone = linkGone(l);
    HOST_LOG("host ready %u, link gone %d\n", l.ready, gone);
    if (!ours || !l.ready || gone) return ENODEV;
    gAcked = false;
    snprintf(gAck, sizeof gAck, kMarkFormat, number());
    for (uint64_t from = uptimeMs(), said = 0, now = from; !gAcked; now = uptimeMs()) {
        if (now - from >= kMarkWait * 1000) return EIO;
        if (now - said >= 2000) {said = now; HOST_LOG("lines over next, answer usbh-ack %s\n", gAck);}
        if (s.pass() < 0) return EIO;
    }
    const bool over = switchTo(1, control | kPinDrive);
    bool up = true, away = false;
    stage(kStageLane);
    for (const uint64_t from = uptimeMs(); over && up && uptimeMs() - from < kLaneHold * 1000 && !cancelled();) {
        up = s.pass() >= 0;
        away |= linkGone(l);
    }
    if (away) configs = wuji_usb_cdc_configs(nullptr);
    const bool back = switchTo(0, control) || switchTo(0, control);
    HOST_LOG("route: over %d, lines gone meanwhile %d, back %d\n", over, away, back);
    return !back ? kHeld : over && away && up ? 0 : EIO;
}

int loadTurn() {
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    WujiXhciLoad r;
    stage(kStageLoad);
    risky(kStageLoad);
    const bool ok = wuji_xhci_load(r);
    HOST_LOG("AppleUSBXHCI: load returned %#x; class known before %d, now %d; WujiXhciHost registered %d (%#x)\n", (unsigned)r.kext, r.existed,
             r.exists, r.registered, (unsigned)r.postmod);
    return ok ? 0 : EIO;
#else
    return ENOTSUP;
#endif
}

// The display picks an ASID and turns its bank on without the SMMU's lock, once, a few seconds after the start (WujiDpu.c
// wuji_dpu_scanout_init). shortcut: a display that has given its bank up is not told from one that is not there yet, and the bank stays
// refused; one lock for both picks when that matters.
bool displayComing() {return &wuji_dpu_flags && (wuji_dpu_flags() & WUJI_F_DPU_SCANOUT) && !wuji_dpu_ready();}
// Reads only: whether the round may begin. Held: the controller has no power or no clock, and cannot even carry the refusal.
int mayBegin(const char *what) {
    if (!wuji_usb_cdc_powered()) return kHeld;
    if (what == kLoad) return 0;
    if (!routeKept()) return ENODEV;
    return what == kBank && displayComing() ? EAGAIN : 0;
}
void ended(const char *name, int result) {
    IOLockLock(gHostLock);
    gHost.stage = name;
    gHost.result = result;
    gHost.end = uptimeMs();
    gHost.busy = name == kStageHeld;        // until the reset
    IOLockUnlock(gHostLock);
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// ---- the host role: "host N" for a time, "auto" whenever a device is plugged in ----
// From the OPPO Pad Mini port's Opd2515Usb.cpp enterHostInternal, leaveHostInternal and xhciHaltResetNoLock (387e4f2), USB 2.0 only. Not
// taken: its 5 V boost, its charger and its repeater writes: wuji's PMIC feeds the port by itself, and the boot loader leaves the repeater
// ready. One thread, one way in, and one way back from whatever step was reached. BR_GUARD_USB is armed from before the first step until the
// serial port runs again, renewed while the role is held; no answer of the host is asked for, only that a computer that had configured the
// port does so again, after a time by hand. What is not known to be right is held, as above.
constexpr unsigned kGuardEnter = kLoadMost + 60, kGuardHost = 60;      // s; the latter also for the way back: 25 s for the driver, 29 for the rest
constexpr uint64_t kGuardEvery = 10000, kLookEvery = 50, kPowerEvery = 250;     // ms
constexpr uint64_t kEmptyMost = 15000;  // by itself: that long with nothing on the bus, a display say, and the serial port is worth more
constexpr uint64_t kAskAgain = 60000;   // by itself: ports that are known are read again; and those that stay unknown after kAsksMost
constexpr unsigned kAsksSoon = 3, kAsksMost = 8;        // readings in a row without a result: at once, and 3.25 s (EAGAIN) or 4 s apart
constexpr unsigned kAgainMost = 20;     // s the computer has to configure the port anew, twice at most: with the start in between inside kGuardHost
constexpr uint64_t kAskAfter = 3000;    // of these: most have by then, and no reading (34 s at most) is needed
constexpr uint32_t kGctl = 0xc110, kGuctl1 = 0xc11c, kUsb2Phy = 0xc200, kUsb3Pipe = 0xc2c0;
constexpr uint32_t kGeneral = 0xf8808, kHsPhy = 0xf8810, kSsPhy = 0xf8830;      // QSCRATCH
constexpr uint32_t kSaved[] = {kGctl, kGuctl1, kUsb2Phy, kUsb3Pipe, kHsPhy, kSsPhy};
constexpr uint32_t kPipeUtmi = 1u << 0 | 1u << 3, kPipeOff = 1u << 8;                     // of kGeneral
constexpr uint32_t kSavedCount = sizeof kSaved / sizeof kSaved[0];
enum HostStep : unsigned {kStepNone, kStepStopped, kStepBank, kStepPin, kStepRole, kStepDriver};

struct RoleState {                      // for the text, under gHostLock
    const char *errorAt, *ended;
    int32_t error, typec;               // typec: what kern.wuji_typec=2 said last
    int8_t port;                        // -1: serial
    bool used, watching, doubt, seen;   // used: anybody has asked for the role; watching: typecWatch runs; doubt: see plugs; seen: see onBus
    uint32_t question, nobody;          // the last one configuredAgain has, 0 none; the one that was answered: no computer there
    uint32_t asked, portsc[2];          // asked: how many times "auto" was
    WujiXhciState xhci;
} gRole = {kNothing, kEndNone, 0, 0, -1, false, false, false, false, 0, 0, 0, {0, 0}, {}};
UsbRole gPlugs;                         // these three the USB thread's own
uint32_t gPlugsAsked, gHostRegisters[kSavedCount];
uint32_t gHostPin;

// 1 a device, 0 none, -1 not known now.
int deviceAt(unsigned port) {
    struct wuji_typec t;
    return wuji_typec_state(port, &t) ? -1 : usbRoleDevice(t.connected, t.partner);
}
// The port to be host on, or -1. host: the one that is now, or -1; connected: something is on its bus.
int plugs(uint64_t now, int host, bool connected) {
    int seen[2] = {deviceAt(0), deviceAt(1)};
    // Something on the bus is there, whatever the plug says or does not: a disk may be in use. Empty by the plug: the ports are read again.
    const bool used = host >= 0 && connected, doubt = used && !seen[host];
    if (used) seen[host] = 1;
    IOLockLock(gHostLock);
    const uint32_t asked = gRole.asked;
    gRole.doubt = doubt;
    IOLockUnlock(gHostLock);
    if (asked != gPlugsAsked) {         // a new "auto" tries again what has failed; what is in use goes on
        gPlugsAsked = asked;
        if (host < 0) gPlugs = {};
        else for (UsbRolePort &p : gPlugs.port) p.failed = false;
    }
    for (unsigned i = 0; i < 2; i++) usbRoleSee(gPlugs, i, seen[i], now);
    return usbRoleWants(gPlugs, host);
}

// Somebody has to read the ports, at the start and again after each notice (WujiPmicGlink.h: ENODATA from then on), which takes a second or two.
// The first reading or two after either say EAGAIN: the firmware takes the question itself as the time to tell of the change (tablet, images 100
// and 101), so those are asked again at once. Also when the bus says otherwise. With "auto", for a notice that got lost, once a minute while
// there is no host or that is still so. And for a question of configuredAgain's, which only a reading that began after it answers.
void typecWatch(void *, wait_result_t) {
    unsigned unread = 0, fruitless = 0;
    uint32_t answered = 0;
    uint64_t last = uptimeMs();
    bool doubted = false;
    for (int error = 0;;) {
        wuji_nap(32, 250, 1000);
        IOLockLock(gHostLock);
        gRole.typec = error;
        const uint32_t question = gRole.question;
        const bool doubt = gRole.doubt, first = doubt && !doubted;
        const bool idle = (__atomic_load_n(&gPosted, __ATOMIC_RELAXED) & kPostedAuto) && (gRole.port < 0 || doubt);
        IOLockUnlock(gHostLock);
        doubted = doubt;
        const bool known = deviceAt(0) >= 0 && deviceAt(1) >= 0;
        unread = known ? 0 : unread + (wuji_dark(32) ? 4 : 1);
        if (known) fruitless = 0;
        // Four: a second, a plug's notices come in a row.
        const bool now = first || (question && question != answered) || (fruitless < kAsksMost && unread >= (error == EAGAIN ? 1 : 4));
        if (!now && ((known && !idle) || uptimeMs() - last < kAskAgain)) continue;
        error = wuji_typec_command(2);  // EBUSY at once while an answer is due, maybe for good: asked again every 4 s
        if (error && error != EBUSY && error != ENXIO) fruitless++;     // ENXIO: the channel is not up yet
        unread = 0;
        last = uptimeMs();
        struct wuji_typec t;
        // Empty, or a device: no computer. 1: a computer or a charger. Anything else says nothing: asked again.
        if (!error && !wuji_typec_state(0, &t) && (!t.connected || t.role_known)) {
            answered = question;
            IOLockLock(gHostLock);
            if (t.partner != 1) gRole.nobody = question;
            IOLockUnlock(gHostLock);
        }
        if (error == EAGAIN && fruitless <= kAsksSoon) continue;
        if (error || answered != question || deviceAt(0) < 0 || deviceAt(1) < 0) IOSleep(3000);
    }
}
// typecWatch runs. False: it does not, and "auto" is off.
bool watched() {
    IOLockLock(gHostLock);
    const bool start = !gRole.watching;
    gRole.watching = true;
    IOLockUnlock(gHostLock);
    thread_t thread = nullptr;
    if (!start) return true;
    if (kernel_thread_start(typecWatch, nullptr, &thread) == KERN_SUCCESS) {thread_deallocate(thread); return true;}
    IOLockLock(gHostLock);
    gRole.watching = false;
    __atomic_fetch_and(&gPosted, ~kPostedAuto, __ATOMIC_RELEASE);
    IOLockUnlock(gHostLock);
    return false;
}
// unlessAsked: the default of the start, which leaves alone what somebody has said before; looked at and set under the one lock.
int setAuto(bool on, bool unlessAsked = false) {
    IOLockLock(gHostLock);
    if (unlessAsked && gRole.used) {
        IOLockUnlock(gHostLock);
        return 0;
    }
    const bool possible = gServing || !on;
    if (possible) {
        gRole.used = true;
        if (on) {
            gRole.asked++;
            __atomic_fetch_or(&gPosted, kPostedAuto, __ATOMIC_RELEASE);
        } else {
            __atomic_fetch_and(&gPosted, ~kPostedAuto, __ATOMIC_RELEASE);
            if (gHost.busy && gHost.what == kHost) gHost.cancel = true;
        }
    }
    IOLockUnlock(gHostLock);
    if (!possible) return ENXIO;
    WUJI_LOG("wuji usbh: auto %s\n", on ? kOn : kOff);
    return !on || watched() ? 0 : ENOMEM;
}

void change(uint32_t off, uint32_t clear, uint32_t set) {wr(gDwc, off, (rd(gDwc, off) & ~clear) | set);}
// xHCI, at the start of the window: the operational registers; 0: not to be believed.
uint32_t operational() {
    const uint32_t length = rd(gDwc, 0) & 0xffu;
    return length < 0x20 || (length & 3u) ? 0 : length;
}
bool waitClear(uint32_t off, uint32_t bits, unsigned ms) {
    for (; rd(gDwc, off) & bits; ms--) {
        if (!ms) return false;
        IOSleep(1);
    }
    return true;
}
bool hostIdle() {                       // under the SMMU lock, after hostHalt: halted, and no reset under way
    const uint32_t op = wuji_usb_cdc_powered() ? operational() : 0;
    return op && !(rd(gDwc, op) & 3u) && (rd(gDwc, op + 4) & 1u);
}
// PORTSC of the two root ports, 0x400 and 0x410. Whether something is on the bus (bit 0, CCS), which is kept until the next round begins.
bool onBus(uint32_t op, uint32_t (&portsc)[2]) {
    for (unsigned i = 0; i < 2; i++) portsc[i] = rd(gDwc, op + 0x400 + 0x10 * i);
    const bool here = (portsc[0] | portsc[1]) & 1u;
    IOLockLock(gHostLock);
    gRole.seen |= here;
    IOLockUnlock(gHostLock);
    return here;
}
bool hostHalt() {
    const uint32_t op = wuji_usb_cdc_powered() ? operational() : 0;
    uint32_t portsc[2];
    if (!op) return false;
    (void)onBus(op, portsc);                                // since the last look, while the driver went
    change(op, 1u, 0);                                      // USBCMD.RUN
    for (unsigned i = 0; i < 50 && !(rd(gDwc, op + 4) & 1u); i++) IOSleep(1);      // USBSTS.HCH: 16 ms at most, says xHCI
    if (rd(gDwc, op + 4) & 1u) {
        change(op, 0, 2u);                                  // USBCMD.HCRST
        if (waitClear(op, 2u, 100) && waitClear(op + 4, 1u << 11, 100) && hostIdle()) return true;     // USBSTS.CNR
    }
    HOST_LOG("the controller does not halt: USBCMD %#x USBSTS %#x\n", rd(gDwc, op), rd(gDwc, op + 4));
    return false;
}
// Linux dwc3_qcom_select_utmi_clk, and its way back: the core's PIPE clock from the UTMI side, so that a USB 2.0 host needs nothing of the
// QMP PHY, which belongs to the display.
void pipeClock(uint32_t clear, uint32_t set) {
    change(kGeneral, 0, 1u << 8);
    IODelay(100);
    change(kGeneral, clear, set);
    IODelay(100);
    change(kGeneral, 1u << 8, 0);
}
bool pipeIs(uint32_t bits) {return (rd(gDwc, kGeneral) & (kPipeUtmi | kPipeOff)) == bits;}
// The QMP PHY's USB 3 half off, until the next boot: with the controller a host it shows receiver terminations, and as long as a hub sees some it
// keeps its USB 3 devices waiting for a USB 3 link instead of letting them come up on USB 2 (USB 3.1, 10.3.1.10), and from here none ever comes.
// So before the controller is a host, with Port0 held and the PIPE clock from the UTMI side: this half gives none any more. The writes are Linux'
// qmp_combo_usb_power_off, which does so beside a display that is on, too; the places those of the device tree's qcom,qmp-phy-reg-offset. When
// the PHY may be touched: WujiDpHw.h phyOn, but its power domain is not turned on for this, and the clocks are left as they were.
void usb3Off() {
    static Window phy, ref, qmp;
    static constexpr struct {uint32_t off, clear, set;} step[] = {{0x1e00, 0, 1}, {0x1e44, 3, 0}, {0x1e40, 1, 0}};      // SW_RESET, START_CONTROL, POWER_DOWN_CONTROL: 0 is down
    if ((!phy.va && !mapWindow(phy, 0x00150000, 0x1000)) || (!ref.va && !mapWindow(ref, 0x01fd5000, 0x1000)) || (!qmp.va && !mapWindow(qmp, 0x088e8000, 0x4000))) {
        HOST_LOG("USB 3 half: not known, no window\n");
        return;
    }
    const uint32_t gdscr = rd(phy, 0x18), cfg = rd(phy, 0x1c), resets = rd(phy, 0) | rd(phy, 4) | rd(phy, 8);
    if (pmic::domain(gdscr, cfg) || (gdscr & 3u) || (resets & 1u)) {
        HOST_LOG("USB 3 half: not known, the PHY is off: %#x %#x, resets %#x\n", gdscr, cfg, resets);
        return;
    }
    const struct {const Window &w; uint32_t off, stopped;} clock[] = {{ref, 0x04c, 0}, {gGcc, 0x068, kClkOff}, {gGcc, 0x06c, kClkOff}};       // the reference, AUX, common AUX
    bool was[3], runs = true;
    unsigned n = 0;
    for (; runs && n < 3; n++) {
        const auto &c = clock[n];
        const uint32_t v = rd(c.w, c.off);
        was[n] = v & 1u;
        if (!was[n]) wr(c.w, c.off, v | 1u);
        const auto on = [&c] {const uint32_t is = rd(c.w, c.off); return is != ~0u && (is & 1u) && !(is & c.stopped);};
        for (unsigned us = 0; !(runs = on()) && us < 4000; us += 20) IODelay(20);
    }
    uint32_t is[3] = {~0u, ~0u, ~0u};
    if (runs) {
        const uint32_t down = rd(qmp, step[2].off);         // down already: so the display's reset for four lanes leaves it
        if (down != ~0u && (down & 1u)) for (const auto &s : step) wr(qmp, s.off, (rd(qmp, s.off) & ~s.clear) | s.set);
        for (unsigned i = 0; i < 3; i++) is[i] = rd(qmp, step[i].off);
    }
    while (n--) if (!was[n]) wr(clock[n].w, clock[n].off, rd(clock[n].w, clock[n].off) & ~1u);
    if (!runs) HOST_LOG("USB 3 half: not known, a clock of the PHY does not run\n");
    else HOST_LOG("USB 3 half: %s, %#x %#x %#x\n", is[2] & 1u ? kOn : kOff, is[0], is[1], is[2]);
}
// The middle port against the display (WujiPmicGlink.h), only while the role and the PIPE clock change over: 50 to 150 ms. Never under gHostLock.
struct Port0 {
    bool mine;
    explicit Port0(uint32_t ms) : mine(!wuji_port0_take(ms)) {}
    ~Port0() {give();}
    void give() {if (mine) wuji_port0_give(); mine = false;}
};
// 0, an errno: come back from `reached`, or kHeld.
int enterHost(unsigned port, HostStep &reached) {
    static bool before;
    if (!stopPort()) return kHeld;
    reached = kStepStopped;
    wuji_cpu_idle_hold(1);              // OPPO: an inbound transfer while cores are in retention loses data on these chips
    // Once a boot the log file gets the time to catch up before what could hang, as risky().
    stage(kStageBank);
    if (!before) IOSleep(1200);
    const UsbBank &b = wuji_usb_bank();
    const UsbBankResult on = wuji_usb_bank_on(gSmmu.va, &gRoute, coreIdle, false);
    HOST_LOG("bank %u ASID %u: on %d, fsr %#x; last %#x read %#x for %#x\n", b.route.bank, b.asid, on, b.oldFsr, b.at, b.seen, b.wanted);
    if (on != UsbBankOk) return on == UsbBankClean ? EIO : kHeld;
    reached = kStepBank;
    if (!switchFound(gHostPin)) return ENODEV;
    reached = kStepPin;
    if (!switchTo(port, gHostPin | kPinDrive)) return EIO;
    stage(kStageRole);
    if (!before) IOSleep(1200);
    before = true;
    Port0 mine(3000);
    if (!mine.mine) return EAGAIN;
    if (!wuji_usb_cdc_powered()) return kHeld;              // asked after each sleep, up to the role
    for (unsigned i = 0; i < kSavedCount; i++) gHostRegisters[i] = rd(gDwc, kSaved[i]);
    const uint32_t pipe = rd(gDwc, kGeneral) & (kPipeUtmi | kPipeOff);
    if (pipe & kPipeOff) return ENODEV;                     // the PIPE clock is off already: somebody else changes it
    if (!wuji_usb_cdc_repark()) return kHeld;
    IOSleep(50);
    if (!wuji_usb_cdc_powered()) return kHeld;
    pipeClock(0, kPipeUtmi);
    if (!pipeIs(kPipeUtmi)) {                               // still a device that has stopped, if the old one is back
        HOST_LOG("not taken: GENERAL_CFG %#x\n", rd(gDwc, kGeneral));
        pipeClock(kPipeUtmi, pipe);
        return pipeIs(pipe) ? EIO : kHeld;
    }
    usb3Off();
    reached = kStepRole;
    change(kGctl, 3u << 12, 1u << 12 | 1u);                 // host, no clock gating
    change(kUsb2Phy, 1u << 6 | 1u << 8, 0);                 // no suspend
    change(kUsb3Pipe, 1u << 17 | 1u << 27, 0);
    change(kGuctl1, 0, 1u << 10);                           // resume of a high-speed device
    change(kHsPhy, 1u << 20 | 1u << 28, 0);                 // the device role's VBUS
    change(kSsPhy, 1u << 24, 0);
    if (const uint32_t role = rd(gDwc, kGctl) >> 12 & 3u; role != 1) {HOST_LOG("not taken: role %u\n", role); return kHeld;}
    const uint32_t op = operational();
    if (!op || !waitClear(op + 4, 1u << 11, 100)) return EIO;
    uint32_t portsc[2];
    (void)onBus(op, portsc);
    HOST_LOG("host role: GCTL %#x GENERAL_CFG %#x USBSTS %#x PORTSC %#x %#x; GUCTL %#x GUCTL1 %#x GUCTL3 %#x GFLADJ %#x\n", rd(gDwc, kGctl), rd(gDwc, kGeneral),
             rd(gDwc, op + 4), portsc[0], portsc[1], rd(gDwc, 0xc12c), rd(gDwc, kGuctl1), rd(gDwc, 0xc60c), rd(gDwc, 0xc630));
    mine.give();
    stage(kStageDriver);
    if (const int driver = wuji_xhci_enter()) {HOST_LOG("AppleUSBXHCI not started, step %d\n", driver); return EIO;}
    reached = kStepDriver;
    return 0;
}
// The driver is gone or cut off, then the controller stops, then the translation goes, then the role: in that order. The port is off the bus
// afterwards, as wuji_usb_cdc_stop left it. fault: the SMMU's, for the record. False: held.
bool leaveHost(HostStep reached, uint32_t &fault) {
    if (reached == kStepDriver) wuji_xhci_leave();
    if (reached >= kStepRole && !hostHalt()) return false;
    if (reached >= kStepBank) {
        const UsbBank &b = wuji_usb_bank();
        const UsbBankResult off = wuji_usb_bank_off(reached >= kStepRole ? hostIdle : coreIdle);
        HOST_LOG("bank %u: off %d, fault status %#x address %#x:%08x; last %#x read %#x for %#x\n", b.route.bank, off, b.fsr, b.far[1], b.far[0],
                 b.at, b.seen, b.wanted);
        if (off != UsbBankOk) return false;
        fault = b.fsr & USB_BANK_FAULT;
    }
    if (reached >= kStepRole) {
        const Port0 mine(20000);        // the display needs 1.2 s at most; without it the round's guard ends this
        if (!mine.mine) {HOST_LOG("the display does not let go of the port\n"); return false;}
        // Not the PIPE clock: usb3Off. The device role is high speed only and needs nothing of the PHY's USB 3 half.
        for (unsigned i = kSavedCount; i-- > 0;) wr(gDwc, kSaved[i], gHostRegisters[i]);       // GCTL, the role, last
        if (!wuji_usb_cdc_repark()) {HOST_LOG("the controller does not come back to the device role\n"); return false;}
    }
    if (reached >= kStepPin && !switchTo(0, gHostPin) && !switchTo(0, gHostPin)) return false;
    if (reached >= kStepStopped) wuji_cpu_idle_hold(0);
    return true;
}
// While it lasts. Why it is over; again: the same plug-in may be tried again.
const char *stayHost(int port, uint32_t seconds, bool &again) {
    const uint32_t op = operational();
    const uint64_t from = uptimeMs();
    uint64_t fed = from, powered = 0, counted = 0, there = from;
    uint32_t connected = ~0u;
    again = true;
    for (;;) {
        IOSleep(kLookEvery);
        const uint64_t now = uptimeMs();
        if (now - fed >= kGuardEvery) {
            if (boot_reset_guard(BR_GUARD_USB, kGuardHost) != BR_GUARD_DONE) return kEndGuard;
            fed = now;
        }
        uint32_t portsc[2];
        const uint32_t here = onBus(op, portsc);
        if (here) there = now;
        if (now - powered >= kPowerEvery) {
            powered = now;
            if (here != connected) HOST_LOG("%s: PORTSC %08x %08x\n", here ? kDevice : kEmpty, portsc[0], portsc[1]);
            wuji_xhci_power();
            if (here != connected || now - counted >= 2000) {
                counted = now;
                WujiXhciState x;
                wuji_xhci_state(x);
                IOLockLock(gHostLock);
                gRole.portsc[0] = portsc[0]; gRole.portsc[1] = portsc[1];
                gRole.xhci = x;
                IOLockUnlock(gHostLock);
            }
            connected = here;
        }
        const int wanted = plugs(now, port, here), wants = seconds ? port : wanted;
        if (cancelled()) {again = false; return kEndAsked;}
        if (seconds && now - from >= seconds * 1000ull) return kEndTime;
        if (wants != port) return wants < 0 ? kEndGone : kEndOther;
        if (!seconds && now - there >= kEmptyMost) {
            again = deviceAt((unsigned)port) < 0;           // kern.wuji_typec=2 may say EBUSY for good: unplugged, and nobody can say so
            if (again) usbRoleGone(gPlugs, (unsigned)port);
            return kEndEmpty;
        }
    }
}
// The port runs again since `from`, and `configs` counts no SET_CONFIGURATION since: the computer that had configured it before has to do so
// anew, if need be after one more start from a clean stop. Or it is not in the middle port any more, by a reading of the ports that began
// after the port ran again: what was known before may be a notice behind. False: held.
bool configuredAgain(Serve &s, uint32_t configs, uint64_t from) {
    static uint32_t questions;
    const uint32_t question = ++questions;
    bool asked = false;
    stage(kStageHost);
    for (bool second = false;; second = true) {
        while (uptimeMs() - from < kAgainMost * 1000ull) {
            if (s.pass() < 0) {status(kFailed); return false;}
            uint32_t configured = 0;
            if (wuji_usb_cdc_configs(&configured) != configs && configured) {HOST_LOG("configured, %llu ms\n", uptimeMs() - from); return true;}
            const bool ask = !asked && uptimeMs() - from >= kAskAfter;
            IOLockLock(gHostLock);
            if (ask) gRole.question = question;
            const bool nobody = gRole.nobody == question;
            IOLockUnlock(gHostLock);
            if (nobody) {HOST_LOG("%s\n", kNobody); return true;}
            if (ask) asked = watched();
        }
        HOST_LOG("no SET_CONFIGURATION in %u s\n", kAgainMost);
        if (second || !stopPort()) return false;
        configs = wuji_usb_cdc_configs(nullptr);
        if (!startPort(s, from)) return false;
        stage(kStageHost);
    }
}
// One session, from the guard to the port running again, and configured if it was before. seconds: 0 as long as the port has a device.
// False: held.
bool hostSession(Serve &s, int port, uint32_t seconds) {
    static bool loaded;
    const uint64_t from = uptimeMs();
    HostStep reached = kStepNone;
    uint32_t fault = 0;
    bool again = false;
    const char *why = kEndFailed;
    int result = BR_GUARD_NOBODY;
    if (&boot_reset_watchdog_alive && boot_reset_watchdog_alive(15)) result = displayComing() ? EAGAIN : boot_reset_guard(BR_GUARD_USB, kGuardEnter);
    const bool guarded = !result;
    wuji_usb_cdc_link link;             // a computer that was unplugged has configured the port, too, and one that sleeps looks the same
    const bool computer = guarded && wuji_usb_cdc_powered() && !linkGone(link) && link.configured;
    HOST_LOG("host, %s port, %u s: guard %d, computer %d\n", port ? kTail : kMiddle, seconds, result, computer);
    IOLockLock(gHostLock);
    gRole.used = true;
    gRole.seen = false;
    if (guarded) gRole.port = (int8_t)port;
    IOLockUnlock(gHostLock);
    if (guarded) {
        stage(kStageGuard);
        result = wuji_xhci_ready() ? mayBegin(kHost) : ENOSPC;
        if (!result && !loaded) result = loadTurn();       // with the port still up
        loaded |= !result;
        if (!result) {
            wuji_usb_stats[0] = 4;      // WujiSleep.cpp: any other than 3 is a "no" to the machine's sleep
            result = enterHost((unsigned)port, reached);
        }
    }
    if (guarded && !result) {
        stage(kStageHosting);
        why = stayHost(port, seconds, again);
        HOST_LOG("%s\n", why);
    }
    IOLockLock(gHostLock);
    const char *at = gHost.stage;
    IOLockUnlock(gHostLock);
    bool back = result != kHeld;
    if (reached != kStepNone) {
        uint64_t runAt = 0;
        stage(kStageLeaving);
        back = back && boot_reset_guard(BR_GUARD_USB, kGuardHost) == BR_GUARD_DONE && leaveHost(reached, fault);
        const uint32_t configs = wuji_usb_cdc_configs(nullptr);
        back = back && startPort(s, runAt);
        if (back && computer && seconds) {          // not with "auto": it may sleep or be gone by now, no reason for a reset
            back = boot_reset_guard(BR_GUARD_USB, kGuardHost) == BR_GUARD_DONE && configuredAgain(s, configs, runAt);
            if (!back) at = kStageHost;
        }
        if (back) wuji_usb_stats[0] = 3;
    }
    if (fault && !result) result = EIO;
    if (guarded && back) back = boot_reset_guard(BR_GUARD_USB, 0) == BR_GUARD_DONE;
    if (!again && !seconds) usbRoleFailed(gPlugs, (unsigned)port);
    const char *const name = !back ? kStageHeld : guarded ? kStageDone : kStageRefused;
    if (!back && result <= 0) result = EIO;
    IOLockLock(gHostLock);
    if (result) {gRole.error = result; gRole.errorAt = back || at != kStageHosting ? at : kStageLeaving;}
    gRole.ended = why;
    if (back) gRole.port = -1;
    gRole.portsc[0] = gRole.portsc[1] = 0;
    gRole.xhci = {};
    gRole.question = 0;
    const bool seen = gRole.seen;
    IOLockUnlock(gHostLock);
    ended(name, result);
    HOST_LOG("%s, %s, result %d, seen %d, %llu ms\n", name, why, result, seen, uptimeMs() - from);
    return back;
}
// Between two passes, with "auto".
bool autoTurn(Serve &s) {
    static uint64_t looked;
    const uint64_t now = uptimeMs();
    if (now - looked < kLookEvery) return true;
    looked = now;
    const int port = plugs(now, -1, false);
    // Not yet, and no failure: the display is on its way, or nobody pings the watchdog.
    if (port < 0 || displayComing() || !&boot_reset_watchdog_alive || !boot_reset_watchdog_alive(15)) return true;
    IOLockLock(gHostLock);
    const bool mine = !gHost.busy && !gHeld && !wuji_sleep_holds() && (__atomic_load_n(&gPosted, __ATOMIC_RELAXED) & kPostedAuto);      // "off" may have come meanwhile
    if (mine) {
        gHost = {kHost, kStagePosted, 0, gHost.round + 1, 0, 0, now, 0, true, false, false};
        gRound = gHost.round;
        gId = 0;
    }
    IOLockUnlock(gHostLock);
    return !mine || hostSession(s, port, 0);
}
#endif

// One request, from the guard to the answer. False: held, and the guard is left to run out.
bool hostRound(Serve &s) {
    IOLockLock(gHostLock);
    __atomic_fetch_and(&gPosted, ~kPostedRound, __ATOMIC_RELAXED);
    const char *const what = gHost.what;
    const uint32_t count = gHost.count;
    gRound = gHost.round;
    gId = gHost.id;
    IOLockUnlock(gHostLock);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (what == kHost) return hostSession(s, deviceAt(0) == 1 ? 0 : 1, count);
#endif
    const uint32_t own = what == kStop ? count : what == kLane ? kLaneMost : what == kBank ? kBankMost : kLoadMost;
    const uint32_t guard = own + kBackWait + 2 * (kStopMost + kStartMost + kHostWait) + kGuardRest;
    const uint64_t from = uptimeMs();
    uint32_t outer = 0;
    int result = BR_GUARD_NOBODY;
    if (&boot_reset_watchdog_alive && boot_reset_watchdog_alive(15)) {      // a ping every 10 s
        outer = boot_reset_guard_left(BR_GUARD_USER);
        result = outer < guard + kOuterRest ? EPERM : boot_reset_guard(BR_GUARD_USB, guard);
    }
    if (result) {           // nobody would reset the tablet, or somebody is about to: nothing is touched, and there is nothing to take away
        HOST_LOG("%s %u: result %d, no guard, nothing touched; kern.wuji_guard has %u s of %u\n", what, count, result, outer, guard + kOuterRest);
        ended(result == EPERM ? kStageOuter : kStageRefused, result);
        return true;
    }
    HOST_LOG("%s %u, guard %u s\n", what, count, guard);
    stage(kStageGuard);
    bool up = true;
    uint32_t configs = wuji_usb_cdc_configs(nullptr) - 1;      // the port was never away: what holds now will do
    result = mayBegin(what);
    if (!result && (what == kStop || what == kBank)) {
        up = false;
        if (!stopPort()) result = kHeld;
        else if (what == kBank) result = bankTurn();
        else for (uint32_t i = 0; i < count * 10 && !cancelled(); i++) IOSleep(100);
    } else if (!result) result = what == kLane ? laneTurn(s, configs) : loadTurn();
    // The answer first, then the guard, then the word for it: a line lost behind the answer changes nothing.
    if (result == kHeld || !comeBack(s, result, up, configs) || boot_reset_guard(BR_GUARD_USB, 0) != BR_GUARD_DONE) {
        HOST_LOG("%s, result %d, %llu ms\n", kStageHeld, result, uptimeMs() - from);
        ended(kStageHeld, result > 0 ? result : EIO);
        return false;
    }
    ended(kStageDone, result);
    HOST_LOG("%s, guard off, result %d, %llu ms\n", kStageDone, result, uptimeMs() - from);
    return true;
}

// No more leave to read the controller (wuji_usb_hold), and the one that is out given back: that is a matter of microseconds.
bool readersGone() {
    if (!gHostLock) return true;
    for (unsigned i = 0; i < 500; i++) {
        IOLockLock(gHostLock);
        gServing = false;
        const bool held = gHeld;
        IOLockUnlock(gHostLock);
        if (!held) return true;
        IOSleep(10);
    }
    return false;
}
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// The whole machine's sleep (WujiSleep.cpp) asks for this when the controller did not come through it: off the bus and on again, once, with
// the steps of "stop N". Its own reset may be gone before this is over, or although it failed (partBack's caller spares the port with the key):
// where a port that fails means a reset, after a round, the USB guard is armed as well.
enum : uint32_t {RestartNone, RestartGood, RestartBad, RestRefused, RestartAsked, RestAsked, RestartBusy, RestBusy};
constexpr uint32_t kOffMs = 800;
uint32_t gRestart;                  // atomic
__attribute__((minsize, noinline)) bool moved(uint32_t from, uint32_t to) {return __atomic_compare_exchange_n(&gRestart, &from, to, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);}
bool gOff;                          // the USB thread's: since restTurn, no register of the controller answers, and the port is ours
constexpr unsigned kRestartWait = 30;   // s: how long a failed port waits to be asked
struct SameStage {                      // what is shown stays the last round's
    const char *was;
    SameStage() {IOLockLock(gHostLock); was = gHost.stage; IOLockUnlock(gHostLock);}
    ~SameStage() {IOLockLock(gHostLock); gHost.stage = was; IOLockUnlock(gHostLock);}
};
// Not true: a reset is on its way. Before the first round nothing is armed: disarming what is not armed only asks for that.
bool guarded(uint32_t s) {return !&boot_reset_guard || boot_reset_guard(BR_GUARD_USB, s) == BR_GUARD_DONE;}
// The deep sleep, depth 4 (WujiDeepUsb.c): off the bus, and the controller without power or clocks until restartTurn. First what can fail while the
// port still runs: then it goes on as it was.
__attribute__((minsize, noinline)) void restTurn() {
    const SameStage same;
    uint32_t said = RestRefused, from = RestAsked;
    const bool ours = !wuji_port0_take(1000);
    if (ours && guarded(kGuardRest)) {
        if (__atomic_load_n(&gRestart, __ATOMIC_ACQUIRE) == RestAsked && gCold.unmarked(0) && gCold.ready() && wuji_sleep_holds() && moved(RestAsked, RestBusy)) from = RestBusy;
        if (from == RestBusy) {
            if (gCold.votePhy()) {
                gOff = true;
                wuji_usb_stats[0] = 5;
                said = stopPort() && gCold.rest() ? RestartGood : RestartBad;
            } else if (gCold.voted) said = RestartBad;
        }
        if (!guarded(0) && from == RestBusy) said = RestartBad;
    }
    if (ours && !gOff) wuji_port0_give();
    WUJI_LOG("wuji usb: switched off for the sleep: %d\n", said == RestartGood);
    (void)moved(from, said);
}
// failed: the core is gone; waits for the question while a round of the sleep is on. True: the port runs again.
__attribute__((minsize)) bool restartTurn(Serve &s, bool failed) {
    bool mine = false;
    for (unsigned ms = 0;; ms += 20) {
        const uint32_t asked = __atomic_load_n(&gRestart, __ATOMIC_ACQUIRE);
        if (asked == RestartAsked && (mine = moved(RestartAsked, RestartBusy))) break;
        if (asked == RestAsked) {
            if (failed || gOff || !wuji_sleep_holds()) (void)moved(RestAsked, RestRefused);
            else restTurn();
        }
        if (gOff && !wuji_sleep_holds()) break;                 // the round is over, and nobody has asked
        if (!gOff && (!failed || !wuji_sleep_holds() || ms >= kRestartWait * 1000)) return !failed;
        IOSleep(20);
    }
    const SameStage same;
    uint64_t at = 0;
    bool up = true;
    if (gOff) up = (gPlatform.cold = gCold.start(0)) && wuji_usb_cdc_repark();      // start: under a guard of its own
    up = up && guarded(gRound ? kGuardRest : 0) && (gOff || stopPort()) && startPort(s, at) && guarded(0);
    if (gOff) wuji_port0_give();
    gOff = false;
    if (up) wuji_usb_stats[0] = 3;
    WUJI_LOG("wuji usb: started again after the sleep: %d\n", up);
    if (mine) (void)moved(RestartBusy, up ? RestartGood : RestartBad);
    return up;
}
#else
bool restartTurn(Serve &, bool failed) {return !failed;}
#endif

// Never returns while the core runs.
void serve() {
    Serve s;
    if (gHostLock) {
        IOLockLock(gHostLock);
        gServing = true;
        IOLockUnlock(gHostLock);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        (void)watched();
        if (kAutoAtStart) (void)setAuto(true, true);
#endif
    }
    startPortGive();                    // from here on wuji_usb_pipe_utmi finds the controller served
    for (;;) {
        if (s.pass() < 0) {
            // The host may have been told that the last round was good: a tablet that then has no port comes back by itself. Before anything
            // that can hang.
            const bool sleeps = wuji_sleep_holds() && &boot_reset_guard && boot_reset_guard_left(BR_GUARD_SLEEP);
            int armed = gRound && !sleeps && &boot_reset_guard ? boot_reset_guard(BR_GUARD_USB, kGuardRest) : 0;
            fail(10);
            // A round of the machine's sleep whose own reset is armed may start the port again; without it that reset comes in any case.
            if (sleeps && restartTurn(s, true)) continue;
            if (sleeps && gRound) armed = boot_reset_guard(BR_GUARD_USB, kGuardRest);
            if (gRound) HOST_LOG("the port failed afterwards: reset in %u s, %d\n", kGuardRest, armed);
            status(kFailed);
            if (!readersGone()) {
                const int stuck = &boot_reset_guard ? boot_reset_guard(BR_GUARD_USB, kGuardRest) : BR_GUARD_NOBODY;
                WUJI_LOG("wuji usb: somebody still reads the controller: not stopped, reset in %u s, %d\n", kGuardRest, stuck);
                break;
            }
            WUJI_LOG("wuji usb: stop %d\n", wuji_usb_cdc_stop());
            status(kStopped);
            break;
        }
        const uint32_t posted = __atomic_load_n(&gPosted, __ATOMIC_ACQUIRE);
        if ((posted & kPostedRound) && !hostRound(s)) break;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        if ((__atomic_load_n(&gPosted, __ATOMIC_ACQUIRE) & kPostedAuto) && !autoTurn(s)) break;      // as it is behind the round
#endif
        if (!restartTurn(s, false)) break;
    }
    if (!gHostLock) return;
    IOLockLock(gHostLock);
    gServing = false;
    if (__atomic_exchange_n(&gPosted, 0, __ATOMIC_RELAXED) & kPostedRound) {gHost.busy = false; gHost.result = ENXIO; gHost.stage = kStageRefused; gHost.end = uptimeMs();}
    IOLockUnlock(gHostLock);
}

void run() {
    wuji_usb_stats[0] = 1;
    int r = survey();
    if (r) {fail(-r); return;}
    if (gFlags & WUJI_F_USB_AUDIT) {
        WUJI_LOG("wuji usb: survey only (wuji-f %#x)\n", gFlags);
        return;
    }
    wuji_usb_stats[0] = 2;
    wuji_usb_cdc_platform &p = gPlatform;
    if (!arena(p)) {fail(5); return;}
    p.gcc_va = (uintptr_t)gGcc.va; p.usb_va = (uintptr_t)gDwc.va; p.smmu_va = (uintptr_t)gSmmu.va;
    p.sleep_ms = IOSleep;
    next(kWhatTakeover, kDwc + 0xc704, 1200);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    // Interrupts are still enabled. Require the exclusive, untranslated route that makes QcomUsbBypassPlan a no-op.
    if (p.cold && (wuji_usb_bank_on(gSmmu.va, nullptr, nullptr, true) != UsbBankOk || wuji_usb_bank().route.bank != kFirstBank)) {
        WUJI_LOG("wuji usb: cold handoff refused: SMMU bank 4 not ready\n");
        fail(4); return;
    }
#endif
    const int up = wuji_usb_cdc_init(&p);
    status(up ? kStarted : kRefused);
    if (!up) {fail(6); return;}
    wuji_usb_stats[0] = 3;
    WUJI_LOG("wuji usb: USB serial console up: VID 0x1209 PID 0x316d; on the Mac: cat /dev/cu.usbmodem*\n");
    serve();
}
void worker(void *, wait_result_t) {
    run();
    startPortGive();
    thread_terminate(current_thread());
}
}  // namespace

extern "C" void wuji_usb_start(void) {
    static bool started;
    uint32_t flags = 0;
    static const char arg[] __attribute__((section("__DATA_CONST,__const"))) = "wuji-f";
    if (started || !PE_parse_boot_argn(arg, &flags, sizeof flags) || !(flags & WUJI_F_USB)) return;
    started = true;
    gFlags = flags;
    WUJI_LOG("wuji usb: start (wuji-f %#x)\n", flags);
    __atomic_store_n(&gHostLock, IOLockAlloc(), __ATOMIC_RELEASE);     // kern.wuji_usbhost is there already
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    static const char cold[] __attribute__((section("__DATA_CONST,__const"))) = "wuji-usb-cold";
    (void)PE_parse_boot_argn(cold, &gColdArg, sizeof gColdArg);
    gStartPort = !wuji_port0_take(0);   // here, as the display starts after this and could be at the PHY before survey() knows how the controller is
#endif
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) {thread_deallocate(thread); return;}
    WUJI_LOG("wuji usb: no thread\n");
    startPortGive();
}

// kern.wuji_usbhost (BootDiagExport.c). Any thread; only leaves the request for the USB thread.
extern "C" int wuji_usbhost_command(const char *text) {
    if (!__atomic_load_n(&gHostLock, __ATOMIC_ACQUIRE)) return ENXIO;
    const char *what = nullptr;
    uint32_t count = 0, id = 0;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (!strcmp(text, kAuto)) return setAuto(true);
    if (!strcmp(text, kOff)) return setAuto(false);
    const char *const words[] = {kStop, kBank, kLane, kLoad, kHost};
#else
    const char *const words[] = {kStop, kBank, kLane, kLoad};
#endif
    for (const char *word : words) {
        const size_t n = strlen(word);
        if (strncmp(text, word, n)) continue;
        what = word;
        text += n;
        break;
    }
    uint32_t least = 1, most = 0;
    bool named = what != nullptr;
    if (what == kStop) most = 30;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (what == kHost) {least = 5; most = 600; named = false;}
#endif
    if (most) {
        if (*text++ != ' ') return EINVAL;
        for (; *text >= '0' && *text <= '9' && count <= most; text++) count = count * 10 + (uint32_t)(*text - '0');
        if (count < least || count > most) return EINVAL;
    }
    if (named) {                         // " #" and exactly eight digits, as the log prints them
        if (*text++ != ' ' || *text++ != '#') return EINVAL;
        for (unsigned i = 0; i < 8; i++, text++) {
            if (*text >= '0' && *text <= '9') id = id << 4 | (uint32_t)(*text - '0');
            else if (*text >= 'a' && *text <= 'f') id = id << 4 | (uint32_t)(*text - 'a' + 10);
            else return EINVAL;
        }
    }
    if (what ? *text != 0 : strcmp(text, kCancel) != 0) return EINVAL;
    int result = 0;
    IOLockLock(gHostLock);
    if (!what) gHost.cancel = gHost.busy;
    else if (gHost.busy || gHeld || wuji_sleep_holds()) result = EBUSY;
    else if (!gServing) result = ENXIO;
    else if (named && gHost.named && gHost.id == id) result = EEXIST;    // asked twice: the first one was done
    else {
        gHost = {what, kStagePosted, id, gHost.round + 1, count, 0, uptimeMs(), 0, true, false, named};
        __atomic_fetch_or(&gPosted, kPostedRound, __ATOMIC_RELEASE);
    }
    IOLockUnlock(gHostLock);
    return result;
}
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// WujiPmicGlink.h, for its census: the registers through the windows survey() has mapped and read through already.
extern "C" bool wuji_usb_hold(bool hold) {
    if (!gHostLock) return false;
    IOLockLock(gHostLock);
    gHeld = hold && gServing && !gHost.busy && !wuji_sleep_holds();
    const bool held = gHeld;
    IOLockUnlock(gHostLock);
    return held;
}
// WujiSleep.cpp: the serial port runs, and nobody else has the controller.
extern "C" bool wuji_usb_idle(void) {
    if (!gHostLock) return false;
    IOLockLock(gHostLock);
    const bool idle = gServing && !gHost.busy && !gHeld;
    IOLockUnlock(gHostLock);
    return idle;
}
// Both ports are known, so nothing was plugged or pulled since they were read (WujiPmicGlink.h; the sleep holds the next reading up), and so is what is in
// them: nothing, a charger or a computer. With "auto" or without.
extern "C" bool wuji_usb_settled(void) {
    for (unsigned i = 0; i < 2; i++) {
        struct wuji_typec t;
        if (wuji_typec_state(i, &t) || (t.connected && (!t.role_known || usbRoleDevice(true, t.partner)))) return false;
    }
    return true;
}
__attribute__((minsize)) static int turn(uint32_t what, uint32_t busy, uint32_t limit) {
    if (!wuji_usb_idle()) return EBUSY;     // and stays so: the sleep holds
    const uint32_t off = what == RestAsked ? kOffMs : 0, looks = off ? gCold.looksMs() : 0;
    uint32_t ms = 0, said;
    for (;; ms += 20) {
        if ((said = __atomic_load_n(&gRestart, __ATOMIC_ACQUIRE)) < RestartAsked) {
            if (ms + off + looks >= limit) return ETIMEDOUT;
            if (moved(said, what)) break;
        }
        if (ms >= limit) return EIO;
        IOSleep(20);
    }
    for (; (said = __atomic_load_n(&gRestart, __ATOMIC_ACQUIRE)) == what || said == busy; ms += 20) {
        if (said == what && ms + off >= limit && moved(what, RestartNone)) return ETIMEDOUT;
        if (ms >= limit) return EIO;
        IOSleep(20);
    }
    return said == RestartGood ? 0 : said == RestRefused ? ENOTSUP : EIO;
}
extern "C" int wuji_usb_restart(uint32_t limit) {return turn(RestartAsked, RestartBusy, limit);}
extern "C" int wuji_usb_rest(uint32_t limit) {return !gHostLock ? ENXIO : wuji_usb_stats[0] != 3 ? EBUSY : turn(RestAsked, RestBusy, limit);}
// The lock keeps the port served, the caller's port the role as it is, for some 200 us. In the host role the clock is the UTMI side's already.
// Asked of the hardware and not of gHost.busy: a round is busy as a device too, for up to 40 s. survey()'s conditions, against a port that has
// just lost its power and still counts as served.
extern "C" void wuji_usb_pipe_utmi(void) {
    if (!__atomic_load_n(&gHostLock, __ATOMIC_ACQUIRE)) return;
    IOLockLock(gHostLock);
    const bool now = gServing && !((rd(gGcc, 0x018) | rd(gGcc, 0x090)) & kClkOff) && rd(gGcc, 0x004) >> 31 && (rd(gGcc, 0x008) & 1u << 16) &&
                     !(rd(gGcc, 0x000) & 1u) && (rd(gDwc, kGeneral) & kPipeUtmi) != kPipeUtmi;
    if (now) pipeClock(0, kPipeUtmi);
    IOLockUnlock(gHostLock);
    if (now) WUJI_LOG("wuji usb: the PIPE clock comes from the UTMI side from now on: the display takes the QMP PHY\n");
}
extern "C" int wuji_usb_phy_supply(void) {return gCold.phySupply(0) ? 0 : EIO;}
extern "C" uint32_t wuji_usb_read(uint32_t at) {return at < kDwc ? rd(gGcc, (uint32_t)(at - kGcc)) : rd(gDwc, (uint32_t)(at - kDwc));}
#endif
extern "C" void wuji_usbhost_text(char *out, size_t size) {
    if (!__atomic_load_n(&gHostLock, __ATOMIC_ACQUIRE)) {strlcpy(out, kOff, size); return;}
    IOLockLock(gHostLock);
    const HostState h = gHost;
    IOLockUnlock(gHostLock);
    // What both guards rest on: 0, 0, 0 before the first round, and always pings that were taken, the last one a moment ago.
    const volatile int32_t *const w = boot_reset_wdt_stats;
    if (!h.round) snprintf(out, size, kNever, w ? w[0] : -1, w ? w[1] : -1, w ? w[2] : -1);
    else snprintf(out, size, kState, h.id, h.round, h.what, h.count, h.stage, h.result, (uint32_t)((h.end ? h.end : uptimeMs()) - h.begin),
                  h.cancel ? kCancelled : kNothing);
    size_t n = strlen(out);
    snprintf(out + n, size - n, kPings, w ? w[3] : 0, w ? w[4] : 0, &boot_reset_watchdog_ago ? (int)boot_reset_watchdog_ago() : -1);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    IOLockLock(gHostLock);
    const RoleState r = gRole;
    const bool on = __atomic_load_n(&gPosted, __ATOMIC_RELAXED) & kPostedAuto;
    IOLockUnlock(gHostLock);
    if (!r.used) return;
    const auto port = [](int seen) {return seen < 0 ? kUnknown : seen ? kDevice : kEmpty;};
    n = strlen(out);
    snprintf(out + n, size - n, kRole, r.port < 0 ? kSerial : kHost, r.port < 0 ? kOff : r.port ? kTail : kMiddle, on ? kOn : kOff,
             port(deviceAt(0)), port(deviceAt(1)), r.typec, r.portsc[0], r.portsc[1], r.xhci.devices, r.xhci.hid, r.xhci.disks, r.seen, r.error,
             r.errorAt, r.ended, wuji_xhci_left(), wuji_xhci_ready() ? kNothing : kRestart);
#endif
}
