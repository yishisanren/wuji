// SPDX-License-Identifier: BSD-2-Clause-Patent
// Display standby for wuji (Lenovo TB324ZC, SM8850, Tianma RM693A0 AMOLED in DSI command mode): the board side of GopFramebuffer's
// display power hooks (GopFramebuffer main f39d82b, PR #15: sheng_display_standby_notify / sheng_display_standby_wait_awake, with
// native_legacy_panel_off), modeled on UniXNU-sheng PR #183 (48e6ba4) package/ShengDisplayStandby.{h,cpp}: the same hook names, the
// same pure FSM (sheng_disp_standby_plan), the 500 ms debounce of a screen-off, three failed transitions -> FAULTED, the bounded wait for
// the panel in the present path, the sleep quiesce / wake hooks and the diag rows.
//   disp-standby=0: off: nothing allocated, no thread, every hook returns at once (the default without wuji-f bit 0x20; with it, 2).
//   disp-standby=1: audit: the hooks are counted and logged, DSI0 is read (only the registers the backlight already uses), nothing is sent.
//   disp-standby=2: Stage 1C for this panel: display off and sleep-in on a screen-off, sleep-out and display on before the next frame.
//   disp-standby=3: sheng's Stage 1D (DISP_CC branch clock gating) is not ported: SM8850's MDSS must not be touched (UniXNU device record
//                   pudding.toml: unclocked MDSS top-level reads reset the chip; wuji apfs-108 froze on a display bank read). Taken as 2.
// GopFramebuffer calls notify(true) at the display's logical power state 0 (offline-legacy-pm=1) and at every blank frame of the
// compositor (all layers disabled over black), notify(false) at power state 1 and at the first frame with a surface after a blank, and
// wait_awake before it presents a frame. Which of these fires on iPadOS 27 is counted ("off" / "blank" in the [disp trig] row).
// Differences from sheng, all from the hardware:
//   - one link (DSI0) in command mode, refreshed by the boot loader's DPU autorefresh: no INTF timing engine or DSI engine is paused or
//     reset, and no MDSS, MDP or DISP_CC register is read or written;
//   - the commands go through DSI0's TPG command FIFO with the backlight's register sequence (WujiBacklight.cpp wuji_backlight_fifo_send,
//     from UniXNU-pudding pudding_power_services.cpp pudding_dsi_send_bl) under the backlight's FIFO lock: no command DMA page;
//   - the panel's own sequences, from wuji's Android devicetree (qcom,mdss_dsi_wuji_rm693a0_tianma_dvt2_cmd, timing@0):
//       qcom,mdss-dsi-off-command (dsi_hs_mode) = 39 fe 00 | 05 28, wait 0x50 ms | 05 10, wait 0x32 ms
//       qcom,mdss-dsi-on-command  (dsi_lp_mode) ends 39 fe 00 | 39 fa 01 | 39 c2 08 | 39 35 00 | 39 51 0e 65 | 05 11, wait 0x8c ms |
//                                                    05 29, wait 0x1e ms
//     The off adds 51 00 00 (brightness 0) before display off, so the panel is dark before it stops emitting; the wake sends the tail
//     that matters after a sleep-in (page 0, tearing effect on, brightness, sleep out, display on), first in LP as the devicetree, then
//     twice in HS (the backlight's proven mode): sleep-in keeps the driver IC's registers, the full on-command is for a panel out of
//     reset. The backlight's panel gate is closed before the first command and opened after display on: a brightness asked for while
//     the panel sleeps is kept and written by the wake (the wake writes the kept level, else the last one, never 0);
//   - no DPU vblank interrupt (dpu-vblank), no panel bias rails (ShengPanelPower.cpp), no touch post-wake hook.
// This replaces WujiPower.cpp and xnu patch 0061 (an IOLog sniffer for IOMobileGraphicsFamily's request_power_change, which the family
// drops for a framebuffer without its platform flag) and WujiPower's power-key early wake: the key reaches backboardd through ButtonProbe's
// HID report, and backboardd's next frame wakes the panel through notify(false) / wait_awake.
// The state is allocated (IOMallocZero) only with disp-standby >= 1; the kernel's __DATA holds one pointer.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <mach/mach_time.h>
#include <sys/errno.h>
#include <pexpert/pexpert.h>
#include <libkern/libkern.h>
#include "WujiLog.h"
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#include "WujiPmicGlink.h"
#include "WujiDp.h"
#include "WujiMdpClock.h"
#endif

extern "C" {
// WujiBacklight.cpp (same archive, direct calls): the DSI0 command FIFO, its panel gate, the wake level and DSI0 reads.
int wuji_backlight_fifo_send(const uint32_t *words, unsigned count, uint32_t bytes, bool lowPower);
bool wuji_backlight_panel_sleep(void);
uint32_t wuji_backlight_panel_wake(void);
uint32_t wuji_backlight_wake_level(void);
uint32_t wuji_backlight_dsi0_read(uint32_t reg);
extern volatile int32_t native_backlight_stats[16];
bool wuji_dpu_refresh(bool on);   // WujiDpu.c
bool wuji_dpu_still(void);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
bool wuji_backlight_panel_open(uint32_t shown);
void wuji_backlight_panel_give_up(void);
extern volatile uint32_t wuji_dpu_survey;   // WujiDpuPresent.cpp
bool wuji_dpu_survey_end(void);
uint32_t wuji_dpu_transfers(void);
bool wuji_dpu_rate_ready(void);
bool wuji_dpu_rate_go(void);
bool wuji_dpu_rate_set(uint32_t count);
bool wuji_dpu_rate_is(uint32_t count);
uint32_t wuji_dpu_tear_effects(void);
#endif
bool native_legacy_freeze(void);   // LegacyDisplayProbe.cpp
void native_legacy_thaw(void);
void native_legacy_redraw(void);
void native_legacy_push(void);
void wuji_cam_stream_dark(bool dark);   // WujiCameraStream.c
void sheng_wifi_wake(void);       // WujiWifiProbe.cpp: its thread looks at wuji_wifi_save now
// kern.wuji_idle: what stops when nothing needs it. 1: the DPU's transfers while the panel sleeps, 2: the Wi-Fi receiver between beacons
// (power save) while it sleeps, 4: the DPU's transfers while the picture stays the same, 8: the Wi-Fi chip's PCIe link (ASPM L1)
// while the panel sleeps.
int32_t wuji_idle = 6;
volatile uint32_t wuji_wifi_save;
void wuji_display_frame(void);
// GopFramebuffer NativeLegacyDisplay.cpp: [8] counts the compositor's blank frames (the blank transfer calls notify(true) right after).
extern volatile uint32_t native_legacy_swapstat[16] __attribute__((weak_import));
}

// ---- Display standby FSM: UniXNU-sheng PR #183 ShengDisplayStandby.h, unchanged ----
enum sheng_disp_standby_mode {
    SHENG_DISP_MODE_OFF     = 0u,
    SHENG_DISP_MODE_AUDIT   = 1u, // Read-only register audit (zero writes)
    SHENG_DISP_MODE_SOFT    = 2u, // Stage 1C: DCS 0x28/0x10 (wuji: the RM693A0 off-command)
    SHENG_DISP_MODE_CLKGATE = 3u, // Stage 1D: not ported on SM8850 (never chosen here)
    SHENG_DISP_MODE_MAX     = 3u,
};
enum sheng_disp_standby_state {
    SHENG_DISP_STATE_AWAKE    = 0u,
    SHENG_DISP_STATE_SLEEPING = 1u,
    SHENG_DISP_STATE_ASLEEP   = 2u,
    SHENG_DISP_STATE_WAKING   = 3u,
    SHENG_DISP_STATE_FAULTED  = 4u,
};
enum sheng_disp_standby_action {
    SHENG_DISP_ACTION_NONE           = 0u,
    SHENG_DISP_ACTION_ENTER_SOFT     = 1u,
    SHENG_DISP_ACTION_ENTER_CLKGATE  = 2u,
    SHENG_DISP_ACTION_EXIT_SOFT      = 3u,
    SHENG_DISP_ACTION_EXIT_CLKGATE   = 4u,
    SHENG_DISP_ACTION_ABORT_TO_AWAKE = 5u,
};
#define SHENG_DISP_STANDBY_MAX_TIMEOUTS 3u
#define SHENG_DISP_STANDBY_DEBOUNCE_MS  500u
struct sheng_disp_standby_decision {
    uint32_t action;
    uint32_t next_state;
};
static inline struct sheng_disp_standby_decision sheng_disp_standby_plan(
    uint32_t mode,
    uint32_t state,
    int want_off,
    int in_system_sleep,
    uint32_t consec_timeouts)
{
    struct sheng_disp_standby_decision d = {SHENG_DISP_ACTION_NONE, state};
    if (state == SHENG_DISP_STATE_FAULTED) {
        return d;
    }
    if (consec_timeouts >= SHENG_DISP_STANDBY_MAX_TIMEOUTS) {
        d.next_state = SHENG_DISP_STATE_FAULTED;
        if (state != SHENG_DISP_STATE_AWAKE) {
            d.action = SHENG_DISP_ACTION_ABORT_TO_AWAKE;
        }
        return d;
    }
    if (mode < SHENG_DISP_MODE_SOFT) {
        // Runtime downgrade from mode 2/3 -> 0/1 while asleep must cleanly wake the display.
        if (state == SHENG_DISP_STATE_ASLEEP || state == SHENG_DISP_STATE_SLEEPING) {
            d.action = SHENG_DISP_ACTION_EXIT_CLKGATE;
            d.next_state = SHENG_DISP_STATE_WAKING;
        }
        return d;
    }
    const int target_sleep = (want_off || in_system_sleep) ? 1 : 0;
    if (target_sleep) {
        if (state == SHENG_DISP_STATE_AWAKE) {
            d.action = (mode >= SHENG_DISP_MODE_CLKGATE) ? SHENG_DISP_ACTION_ENTER_CLKGATE
                                                         : SHENG_DISP_ACTION_ENTER_SOFT;
            d.next_state = SHENG_DISP_STATE_SLEEPING;
        }
    } else {
        if (state == SHENG_DISP_STATE_ASLEEP || state == SHENG_DISP_STATE_SLEEPING) {
            d.action = (mode >= SHENG_DISP_MODE_CLKGATE) ? SHENG_DISP_ACTION_EXIT_CLKGATE
                                                         : SHENG_DISP_ACTION_EXIT_SOFT;
            d.next_state = SHENG_DISP_STATE_WAKING;
        }
    }
    return d;
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// For the CPU governor (xnu's bsd/dev/wuji_cpu.c, macos-0112), which takes no lock: one more each time the panel is to go dark or light, so odd while it is
// dark, whoever asked for that, and another number after a darkness that began and ended between two looks.
extern "C" {volatile uint32_t wuji_display_turns;}
#endif
namespace {
// Every string kept out of the kernel's full __TEXT (WujiLog.h): DC("text") is a constant in __DATA_CONST.
#define DC(literal) ([]() -> const char * { \
    static const char wuji_standby_text[] __attribute__((section("__DATA_CONST,__const"))) = literal; \
    return wuji_standby_text; \
}())

constexpr uint32_t kModeMax = SHENG_DISP_MODE_SOFT;   // modes 0..2 on wuji
#if !defined(XNU_TARGET_OS_OSX) || !XNU_TARGET_OS_OSX
constexpr uint32_t kMaxLevel = 0xfff;
#endif
// The worker re-plans at least this often while idle (every wait is bounded); the present path waits for a wake this long at most
// (sheng: 1500 ms); a system sleep waits for the standby this long at most (sheng: 500 ms).
constexpr unsigned kIdleMs = 2000, kWaitAwakeMs = 1500, kQuiesceMs = 500;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// The external display stops within half a second; what it may be in the middle of (a log line on its way to the disk, macOS taking the display) takes longer.
constexpr unsigned kExternalMs = 4000;
#endif
enum {kDiagRows = 3};

// Snapshot for the diag rows (wuji's subset of sheng_disp_standby_audit: DSI0 only, no DISP_CC/MDP/DSI1, no vblank).
struct Audit {
    uint32_t requested_mode, active_mode;
    int32_t stage;          // 0 off, 1 set up, 2 sampled, 3 worker running, <0 setup error
    uint32_t mmio_ready;    // 1: the backlight published and DSI0 is in command mode (CTRL & 5 == 5)
    uint32_t samples;
    uint32_t dsi_ctrl, dsi_dma_ctrl, dsi_intr, dsi_390;
    // GopFramebuffer's hooks: screen-offs (of them after a blank frame), screen-ons, waits in the present path that blocked, timed out.
    uint32_t notify_off, notify_blank, notify_on, wait_slow, wait_timeouts;
    uint32_t fsm_state, sleeps, wakes, dcs_tx_ok, dcs_tx_fail, wake_retries, consec_timeouts;
    int32_t last_err;
    uint32_t last_sleep_ms, last_wake_ms;
};

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
struct RateRow {uint32_t hz, bit, count; uint8_t timing;};   // bit: of wuji-rates
struct Rate {
    uint32_t allowed;       // wuji-rates
    uint32_t want, id;      // the last request, and its number; 0: only keep has changed
    uint32_t keep;          // the rate of macOS's own display mode (native_legacy_panel_run): it stays
    uint32_t doing, hz;     // the one being served
    uint32_t set, good;     // sent last, and its number of transfers measured; 0: not known
    uint32_t panel, tes;    // the rate that the tear effects show as well, 0: nothing shows it; 1 their number was right at 120 Hz, 2 at another rate too
    uint32_t step, why;
    bool sent, cycled;      // for it: the panel has been sent something; it has been off and on
    bool dead;              // 120 Hz did not come back: no other rate until the next boot
    uint32_t lost;          // how often 120 Hz was not there after it had been sent, since the boot
    uint32_t lights;        // how often the panel had been lit when 120 Hz was tried last
    uint64_t until, t0;     // the end of the trial, or of the wait for the panel's off and on; the start of a measurement, 0: none runs
    uint32_t f0, te0, at, frames, te, ms;
};
#endif

struct StandbyState {
    IOLock *lock;
    // Worker coordination (protected by lock; thread_wakeup on &workEvent / &awakeEvent).
    uint32_t mode;          // runtime active mode (0..2)
    uint32_t state;         // sheng_disp_standby_state
    bool wantOff;
    bool inSystemSleep;
    bool active;
    bool workerStarted;
    uint64_t offRequestedAt;
    uint32_t workEvent;
    uint32_t awakeEvent;
    volatile uint32_t waitNeeded;   // sheng's gStandbyWaitNeeded: the present path must wait for the panel
    uint32_t lastBlank;             // native_legacy_swapstat[8] at the last notify
    uint32_t hints;                 // wuji_display_standby_hint: 1 frame without layers, 2 backlight 0
    // wuji_display_sleep: a late frame neither wakes the panel nor starts the transfers; they are off, the panel too; the pictures wait
    volatile bool held;
    bool still, frozen;
    bool unlit;                     // the last try to light it failed: the state says AWAKE all the same (three in a row: FAULTED)
    Audit audit;
    Audit cachedRow;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    bool shut;                      // the panel's rate is being changed, or is not known: nothing starts the transfers, not a frame, not a wake
    bool cycle;                     // off and on once, whatever macOS wants
    bool moving;                    // a clock that both displays run from is being changed: no external display begins, and the machine does not sleep
    uint32_t looks;                 // wuji_display_look
    Rate rate;
#endif
};

// The kernel's __DATA is full: one pointer.
StandbyState *volatile gState;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// After every change of one of these four. Caller holds st->lock.
__attribute__((noinline)) void turnLocked(const StandbyState *st) {
    const bool dark = st->wantOff || st->inSystemSleep || st->held || (st->hints & 2u);
    if (dark != (wuji_display_turns & 1u)) __atomic_store_n(&wuji_display_turns, wuji_display_turns + 1u, __ATOMIC_RELEASE);
}
#else
void turnLocked(const StandbyState *) {}
#endif

uint32_t msSince(uint64_t startAbs) {
    uint64_t ns = 0;
    const uint64_t now = mach_absolute_time();
    if (now > startAbs) absolutetime_to_nanoseconds(now - startAbs, &ns);
    const uint64_t ms = ns / 1000000ull;
    return ms > 0xffffffffull ? 0xffffffffu : (uint32_t)ms;
}

uint64_t deadlineIn(unsigned ms) {
    uint64_t abs = 0;
    nanoseconds_to_absolutetime((uint64_t)ms * NSEC_PER_MSEC, &abs);
    return mach_absolute_time() + abs;
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
unsigned msUntil(uint64_t deadline) {
    uint64_t ns = 0;
    const uint64_t now = mach_absolute_time();
    if (deadline > now) absolutetime_to_nanoseconds(deadline - now, &ns);
    return (unsigned)(ns / NSEC_PER_MSEC) + 1u;
}
#endif

uint32_t blankFrames() {return &native_legacy_swapstat ? native_legacy_swapstat[8] : 0u;}

bool dsiReady() {return native_backlight_stats[0] >= 3 && ((uint32_t)native_backlight_stats[3] & 5u) == 5u;}

void sampleAuditLocked(StandbyState *st) {
    Audit &a = st->audit;
    a.active_mode = st->mode;
    a.fsm_state = st->state;
    a.mmio_ready = dsiReady() ? 1u : 0u;
    if (a.mmio_ready) {
        a.dsi_ctrl = wuji_backlight_dsi0_read(0x4u);
        a.dsi_dma_ctrl = wuji_backlight_dsi0_read(0x3cu);
        a.dsi_intr = wuji_backlight_dsi0_read(0x110u);
        a.dsi_390 = wuji_backlight_dsi0_read(0x390u);
    }
    ++a.samples;
    if (a.stage == 1) a.stage = 2;
}

// One DCS write through DSI0's command FIFO, packed as downstream dsi_ctrl_hw_cmn_kickoff_fifo_command packs it: header word
// data0 | data1 << 8 | (vc << 6 | dtype) << 16 | long << 30 | last << 31; a short write (05, no parameter) has a zero pad word, a long
// write (39, up to 4 bytes) its payload padded with 0xff; DMA_CMD_LENGTH the padded byte count; LP mode on request.
bool dcs(StandbyState *st, uint8_t b0, uint8_t b1, uint8_t b2, unsigned length, bool lowPower) {
    uint32_t words[2] = {0u, 0u};
    uint32_t bytes;
    if (length == 1) {
        words[0] = 1u << 31 | 0x05u << 16 | b0;
        bytes = 4;
    } else {
        words[0] = 1u << 31 | 1u << 30 | 0x39u << 16 | length;
        words[1] = (length == 2 ? 0xffff0000u : 0xff000000u | (uint32_t)b2 << 16) | (uint32_t)b1 << 8 | b0;
        bytes = 8;
    }
    const int sent = wuji_backlight_fifo_send(words, 2, bytes, lowPower);
    if (sent > 0) {
        ++st->audit.dcs_tx_ok;
        return true;
    }
    ++st->audit.dcs_tx_fail;
    st->audit.last_err = -(int32_t)(0x100 + b0 + (sent < 0 ? 0x1000 : 0));
    WUJI_LOG("wuji disp standby: DCS %02x %s(%s)\n", b0, lowPower ? DC("lp ") : DC(""), sent < 0 ? DC("no DSI0") : DC("timed out"));
    return false;
}
bool dcsShort(StandbyState *st, uint8_t command, bool lowPower) {return dcs(st, command, 0, 0, 1, lowPower);}
bool dcsLong2(StandbyState *st, uint8_t command, uint8_t value, bool lowPower) {return dcs(st, command, value, 0, 2, lowPower);}
// bl-inverted-dbv: high byte first (WujiBacklight.cpp sendLevel).
bool dcsBrightness(StandbyState *st, uint32_t level, bool lowPower) {
    return dcs(st, 0x51, (uint8_t)(level >> 8), (uint8_t)level, 3, lowPower);
}

// The tail of the panel's on-command (devicetree, LP first): page 0, tearing effect on, brightness, sleep out, 140 ms, display on, 30 ms.
// The backlight's gate opens after display on; a different level kept after the one read here is written then (HS, as the backlight).
bool wakeOnce(StandbyState *st, bool lowPower) {
    uint32_t level = wuji_backlight_wake_level();   // macOS: a newer one goes out, and is noted, before the gate opens
    if (!dcsLong2(st, 0xfe, 0x00, lowPower) || !dcsLong2(st, 0x35, 0x00, lowPower) || !dcsBrightness(st, level, lowPower) ||
        !dcsShort(st, 0x11, lowPower)) return false;
    IOSleep(140);
    if (!dcsShort(st, 0x29, lowPower)) return false;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (!wuji_backlight_panel_open(level)) return false;
#else
    const uint32_t late = wuji_backlight_panel_wake();
    if ((late >> 31) && (late & kMaxLevel) && (late & kMaxLevel) != level) {
        level = late & kMaxLevel;
        (void)dcsBrightness(st, level, false);
    }
#endif
    IOSleep(30);
    return true;
}

void idleSwitch(bool dark) {
    wuji_cam_stream_dark(dark);        // a stream ends by itself; nothing here waits for it
    const int32_t what = dark ? __atomic_load_n(&wuji_idle, __ATOMIC_RELAXED) : 0;
    if (!dark) wuji_display_frame();   // before the panel wakes: it lost its memory
    else if (what & 1) (void)wuji_dpu_refresh(false);
    const uint32_t save = (uint32_t)what & 10;
    if (__atomic_exchange_n(&wuji_wifi_save, save, __ATOMIC_RELAXED) != save) sheng_wifi_wake();
}

// With the panel awake: the transfers stop once no frame came for kStillMs; wuji_display_frame starts them again. A frame that comes while
// they are being stopped is seen by the second look at gFrames. Returns how long to wait until the next look. This file's thread only.
constexpr unsigned kStillMs = 250;
volatile uint32_t gFrames;
unsigned stillStep() {
    static uint32_t seen;
    static uint64_t until;
    if (!(__atomic_load_n(&wuji_idle, __ATOMIC_RELAXED) & 4)) {(void)wuji_dpu_refresh(true); return kIdleMs;}
    const uint32_t frames = __atomic_load_n(&gFrames, __ATOMIC_SEQ_CST);
    if (frames != seen) {seen = frames; until = deadlineIn(kStillMs); return kStillMs;}
    if (mach_absolute_time() < until) return kStillMs;
    if (wuji_dpu_refresh(false) && __atomic_load_n(&gFrames, __ATOMIC_SEQ_CST) != frames) (void)wuji_dpu_refresh(true);
    return kIdleMs;
}

// Always ends with the backlight writing directly again, so the panel can never remain dark by this file's hand.
bool executeExitStandby(StandbyState *st) {
    const uint64_t t0 = mach_absolute_time();
    idleSwitch(false);
    bool ok = false;
    for (unsigned attempt = 0; attempt < 3 && !ok; attempt++) {
        if (attempt) {
            ++st->audit.wake_retries;
            IOSleep(200);
        }
        ok = wakeOnce(st, attempt == 0);
    }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (!ok) wuji_backlight_panel_give_up();
#else
    if (!ok) (void)wuji_backlight_panel_wake();
#endif
    __atomic_store_n(&st->unlit, !ok, __ATOMIC_RELEASE);
    st->audit.last_wake_ms = msSince(t0);
    ++st->audit.wakes;
    return ok;
}

// The panel's off-command (devicetree, HS) after brightness 0: page 0, 51 00 00, display off, 80 ms, sleep in, 50 ms. A command that
// fails part way turns the panel back on before returning false.
bool executeEnterStandby(StandbyState *st) {
    const uint64_t t0 = mach_absolute_time();
    if (!wuji_backlight_panel_sleep()) {   // from here the backlight keeps its levels for the wake
        st->audit.last_err = -20;
        return false;
    }
    bool ok = dcsLong2(st, 0xfe, 0x00, false) && dcsBrightness(st, 0, false) && dcsShort(st, 0x28, false);
    if (ok) {
        IOSleep(80);
        ok = dcsShort(st, 0x10, false);
        if (ok) IOSleep(50);
    }
    if (!ok) {
        (void)executeExitStandby(st);
        return false;
    }
    st->audit.last_sleep_ms = msSince(t0);
    ++st->audit.sleeps;
    return true;
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// ---- the panel's refresh rate (kern.wuji_panel_hz) ----
// A rate is tried for kTrialMs and then 120 Hz comes back by itself: macOS paces its frames at 120 all the while. The rate that System Settings has
// chosen (kOffered) is set the same way and stays once it has been measured, but for each time that the panel goes off. The panel's rate and the tear
// check's count change together, with the transfers stopped, on this file's thread, the only one that sends the panel's switches. No other rate is
// tried before 120 has been measured, and before the panel goes off it runs at 120 again: the wake above knows nothing else.
// There is one way back to 120, rateBack and kRateBack, whatever went wrong and wherever: the transfers stay off (shut) until all of 120 has been sent
// and has read back, whoever wants them, also over a panel that goes off meanwhile. If it is not there, once more behind the panel's own off and on.
// If it is not there then either, or the panel does not light, that is said, no other rate is tried until the next boot, and 120 is sent and measured
// again each later time that the panel is lit (shut, too). The machine does not sleep before all that is over, nor after a fault (wuji_display_sleep).

// The switch of each timing in the panel's devicetree (LP): 39 fe 00 | 05 38 | 39 fe 00 | 39 2f NN. count: 19.2 MHz / (total lines x rate).
const RateRow kRates[] __attribute__((section("__DATA_CONST,__const"))) = {
    {120, 1, 60, 0x07}, {144, 2, 50, 0x05}, {165, 4, 44, 0x00}, {60, 8, 60, 0x06},
};
constexpr uint32_t kOffered = 32;   // of wuji-rates: the others of it are modes of the display, so System Settings lists them (16 was meant for 30 Hz)
const RateRow *rateRow(uint32_t hz) {
    for (const RateRow &row : kRates) if (row.hz == hz) return &row;
    return nullptr;
}
constexpr unsigned kTrialMs = 20000, kFirstMs = 500, kLongMs = 5000, kSettleMs = 50, kSurveyMs = 250, kCycleMs = 10000,
                   kSurveyBeginsMs = 300000;   // after the boot: 39 to 61 s in 173 of them
constexpr uint32_t kBase = 120, kAgain = ~0u;   // kAgain: wuji_backlight_panel_open
enum RateStep : uint32_t {kRateIdle, kRateBase, kRateFirst, kRateLong, kRateHeld, kRateBack, kRateFault};
enum RateWhy : uint32_t {kWhyNone, kWhyDark, kWhyBusy, kWhyState, kWhyMoving, kWhyCommand, kWhyCount, kWhyFrames, kWhyNumber, kWhyLate,
                         kWhyResume, kWhyTear, kWhyUnlit, kWhySurvey, kWhyNewer};

const char *rateStepText(uint32_t step) {
    return step == kRateIdle ? DC("idle") : step == kRateBase ? DC("base") : step == kRateFirst ? DC("first") : step == kRateLong ? DC("long") :
           step == kRateHeld ? DC("held") : step == kRateBack ? DC("back") : DC("fault");
}
const char *rateWhyText(uint32_t why) {
    return why == kWhyNone ? DC("none") : why == kWhyDark ? DC("screen-off") : why == kWhyBusy ? DC("external-display") :
           why == kWhyState ? DC("not-set-up") : why == kWhyMoving ? DC("not-still") : why == kWhyCommand ? DC("command") :
           why == kWhyCount ? DC("count") : why == kWhyFrames ? DC("no-frames") : why == kWhyNumber ? DC("wrong-number") :
           why == kWhyLate ? DC("too-late") : why == kWhyResume ? DC("no-resume") : why == kWhyTear ? DC("tear-effects") :
           why == kWhyUnlit ? DC("not-lit") : why == kWhySurvey ? DC("survey") : DC("replaced");
}

// The state says AWAKE after a wake that failed, too.
bool rateOn(const StandbyState *st) {return st->state == SHENG_DISP_STATE_AWAKE && !__atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE);}
bool rateLit(const StandbyState *st) {return rateOn(st) && !st->wantOff && !st->inSystemSleep && !st->cycle;}
// INTF1 and DSI0 may be touched: the boot's survey is over, the panel has taken its commands since it was lit last, and the machine does not sleep under
// a trial. Looked at before every switch and every measurement. Whether INTF1 is in use at all does not change after the survey: wuji_dpu_rate_ready.
bool rateReady(const StandbyState *st) {
    return rateOn(st) && __atomic_load_n(&wuji_dpu_survey, __ATOMIC_ACQUIRE) == 2u && dsiReady() && (wuji_backlight_dsi0_read(0x4u) & 5u) == 5u;
}
// Why the request that is being served is not wanted any more.
uint32_t rateDropped(const StandbyState *st) {
    const Rate &r = st->rate;
    return !rateLit(st) ? kWhyDark : r.id != r.doing ? kWhyNewer : r.hz != kBase && r.hz != r.keep && wuji_dpout_busy() ? kWhyBusy : kWhyNone;
}

// Puts the panel and the count on one rate. Holds st->lock on entry and on return, not in between. kWhyNone: all of it was sent, has read back, and the
// transfers go on. Else what went wrong: if anything was sent, rate.set is 0 and st->shut stays. order: somebody's request, which is dropped if it is not
// wanted any more by the time the first command would go, and if nothing was sent all is as it was before; the way back is not dropped.
uint32_t rateSend(StandbyState *st, uint32_t hz, bool order) {
    const RateRow &row = *rateRow(hz);
    Rate &r = st->rate;
    st->shut = true;   // no frame starts the transfers from here on, and none is about to: wuji_display_frame looks and writes under the lock
    IOLockUnlock(st->lock);
    uint32_t why = rateReady(st) ? kWhyNone : kWhyState;
    if (!why) {
        (void)wuji_dpu_refresh(false);
        if (!wuji_dpu_still()) why = kWhyMoving;
    }
    if (!why && order) {
        IOLockLock(st->lock);
        why = rateDropped(st);
        IOLockUnlock(st->lock);
    }
    const bool sent = !why;
    if (sent) {
        (void)wuji_backlight_panel_sleep();   // a level asked for from here on is kept
        if (!dcsLong2(st, 0xfe, 0x00, true) || !dcsShort(st, 0x38, true) || !dcsLong2(st, 0xfe, 0x00, true) ||
            !dcsLong2(st, 0x2f, row.timing, true)) why = kWhyCommand;
        else if (!wuji_dpu_rate_set(row.count)) why = kWhyCount;
        else if (!wuji_backlight_panel_open(kAgain)) why = kWhyCommand;
    }
    IOLockLock(st->lock);
    if (sent ? !why : order) {
        st->shut = !wuji_dpu_rate_go() && sent;   // nothing was sent: the next frame starts them
        if (st->shut) why = kWhyResume;
    }
    if (sent) {r.sent = true; r.good = r.panel = 0; r.set = why ? 0 : hz;}
    IOLockUnlock(st->lock);
    WUJI_LOG("wuji panel rate: %u Hz (2f %02x, count %u): %s\n", hz, row.timing, row.count, rateWhyText(why));
    if (!why) IOSleep(kSettleMs);
    IOLockLock(st->lock);
    return why;
}

// The transfers over at least kFirstMs, or kLongMs, against the clock, and the registers after them. true: not long enough yet, *left is the rest.
bool rateMeasure(StandbyState *st, uint32_t hz, bool first, unsigned *left, uint32_t *why) {
    Rate &r = st->rate;
    const unsigned ms = first ? kFirstMs : kLongMs;
    if (!r.t0) {
        *why = !rateReady(st) ? kWhyState : !wuji_dpu_rate_go() ? kWhyResume : kWhyNone;
        if (*why) return false;
        r.te0 = wuji_dpu_tear_effects();
        r.f0 = wuji_dpu_transfers();
        r.t0 = mach_absolute_time();
        *left = ms;
        return true;
    }
    const uint32_t f1 = wuji_dpu_transfers();
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - r.t0, &ns);
    if (ns < (uint64_t)ms * NSEC_PER_MSEC) {
        *left = ms - (unsigned)(ns / NSEC_PER_MSEC);
        return true;
    }
    r.t0 = 0;
    r.at = hz;
    r.frames = f1 - r.f0;
    r.te = (wuji_dpu_tear_effects() - r.te0) & 0xffffu;
    r.ms = (uint32_t)(ns / NSEC_PER_MSEC);
    // Right: within 3 % of the rate, and in the short measurement one more.
    const uint64_t want = ns * hz, room = want / 100u * 3u + (first ? NSEC_PER_SEC : 0u);
    const uint64_t have = (uint64_t)r.frames * NSEC_PER_SEC, seen = (uint64_t)r.te * NSEC_PER_SEC;
    *why = !r.frames ? kWhyFrames : (have > want ? have - want : want - have) > room ? kWhyNumber :
           !wuji_dpu_rate_is(rateRow(hz)->count) ? kWhyCount : kWhyNone;
    // The number of transfers alone does not say what the panel runs at: 60 and 120 Hz have the same count. The number of tear effects does, once it has
    // been right at 120 Hz; before that it says nothing, and at 120 Hz nothing is ever done because of it.
    const bool tear = (seen > want ? seen - want : want - seen) <= room;
    if (tear && hz == kBase && !r.tes) r.tes = 1;
    else if (tear && hz != kBase && r.tes) r.tes = 2;
    else if (!tear && hz != kBase && r.tes && !*why) *why = kWhyTear;
    r.panel = tear && r.tes == 2 && !*why ? hz : 0;
    WUJI_LOG("wuji panel rate: %u Hz: %u transfers, %u tear effects in %u ms: %s, the panel's own rate %s\n", hz, r.frames, r.te, r.ms, rateWhyText(*why),
             r.panel ? DC("agrees") : DC("not confirmed"));
    return false;
}

void rateNote(Rate &r, uint32_t why) {
    if (why) r.good = r.panel = 0;
    if (why && why != kWhyDark && why != kWhyNewer && r.hz == r.keep) r.keep = kBase;   // not again by itself: macOS goes on as if it were there
    if (!r.why) r.why = why;
    if (r.id == r.doing) r.want = kBase;   // nobody has asked for another one since
}
// The end of whatever was going on, by way of 120 Hz if the panel is not known to be there.
void rateBack(StandbyState *st, uint32_t why) {
    Rate &r = st->rate;
    rateNote(r, why);
    r.t0 = 0;
    r.step = st->shut || r.set != kBase ? kRateBack : kRateIdle;
    if (why) WUJI_LOG("wuji panel rate: %u Hz ends: %s\n", r.hz, rateWhyText(why));
}
void rateFault(StandbyState *st, uint32_t why) {
    Rate &r = st->rate;
    if (why) r.why = why;
    st->cycle = false;
    r.dead = true;
    r.step = kRateFault;
    r.t0 = 0;
    r.want = kBase;
    r.doing = r.id;
    r.lights = st->audit.wakes;
    wuji_backlight_panel_give_up();
    st->shut = true;   // what it takes to go on: all of 120 once more
    WUJI_LOG("wuji panel rate: 120 Hz did NOT come back (%s): no other rate and no machine sleep until the next boot, 120 again when the panel has been off and on\n", rateWhyText(r.why));
}
// All of 120 Hz was sent, or should have been, and it is not there.
void rateWorse(StandbyState *st, uint32_t why) {
    Rate &r = st->rate;
    rateNote(r, why);
    r.keep = kBase;   // else each darkness would come to this
    r.set = 0;
    r.t0 = 0;
    ++r.lost;
    st->shut = true;
    IOLockUnlock(st->lock);
    (void)wuji_dpu_refresh(false);   // also if DSI0 is not what it was
    IOLockLock(st->lock);
    if (r.cycled) {rateFault(st, kWhyNone); return;}
    r.cycled = st->cycle = true;
    r.step = kRateBack;
    r.until = deadlineIn(kCycleMs);
    WUJI_LOG("wuji panel rate: 120 Hz: %s: the panel goes off and on once\n", rateWhyText(why));
}

// 120 Hz did not come back as the screen went off, and the panel has been off for it: lit again to send and measure 120, whatever macOS wants, and dark
// after that. Else the machine would not sleep until somebody lights it.
bool rateMends(const Rate &r) {return (r.allowed & kOffered) && r.step == kRateBack && r.cycled;}

// One look, by the worker with st->lock held, before it plans anything else: 0: look again at once (the lock may have been let go), else for how
// long at most nothing is due. *run: the transfers must not stop for a still picture.
unsigned rateStep(StandbyState *st, bool *run) {
    Rate &r = st->rate;
    const uint32_t survey = __atomic_load_n(&wuji_dpu_survey, __ATOMIC_ACQUIRE);
    if (survey == 1u || survey == 4u) {   // a rate asked for by now waits
        if (!wuji_dpu_survey_end()) {*run = true; return kSurveyMs;}
        WUJI_LOG("wuji panel rate: the survey takes too long: it writes nothing any more, and no rate is tried on this boot\n");
        return 0;
    }
    if (__atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE)) r.good = r.panel = 0;
    const bool lit = rateLit(st), over = mach_absolute_time() >= r.until;
    unsigned left = 0;
    uint32_t why = kWhyNone;
    switch (r.step) {
    case kRateIdle:
        if (r.id == r.doing || !r.want) {   // no trial: the one that stays, which macOS sets before the survey begins; 120 till then, and before the panel goes off
            if (!r.want) r.why = kWhyNone;     // of the choice before
            r.doing = r.id;
            r.want = lit && (survey || msSince(0) > kSurveyBeginsMs) ? r.keep : kBase;
            if (r.set == r.want) return kIdleMs;   // sent stays: the 120 of before the darkness has not been measured yet
        } else r.sent = false;
        r.doing = r.id;
        r.hz = r.want;
        r.why = kWhyNone;
        r.cycled = false;
        r.t0 = 0;
        r.panel = r.tes = 0;
        if (r.hz == kBase && r.set != kBase) {r.step = kRateBack; return 0;}
        if (!lit || !rateReady(st) || !wuji_dpu_rate_ready()) {rateBack(st, !lit ? kWhyDark : survey != 2u ? kWhySurvey : kWhyState); return 0;}
        r.step = kRateBase;
        // The boot's change to one transfer per tear effect did not hold: all of 120 Hz once, before it is measured. Not without wuji-rates.
        if ((r.allowed & ~kRates[0].bit) && (r.set != kBase || !wuji_dpu_rate_is(kRates[0].count)) && (why = rateSend(st, kBase, true))) rateBack(st, why);
        return 0;
    case kRateBase:
    case kRateFirst:
    case kRateLong:
    case kRateHeld: {
        const uint32_t hz = r.step == kRateBase ? kBase : r.hz;
        if (!lit || r.id != r.doing || (hz != kBase && over)) {
            rateBack(st, !lit ? kWhyDark : r.id != r.doing || r.step == kRateHeld ? kWhyNone : kWhyLate);
            return 0;
        }
        *run = true;
        if (r.step == kRateHeld) return msUntil(r.until);
        if (rateMeasure(st, hz, r.step != kRateLong, &left, &why)) return left;
        if (why) {
            if (hz == kBase && r.sent) rateWorse(st, why);
            else rateBack(st, why);
            return 0;
        }
        if (r.step == kRateFirst && r.hz != r.keep) {r.step = kRateLong; return 0;}
        r.good = hz;
        if (r.step == kRateFirst) {r.step = kRateIdle; return 0;}   // it stays
        if (r.step == kRateLong && hz == kBase) {rateBack(st, kWhyNone); return 0;}
        if (r.step == kRateLong) {r.step = kRateHeld; return 0;}
        if (r.hz == kBase) {r.step = kRateLong; return 0;}
        r.until = deadlineIn(kTrialMs);   // from before the first command, and nothing moves it
        r.step = kRateFirst;
        if ((why = rateSend(st, r.hz, true))) rateBack(st, why);
        return 0;
    }
    case kRateBack:
        if (st->state == SHENG_DISP_STATE_FAULTED || __atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE)) {rateFault(st, kWhyUnlit); return 0;}
        if (st->cycle) {   // the worker clears it when the panel has been off, or could not go off and was lit again
            if (!over) return kStillMs;
            rateFault(st, kWhyNone);
            return 0;
        }
        if (!rateOn(st)) {r.t0 = 0; return kIdleMs;}   // it goes on when the panel is lit
        if (st->shut || r.set != kBase) {
            if ((why = rateSend(st, kBase, false))) rateWorse(st, why);
            return 0;
        }
        if (!lit && !rateMends(r)) {
            r.t0 = 0;
            if (r.allowed & kOffered) r.step = kRateIdle;   // read back, that has to do: else the machine would not sleep
            return kIdleMs;
        }
        *run = true;
        if (rateMeasure(st, kBase, true, &left, &why)) return left;
        if (why) {rateWorse(st, why); return 0;}
        r.good = kBase;
        r.step = r.dead ? kRateFault : kRateIdle;
        return 0;
    default:
        if (!st->shut || !rateOn(st) || r.lights == st->audit.wakes) return kIdleMs;
        r.step = kRateBack;   // lit again since: once more, without another off and on
        return 0;
    }
}

// WujiMdpClock.c changes the clock here, with the panel's transfers stopped for about a frame. The external display asks for it with its stream stopped;
// if it is off it cannot begin meanwhile: either wuji_dpout_busy or wuji_display_on says so. true: done, look again at everything.
bool mdpStep(StandbyState *st) {
    if (!wuji_mdp_due()) return false;
    if (!rateReady(st)) {(void)wuji_mdp_change(false); return false;}
    const bool shut = st->shut;
    st->shut = st->moving = true;
    IOLockUnlock(st->lock);
    (void)wuji_dpu_refresh(false);
    const bool still = wuji_dpu_still();
    (void)wuji_mdp_change(still);
    IOLockLock(st->lock);
    st->moving = false;
    st->shut = shut;
    if (!shut && !st->held) (void)wuji_dpu_refresh(true);
    st->rate.t0 = 0;                            // a measurement begins again
    return still;
}
#endif

void standbyWorkerThread(void *arg, wait_result_t) {
    StandbyState *st = static_cast<StandbyState *>(arg);
    thread_set_thread_name(current_thread(), DC("wuji disp standby"));
    uint64_t debounceAbs = 0;
    nanoseconds_to_absolutetime((uint64_t)SHENG_DISP_STANDBY_DEBOUNCE_MS * NSEC_PER_MSEC, &debounceAbs);

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    bool permit = false;            // wuji_clocks_take
    bool quiesced = false, said = false;   // wuji_dpout_quiesce
#endif
    for (;;) {
        IOLockLock(st->lock);
        uint32_t action = SHENG_DISP_ACTION_NONE;

        for (;;) {
            // Before anything else: macOS may want it dark again by now, and that stays asked for.
            if (st->frozen && !st->held && (st->state == SHENG_DISP_STATE_AWAKE || st->state == SHENG_DISP_STATE_FAULTED)) {
                IOLockUnlock(st->lock);
                native_legacy_thaw();       // lit again: the picture that waited comes now
                native_legacy_push();
                IOLockLock(st->lock);
                st->frozen = false;         // shown from here on, not before: whoever sees that finds the copy that waited with the GPU
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
                IOLockUnlock(st->lock);
                native_legacy_redraw();     // and a new one, if anybody listens
                IOLockLock(st->lock);
#endif
                continue;
            }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            if (mdpStep(st)) continue;
            bool run = false;
            const unsigned soon = rateStep(st, &run);   // before the panel goes off: it leaves with 120 Hz
            if (!soon) continue;
            if (st->shut) run = true;                   // stillStep starts the transfers, too
            const bool wantOff = st->cycle || (st->wantOff && !rateMends(st->rate));
#else
            const bool wantOff = st->wantOff;
#endif
            const bool targetSleep = wantOff || st->inSystemSleep;
            // After the machine's sleep it is lit once, whatever is asked for by now: else nothing thaws, and the reset takes the tablet for stuck.
            const bool due = st->frozen && !st->held && st->state == SHENG_DISP_STATE_ASLEEP;
            const struct sheng_disp_standby_decision d = sheng_disp_standby_plan(
                st->mode, st->state, wantOff && !due ? 1 : 0, st->inSystemSleep ? 1 : 0, st->audit.consec_timeouts);

            if (d.action == SHENG_DISP_ACTION_ENTER_SOFT || d.action == SHENG_DISP_ACTION_ENTER_CLKGATE) {
                // Honor 500 ms debounce on screen-off (skip debounce on urgent system WillSleep).
                const uint64_t now = mach_absolute_time();
                if (!st->inSystemSleep && targetSleep && st->offRequestedAt != 0 &&
                    now < st->offRequestedAt + debounceAbs) {
                    assert_wait_deadline(reinterpret_cast<event_t>(&st->workEvent), THREAD_UNINT, st->offRequestedAt + debounceAbs);
                    IOLockUnlock(st->lock);
                    thread_block(THREAD_CONTINUE_NULL);
                    IOLockLock(st->lock);
                    continue;
                }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
                // The external display goes dark first, and nothing of it is touched until the panel is on again. If it does not stop, the panel
                // and every clock stay on. The wish is looked at again after each wait.
                if (!quiesced) {
                    IOLockUnlock(st->lock);
                    quiesced = !wuji_dpout_quiesce(kExternalMs);
                    if (!quiesced && !said) WUJI_LOG("wuji disp standby: the external display does NOT stop, the panel stays on\n");
                    said = !quiesced;
                    IOLockLock(st->lock);
                    continue;
                }
                // The panel stays on while a register read that needs it is on. The permit last: the reads wait for nothing but the panel.
                if (!permit) {
                    IOLockUnlock(st->lock);
                    permit = !wuji_clocks_take(kQuiesceMs);
                    IOLockLock(st->lock);
                    continue;
                }
#endif
                st->state = d.next_state;
                __atomic_store_n(&st->waitNeeded, 1u, __ATOMIC_RELEASE);
                action = d.action;
                break;
            }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            if (permit) {wuji_clocks_give(); permit = false;}   // the wish has ended, or the panel is off and the state tells the readers
#endif
            if (d.action == SHENG_DISP_ACTION_EXIT_SOFT || d.action == SHENG_DISP_ACTION_EXIT_CLKGATE ||
                d.action == SHENG_DISP_ACTION_ABORT_TO_AWAKE) {
                st->state = d.next_state;
                action = d.action;
                break;
            }
            if (d.next_state == SHENG_DISP_STATE_FAULTED && st->state != SHENG_DISP_STATE_FAULTED) {
                st->state = SHENG_DISP_STATE_FAULTED;
                __atomic_store_n(&st->waitNeeded, 0u, __ATOMIC_RELEASE);
                thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
            }
            if (st->held && !st->still && st->state == SHENG_DISP_STATE_ASLEEP) {
                IOLockUnlock(st->lock);
                (void)wuji_dpu_refresh(false);
                const bool still = wuji_dpu_still();   // a transfer that has not ended, or cannot be read: wuji_display_sleep runs out
                if (!still) IOSleep(5);
                IOLockLock(st->lock);
                st->still = st->held && still;
                thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
                continue;
            }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            // Nobody wants it dark any more, or the panel cannot go off and stays on.
            if (quiesced && (!targetSleep || st->state == SHENG_DISP_STATE_FAULTED) && st->state != SHENG_DISP_STATE_ASLEEP) {wuji_dpout_resume(); quiesced = false;}
#endif
            unsigned wait = kIdleMs;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            const uint32_t id = st->rate.id, looks = st->looks;
#else
            const bool run = false;
#endif
            if (st->state == SHENG_DISP_STATE_AWAKE && !targetSleep && !run) {
                IOLockUnlock(st->lock);
                wait = stillStep();
                IOLockLock(st->lock);
                if (st->state != SHENG_DISP_STATE_AWAKE || st->wantOff || st->inSystemSleep) continue;   // asked meanwhile: no wake-up waits
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
                if (st->rate.id != id || st->looks != looks) continue;
#endif
            }
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            if (soon < wait) wait = soon;
#endif
            assert_wait_deadline(reinterpret_cast<event_t>(&st->workEvent), THREAD_UNINT, deadlineIn(wait));
            IOLockUnlock(st->lock);
            thread_block(THREAD_CONTINUE_NULL);
            IOLockLock(st->lock);
        }
        IOLockUnlock(st->lock);

        if (action == SHENG_DISP_ACTION_ENTER_SOFT || action == SHENG_DISP_ACTION_ENTER_CLKGATE) {
            const bool ok = executeEnterStandby(st);
            IOLockLock(st->lock);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
            st->cycle = false;          // it has been off, or it was lit again on the way
#endif
            if (ok) {
                st->state = SHENG_DISP_STATE_ASLEEP;
                st->audit.consec_timeouts = 0u;
            } else {
                ++st->audit.consec_timeouts;
                st->state = st->audit.consec_timeouts >= SHENG_DISP_STANDBY_MAX_TIMEOUTS
                    ? SHENG_DISP_STATE_FAULTED : SHENG_DISP_STATE_AWAKE;
                __atomic_store_n(&st->waitNeeded, 0u, __ATOMIC_RELEASE);
            }
            sampleAuditLocked(st);
            st->cachedRow = st->audit;
            const uint32_t state = st->state, ms = st->audit.last_sleep_ms;
            const int32_t err = st->audit.last_err;
            thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
            IOLockUnlock(st->lock);
            if (ok) idleSwitch(true);
            if (ok) WUJI_LOG("wuji disp standby: panel off (display off, sleep in) in %u ms\n", ms);
            else WUJI_LOG("wuji disp standby: panel off failed (err %d), panel on again, state %u\n", err, state);
        } else if (action == SHENG_DISP_ACTION_EXIT_SOFT || action == SHENG_DISP_ACTION_EXIT_CLKGATE ||
                   action == SHENG_DISP_ACTION_ABORT_TO_AWAKE) {
            const bool ok = executeExitStandby(st);
            IOLockLock(st->lock);
            if (action == SHENG_DISP_ACTION_ABORT_TO_AWAKE) {
                st->state = SHENG_DISP_STATE_FAULTED;
            } else {
                if (ok) {
                    st->audit.consec_timeouts = 0u;
                    st->state = SHENG_DISP_STATE_AWAKE;
                } else {
                    ++st->audit.consec_timeouts;
                    st->state = st->audit.consec_timeouts >= SHENG_DISP_STANDBY_MAX_TIMEOUTS
                        ? SHENG_DISP_STATE_FAULTED : SHENG_DISP_STATE_AWAKE;
                }
            }
            __atomic_store_n(&st->waitNeeded, 0u, __ATOMIC_RELEASE);
            sampleAuditLocked(st);
            st->cachedRow = st->audit;
            const uint32_t state = st->state, ms = st->audit.last_wake_ms, retries = st->audit.wake_retries;
            thread_wakeup(reinterpret_cast<event_t>(&st->awakeEvent));
            IOLockUnlock(st->lock);
            WUJI_LOG("wuji disp standby: panel on %s in %u ms (retries so far %u), state %u\n", ok ? DC("ok") : DC("FAILED"), ms, retries,
                     state);
        }
    }
}

void standbyWaitAwakeSlow(StandbyState *st) {
    if (!st->lock || !st->workerStarted) {
        __atomic_store_n(&st->waitNeeded, 0u, __ATOMIC_RELEASE);
        return;
    }
    // The caller is the display's work loop, which the system's own power change needs: it is not kept waiting, its frame goes to a dark
    // panel and the one after the wake shows.
    if (__atomic_load_n(&st->held, __ATOMIC_ACQUIRE)) return;
    const uint64_t deadline = deadlineIn(kWaitAwakeMs);
    bool timedOut = false;
    IOLockLock(st->lock);
    // Nor does a frame light a panel that macOS wants dark by now: a new picture ends that wish as it is queued, so this is an older one.
    if (st->held || st->hints == 3u) {IOLockUnlock(st->lock); return;}
    ++st->audit.wait_slow;
    st->wantOff = false;
    st->inSystemSleep = false;
    st->offRequestedAt = 0;
    turnLocked(st);
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    while (st->state != SHENG_DISP_STATE_AWAKE && st->state != SHENG_DISP_STATE_FAULTED) {
        if (mach_absolute_time() >= deadline) {
            timedOut = true;
            ++st->audit.wait_timeouts;
            break;
        }
        assert_wait_deadline(reinterpret_cast<event_t>(&st->awakeEvent), THREAD_UNINT, deadline);
        IOLockUnlock(st->lock);
        thread_block(THREAD_CONTINUE_NULL);
        IOLockLock(st->lock);
    }
    const uint32_t state = st->state;
    IOLockUnlock(st->lock);
    if (timedOut) WUJI_LOG("wuji disp standby: wait_awake timed out in state %u\n", state);
}
}  // namespace

// The late probe (LegacyDisplayProbe.cpp, after the backlight): disp-standby=1 or 2. Without the argument the board default is 2 when
// wuji-f has bit 0x20 (the board's panel sleep switch, as WujiPower had it), else 0: this kernel's PE_parse_boot_argn does not read
// PE_builtin_boot_args and the command line is full, so the same-length wuji-f edit is the switch that costs no command-line bytes.
extern "C" void sheng_display_standby_probe(void) {
    if (__atomic_load_n(&gState, __ATOMIC_ACQUIRE) != nullptr) return;
    unsigned mode = 0;
    uint32_t board = 0;
    if (PE_parse_boot_argn(DC("wuji-f"), &board, sizeof board) && (board & 0x20u)) mode = SHENG_DISP_MODE_SOFT;
    (void)PE_parse_boot_argn(DC("disp-standby"), &mode, sizeof mode);
    if (mode == 0u) return;
    const unsigned asked = mode;
    if (mode > kModeMax) mode = kModeMax;   // Stage 1D (DISP_CC gating) is not ported on SM8850

    StandbyState *st = static_cast<StandbyState *>(IOMallocZero(sizeof(StandbyState)));
    if (!st) return;
    st->audit.requested_mode = asked;
    st->mode = mode;
    st->state = SHENG_DISP_STATE_AWAKE;
    st->lastBlank = blankFrames();
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    (void)PE_parse_boot_argn(DC("wuji-rates"), &st->rate.allowed, sizeof st->rate.allowed);
    st->rate.want = st->rate.keep = st->rate.set = kBase;   // the boot loader's, not measured yet
#endif
    st->lock = IOLockAlloc();
    if (!st->lock) {
        st->audit.stage = -1;
        __atomic_store_n(&gState, st, __ATOMIC_RELEASE);
        return;
    }
    st->audit.stage = 1;
    IOLockLock(st->lock);
    sampleAuditLocked(st);
    st->cachedRow = st->audit;
    st->active = true;
    IOLockUnlock(st->lock);

    // The panel's commands need the backlight's DSI0 in command mode (WujiBacklight.cpp, backlight=1); without it, audit only.
    if (mode >= SHENG_DISP_MODE_SOFT && !st->audit.mmio_ready) {
        st->mode = SHENG_DISP_MODE_AUDIT;
        st->audit.last_err = -5;
    }
    // The worker runs whenever disp-standby >= 1, so sheng_display_standby_control can switch 1 <-> 2 at run time.
    thread_t thread = nullptr;
    if (kernel_thread_start(standbyWorkerThread, st, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
        st->workerStarted = true;
        st->audit.stage = 3;
    } else {
        st->mode = SHENG_DISP_MODE_AUDIT;
        st->audit.last_err = -6;
    }
    __atomic_store_n(&gState, st, __ATOMIC_RELEASE);
    WUJI_LOG("wuji disp standby: disp-standby=%u: mode %u, stage %d, err %d, dsi0 ctrl %x (backlight stage %d)\n", asked, st->mode,
             st->audit.stage, st->audit.last_err, st->audit.dsi_ctrl, native_backlight_stats[0]);
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// WujiTorch.c: the panel is known to be lit, by a standby that would switch it off, and nobody has asked for it to go dark; from the request on,
// not from when it is off. No after a wake that failed. Nobody sleeps with the lock, and every frame takes it: taken is not dark, so this one waits.
// offs: how often it has been asked so far.
extern "C" bool wuji_display_lit(uint32_t *offs) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return false;
    IOLockLock(st->lock);
    const bool lit = st->mode >= SHENG_DISP_MODE_SOFT && dsiReady() && st->state == SHENG_DISP_STATE_AWAKE && !st->wantOff && !st->inSystemSleep && !st->held && !__atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE);
    *offs = st->audit.notify_off;
    IOLockUnlock(st->lock);
    return lit;
}
// WujiPmicGlink.h, for reads that need the display's clocks. Without a standby nobody keeps the state: not known to be on.
extern "C" bool wuji_display_on(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return false;
    IOLockLock(st->lock);
    // FAULTED: the panel stays on whatever is wanted, until somebody writes to the switch, and then it is AWAKE first.
    const bool on = dsiReady() && !st->moving && (st->state == SHENG_DISP_STATE_FAULTED || (st->state == SHENG_DISP_STATE_AWAKE && !st->wantOff && !st->inSystemSleep));
    IOLockUnlock(st->lock);
    return on;
}
extern "C" void wuji_display_look(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return;
    IOLockLock(st->lock);
    ++st->looks;
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    IOLockUnlock(st->lock);
}
#endif

// Get (set 0) or set the mode at run time (sheng: kern.unixnu_disp_standby). 0..2 here; a write resets FAULTED.
extern "C" int sheng_display_standby_control(int set, int value) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !st->active) return -1;
    if (!set) {
        IOLockLock(st->lock);
        const int cur = static_cast<int>(st->mode);
        IOLockUnlock(st->lock);
        return cur;
    }
    if (value < 0 || value > static_cast<int>(kModeMax)) return -2;
    if (value >= static_cast<int>(SHENG_DISP_MODE_SOFT) && (!st->workerStarted || !dsiReady())) return -3;
    IOLockLock(st->lock);
    st->mode = static_cast<uint32_t>(value);
    if (value < static_cast<int>(SHENG_DISP_MODE_SOFT)) {
        st->wantOff = false;
        st->offRequestedAt = 0;
        turnLocked(st);
    } else if (st->state == SHENG_DISP_STATE_FAULTED) {
        // Explicit root sysctl write resets faulted state for a fresh test.
        st->audit.consec_timeouts = 0u;
        st->state = SHENG_DISP_STATE_AWAKE;
    }
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    IOLockUnlock(st->lock);
    return 0;
}

// Returns whether that is new. Caller holds st->lock.
static bool wantLocked(StandbyState *st, bool off) {
    const bool changed = off != st->wantOff;
    if (off) {
        if (changed) {
            st->offRequestedAt = mach_absolute_time();
            ++st->audit.notify_off;
        }
    } else {
        if (changed) ++st->audit.notify_on;
        st->offRequestedAt = 0;
    }
    st->wantOff = off;
    turnLocked(st);
    if (off ? changed : st->state != SHENG_DISP_STATE_AWAKE) thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    return changed;
}

// GopFramebuffer (NativeLegacyDisplay.cpp): the display goes off (power state 0, blank frame) or comes on (power state 1, a frame with a
// surface after a blank). Thread context, never waits for the panel.
extern "C" void sheng_display_standby_notify(bool off) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !st->workerStarted) return;
    bool changed = false, blank = false;
    IOLockLock(st->lock);
    // A blank frame counts native_legacy_swapstat[8] just before it notifies; a power state does not.
    const uint32_t blanks = blankFrames();
    blank = blanks != st->lastBlank;
    st->lastBlank = blanks;
    changed = wantLocked(st, off);
    if (changed && off && blank) ++st->audit.notify_blank;
    const uint32_t mode = st->mode, offs = st->audit.notify_off;
    IOLockUnlock(st->lock);
    if (changed)
        WUJI_LOG("wuji disp standby: display %s (%s, %u offs), mode %u\n", off ? DC("off") : DC("on"),
                 off ? (blank ? DC("blank frame") : DC("power state 0")) : DC("frame or power state 1"), offs, mode);
}

// macOS lets the display sleep without either: it sets the backlight to 0 and sends a frame without layers (masks 0/0/0), which
// GopFramebuffer refuses. That frame also comes alone, about 80 s into a boot with the screen in use, so the panel goes off when both hold
// (1 the frame, 2 the backlight) and on when either ends. LegacyDisplayProbe.cpp calls this for every such frame and every one with a picture that
// is queued, WujiBacklight.cpp for every level.
extern "C" void wuji_display_standby_hint(uint32_t hint, bool on) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !st->workerStarted || (!on && !(__atomic_load_n(&st->hints, __ATOMIC_RELAXED) & hint))) return;
    IOLockLock(st->lock);
    const bool was = st->hints == 3u;
    __atomic_store_n(&st->hints, on ? st->hints | hint : st->hints & ~hint, __ATOMIC_RELAXED);
    // Both again although they held already: power state 1, or the machine's wake, has lit the panel meanwhile, so it is asked once more.
    const bool off = st->hints == 3u, changed = (off || was) && wantLocked(st, off);
    turnLocked(st);
    IOLockUnlock(st->lock);
    if (changed && !off) native_legacy_push();
    if (changed) WUJI_LOG("wuji disp standby: display %s (macOS)\n", off ? DC("off") : DC("on"));
}

// Whether macOS has the display asleep.
extern "C" bool wuji_display_dark(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    return st && __atomic_load_n(&st->hints, __ATOMIC_RELAXED) == 3u;
}

// A frame comes (sheng_display_standby_wait_awake) or was shown (LegacyDisplayProbe.cpp): the transfers go on or start again.
extern "C" void wuji_display_frame(void) {
    __atomic_add_fetch(&gFrames, 1u, __ATOMIC_SEQ_CST);
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (st && st->lock) {
        IOLockLock(st->lock);   // the look and the write in one piece: whoever shuts this door stops the transfers after that
        if (!st->held && !st->shut) (void)wuji_dpu_refresh(true);
        IOLockUnlock(st->lock);
        return;
    }
#else
    const StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
#endif
    if (!st || !__atomic_load_n(&st->held, __ATOMIC_SEQ_CST)) (void)wuji_dpu_refresh(true);
}

// GopFramebuffer, before it presents a frame: returns at once unless the panel is (going) asleep; then wakes it and waits for it,
// bounded at 1.5 s. One that macOS wants dark stays so, and gets no transfers: its next wake starts them.
extern "C" void sheng_display_standby_wait_awake(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (__builtin_expect(st && __atomic_load_n(&st->waitNeeded, __ATOMIC_ACQUIRE) != 0u, 0)) {
        standbyWaitAwakeSlow(st);
        if (wuji_display_dark()) return;
    }
    wuji_display_frame();
}

// GopFramebuffer, before it tries a frame again that macOS has not sent again: the panel is to go off, or is, or the machine is to sleep.
extern "C" bool sheng_display_standby_off_wanted(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return false;
    IOLockLock(st->lock);
    const bool off = st->wantOff || st->inSystemSleep || st->held;
    IOLockUnlock(st->lock);
    return off;
}

// Platform sleep (ShengSleep.cpp on sheng; wuji has none yet): enter the standby before the system sleeps, bounded at 500 ms.
extern "C" void sheng_display_standby_sleep_quiesce(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !st->workerStarted) return;
    const uint64_t deadline = deadlineIn(kQuiesceMs);
    IOLockLock(st->lock);
    if (st->mode < SHENG_DISP_MODE_SOFT || st->state == SHENG_DISP_STATE_FAULTED) {
        IOLockUnlock(st->lock);
        return;
    }
    st->inSystemSleep = true;
    turnLocked(st);
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    while (st->state != SHENG_DISP_STATE_ASLEEP && st->state != SHENG_DISP_STATE_FAULTED) {
        if (mach_absolute_time() >= deadline) break;
        assert_wait_deadline(reinterpret_cast<event_t>(&st->awakeEvent), THREAD_UNINT, deadline);
        IOLockUnlock(st->lock);
        thread_block(THREAD_CONTINUE_NULL);
        IOLockLock(st->lock);
    }
    IOLockUnlock(st->lock);
}

extern "C" void sheng_display_standby_wake_async(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !st->workerStarted) return;
    IOLockLock(st->lock);
    st->inSystemSleep = false;
    turnLocked(st);
    if (st->state != SHENG_DISP_STATE_AWAKE) {
        thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    }
    IOLockUnlock(st->lock);
}

// Diag rows (sheng's BootDiagExport.c reads them when it has the PR #183 export; row 0 samples DSI0 again).
extern "C" unsigned sheng_display_standby_diag_row(unsigned index, char *row, unsigned size) {
    if (!row || !size || index >= kDiagRows) return 0u;
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st) return 0u;
    Audit a = {};
    if (st->lock) {
        IOLockLock(st->lock);
        if (index == 0u && st->active) {
            sampleAuditLocked(st);
            st->cachedRow = st->audit;
        }
        a = st->active ? st->cachedRow : st->audit;
        IOLockUnlock(st->lock);
    } else {
        a = st->audit;
    }
    int n = 0;
    if (index == 0u) {
        n = snprintf(row, size, DC("[disp standby] req=%u mode=%u st=%d rdy=%u n=%u dsi0 ctrl=0x%x dma=0x%x intr=0x%x r390=0x%x"),
                     a.requested_mode, a.active_mode, a.stage, a.mmio_ready, a.samples, a.dsi_ctrl, a.dsi_dma_ctrl, a.dsi_intr, a.dsi_390);
    } else if (index == 1u) {
        n = snprintf(row, size, DC("[disp pm] fsm=%u slp=%u wk=%u dcs=%u/%u retry=%u to=%u err=%d slp_ms=%u wk_ms=%u"),
                     a.fsm_state, a.sleeps, a.wakes, a.dcs_tx_ok, a.dcs_tx_fail, a.wake_retries, a.consec_timeouts, a.last_err,
                     a.last_sleep_ms, a.last_wake_ms);
    } else {
        n = snprintf(row, size, DC("[disp trig] off=%u blank=%u on=%u wait=%u wait_to=%u"),
                     a.notify_off, a.notify_blank, a.notify_on, a.wait_slow, a.wait_timeouts);
    }
    if (n <= 0) {
        row[0] = '\0';
        return 0u;
    }
    return (unsigned)n >= size ? size - 1u : (unsigned)n;
}

// ---- the whole machine's sleep (WujiSleep.cpp) ----
// Three steps: no picture goes to the GPU and the last one is done, the panel off, the transfers to it off. limit: a panel that is just
// waking takes about 500 ms, then 130 ms to go off. The scanout without copies (WujiDpuPresent.cpp) is not stopped here: it must be off.
// 0; ENXIO: no panel sleep on this boot; EIO: the panel has failed, or 120 Hz did not come back on the way; ETIMEDOUT. wuji_display_wake undoes it, after an error too.
// macOS: EAGAIN: nothing was touched; the boot's survey still uses the display's registers, or a rate is tried, or 120 Hz did not come back once, or a clock is being changed.
extern "C" int wuji_display_sleep(uint32_t limit) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !st->workerStarted) return ENXIO;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (wuji_dpout_busy()) return EBUSY;   // an external display is on, or being set up: the machine does not sleep
    const uint32_t survey = __atomic_load_n(&wuji_dpu_survey, __ATOMIC_ACQUIRE);
    if (survey && survey != 2u) return EAGAIN;   // it does not start again once it is over
#endif
    const uint64_t deadline = deadlineIn(limit);
    IOLockLock(st->lock);
    if (st->mode < SHENG_DISP_MODE_SOFT) {IOLockUnlock(st->lock); return ENXIO;}
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (st->rate.step != kRateIdle || st->rate.id != st->rate.doing || st->moving) {IOLockUnlock(st->lock); return EAGAIN;}   // it stays at kRateFault until the next boot
#endif
    st->frozen = true;
    st->still = false;
    __atomic_store_n(&st->held, true, __ATOMIC_SEQ_CST);
    turnLocked(st);
    IOLockUnlock(st->lock);
    while (!native_legacy_freeze()) {
        if (mach_absolute_time() >= deadline) return ETIMEDOUT;
        IOSleep(5);
    }
    IOLockLock(st->lock);
    st->inSystemSleep = true;
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    while (!st->still && st->state != SHENG_DISP_STATE_FAULTED && mach_absolute_time() < deadline) {
        assert_wait_deadline(reinterpret_cast<event_t>(&st->awakeEvent), THREAD_UNINT, deadline);
        IOLockUnlock(st->lock);
        thread_block(THREAD_CONTINUE_NULL);
        IOLockLock(st->lock);
    }
    int err = st->state == SHENG_DISP_STATE_FAULTED ? EIO : st->still ? 0 : ETIMEDOUT;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (!err && (st->rate.step != kRateIdle || st->rate.set != kBase || st->shut)) err = EIO;
#endif
    IOLockUnlock(st->lock);
    return err;
}

// Panel on again, whatever macOS asked for before the sleep. Does not wait.
extern "C" void wuji_display_wake(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !st->workerStarted) return;
    IOLockLock(st->lock);
    st->inSystemSleep = false;
    st->wantOff = false;
    st->offRequestedAt = 0;
    __atomic_store_n(&st->held, false, __ATOMIC_SEQ_CST);
    turnLocked(st);
    st->still = false;
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    IOLockUnlock(st->lock);
    wuji_display_frame();              // a panel that never went off has its transfers again
}
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// The panel has been lit since, and the pictures go again. It may be dark once more because macOS wanted that, or FAULTED because it did not go off:
// neither is a panel that does not light.
extern "C" bool wuji_display_shown(void) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return false;
    IOLockLock(st->lock);
    const bool lit = !st->held && !st->frozen && !__atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE);
    IOLockUnlock(st->lock);
    return lit;
}

// kern.wuji_panel_hz. Tries a rate, or measures 120 Hz; the answer comes in the text. 0; EINVAL: not one of the panel's; ENOTSUP: wuji-rates does
// not allow it; ENXIO: no panel to switch on this boot, or its survey did not end; EIO: the panel has failed; EAGAIN: it is off or going off; EBUSY: an external display is on.
// The same rate again while it is tried changes nothing, its end least of all. 120 also ends the one that System Settings has chosen.
extern "C" int wuji_panel_rate(uint32_t hz) {
    const RateRow *row = rateRow(hz);
    if (!row) return EINVAL;
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !st->workerStarted) return ENXIO;
    if (row != kRates && !(st->rate.allowed & row->bit)) return ENOTSUP;
    if (row != kRates && wuji_dpout_busy()) return EBUSY;
    int err = 0;
    IOLockLock(st->lock);
    Rate &r = st->rate;
    const uint32_t survey = __atomic_load_n(&wuji_dpu_survey, __ATOMIC_ACQUIRE);
    if (r.dead || st->state == SHENG_DISP_STATE_FAULTED || __atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE)) err = EIO;
    else if (st->mode < SHENG_DISP_MODE_SOFT || !dsiReady() || !survey || survey == 3u) err = ENXIO;
    else if (st->state != SHENG_DISP_STATE_AWAKE || st->wantOff || st->inSystemSleep || st->held) err = EAGAIN;
    else {
        if (hz == kBase) r.keep = kBase;
        if (r.want != hz || (r.step == kRateIdle && r.id == r.doing)) {
            r.want = hz;
            ++r.id;
            thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
        }
    }
    IOLockUnlock(st->lock);
    return err;
}
// GopFramebuffer, for the display's modes: the panel's rates by their place in kRates, 0: not one that System Settings may offer. The same all through a boot.
extern "C" unsigned native_legacy_panel_rate(unsigned index) {
    uint32_t allowed = 0;
    (void)PE_parse_boot_argn(DC("wuji-rates"), &allowed, sizeof allowed);
    return index < sizeof kRates / sizeof *kRates && (allowed & kOffered) && (allowed & kRates[index].bit) ? kRates[index].hz : 0;
}
// GopFramebuffer, inside the display's gate: macOS's mode has this rate from now on. The panel follows on this file's thread, once it is lit and the survey
// is over. Nobody waits for the gate with st->lock held (every frame takes the two in this order as well).
extern "C" void native_legacy_panel_run(unsigned hz) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock || !rateRow(hz)) return;
    IOLockLock(st->lock);
    Rate &r = st->rate;
    r.keep = hz;
    r.want = 0;
    ++r.id;
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    IOLockUnlock(st->lock);
}
extern "C" size_t wuji_panel_rate_text(char *text, size_t size) {
    StandbyState *st = __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
    if (!st || !st->lock) return 0;
    IOLockLock(st->lock);
    const Rate r = st->rate;
    const bool cycle = st->cycle;
    IOLockUnlock(st->lock);
    const uint32_t fps = r.ms ? (uint32_t)((uint64_t)r.frames * 10000u / r.ms) : 0u;
    const bool ends = r.step == kRateFirst || r.step == kRateLong || r.step == kRateHeld;
    int n = snprintf(text, size, DC("want=%u sent=%u good=%u panel=%u step=%s try=%u why=%s at=%u fps=%u.%u frames=%u te=%u ms=%u left=%u id=%u/%u lost=%u rates=%u"),
                           r.want ? r.want : r.keep, r.set, r.good, r.panel, cycle ? DC("cycle") : rateStepText(r.step), r.hz, rateWhyText(r.why), r.at, fps / 10u, fps % 10u, r.frames, r.te, r.ms,
                           ends && r.hz != kBase ? msUntil(r.until) / 1000u : 0u, r.doing, r.id, r.lost, r.allowed | 1u);
    const uint32_t mdp = wuji_mdp_state();      // MHz, a vote for the voltage, the last error
    if (mdp && n > 0 && (size_t)n < size) n += snprintf(text + n, size - (size_t)n, DC(" mdp=%u/%u/%u"), mdp & 0xffffu, mdp >> 16 & 1u, mdp >> 24);
    return n > 0 && (size_t)n < size ? (size_t)n + 1u : 0;
}
#endif
