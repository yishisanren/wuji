// SPDX-License-Identifier: BSD-2-Clause-Patent
// macOS: the external display's output. WujiDpHw.h has the registers, WujiExtDisplay.cpp the display macOS sees, WujiPmicGlink.cpp the plug,
// WujiRedriver.c the lanes' amplifier; here is who does what when.
//
// Boot-arg wuji-dp=2 makes kern.wuji_dpout (root) and nothing else: no thread, no mapping, no register before the first write.
//   1   read the redriver's registers                         2   two lanes: PHY up, the PLL locks at four rates, everything back
//   3   the two pictures' memory: whose it is, a few pages written and read back
//   4   reserve: once the computer's cable is out and a monitor is in, up to the controller's own test pattern for 5 s
//   5   reserve: the same, then colour bars from both pages, then macOS' desktop; again at every plug
//   24  reserve: once the cable is out, 2 with four lanes (it resets what USB 3 has in the PHY)
//   10  the redriver's last reading (1) may be written over: somebody has looked at it
//   0   end what is under way, the normal way back
// 1 to 3 answer when they are through. 4 needs 1 and 2, 5 needs 3 too. A reading tells the state, the levels passed and the first error.
//
// A reservation arms a reset (BR_GUARD_DPOUT) before it touches anything, and keeps it until the computer is back on the serial port: the cable is
// out meanwhile and nobody could help. If nobody comes, it ends before the hardware was touched, and the reset is taken back. If something did
// not stop (sealed), the reset is left to come: a minute after the computer is back, or at the end of a level's own minute.
//
// USB may use the same port at the same time, as host of what else is on a dock. Only while the PHY and the redriver are switched over is the port
// ours alone (wuji_port0_take).
//
// One thread owns the hardware (gOut.out). `flip` is for the few registers of the running scanout the display's workloop uses: they are only there
// while `scanning`. `lock` is for everything asked and told. Neither is held while the other is taken, nor while anything is waited for.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include "WujiLog.h"
#include "BootResetCore.h"
#include "WujiDp.h"
#include "WujiDpHw.h"
#include "WujiExtDisplayCore.h"
#include "WujiPmicGlink.h"
#include "WujiRedriver.h"
#include "WujiUsb.h"

SYSCTL_DECL(_kern);
extern "C" {
vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, uint32_t);
int boot_reset_guard(unsigned, uint32_t);                             // BootReset.c
uint32_t boot_reset_guard_left(unsigned);
uint32_t boot_log_ask(void) __attribute__((weak_import));             // BootLog.c
int boot_log_landed(uint32_t) __attribute__((weak_import));
boolean_t pmap_valid_page(ppnum_t);                                   // also memory adopted from below the span
bool wuji_dpu_ready(void) __attribute__((weak_import));               // WujiDpu.c, which is not in a build without the GPU's firmware
extern volatile uint32_t wuji_sleep_hold __attribute__((weak_import)); // WujiSleep.h, once it is there: a round of the machine's sleep is on
}
// A monitor lights up whenever it is plugged in, without a reservation, a guard or a level before it. For when all of them have passed.
#ifndef WUJI_DP_AUTO
#define WUJI_DP_AUTO 0
#endif

namespace {
using namespace wuji_dp;
enum : uint32_t {
    kPlugS = 300, kLevelsS = 60, kDeskS = 600, kBackS = 120,       // of a reservation: until the plug, for the levels, the desktop, the computer's return
    kSealedS = 60,                                                 // for the log to get out, then the reset
    kPortMs = 500,
    kSteadyMs = 300,                                               // a plug counts once it has been the same for so long
    kPatternMs = 5000, kBarsMs = 3000,
    kWatchMs = 100, kStuckMs = 200, kLinkMs = 1000,
    kRelights = 3,
};
// The boot loader's splash memory, 0xfc800000 to 0xff300000 in the device tree: the built-in display's picture, then nothing.
enum : uint32_t {kSplash = 0xfc800000, kHead = 0xfa0000, kTail = kSplash + kHead, kTailBytes = 0xff300000 - kTail};
enum : uint32_t {L1 = 1, L2a = 2, L2b = 4, L3 = 8, L4 = 16, L5 = 32};

const struct {uint32_t at, bytes;} kWindow[Wins] = {{0x00139000, 0x1000}, {0x00150000, 0x1000}, {0x00127000, 0x1000}, {0x01fd5000, 0x1000}, {0x09ba2000, 0x10000},
                                                    {0x088e8000, 0x4000}, {0x09ad2000, 0x4000}, {0x09800000, 0x190000}};
struct Told {                                    // for the reader
    const char *state, *error;
    uint32_t detail[3], passed;
    uint8_t redriver[REDRIVER_REGS];
    bool sampled;
    uint8_t pins, lanes, reversed;
    char maker[4], name[16];
    uint16_t product;
    uint32_t modes, pll, wrong;                  // pll: rates locked, two lanes in bits 0-3, four in 4-7
    uint32_t width, height, mhz, bytes, khz, streamLanes, tps, swing, pre;
    uint32_t underruns, relights, plugs;
};
struct Flag {                                    // changed under the lock, read without it too
    bool is;
    operator bool() const { return __atomic_load_n(&is, __ATOMIC_ACQUIRE); }
    void operator=(bool to) { __atomic_store_n(&is, to, __ATOMIC_RELEASE); }
    Flag &operator=(const Flag &) = delete;
};
struct Dpout {
    IOLock *lock, *flip;
    // Under lock.
    bool threaded, answered, accepted;
    bool parked;                                 // a reservation is through but for the computer's return
    Flag working, cancel, quiet, busy, sealed;
    uint32_t ask, modeAsked;                     // modeAsked: the index and 1
    int result;
    uint8_t sample[REDRIVER_REGS];
    Told told;
    // Under flip.
    bool scanning, flying;
    unsigned page;                               // on show, or on its way
    uint64_t flown;
    uint32_t copyUs;                             // the longest copy of a picture to its page; read without it
    // The thread's.
    vm_offset_t window[Wins], tail;
    Out out;
    uint32_t marks;
    bool reserved;                               // this run is one: it has a time to end
    const char *doing;                           // for the log
    struct wuji_dp_link link;                    // the connection begun with
    bool linked, amplified;
    uint8_t was[REDRIVER_REGS];
    uint32_t pageBytes, underruns;
    DpTimingMode mode[2];
    struct ext_mode shown[2];
    unsigned modes;
    uint32_t row[2560];
};
Dpout *gOut;                                     // set once, before the sysctl is there

uint64_t nowMs() {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000;
}
template <typename F> void told(F change) { IOLockLock(gOut->lock); change(gOut->told); IOLockUnlock(gOut->lock); }
void state(const char *s) { told([s](Told &t) { t.state = s; }); }
// Waits, unless somebody wants something of the thread.
void rest(uint32_t ms) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
    IOLockLock(gOut->lock);
    if (!gOut->cancel && !gOut->quiet) (void)IOLockSleepDeadline(gOut->lock, &gOut->ask, deadline, THREAD_UNINT);
    IOLockUnlock(gOut->lock);
}
bool sameLink(const struct wuji_dp_link &a, const struct wuji_dp_link &b) {   // the interrupts count as generations too
    return a.hpd && b.hpd && a.pins == b.pins && a.orientation == b.orientation && a.generation - a.interrupts == b.generation - b.interrupts;
}
bool here() {                                    // the monitor begun with is still the one
    struct wuji_dp_link now;
    return !gOut->linked || (!wuji_dp_link(&now) && sameLink(now, gOut->link));
}
bool landed() {                                  // everything logged so far is on the disk
    if (!&boot_log_ask || !&boot_log_landed) return false;
    const uint32_t ask = boot_log_ask();
    for (unsigned ms = 0; ms < 1200 && !boot_log_landed(ask); ms += 20) IOSleep(20);
    return boot_log_landed(ask);
}
}  // namespace

namespace wuji_dp {
#ifdef __arm64__
__attribute__((noinline)) uint32_t rd(Win w, uint32_t off) {   // plain loads and stores of a register: the hypervisor takes no other
    uint32_t v;
    __asm__ volatile("ldr %w0, [%1]\n\tdsb ld" : "=r"(v) : "r"(gOut->window[w] + off) : "memory");
    return v;
}
__attribute__((noinline)) void wr(Win w, uint32_t off, uint32_t v) {
    __asm__ volatile("" : "+r"(v));
    __asm__ volatile("dsb st\n\tstr %w0, [%1]\n\tdsb sy" : : "r"(v), "r"(gOut->window[w] + off) : "memory");
}
#endif
void pause(uint32_t us) { if (us >= 1000) IOSleep((us + 999) / 1000); else IODelay(us); }
bool stay(void) { return !gOut->cancel && !gOut->quiet && here(); }
bool mark(Mark m) {
    static const char *const next[Marks] = {"the PHY at 0x88e8000", "the DP controller at 0x9ad2000", "the link clock's source to the PLL", "INTF_0 at 0x998e000"};
    if (gOut->marks >> m & 1) return true;
    WUJI_LOG("wuji dp: out: next: %s, the first time in this run\n", next[m]);
    if (!landed()) return false;
    gOut->marks |= 1u << m;
    return stay();
}
}  // namespace wuji_dp

namespace {
// ---- the display's power ----
// Under our lock: the sleep sets its word first and asks wuji_dpout_busy() then, so one of the two sees the other.
bool machineSleeps() { return &wuji_sleep_hold && __atomic_load_n(&wuji_sleep_hold, __ATOMIC_SEQ_CST); }
// From here to letGo() the standby waits for us.
bool take() {
    IOLockLock(gOut->lock);
    const bool may = !gOut->quiet && !gOut->cancel && !gOut->sealed && !machineSleeps();
    if (may) gOut->busy = true;
    IOLockUnlock(gOut->lock);
    if (may && wuji_display_on()) return true;
    if (may) {
        IOLockLock(gOut->lock);
        gOut->busy = false;
        IOLockWakeup(gOut->lock, &gOut->busy, false);
        IOLockUnlock(gOut->lock);
    }
    return false;
}
void letGo() {
    IOLockLock(gOut->lock);
    gOut->sealed = gOut->sealed || gOut->out.stuck;
    gOut->busy = bool(gOut->sealed);             // for good: the clocks stay on and the machine awake
    IOLockWakeup(gOut->lock, &gOut->busy, false);
    IOLockUnlock(gOut->lock);
}
int windows() {
    for (unsigned w = 0; w < Wins; ++w)
        if (!gOut->window[w] && !(gOut->window[w] = ml_io_map_unmappable(kWindow[w].at, kWindow[w].bytes, 7 /* VM_WIMG_IO */))) return ENOMEM;
    return 0;
}
void fresh() { bzero(&gOut->out, sizeof gOut->out); }

// ---- the pictures ----
// Aligned stores of 8 bytes: stage 2 may make this memory Device (WujiCarve.h). Three bytes a pixel: blue, green, red.
void paintRow(volatile uint64_t *to, const uint32_t *from, uint32_t width, uint32_t bytes) {
    if (bytes == 4) {
        for (uint32_t x = 0; x < width; x += 2) *to++ = from[x] | static_cast<uint64_t>(from[x + 1]) << 32;
        return;
    }
    for (uint32_t x = 0; x < width; x += 8, to += 3) {
        uint64_t p[8];
        for (unsigned i = 0; i < 8; ++i) p[i] = from[x + i] & 0xffffff;
        to[0] = p[0] | p[1] << 24 | p[2] << 48;
        to[1] = p[2] >> 16 | p[3] << 8 | p[4] << 32 | p[5] << 56;
        to[2] = p[5] >> 8 | p[6] << 16 | p[7] << 40;
    }
}
void drained() {
#ifdef __arm64__
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}
uint32_t pageAt(unsigned page) { return kTail + page * gOut->pageBytes; }
volatile uint64_t *pageRow(unsigned page, uint32_t y) {
    const Out &o = gOut->out;
    return reinterpret_cast<volatile uint64_t *>(gOut->tail + page * static_cast<vm_offset_t>(gOut->pageBytes) + static_cast<vm_offset_t>(y) * o.mode.hdisplay * o.bytes);
}
enum Picture {Black, Bars, BarsBack};            // eight bars over a grey ramp in a white frame; the other way round on the second page
void paint(unsigned page, Picture what) {
    static const uint32_t bars[8] = {0xffffffff, 0xffffff00, 0xff00ffff, 0xff00ff00, 0xffff00ff, 0xffff0000, 0xff0000ff, 0xff000000};
    const uint32_t w = gOut->out.mode.hdisplay, h = gOut->out.mode.vdisplay;
    uint32_t *row = gOut->row;
    for (uint32_t y = 0; y < h; ++y) {
        const bool top = y < h * 3 / 4;
        if (!y || y == 8 || y == h * 3 / 4 || y == h - 8) for (uint32_t x = 0; x < w; ++x) {
            const uint32_t from = what == BarsBack ? w - 1 - x : x, grey = from * 255 / (w - 1);
            row[x] = what == Black ? 0xff000000 : x < 8 || y < 8 || x >= w - 8 || y >= h - 8 ? 0xffffffff : top ? bars[from * 8 / w] : 0xff000000 | grey * 0x10101;
        }
        paintRow(pageRow(page, y), row, w, gOut->out.bytes);
    }
    drained();
}
// Level 3. Whether the memory behind the built-in display's picture is nobody's, as the device tree says, then a few pages of it written.
int memory() {
    PE_Video video = {};
    if (PE_current_console(&video)) return ENXIO;
    const uint64_t at = video.v_baseAddr, bytes = static_cast<uint64_t>(video.v_rowBytes) * video.v_height;
    unsigned managed = 0;
    for (uint64_t a = kTail; a < static_cast<uint64_t>(kTail) + kTailBytes; a += PAGE_SIZE) managed += pmap_valid_page(static_cast<ppnum_t>(a >> PAGE_SHIFT)) != 0;
    uint32_t outside = 0;                        // VIG_0 and 1, both rectangles, what they are told to fetch and what they do
    for (unsigned i = 0; i < 8; ++i) {
        const uint32_t fetched = rd(Mdss, Out::Vig0 + (i & 1) * 0x9000 + 0x1000 + (i >> 1 & 1) * 0x2000 + (i >> 2 ? 0x64 : 0x4c));
        outside += fetched && (fetched < kSplash || fetched >= kTail);
    }
    const bool tables = &wuji_dpu_ready && wuji_dpu_ready();
    WUJI_LOG("wuji dp: out: picture memory %#x, %u bytes, behind the built-in display's (%#llx, %#llx bytes): %u pages xnu's, %u fetches elsewhere, SMMU %s\n", kTail, kTailBytes,
             static_cast<unsigned long long>(at), static_cast<unsigned long long>(bytes), managed, outside, tables ? "with our tables" : "as the boot loader left it");
    if (at != kSplash || bytes != kHead || managed || outside || tables) return EPERM;
    if (!landed()) return EIO;
    if (!gOut->tail && !(gOut->tail = ml_io_map_unmappable(kTail, kTailBytes, 6 /* VM_WIMG_WCOMB */))) return ENOMEM;
    const uint32_t words = 512;
    uint64_t *kept = static_cast<uint64_t *>(IOMallocData(words * 8));
    if (!kept) return ENOMEM;
    unsigned wrong = 0;
    for (uint32_t off = 0; off < kTailBytes; off += kTailBytes / 2 - 4096 / 2) {
        volatile uint64_t *p = reinterpret_cast<volatile uint64_t *>(gOut->tail + off);
        for (uint32_t i = 0; i < words; ++i) kept[i] = p[i];
        for (uint32_t i = 0; i < words; ++i) p[i] = (kTail + off + i) * 0x9e3779b97f4a7c15ull;
        drained();
        for (uint32_t i = 0; i < words; ++i) wrong += p[i] != (kTail + off + i) * 0x9e3779b97f4a7c15ull;
        for (uint32_t i = 0; i < words; ++i) p[i] = kept[i];
        drained();
        for (uint32_t i = 0; i < words; ++i) wrong += p[i] != kept[i];
    }
    IOFreeData(kept, words * 8);
    if (wrong) WUJI_LOG("wuji dp: out: picture memory: %u words of three pages read back wrong\n", wrong);
    return wrong ? EIO : 0;
}

// ---- the scanout, for the display's workloop ----
bool flippedLocked() {
    if (gOut->flying && gOut->out.flipped()) gOut->flying = false;
    return !gOut->flying;
}
void showLocked(unsigned page) {
    gOut->out.flip(pageAt(page));
    gOut->page = page;
    gOut->flying = true;
    gOut->flown = nowMs();
}
void scan(bool on) {
    IOLockLock(gOut->flip);
    gOut->scanning = on;
    IOLockUnlock(gOut->flip);
}

// ---- the levels ----
// The hardware back as it was. false: not all of it is.
bool down() {
    Out &o = gOut->out;
    o.quietOff();
    if ((o.stages || gOut->amplified) && !o.stuck) {
        for (bool said = false; wuji_port0_take(kPortMs); said = true) if (!said) WUJI_LOG("wuji dp: out: the PHY goes back once USB is through with the port\n");
        o.phyOff();
        if (gOut->amplified && !o.stuck) {
            const int error = wuji_redriver_back(gOut->was);
            if (error) WUJI_LOG("wuji dp: out: the redriver is NOT as it was: error %d\n", error);
            gOut->amplified = error;             // lead() tries again
        }
        wuji_port0_give();
    }
    if (o.stuck) WUJI_LOG("wuji dp: out: NOT ALL STOPPED, nothing is touched any more in this boot: %s (%x %x %x)\n", o.why, o.detail[0], o.detail[1], o.detail[2]);
    if (o.wrong) WUJI_LOG("wuji dp: out: %u registers are not as they were, the first: window %u + %#x is %08x, was %08x\n", o.wrong, o.wrongAt >> 24, o.wrongAt & 0xffffff, o.wrongIs, o.wrongWas);
    told([&](Told &t) { t.wrong += o.wrong; });
    letGo();
    return !o.stuck && !o.wrong && !gOut->amplified;
}
void failed(const char *level) {
    const Out &o = gOut->out;
    const char *why = o.why ? o.why : "not all as it was";
    WUJI_LOG("wuji dp: out: level %s: FAILED: %s (%x %x %x)\n", level, why, o.detail[0], o.detail[1], o.detail[2]);
    told([&](Told &t) { t.error = why; memcpy(t.detail, o.detail, sizeof t.detail); });
}
// The port, then the display's power. What is in the way, or nothing.
const char *enter() {
    if (wuji_port0_take(kPortMs)) return "USB is switching the port over";
    if (take()) return nullptr;
    wuji_port0_give();
    return "dark, as the built-in screen";
}
// With the port: four lanes reset the PHY's part that USB 3 shares.
bool phy(bool four, bool reversed) {
    if (four) wuji_usb_pipe_utmi();
    return gOut->out.phyOn(four, reversed);
}
int lanes(bool four, bool reversed) {
    fresh();
    if (const int error = windows()) return error;
    if (enter()) return EAGAIN;
    Out &o = gOut->out;
    const uint8_t n = four ? 4 : 2;
    bool good = phy(four, reversed);
    wuji_port0_give();
    good = good && o.controllerOn() && o.begin();
    for (int rate = 0; good && rate < 4; ++rate) {
        if (rate) o.pllOff();
        good = o.pllOn(rate, n) && o.linkClocksOn();
        if (good) {
            WUJI_LOG("wuji dp: out: %u lanes at %u Mbit/s: PLL locked, link clock runs from it\n", n, kDpPllRates[rate].linkKhz / 100);
            told([=](Told &t) { t.pll |= 1u << rate << (four ? 4 : 0); });
            o.undo(2);
            o.linkClocks = false;
            good = !o.stuck;
        }
    }
    const char *level = four ? "2b" : "2a";
    const uint32_t bit = four ? L2b : L2a;
    const bool dark = !good && gOut->quiet, undone = down();
    if (dark && undone) return EAGAIN;           // the screen went off: no verdict
    good = good && undone;
    told([=](Told &t) { t.passed = good ? t.passed | bit : t.passed & ~bit; });
    if (!good) failed(level);
    else WUJI_LOG("wuji dp: out: level %s: good, all registers as they were\n", level);
    return good ? 0 : EIO;
}
int sample() {
    uint8_t r[REDRIVER_REGS] = {};
    WUJI_LOG("wuji dp: out: next: i2c@a94000, the redriver 0x1c\n");
    if (!landed()) return EIO;
    const int error = wuji_redriver_read(r);
    if (error) { WUJI_LOG("wuji dp: out: level 1: FAILED: redriver: error %d (%s)\n", error, error == EBUSY ? "bus in use" : error == ENXIO ? "lines low, no power?" :
                          error == ENOENT ? "no answer at 0x1c" : error == ETIMEDOUT ? "a chip holds the clock" : "bus"); told([](Told &t) { t.passed &= ~L1; }); return error; }
    const int known = wuji_redriver_known(r, nullptr);
    WUJI_LOG("wuji dp: out: level 1: good: redriver 00: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x 17: %02x 18: %02x %02x %02x %02x %02x %02x %02x %02x: %s\n", r[0], r[1], r[2], r[3], r[4],
             r[5], r[6], r[7], r[8], r[9], r[0x17], r[0x18], r[0x19], r[0x1a], r[0x1b], r[0x1c], r[0x1d], r[0x1e], r[0x1f], known ? "tuned as by Android" : "NOT known, kern.wuji_dpout=10 lets it be written over");
    IOLockLock(gOut->lock);
    memcpy(gOut->sample, r, sizeof r);
    gOut->accepted = false;
    memcpy(gOut->told.redriver, r, sizeof r);
    gOut->told.sampled = true;
    gOut->told.passed |= L1;
    IOLockUnlock(gOut->lock);
    return 0;
}
int picture() {
    fresh();
    if (const int error = windows()) return error;
    if (!take()) return EAGAIN;
    const int error = gOut->out.displayOn() ? memory() : EAGAIN;
    letGo();
    told([error](Told &t) { if (error) t.passed &= ~L3; else t.passed |= L3; });
    if (error) WUJI_LOG("wuji dp: out: level 3: FAILED: error %d\n", error);
    else WUJI_LOG("wuji dp: out: level 3: good\n");
    return error;
}

// ---- a monitor ----
enum End {Failed, Lost, Gone, Cancelled, Dark, Mode, TakenOut, TimeUp, Shown};
End whyNot() { return gOut->cancel ? Cancelled : gOut->quiet ? Dark : here() ? Failed : Gone; }
// The rest of a reservation is the computer's, to come back.
bool timeUp() { return gOut->reserved && boot_reset_guard_left(BR_GUARD_DPOUT) < kBackS; }

// Holds a picture for so long and looks after the link meanwhile.
bool hold(uint32_t ms) {
    for (const uint64_t until = nowMs() + ms; nowMs() < until; ) {
        rest(500);
        if (!stay() || !gOut->out.linkGood()) return false;
    }
    return true;
}
void readMonitor() {
    Out &o = gOut->out;
    gOut->modes = o.modes(gOut->mode, kDpPllRates[o.fastest()].bwCode, o.mostLanes(), kTailBytes);
    for (unsigned i = 0; i < gOut->modes; ++i) {
        const DpTimingMode &m = gOut->mode[i];
        struct ext_mode &e = gOut->shown[i];
        bzero(&e, sizeof e);
        e.w = m.hdisplay; e.hfront = m.hfp; e.hsync = m.hsync; e.hback = m.hbp;
        e.h = m.vdisplay; e.vfront = m.vfp; e.vsync = m.vsync; e.vback = m.vbp;
        e.clock = m.pclkKhz * 1000;
        e.cmw = o.edidRaw[21] ? o.edidRaw[21] : 60;    // a projector says 0
        e.cmh = o.edidRaw[22] ? o.edidRaw[22] : 34;
        e.product = o.edid.productCode;
        strlcpy(e.name, o.edid.name[0] ? o.edid.name : "Display", sizeof e.name);
    }
    WUJI_LOG("wuji dp: out: monitor %s %04x '%s', DPCD %x.%x, %u lanes of %u at most %u Mbit/s, %u modes of %u usable\n", o.edid.mfg, o.edid.productCode, o.edid.name, o.dpcd.rev >> 4, o.dpcd.rev & 15,
             o.mostLanes(), o.dpcd.maxLanes, kDpPllRates[o.fastest()].linkKhz / 100, gOut->modes, o.edid.modeCount);
    told([&](Told &t) {
        memcpy(t.maker, o.edid.mfg, sizeof t.maker);
        memcpy(t.name, o.edid.name, sizeof t.name);
        t.product = o.edid.productCode;
        t.modes = gOut->modes;
    });
}
// The PHY and the redriver turned to the monitor, with the port.
bool lead() {
    Out &o = gOut->out;
    const struct wuji_dp_link &l = gOut->link;
    const bool four = l.lanes == 4;
    if (gOut->amplified && wuji_redriver_back(gOut->was)) return o.fail("the redriver does not go back");
    gOut->amplified = false;
    uint8_t known[REDRIVER_REGS];
    IOLockLock(gOut->lock);
    const bool accepted = gOut->accepted;
    memcpy(known, gOut->sample, sizeof known);
    IOLockUnlock(gOut->lock);
    if (!phy(four, l.orientation)) return false;
    if (const int error = wuji_redriver_display(four, l.orientation, accepted ? known : nullptr, gOut->was))
        return o.fail(error == EPERM ? "the redriver has registers nobody has looked at" : "redriver", static_cast<uint32_t>(error));
    return gOut->amplified = true;
}
// From nothing to the test pattern (4) and on to the display controller's picture (5). `first`: with the levels' pictures and their verdicts.
// Gives the port back.
bool light(uint32_t level, unsigned index, bool first) {
    Out &o = gOut->out;
    gOut->doing = first ? "4" : "5, again";
    state("lighting up");
    const bool led = lead();
    wuji_port0_give();
    if (!led || !o.controllerOn() || !o.identify()) return false;
    readMonitor();
    if (index >= gOut->modes) return o.fail("no mode for it", o.edid.modeCount, index);
    const DpTimingMode &m = gOut->mode[index];
    if (!o.train(pickMinRateIdxForMode(m.pclkKhz, o.fastest(), o.mostLanes()), o.fastest(), o.mostLanes())) return false;
    // A link that came down in training carries less.
    if (!o.usable(m, kDpPllRates[o.rate].bwCode, o.lanes, kTailBytes)) return o.fail("the link is too slow for the mode", static_cast<uint32_t>(o.rate) << 8 | o.lanes, m.pclkKhz);
    if (!o.stream(m)) return false;
    WUJI_LOG("wuji dp: out: %ux%u at %u.%03u Hz over %u lanes at %u Mbit/s, TPS%u, swing %u, pre-emphasis %u, try %u\n", m.hdisplay, m.vdisplay, m.vrefreshMhz / 1000, m.vrefreshMhz % 1000, o.lanes,
             kDpPllRates[o.rate].linkKhz / 100, o.tps, o.swing, o.pre, o.tries);
    told([&](Told &t) {
        t.width = m.hdisplay; t.height = m.vdisplay; t.mhz = m.vrefreshMhz;
        t.khz = kDpPllRates[o.rate].linkKhz; t.streamLanes = o.lanes; t.tps = o.tps; t.swing = o.swing; t.pre = o.pre;
    });
    if (first) {
        state("level 4: test pattern");
        if (!hold(kPatternMs)) return false;
        WUJI_LOG("wuji dp: out: level 4: good: the controller's test pattern was on for %u s, the link held\n", kPatternMs / 1000);
        told([](Told &t) { t.passed |= L4; });
    }
    if (level == 4) return true;

    if (first) gOut->doing = "5";
    if (!landed()) return o.fail("log");
    o.bytes = Out::pixelBytes(m, kTailBytes);
    gOut->pageBytes = (static_cast<uint32_t>(m.hdisplay) * m.vdisplay * o.bytes + 4095) & ~4095u;
    paint(0, first ? Bars : Black);
    paint(1, first ? BarsBack : Black);
    gOut->page = 0;
    gOut->flying = false;
    gOut->underruns = 0;
    const bool on = o.pipeOn(pageAt(0), o.bytes);
    if (o.unflushed) WUJI_LOG("wuji dp: out: CTL_1 had not taken the last stop yet: flush %#x\n", o.unflushed);
    if (!on) return false;
    (void)o.underrun();                          // of the start
    if (!first) return true;
    state("level 5: colour bars");
    for (unsigned page = 1; page < 3; ++page) {  // 3 s of the first page, 3 s of the second one, then the first in black
        const uint32_t from = rd(Mdss, Out::Intf0 + Out::IntfFrame);
        if (!hold(kBarsMs)) return false;
        const uint32_t frames = rd(Mdss, Out::Intf0 + Out::IntfFrame) - from;
        if (o.underrun()) return o.fail("underrun", page);
        if (frames < kBarsMs * 50 / 1000) return o.fail("too few frames", frames);
        if (page == 2) paint(0, Black);
        showLocked(page & 1);                    // nobody else is there yet
        for (unsigned ms = 0; ms < kStuckMs && !flippedLocked(); ++ms) IOSleep(1);
        if (gOut->flying) return o.fail("the flip is not taken", page);
    }
    WUJI_LOG("wuji dp: out: level 5: good: bars from both pages, %u bytes a pixel, no underrun\n", o.bytes);
    told([&](Told &t) { t.passed |= L5; t.bytes = o.bytes; });
    return true;
}
// The desktop is on. Everything that can end it.
End watch() {
    Out &o = gOut->out;
    uint32_t heard = gOut->link.interrupts, frame = rd(Mdss, Out::Intf0 + Out::IntfFrame);
    uint64_t moved = nowMs(), asked = moved;
    unsigned bad = 0;
    for (;;) {
        rest(kWatchMs);
        if (!stay()) return whyNot();
        if (!wuji_extdisp_plugged()) return TakenOut;
        if (timeUp()) return TimeUp;
        IOLockLock(gOut->lock);
        const bool other = gOut->modeAsked;
        IOLockUnlock(gOut->lock);
        if (other) return Mode;

        const uint64_t now = nowMs();
        IOLockLock(gOut->flip);
        const uint32_t f = rd(Mdss, Out::Intf0 + Out::IntfFrame);
        const bool pending = !flippedLocked() && now - gOut->flown > kStuckMs, under = o.underrun();
        IOLockUnlock(gOut->flip);
        if (f != frame) { frame = f; moved = now; }
        if (pending || now - moved > kStuckMs) { o.why = nullptr; o.fail(pending ? "a flip is not taken" : "no frames", f); return Failed; }
        if (under && ++gOut->underruns <= 3) WUJI_LOG("wuji dp: out: underrun %u\n", gOut->underruns);
        if (under) told([](Told &t) { ++t.underruns; });

        struct wuji_dp_link l;
        if (wuji_dp_link(&l) || (l.interrupts == heard && now - asked < kLinkMs)) continue;   // unplugged: the next round says so
        heard = l.interrupts;
        asked = now;
        o.why = nullptr;
        if (o.linkGood()) bad = 0;
        else if (++bad == 2) return Lost;
    }
}
int plug(unsigned index) {
    const struct wuji_ext_monitor m = {gOut->shown, gOut->modes, index, gOut->out.edidRaw, gOut->out.edidLen};
    int error = EAGAIN;
    for (unsigned i = 0; error == EAGAIN && i < 20 && stay(); ++i) if ((error = wuji_extdisp_plug(&m)) == EAGAIN) rest(250);
    if (error == ETIMEDOUT) (void)wuji_extdisp_unplug();   // it would come later, to nobody
    return error;
}
// One monitor, from its plug to its unplug, with everything in between: the screen off and on, another mode, a link that has to be trained
// again. While it is only the output that comes and goes, macOS keeps the display. first: with the levels' pictures.
int session(uint32_t level, bool first) {
    unsigned index = 0, good = 0, again = 0;     // good: the mode there was a desktop in; again: how often in a row it had to be lit anew
    bool plugged = false;
    int error = 0;
    WUJI_LOG("wuji dp: out: plug: pins %c, %u lanes, %s\n", gOut->link.pins + 'A' - 1, gOut->link.lanes, gOut->link.orientation ? "reversed" : "normal");
    told([](Told &t) { ++t.plugs; t.pins = gOut->link.pins; t.lanes = gOut->link.lanes; t.reversed = gOut->link.orientation; });
    if (gOut->link.pins < 3) {                   // A and B: other lanes, which nothing here knows
        WUJI_LOG("wuji dp: out: pins A and B are not supported\n");
        return ENOTSUP;
    }
    if ((error = windows())) return error;
    for (;;) {
        fresh();
        if (const char *why = enter()) {
            if (gOut->cancel || gOut->sealed || !here() || timeUp()) break;
            state(why);
            IOSleep(kWatchMs);
            continue;
        }
        const uint64_t from = nowMs();
        End end = Shown;
        if (!light(level, index, first)) {
            end = whyNot();
        } else if (level > 4) {
            scan(true);
            if (plugged) {
                wuji_extdisp_repaint();
            } else if ((error = plug(index))) {
                gOut->out.fail("macOS does not take the display", static_cast<uint32_t>(error));
            } else {
                plugged = true;
                first = false;
                gOut->doing = "5, later";
            }
            if (plugged) { good = index; state("desktop"); }
            end = plugged ? watch() : whyNot();
        }
        if (nowMs() - from > 10000) again = 0;
        const bool bad = end == Failed || end == Lost, keep = end == Dark || (bad && again < kRelights);
        // No picture any more, macOS told if it is to know, then the display controller stopped and everything under it.
        scan(false);
        if (plugged && !keep) { (void)wuji_extdisp_unplug(); plugged = false; }
        const bool undone = down();
        if (bad || !undone) failed(gOut->doing);
        error = bad || !undone ? EIO : 0;
        if (gOut->sealed) break;
        if (end == Dark) continue;
        if (end == Mode) {
            IOLockLock(gOut->lock);
            const uint32_t asked = gOut->modeAsked - 1;
            gOut->modeAsked = 0;
            IOLockUnlock(gOut->lock);
            if (asked < gOut->modes) index = asked;
            WUJI_LOG("wuji dp: out: macOS wants mode %u\n", index);
            continue;
        }
        if (bad && plugged) {
            ++again;
            told([](Told &t) { ++t.relights; });
            rest(500);
            continue;
        }
        if (bad && index != good) { index = good; continue; }   // the mode asked for does not work: back to the one that did
        if (end == TakenOut) WUJI_LOG("wuji dp: out: the display was taken out from above: off\n");
        if (end == TimeUp) WUJI_LOG("wuji dp: out: the reservation's time is up: off\n");
        break;
    }
    if (plugged) (void)wuji_extdisp_unplug();    // from the dark
    IOLockLock(gOut->lock);
    gOut->modeAsked = 0;                         // of this monitor, not of the next one
    IOLockUnlock(gOut->lock);
    return error;
}

// ---- reservations ----
// 1: it has us configured, 2: the serial port is open; as long as the port is the serial one at all (3), and not host of something.
bool computer(uint32_t bits) { return wuji_usb_stats[0] == 3 && (wuji_usb_stats[5] & bits) == bits; }
void answer(int result) {
    IOLockLock(gOut->lock);
    gOut->result = result;
    gOut->answered = true;
    IOLockWakeup(gOut->lock, &gOut->result, false);
    IOLockUnlock(gOut->lock);
}
// A plug as it has been for a while, or none.
bool plugIn(struct wuji_dp_link *seen, uint64_t *since) {
    struct wuji_dp_link l;
    if (wuji_dp_link(&l) || !l.hpd) { *since = 0; return false; }
    if (!*since || !sameLink(l, *seen)) { *seen = l; *since = nowMs(); return false; }
    *seen = l;
    return nowMs() - *since >= kSteadyMs;
}
int reserve(uint32_t what) {
    int error = wuji_dp_command(1);
    if (error && error != EALREADY) return error;
    if ((error = boot_reset_guard(BR_GUARD_DPOUT, kPlugS + kLevelsS + (what == 24 ? 0 : kDeskS) + kBackS))) return error;
    gOut->reserved = true;
    WUJI_LOG("wuji dp: out: reserved up to level %u: %u s to take the computer's cable out%s; a reset is armed\n", what, kPlugS, what == 24 ? "" : " and plug the monitor in");
    state(what == 24 ? "waiting for the cable to be taken out" : "waiting for the monitor");
    answer(0);

    const uint64_t deadline = nowMs() + kPlugS * 1000;
    uint64_t since = 0, away = 0, back = 0;
    struct wuji_dp_link seen = {}, done = {};
    bool touched = false, over = false;
    error = 0;
    while (!over && !gOut->cancel && !gOut->sealed) {
        IOSleep(kWatchMs);
        const uint64_t now = nowMs();
        if (computer(1)) away = 0; else if (!away) away = now;
        const bool out = away && now - away >= kSteadyMs;
        if (computer(3)) { if (!back) back = now; } else back = 0;
        if (touched && back && now - back >= 3000) break;
        if (!touched && now > deadline) { WUJI_LOG("wuji dp: out: nobody came: the reservation is over, nothing was touched\n"); break; }
        if (timeUp()) break;
        if (!out) continue;
        if (what == 24) {
            if (now - away < 2000) continue;
            touched = true;
            gOut->linked = false;
            gOut->marks = 0;
            state("level 2b: four lanes");
            error = landed() ? lanes(true, false) : EIO;
            over = error != EAGAIN;              // after the dark
            continue;
        }
        if (!plugIn(&seen, &since) || (done.hpd && sameLink(seen, done))) continue;
        touched = true;
        gOut->link = done = seen;
        gOut->linked = true;
        gOut->marks = 0;
        IOLockLock(gOut->lock);
        const uint32_t passed = gOut->told.passed;
        IOLockUnlock(gOut->lock);
        if (seen.pins >= 3 && seen.lanes == 4 && !(passed & L2b)) {
            state("level 2b: four lanes");
            error = landed() ? lanes(true, seen.orientation) : EIO;
            if (error == EAGAIN) done.hpd = false;   // the same plug again after the dark
            if (error) continue;
        }
        error = session(what, true);
        gOut->linked = false;
        since = 0;
        WUJI_LOG("wuji dp: out: the monitor's turn is over: result %d\n", error);
        state("waiting for the next plug, or the computer's cable");
    }
    gOut->linked = false;
    if (touched) {                               // the reset stays until somebody can see how it went
        WUJI_LOG("wuji dp: out: done, result %d: the reset stays armed until the computer's serial port is back\n", error);
        state("waiting for the computer's cable");
        IOLockLock(gOut->lock);
        gOut->parked = true;
        IOLockWakeup(gOut->lock, &gOut->result, false);
        IOLockUnlock(gOut->lock);
        for (back = 0;; IOSleep(kWatchMs)) {     // or the reset comes: it is not to be taken back in its last second
            if (!computer(3)) back = 0;
            else if (!back) back = nowMs();
            else if (nowMs() - back >= 3000) break;
        }
    }
    if (gOut->sealed) {
        const int late = boot_reset_guard(BR_GUARD_DPOUT, kSealedS);
        WUJI_LOG("wuji dp: out: something did not stop: the reset comes in %u s (%d)\n", kSealedS, late);
        return error;
    }
    const int late = boot_reset_guard(BR_GUARD_DPOUT, 0);
    WUJI_LOG("wuji dp: out: the reservation is over, result %d, the reset %s\n", error, late ? "CANNOT be taken back" : "is taken back");
    return error;
}
int run(uint32_t what) {
    gOut->linked = gOut->reserved = false;
    gOut->marks = 0;
    told([](Told &t) { t.error = nullptr; });
    if (what > 3) return reserve(what);
    // The machine may stop, and the serial port with it.
    if (boot_reset_guard_left(BR_GUARD_DPOUT)) return EBUSY;
    int error = boot_reset_guard(BR_GUARD_DPOUT, 60);
    if (error) return error;
    state(what == 1 ? "level 1" : what == 2 ? "level 2a" : "level 3");
    error = what == 1 ? sample() : what == 2 ? lanes(false, false) : picture();
    if (gOut->sealed) return error;              // the reset is left to come
    const int over = boot_reset_guard(BR_GUARD_DPOUT, 0);
    return over ? over : error;
}
#if WUJI_DP_AUTO
void lightAlways() {
    struct wuji_dp_link seen = {}, done = {};
    uint64_t since = 0;
    for (int error; (error = picture()); IOSleep(1000)) if (error != EAGAIN) return;   // EAGAIN: the screen is off
    (void)wuji_dp_command(1);
    for (;;) {
        IOSleep(kWatchMs);
        if (!plugIn(&seen, &since) || (done.hpd && sameLink(seen, done))) continue;
        gOut->link = done = seen;
        gOut->linked = true;
        (void)session(5, false);
        gOut->linked = false;
        since = 0;
        state("off");
    }
}
#endif
void outThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "wuji dp out");
#if WUJI_DP_AUTO
    lightAlways();
#endif
    for (;;) {
        IOLockLock(gOut->lock);
        while (!gOut->ask) (void)IOLockSleep(gOut->lock, &gOut->ask, THREAD_UNINT);
        const uint32_t what = gOut->ask;
        gOut->ask = 0;
        IOLockUnlock(gOut->lock);
        const int error = run(what);
        IOLockLock(gOut->lock);
        if (!gOut->answered) { gOut->result = error; gOut->answered = true; }
        gOut->working = false;
        gOut->cancel = false;
        gOut->parked = false;
        gOut->modeAsked = 0;
        gOut->told.state = gOut->sealed ? "sealed: something did not stop" : "off";
        IOLockWakeup(gOut->lock, &gOut->result, false);
        IOLockUnlock(gOut->lock);
    }
}

int command(uint32_t what) {
    const uint32_t need = what == 4 ? L1 | L2a : what == 5 ? L1 | L2a | L3 : what == 24 ? L2a : 0;
    if (what > 5 && what != 10 && what != 24) return EINVAL;
    uint64_t deadline;
    clock_interval_to_deadline(what ? 60000 : 15000, NSEC_PER_MSEC, &deadline);
    IOLockLock(gOut->lock);
    int error = 0;
    if (what == 10) {
        if (gOut->told.sampled) gOut->accepted = true; else error = EPERM;
    } else if (!what) {
        if (gOut->working) gOut->cancel = true;
        IOLockWakeup(gOut->lock, &gOut->ask, false);
        while (!error && gOut->working && !gOut->parked)
            if (IOLockSleepDeadline(gOut->lock, &gOut->result, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) error = ETIMEDOUT;
    } else if (gOut->sealed) {
        error = EIO;
    } else if (gOut->working || WUJI_DP_AUTO || machineSleeps()) {
        error = EBUSY;
    } else if ((gOut->told.passed & need) != need) {
        error = EPERM;
    } else {
        gOut->working = true;
        gOut->answered = false;
        gOut->cancel = false;
        gOut->ask = what;
        if (!gOut->threaded) {
            gOut->threaded = true;
            IOLockUnlock(gOut->lock);
            thread_t t;
            const bool good = kernel_thread_start(outThread, nullptr, &t) == KERN_SUCCESS;
            if (good) thread_deallocate(t);
            IOLockLock(gOut->lock);
            if (!good) { gOut->threaded = false; gOut->working = false; gOut->ask = 0; error = ENOMEM; }
        }
        IOLockWakeup(gOut->lock, &gOut->ask, false);
        while (!error && !gOut->answered)
            if (IOLockSleepDeadline(gOut->lock, &gOut->result, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) error = ETIMEDOUT;
        if (!error) error = gOut->result;
    }
    IOLockUnlock(gOut->lock);
    return error;
}
size_t text(char *to, size_t room) {
    IOLockLock(gOut->lock);
    const Told t = gOut->told;
    const bool accepted = gOut->accepted;
    IOLockUnlock(gOut->lock);
    size_t at = 0;
    const uint32_t p = t.passed;
    auto add = [&](const char *format, auto... values) { at += static_cast<size_t>(scnprintf(to + at, room - at, format, values...)); };
    add("state=%s passed=%s%s%s%s%s%s guard=%u\n", t.state ? t.state : "off", p & L1 ? "1 " : "", p & L2a ? "2a " : "", p & L2b ? "2b " : "", p & L3 ? "3 " : "", p & L4 ? "4 " : "", p & L5 ? "5 " : "",
        boot_reset_guard_left(BR_GUARD_DPOUT));
    if (t.error) add("error=%s (%x %x %x)\n", t.error, t.detail[0], t.detail[1], t.detail[2]);
    if (t.sampled) {
        add("redriver (%s)=", wuji_redriver_known(t.redriver, nullptr) != REDRIVER_UNKNOWN ? "tuned" : accepted ? "accepted" : "NOT known");
        for (unsigned i = 0; i < REDRIVER_REGS; ++i) add("%02x%s", t.redriver[i], i == REDRIVER_REGS - 1 ? "\n" : "");
    }
    add("pll two=%x four=%x not_restored=%u\n", t.pll & 15, t.pll >> 4, t.wrong);
    if (t.plugs) add("plug=%u pins=%c lanes=%u %s\nmonitor=%s %04x '%s' modes=%u\n", t.plugs, t.pins + 'A' - 1, t.lanes, t.reversed ? "reversed" : "normal", t.maker, t.product, t.name, t.modes);
    if (t.khz) add("stream=%ux%u@%u.%03u lanes=%u mbps=%u tps=%u swing=%u pre=%u bytes=%u underruns=%u relights=%u copy_us=%u\n", t.width, t.height, t.mhz / 1000, t.mhz % 1000, t.streamLanes, t.khz / 100, t.tps, t.swing,
                   t.pre, t.bytes, t.underruns, t.relights, __atomic_load_n(&gOut->copyUs, __ATOMIC_RELAXED));
    return at + 1;
}
int handler(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    char line[768];
    if (!req->newptr) return SYSCTL_OUT(req, line, text(line, sizeof line));
    if (!req->newlen || req->newlen > 3) return EINVAL;
    bzero(line, 4);
    const int error = SYSCTL_IN(req, line, req->newlen);
    if (error) return error;
    uint32_t value = 0;
    unsigned digits = 0;
    for (; line[digits] >= '0' && line[digits] <= '9'; ++digits) value = value * 10 + static_cast<uint32_t>(line[digits] - '0');
    return !digits || line[digits] ? EINVAL : command(value);
}
struct sysctl_oid gDpoutOid;
}  // namespace

// ---- for the others ----
extern "C" int wuji_dpout_quiesce(uint32_t ms) {
    if (!gOut) return 0;
    uint64_t deadline;
    clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
    IOLockLock(gOut->lock);
    gOut->quiet = true;
    IOLockWakeup(gOut->lock, &gOut->ask, false);
    while (gOut->busy) if (IOLockSleepDeadline(gOut->lock, &gOut->busy, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) break;
    const bool stopped = !gOut->busy;
    gOut->quiet = stopped;
    IOLockUnlock(gOut->lock);
    return stopped ? 0 : ETIMEDOUT;
}
extern "C" void wuji_dpout_resume(void) {
    if (!gOut) return;
    IOLockLock(gOut->lock);
    gOut->quiet = false;
    IOLockUnlock(gOut->lock);
}
extern "C" bool wuji_dpout_busy(void) {
    if (!gOut) return false;
    IOLockLock(gOut->lock);
    const bool busy = gOut->working || gOut->busy;
    IOLockUnlock(gOut->lock);
    return busy;
}

extern "C" bool wuji_dpout_tick(struct wuji_dpout_tick *t) {
    if (!gOut) return false;
    IOLockLock(gOut->flip);
    const bool on = gOut->scanning;
    if (on) {
        const Out &o = gOut->out;
        t->free = flippedLocked();
        t->frame = rd(Mdss, Out::Intf0 + Out::IntfFrame);
        const uint32_t lines = Out::vtotal(o.mode), line = rd(Mdss, Out::Intf0 + Out::IntfLine);
        t->next_ns = (line < lines ? lines - line : lines) * o.lineNs + 150000;
    }
    IOLockUnlock(gOut->flip);
    return on;
}
extern "C" int wuji_dpout_show(const uint32_t *picture) {
    if (!gOut) return ENXIO;
    IOLockLock(gOut->flip);
    const int error = !gOut->scanning ? ENXIO : flippedLocked() ? 0 : EBUSY;
    if (!error) {
        const unsigned page = !gOut->page;
        const uint32_t w = gOut->out.mode.hdisplay, h = gOut->out.mode.vdisplay;
        const uint64_t from = mach_absolute_time();
        for (uint32_t y = 0; y < h; ++y) paintRow(pageRow(page, y), picture + static_cast<size_t>(y) * w, w, gOut->out.bytes);
        drained();
        uint64_t ns;
        absolutetime_to_nanoseconds(mach_absolute_time() - from, &ns);
        if (ns / 1000 > gOut->copyUs) __atomic_store_n(&gOut->copyUs, static_cast<uint32_t>(ns / 1000), __ATOMIC_RELAXED);
        showLocked(page);
    }
    IOLockUnlock(gOut->flip);
    return error;
}
extern "C" int wuji_dpout_mode(uint32_t index) {
    if (!gOut) return ENXIO;
    IOLockLock(gOut->lock);
    gOut->modeAsked = index + 1;
    IOLockWakeup(gOut->lock, &gOut->ask, false);
    IOLockUnlock(gOut->lock);
    return 0;
}

extern "C" void wuji_dpout_start(void) {
    if (gOut) return;
    Dpout *d = static_cast<Dpout *>(IOMallocZero(sizeof(Dpout)));
    if (!d) return;
    d->lock = IOLockAlloc();
    d->flip = IOLockAlloc();
    if (!d->lock || !d->flip) {                  // without it, as without the boot-arg
        if (d->lock) IOLockFree(d->lock);
        if (d->flip) IOLockFree(d->flip);
        IOFree(d, sizeof(Dpout));
        return;
    }
    __atomic_store_n(&gOut, d, __ATOMIC_RELEASE);   // the standby's worker may be asking already
    gDpoutOid.oid_parent = &sysctl__kern_children;
    gDpoutOid.oid_number = OID_AUTO;
    gDpoutOid.oid_kind = CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2;
    gDpoutOid.oid_name = "wuji_dpout";
    gDpoutOid.oid_handler = handler;
    gDpoutOid.oid_fmt = "A";
    gDpoutOid.oid_descr = "";
    gDpoutOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gDpoutOid);
#if WUJI_DP_AUTO
    thread_t t;
    d->threaded = kernel_thread_start(outThread, nullptr, &t) == KERN_SUCCESS;
    if (d->threaded) thread_deallocate(t);
#endif
}
