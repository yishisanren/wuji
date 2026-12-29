// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, the authors of UniXNU-baldur and those named in its package/BaldurUsb/UPSTREAM. All rights reserved.
// The primary USB controller from cold (WujiUsb.cpp, macOS): the firmware may leave the domain off or a powered but unconfigured device.
// Steps, order, times and the USB 2 PHY's table are UniXNU-baldur's BaldurUsbCore.h and BaldurUsbRails.h (13738e0a: Lenovo Y700 gen 5, the same
// SoC, controller, PHYs and repeater); S9 and S12 also this tablet's own UEFI driver, UsbConfigDxe 0x76bc to 0x77b8. Logic only: WujiUsb.cpp and
// work/t527/host include it, each with its own Io underneath.
//
// What an access needs, and what happens without it: the machine stops. The controller: its domain, clocks and reset (S8). The USB 2 PHY: its
// supplies (S2) and its reset released (S10). Before the first of them the mark for the next boot is taken away, so that a tablet that is reset
// here does not come back here by itself; wuji-next.sh sets it again once macOS has run for a while.
//
// Never written: the USB 3 PHY (the display's, WujiDpHw.h), but for off() in a test image; L1D and L3D (the storage's); GPIO 30; the SMMU.
#ifndef WUJI_USB_COLD_H
#define WUJI_USB_COLD_H
#include <stdint.h>
#include "WujiLog.h"
#ifdef __APPLE__
#define WUJI_COLD_CONST __attribute__((section("__DATA_CONST,__const")))   // the kernel's __TEXT is full (WujiLog.h)
#else
#define WUJI_COLD_CONST
#endif
#define COLD_LOG(format, ...) WUJI_LOG("wuji usb cold: " format "\n", ##__VA_ARGS__)

namespace wuji_usb_cold {
enum Win : uint8_t {Gcc, GccPhy, GccHs, Vote, Tcsr, Allowed, Pin, PinAux, Dwc, HsPhy, Wins};   // GccPhy to PinAux: read by look()
struct Place {uint32_t pa, bytes;};
constexpr Place kPlace[Wins] WUJI_COLD_CONST = {{0x00139000, 0x1000}, {0x00150000, 0x1000}, {0x00112000, 0x1000}, {0x00152000, 0x1000}, {0x01fd5000, 0x1000},
                                                {0x01fc6000, 0x1000}, {0x0f11e000, 0x1000}, {0x0f142000, 0x1000}, {0x0a600000, 0x100000},
                                                {0x088e3000, 0x1000}};
enum : uint32_t {
    Bcr = 0x00, Gdscr = 0x04, CfgGdscr = 0x08, RcgMaster = 0x34, RcgUtmi = 0x4c, ClkAux = 0x68, ClkComAux = 0x6c, RcgAux = 0x78,     // Gcc
    PhyDomain = 0x18,                                                                                                               // GccPhy
    RefSs = 0x4c, RefHs = 0x5c,                                                                                                     // Tcsr
    Gsbuscfg0 = 0xc100, Gsbuscfg1 = 0xc104, Gctl = 0xc110, Guctl1 = 0xc11c, Gsnpsid = 0xc120, Guctl = 0xc12c, Gusb2phycfg = 0xc200,  // Dwc
    Ghwparams1 = 0xc144, Gusb3pipectl = 0xc2c0, Gtxfifosiz0 = 0xc300, Grxfifosiz0 = 0xc380, Gevntsiz0 = 0xc408, Guctl3 = 0xc60c, Gfladj = 0xc630, Dctl = 0xc704,
    Devten = 0xc708, Dsts = 0xc70c, Dalepena = 0xc720, Unknown0 = 0xd010, General = 0xf8808, Cgctl = 0xf8828,
};
constexpr uint32_t kOff = 1u << 31, kRun = 1u << 31, kReset = 1u << 30, kHalted = 1u << 22, kRate = 0x371f, kMaster200MHz = 0x105, kDwc31 = 0x33313130;
constexpr uint8_t kBranch[] WUJI_COLD_CONST = {0x90, 0x94, 0x18, 0x28, 0x2c};       // cfg noc, aggre noc, master, sleep, utmi
constexpr unsigned kBranches = sizeof kBranch / sizeof kBranch[0];
struct PhyStep {uint16_t at; uint8_t mask, value;};
constexpr PhyStep kHsPhyInit[] WUJI_COLD_CONST = {
    {0x094, 0x02, 0x02}, {0x050, 0x02, 0x02}, {0x054, 0x01, 0x01}, {0x154, 0x01, 0x00}, {0x0b8, 0x01, 0x01}, {0x054, 0x70, 0x60},
    {0x1a8, 0x80, 0x80}, {0x16c, 0x0c, 0x00}, {0x17c, 0x0f, 0x07}, {0x168, 0x07, 0x00}, {0x15c, 0x03, 0x00}, {0x064, 0x08, 0x08},
    {0x064, 0x04, 0x04}, {0x03c, 0x01, 0x01}, {0x054, 0x02, 0x02}, {0x054, 0x04, 0x00}, {0x1bc, 0x10, 0x10}, {0x050, 0x02, 0x00},
    {0x064, 0x08, 0x00}, {0x094, 0x02, 0x00},
};
struct Rail {char name[8]; uint16_t ppid, mv, most;};      // mv, most: the device tree's limits, mv a little inside them for L5B
constexpr Rail kRail[] WUJI_COLD_CONST = {{"L4F_E0", 0x5c4, 880, 912}, {"L15B_E0", 0x1cf, 1800, 1800}, {"L5B_E0", 0x1c5, 3104, 3148}};
constexpr uint32_t kRepeater = 0x595;                      // PMH0110 F, GPIO 14: high, and the repeater runs
constexpr uint8_t kPinRead[] WUJI_COLD_CONST = {0x04, 0x10, 0x40, 0x44, 0x46};      // type, status, mode, out, enable
constexpr uint8_t kPinWrite[][2] WUJI_COLD_CONST = {{0x42, 5}, {0x41, 1}, {0x45, 2}, {0x44, 0x80}, {0x40, 2}, {0x46, 0x80}};
constexpr char kHigh[] WUJI_COLD_CONST = "high", kLow[] WUJI_COLD_CONST = "LOW", kUp[] WUJI_COLD_CONST = "the controller is up", kDown[] WUJI_COLD_CONST = "FAILED";

// Io: bool map(Win); uint32_t rd(Win, off); void wr(Win, off, value); void pause(us): sleeps from 1000 on; void soon(pa): the log names what is
// touched next and gets the time to reach the disk; int guard(seconds): BootResetCore.h's BR_GUARD_USB, 0 is good; int unmark(uint8_t *was): the
// next boot's mark is gone; int known(rail), vote(rail, mv), drop(rail): RPMh; int get(ppid, reg, uint8_t *), put(ppid, reg, value): SPMI, -1 as
// long as nobody has mapped the arbiter.
#pragma clang attribute push(__attribute__((minsize)), apply_to = function)     // the kernel's __TEXT_EXEC has 13 KiB left; nothing here is in a hurry
template <class Io> struct Cold {
    Io io;
    uint32_t seen;
    bool supplied;                              // the PHYs' supply, in this boot
    bool voted;                                 // an RPMh vote was asked for L4F: failure after this is not side-effect-free
    bool open;                                  // the controller has answered in this attempt
    struct {uint32_t domain, bcr, branch[kBranches], source[2], reference, hs;} found;

    __attribute__((noinline)) uint32_t rd(Win w, uint32_t off) {return io.rd(w, off);}
    __attribute__((noinline)) void set(Win w, uint32_t off, uint32_t clear, uint32_t bits) {io.wr(w, off, (rd(w, off) & ~clear) | bits);}
    bool wait(Win w, uint32_t off, uint32_t mask, uint32_t want, uint32_t us, uint32_t step) {
        for (uint32_t t = 0;; t += step) {
            if ((rd(w, off) & mask) == want) return true;
            if (t >= us) return false;
            io.pause(step);
        }
    }
    bool no(unsigned step, uint32_t a = 0, uint32_t b = 0) {COLD_LOG("S%u FAILED: %08x %08x", step, a, b); return false;}
    void soon(Win w) {
        if (seen >> w & 1u) return;
        __atomic_store_n(&seen, seen | 1u << w, __ATOMIC_RELAXED);
        io.soon(kPlace[w].pa);
    }

    // How long ready() may sleep before its first looks, HsPhy's the last of them; Dwc's was at the start. Anybody's to ask.
    uint32_t looksMs() const {return __atomic_load_n(&seen, __ATOMIC_RELAXED) >> HsPhy & 1 ? 0 : 2400;}
    // S1 and S2 for L4F, which feeds both PHYs, once a boot. For the display, too, with wuji_port0_take held as here.
    // step: 0 = S1+S2, 1 = S1 only (unmarked, before any first look), 2 = S2 only (votePhy, after CAS).
    __attribute__((noinline)) bool phySupply(uint32_t waitMs, unsigned step = 0) {
        if (supplied) return true;
        if (step != 2) {
            const int known = io.known(kRail[0].name);
            uint8_t v = 0;
            int ready;
            for (uint32_t ms = 0; (ready = io.get(kRail[0].ppid, 0x04, &v)) == -1 && ms < waitMs; ms += 100) io.pause(100000);
            if (known || ready) return no(1, (uint32_t)known, (uint32_t)ready);
            v = 0;
            const int kept = io.unmark(&v);
            COLD_LOG("S1: the next boot's mark was %02x: %d", v, kept);
            if (kept) return no(1, (uint32_t)kept, v);
        }
        return step == 1 || (supplied = rail(kRail[0]));
    }
    __attribute__((always_inline)) bool unmarked(uint32_t waitMs) {return phySupply(waitMs, 1);}
    __attribute__((always_inline)) bool votePhy() {return phySupply(0, 2);}
    // S2: a first vote replaces the boot loader's, so never less than there is. Nothing is voted for what does not look like a supply.
    bool rail(const Rail &x) {
        voted = false;
        uint8_t type, status, low, high, on;
        if (io.get(x.ppid, 0x04, &type) || io.get(x.ppid, 0x08, &status) || io.get(x.ppid, 0x40, &low) || io.get(x.ppid, 0x41, &high) ||
            io.get(x.ppid, 0x46, &on)) return no(2, x.ppid);
        const uint32_t is = (uint32_t)high << 8 | low, mv = (on & 0x80) && is > x.mv && is <= x.most ? is : x.mv;
        COLD_LOG("S2: %s type %02x status %02x enable %02x, %u mV; vote %u mV", x.name, type, status, on, is, mv);
        if (type != 0x04) return no(2, x.ppid, type);
        voted = true;
        if (const int error = io.vote(x.name, mv)) return no(2, x.ppid, (uint32_t)error);
        for (unsigned us = 0;; us += 100) {
            if (io.get(x.ppid, 0x46, &on) || io.get(x.ppid, 0x08, &status)) return no(2, x.ppid);
            if (on & status & 0x80) break;
            if (us >= 10000) return no(2, x.ppid, (uint32_t)on << 8 | status);
            io.pause(100);
        }
        io.pause(2000);
        return true;
    }
    // S3. The boot loader leaves the pin a plain output (mode 1): its status does not tell then.
    bool pin(uint8_t (&v)[5], bool &high) {
        for (unsigned i = 0; i < 5; i++) if (io.get(kRepeater, kPinRead[i], &v[i])) return false;
        high = (v[4] & 0x80) && ((v[2] & 3u) == 1 ? v[3] & 0x80 : v[1] & 1u);
        COLD_LOG("S3: the repeater's reset: type %02x status %02x mode %02x out %02x enable %02x: %s", v[0], v[1], v[2], v[3], v[4], high ? kHigh : kLow);
        return true;
    }
    bool repeater() {
        uint8_t v[5];
        bool high;
        if (!pin(v, high)) return no(3);
        if (high) return true;
        if (v[0] != 0x10) return no(3, v[0]);
        for (const auto &w : kPinWrite) if (const int error = io.put(kRepeater, w[0], w[1])) return no(3, w[0], (uint32_t)error);
        io.pause(20000);
        return (pin(v, high) && high) || no(3, v[1]);
    }

    // S0's second half: only reads, of what nobody has read yet.
    bool look() {
        for (unsigned w = GccPhy; w <= PinAux; w++) if (!io.map((Win)w)) return no(0, w);
        COLD_LOG("S0: next: first reads of 0x112000, 0x150000, 0x152000, 0x1fd5000, 0x1fc6000, 0xf11e000 and 0xf142000");
        soon(Allowed);
        const uint32_t allowed = rd(Allowed, 0);
        COLD_LOG("S0: allowed %x; references USB 2 %08x USB 3 %08x; resets USB 2 PHY %08x, USB 3 PHY %08x %08x %08x and its domain %08x %08x; GPLL0 %08x; "
                 "GPIO 30 %08x %08x", allowed, rd(Tcsr, RefHs), rd(Tcsr, RefSs), rd(GccHs, 0), rd(GccPhy, 0), rd(GccPhy, 4), rd(GccPhy, 8),
                 rd(GccPhy, PhyDomain), rd(GccPhy, PhyDomain + 4), rd(Vote, 0), rd(Pin, 0), rd(Pin, 4));
        COLD_LOG("S0: sources: master %08x %08x, utmi %08x %08x, USB 3 aux %08x %08x; GPIO 66 %08x %08x", rd(Gcc, RcgMaster), rd(Gcc, RcgMaster + 4),
                 rd(Gcc, RcgUtmi), rd(Gcc, RcgUtmi + 4), rd(Gcc, RcgAux), rd(Gcc, RcgAux + 4), rd(PinAux, 0), rd(PinAux, 4));
        return allowed == 0xf || no(0, allowed);           // the firmware may have switched the controller off
    }
    bool ready() {
        if (!look() || !on() || !io.map(Dwc) || !io.map(HsPhy)) return false;
        soon(Dwc);
        soon(HsPhy);
        return true;
    }
    // A domain in transition is neither permission to read DWC3 nor permission to reset it.
    enum Power {Unsafe, Down, Up};
    Power powerState() {
        for (unsigned us = 0;; us += 10) {
            const uint32_t d = rd(Gcc, Gdscr), cfg = rd(Gcc, CfgGdscr);
            if (d & 2u) return Unsafe;
            if ((d >> 31) == ((cfg >> 16) & 1u) && (d >> 31) != (d & 1u)) {
                if ((d & 1u) || (rd(Gcc, Bcr) & 1u)) return Down;
                break;
            }
            if (us >= 5000) return Unsafe;
            io.pause(10);
        }
        uint32_t clocks = 0;
        for (uint8_t b : kBranch) clocks |= rd(Gcc, b);
        return (clocks & kOff) ? Unsafe : Up;
    }
    bool on() {return powerState() == Up && rd(Allowed, 0) == 0xf;}

    // A positive result is the number of idle interrupters on an incomplete device. Never stop a live one here.
    enum {Invalid = -2, Busy = -1, Configured = 0};
    int inherited(bool masked = false) {
        const uint32_t ctl = rd(Dwc, Gctl), dev = rd(Dwc, Dctl), phy = rd(Dwc, Gusb2phycfg), pipe = rd(Dwc, Gusb3pipectl);
        const int count = (rd(Dwc, Ghwparams1) >> 15) & 63;
        if (rd(Dwc, Gsnpsid) != kDwc31 || (ctl & (3u << 12 | 1u << 11)) != 2u << 12 || (dev & kReset) || ((phy | pipe) >> 31) ||
            !count || count > 32) return Invalid;
        // S12 below. Ignore unrelated bits: fastboot and our cold start differ in PIPE[18].
        if ((ctl & 1u) && (pipe & 0x08000400) == 0x08000400 && (phy & 0x3c08) == 0x2400 &&
            (rd(Dwc, Guctl1) & 0x81e00000) == 0x81600000) return Configured;
        // H2:973 had GEVNTADR 0457953d:0272700b in an empty ring. Only its size and pending bytes matter.
        for (int i = 0; i < count; i++) {
            const uint32_t off = Gevntsiz0 + 16 * i, size = rd(Dwc, off);
            if ((size & 0xffff) || (rd(Dwc, off + 4) & 0xfffc) || (masked && !(size >> 31))) return Busy;
        }
        // Recheck at the end of the scan too: up to 32 pairs of reads since the first DCTL.
        if (masked && !on()) return Invalid;
        const uint32_t last = rd(Dwc, Dctl);
        if (last & kReset) return Invalid;
        if (((dev | last) & kRun) || !(rd(Dwc, Dsts) & kHalted) || rd(Dwc, Devten) || rd(Dwc, Dalepena)) return Busy;
        return count;
    }
    bool collapse() {
        const uint32_t was = rd(Gcc, Gdscr);
        if (was & 2u) return no(14, was);
        io.wr(Gcc, Gdscr, was | 1u);
        for (unsigned us = 0;; us += 10) {
            const uint32_t d = rd(Gcc, Gdscr), cfg = rd(Gcc, CfgGdscr);
            if ((d & 0x80000003) == 1 && !(cfg & 1u << 16)) return true;
            if (us >= 5000) return no(14, d, cfg);
            io.pause(10);
        }
    }
    bool park(int count) {
        if (!on() || inherited() != count) return no(14);
        io.wr(Dwc, Devten, 0);
        io.wr(Dwc, Dalepena, 0);
        for (int i = 0; i < count; i++) io.wr(Dwc, Gevntsiz0 + 16 * i, 1u << 31);
        if (!on() || inherited(true) != count) return no(14);
        __atomic_store_n(&seen, seen | 1u << Dwc, __ATOMIC_RELAXED);       // survey already named and accessed this window
        return collapse();
    }

    // A source changes only while its root runs: held on for it, as none of the branches needs to be.
    bool turn(uint32_t cmd, uint32_t cfg) {
        set(Gcc, cmd, 0, 2);
        (void)wait(Gcc, cmd, kOff, 0, 500, 10);
        io.wr(Gcc, cmd + 4, cfg);
        set(Gcc, cmd, 0, 1);
        const bool took = wait(Gcc, cmd, 1, 0, 2000, 10);
        set(Gcc, cmd, 2, 0);
        return took && !((rd(Gcc, cmd + 4) ^ cfg) & kRate);
    }
    static bool same(uint32_t cfg, uint32_t want) {return (cfg & kRate) == want || (!want && (cfg & kRate) == 1);}      // a divider of 0 and of 1: both none
    bool power() {
        set(Gcc, Gdscr, 1, 0);
        if (!wait(Gcc, CfgGdscr, 1u << 16, 1u << 16, 5000, 10) || !wait(Gcc, Gdscr, 1u << 31, 1u << 31, 5000, 10)) return no(4, rd(Gcc, Gdscr), rd(Gcc, CfgGdscr));
        COLD_LOG("S4: the domain is on: %08x %08x", rd(Gcc, Gdscr), rd(Gcc, CfgGdscr));
        set(Gcc, Bcr, 0, 1);                                        // S5: what its registers held is gone or old
        io.pause(20);
        set(Gcc, Bcr, 1, 0);
        io.pause(20);
        if (!same(found.source[0], kMaster200MHz) && !turn(RcgMaster, (found.source[0] & ~kRate) | kMaster200MHz)) return no(6, rd(Gcc, RcgMaster), rd(Gcc, RcgMaster + 4));
        if (!same(found.source[1], 0) && !turn(RcgUtmi, found.source[1] & ~kRate)) return no(6, rd(Gcc, RcgUtmi), rd(Gcc, RcgUtmi + 4));
        for (uint8_t b : kBranch) {
            set(Gcc, b, 0, 1);
            if (!wait(Gcc, b, kOff, 0, 10000, 10)) return no(6, b, rd(Gcc, b));
        }
        set(Tcsr, RefHs, 0, 1);                                     // S7
        io.pause(2000);
        if (!on()) return no(8, rd(Gcc, Gdscr), rd(Gcc, 0x18));
        if (!io.map(Dwc)) return no(8);
        COLD_LOG("S8: domain, clocks and reference are on; the display's aux clocks %08x %08x", rd(Gcc, ClkAux), rd(Gcc, ClkComAux));
        soon(Dwc);
        if (!on()) return no(8);
        const uint32_t id = rd(Dwc, Gsnpsid);
        if (id != kDwc31) return no(8, id);
        return open = true;
    }

    bool halt() {                               // no transfer, no event
        set(Dwc, Dctl, kRun, 0);
        const bool halted = wait(Dwc, Dsts, kHalted, kHalted, 100000, 1000);
        io.wr(Dwc, Devten, 0);
        io.wr(Dwc, Dalepena, 0);
        io.wr(Dwc, Gevntsiz0, 1u << 31);
        return halted;
    }
    void awake() {                              // snps,dis_u2_susphy_quirk, snps,dis_u3_susphy_quirk, no L1 sleep
        set(Dwc, Gusb2phycfg, 1u << 6 | 1u << 8, 0);
        set(Dwc, Gusb3pipectl, 1u << 17, 0);
    }
    bool hsPhySettled() {                       // the bits the table leaves behind that have to be so for the PHY to run
        const uint32_t v[5] = {rd(HsPhy, 0x3c), rd(HsPhy, 0x50), rd(HsPhy, 0x54), rd(HsPhy, 0x64), rd(HsPhy, 0x94)};
        COLD_LOG("USB 2 PHY: 3c %08x 50 %08x 54 %08x 64 %08x 94 %08x", v[0], v[1], v[2], v[3], v[4]);
        return v[0] != ~0u && (v[0] & 1u) && !(v[1] & 2u) && (v[2] & 0x77u) == 0x63 && (v[3] & 0xcu) == 4 && !(v[4] & 2u);
    }
    void settings() {
        COLD_LOG("settings: GSBUSCFG %08x %08x GCTL %08x GUCTL %08x GUCTL1 %08x GUCTL3 %08x GFLADJ %08x PHYs %08x %08x d010 %08x f8828 %08x", rd(Dwc, Gsbuscfg0),
                 rd(Dwc, Gsbuscfg1), rd(Dwc, Gctl), rd(Dwc, Guctl), rd(Dwc, Guctl1), rd(Dwc, Guctl3), rd(Dwc, Gfladj), rd(Dwc, Gusb2phycfg), rd(Dwc, Gusb3pipectl),
                 rd(Dwc, Unknown0), rd(Dwc, Cgctl));
        COLD_LOG("settings: FIFOs out %08x in %08x %08x %08x %08x", rd(Dwc, Grxfifosiz0), rd(Dwc, Gtxfifosiz0), rd(Dwc, Gtxfifosiz0 + 4), rd(Dwc, Gtxfifosiz0 + 8),
                 rd(Dwc, Gtxfifosiz0 + 12));
    }
    bool core() {
        // S9: the core's PIPE clock from the UTMI side, whatever becomes of the USB 3 PHY; bit 9 as the firmware clears it. Then a device that does nothing.
        set(Dwc, General, 0, 1u << 8);
        io.pause(100);
        set(Dwc, General, 1u << 9, 1u << 0 | 1u << 3);
        io.pause(100);
        set(Dwc, General, 1u << 8, 0);
        set(Dwc, Gctl, 3u << 12, 2u << 12);
        if ((rd(Dwc, Gctl) >> 12 & 3u) != 2) return no(9, rd(Dwc, Gctl));
        if (!halt()) return no(9, rd(Dwc, Dctl), rd(Dwc, Dsts));
        awake();
        settings();
        set(GccHs, 0, 0, 1);                                        // S10
        io.pause(150);
        set(GccHs, 0, 1, 0);
        io.pause(150);
        if (!io.map(HsPhy)) return no(10);
        soon(HsPhy);
        unsigned different = 0;
        for (const PhyStep &s : kHsPhyInit) {
            set(HsPhy, s.at, s.mask, s.value);
            different += (rd(HsPhy, s.at) & s.mask) != s.value;
        }
        io.pause(1000);
        COLD_LOG("S10: %u values of the USB 2 PHY read back differently", different);
        if (!hsPhySettled()) return no(10);
        io.wr(Dwc, Dctl, (rd(Dwc, Dctl) & ~(kRun | 0xfu << 5)) | kReset);       // S11: this version ends it once all its clocks run
        if (!wait(Dwc, Dctl, kReset, 0, 200000, 20000)) return no(11, rd(Dwc, Dctl), rd(Dwc, Dsts));
        io.pause(50000);
        awake();
        // S12, the firmware's own: no clock gating, the USB 3 PIPE's two, and what it has in GUCTL1; the USB 2 PHY's width and turnaround as fastboot leaves them.
        if (!(rd(Dwc, Cgctl) & 2u)) set(Dwc, Cgctl, 0, 2);
        set(Dwc, Gctl, 0, 1);
        set(Dwc, Gusb3pipectl, 0, 1u << 10 | 1u << 27);
        set(Dwc, Guctl1, 7u << 21, 3u << 21 | 1u << 24 | 1u << 31);
        set(Dwc, Gusb2phycfg, 0xfu << 10 | 1u << 3, 9u << 10);
        settings();
        const uint32_t role = rd(Dwc, Gctl), phy = rd(Dwc, Gusb2phycfg);
        return ((role >> 12 & 3u) == 2 && (phy & (0xfu << 10 | 1u << 3)) == 9u << 10) || no(12, role, phy);
    }
    // As it was found, consumers first. The supplies stay: the display may be on them.
    bool undo() {
        if (open && on() && !(rd(Dwc, Dctl) & kReset)) (void)halt();       // a reset that has not ended: it stands still, and nothing else in it is to be touched
        open = false;
        if (found.hs & 1u) set(GccHs, 0, 0, 1);
        if (!(found.reference & 1u)) set(Tcsr, RefHs, 1, 0);
        for (unsigned i = kBranches; i-- > 0;) if (!(found.branch[i] & 1u)) {
            set(Gcc, kBranch[i], 1, 0);
            (void)wait(Gcc, kBranch[i], kOff, kOff, 2000, 10);
        }
        if ((rd(Gcc, RcgUtmi + 4) ^ found.source[1]) & kRate) (void)turn(RcgUtmi, found.source[1]);
        if ((rd(Gcc, RcgMaster + 4) ^ found.source[0]) & kRate) (void)turn(RcgMaster, found.source[0]);
        if (found.bcr & 1u) set(Gcc, Bcr, 0, 1);
        if ((found.domain & 1u) && !collapse()) return false;
        COLD_LOG("undone: domain %08x master %08x reference %08x", rd(Gcc, Gdscr), rd(Gcc, 0x18), rd(Tcsr, RefHs));
        return true;
    }
    bool attempt(bool &retry) {
        open = false;
        found = {rd(Gcc, Gdscr), rd(Gcc, Bcr), {}, {rd(Gcc, RcgMaster + 4), rd(Gcc, RcgUtmi + 4)}, rd(Tcsr, RefHs), rd(GccHs, 0)};
        // Supplies and retries can take seconds. Never reset a controller that came up in the meantime.
        if (powerState() != Down) return no(4, found.domain);
        for (unsigned i = 0; i < kBranches; i++) found.branch[i] = rd(Gcc, kBranch[i]);
        if (power() && core()) return true;
        retry = undo();
        return false;
    }

    // Test images only (boot argument wuji-usb-cold): what fastboot leaves on goes off, 2: as a boot from storage was seen to have it; 3: everything
    // that could be off then. The display has not had the PHY yet: the caller has the port since before it was there.
    bool off(unsigned level) {
        if (!on() || !io.map(Dwc) || !io.map(HsPhy)) return no(20);
        soon(Dwc);
        settings();
        soon(HsPhy);
        (void)hsPhySettled();
        if (!halt()) return no(20, rd(Dwc, Dctl), rd(Dwc, Dsts));
        set(Gcc, Gdscr, 0, 1);
        if (!wait(Gcc, Gdscr, 1u << 31, 0, 5000, 10)) return no(20, rd(Gcc, Gdscr), rd(Gcc, CfgGdscr));
        if (level == 3) {
            set(Gcc, ClkComAux, 1, 0);
            set(Gcc, ClkAux, 1, 0);
            set(GccHs, 0, 0, 1);
            for (uint32_t r = 0; r <= 8; r += 4) set(GccPhy, r, 0, 1);
            set(Tcsr, RefSs, 1, 0);
            set(Tcsr, RefHs, 1, 0);
            set(GccPhy, PhyDomain, 0, 1);
            const int low = io.put(kRepeater, 0x44, 0), l5b = io.drop(kRail[2].name), l4f = io.drop(kRail[0].name);
            if (low || l5b || l4f) return no(20, (uint32_t)low, (uint32_t)(l5b | l4f));
            supplied = false;
            io.pause(100000);
        }
        COLD_LOG("SWITCHED OFF for the test, level %u: domain %08x %08x master %08x", level, rd(Gcc, Gdscr), rd(Gcc, CfgGdscr), rd(Gcc, 0x18));
        return true;
    }

    // The deep sleep, the port stopped before it and phySupply() and look() done: as start() finds a controller that the firmware has switched off,
    // the USB 2 PHY in its reset as well. The supplies stay: the display's PHY has one of them.
    bool rest() {
        if (!on() || !halt()) return no(20, rd(Gcc, Gdscr));
        open = false;                               // undo() need not halt it again
        found = {1, 0, {}, {rd(Gcc, RcgMaster + 4), rd(Gcc, RcgUtmi + 4)}, 0, 1};
        if (!undo()) return false;
        for (uint8_t b : kBranch) if (!(rd(Gcc, b) & kOff)) return no(21, b, rd(Gcc, b));
        return powerState() == Down;
    }

    // With wuji_port0_take held. level: 0, or off()'s. True: the controller is a silent device, and wuji_usb_cdc_init may have it.
    __attribute__((noinline)) bool start(unsigned level, int idle = 0) {
        bool up = false;
        for (unsigned n = 1; !up && n <= 3; n++) {
            if (n > 1) io.pause(2000000);
            if (const int error = io.guard(60)) return no(0, (uint32_t)error);     // without a reset nothing is touched
            // What waits for others or is refused will not be better a second later.
            const bool ready = n > 1 || ((!level || (phySupply(10000) && look() && off(level))) && phySupply(10000) && look() &&
                                         rail(kRail[1]) && rail(kRail[2]) && repeater() && (!idle || park(idle)));
            bool retry = false;
            up = ready && attempt(retry);
            if (const int error = io.guard(0)) return no(13, (uint32_t)error);     // the reset is on its way
            if (!up && !retry) return false;
            COLD_LOG("attempt %u: %s", n, up ? kUp : kDown);
        }
        return up;
    }
};
#pragma clang attribute pop
}  // namespace wuji_usb_cold
#endif
