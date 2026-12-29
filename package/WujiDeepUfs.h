// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
// The order in which the storage controller goes to rest and comes back: the link into hibernate (UFSHCI 4.0, DME_HIBERNATE_ENTER and _EXIT), the memory
// chip's reference clock, then every clock of the controller, and the reverse. From OPPO-Pad-Mini-macOS-Release 5e9f506c, board/opd2515/package/
// Opd2515UfsParkProto.h, whose controller sits at the same address; the offsets of the nine branches are those of Linux gcc-kaanapali.c too
// (0x77000 there). Changed: everything stops always, and what has to be right before the link wakes can say no: then no command ever goes to the
// memory chip again. No kernel in here: WujiDeep.cpp and the host tests bring their own Io.
#pragma once
#include <stdint.h>

namespace wuji_deep_ufs {
constexpr uint32_t kAhit = 0x18, kIs = 0x20, kIe = 0x24, kHcs = 0x30, kHce = 0x34, kListLow = 0x50, kListHigh = 0x54, kDbr = 0x58, kListRun = 0x60, kTaskLow = 0x70,
                   kTaskHigh = 0x74, kTaskRun = 0x80, kUicCmd = 0x90, kArg1 = 0x94, kArg2 = 0x98, kArg3 = 0x9c;
constexpr uint32_t kCfg1 = 0xdc, kDevRefClk = 1u << 26, kH8Enter = 0x2700, kH8Exit = 0x270c;
constexpr uint32_t kIsHibernateExit = 1u << 5, kIsHibernateEnter = 1u << 6, kIsUicDone = 1u << 10;
constexpr uint32_t kDmeGet = 0x01, kDmeHibernateEnter = 0x17, kDmeHibernateExit = 0x18;
// The state of our transmitter, lane 0: 1 hibernate, 2..5 awake (Linux ufs-qcom.h has 0x41 and the 1, U-Boot ufshcd-dwc.h all of them).
constexpr uint32_t kTxState = 0x0041u << 16, kTxSleep = 2, kTxFastBurst = 5;
constexpr uint32_t kLinkUp = 0xb;                               // HCS: memory chip present, request list ready, UIC command ready

// The clock branches from 0x177000 on, in the order they are stopped; mux: a symbol clock, moved to the crystal first.
struct Branch {uint16_t off, mux;};
constexpr Branch kBranches[] = {{0x06c, 0}, {0x030, 0x068}, {0x0d8, 0x0ec}, {0x02c, 0x058}, {0x07c, 0}, {0x0bc, 0}, {0x018, 0}, {0x0f0, 0},
                                {0x028, 0}};                    // last off, first on: no register of the controller answers without it
constexpr uint32_t kAhb = 0x028, kCount = sizeof kBranches / sizeof kBranches[0];

// Io: hc(off), hc(off, value) the controller; gcc(off), gcc(off, value) its clocks; waitUs(n); us() a running time in microseconds; beforeWake() with
// the clocks on and the link still in hibernate: what the controller will use of the memory is as it was. False: no request may move again.
struct State {
    uint32_t ie, ahit, cbcr[kCount], mux[kCount];
    bool parked, asleep;                                        // asleep: not parked, but the link did not come back
    bool failed;                                                // the last way back ended in an error of the link or never ended
};
constexpr int kChanged = -30;                                   // beforeWake said no

template <class Io> bool waitHc(Io &io, uint32_t off, uint32_t mask, uint32_t want, uint32_t limitUs) {
    const uint64_t t0 = io.us();
    while ((io.hc(off) & mask) != want) if (io.us() - t0 > limitUs) return (io.hc(off) & mask) == want;
    return true;
}
template <class Io> int uic(Io &io, uint32_t cmd, uint32_t arg) {
    if (!(io.hc(kHcs) & 8u)) return -1;
    io.hc(kIs, kIsUicDone | kIsHibernateEnter | kIsHibernateExit);
    io.hc(kArg1, arg);
    io.hc(kArg2, 0u);
    io.hc(kArg3, 0u);
    io.hc(kUicCmd, cmd);
    if (!waitHc(io, kIs, kIsUicDone, kIsUicDone, 100000u)) return -2;
    return io.hc(kArg2) & 0xffu ? -3 : 0;
}
template <class Io> int hibernate(Io &io, uint32_t cmd, uint32_t doneBit) {      // one UIC command, then the end of the power mode change
    const int rc = uic(io, cmd, 0u);
    if (rc) return rc;
    if (!waitHc(io, kIs, doneBit, doneBit, 100000u)) return -4;
    const uint32_t mode = io.hc(kHcs) >> 8 & 7u;
    io.hc(kIs, kIsUicDone | doneBit);
    return mode <= 1u ? 0 : -5;                                 // 0 nothing to do, 1 done; anything else is an error of the link
}
// Asked of our own end of the link, which answers in hibernate too. No answer counts as "no". It says nothing about the memory chip's end.
template <class Io> bool isAwake(Io &io) {
    if (uic(io, kDmeGet, kTxState)) return false;
    const uint32_t state = io.hc(kArg3);
    io.hc(kIs, kIsUicDone);
    return state >= kTxSleep && state <= kTxFastBurst;
}
// Three tries, then the caller is told. A link that is awake refuses to wake (-3), so after an "enter" that went wrong its state is read first. Not after
// a way back that ended in an error or never ended: our end may be awake while the memory chip is gone. Then only an "exit" that works counts
// (Linux ufshcd_uic_pwr_ctrl() calls such a link broken).
template <class Io> int wakeLink(Io &io, State &s, bool sleeps) {                // sleeps: it is known to be in hibernate
    int rc = 0;
    for (uint32_t n = 0; n < 3; ++n) {
        if (n) io.waitUs(1000u);
        if ((n || !sleeps) && !s.failed && isAwake(io)) return 0;
        rc = hibernate(io, kDmeHibernateExit, kIsHibernateExit);
        if (!rc) {s.failed = false; return 0;}
        if (rc == -2 || rc == -4 || rc == -5) s.failed = true;
    }
    return rc;
}
template <class Io> void automaticOff(Io &io, uint32_t ahit) {  // the controller's own hibernate off: it brings the link back
    if (!ahit) return;
    io.hc(kAhit, 0u);
    const uint64_t t0 = io.us();
    while (io.hc(kH8Enter) != io.hc(kH8Exit) && io.us() - t0 < 20000u) {}
    io.waitUs(50u);
}
// 0: parked. Otherwise the clocks run and the interrupts are back; was the link on its way into hibernate already (-4, -5), it was woken again. Where that
// failed unpark() tries once more after the sleep and tells.
template <class Io> int park(Io &io, State &s) {
    if (s.parked) return -10;
    s.asleep = s.failed = false;                                // of an earlier sleep
    if (io.hc(kDbr)) return -11;                                // a request is still under way
    if ((io.hc(kHcs) & kLinkUp) != kLinkUp) return -12;         // no healthy link to begin with
    s.ie = io.hc(kIe);
    s.ahit = io.hc(kAhit);
    io.hc(kIe, 0u);
    automaticOff(io, s.ahit);
    const int rc = hibernate(io, kDmeHibernateEnter, kIsHibernateEnter);
    if (rc) {
        s.asleep = rc <= -4 && wakeLink(io, s, false);          // the command was taken: the link may sleep, and nobody else would wake it
        io.hc(kAhit, s.ahit);
        io.hc(kIe, s.ie);
        return rc;
    }
    io.waitUs(110u);                                            // the memory chip wants its clock a little longer (bRefClkGatingWaitTime)
    io.hc(kCfg1, io.hc(kCfg1) & ~kDevRefClk);
    (void)io.hc(kCfg1);
    for (uint32_t i = 0; i < kCount; ++i) {
        const Branch &b = kBranches[i];
        s.cbcr[i] = io.gcc(b.off);
        if (b.mux) {
            s.mux[i] = io.gcc(b.mux);
            io.gcc(b.mux, (s.mux[i] & ~3u) | 2u);
        }
        io.gcc(b.off, s.cbcr[i] & ~1u);
    }
    (void)io.gcc(kAhb);
    s.parked = true;
    return 0;
}
// 0: the link is back; 1: there was nothing to do, or a park() that had gone wrong is mended; negative: the storage is gone.
template <class Io> int unpark(Io &io, State &s) {
    if (!s.parked && !s.asleep) return 1;
    if (s.asleep) {
        io.hc(kIe, 0u);
        automaticOff(io, s.ahit);                               // park() had put it back
        const int rc = wakeLink(io, s, false);
        io.hc(kAhit, s.ahit);
        io.hc(kIe, s.ie);
        s.asleep = rc != 0;
        return rc ? rc : 1;
    }
    for (uint32_t i = kCount; i--;) {
        const Branch &b = kBranches[i];
        io.gcc(b.off, s.cbcr[i]);
        if (b.mux) {
            io.gcc(b.mux, s.mux[i]);
        } else if (s.cbcr[i] & 1u) {                            // a branch that runs says so in bit 31
            const uint64_t t0 = io.us();
            while (io.gcc(b.off) >> 31 && io.us() - t0 <= 500u) {}
        }
    }
    io.waitUs(5u);
    s.parked = false;
    if (io.gcc(kAhb) >> 31) return -20 - static_cast<int>(kCount) + 1;           // not a register of the controller without it
    if (!io.beforeWake()) return kChanged;
    io.hc(kCfg1, io.hc(kCfg1) | kDevRefClk);
    (void)io.hc(kCfg1);
    io.waitUs(60u);
    int rc = wakeLink(io, s, true);
    if ((io.hc(kHcs) & kLinkUp) != kLinkUp) rc = rc ? rc : -6;
    for (uint32_t i = kCount; !rc && i--;) {                    // a branch that was only slow runs by now
        const Branch &b = kBranches[i];
        if (!b.mux && s.cbcr[i] & 1u && io.gcc(b.off) >> 31) rc = -20 - static_cast<int>(i);
    }
    if (rc) return rc;                                          // its interrupts stay off: nobody may use it
    io.hc(kAhit, s.ahit);
    io.hc(kIe, s.ie);
    return 0;
}
}  // namespace wuji_deep_ufs
