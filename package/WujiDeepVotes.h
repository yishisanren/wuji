// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
// What this processor asks of the power controller (RPMh) while it sleeps, and again on the way out: the RSC's "sleep" and "wake" command sets, which
// the controller applies once the last core is off and before that core runs again. From OPPO-Pad-Mini-macOS-Release 5e9f506c, board/opd2515/package/
// Opd2515SleepVotes.h (order, waits, message words); names, values and the way back are this tablet's. Tables and order only: WujiDeep.cpp and
// the host tests include it, each with its own Io: uint32_t rd(offset), void wr(offset, value), from the start of the TCS block.
#pragma once
#include <stdint.h>
#include "QcomRpmh.h"

namespace wuji_deep {
// Linux tcs.h BCM_TCS_CMD: commit, valid, average, peak. A node with an enable mask is on or off (interconnect/qcom/kaanapali.c, bcm-voter.c).
constexpr uint32_t kVoteNone = 1u << 30, kVoteOn = 3u << 29 | 1u << 14 | 1u, kVoteAcv = 3u << 29 | 1u << 3, kVoteTop = 3u << 29 | 0x3fffu << 14 | 0x3fffu,
                   kVoteBoot = 3u << 29 | 1168u << 14 | 9139u;      // SH0 and MC0, the boot loader's own (Sm8850Rpmh.c rpmh_boot_vote)
// otherwise: what is asked for again where no driver of ours has ever voted. Nobody can read what the boot loader left, and a vote lost in the wake is a
// machine that stands still. So that value is voted for before the first deep sleep, as Linux does until all of its drivers are there (sync_state).
// shortcut: these nodes and rails stay up there until the next start and cost power awake; vote for what is needed once each driver has its own vote.
struct Bus {char name[5]; uint32_t otherwise;};
constexpr Bus kBus[] = {
    {"MC0", kVoteBoot}, {"SH0", kVoteBoot}, {"ACV", kVoteAcv}, {"SN4", kVoteTop}, {"MM1", kVoteOn}, {"IP0", kVoteTop}, {"CO0", kVoteOn}, {"MM0", kVoteTop},
    {"QUP0", kVoteTop}, {"QUP1", kVoteTop}, {"QUP2", kVoteTop}, {"QUP3", kVoteTop}, {"QUP4", kVoteTop}, {"QPC0", kVoteTop}, {"SN2", kVoteTop},
    {"SN3", kVoteTop}, {"SN0", kVoteTop}, {"CN1", kVoteTop}, {"CN0", kVoteOn}, {"SH1", kVoteOn}, {"CE0", kVoteTop}, {"LP0", kVoteTop}};
constexpr char kRail[][9] = {"xo.lvl", "mx.lvl", "mxc.lvl", "cx.lvl", "mmcx.lvl"};
constexpr unsigned kBuses = sizeof kBus / sizeof kBus[0], kRails = sizeof kRail / sizeof kRail[0];

struct Votes {
    struct Vote {uint32_t address, sleep, wake;};
    static constexpr uint32_t kCap = 32;                       // two command sets of 16 for each direction
    Vote v[kCap];
    uint32_t count;
    bool add(uint32_t address, uint32_t sleep, uint32_t wake) {
        for (uint32_t i = 0; i < count; ++i) if (v[i].address == address) return false;
        if (count == kCap || !address) return false;
        v[count++] = {address, sleep, wake};
        return true;
    }
    bool has(uint32_t address) const {
        for (uint32_t i = 0; i < count; ++i) if (v[i].address == address) return true;
        return false;
    }
};

// wuji.dts apps_rsc drv-2 qcom,tcs-config: active sets 0 to 2, sleep 3 and 4, wake 5 and 6, fast path 7, which is never touched.
constexpr uint32_t kActiveSets = 3, kSleepSet = 3, kWakeSet = 5, kSetsEach = 2, kPerSet = 16, kSetsOurs = 2 * kSetsEach;
constexpr uint32_t kMsgWrite = 8u | 1u << 16, kMsgAnswer = 1u << 8;                    // rpmh-rsc.c: CMD_MSGID_LEN, _WRITE, _RESP_REQ
constexpr uint32_t setAt(const QcomRscLayout &l, uint32_t set) {return l.tcs_stride * set;}

// As it was found, for the way back.
struct Found {uint32_t enable[kSetsOurs], wait[kSetsOurs], command[kSetsOurs][kPerSet][3]; bool there;};
template <class Io> void setsKeep(Io &io, const QcomRscLayout &l, Found &f) {
    if (f.there) return;
    for (uint32_t s = 0; s < kSetsOurs; ++s) {
        const uint32_t at = setAt(l, kSleepSet + s);
        f.enable[s] = io.rd(at + l.cmd_enable);
        f.wait[s] = io.rd(at + l.wait_for_cmpl);
        for (uint32_t c = 0; c < kPerSet; ++c) {
            const uint32_t cmd = at + l.cmd_stride * c;
            f.command[s][c][0] = io.rd(cmd + l.cmd_msgid);
            f.command[s][c][1] = io.rd(cmd + l.cmd_addr);
            f.command[s][c][2] = io.rd(cmd + l.cmd_data);
        }
    }
    f.there = true;
}
// Nothing of ours is applied any more. False: a set stays on.
template <class Io> bool setsOff(Io &io, const QcomRscLayout &l) {
    bool off = true;
    for (uint32_t s = 0; s < kSetsOurs; ++s) io.wr(setAt(l, kSleepSet + s) + l.cmd_enable, 0);
    for (uint32_t s = 0; s < kSetsOurs; ++s) off = off && !io.rd(setAt(l, kSleepSet + s) + l.cmd_enable);
    return off;
}
// False: a set of ours stayed on, or what was there could not be written again; then all of them stay off.
template <class Io> bool setsBack(Io &io, const QcomRscLayout &l, const Found &f) {
    if (!f.there) return true;
    if (!setsOff(io, l)) return false;
    const auto put = [&io](uint32_t at, uint32_t value) {io.wr(at, value); return io.rd(at) == value;};
    bool same = true;
    for (uint32_t s = 0; s < kSetsOurs; ++s) {
        const uint32_t at = setAt(l, kSleepSet + s);
        for (uint32_t c = 0; same && c < kPerSet; ++c) {
            const uint32_t cmd = at + l.cmd_stride * c;
            same = put(cmd + l.cmd_msgid, f.command[s][c][0]) && put(cmd + l.cmd_addr, f.command[s][c][1]) && put(cmd + l.cmd_data, f.command[s][c][2]);
        }
        same = same && put(at + l.wait_for_cmpl, f.wait[s]);
    }
    for (uint32_t s = kSetsOurs; same && s--;) same = put(setAt(l, kSleepSet + s) + l.cmd_enable, f.enable[s]);  // the wake sets first
    if (!same) (void)setsOff(io, l);
    return same;
}
// A request that is still under way keeps the controller up, and one of ours may not be written while it runs.
template <class Io> bool setsBusy(Io &io, const QcomRscLayout &l) {
    for (uint32_t t = 0; t < kWakeSet + kSetsEach; ++t) {
        const uint32_t at = setAt(l, t);
        if (io.rd(at + l.cmd_enable) && !(io.rd(at + l.status) & 1u)) return true;
    }
    return false;
}
// 0, or an errno with every set of ours off. Written, read back as a whole, and only then enabled, so that no half-written set can be applied.
template <class Io> int setsWrite(Io &io, const QcomRscLayout &l, const Votes &table) {
    if (!table.count || setsBusy(io, l)) return 16;
    if (!setsOff(io, l)) return 5;
    const auto each = [&](auto what) {
        for (uint32_t i = 0; i < table.count; ++i)
            for (uint32_t wake = 0; wake < 2; ++wake)
                if (!what(setAt(l, (wake ? kWakeSet : kSleepSet) + i / kPerSet) + l.cmd_stride * (i % kPerSet), kMsgWrite | (wake ? kMsgAnswer : 0u),
                          table.v[i].address, wake ? table.v[i].wake : table.v[i].sleep)) return false;
        return true;
    };
    (void)each([&](uint32_t cmd, uint32_t message, uint32_t address, uint32_t data) {
        io.wr(cmd + l.cmd_msgid, message);
        io.wr(cmd + l.cmd_addr, address);
        io.wr(cmd + l.cmd_data, data);
        return true;
    });
    const auto mask = [&](uint32_t t) {
        const uint32_t have = table.count > kPerSet * t ? table.count - kPerSet * t : 0u;
        return have >= kPerSet ? 0xffffu : (1u << have) - 1u;
    };
    bool good = each([&](uint32_t cmd, uint32_t message, uint32_t address, uint32_t data) {
        return io.rd(cmd + l.cmd_msgid) == message && io.rd(cmd + l.cmd_addr) == address && io.rd(cmd + l.cmd_data) == data;
    });
    // Every wake command has to be done before the next one and before the processor runs: OPPO read registers behind a network that was still off.
    for (uint32_t t = 0; t < kSetsEach; ++t) {
        io.wr(setAt(l, kSleepSet + t) + l.wait_for_cmpl, 0);
        io.wr(setAt(l, kWakeSet + t) + l.wait_for_cmpl, mask(t));
        good = good && !io.rd(setAt(l, kSleepSet + t) + l.wait_for_cmpl) && io.rd(setAt(l, kWakeSet + t) + l.wait_for_cmpl) == mask(t);
    }
    // The way back is on before the way down is.
    for (uint32_t t = 0; good && t < kSetsEach; ++t) io.wr(setAt(l, kWakeSet + t) + l.cmd_enable, mask(t));
    for (uint32_t t = 0; good && t < kSetsEach; ++t) good = io.rd(setAt(l, kWakeSet + t) + l.cmd_enable) == mask(t);
    for (uint32_t t = 0; good && t < kSetsEach; ++t) io.wr(setAt(l, kSleepSet + t) + l.cmd_enable, mask(t));
    for (uint32_t t = 0; good && t < kSetsEach; ++t) good = io.rd(setAt(l, kSleepSet + t) + l.cmd_enable) == mask(t);
    if (good) return 0;
    (void)setsOff(io, l);
    return 5;
}
}  // namespace wuji_deep
