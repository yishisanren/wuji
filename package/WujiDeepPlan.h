// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
// The rules of a deep sleep: which state is asked for, what has to be proved before the next depth, and what makes a round good. SuspendMode is
// Opd2515SleepPlan.h's (OPPO-Pad-Mini-macOS-Release 5e9f506c), with the way back to a known mode; the rest is this tablet's. WujiDeep.cpp and
// the host tests include it.
#pragma once
#include <stdint.h>
#include "WujiDeepComponent.h"
#include "WujiDeepStats.h"

namespace wuji_deep {
constexpr uint32_t kDepths = 5;
// wuji.dts idle-states: C4, CL5, SS3. Bit 30 is clear in all of them: the core comes back where it was.
constexpr uint32_t kState[kDepths] = {0, 0x4, 0x01000054, 0x0200c354, 0x0200c354};
constexpr uint32_t kPsciSuspend = 0xc4000001, kPsciFeatures = 0x8400000a, kPsciSetMode = 0x8400000f;
constexpr int32_t kSuspendFlags = 3;                             // PSCI_FEATURES(CPU_SUSPEND): the extended state number, and OS initiated
constexpr uint32_t kRestLeastMs = 1000, kBackLeastMs = 2000;     // of the common time, for each device that is still to come
constexpr uint32_t kBackupS = 15, kFirstMostS = 60, kLongestS = 3600;

// Who decides about the states of a cluster and of the chip: the firmware (0, as after a start) or the system (1). It stays 1 after the sleep: given back
// to the firmware, OPPO's large cores woke late. The firmware looks at the other cores only as the mode changes, so each sleep starts from 0.
class SuspendMode {
public:
    enum Known : uint32_t {Unknown, Platform, System};
    // ask: SET_SUSPEND_MODE, 0 = done. True: this sleep may ask for the deeper states.
    template <class Ask, class Pause> bool enter(Ask ask, Pause pause) {
        for (uint32_t i = 0; i < 200; ++i) {
            rc_ = ask(0u);
            known_ = rc_ ? known_ : Platform;
            if (!rc_ && !(rc_ = ask(1u))) {known_ = System; return true;}
            pause();
        }
        // Refused. Where it stands now has to be known, for the shallow sleeps go on.
        const int32_t back = ask(0u);
        known_ = back ? Unknown : Platform;
        return false;
    }
    int32_t rc() const {return rc_;}                             // the firmware's last answer that counted
    Known known() const {return known_;}
private:
    int32_t rc_ = 0;
    Known known_ = Platform;
};

// What this start has proved: bit d is depth d.
struct Passed {uint32_t timer, alarm;};
constexpr bool allowed(const Passed &p, const wuji_deep_ask &a) {
    if (!a.depth) return true;
    const uint32_t before = 1u << (a.depth - 1);
    if (!(p.timer & before) || (a.depth > 1 && !(p.alarm & before))) return false;
    return p.timer >> a.depth & 1u || a.seconds <= kFirstMostS;
}

enum By : uint32_t {ByNone, ByTimer, ByAlarm, ByKey, ByLine};
constexpr By wokenBy(const wuji_deep_wake &w, bool alarm) {      // ArmCpu's reasons: 1 a line, 2 the timer
    return w.reason == 2 ? ByTimer : w.reason != 1 ? ByNone : w.key ? ByKey : alarm ? ByAlarm : ByLine;
}
struct Calls {uint32_t calls, ok; int32_t rc;};
enum Lack : uint32_t {Nothing, LackStats, LackPsci, LackWake, LackDepth};
constexpr Lack lacking(const wuji_deep_ask &a, By by, const Calls &c, const Proof (&p)[Socs]) {
    if (a.depth && (!c.calls || c.ok != c.calls)) return LackPsci;
    if (by != (a.by_alarm ? ByAlarm : ByTimer)) return LackWake;
    for (const Proof &one : p) if (!one.valid) return LackStats;
    if (a.depth >= 3 && (!p[Apss].times || !p[Apss].ticks)) return LackDepth;
    if (a.depth >= 4 && (!p[Cxsd].times || !p[Cxsd].ticks || !p[Ddr].times || !p[Ddr].ticks)) return LackDepth;
    return Nothing;
}

// "DEPTH SECONDS [timer|rtc] [DEVICE]", and a newline perhaps. 0 or EINVAL. deviceAt: a word's device, from 1; 0: none.
constexpr bool wordOver(char c) {return !c || c == '\n' || c == ' ';}
constexpr bool wordIs(const char *t, const char *w) {
    while (*w) if (*t++ != *w++) return false;
    return wordOver(*t);
}
template <class DeviceAt> constexpr int parse(const char *t, wuji_deep_ask &a, const char *timer, const char *rtc, DeviceAt deviceAt) {
    uint32_t s = 0, digits = 0;
    if (t[0] < '0' || t[0] > '4' || t[1] != ' ') return 22;
    a = {(uint32_t)(t[0] - '0'), 0, 0, 0, 0};
    for (t += 2; *t >= '0' && *t <= '9'; ++t) {
        if (++digits > 4) return 22;
        s = s * 10 + (uint32_t)(*t - '0');
    }
    if (!digits || !wordOver(*t)) return 22;
    for (bool first = true; *t == ' '; first = false) {
        ++t;
        const bool alarm = wordIs(t, rtc);
        if (first && (alarm || wordIs(t, timer))) a.by_alarm = alarm;
        else if (a.device || a.depth > 3 || !(a.device = deviceAt(t))) return 22;      // depth 4 takes them all
        while (!wordOver(*t)) ++t;
    }
    if (*t && t[1]) return 22;
    a.seconds = s;
    a.backup = a.by_alarm ? kBackupS : 0;
    return s < 5 || s > (a.by_alarm ? 8 : kLongestS) ? 22 : 0;
}
}  // namespace wuji_deep
