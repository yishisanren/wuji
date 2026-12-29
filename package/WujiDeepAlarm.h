// SPDX-License-Identifier: BSD-2-Clause-Patent
// The PMIC's clock alarm as a wake source (Linux rtc-pm8xxx.c pmk8350_regs, qpnpint of spmi-pmic-arb.c): peripheral 0x62, its interrupt 1, on the line of
// the power key (GIC 778, PDC pin 1). Steps only: WujiDeep.cpp and the host tests include it, each with its own Io: read8(ppid, reg, *value),
// write8(ppid, reg, value): 0 or not; chan(offset), chan(offset, value): the peripheral's read-write channel at the arbiter.
#pragma once
#include <stdint.h>

namespace wuji_deep_clock {
constexpr uint32_t kClock = 0x061, kAlarm = 0x062;              // rtc@6100, rtc@6200
constexpr uint8_t kNow = 0x48, kWhen = 0x40, kCtrl = 0x46, kOn = 0x80, kClear = 0x48, kClearOn = 0x01;
constexpr uint8_t kSetType = 0x11, kPolHigh = 0x12, kPolLow = 0x13, kLatchedClr = 0x14, kEnSet = 0x15, kEnClr = 0x16, kBit = 0x02;
constexpr uint32_t kAccEnable = 0x100, kIrqStatus = 0x104, kIrqClear = 0x108;
constexpr uint8_t kSaved[] = {kSetType, kPolHigh, kPolLow, kWhen, kWhen + 1, kWhen + 2, kWhen + 3};
struct State {uint8_t saved[sizeof kSaved], enabled; uint32_t access; bool set;};

template <class Io> int put(Io &io, uint8_t reg, uint8_t value) {
    uint8_t now = 0;
    if (io.write8(kAlarm, reg, value) || io.read8(kAlarm, reg, &now)) return 5;
    return now == value ? 0 : 5;
}
template <class Io> int seconds(Io &io, uint32_t *now) {        // four reads of a counter that runs
    for (unsigned n = 0; n < 3; ++n) {
        uint8_t b[4], again = 0;
        for (uint8_t i = 0; i < 4; ++i) if (io.read8(kClock, kNow + i, &b[i])) return 5;
        if (io.read8(kClock, kNow, &again)) return 5;
        if (again < b[0]) continue;
        *now = b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
        return 0;
    }
    return 5;
}
// Everything as it was found. 0, or something of ours is still there.
template <class Io> int off(Io &io, State &s) {
    if (!s.set) return 0;
    int err = put(io, kCtrl, 0);
    if (!s.enabled) {
        uint8_t now = kBit;
        if (io.write8(kAlarm, kEnClr, kBit) || io.read8(kAlarm, kEnSet, &now) || now & kBit) err = 5;
    }
    if (io.write8(kAlarm, kClear, kClearOn) || io.write8(kAlarm, kLatchedClr, kBit)) err = 5;
    for (unsigned i = 0; i < sizeof kSaved; ++i) if (put(io, kSaved[i], s.saved[i])) err = 5;
    io.chan(kIrqClear, kBit);
    io.chan(kAccEnable, s.access);
    if (io.chan(kIrqStatus) & kBit) err = 5;
    s.set = err != 0;
    return err;
}
// 0; 16: somebody has set an alarm of his own, which stays; else nothing of ours is left if it can be helped.
template <class Io> int on(Io &io, State &s, uint32_t after) {
    uint8_t ctrl = 0;
    uint32_t now = 0;
    if (s.set) return 16;
    if (io.read8(kAlarm, kCtrl, &ctrl)) return 5;
    if (ctrl & kOn) return 16;
    for (unsigned i = 0; i < sizeof kSaved; ++i) if (io.read8(kAlarm, kSaved[i], &s.saved[i])) return 5;
    if (io.read8(kAlarm, kEnSet, &s.enabled) || seconds(io, &now)) return 5;
    s.enabled &= kBit;
    if (now > UINT32_MAX - after) return 5;
    s.access = io.chan(kAccEnable);
    s.set = true;
    const uint32_t when = now + after;
    int err = io.write8(kAlarm, kClear, kClearOn) ? 5 : 0;
    for (uint8_t i = 0; !err && i < 4; ++i) err = put(io, kWhen + i, (uint8_t)(when >> 8 * i));
    // A rising edge, as the device tree has it. The type before the enable: a level that is up would latch at once.
    if (!err) err = put(io, kSetType, s.saved[0] | kBit);
    if (!err) err = put(io, kPolHigh, s.saved[1] | kBit);
    if (!err) err = put(io, kPolLow, s.saved[2] & (uint8_t)~kBit);
    if (!err) err = io.write8(kAlarm, kLatchedClr, kBit) ? 5 : 0;
    if (!err) {
        uint8_t is = 0;
        err = io.write8(kAlarm, kEnSet, kBit) || io.read8(kAlarm, kEnSet, &is) || !(is & kBit) ? 5 : 0;
    }
    if (!err) {
        io.chan(kIrqClear, kBit);
        io.chan(kAccEnable, s.access | 1u);
        err = !(io.chan(kAccEnable) & 1u) || io.chan(kIrqStatus) & kBit ? 5 : 0;
    }
    if (!err) err = put(io, kCtrl, kOn);
    // Too late already: the bus took its time.
    if (!err) err = seconds(io, &now) || now >= when ? 5 : 0;
    if (err) (void)off(io, s);
    return err;
}
template <class Io> bool rang(Io &io, const State &s) {return s.set && io.chan(kIrqStatus) & kBit;}
}  // namespace wuji_deep_clock
