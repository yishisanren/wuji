// SPDX-License-Identifier: BSD-2-Clause-Patent
// Did it sleep, and how deep? The counters the power firmware keeps (Linux drivers/soc/qcom/qcom_stats.c), before and after one round, and what they
// prove. Rules only: WujiDeep.cpp and the host tests include it.
#pragma once
#include <stdint.h>

namespace wuji_deep {
constexpr uint32_t kHz = 19200000;                              // the system counter's and the firmware's; kern.wuji_sleep counts 24 MHz ticks
enum Soc : uint32_t {Apss, Cxsd, Ddr, Aosd, Socs};
constexpr char kSoc[Socs][5] = {"apss", "cxsd", "ddr", "aosd"};
constexpr uint32_t fourCc(const char (&t)[5]) {return (uint32_t)t[0] | (uint32_t)t[1] << 8 | (uint32_t)t[2] << 16 | (uint32_t)t[3] << 24;}
constexpr uint32_t kSocType[Socs] = {fourCc("apss"), fourCc("cxsd"), fourCc("ddr "), fourCc("aosd")};
constexpr uint32_t kStatsAt[Socs] = {0, 0x68, 0x88, 0x48};     // the AOP's window 0xc3f0000; apss is in SMEM

struct Stat {uint32_t type, count; uint64_t in, out, total;};   // struct sleep_stats: ticks of the last entry and exit, and of all of them
template <class Word> Stat statOf(Word word) {                  // word(0..7)
    const auto two = [&](uint32_t i) {const uint32_t low = word(i); return (uint64_t)word(i + 1) << 32 | low;};
    return {word(0), word(1), two(2), two(4), two(6)};
}
// apss (SMEM 631): Linux qcom_stats.c does not require a FourCC; SM8850 writes stat_type=1 (earlier firmware 0). The others have their names.
constexpr bool named(const Stat &s, Soc which) {return s.type == kSocType[which] || (which == Apss && s.type <= 1);}
constexpr bool asleep(const Stat &s) {return s.in > s.out;}

// Two readings and the round between them, all in ticks. Not valid is no evidence at all, which is not the same as no sleep.
struct Proof {bool valid; uint32_t times; uint64_t ticks;};
constexpr Proof proofOf(const Stat &before, const Stat &after, Soc which, uint64_t from, uint64_t to) {
    const Proof none = {false, 0, 0};
    const uint64_t slack = kHz / 100;                           // the firmware's stamps are taken a little beside ours
    if (!named(before, which) || !named(after, which) || to <= from) return none;
    if ((!before.count && before.total) || (!after.count && after.total)) return none;
    if (after.count < before.count || after.total < before.total) return none;
    const uint32_t times = after.count - before.count;
    const uint64_t ticks = after.total - before.total;
    if (!times) return ticks || after.in != before.in || after.out != before.out ? none : Proof{true, 0, 0};
    if (ticks > to - from + slack || after.out < after.in) return none;                              // awake again as it is read
    if (after.in + slack < from || after.out > to + slack) return none;                              // the last one was in this round
    return {true, times, ticks};
}
constexpr uint32_t permille(const Proof &p, uint64_t from, uint64_t to) {return p.valid && to > from ? (uint32_t)(p.ticks * 1000 / (to - from)) : 0;}
}  // namespace wuji_deep
