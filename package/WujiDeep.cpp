// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, OPPO Pad Mini (OPD2515) Native macOS Port contributors. All rights reserved.
// The deep sleep, one asked for round at a time: kern.wuji_deep="DEPTH SECONDS [timer|rtc] [DEVICE]", only with the boot-arg wuji-deep=1. WujiSleep.cpp
// owns the round, stops and starts the drivers, takes the other cores down and asks here at the places WujiDeepComponent.h lists. Depth 0 waits as ever and only
// counts; 1 the core's C4; 2 the clusters off (CL5); 3 the chip's own deepest state (SS3) with every power vote kept; 4 the votes gone as well.
// With a DEVICE (depths 0 to 3) that one loses its power too, so that its way back is tried before all of them go; such a round proves no depth.
// The way down and back follows OPPO-Pad-Mini-macOS-Release 5e9f506c, board/opd2515/package/Opd2515Sleep.cpp and Opd2515Lpm.cpp; names, addresses and
// state numbers are this tablet's (wuji.dts, and what 5515 has shown).
// Between enter and leave there is one core, its interrupts off: no lock, no allocation, no log, no wait without an end. What cannot be put back there
// is told by back, and WujiSleep.cpp lets the watchdog end it; a storage that is not as it was is reset at once, before any command goes to it.
#include "WujiDeep.h"
#include "QcomSmem.h"
#include "Sm8850Platform/Sm8850RpmhSleep.h"
#include "WujiDeepAlarm.h"
#include "WujiDeepComponent.h"
#include "WujiDeepPlan.h"
#include "WujiDeepStats.h"
#include "WujiDeepUfs.h"
#include "WujiDeepVotes.h"
#include "WujiMemory.h"

extern "C" {
int64_t armcpu_psci_call(uint64_t fn, uint64_t a, uint64_t b, uint64_t c);                            // ArmCpu
int64_t wuji_scm_call(uint64_t fn, uint64_t args, uint64_t x2, uint64_t x3, uint64_t *value);    // WujiGpu.c
void boot_reset_finish(int off) __attribute__((noreturn));                                       // BootReset.c: also stops the watchdog's pings
int wuji_spmi_read8(uint32_t ppid, uint8_t reg, uint8_t *value), wuji_spmi_write8(uint32_t ppid, uint8_t reg, uint8_t value);   // ButtonProbe.cpp
int wuji_spmi_open(uint32_t ppid, volatile uint32_t **read, volatile uint32_t **write, uint32_t *owner, uint32_t *claims);
int wuji_rpmh_find(const char *name, QcomRpmhResource *out);                                     // Sm8850Rpmh.c
int wuji_rpmh_write(const uint32_t *addresses, const uint32_t *values, unsigned count, unsigned *tcs);
extern const uint64_t wuji_deep_tag;                                                             // WujiDeepKext.c
}

namespace {
using namespace wuji_deep;

#ifndef WUJI_DEEP_HOST_TEST
uint32_t rd(volatile uint32_t *at) {uint32_t v; __asm__ volatile("ldr %w0, [%1]\n\tdsb ld" : "=r"(v) : "r"(at) : "memory"); return v;}
void wr(volatile uint32_t *at, uint32_t v) {__asm__ volatile("dsb st\n\tstr %w0, [%1]\n\tdsb sy" :: "r"(v), "r"(at) : "memory");}
uint64_t counter() {uint64_t v; __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(v)); return v;}
// When the virtual timer will ring, ~0: never.
uint64_t rings() {
    uint64_t control, at;
    __asm__ volatile("isb\n\tmrs %0, cntv_ctl_el0\n\tmrs %1, cntv_cval_el0" : "=r"(control), "=r"(at));
    return (control & 3) == 1 ? at : ~0ull;
}
void waitOn() {__asm__ volatile("dsb sy\n\twfi\n\tisb" ::: "memory");}
#endif
uint64_t usNow() {return counter() * 5 / 96;}                    // 19.2 MHz
void spin(uint32_t us) {const uint64_t from = usNow(); while (usNow() - from <= us) {}}

constexpr uint64_t kGcc = 0x00100000, kUfs = 0x01d84000, kUfsClocks = 0x00077000, kSmmu = 0x15000000, kAop = 0x0c3f0000, kSmem = 0x81d00000, kDload = 0x01fd9000;
constexpr uint32_t kGccBytes = 0x1f0000, kUfsBytes = 0x3000, kSmmuBytes = 0x100000, kAopBytes = 0x1000, kSmemBytes = 0x200000;
constexpr uint32_t kUfsStream = 0x60;                            // wuji.dts ufshc iommus
constexpr uint16_t kApssItem = 631;                              // qcom_stats.c, in the partition of all hosts
constexpr uint32_t kDumpBits = 0x31;                             // full dump, small dump, and the old one's

// What the storage controller finds its memory by: its lists' addresses, and the way of its stream through the SMMU.
constexpr uint32_t kRouteMost = 20;
struct Route {uint32_t at[kRouteMost], value[kRouteMost], count, lists[7]; bool there;};

const wuji_deep_device *const kDevices[] = {&wuji_deep_gpu, &wuji_deep_radio, &wuji_deep_sound, &wuji_deep_media, &wuji_deep_display, &wuji_deep_usb,
                                            &wuji_deep_soccp};   // in the order they lose their power; the console as late as can be
constexpr unsigned kDeviceCount = sizeof kDevices / sizeof kDevices[0];

// One round's, cleared as the next one begins.
struct Shown {                                                   // what kern.wuji_deep tells
    wuji_deep_ask ask;
    uint32_t number;
    const char *state, *why;
    int32_t rc;
    int32_t rest[kDeviceCount], back[kDeviceCount];
    wuji_deep_look look[kDeviceCount];
    uint32_t kept, missing, put;
    const char *bad;
    wuji_deep_wake wake;
    bool left, rang;
    int32_t osi, ufs, ufsStep;
    Calls calls;
    uint64_t from, to;
    Stat before[Socs], after[Socs];
    uint32_t alarmS;
    Passed passed;
};
struct Round : Shown {
    Votes votes;
    Found found;
    Route route;
    uint32_t dload;
    bool dumpOff, claimed, entered, stuck, alarmLate, mended;
    int32_t enterRc;
    const char *enterWhy;
    uint32_t commands[2 * kPerSet];                              // the wake sets' answers
};
struct Deep {
    volatile uint32_t *gcc, *ufs, *smmu, *aop, *apss, *alarm;
    QcomSmem smem;
    bool mapped;
    Passed passed;
    SuspendMode mode;
    wuji_deep_ufs::State storage;
    wuji_deep_clock::State clock;
    wuji_rpmh_sleep rsc;
    Round r;
} D;
// One writer at a time: the round's, whoever has it. Readers take no lock.
typedef uint64_t __attribute__((may_alias)) Word;
static_assert(!(sizeof(Shown) % 8) && alignof(Shown) == 8, "Shown is copied by words");
struct {uint32_t seq; Word words[sizeof(Shown) / 8];} gShown;
void publish() {
    D.r.put = D.r.votes.count;
    D.r.passed = D.passed;
    const uint32_t seq = __atomic_load_n(&gShown.seq, __ATOMIC_RELAXED);
    __atomic_store_n(&gShown.seq, seq + 1, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    const Word *const from = reinterpret_cast<const Word *>(static_cast<const Shown *>(&D.r));
    for (unsigned i = 0; i < sizeof(Shown) / 8; ++i) __atomic_store_n(&gShown.words[i], from[i], __ATOMIC_RELAXED);
    __atomic_store_n(&gShown.seq, seq + 2, __ATOMIC_RELEASE);
}
bool shown(Shown &to) {
    const uint32_t seq = __atomic_load_n(&gShown.seq, __ATOMIC_ACQUIRE);
    if (seq & 1) return false;
    Word *const at = reinterpret_cast<Word *>(&to);
    for (unsigned i = 0; i < sizeof(Shown) / 8; ++i) at[i] = __atomic_load_n(&gShown.words[i], __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return __atomic_load_n(&gShown.seq, __ATOMIC_RELAXED) == seq;
}
struct Tells {~Tells() {publish();}};

struct Sets {                                                    // WujiDeepVotes.h's Io
    uint32_t rd(uint32_t at) {return ::rd(D.rsc.rsc + (D.rsc.tcs_block + at) / 4);}
    void wr(uint32_t at, uint32_t v) {::wr(D.rsc.rsc + (D.rsc.tcs_block + at) / 4, v);}
};
struct Clock {                                                   // WujiDeepAlarm.h's
    int read8(uint32_t ppid, uint8_t reg, uint8_t *v) {return wuji_spmi_read8(ppid, reg, v);}
    int write8(uint32_t ppid, uint8_t reg, uint8_t v) {return wuji_spmi_write8(ppid, reg, v);}
    uint32_t chan(uint32_t at) {return rd(D.alarm + at / 4);}
    void chan(uint32_t at, uint32_t v) {wr(D.alarm + at / 4, v);}
};

// The first match of a stream, and the context bank it leads to (SMMUv2; as WujiUsbBank.cpp and TouchProbe.cpp read it).
bool routeRead(Route &r) {
    const uint32_t id0 = rd(D.smmu + 0x20 / 4), id1 = rd(D.smmu + 0x24 / 4), slots = id0 & 255, pages = 2u << (id1 >> 28 & 7), page = id1 >> 31 ? 0x10000 : 0x1000;
    const auto keep = [&](uint32_t at) {if (r.count < kRouteMost) {r.at[r.count] = at; r.value[r.count++] = rd(D.smmu + at / 4);}};
    r.there = false;
    r.count = 0;
    for (uint32_t n = 0; n < slots && n < 128; ++n) {
        const uint32_t match = rd(D.smmu + (0x800 + 4 * n) / 4), to = rd(D.smmu + (0xc00 + 4 * n) / 4), bank = to & 255;
        if (!(match >> 31) || (kUfsStream ^ match) & ~(match >> 16) & 0x7fff) continue;
        keep(0);
        keep(0x800 + 4 * n);
        keep(0xc00 + 4 * n);
        r.there = true;
        if (to >> 16 & 3) break;                                 // it passes, or faults: no bank
        const uint32_t cb = (pages + bank) * page;
        r.there = cb + 0x40 <= kSmmuBytes;
        if (!r.there) break;
        keep(page + 4 * bank);                                   // CBAR, CBA2R
        keep(page + 0x800 + 4 * bank);
        static constexpr uint32_t kBank[] = {0x0, 0x10, 0x20, 0x24, 0x28, 0x2c, 0x30, 0x38, 0x3c};
        for (const uint32_t at : kBank) keep(cb + at);
        break;
    }
    return r.there;
}
constexpr uint32_t kLists[] = {wuji_deep_ufs::kListLow, wuji_deep_ufs::kListHigh, wuji_deep_ufs::kListRun, wuji_deep_ufs::kTaskLow, wuji_deep_ufs::kTaskHigh,
                               wuji_deep_ufs::kTaskRun, wuji_deep_ufs::kHce};
bool routeSame() {
    const Route &r = D.r.route;
    for (uint32_t i = 0; i < r.count; ++i) if (rd(D.smmu + r.at[i] / 4) != r.value[i]) return false;
    for (unsigned i = 0; i < 7; ++i) if (rd(D.ufs + kLists[i] / 4) != r.lists[i]) return false;
    return r.there;
}
struct Storage {                                                 // WujiDeepUfs.h's
    uint32_t hc(uint32_t at) {return rd(D.ufs + at / 4);}
    void hc(uint32_t at, uint32_t v) {wr(D.ufs + at / 4, v);}
    uint32_t gcc(uint32_t at) {return rd(D.gcc + (kUfsClocks + at) / 4);}
    void gcc(uint32_t at, uint32_t v) {wr(D.gcc + (kUfsClocks + at) / 4, v);}
    uint64_t us() {return usNow();}
    void waitUs(uint32_t n) {spin(n);}
    bool beforeWake() {return routeSame();}
};

Stat look(unsigned which) {
    volatile uint32_t *const at = which == Apss ? D.apss : D.aop + kStatsAt[which] / 4;
    return statOf([at](uint32_t i) {return rd(at + i);});
}
// The firmware may be writing: twice the same (at most 9 readings total), or nobody knows.
bool lookStable(unsigned which, Stat &s) {
    s = look(which);
    for (unsigned n = 0; n < 8; ++n) {
        const Stat again = look(which);
        if (!memcmp(&s, &again, sizeof s)) return true;
        s = again;
    }
    return false;
}
bool map() {
    if (D.mapped) return true;
    D.gcc = static_cast<volatile uint32_t *>(wuji_registers(kGcc, kGccBytes));
    D.ufs = static_cast<volatile uint32_t *>(wuji_registers(kUfs, kUfsBytes));
    D.smmu = static_cast<volatile uint32_t *>(wuji_registers(kSmmu, kSmmuBytes));
    D.aop = static_cast<volatile uint32_t *>(wuji_registers(kAop, kAopBytes));
    D.smem = {static_cast<volatile uint8_t *>(wuji_registers(kSmem, kSmemBytes)), kSmemBytes};
    D.mapped = D.gcc && D.ufs && D.smmu && D.aop && D.smem.base;
    return D.mapped;
}
// Shared memory's item, 0: it is not there, or too short.
volatile uint32_t *item(uint16_t host, uint16_t remote, uint16_t number, int *rc) {
    QcomSmemPartition part;
    uint32_t at = 0, bytes = 0;
    *rc = D.smem.base ? qcom_smem_partition(&D.smem, host, remote, &part) : (int)QcomSmemNoTable;
    if (!*rc) *rc = qcom_smem_find(&D.smem, &part, number, &at, &bytes);
    if (!*rc && (bytes < sizeof(Stat) || at % 4)) *rc = QcomSmemCorrupt;
    return *rc ? nullptr : reinterpret_cast<volatile uint32_t *>(D.smem.base + at);
}
int statsReady() {
    int rc = 0;
    if (!D.apss && !(D.apss = item(QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, kApssItem, &rc))) {
        WUJI_LOG("wuji deep: item %u of shared memory: %d\n", kApssItem, rc);
        return ENXIO;
    }
    for (unsigned i = 0; i < Socs; ++i) {
        Stat s;
        if (lookStable(i, s) && named(s, (Soc)i) && (s.count || !s.total)) continue;
        WUJI_LOG("wuji deep: %s: type %#x count %u total %llu: not the counters\n", kSoc[i], s.type, s.count, (unsigned long long)s.total);
        return ENXIO;
    }
    return 0;
}

// ---- the votes ----
bool resource(const char *name, unsigned slave, uint32_t *address, uint32_t *top, int *err) {
    QcomRpmhResource r;
    *err = wuji_rpmh_find(name, &r);
    if (!*err && ((r.address >> 16 & 7) != slave || (slave == 3 && !r.level_count))) *err = EINVAL;
    if (*err) return false;
    *address = r.address;
    if (top) *top = r.level_count - 1;
    return true;
}
constexpr unsigned kArc = 3, kBcm = 5;                           // cmd-db slaves
const wuji_rpmh_seen *seenOf(uint32_t address) {
    for (uint32_t i = 0; i < D.rsc.count; ++i) if (D.rsc.seen[i].address == address) return &D.rsc.seen[i];
    return nullptr;
}
int claim() {
    const int err = wuji_rpmh_sleep_claim(&D.rsc);
    if (err) return err;
    D.r.claimed = true;
    // The device tree's sets, and room in each for ours.
    return D.rsc.sets > kWakeSet + kSetsEach && D.rsc.sets <= 16 && D.rsc.commands >= kPerSet ? 0 : ENODEV;
}
void unclaim() {
    if (D.r.claimed) wuji_rpmh_sleep_release();
    D.r.claimed = false;
}
int deny(const char *name, int err) {D.r.bad = name; return err;}
// What nobody of ours has voted for yet gets its vote now, while everything runs: rails before the nodes that need them.
int voteFirst() {
    int err = claim();
    unclaim();                                                   // only for what it has seen
    if (err) return deny("rsc", err);
    const auto one = [&](const char *name, uint32_t address, uint32_t value) {
        if (seenOf(address)) return 0;
        const int rc = wuji_rpmh_write(&address, &value, 1, nullptr);
        WUJI_LOG("wuji deep: %s had no vote of ours: %#x to %#x: %d\n", name, value, address, rc);
        return rc;
    };
    for (const auto &rail : kRail) {
        uint32_t address = 0, top = 0;
        if (!resource(rail, kArc, &address, &top, &err)) return deny(rail, err);
        if ((err = one(rail, address, top))) return deny(rail, err);
    }
    for (const Bus &b : kBus) {
        uint32_t address = 0;
        if (!resource(b.name, kBcm, &address, nullptr, &err)) {
            if (err == ENOENT) continue;
            return deny(b.name, err);
        }
        if (b.otherwise != kVoteBoot && (err = one(b.name, address, b.otherwise))) return deny(b.name, err);
    }
    return 0;
}
// Buses first, then the rails under them, as Linux's rpmh_flush and OPPO's Opd2515SleepVotes.h; the controller does them in this order both ways.
int tableMake() {
    Round &r = D.r;
    int err = 0;
    r.votes.count = 0;
    r.missing = r.kept = 0;
    for (const Bus &b : kBus) {
        uint32_t address = 0;
        if (!resource(b.name, kBcm, &address, nullptr, &err)) {
            if (err != ENOENT) return deny(b.name, err);
            r.missing++;
            continue;
        }
        const wuji_rpmh_seen *const seen = seenOf(address);
        if (!seen && b.otherwise != kVoteBoot) return deny(b.name, EIO);         // voteFirst has voted
        if (!r.votes.add(address, kVoteNone, seen ? seen->value : b.otherwise)) return deny(b.name, ENOSPC);
    }
    for (const auto &rail : kRail) {
        uint32_t address = 0;
        if (!resource(rail, kArc, &address, nullptr, &err)) return deny(rail, err);
        const wuji_rpmh_seen *const seen = seenOf(address);
        if (!seen) return deny(rail, EIO);
        if (!r.votes.add(address, 0, seen->value)) return deny(rail, ENOSPC);
    }
    for (uint32_t i = 0; i < D.rsc.count; ++i) {                 // a vote of ours on something that is not in the table stays, and is told
        const wuji_rpmh_seen &s = D.rsc.seen[i];
        const unsigned slave = s.address >> 16 & 7;
        if ((slave != kArc && slave != kBcm) || r.votes.has(s.address) || !(slave == kArc ? s.value : s.value & ~(1u << 30))) continue;
        r.kept++;
        WUJI_LOG("wuji deep: the vote %#x for %#x stays\n", s.value, s.address);
    }
    return 0;
}

// ---- a crash in the round must not wait for a computer in the boot loader's dump mode ----
constexpr uint64_t scmFn(uint32_t service, uint32_t command) {return 1ull << 30 | 2ull << 24 | service << 8 | command;}
int dumpRead(uint32_t *v) {
    uint64_t value = 0;
    const int64_t rc = wuji_scm_call(scmFn(5, 1), 1, kDload, 0, &value);
    *v = (uint32_t)value;
    return rc ? EIO : 0;
}
int dumpWrite(uint32_t v) {
    uint64_t ignored = 0;
    uint32_t now = 0;
    return wuji_scm_call(scmFn(5, 2), 2, kDload, v, &ignored) || dumpRead(&now) || now != v ? EIO : 0;
}
int dumpOff() {
    int err = dumpRead(&D.r.dload);
    if (err || !(D.r.dload & kDumpBits)) return err;
    D.r.dumpOff = true;
    return dumpWrite(D.r.dload & ~kDumpBits);
}
int dumpBack() {
    if (!D.r.dumpOff) return 0;
    const int err = dumpWrite(D.r.dload);
    D.r.dumpOff = err != 0;
    return err;
}

// ---- the round ----
int no(const char **why, const char *what, int err) {*why = what; return err;}
int ready(const char **why) {
    const wuji_deep_ask &a = D.r.ask;
    if (!allowed(D.passed, a)) return no(why, "order", EPERM);
    int idle = 0;
    if (a.depth >= 2 && PE_parse_boot_argn("pandora_idle", &idle, sizeof idle) && idle) return no(why, "idle", EBUSY);
    if (!map()) return no(why, "setup", ENXIO);
    if (const int err = statsReady()) return no(why, "stats", err);
    if (a.depth) {
        const int32_t features = (int32_t)armcpu_psci_call(kPsciFeatures, kPsciSuspend, 0, 0);
        if (features < 0 || (a.depth >= 2 && features != kSuspendFlags)) {
            D.r.calls.rc = features;
            return no(why, "psci", ENOTSUP);
        }
    }
    if (a.depth >= 2 && D.mode.known() == SuspendMode::Unknown) return no(why, "osi", EIO);
    if (a.depth >= 4) if (const int err = voteFirst()) return no(why, "votes", err);
    return 0;
}
void restSets() {
    Sets io;
    if (!setsBack(io, D.rsc.layout, D.r.found)) D.r.stuck = true;
}
void restStorage() {
    Storage io;
    const int rc = unpark(io, D.storage);
    if (rc < 0 || (rd(D.ufs + wuji_deep_ufs::kHcs / 4) & wuji_deep_ufs::kLinkUp) != wuji_deep_ufs::kLinkUp) boot_reset_finish(0);
}
// Everything enter did, the other way round.
void undo(unsigned depth) {
    if (depth < 3) return;
    restSets();
    restStorage();
}
int enter() {
    Round &r = D.r;
    const unsigned depth = r.ask.depth;
    const auto fail = [](const char *why, int err) {D.r.enterWhy = why; return err;};
    for (unsigned i = 0; i < kDeviceCount; ++i)
        if (r.rest[i] == 0 && kDevices[i]->off()) return fail(kDevices[i]->name, EBUSY);
    if (depth >= 3) {
        Storage io;
        r.ufs = park(io, D.storage);
        if (r.ufs) {
            r.ufsStep = 1;
            restStorage();
            return fail("ufs", EIO);
        }
    }
    if (depth >= 2) {
        const bool ours = D.mode.enter([](uint32_t mode) {return (int32_t)armcpu_psci_call(kPsciSetMode, mode, 0, 0);}, [] {spin(100);});
        r.osi = ours ? 1 : D.mode.rc() ? D.mode.rc() : -1;
        if (!ours) {
            undo(depth);
            return fail("osi", EIO);
        }
    }
    if (depth >= 3) {
        Sets io;
        setsKeep(io, D.rsc.layout, r.found);
        const int err = depth >= 4 ? setsWrite(io, D.rsc.layout, r.votes) : setsBusy(io, D.rsc.layout) ? EBUSY : setsOff(io, D.rsc.layout) ? 0 : EIO;
        if (err) {
            undo(depth);
            return fail("votes", err);
        }
    }
    for (unsigned i = 0; i < Socs; ++i) r.before[i] = look(i);
    r.from = counter();
    r.entered = true;
    return 0;
}
void judge(int error, const char *why) {
    Round &r = D.r;
    Proof p[Socs];
    for (unsigned i = 0; i < Socs; ++i) {
        p[i] = proofOf(r.before[i], r.after[i], (Soc)i, r.from, r.to);
        WUJI_LOG("wuji deep: %s: valid %d, %u times, %u permille of %llu us\n", kSoc[i], p[i].valid, p[i].times, permille(p[i], r.from, r.to),
                 (unsigned long long)((r.to - r.from) * 5 / 96));
    }
    static const char *const kLack[] = {nullptr, "stats", "psci", "wake", "depth"};
    if (r.enterRc) {r.rc = r.enterRc; r.why = r.enterWhy; return;}
    if (error || !r.entered || !r.left) {r.rc = error ? error : EIO; r.why = why ? why : "wake"; return;}
    const Lack lack = lacking(r.ask, wokenBy(r.wake, r.rang), r.calls, p);
    r.rc = lack ? EIO : 0;
    r.why = kLack[lack];
}
}  // namespace

// ---- for the devices ----
uint32_t wuji_deep_gcc(uint32_t at) {return D.gcc && at < kGccBytes ? rd(D.gcc + at / 4) : ~0u;}
enum wuji_deep_firmware wuji_deep_firmware(uint16_t host, uint16_t number, uint32_t *count) {
    static struct {uint16_t host, number; volatile uint32_t *at;} found[4];      // an item stays where it is, and off() has no time to look for it
    unsigned n = 0;
    while (n < 4 && found[n].at && (found[n].host != host || found[n].number != number)) ++n;
    int rc = 0;
    volatile uint32_t *const at = n < 4 && found[n].at ? found[n].at : item(QCOM_SMEM_HOST_APPS, host, number, &rc);
    if (!at) return rc == QcomSmemMissing ? WujiDeepNever : WujiDeepUnknown;
    if (n < 4) found[n] = {host, number, at};
    // The other side writes it in halves, and at any time: two readings in a row that say the same.
    Stat s = statOf([at](uint32_t i) {return rd(at + i);});
    for (unsigned tries = 0;; ++tries) {
        const Stat again = statOf([at](uint32_t i) {return rd(at + i);});
        if (again.count == s.count && again.in == s.in && again.out == s.out && again.total == s.total) break;
        if (tries == 8) return WujiDeepUnknown;
        s = again;
    }
    if (count) *count = s.count;
    return !s.count && (s.total || s.in || s.out) ? WujiDeepUnknown : asleep(s) ? WujiDeepAsleep : WujiDeepRuns;
}

// ---- WujiDeepComponent.h ----
int wuji_deep_parse(const char *text, struct wuji_deep_ask *ask) {
    int on = 0;
    const auto deviceAt = [](const char *word) {
        for (unsigned i = 0; i < kDeviceCount; ++i) if (wordIs(word, kDevices[i]->name)) return i + 1;
        return 0u;
    };
    if (const int err = parse(text, *ask, "timer", "rtc", deviceAt)) return err;
    return PE_parse_boot_argn("wuji-deep", &on, sizeof on) && on == 1 ? 0 : ENOTSUP;
}
int wuji_deep_begin(const struct wuji_deep_ask *ask, uint32_t round, int refused, const char **why) {
    Round &r = D.r;
    const Tells tells;
    memset(static_cast<void *>(&r), 0, sizeof r);
    r.ask = *ask;
    r.state = "refused";
    for (unsigned i = 0; i < kDeviceCount; ++i) r.rest[i] = r.back[i] = -1;
    r.rc = refused ? refused : ready(why);
    if (r.rc) {
        r.why = *why;
        WUJI_LOG("wuji deep: %u for %u s refused: %s %s: %d\n", ask->depth, ask->seconds, r.why ? r.why : "-", r.bad ? r.bad : "", r.rc);
        return r.rc;
    }
    r.number = round;
    r.state = "running";
    return 0;
}
// What one device may take of the time that is left: the others behind it keep their least. 0: none, and it is not asked.
static uint32_t share(uint64_t until, unsigned behind, uint32_t least) {
    const uint64_t now = usNow(), kept = 1000ull * least * behind;
    return now + kept < until ? (uint32_t)((until - now - kept) / 1000) : 0;
}
int wuji_deep_rest(uint32_t limit_ms, const char **why) {
    Round &r = D.r;
    const unsigned only = r.ask.device;
    if (r.mended) return ECANCELED;                              // the power manager has gone on without us
    if (r.ask.depth < 4 && !only) return 0;
    const uint64_t until = usNow() + limit_ms * 1000ull;
    for (unsigned i = only ? only - 1 : 0; i < (only ? only : kDeviceCount); ++i) {
        const wuji_deep_device &d = *kDevices[i];
        const uint32_t limit = share(until, only ? 0 : kDeviceCount - 1 - i, kRestLeastMs);
        const int rc = limit < kRestLeastMs ? ETIMEDOUT : d.rest(limit, &r.look[i]);       // enough for all of them, or none is asked
        r.rest[i] = r.look[i].rc = rc;
        publish();
        WUJI_LOG("wuji deep: %s at rest: %d, step %u: %#x %#x %#x %#x\n", d.name, rc, r.look[i].step, r.look[i].value[0], r.look[i].value[1],
                 r.look[i].value[2], r.look[i].value[3]);
        if (rc && (rc != ENXIO || only)) return no(why, d.name, rc);           // a device that is not there cannot be tried
    }
    return 0;
}
int wuji_deep_last(const char **why) {
    Round &r = D.r;
    const Tells tells;
    const unsigned depth = r.ask.depth;
    if (depth >= 2) if (const int err = dumpOff()) return no(why, "dump", err);
    if (depth >= 3) {
        if (!routeRead(r.route)) return no(why, "ufs", ENXIO);
        for (unsigned i = 0; i < 7; ++i) r.route.lists[i] = rd(D.ufs + kLists[i] / 4);
        int err = claim();
        if (err) return no(why, "votes", deny("rsc", err));
        if (depth >= 4 && (err = tableMake())) return no(why, "votes", err);
    }
    // The last, for from here on it runs. Without it a shallow round has the timer it always had.
    volatile uint32_t *read = nullptr, *write = nullptr;
    uint32_t owner = 0, claims = 0;
    int err = D.alarm ? 0 : wuji_spmi_open(wuji_deep_clock::kAlarm, &read, &write, &owner, &claims);
    if (!err && !D.alarm) {
        if (!owner && claims == 1 && write) D.alarm = write;
        else err = ENODEV;
    }
    Clock io;
    r.alarmS = r.ask.by_alarm ? r.ask.seconds : r.ask.seconds + kBackupS;
    if (!err) err = wuji_deep_clock::on(io, D.clock, r.alarmS);
    if (err) {
        WUJI_LOG("wuji deep: no alarm in %u s: %d (owner %u, claims %u)\n", r.alarmS, err, owner, claims);
        r.alarmS = 0;
        if (r.ask.by_alarm || depth >= 3 || D.clock.set) return no(why, "alarm", err < 0 ? EIO : err);
    }
    return 0;
}
int wuji_deep_enter(void) {
    Round &r = D.r;
    if (!r.entered && !r.enterRc) r.enterRc = enter();
    return r.enterRc;
}
int32_t wuji_deep_wait(void) {
    Round &r = D.r;
    if (!r.entered || r.left) return -1;
    if (!r.ask.depth) {waitOn(); return 0;}
    if (r.ask.depth >= 3) {                                      // the chip's timers are off too: the RSC wakes it, at (Linux rpmh_rsc_write_next_wakeup)
        const uint64_t at = rings();
        wr(D.rsc.rsc + 0x40 / 4, (uint32_t)at);
        wr(D.rsc.rsc + 0x38 / 4, ((uint32_t)(at >> 32) & 0xffffffu) | 1u << 31);
    }
    const int32_t rc = (int32_t)armcpu_psci_call(kPsciSuspend, kState[r.ask.depth], 0, 0);
    r.calls.calls++;
    if (rc) r.calls.rc = rc;
    else r.calls.ok++;
    return rc;
}
bool wuji_deep_alarm(void) {
    Clock io;
    if (D.clock.set && wuji_deep_clock::rang(io, D.clock)) D.r.rang = true;
    return D.r.rang;
}
int wuji_deep_leave(void) {
    Round &r = D.r;
    if (!r.entered) return r.enterRc ? r.enterRc : ENXIO;
    if (r.left) return 0;
    r.left = true;
    r.to = counter();
    for (unsigned i = 0; i < Socs; ++i) r.after[i] = look(i);
    (void)wuji_deep_alarm();
    if (r.ask.depth >= 4) {
        Sets io;
        for (uint32_t i = 0; i < r.votes.count; ++i)
            r.commands[i] = io.rd(setAt(D.rsc.layout, kWakeSet + i / kPerSet) + D.rsc.layout.cmd_stride * (i % kPerSet) + D.rsc.layout.cmd_data + 4);
    }
    undo(r.ask.depth);
    return 0;
}
int wuji_deep_back(uint32_t limit_ms, const char **why) {
    Round &r = D.r;
    if (r.mended) return 0;                                      // before publish: whoever came first may be past us by now
    publish();
    unclaim();
    const uint64_t until = usNow() + limit_ms * 1000ull;
    int first = 0;
    const auto note = [&](const char *what, int err) {
        if (!err) return;
        WUJI_LOG("wuji deep: %s is not back: %d\n", what, err);
        if (!first) {first = err; *why = what;}
    };
    if (r.enterRc) WUJI_LOG("wuji deep: not entered: %s: %d (osi %d, ufs %d)\n", r.enterWhy, r.enterRc, r.osi, r.ufs);
    if (r.ask.depth >= 4 && r.left)
        for (uint32_t i = 0; i < r.votes.count; ++i)
            WUJI_LOG("wuji deep: vote %#x: %#x, then %#x: %#x\n", r.votes.v[i].address, r.votes.v[i].sleep, r.votes.v[i].wake, r.commands[i]);
    note("votes", r.stuck ? EIO : 0);
    Clock io;
    note("alarm", wuji_deep_clock::off(io, D.clock));
    note("dump", dumpBack());
    for (unsigned i = kDeviceCount; i--;) {
        const wuji_deep_device &d = *kDevices[i];
        if (r.rest[i] == EIO) note(d.name, EIO);                 // gone half way, and it could not undo that
        if (r.rest[i]) continue;                                 // it never went, or has undone it
        if (first && &d != &wuji_deep_usb) continue;             // the reset is next: only the console is still worth it
        unsigned behind = 0;
        for (unsigned j = 0; j < i && !first; ++j) behind += !r.rest[j];
        const uint32_t limit = share(until, behind, kBackLeastMs);
        const int rc = limit ? d.back(limit, &r.look[i]) : ETIMEDOUT;
        r.back[i] = r.look[i].rc = rc;
        publish();
        WUJI_LOG("wuji deep: %s has power again: %d, step %u: %#x %#x %#x %#x\n", d.name, rc, r.look[i].step, r.look[i].value[0], r.look[i].value[1],
                 r.look[i].value[2], r.look[i].value[3]);
        note(d.name, rc);
    }
    r.mended = !first;
    return first;
}
void wuji_deep_end(enum wuji_deep_end how, int error, const char *why, const struct wuji_deep_wake *wake) {
    Round &r = D.r;
    if (!r.number) return;                                       // refused before it was a round
    const Tells tells;
    if (how == WujiDeepConfirmed) {
        if (r.state == nullptr || strcmp(r.state, "good") || r.ask.device) return;
        (r.ask.by_alarm ? D.passed.alarm : D.passed.timer) |= 1u << r.ask.depth;
        return;
    }
    if (wake) r.wake = *wake;
    if (how == WujiDeepCancelled) {r.rc = error ? error : ECANCELED; r.why = why;}
    else judge(how == WujiDeepFailed && !error ? EIO : error, why);
    r.state = r.rc ? "bad" : "good";
    WUJI_LOG("wuji deep: round %u, %u for %u s: %s, %s: %d\n", r.number, r.ask.depth, r.ask.seconds, r.state, r.why ? r.why : "-", r.rc);
}

namespace {
struct Text {
    char *p;
    size_t size, n;
    __attribute__((format(printf, 2, 3))) void put(const char *format, ...) {
        __builtin_va_list values;
        __builtin_va_start(values, format);
        const int wrote = vsnprintf(p + n, size - n, format, values);
        __builtin_va_end(values);
        if (wrote > 0) n = n + (size_t)wrote < size ? n + (size_t)wrote : size - 1;
    }
};
}  // namespace
size_t wuji_deep_text(char *text, size_t size, bool ready) {
    static const char *const kBy[] = {"none", "timer", "alarm", "key", "line"};
    Shown r;
    int on = 0;
    if (!size) return 0;
    for (unsigned n = 0; !shown(r); ++n) {
        if (n >= 100) return 0;
        IOSleep(1);
    }
    Text t = {text, size, 0};
    const auto word = [](const char *w) {return w ? w : "-";};
    const bool deep = PE_parse_boot_argn("wuji-deep", &on, sizeof on) && on == 1;
    t.put("deep v=1 ready=%d component=1 tag=%016llx passed_timer=%#x passed_rtc=%#x\n", ready && deep, (unsigned long long)wuji_deep_tag, r.passed.timer, r.passed.alarm);
    t.put("round=%u depth=%u source=%s seconds=%u state=%s rc=%d why=%s\n", r.number, r.ask.depth, r.ask.by_alarm ? "rtc" : "timer", r.ask.seconds,
          r.state ? r.state : "none", r.rc, word(r.why));
    t.put("psci id=%#x osi=%d calls=%u ok=%u rc=%d\n", kState[r.ask.depth], r.osi, r.calls.calls, r.calls.ok, r.calls.rc);
    t.put("wake by=%s alarm_s=%u alarm=%d key=%u\n", kBy[wokenBy(r.wake, r.rang)], r.alarmS, r.rang, r.wake.key);
    const uint64_t to = r.left ? r.to : r.from;
    for (unsigned i = 0; i < Socs; ++i) {
        const Stat &b = r.before[i], &a = r.after[i];
        const Proof p = proofOf(b, a, (Soc)i, r.from, to);
        t.put("stat name=%s valid=%d hz=%u window=%llu count=%u:%u total=%llu:%llu in=%llu:%llu out=%llu:%llu\n", kSoc[i], r.left && p.valid, kHz,
              (unsigned long long)(to - r.from), b.count, a.count, (unsigned long long)b.total, (unsigned long long)a.total, (unsigned long long)b.in,
              (unsigned long long)a.in, (unsigned long long)b.out, (unsigned long long)a.out);
    }
    t.put("votes put=%u kept=%u missing=%u bad=%s\n", r.put, r.kept, r.missing, word(r.bad));
    t.put("ufs rc=%d step=%d\n", r.ufs, r.ufsStep);
    for (unsigned i = 0; i < kDeviceCount; ++i) {
        const wuji_deep_look &l = r.look[i];
        const bool asked = r.state != nullptr;
        t.put("dev name=%s rest=%d back=%d step=%u v=%#x,%#x,%#x,%#x\n", kDevices[i]->name, asked ? r.rest[i] : -1, asked ? r.back[i] : -1, l.step, l.value[0],
              l.value[1], l.value[2], l.value[3]);
    }
    t.put("end\n");
    return t.n;
}

// ---- the device this file looks after ----
namespace {
// The charger's processor: never stopped by us, and its firmware sleeps by itself. Only looked at: awake it keeps the chip up.
int soccpRest(uint32_t limit_ms, wuji_deep_look *look) {
    uint32_t first = 0, now = 0;
    const uint64_t until = usNow() + (limit_ms < 3000 ? limit_ms : 3000) * 1000ull;
    enum wuji_deep_firmware is = wuji_deep_firmware(19, 607, &first);
    for (;; is = wuji_deep_firmware(19, 607, &now)) {
        look->step = 1;
        look->value[0] = is;
        look->value[1] = first;
        look->value[2] = now;
        if (is == WujiDeepNever || is == WujiDeepUnknown) return ENOTSUP;        // it charges the battery: it does run
        if (is == WujiDeepAsleep || (now && now != first)) return 0;
        if (usNow() >= until) return ETIMEDOUT;
        IOSleep(20);
    }
}
int nothing(void) {return 0;}
int nothingBack(uint32_t, wuji_deep_look *) {return 0;}
}  // namespace
extern "C" const wuji_deep_device wuji_deep_soccp = {"soccp", soccpRest, nothing, nothingBack};
