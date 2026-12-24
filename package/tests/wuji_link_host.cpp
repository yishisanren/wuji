// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of WujiDsiLink.c alone, on wuji_link_model.h: its writes against the vendor's own order (wuji_link_ref.txt), and what is left after each step has
// failed, once or for good, or came too late. usage: t <wuji_link_ref.txt>
#include <errno.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>
static uint64_t gNow = 1000000000;
static uint32_t gSeed = 1;
static uint32_t rnd(uint32_t n) {gSeed ^= gSeed << 13; gSeed ^= gSeed >> 17; gSeed ^= gSeed << 5; return gSeed % n;}
[[noreturn]] static void failed(int line, const char *what);
#define CHECK(x) do {if (!(x)) failed(__LINE__, #x);} while (0)
static void place() {gNow += rnd(300);}
static uint32_t gStatus;                         // DSI0's
static bool linkIdle() {return !(gStatus & 7);}
static unsigned gStep;
static bool gHandsOff;
#include "wuji_link_model.h"
static std::string gText;
static void failed(int line, const char *what) {fprintf(stderr, "%s\nline %d: FAILED %s (seed %u)\n", gText.c_str(), line, what, gSeed); _exit(1);}
typedef uintptr_t vm_offset_t, vm_size_t;
typedef int IOReturn;
uint64_t mach_absolute_time() {return gNow;}
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t;}
void IOLogv(const char *format, va_list ap) {char t[1024]; vsnprintf(t, sizeof t, format, ap); gText += t;}
void IOSleep(unsigned ms) {gNow += ms * 1000000ull;}
void delay(unsigned us) {gNow += us * 1000ull;}
extern "C" vm_offset_t ml_io_map(vm_offset_t pa, vm_size_t n) {const uintptr_t va = linkMap(pa, n); CHECK(va); return va;}
static uint32_t gError;                          // new bits in one of DSI0's words
extern "C" uint32_t wuji_backlight_dsi0_read(uint32_t reg) {
    CHECK(linkClocked());
    return reg == 8 ? gStatus : reg == 0xb4 ? 0x100 | gError : reg == 0xc ? 0x33333333 : reg == 0x120 ? 0x10000 : 0;
}
#include "WujiLog.h"
#include "link.inc"

static void every(void (*run)(unsigned), unsigned n, const char *what) {   // each on its own tablet
    for (unsigned k = 0; k < n; ++k) for (unsigned seed = 1; seed <= 12; ++seed) {
        const pid_t child = fork();
        if (!child) {
            alarm(20);
            gSeed = (k * 977 + seed) * 2654435761u | 1u;
            for (int i = 0; i < 8; ++i) (void)rnd(2);
            lk.sleepy = seed & 1;
            lk.wipes = seed & 2;
            if (seed & 4) lk.gate |= 0x2a0; else if (seed & 8) lk.gate |= 0x80;
            linkReset();
            run(k);
            _exit(0);
        }
        int status = 0;
        waitpid(child, &status, 0);
        if (status) {fprintf(stderr, "%s, case %u, seed %u\n", what, k, seed); exit(1);}
    }
    printf("ok  %s: %u\n", what, n);
}

// All of it as the boot loader left it, or as the vendor has it.
static void stands(uint32_t mbps, uint32_t gate) {
    for (unsigned n = 0; n < 0x400; ++n) if (gConfig[n]) CHECK(lk.phy[n] == (mbps == 1489 ? gFast[n] : gBoot[n]));
    CHECK(linkMbps() == mbps && lk.gate == gate);
    for (auto &r : lk.root) CHECK(r.active == r.pllCfg && r.written == r.pllCfg && !r.updating && !r.forced);
}
// The writes of one change, to the PHY and to DISP_CC, against the vendor's.
static void inOrder(size_t from, uint32_t mbps, uint32_t gate) {
    std::vector<std::pair<uint32_t, uint32_t>> want;
    const auto cc = [&](uint32_t at, uint32_t v) {want.push_back({at | 1u << 31, v});};
    const auto root = [&](unsigned n, uint32_t cfg) {
        const bool off = lk.sleepy;
        if (off) cc(lk.root[n].cmd, 1u << 31 | 2);
        cc(lk.root[n].cmd + 4, cfg);
        cc(lk.root[n].cmd, 0x10 | (off ? 2 : 0) | 1);
        if (off) cc(lk.root[n].cmd, 0);
    };
    uint32_t now[0x400], last[0x400] = {};
    memcpy(now, mbps == 1489 ? gBoot : gFast, sizeof now);
    for (size_t n = 0; n < gRef.size(); ++n) last[gRef[n].at / 4] = (uint32_t)n;
    if (gate & 0x2a0) cc(0xf000, gate & ~0x2a0u);
    for (const uint32_t at : {0x8048, 0x8004, 0x8044}) cc(at, 0x4000);
    root(0, 0x100001);
    root(1, 0x102000);
    for (size_t n = 0; n < gRef.size(); ++n) {
        const LinkOp &op = gRef[n];
        if (op.step == "fifo" && gRef[n - 1].step != "fifo") {
            root(0, 0x100201);
            root(1, 0x102100);
            for (const uint32_t at : {0x8044, 0x8004, 0x8048}) cc(at, 0x4001);
        }
        if (mbps != 1489 && op.step == "fifo" && op.at == 0x14) break;   // that bit stays as the boot loader has it
        uint32_t v = linkApply(now[op.at / 4], op.how, op.v);
        if (lk.wipes && op.at == 0x10) v = op.how == 'm' ? 0x1 : 0x51;
        if (mbps != 1489 && op.how == '=' && last[op.at / 4] == n && !linkState(op.at) && op.at != 0x1c && op.at != 0x3c && op.at != 0x30) v = gBoot[op.at / 4];
        now[op.at / 4] = v;
        want.push_back({op.at, v});
    }
    if (gate & 0x2a0) cc(0xf000, gate);
    for (size_t n = 0; n < want.size() || from + n < lk.log.size(); ++n) {
        const auto got = from + n < lk.log.size() ? lk.log[from + n] : std::pair<uint32_t, uint32_t>{0, 0}, ref = n < want.size() ? want[n] : std::pair<uint32_t, uint32_t>{0, 0};
        const uint32_t loose = (ref.first >> 31) && (ref.first & 0xffff) != 0xf000 && !(ref.second & 0x100000) ? 0x80000010u : 0;   // bits of a command that are only read
        if (got.first != ref.first || (got.second & ~loose) != (ref.second & ~loose)) {
            gText += "write " + std::to_string(n);
            char t[99];
            snprintf(t, sizeof t, ": %x = %x, the vendor's is %x = %x", got.first, got.second, ref.first, ref.second);
            gText += t;
            failed(__LINE__, "the order of the writes");
        }
    }
    // 250 ns behind the bias going on
    for (size_t n = from; n + 1 < lk.log.size(); ++n) if (lk.log[n].first == 0x528 && lk.log[n].second == 0xc0 && lk.log[n + 1].first == 0x500) CHECK(lk.when[n + 1] - lk.when[n] >= 250);
}
static void order(unsigned) {                    // there, back, and there again; then nothing more is written
    const uint32_t gate = lk.gate;
    uint32_t seen[5];
    CHECK(wuji_link_rate() == 1160 && !lk.writes && gNow >= 2200000000 && lk.ccMaps == 1 && lk.phyMaps == 1);
    CHECK(wuji_link_quiet() && !wuji_link_errors(seen, true));
    CHECK(!wuji_link_switch(1160) && !lk.writes);
    for (const uint32_t mbps : {1489, 1160, 1489}) {
        const size_t from = lk.log.size();
        const uint64_t t0 = gNow;
        CHECK(!wuji_link_switch(mbps) && wuji_link_rate() == mbps);
        inOrder(from, mbps, gate);
        stands(mbps, gate);
        CHECK(gNow - t0 < 5000000);
    }
    const unsigned writes = lk.writes;
    CHECK(!wuji_link_switch(1489) && lk.writes == writes && lk.phyMaps == 1);
    CHECK(!wuji_link_errors(seen, false));
    gError = 0x1000;
    CHECK(wuji_link_errors(seen, false) && wuji_link_errors(seen, false));
    gStatus = 2;                                 // a command that does not end
    const uint64_t t0 = gNow;
    CHECK(!wuji_link_quiet() && gNow - t0 >= 20000000 && gNow - t0 < 40000000);
}

static void faults(unsigned k) {
    const auto &row = kLeft[k % kLeftCount];
    const unsigned how = k / kLeftCount % 3;
    const uint32_t from = k / kLeftCount >= 3 ? 1489 : 1160, to = from == 1160 ? 1489 : 1160, gate = lk.gate;
    CHECK(wuji_link_rate() == 1160);
    if (from == 1489) CHECK(!wuji_link_switch(1489));   // the way back by hand fails like the way there
    if ((row.fault == kByteForce || row.fault == kPixelForce) && !lk.sleepy) return;
    if ((row.fault == kGateStays || row.fault == kGateBack) && !(gate & 0x2a0)) return;
    lk.fault = row.fault;
    lk.first = how == 2 ? ~0u : 1;
    lk.late = how == 1;
    const int want = how == 0 ? row.once : how == 1 ? row.late : row.always;
    const uint32_t was[] = {lk.phy[0x528 / 4], lk.phy[0x14 / 4]};
    if (want == 2) {
        if (how == 2) CHECK(!wuji_link_quiet()); else (void)wuji_link_quiet();
        CHECK(lk.phy[0x528 / 4] == was[0]);
        stands(from, gate);
        return;
    }
    const uint64_t t0 = gNow;
    const int err = wuji_link_switch(to);
    if (err != want) gText += row.what + std::string(": ") + std::to_string(err);
    CHECK(err == want && lk.met && gNow - t0 < 100000000);
    const unsigned writes = lk.writes;
    if (err == EIO) {
        lk.fault = kFine;
        gNow += 1000000;
        stands(from, gate);
        CHECK(wuji_link_rate() == from && lk.phy[0x14 / 4] == was[1] && lk.phy[0x528 / 4] == was[0]);
        CHECK(!wuji_link_switch(to) && wuji_link_rate() == to);   // and it can be tried by hand
        stands(to, gate);
    } else {
        gNow += 100000000;
        linkRuns();
        CHECK(lk.writes == writes);
    }
}
static void odd(unsigned k) {                    // any register of a rate that is not as it is at that rate, or any clock: not a write
    static std::vector<unsigned> all;
    for (unsigned n = 0; n < 0x400; ++n) if (gConfig[n]) all.push_back(n);
    const bool fast = gSeed & 1;
    CHECK(wuji_link_rate() == 1160);
    if (fast) CHECK(!wuji_link_switch(1489));
    const unsigned writes = lk.writes;
    if (k < all.size()) lk.phy[all[k]] ^= 1u << rnd(8);
    else if (k == all.size()) lk.phy[0x3c / 4] = 0;
    else if (k == all.size() + 1) lk.root[rnd(2)].active = lk.root[0].written = 0x100001;
    else if (k == all.size() + 2) {LinkRoot &r = lk.root[rnd(2)]; r.updating = true; r.ends = ~0ull;}
    else if (k == all.size() + 3) lk.root[rnd(2)].forced = true;
    else if (k == all.size() + 4) {LinkBranch &b = lk.branch[rnd(3)]; b.on = rnd(2); b.status = b.on ? 1u << 31 : 0;}
    else if (k == all.size() + 5) memset(lk.phy, 0xff, sizeof lk.phy);
    else if (k == all.size() + 6) {lk.fault = rnd(2) ? kNoRef : kNoPower; lk.first = ~0u; lk.always = true;}
    else if (k == all.size() + 7) lk.lock = ~0ull;
    else if (k == all.size() + 8) lk.root[1].dirty = 0x20u << rnd(3);
    else if (k == all.size() + 9) lk.ratio[rnd(4)] ^= 1u << rnd(4);
    else if (k == all.size() + 10) {LinkRoot &r = lk.root[rnd(2)]; r.written = &r == lk.root ? 0x100001 : 0x102000;}   // the crystal, written and not taken
    else return;
    CHECK(!wuji_link_rate());
    if (!fast) CHECK(wuji_link_switch(rnd(2) ? 1160 : 1489) == ENXIO && lk.writes == writes);
    else {
        CHECK(wuji_link_switch(1489) == ENXIO && lk.writes == writes);
        if (!(lk.phy[0x3c / 4] & 1) || k == all.size() + 7) CHECK(wuji_link_switch(1160) == EFAULT);   // a root does not leave a PLL that stands still
        else if (k < all.size() && rnd(4) == 0) {      // the way back, which needs nothing of what it leaves behind, is tried once
            lk.fault = kNoLock;
            lk.first = 1;
            CHECK(wuji_link_switch(1160) == EFAULT && gText.find("back to") == std::string::npos);
        } else if (k < all.size() || k == all.size() + 10) CHECK(!wuji_link_switch(1160) && wuji_link_rate() == 1160);
    }
}
int main(int argc, char **argv) {
    CHECK(argc == 2);
    linkLoad(argv[1]);
    unsigned n = 0;
    for (unsigned k = 0; k < 0x400; ++k) n += gConfig[k];
    every(order, 1, "the order of the writes, there and back");
    every(faults, 6 * kLeftCount, "each step fails: once, too late, for good; there and back");
    every(odd, n + 11, "a link that is at neither rate");
}
