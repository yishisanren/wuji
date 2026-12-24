// SPDX-License-Identifier: BSD-2-Clause-Patent
// DSI0's PHY, its PLL and DISP_CC's clocks for the panel's link, as WujiDsiLink.c works with them, for wuji_link_host.cpp and wuji_rate_host.cpp. The PLL
// locks on its own terms: what the vendor's order of writes ends in, or what the boot loader left (wuji_link_ref.txt), and nothing else. A root's choice is
// what it was when its update ended, which needs both sources running and the root on; a branch follows its root. The includer has gNow, rnd, CHECK, failed,
// place, gStep, linkIdle (no transfer, no command) and gHandsOff (nobody touches any of it).
#include <string>
#include <vector>
struct LinkOp {std::string step; uint32_t at; char how; uint32_t v;};
static std::vector<LinkOp> gRef;                 // the vendor's writes
static uint32_t gBoot[0x400], gFast[0x400];      // the registers at 1160 and at 1489
static bool gConfig[0x400];                      // written for a rate, and what is read is what was written
static uint32_t linkApply(uint32_t was, char how, uint32_t v) {return how == '=' ? v : how == '&' ? was & v : how == '|' ? was | v : how == 'm' ? (was & ~0xfu) | v : (was & ~0xf0u) | v << 4;}
static bool linkState(uint32_t at) {return (at >= 0x6b0 && at <= 0x6cc) || at == 0x6f4 || at == 0x6f8 || at == 0x718 || at == 0x71c;}
static void linkLoad(const char *path) {
    FILE *f = fopen(path, "r");
    char line[512], step[16], block, how;
    unsigned at, v;
    CHECK(f);
    while (fgets(line, sizeof line, f)) {
        if (!strncmp(line, "boot ", 5)) {
            int n = 0;
            for (const char *p = line + 5; sscanf(p, "%x=%x%n", &at, &v, &n) == 2; p += n) gBoot[at / 4] = v;
        } else if (sscanf(line, "%15s %c%x %c %x", step, &block, &at, &how, &v) == 5 && line[0] != '#') gRef.push_back({step, at + (block == 'p' ? 0x500 : 0), how, v});
    }
    fclose(f);
    memcpy(gFast, gBoot, sizeof gFast);
    for (auto &op : gRef) {
        if (linkState(op.at)) continue;
        gFast[op.at / 4] = linkApply(gFast[op.at / 4], op.how, op.v);
        gConfig[op.at / 4] = true;
    }
    CHECK(gRef.size() == 255 && gBoot[0x748 / 4] == 0x20 && gFast[0x748 / 4] == 0x20 && gFast[0x14 / 4] == 0x20 && gBoot[0x14 / 4] == 0x30);
}

// What goes wrong, in the order of the steps. first: so many times; then it is right. late: it does happen, but only after whoever waits has given up.
enum LinkFault {kFine, kLanes, kGateStays, kIntfRuns, kPixelRuns, kByteRuns, kByteForce, kByteXo, kByteXoWrong, kPixelForce, kPixelXo, kPixelXoWrong, kNoRef, kNoPower, kLanesMove,
                kDivider, kNoLock, kBytePll, kPixelPll, kByteDead, kPixelDead, kIntfDead, kGateBack, kGarbled, kLinkFaults};
struct LinkRoot {uint32_t cmd, pllCfg, written, active; uint64_t ends; bool updating, forced, wrong, dead; uint32_t dirty = 0;};   // dirty: more that is written and not taken
struct LinkBranch {uint32_t at; bool on; uint32_t status; uint64_t moves; bool dead;};
static struct {
    uint32_t phy[0x400], gate = 0xa5000040;
    uint64_t lock = ~0ull;                       // when it locks
    LinkRoot root[2] = {{0x8194, 0x100201, 0x100201, 0x100201, 0, false, false, false, false}, {0x811c, 0x102100, 0x102100, 0x102100, 0, false, false, false, false}};
    LinkBranch branch[3] = {{0x8044, true, 0, 0, false}, {0x8004, true, 0, 0, false}, {0x8048, true, 0, 0, false}};
    bool sleepy = false;                         // a root without a branch is off
    bool wipes = false;                          // the reset pulses lose what was written
    LinkFault fault = kFine;
    unsigned first = 0, met = 0;
    bool late = false, always = false;           // always: with the PLL running, too
    uint32_t ratio[4] = {2, 0xfe, 0xfd, 1};
    uint32_t garbled = 0x5e4;                    // kGarbled: this one does not take what is written
    unsigned off = 0;                            // what has stopped by itself, a bit for each: the lock, the two roots, the three branches, and those three not even enabled
    unsigned ccMaps = 0, phyMaps = 0, writes = 0;
    std::vector<std::pair<uint32_t, uint32_t>> log;   // the writes; DISP_CC's with bit 31
    std::vector<uint64_t> when;
} lk;
// Which of the plan's steps it is in: 1 the transfers stop, 2 all is quiet, 3 to 12 as in kLeft below, 13 the transfers go again and are measured. Whoever
// wants to come just then is told once.
static unsigned gRound;                          // the way back is another one
static void (*gStepped)() = [] {};
static void linkStepped(unsigned step) {if (step == gStep) return; if (step == 1) gRound = 1; else if (step && step < gStep) ++gRound; gStep = step; gStepped();}
static uint32_t (*gSeen)(uint32_t at, uint32_t v) = [](uint32_t, uint32_t v) {return v;};   // what is read of the PHY and the PLL later on
static bool linkFails(LinkFault f) {if (lk.fault != f || lk.met >= lk.first) return false; ++lk.met; return true;}
static uint64_t linkTakes() {return gNow + 1000 * rnd(300);}
static uint64_t linkNever() {return lk.late ? gNow + 25000000 : ~0ull;}
static void linkReset() {memcpy(lk.phy, gBoot, sizeof lk.phy); lk.lock = 0;}
static uint32_t linkColumn() {                   // whose registers they are
    bool slow = true, fast = true;
    for (unsigned n = 0; n < 0x400; ++n) if (gConfig[n] && n != 0x14 / 4 && n != 0x30 / 4 && n != 0x1c / 4 && n != 0x3c / 4 && (lk.fault != kGarbled || n != lk.garbled / 4)) {slow = slow && lk.phy[n] == gBoot[n]; fast = fast && lk.phy[n] == gFast[n];}
    return fast ? 1489 : slow ? 1160 : 0;
}
static bool linkOff(unsigned what) {return lk.off >> what & 1;}
static bool (*gMayRead)() = [] {return true;};   // before anybody has seen that the clocks run
static bool linkLocked() {return !linkOff(0) && (lk.phy[0x3c / 4] & 1) && gNow >= lk.lock;}
static bool linkSource(const LinkRoot &r, uint32_t cfg) {return cfg != r.pllCfg || linkLocked();}   // the crystal always runs
static bool linkRootOn(unsigned n) {
    return !linkOff(1 + n) && (!lk.sleepy || (lk.root[n].forced && !lk.root[n].dead) || (n ? lk.branch[1].on : lk.branch[0].on || lk.branch[2].on));
}
static void linkRuns() {
    for (unsigned n = 0; n < 2; ++n) {
        LinkRoot &r = lk.root[n];
        if (r.updating && gNow >= r.ends && linkRootOn(n) && linkSource(r, r.active) && linkSource(r, r.written)) {
            r.updating = false;
            if (!r.wrong) r.active = r.written;
        }
    }
    for (auto &b : lk.branch) if (b.moves && gNow >= b.moves) {b.moves = 0; b.status = b.on ? 0 : 1u << 31;}
}
// The clocks go to the panel's controller.
static bool linkClocked() {
    linkRuns();
    if (lk.off) return false;
    for (auto &r : lk.root) if (!linkSource(r, r.active) || r.active != r.pllCfg) return false;
    for (auto &b : lk.branch) if (!b.on || b.status) return false;
    return true;
}
static uint32_t linkMbps() {return linkClocked() ? linkColumn() : 0;}
static uint32_t phyRead(uint32_t at) {
    place();
    linkRuns();
    CHECK(lk.phyMaps == 1 && at < 0x1000 && !gHandsOff && gMayRead());
    if (at == 0x6b0) {const uint32_t v = gSeen(at, linkLocked() ? 0x51 : 0x10); return linkOff(0) ? 0x10 : v;}
    if (linkState(at)) return rnd(256);
    const bool there = !(lk.phy[0x3c / 4] & 1) || lk.always;
    if (at == 0x140 && lk.log.size() && lk.log.back().first == 0x24) CHECK(gNow - lk.when.back() >= 250);   // the bias has gone off
    if (at == 0x140) return there && linkFails(kNoRef) ? 0x1e : 0x1f;
    if (at == 0x1ac) return there && linkFails(kNoPower) ? 0 : 1;
    if (at == 0x14c) return linkFails(lk.root[1].active == 0x102000 && !lk.root[1].updating ? kLanesMove : kLanes) ? 0x3b : 0x3f;
    return gSeen(at, lk.phy[at / 4]);
}
static void phyWrite(uint32_t at, uint32_t v) {
    place();
    linkStepped(at == 0x3c && v ? 9 : at == 0x1c && gStep >= 10 ? 11 : at == 0x14 && gStep == 4 ? 5 : at == 0x24 && v == 0x60 ? 6 : at == 0x128 && v ? 7 : at >= 0x500 && gStep == 7 && at != 0x528 ? 8 : gStep);
    linkRuns();
    CHECK(linkIdle() && !gHandsOff);
    ++lk.writes;
    lk.log.push_back({at, v});
    lk.when.push_back(gNow);
    const bool off = !lk.branch[0].on && !lk.branch[1].on && !lk.branch[2].on, xo = lk.root[0].active == 0x100001 && lk.root[1].active == 0x102000;
    if (at == 0x1c || at == 0x14) CHECK(xo == off);   // the queue starts again when the clocks run; the PLL's outputs otherwise with everything off
    else CHECK(off && xo);
    if (at != 0x3c && at != 0x14 && at != 0x30 && at != 0x1c && !(at == 0x528 && !v)) CHECK(!(lk.phy[0x3c / 4] & 1));   // set up while it stands still
    if (at == 0x128 && !v && lk.phy[at / 4] && lk.wipes) {for (unsigned n = 0x500 / 4; n < 0x800 / 4; ++n) lk.phy[n] = 0; lk.phy[0x10 / 4] = 0x4;}
    if (at == 0x3c && v & 1) {
        CHECK(lk.phy[0x10 / 4] == 0x51);
        const bool good = linkColumn() && (lk.phy[0x24 / 4] & 0x20) && !linkFails(kNoLock);
        lk.lock = good ? linkTakes() : lk.late ? gNow + 6000000 : ~0ull;
    }
    if (linkState(at)) return;
    lk.phy[at / 4] = (at == lk.garbled && linkFails(kGarbled)) || (at == 0x10 && lk.log[lk.log.size() - 2].first == 0x14 && linkFails(kDivider)) ? v ^ 0x10 : v;
}
static bool linkCc(uint32_t at) {return (at >= 0x8000 && at < 0x8164) || (at >= 0x8170 && at <= 0x81b0) || at == 0xf000;}   // the rest is the MDP clock's
static uint32_t linkCcRead(uint32_t at) {
    place();
    linkRuns();
    CHECK(lk.ccMaps == 1 && !gHandsOff && gMayRead());
    if (at == 0xf000) return lk.gate;
    for (unsigned n = 0; n < 2; ++n) {
        const LinkRoot &r = lk.root[n];
        if (at == r.cmd) return (linkRootOn(n) ? 0 : 1u << 31) | (r.written != r.active ? 0x10 : 0) | r.dirty | (r.forced ? 2 : 0) | (r.updating ? 1 : 0);
        if (at == r.cmd + 4) return r.written;
    }
    for (unsigned n = 0; n < 3; ++n) if (at == lk.branch[n].at) return lk.branch[n].status | (linkOff(3 + n) ? 1u << 31 : 0) | 0x4000 | (lk.branch[n].on && !linkOff(6 + n) ? 1 : 0);
    switch (at) {case 0x8124: return lk.ratio[0]; case 0x8128: return lk.ratio[1]; case 0x812c: return lk.ratio[2]; case 0x81ac: return lk.ratio[3];}
    failed(__LINE__, "a register of the link's clocks nobody reads");
}
static void linkCcWrite(uint32_t at, uint32_t v) {
    place();
    if (at == 0xf000) linkStepped(v & 0x2a0 ? 12 : 3);
    else if (at == 0x8044 || at == 0x8048 || at == 0x8004) linkStepped(v & 1 ? 10 : 3);
    else linkStepped(gStep >= 9 ? 10 : 4);
    linkRuns();
    CHECK(linkIdle() && !gHandsOff);
    ++lk.writes;
    lk.log.push_back({at | 1u << 31, v});
    lk.when.push_back(gNow);
    const bool moved = lk.root[0].active == 0x100001 && lk.root[1].active == 0x102000;
    if (at == 0xf000) {
        CHECK(!((v ^ lk.gate) & ~0x2a0u));
        if (!linkFails(v & 0x2a0 ? kGateBack : kGateStays)) lk.gate = v;
        return;
    }
    CHECK(!(lk.gate & 0x2a0));                   // the hardware's own gates would be in the way
    for (unsigned n = 0; n < 2; ++n) {
        LinkRoot &r = lk.root[n];
        if (at == r.cmd + 4) {
            CHECK(!r.updating && (v == r.pllCfg || v == (r.pllCfg & ~0x700u)) && linkRootOn(n));
            for (auto &b : lk.branch) CHECK(!b.on && b.status);
            r.written = v;
            return;
        }
        if (at != r.cmd) continue;
        CHECK(!(v & ~3u & ~0x80000010u));
        if (v & 1) {
            CHECK(!r.updating && linkRootOn(n) && (v & 2) == (r.forced ? 2u : 0u));
            const bool xo = r.written != r.pllCfg;
            const bool stuck = linkFails(xo ? (n ? kPixelXo : kByteXo) : (n ? kPixelPll : kBytePll));
            r.wrong = xo && linkFails(n ? kPixelXoWrong : kByteXoWrong);
            r.updating = true;
            r.ends = stuck ? linkNever() : linkTakes();
        } else {
            r.forced = v & 2;
            r.dead = r.forced && linkFails(n ? kPixelForce : kByteForce);
        }
        return;
    }
    for (unsigned n = 0; n < 3; ++n) {
        LinkBranch &b = lk.branch[n];
        if (at != b.at) continue;
        CHECK((v & 0x4000) && !(v & 0x3ffffffeu & ~0x4000u));
        static const LinkFault kRuns[] = {kByteRuns, kPixelRuns, kIntfRuns}, kDead[] = {kByteDead, kPixelDead, kIntfDead};
        const bool on = v & 1;
        if (on) CHECK(linkSource(lk.root[n == 1], lk.root[n == 1].active) && lk.root[n == 1].active == lk.root[n == 1].pllCfg);
        else CHECK(!moved || !b.on);
        b.on = on;
        b.moves = linkFails(on ? kDead[n] : kRuns[n]) ? linkNever() : linkTakes();
        return;
    }
    failed(__LINE__, "a register of the link's clocks nobody writes");
}
static uintptr_t linkMap(uintptr_t pa, size_t n) {   // 0: not one of these
    if (pa == 0x9ba2000 && n == 0x10000) {++lk.ccMaps; return 0x2000;}
    if (pa == 0x9ac1000 && n == 0x1000) {++lk.phyMaps; return 0x3000;}
    return 0;
}
// What wuji_link_switch ends in when a step fails: once, once and too late, and every time. EIO: back at the old rate, EFAULT: lost, 2: nothing was written.
static const struct {LinkFault fault; const char *what; int once, late, always;} kLeft[] = {
    {kLanes, "2 a lane does not stop", 2, 2, 2},
    {kGateStays, "3 the hardware's gates stay on", EIO, EIO, EIO},
    {kIntfRuns, "3 the interface's branch does not stop", EIO, EIO, EIO},
    {kPixelRuns, "3 the pixel branch does not stop", EIO, EIO, EIO},
    {kByteRuns, "3 the byte branch does not stop", EIO, EIO, EIO},
    {kByteForce, "4 the byte root does not come on for its update", EIO, EIO, EIO},
    {kByteXo, "4 the byte root's update to the crystal does not end", EFAULT, EIO, EFAULT},
    {kByteXoWrong, "4 the byte root is not on the crystal after its update", EIO, EIO, EIO},
    {kPixelForce, "4 the pixel root does not come on for its update", EIO, EIO, EIO},
    {kPixelXo, "4 the pixel root's update to the crystal does not end", EFAULT, EIO, EFAULT},
    {kPixelXoWrong, "4 the pixel root is not on the crystal after its update", EIO, EIO, EIO},
    {kNoRef, "5 the PHY's reference is not ready", EIO, EIO, EFAULT},
    {kNoPower, "5 the PHY has no power", EIO, EIO, EFAULT},
    {kLanesMove, "5 a lane does not stand still", EIO, EIO, EFAULT},
    {kDivider, "8 the divider reads back as another one", EIO, EIO, EFAULT},
    {kNoLock, "9 the PLL does not lock", EIO, EIO, EFAULT},
    {kBytePll, "10 the byte root's update to the PLL does not end", EFAULT, EIO, EFAULT},
    {kPixelPll, "10 the pixel root's update to the PLL does not end", EFAULT, EIO, EFAULT},
    {kByteDead, "10 the byte branch does not start", EIO, EIO, EFAULT},
    {kPixelDead, "10 the pixel branch does not start", EIO, EIO, EFAULT},
    {kIntfDead, "10 the interface's branch does not start", EIO, EIO, EFAULT},
    {kGateBack, "12 the hardware's gates do not come back", EIO, EIO, EFAULT},
    {kGarbled, "12 a register is not what was written", EIO, EIO, EFAULT},
};
constexpr unsigned kLeftCount = sizeof kLeft / sizeof *kLeft;
static_assert(kLeftCount == kLinkFaults - 1, "one row for each");
