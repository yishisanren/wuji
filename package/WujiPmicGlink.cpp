// SPDX-License-Identifier: BSD-2-Clause-Patent
// The other two owners on the SOCCP's PMIC GLINK channel (WujiSoccp.cpp; WujiBattery.cpp opened it for owner 0x800a): UCSI (0x800b), what is
// plugged into the two USB-C ports, and altmode (0x800c), the display's plug. macOS builds only. Nothing is sent before a sysctl asks:
//   kern.wuji_typec=1  one read of the UCSI buffer as the firmware left it. Its old MESSAGE_IN belongs to no known port: no port state.
//   kern.wuji_typec=2  a full round: PPM_RESET, notifications on, GET_CAPABILITY, and per connector GET_CONNECTOR_STATUS and GET_PDOS. It
//                      resets the firmware's policy manager, so a battery reading of a new cycle is taken before and after, and once
//                      the power has changed over it the command is refused until the next boot.
//   kern.wuji_dp=1     PAN_EN once per connection of the channel; every notice is acknowledged with its own port from then on.
//   kern.wuji_dp=2     the census (WujiPmicGlinkCore.h): clock controller state only, reads only.
// Notices never make this file send anything but their ACK. A port whose connector has changed is unknown until the next full round.
//
// Threads: the SOCCP's (state, receive, sent), the timer's, the battery's work loop (wuji_pmic_power) and the sysctl callers. One mutex,
// never held over a wait or a register read; WujiSoccp.cpp takes its own inside it and calls back without it. The battery does not see
// these messages and has its own send queue (ShengAdsp.h), so nothing here can hold it up.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <sys/errno.h>
#include "WujiLog.h"
#include "BootResetCore.h"
#include "WujiPmicGlink.h"
#include "WujiPmicGlinkCore.h"

extern "C" {
vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, uint32_t);   // WujiAudioI2c.c: ml_io_map's cannot be given back
void ml_io_unmap(vm_offset_t, vm_size_t);
int boot_reset_guard(unsigned, uint32_t);                             // BootReset.c
uint32_t boot_reset_guard_left(unsigned);
uint32_t boot_log_ask(void) __attribute__((weak_import));             // BootLog.c
int boot_log_landed(uint32_t) __attribute__((weak_import));
}

namespace {
using namespace pmic;
// A UCSI round and the wait for an answer to PAN_EN, both from the moment they were asked for.
constexpr uint32_t kRoundMs = 10000, kPollMs = 20, kAckMs = 2000, kPowerMs = 12000;
// An answer that is still due when its round is over would be taken for one of the next: that one waits for it, but not for ever.
constexpr uint32_t kDueMs = 30000;
constexpr unsigned kAcks = 16;
enum Kind : uint32_t {KindUcsi = 1, KindEnable = 2, KindAck = 3};   // of a ticket, its low two bits
struct Ack {uint64_t until; uint8_t port;};
struct Counts {uint32_t queued, sent, dropped, answers, notices, odd;};   // odd: not a message of this owner's, late, or not asked for
struct Pmic {
    IOLock *lock;
    thread_call_t timer;
    ShengAdspChannel *channel;
    bool up, busy;                // busy: a command of a sysctl
    uint32_t connection, ticket;
    Counts ucsi, dp;
    // UCSI
    Ucsi round;
    uint32_t roundTicket, rounds, good;
    uint64_t roundUntil, pollAt, dueUntil;
    bool stopped;                 // the power has changed over a full round
    struct wuji_typec port[kPorts];
    bool known[kPorts];
    Ucsi look;                    // the last buffer read
    // DisplayPort
    bool listening, waiting, answered;
    uint32_t enables, acked, ackLate, ackRetried;
    uint64_t enableAt, enableUntil;
    Ack acks[kAcks];              // refused by the full send queue
    unsigned ackHead, ackCount;
    Pan last[4];
    bool seen[4], linked;
    struct wuji_dp_link link;
    // battery readings
    struct wuji_power power;
    uint32_t asks;
    Census census;
    bool censused;
};
Pmic g;

uint64_t inMs(uint32_t ms) {uint64_t at; clock_interval_to_deadline(ms, kMillisecondScale, &at); return at;}
uint32_t msSince(uint64_t t) {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time() - t, &ns); return (uint32_t)(ns / 1000000);}
bool ready() {return g.lock && __atomic_load_n(&g.timer, __ATOMIC_ACQUIRE);}

// ---- with the lock held ----
void arm() {
    uint64_t at = ~0ull;
    auto by = [&at](uint64_t t) {if (t < at) at = t;};
    if (ucsiRunning(g.round)) {by(g.roundUntil); if (g.round.poll) by(g.pollAt);}
    if (g.waiting) by(g.enableUntil);
    if (g.ackCount) by(inMs(kPollMs));
    if (at != ~0ull) thread_call_enter_delayed(g.timer, at);
}
bool send(unsigned lane, Kind kind, const uint8_t *data, uint32_t length, uint64_t until, uint32_t *ticket) {
    Counts &n = lane == SHENG_ADSP_UCSI ? g.ucsi : g.dp;
    const uint32_t t = ++g.ticket << 2 | kind;
    if (!g.up || !g.channel || sheng_adsp_send_on(g.channel, lane, data, length, until, t)) return false;
    n.queued++;
    if (ticket) *ticket = t;
    return true;
}
void forget(unsigned port) {if (g.known[port]) {g.known[port] = false; g.port[port].generation++;}}
void endRound() {   // the round is over: what it found, and whoever waits for it
    const Ucsi &u = g.round;
    if (u.bytes) g.look = u;
    if (u.why == WhyGood) g.good++;
    for (unsigned i = 0; i < kPorts; ++i) {
        if (u.why != WhyGood) {forget(i); continue;}
        if (!u.full || !u.at[i].read || (u.changed >> i & 1)) continue;
        const uint32_t s = u.at[i].status;
        struct wuji_typec &p = g.port[i];
        p.generation++;
        p.status = s; p.rdo = u.at[i].rdo;
        p.connected = s >> 19 & 1;
        p.mode = p.connected ? s >> 16 & 7 : 0;
        p.pd = p.mode == 3;
        p.power_source = p.connected && (s >> 20 & 1);
        p.partner = p.connected ? s >> 29 : 0;
        p.host = p.partner == 2 || p.partner == 4;
        p.role_known = p.host || p.partner == 1;
        g.known[i] = true;
    }
    IOLockWakeup(g.lock, &g.round, false);
}
void sendRound(const uint8_t *out, uint32_t length) {
    if (length && !send(SHENG_ADSP_UCSI, KindUcsi, out, length, g.roundUntil, &g.roundTicket)) ucsiEnd(g.round, g.up ? WhyUnsent : WhyDown);
    if (g.round.poll) g.pollAt = inMs(kPollMs);
    if (!ucsiRunning(g.round)) endRound();
}
void stopRound(Why why) {if (ucsiRunning(g.round)) {ucsiEnd(g.round, why); endRound();}}
bool enable() {
    uint8_t out[kPanBytes];
    g.enableAt = mach_absolute_time();
    g.enableUntil = inMs(kRoundMs);
    g.answered = false;
    g.waiting = send(SHENG_ADSP_DP, KindEnable, out, panCommand(out, kPanEnable, 0), g.enableUntil, nullptr);
    if (g.waiting) g.enables++;
    return g.waiting;
}
bool acknowledge(uint8_t port, uint64_t until) {
    uint8_t out[kPanBytes];
    return send(SHENG_ADSP_DP, KindAck, out, panCommand(out, kPanAck, port), until, nullptr);
}
void retryAcks() {
    while (g.ackCount) {
        const Ack &a = g.acks[g.ackHead];
        if (mach_absolute_time() >= a.until) g.ackLate++;
        else if (!acknowledge(a.port, a.until)) return;
        g.ackHead = (g.ackHead + 1) % kAcks;
        g.ackCount--;
    }
}
void display(const Pan &p) {
    if (!panIsDp(p)) {
        // Port 0 has gone to USB or to nothing without a DisplayPort notice of its own: what was said of a display no longer holds.
        if (p.port == 0 && p.svid != kSvidDp && g.linked) {g.linked = false; g.link.generation++;}
        return;
    }
    const uint8_t pins = p.state & 0x3f;
    struct wuji_dp_link l = {g.link.generation, g.link.interrupts, (uint8_t)(pins ? p.orientation : 0), pins,
                             (uint8_t)(!pins ? 0 : pins == 3 || pins == 5 ? 4 : 2), p.mux, (p.state & 0x40) != 0};
    if (p.state & 0x80) l.interrupts++;
    if (!g.linked || l.interrupts != g.link.interrupts || l.orientation != g.link.orientation || l.pins != g.link.pins || l.mux != g.link.mux ||
        l.hpd != g.link.hpd) l.generation++;
    g.link = l;
    g.linked = true;
}

void tick(thread_call_param_t, thread_call_param_t) {
    bool silent = false;
    uint32_t notices = 0;
    IOLockLock(g.lock);
    const uint64_t now = mach_absolute_time();
    if (ucsiRunning(g.round)) {
        if (now >= g.roundUntil) stopRound(WhyTimeout);
        else if (g.round.poll && now >= g.pollAt) {
            uint8_t out[kHeader];
            sendRound(out, ucsiTick(g.round, out));
        }
    }
    if (g.waiting && now >= g.enableUntil) {g.waiting = false; silent = true; notices = g.dp.notices;}
    retryAcks();
    arm();
    IOLockUnlock(g.lock);
    if (silent) WUJI_LOG("wuji dp: no answer to PAN_EN observed in %u ms (%u notices); not sent again, still listening\n", kRoundMs, notices);
}

// ---- the commands ----
bool begin(int &error) {
    IOLockLock(g.lock);
    error = !g.up || !g.channel ? ENXIO : g.busy ? EBUSY : 0;
    if (!error) g.busy = true;
    IOLockUnlock(g.lock);
    return !error;
}
int end(int error) {
    IOLockLock(g.lock);
    g.busy = false;
    IOLockUnlock(g.lock);
    return error;
}
// A battery reading of a cycle that began after this call. The work loop does it; this thread waits. false: not with what samePower needs.
constexpr uint32_t kPowerNeeds = 1u << 2 | 1u << 3;   // online, status
bool freshPower(struct wuji_power *out) {
    const uint64_t until = inMs(kPowerMs);
    IOLockLock(g.lock);
    const uint32_t number = ++g.asks;
    IOLockUnlock(g.lock);
    wuji_battery_ask(number);
    IOLockLock(g.lock);
    while (g.power.asked < number && mach_absolute_time() < until) IOLockSleepDeadline(g.lock, &g.power, until, THREAD_UNINT);
    *out = g.power;
    if (g.power.asked < number) out->valid = 0;
    IOLockUnlock(g.lock);
    return (out->valid & kPowerNeeds) == kPowerNeeds;
}
const char *partnerName(unsigned p) {
    return p == 1 ? "DFP" : p == 2 ? "UFP" : p == 3 ? "cable" : p == 4 ? "cable+UFP" : p == 5 ? "debug" : p == 6 ? "audio" : "none";
}
int portText(char *text, size_t room, unsigned i) {
    struct wuji_typec p = {};
    if (wuji_typec_state(i, &p)) return scnprintf(text, room, "port%u valid 0", i);
    if (!p.connected) return scnprintf(text, room, "port%u valid 1 gen %u empty", i, p.generation);
    return scnprintf(text, room, "port%u valid 1 gen %u partner %s data %s power %s pd %u mode %u status %08x rdo %08x", i, p.generation,
                     partnerName(p.partner), !p.role_known ? "unknown" : p.host ? "host" : "device", p.power_source ? "source" : "sink",
                     p.pd, p.mode, p.status, p.rdo);
}
void logPower(const char *what, const char *when, const struct wuji_power &p) {
    char ports[2][140];
    for (unsigned i = 0; i < 2; ++i) portText(ports[i], sizeof ports[i], i);
    WUJI_LOG("wuji %s: %s: cycle %u valid %02x: %d mV %d mA online %d status %d usb type %d %d mV %d mA | %s | %s\n", what, when, p.cycle,
             p.valid, p.mv, p.ma, p.online, p.status, p.usb_type, p.usb_mv, p.usb_ma, ports[0], ports[1]);
}
// What a command must leave as it was: the power is still there, of the same kind, and still goes into the cell.
bool samePower(const struct wuji_power &a, const struct wuji_power &b) {
    if ((b.valid & kPowerNeeds) != kPowerNeeds) return false;
    if (a.online != b.online || (a.status == 1 && b.status != 1 && b.status != 4)) return false;   // POWER_SUPPLY_STATUS: charging, full
    return !(a.valid & b.valid & 1u << 4) || a.usb_type == b.usb_type;
}

const char *whyText(Why why) {
    static const char *const words[WhyCount] = {"running", "good", "timeout", "channel down", "not sent", "malformed answer",
        "firmware error", "version not known", "command error", "not supported", "cancelled", "reset by itself", "wrong data length", "no connectors"};
    return words[why];
}
// One round from start to end; the caller's thread waits.
Why runRound(bool full) {
    uint8_t out[kHeader];
    IOLockLock(g.lock);
    if (g.dueUntil && mach_absolute_time() < g.dueUntil) {IOLockUnlock(g.lock); return WhyRunning;}   // an answer of the last round
    g.dueUntil = 0;
    if (full) for (unsigned i = 0; i < kPorts; ++i) forget(i);
    g.rounds++;
    g.roundUntil = inMs(kRoundMs);
    sendRound(out, ucsiStart(g.round, full, out));
    arm();
    while (ucsiRunning(g.round)) IOLockSleep(g.lock, &g.round, THREAD_UNINT);
    const Ucsi u = g.round;
    IOLockUnlock(g.lock);
    WUJI_LOG("wuji typec: %s %s at step %u: version %04x length %u cci %08x returned %u connectors %u message %08x %08x %08x %08x\n",
             full ? "full round" : "buffer", whyText(u.why), u.step, u.version, u.bytes ? u.bytes + 16 : 0, u.cci, u.returned, u.ports,
             u.message[0], u.message[1], u.message[2], u.message[3]);
    for (unsigned i = 0; full && i < kPorts; ++i)
        if (u.at[i].pdos) WUJI_LOG("wuji typec: port%u partner's PDOs %08x %08x %08x %08x\n", i, u.at[i].pdo[0], u.at[i].pdo[1],
                                   u.at[i].pdo[2], u.at[i].pdo[3]);
    return u.why;
}

// ---- the census ----
bool censusSteady(void *) {return wuji_display_hold(true);}
void censusNext(void *, unsigned first, unsigned last) {
    static const char *const stage[] = {"gpio 30, 60", "GCC USB3 PHY and AUX", "TCSR reference clock", "GCC display AHB", "DISPCC MDSS domain",
                                        "DISPCC branches", "GCC USB30", "DWC3 id", "DWC3 version"};
    const unsigned n = first == Gpio30 ? 0 : first == PhyGdsc ? 1 : first == UsbRef ? 2 : first == DispAhb ? 3 : first == MdssGdsc ? 4 :
                       first == MdpClk ? 5 : first == UsbCore ? 6 : first == Dwc3Id ? 7 : 8;
    WUJI_LOG("wuji dp: census %u: next %s at %#x (%u registers)\n", n, stage[n], kRegAt[first], last - first + 1);
    // The line has to be on the disk before a register can stop the tablet.
    const uint32_t ask = &boot_log_ask ? boot_log_ask() : 0;
    for (unsigned ms = 0; ms < 1200 && !(ask && &boot_log_landed && boot_log_landed(ask)); ms += 20) IOSleep(20);
}
bool censusRead(void *, uint32_t at, uint32_t *value) {
    const vm_offset_t page = ml_io_map_unmappable(at & ~0xfffu, 0x1000, 7 /* VM_WIMG_IO */);
    if (!page) return false;
    *value = *reinterpret_cast<volatile uint32_t *>(page + (at & 0xfff));
    __asm__ volatile("dsb sy" ::: "memory");
    ml_io_unmap(page, 0x1000);
    return true;
}
const char *blockText(Block b) {
    static const char *const words[Blocks] = {"complete", "stopped: display not steady", "stopped: not mapped", "skipped: display AHB stopped",
        "skipped: domain off", "skipped: the domain's two words disagree", "skipped: a clock is stopped", "skipped: held in reset", "skipped: not DWC_usb31"};
    return words[b];
}
int runCensus() {
    if (boot_reset_guard_left(BR_GUARD_DISPLAY)) return EBUSY;   // someone else's
    if (const int error = boot_reset_guard(BR_GUARD_DISPLAY, 60)) return error;
    Census c;
    const CensusAccess access = {censusSteady, censusNext, censusRead, nullptr};
    census(c, access);
    (void)wuji_display_hold(false);
    (void)boot_reset_guard(BR_GUARD_DISPLAY, 0);
    const uint32_t *v = c.value;
    WUJI_LOG("wuji dp: census got %08x: %s; display %s; usb %s\n", c.got, blockText(c.all), blockText(c.display), blockText(c.usb));
    WUJI_LOG("wuji dp: gpio30 %08x io %x gpio60 %08x io %x; PHY domain %08x %08x aux %08x %08x pipe %08x rcg %08x ref %08x; disp ahb %08x\n",
             v[Gpio30], v[Gpio30Io], v[Gpio60], v[Gpio60Io], v[PhyGdsc], v[PhyCfg], v[UsbAux], v[UsbAuxCom], v[UsbPipe], v[UsbAuxRcg],
             v[UsbRef], v[DispAhb]);
    if (c.got >> MdssCfg & 1)
        WUJI_LOG("wuji dp: dispcc: MDSS domain %08x %08x mdp %08x rcg %08x %08x link %08x %08x pixel0 %08x aux %08x ahb %08x\n", v[MdssGdsc],
                 v[MdssCfg], v[MdpClk], v[MdpRcg], v[MdpSource], v[LinkClk], v[LinkIntf], v[PixelClk], v[DpAux], v[DispccAhb]);
    if (c.got >> UsbCfg & 1)
        WUJI_LOG("wuji dp: usb30: core %08x iface %08x aggr %08x utmi %08x sleep %08x bcr %08x domain %08x %08x id %08x version %08x\n", v[UsbCore],
                 v[UsbIface], v[UsbAggr], v[UsbUtmi], v[UsbSleep], v[UsbBcr], v[UsbGdsc], v[UsbCfg], v[Dwc3Id], v[Dwc3Version]);
    IOLockLock(g.lock);
    g.census = c;
    g.censused = true;
    IOLockUnlock(g.lock);
    return c.all == BlockDisplay ? EAGAIN : c.all ? EIO : 0;
}
}  // namespace

// ---- from WujiBattery.cpp ----
extern "C" void wuji_pmic_start(void) {
    if (g.lock || !(g.lock = IOLockAlloc())) return;
    __atomic_store_n(&g.timer, thread_call_allocate(tick, nullptr), __ATOMIC_RELEASE);
}
extern "C" void wuji_pmic_channel(ShengAdspChannel *channel) {
    if (!ready()) return;
    IOLockLock(g.lock);
    g.channel = channel;
    IOLockUnlock(g.lock);
}
extern "C" void wuji_pmic_state(int up) {
    if (!ready()) return;
    IOLockLock(g.lock);
    g.up = up != 0;
    if (!up) {
        // Everything of this connection: the send queues are emptied by WujiSoccp.cpp right after this, and refuse until it is up again.
        stopRound(WhyDown);
        for (unsigned i = 0; i < kPorts; ++i) forget(i);
        g.dueUntil = 0;
        g.waiting = false;
        g.ackCount = 0;
        if (g.linked) {g.linked = false; g.link.generation++;}
        bzero(g.seen, sizeof g.seen);
    } else {
        g.connection++;
        if (g.listening) (void)enable();   // the SOCCP has forgotten us
    }
    arm();
    IOLockUnlock(g.lock);
}
extern "C" void wuji_pmic_sent(void *, uint32_t ticket, int result) {
    if (!ready()) return;
    IOLockLock(g.lock);
    Counts &n = (ticket & 3) == KindUcsi ? g.ucsi : g.dp;
    if (result) n.dropped++; else n.sent++;
    if ((ticket & 3) == KindUcsi) {
        if (!result) g.dueUntil = inMs(kDueMs);
        else if (ticket == g.roundTicket) stopRound(result == SHENG_ADSP_LATE ? WhyTimeout : WhyUnsent);
    } else if ((ticket & 3) == KindAck && !result) g.acked++;
    IOLockUnlock(g.lock);
}
extern "C" bool wuji_pmic_receive(const uint8_t *m, uint32_t length) {
    if (!ready() || length < kHeader) return false;
    const uint32_t owner = get32(m), opcode = get32(m + 8);
    if (owner != kOwnerUcsi && owner != kOwnerDp) return false;
    Pan p = {};
    bool news = false;
    uint32_t answer = ~0u;
    IOLockLock(g.lock);
    if (owner == kOwnerUcsi && opcode == kNotify) {
        g.ucsi.notices++;
        if (length != 24 || get32(m + 4) != kNotice) g.ucsi.odd++;
        else {
            const uint32_t cci = get32(m + kHeader);
            const unsigned c = cciChange(cci);
            if (ucsiRunning(g.round)) ucsiChanged(g.round, cci);
            else if (c >= 1 && c <= kPorts) forget(c - 1);
        }
    } else if (owner == kOwnerUcsi) {
        uint8_t out[kLargest];
        bool took = false;
        g.ucsi.answers++;
        g.dueUntil = 0;   // one request at a time: this is its answer, in time or not
        const uint32_t n = ucsiAnswer(g.round, m, length, out, took);
        if (took) sendRound(out, n); else g.ucsi.odd++;
    } else if (panParse(m, length, p)) {
        g.dp.notices++;
        const uint64_t until = inMs(kAckMs);
        // In order: behind those that wait already.
        if (g.ackCount || !acknowledge(p.port, until)) {
            if (g.ackCount < kAcks) {g.acks[(g.ackHead + g.ackCount++) % kAcks] = {until, p.port}; g.ackRetried++;}
            else g.ackLate++;
        }
        news = !g.seen[p.port] || memcmp(&g.last[p.port], &p, sizeof p);
        g.seen[p.port] = true;
        g.last[p.port] = p;
        display(p);
    } else if ((opcode & 0xff) == kDpCommand) {
        g.dp.answers++;
        if (g.waiting) {g.waiting = false; g.answered = true; answer = msSince(g.enableAt);}
    } else g.dp.odd++;
    arm();
    IOLockUnlock(g.lock);
    if (news) WUJI_LOG("wuji dp: notice svid %04x port %u orientation %u mux %u pins %u hpd %u irq %u\n", p.svid, p.port, p.orientation, p.mux,
                       p.state & 0x3f, p.state >> 6 & 1, p.state >> 7);
    if (answer != ~0u) WUJI_LOG("wuji dp: PAN_EN answered after %u ms (%u bytes)\n", answer, length);
    return true;
}
extern "C" void wuji_pmic_power(const struct wuji_power *power) {
    if (!ready()) return;
    IOLockLock(g.lock);
    g.power = *power;
    IOLockWakeup(g.lock, &g.power, false);
    IOLockUnlock(g.lock);
}

// ---- for the USB and display drivers ----
extern "C" int wuji_typec_state(unsigned port, struct wuji_typec *out) {
    if (port >= kPorts || !out) return EINVAL;
    if (!ready()) return ENODATA;
    IOLockLock(g.lock);
    const bool known = g.known[port];
    if (known) *out = g.port[port];
    IOLockUnlock(g.lock);
    return known ? 0 : ENODATA;
}
extern "C" int wuji_dp_link(struct wuji_dp_link *out) {
    if (!out) return EINVAL;
    if (!ready()) return ENODATA;
    IOLockLock(g.lock);
    const bool linked = g.linked;
    if (linked) *out = g.link;
    IOLockUnlock(g.lock);
    return linked ? 0 : ENODATA;
}

// ---- sysctl ----
extern "C" int wuji_typec_command(int value) {
    if (value != 1 && value != 2) return EINVAL;
    int error = ENXIO;
    if (!ready() || !begin(error)) return error;
    if (value == 1) {
        const Why why = runRound(false);
        return end(why == WhyGood ? 0 : why == WhyRunning ? EBUSY : why == WhyTimeout ? ETIMEDOUT : EIO);
    }
    if (g.stopped) return end(EPERM);   // written below, while busy
    struct wuji_power before, after;
    if (!freshPower(&before)) {WUJI_LOG("wuji typec: no new battery reading: nothing sent\n"); return end(ETIMEDOUT);}
    logPower("typec", "before", before);
    const Why why = runRound(true);
    if (why == WhyRunning) return end(EBUSY);
    (void)freshPower(&after);
    logPower("typec", "after", after);
    if (!samePower(before, after)) {
        g.stopped = true;
        WUJI_LOG("wuji typec: THE POWER HAS CHANGED over the round, or cannot be read: no other one in this boot\n");
        return end(EIO);
    }
    return end(why == WhyGood ? 0 : why == WhyTimeout ? ETIMEDOUT : EIO);
}
extern "C" int wuji_dp_command(int value) {
    if (value != 1 && value != 2) return EINVAL;
    int error = ENXIO;
    if (!ready()) return error;
    if (value == 2) {   // needs no channel
        IOLockLock(g.lock);
        const bool busy = g.busy;
        g.busy = true;
        IOLockUnlock(g.lock);
        return busy ? EBUSY : end(runCensus());
    }
    if (!begin(error)) return error;
    IOLockLock(g.lock);
    const bool on = g.listening;
    IOLockUnlock(g.lock);
    if (on) return end(EALREADY);
    struct wuji_power before, after;
    if (!freshPower(&before)) {WUJI_LOG("wuji dp: no new battery reading: nothing sent\n"); return end(ETIMEDOUT);}
    logPower("dp", "before", before);
    IOLockLock(g.lock);
    const bool sent = g.listening = enable();
    arm();
    IOLockUnlock(g.lock);
    if (!sent) return end(EAGAIN);
    WUJI_LOG("wuji dp: PAN_EN queued, listening\n");
    IOSleep(3000);   // for the firmware to do whatever it does with it
    (void)freshPower(&after);
    logPower("dp", "after", after);
    if (samePower(before, after)) return end(0);
    WUJI_LOG("wuji dp: THE POWER HAS CHANGED since PAN_EN, or cannot be read\n");
    return end(EIO);
}
extern "C" size_t wuji_typec_text(char *text, size_t room) {
    size_t at = 0;
    if (ready()) {
        for (unsigned i = 0; i < kPorts; ++i) {
            at += (size_t)portText(text + at, room - at, i);
            at += (size_t)scnprintf(text + at, room - at, "\n");
        }
        IOLockLock(g.lock);
        const Ucsi u = g.look, r = g.round;
        const Counts n = g.ucsi;
        const uint32_t rounds = g.rounds, good = g.good, connection = g.connection;
        const bool up = g.up;
        IOLockUnlock(g.lock);
        at += (size_t)scnprintf(text + at, room - at, "buffer version %04x length %u cci %08x message %08x %08x %08x %08x\n", u.version,
                                u.bytes ? u.bytes + 16 : 0, u.cci, u.message[0], u.message[1], u.message[2], u.message[3]);
        at += (size_t)scnprintf(text + at, room - at, "channel %u connection %u rounds %u good %u last %s\nqueued %u sent %u dropped %u "
                                "answers %u notices %u odd %u\n", up, connection, rounds, good, r.step ? whyText(r.why) : "none", n.queued,
                                n.sent, n.dropped, n.answers, n.notices, n.odd);
    } else at = (size_t)scnprintf(text, room, "off\n");
    return at + 1;
}
extern "C" size_t wuji_dp_text(char *text, size_t room) {
    size_t at = 0;
    if (ready()) {
        struct wuji_dp_link l = {};
        if (wuji_dp_link(&l)) at = (size_t)scnprintf(text, room, "link valid 0\n");
        else at = (size_t)scnprintf(text, room, "link valid 1 gen %u pins %c lanes %u orientation %u mux %u hpd %u irqs %u\n", l.generation,
                                    l.pins ? 'A' + l.pins - 1 : '-', l.lanes, l.orientation, l.mux, l.hpd, l.interrupts);
        IOLockLock(g.lock);
        const Counts n = g.dp;
        const bool listening = g.listening, answered = g.answered, censused = g.censused;
        const uint32_t enables = g.enables, acked = g.acked, late = g.ackLate, retried = g.ackRetried;
        const Census c = g.census;
        IOLockUnlock(g.lock);
        at += (size_t)scnprintf(text + at, room - at, "listening %u answered %u enables %u\nqueued %u sent %u dropped %u answers %u notices %u "
                                "odd %u acks sent %u retried %u lost %u\n", listening, answered, enables, n.queued, n.sent, n.dropped, n.answers,
                                n.notices, n.odd, acked, retried, late);
        if (censused) at += (size_t)scnprintf(text + at, room - at, "census %08x: %s; display %s; usb %s\n", c.got, blockText(c.all),
                                              blockText(c.display), blockText(c.usb));
    } else at = (size_t)scnprintf(text, room, "off\n");
    return at + 1;
}
