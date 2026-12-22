// SPDX-License-Identifier: BSD-2-Clause-Patent
// What WujiPmicGlink.cpp decides, without the kernel: the messages of the USB-C owner (UCSI) and of the DisplayPort owner (altmode) on the
// SOCCP's PMIC GLINK channel, one round of UCSI commands, and which registers the census may read. Hosted: work/t115/host.
// Wire formats and CCI bits: UniXNU-pandora's opd2515 board (Opd2515UsbProto.h, from ucsi_qti_glink.ko and altmode-glink.ko); commands and
// status words: Linux drivers/usb/typec/ucsi/ucsi.h.
#ifndef WUJI_PMIC_GLINK_CORE_H
#define WUJI_PMIC_GLINK_CORE_H
#include <stdint.h>
#include <string.h>

namespace pmic {
constexpr uint32_t kOwnerUcsi = 0x800b, kOwnerDp = 0x800c;   // 0x800a is the battery's
constexpr uint32_t kRequest = 1, kNotice = 2;                // also what an answer to a request has
constexpr uint32_t kHeader = 12, kLargest = 544;
inline uint32_t get32(const uint8_t *p) {uint32_t v; memcpy(&v, p, 4); return v;}
inline void put32(uint8_t *p, uint32_t v) {memcpy(p, &v, 4);}
inline uint32_t header(uint8_t *out, uint32_t owner, uint32_t opcode) {
    put32(out, owner); put32(out + 4, kRequest); put32(out + 8, opcode);
    return kHeader;
}

// ---- UCSI ----
constexpr uint32_t kRead = 0x11, kWrite = 0x12, kNotify = 0x13;
constexpr uint32_t kCciUnsupported = 1u << 25, kCciCancelled = 1u << 26, kCciReset = 1u << 27, kCciBusy = 1u << 28, kCciAck = 1u << 29,
                   kCciError = 1u << 30, kCciDone = 1u << 31;
inline unsigned cciChange(uint32_t cci) {return cci >> 1 & 0x7f;}
inline unsigned cciLength(uint32_t cci) {return cci >> 8 & 0xff;}
constexpr uint64_t kPpmReset = 0x01, kAckCommand = 0x04 | 1ull << 17, kAckChange = 1ull << 16, kNoticesOff = 0x05,
                   kNoticesAll = 0x05 | 0xdbe7ull << 16, kGetCapability = 0x06, kGetPdos = 0x10, kGetStatus = 0x12;
constexpr unsigned kPorts = 2, kLooks = 4;   // of one port in one round
// How a round ended; WujiPmicGlink.cpp has the words for the log.
enum Why : uint8_t {WhyRunning, WhyGood, WhyTimeout, WhyDown, WhyUnsent, WhyShape, WhyReturned, WhyVersion, WhyError, WhyUnsupported,
                    WhyCancelled, WhyReset, WhyLength, WhyPorts, WhyCount};
enum Step : uint8_t {StepNone, StepLook, StepFirst, StepClear, StepReset, StepEnable, StepEnableAck, StepCap, StepCapAck, StepStatus,
                     StepStatusAck, StepPdos, StepPdosAck};
struct UcsiPort {uint32_t status, rdo, pdo[4]; uint8_t pdos; bool read;};
struct Ucsi {
    Step step;
    Why why;
    bool full, poll;              // poll: ask for the buffer again at the next tick
    uint8_t want;                 // the opcode of the one answer that is due, 0: none
    uint8_t ports, port, changed; // connectors the PPM has; the one being asked, from 1; bit n: connector n + 1 has changed since it was read
    uint8_t looks[kPorts];
    uint16_t version;
    uint32_t bytes;               // of the PPM's buffer: 48 (UCSI 1.x) or 528
    uint32_t cci, returned, message[4];
    UcsiPort at[kPorts];
};

inline uint32_t ucsiStart(Ucsi &u, bool full, uint8_t *out) {
    memset(&u, 0, sizeof u);
    u.full = full;
    u.step = full ? StepFirst : StepLook;
    u.want = kRead;
    return header(out, kOwnerUcsi, kRead);
}
inline void ucsiEnd(Ucsi &u, Why why) {
    if (u.why != WhyRunning || u.step == StepNone) return;
    u.why = why; u.want = 0; u.poll = false;
}
inline bool ucsiRunning(const Ucsi &u) {return u.step != StepNone && u.why == WhyRunning;}
inline void ucsiChanged(Ucsi &u, uint32_t cci) {
    const unsigned c = cciChange(cci);
    if (c >= 1 && c <= kPorts) u.changed |= (uint8_t)(1u << (c - 1));
}
inline uint32_t ucsiIssue(Ucsi &u, Step step, uint64_t control, uint8_t *out) {
    const uint32_t total = kHeader + u.bytes + 4;
    memset(out, 0, total);
    header(out, kOwnerUcsi, kWrite);
    put32(out + kHeader + 8, (uint32_t)control);
    put32(out + kHeader + 12, (uint32_t)(control >> 32));
    u.step = step; u.want = kWrite; u.poll = false;
    return total;
}
inline uint32_t ucsiStatus(Ucsi &u, unsigned port, uint8_t *out) {
    u.port = (uint8_t)port;
    u.looks[port - 1]++;
    return ucsiIssue(u, StepStatus, kGetStatus | (uint64_t)port << 16, out);
}
// After a port is done: the ports not looked at yet, then those that changed meanwhile; a port that keeps changing is left unread.
inline uint32_t ucsiNextPort(Ucsi &u, uint8_t *out) {
    const unsigned have = u.ports < kPorts ? u.ports : kPorts;
    for (unsigned p = 1; p <= have; ++p) if (!u.at[p - 1].read && !u.looks[p - 1]) return ucsiStatus(u, p, out);
    for (unsigned p = 1; p <= have; ++p) if ((u.changed >> (p - 1) & 1) && u.looks[p - 1] < kLooks) return ucsiStatus(u, p, out);
    ucsiEnd(u, WhyGood);
    return 0;
}
// One look at the PPM's buffer in a full round: what to send next (0: nothing now). Every command is acknowledged before the next one, and
// the completion it waits for is never the one of the step before, so what the PPM has not replaced yet is not taken for an answer.
inline uint32_t ucsiAdvance(Ucsi &u, uint8_t *out) {
    const uint32_t cci = u.cci;
    if (u.step >= StepEnable) ucsiChanged(u, cci);
    u.poll = true;
    if ((cci & kCciBusy) && u.step != StepFirst) return 0;   // a reset may be asked for at any time, also of one that is stuck
    UcsiPort *at = u.port ? &u.at[u.port - 1] : nullptr;
    switch (u.step) {
    case StepFirst:
        // Linux ucsi_reset_ppm: a reset completion still there from before is cleared with a command, or it would be taken for ours.
        return cci & kCciReset ? ucsiIssue(u, StepClear, kNoticesOff, out) : ucsiIssue(u, StepReset, kPpmReset, out);
    case StepReset:
        return cci & kCciReset ? ucsiIssue(u, StepEnable, kNoticesAll, out) : 0;
    case StepEnableAck: case StepCapAck: case StepStatusAck: case StepPdosAck:
        if (cci & kCciReset) {ucsiEnd(u, WhyReset); return 0;}
        if (!(cci & kCciAck)) {
            if ((cci & (kCciError | kCciUnsupported)) && !(cci & kCciDone)) ucsiEnd(u, cci & kCciError ? WhyError : WhyUnsupported);
            return 0;
        }
        if (u.step == StepEnableAck) return ucsiIssue(u, StepCap, kGetCapability, out);
        if (u.step == StepStatusAck && (at->status >> 19 & 1) && (at->status >> 16 & 7) == 3)   // connected, with a PD contract
            // The other side's: what a source offers us, or what a sink takes from us.
            return ucsiIssue(u, StepPdos, kGetPdos | (uint64_t)u.port << 16 | 1ull << 23 | 3ull << 32 |
                                              (at->status >> 20 & 1 ? 0 : 1ull << 34), out);
        return ucsiNextPort(u, out);
    default: break;
    }
    // A command: StepClear, StepEnable, StepCap, StepStatus, StepPdos.
    if (cci & kCciReset && !(cci & kCciDone)) {
        if (u.step > StepEnable) ucsiEnd(u, WhyReset);   // before: the completion of the reset itself
        return 0;
    }
    if (cci & kCciCancelled) {ucsiEnd(u, WhyCancelled); return 0;}
    const bool bad = cci & (kCciError | kCciUnsupported);
    if (bad && u.step != StepPdos) {ucsiEnd(u, cci & kCciError ? WhyError : WhyUnsupported); return 0;}
    if (!bad && !(cci & kCciDone)) return 0;
    const unsigned length = cciLength(cci);
    switch (u.step) {
    case StepClear: return ucsiIssue(u, StepReset, kPpmReset, out);
    case StepEnable: return ucsiIssue(u, StepEnableAck, kAckCommand, out);
    case StepCap:
        if (length != 16) {ucsiEnd(u, WhyLength); return 0;}
        u.ports = (uint8_t)(u.message[1] & 0x7f);
        if (!u.ports) {ucsiEnd(u, WhyPorts); return 0;}
        return ucsiIssue(u, StepCapAck, kAckCommand, out);
    case StepStatus:
        if (length < 9 || length > u.bytes - 16) {ucsiEnd(u, WhyLength); return 0;}   // 9 bytes in UCSI 1.x, more since
        *at = UcsiPort{u.message[0], u.message[1], {}, 0, true};
        u.changed &= (uint8_t)~(1u << (u.port - 1));
        return ucsiIssue(u, StepStatusAck, kAckCommand | (cciChange(cci) == u.port ? kAckChange : 0), out);
    default:   // StepPdos; a partner may have none to tell
        if (!bad && (length > 16 || length % 4)) {ucsiEnd(u, WhyLength); return 0;}
        at->pdos = bad ? 0 : (uint8_t)(length / 4);
        for (unsigned i = 0; i < at->pdos; ++i) at->pdo[i] = u.message[i];
        return ucsiIssue(u, StepPdosAck, kAckCommand, out);
    }
}
// An answer (not a notice). Returns the bytes to send. `took`: it was the one that was due.
inline uint32_t ucsiAnswer(Ucsi &u, const uint8_t *m, uint32_t length, uint8_t *out, bool &took) {
    took = false;
    if (!ucsiRunning(u) || !u.want || get32(m + 8) != u.want) return 0;   // late, or out of order
    took = true;
    u.want = 0;
    if (get32(m + 4) != kRequest) {ucsiEnd(u, WhyShape); return 0;}
    if (get32(m + 8) == kWrite) {
        if (length != 16) {ucsiEnd(u, WhyShape); return 0;}
        if ((u.returned = get32(m + 12))) {ucsiEnd(u, WhyReturned); return 0;}
        u.want = kRead;
        return header(out, kOwnerUcsi, kRead);
    }
    if ((length != 64 && length != 544) || (u.bytes && length != u.bytes + 16)) {ucsiEnd(u, WhyShape); return 0;}
    if ((u.returned = get32(m + length - 4))) {ucsiEnd(u, WhyReturned); return 0;}
    if (!u.bytes) {
        u.bytes = length - 16;
        u.version = (uint16_t)get32(m + kHeader);
        if (!u.version || u.version > 0x0210) {ucsiEnd(u, WhyVersion); return 0;}   // ucsi_qti_glink.ko refuses newer ones
    }
    u.cci = get32(m + kHeader + 4);
    memcpy(u.message, m + kHeader + 16, sizeof u.message);
    if (!u.full) {ucsiEnd(u, WhyGood); return 0;}
    if ((u.version > 0x0120) != (u.bytes == 528)) {ucsiEnd(u, WhyVersion); return 0;}   // nothing is written by a layout in doubt
    return ucsiAdvance(u, out);
}
inline uint32_t ucsiTick(Ucsi &u, uint8_t *out) {
    if (!ucsiRunning(u) || !u.poll) return 0;
    u.poll = false;
    u.want = kRead;
    return header(out, kOwnerUcsi, kRead);
}

// ---- DisplayPort (altmode-glink) ----
constexpr uint32_t kDpCommand = 0x15, kDpNotice = 0x16, kPanEnable = 0x10, kPanAck = 0x11, kPanBytes = 24, kSvidDp = 0xff01;
inline uint32_t panCommand(uint8_t *out, uint32_t command, uint8_t port) {
    memset(out, 0, kPanBytes);
    header(out, kOwnerDp, kDpCommand);
    put32(out + 12, command);
    out[16] = port;
    return kPanBytes;
}
struct Pan {uint16_t svid; uint8_t port, orientation, mux, state;};   // state: pins in bits 5:0 (1 to 6: A to F), 6 HPD, 7 HPD interrupt
// A notice that is owed an ACK.
inline bool panParse(const uint8_t *m, uint32_t length, Pan &p) {
    if (length != 32 || (get32(m + 8) & 0xff) != kDpNotice || m[12] > 3) return false;
    p = {(uint16_t)(get32(m + 8) >> 16), m[12], m[13], m[14], m[20]};
    return true;
}
// And one that says something about the display on the port whose lanes reach the DP controller: a pin assignment that exists with an
// orientation, or none (nothing there).
inline bool panIsDp(const Pan &p) {
    const unsigned pins = p.state & 0x3f;
    return p.svid == kSvidDp && p.port == 0 && (pins ? pins <= 6 && p.orientation <= 1 : !(p.state & 0x40));
}

// ---- the register census ----
enum Reg : uint8_t {Gpio30, Gpio30Io, Gpio60, Gpio60Io, PhyGdsc, PhyCfg, UsbAux, UsbAuxCom, UsbPipe, UsbAuxRcg, UsbRef, DispAhb,
                    MdssGdsc, MdssCfg, MdpClk, MdpRcg, MdpSource, LinkClk, LinkIntf, PixelClk, DpAux, DispccAhb,
                    UsbCore, UsbIface, UsbAggr, UsbUtmi, UsbSleep, UsbBcr, UsbGdsc, UsbCfg, Dwc3Id, Dwc3Version, Regs};
#define PMIC_CONST __attribute__((section("__DATA_CONST,__const")))
static const uint32_t kRegAt[Regs] PMIC_CONST = {
    0x0f11e000, 0x0f11e004, 0x0f13c000, 0x0f13c004, 0x00150018, 0x0015001c, 0x00139068, 0x0013906c, 0x00139070, 0x00139078, 0x01fd504c,
    0x00127004, 0x09bab000, 0x09bab004, 0x09baa010, 0x09baa164, 0x09baa168, 0x09baa05c, 0x09baa064, 0x09baa06c, 0x09baa074, 0x09baa0c4,
    0x00139018, 0x00139090, 0x00139094, 0x0013902c, 0x00139028, 0x00139000, 0x00139004, 0x00139008, 0x0a60c120, 0x0a60c1a0};
// Why the registers after it were not read.
enum Block : uint8_t {BlockNone, BlockDisplay, BlockMap, BlockAhb, BlockDomain, BlockConflict, BlockClock, BlockHeld, BlockId, Blocks};
struct Census {uint32_t got; uint32_t value[Regs]; Block all, display, usb;};
struct CensusAccess {
    bool (*steady)(void *);                        // the display is on and stays so for a moment
    void (*next)(void *, unsigned first, unsigned last);   // said before a region is touched
    bool (*read)(void *, uint32_t at, uint32_t *value);
    void *context;
};
inline bool clockRuns(uint32_t cbcr) {return cbcr && cbcr != ~0u && !(cbcr >> 31);}
// Linux gdsc.c POLL_CFG_GDSCR: bit 16 of the word after the GDSCR counts; the GDSCR's own bit 31 only has to agree.
inline Block domain(uint32_t gdscr, uint32_t cfg) {
    if (gdscr == ~0u || cfg == ~0u || (gdscr >> 31) != (cfg >> 16 & 1)) return BlockConflict;
    return cfg >> 16 & 1 ? BlockNone : BlockDomain;
}
inline Block censusRegion(Census &c, const CensusAccess &a, unsigned first, unsigned last) {
    a.next(a.context, first, last);
    if (!a.steady(a.context)) return BlockDisplay;
    for (unsigned r = first; r <= last; ++r) {
        if (!a.read(a.context, kRegAt[r], &c.value[r])) return BlockMap;
        c.got |= 1u << r;
    }
    return BlockNone;
}
inline Block censusDisplay(Census &c, const CensusAccess &a) {
    if (!clockRuns(c.value[DispAhb])) return BlockAhb;
    if (Block b = censusRegion(c, a, MdssGdsc, MdssCfg)) return b;
    if (Block b = domain(c.value[MdssGdsc], c.value[MdssCfg])) return b;
    return censusRegion(c, a, MdpClk, DispccAhb);
}
inline Block censusUsb(Census &c, const CensusAccess &a) {
    if (Block b = censusRegion(c, a, UsbCore, UsbCfg)) return b;
    for (unsigned r = UsbCore; r <= UsbSleep; ++r) if (!clockRuns(c.value[r])) return BlockClock;
    if (c.value[UsbBcr] & 1) return BlockHeld;
    if (Block b = domain(c.value[UsbGdsc], c.value[UsbCfg])) return b;
    if (Block b = censusRegion(c, a, Dwc3Id, Dwc3Id)) return b;
    if (c.value[Dwc3Id] >> 16 != 0x3331) return BlockId;   // DWC_usb31
    return censusRegion(c, a, Dwc3Version, Dwc3Version);
}
inline void census(Census &c, const CensusAccess &a) {
    memset(&c, 0, sizeof c);
    static const uint8_t first[][2] PMIC_CONST = {{Gpio30, Gpio60Io}, {PhyGdsc, UsbAuxRcg}, {UsbRef, UsbRef}, {DispAhb, DispAhb}};
    for (const auto &r : first) if ((c.all = censusRegion(c, a, r[0], r[1]))) return;
    if ((c.display = censusDisplay(c, a)) == BlockDisplay) {c.all = BlockDisplay; return;}
    if ((c.usb = censusUsb(c, a)) == BlockDisplay) c.all = BlockDisplay;
}
}  // namespace pmic
#endif
