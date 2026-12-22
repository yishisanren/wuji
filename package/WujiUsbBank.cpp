// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji USB: the identity map of the USB controller's stream, on and off again. Apple's controller drivers do no cache maintenance:
// Apple's fabric is coherent. Here coherence comes from the SMMU's output attributes, as in Linux (dma-coherent, IOMMU_CACHE page
// tables): a stage 1 context with an identity map of DRAM in 1 GiB blocks, Normal write-back inner shareable. No IOMapper: IODMACommand
// hands the physical address to the core, which the identity map turns back into the same address. The context is UniXNU-sheng's
// (QcomDwc3.cpp:345-417), programmed in the bank the boot loader's S2CR for stream 0x40 already selects; SMR and S2CR are not written.
// Users: WujiUsb.cpp (kern.wuji_usbhost "bank") and WujiQcomDwc3.cpp (wuji-f 0x100).
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include "AppsSmmuLock.h"
#include "ArmSmmu4KProgram.h"
#include "WujiUsbBank.h"

namespace {
constexpr uint32_t kSid = 0x40, kSmmuBytes = 0x100000;
void barrier() {__asm__ volatile("dsb sy" ::: "memory");}
int ioRead32(void *va, size_t at, uint32_t *v) {*v = static_cast<volatile uint32_t *>(va)[at / 4]; barrier(); return 0;}
// Gunyah emulates the SMMU's global registers and cannot decode a store of the zero register: "r" is always a general one.
int ioWrite32(void *va, size_t at, uint32_t v) {
    barrier();
    __asm__ volatile("str %w0, [%1]" :: "r"(v), "r"(static_cast<volatile uint32_t *>(va) + at / 4) : "memory");
    barrier();
    return 0;
}
int ioBarrier(void *) {barrier(); return 0;}

// In the order they are written, both ways: what decides how the TTBRs are read before the TTBRs, SCTLR (with M) last.
static uint32_t bankAt(const UsbBank &b, unsigned i) {
    static const uint16_t offset[11] __attribute__((section("__DATA_CONST,__const"))) = {0x1800, 0x1000, 0x10, 0x30, 0x20, 0x24, 0x28, 0x2c, 0x38, 0x3c, 0};
    return i < 2 ? offset[i] + 4 * b.route.bank : b.cb + offset[i];
}
static uint32_t bankRead(const ArmSmmu4KIo &io, uint32_t at) {
    uint32_t v = 0xffffffffu;
    io.read32(io.cookie, at, &v);
    return v;
}
static bool bankPut(const ArmSmmu4KIo &io, UsbBank &b, unsigned i, uint32_t v, uint32_t ignore) {
    b.at = bankAt(b, i); b.wanted = v;
    io.write32(io.cookie, b.at, v);
    io.barrier(io.cookie);
    b.seen = bankRead(io, b.at);
    return !((b.seen ^ v) & ~ignore);
}

// Reads only. The one stream match of sid, without a mask, and its bank, which no other entry leads to.
static bool bankRoute(const ArmSmmu4KIo &io, uint32_t sid, UsbBankRoute &r) {
    const uint32_t slots = bankRead(io, 0x20) & 255;
    unsigned matches = 0;
    r = {};
    for (uint32_t i = 0; i < slots; i++) {
        const uint32_t smr = bankRead(io, 0x800 + 4 * i);
        if (!(smr >> 31) || ((smr ^ sid) & 0x7fff & ~(smr >> 16))) continue;
        matches++;
        r = {i, 0, smr, bankRead(io, 0xc00 + 4 * i)};
        r.bank = r.s2cr & 255;
    }
    if (matches != 1 || (r.smr >> 16 & 0x7fff) || (r.s2cr >> 16 & 3)) return false;
    for (uint32_t i = 0; i < slots; i++) {
        const uint32_t s2cr = bankRead(io, 0xc00 + 4 * i);
        if (i != r.slot && bankRead(io, 0x800 + 4 * i) >> 31 && !(s2cr >> 16 & 3) && (s2cr & 255) == r.bank) return false;
    }
    return true;
}
static bool sameRoute(const UsbBankRoute &a, const UsbBankRoute &b) {return a.slot == b.slot && a.bank == b.bank && a.smr == b.smr && a.s2cr == b.s2cr;}
// The bank's registers against a list of them.
static bool bankIs(const ArmSmmu4KIo &io, UsbBank &b, const uint32_t (&list)[11]) {
    for (unsigned i = 0; i < 11; i++) {
        b.at = bankAt(b, i); b.wanted = list[i];
        if ((b.seen = bankRead(io, b.at)) != b.wanted) return false;
    }
    return true;
}

// Reads only. The route, and a bank that is not translating and has no fault waiting.
static UsbBankResult bankPlan(const ArmSmmu4KIo &io, uint32_t sid, UsbBank &b) {
    b = {};
    const uint32_t cr0 = bankRead(io, 0), id0 = bankRead(io, 0x20), id1 = bankRead(io, 0x24), id2 = bankRead(io, 0x28);
    const uint32_t slots = id0 & 255, banks = id1 & 255, s2banks = id1 >> 16 & 255;
    b.pages = 1u << ((id1 >> 28 & 7) + 1);
    // On, stage 1 there, AArch64 tables of 4 KiB, pages of 4 KiB, all of it inside the mapping.
    if ((cr0 & 1) || !(id0 >> 30 & 1) || !(id2 >> 12 & 1) || id1 >> 31 || !slots || slots > 128 || banks < 2 || banks > 128 ||
        b.pages > 128 || (b.pages + banks) * 4096u > io.register_bytes) return UsbBankClean;
    if (!bankRoute(io, sid, b.route) || b.route.bank >= banks || b.route.bank < s2banks) return UsbBankClean;
    b.cb = (b.pages + b.route.bank) * 4096;
    // An ASID of no bank that translates, whether a stream leads to it now or not (WujiDpu.c wuji_dpu_scanout_init). One that cannot be
    // an 8-bit ASID was not understood, and might be ours.
    uint64_t asids[4] = {1, 0, 0, 0};   // ASID 0 is what banks without one have
    for (uint32_t n = 0; n < banks; n++) {
        const uint32_t cb = (b.pages + n) * 4096;
        if (n == b.route.bank || !(bankRead(io, cb) & 1)) continue;
        b.at = cb + 0x24; b.seen = bankRead(io, b.at);
        const uint32_t id = b.seen >> 16;
        if (id > 255) return UsbBankClean;
        asids[id / 64] |= 1ull << id % 64;
    }
    while (b.asid < 256 && asids[b.asid / 64] >> b.asid % 64 & 1) b.asid++;
    for (unsigned i = 0; i < 11; i++) b.saved[i] = bankRead(io, bankAt(b, i));
    b.at = b.cb + 0x58; b.oldFsr = b.seen = bankRead(io, b.at);
    b.oldFar[0] = bankRead(io, b.cb + 0x60); b.oldFar[1] = bankRead(io, b.cb + 0x64);
    // What the boot loader leaves: stage 1 with stage 2 bypassed, 64-bit, translation off. A fault that waits there is not ours to clear.
    return b.asid < 256 && !(b.saved[10] & 1) && (b.saved[1] >> 16 & 3) == 1 && b.saved[0] == 1 && !(b.oldFsr & USB_BANK_FAULT) ? UsbBankOk : UsbBankClean;
}

// Everything back as bankPlan found it. Held, and nothing further written, unless translation is off, the TLB says that it is done and
// every register reads back.
static UsbBankResult bankOff(const ArmSmmu4KIo &io, UsbBank &b) {
    ArmSmmu4KProgramResult sync;
    const uint32_t sctlr = bankRead(io, b.cb);
    if ((sctlr & 1) && !bankPut(io, b, 10, sctlr & ~1u, 0)) return UsbBankHeld;
    b.at = b.cb + 0x7f4;
    if (ArmSmmu4KSyncContextTlb(&io, b.cb, b.asid, 0, 10000, &sync) != ArmSmmu4KSuccess) return UsbBankHeld;
    b.fsr = bankRead(io, b.cb + 0x58);
    b.far[0] = bankRead(io, b.cb + 0x60); b.far[1] = bankRead(io, b.cb + 0x64);
    if (const uint32_t ours = b.fsr & USB_BANK_FAULT) {       // written ones clear; none was there before
        b.at = b.cb + 0x58; b.wanted = 0;
        io.write32(io.cookie, b.at, ours);
        io.barrier(io.cookie);
        if ((b.seen = bankRead(io, b.at)) & USB_BANK_FAULT) return UsbBankHeld;
    }
    for (unsigned i = 0; i < 11; i++) if (!bankPut(io, b, i, b.saved[i], 0)) return UsbBankHeld;
    // And once more as a whole: a later write may have changed an earlier register; the stream's entries were never written.
    if (!bankIs(io, b, b.saved)) return UsbBankHeld;
    b.at = 0x800 + 4 * b.route.slot; b.wanted = b.route.smr;
    if ((b.seen = bankRead(io, b.at)) != b.wanted) return UsbBankHeld;
    b.at = 0xc00 + 4 * b.route.slot; b.wanted = b.route.s2cr;
    return (b.seen = bankRead(io, b.at)) == b.wanted ? UsbBankOk : UsbBankHeld;
}

// After bankPlan. table: 64 descriptors of 1 GiB (WujiQcomDwc3.cpp). What does not read back is taken back at once: Clean then, or Held.
// A TLB that does not say that it is done: Held at once.
static UsbBankResult bankOn(const ArmSmmu4KIo &io, UsbBank &b, uint64_t table) {
    ArmSmmu4KProgramResult sync;
    const uint32_t want[11] = {
        1,                                                      // CBA2R: AArch64
        1u << 16 | 0xfu << 12 | 3u << 8,                        // CBAR: stage 1 with stage 2 bypass
        2u | 7u << 15,                                          // TCR2: 40-bit output, upstream sign extension
        28u | 1u << 8 | 1u << 10 | 3u << 12 | 1u << 23,         // TCR: walks cacheable inner shareable, 4 KiB, no TTBR1
        (uint32_t)table, (uint32_t)(table >> 32) | b.asid << 16, 0, 0,
        0xff, 0,                                                // MAIR: attribute 0 is Normal write-back
        1u | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 12};           // SCTLR: M, TRE, AFE, CFRE, ASIDPNE
    bool ok = true;
    // TCR2.TBI and SCTLR.ASIDPNE may read otherwise than written: ArmSmmu4KValidateContextReadback.
    for (unsigned i = 0; ok && i < 10; i++) {ok = bankPut(io, b, i, want[i], i == 2 ? 0x60 : 0); b.on[i] = b.seen;}
    if (ok) {
        b.at = b.cb + 0x7f4;
        if (ArmSmmu4KSyncContextTlb(&io, b.cb, b.asid, 0, 10000, &sync) != ArmSmmu4KSuccess) return UsbBankHeld;
        ok = bankPut(io, b, 10, want[10], 0x1000);
        b.on[10] = b.seen;
    }
    if (ok) return UsbBankOk;
    const uint32_t at = b.at, seen = b.seen, wanted = b.wanted;
    const UsbBankResult r = bankOff(io, b);
    if (r != UsbBankOk) return r;
    b.at = at; b.seen = seen; b.wanted = wanted;
    return UsbBankClean;
}

UsbBank gBank, gFirst;              // gFirst: as the first plan that was Ok found it
ArmSmmu4KIo gIo;
bool gOn, gHeld;

// The table, made once and never released: a bank that could not be put back may still walk it. 0: no table.
uint64_t identityTable() {
    static IOBufferMemoryDescriptor *memory;
    static uint64_t pa;
    if (memory) return pa;
    memory = IOBufferMemoryDescriptor::withOptions((IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous, 4096, 4096);
    if (!memory || memory->prepare() != kIOReturnSuccess) return 0;
    uint64_t *table = static_cast<uint64_t *>(memory->getBytesNoCopy());
    bzero(table, 4096);
    // T0SZ 28: 64 GiB, the walk starts at level 1. Blocks: AF, inner shareable, AP unprivileged read/write, attribute 0, and not global:
    // the invalidation at both ends goes by our ASID. Below 2 GiB there is no DRAM, and a stray access should fault.
    // Not unrolled, or clang keeps the 62 descriptors as __TEXT,__literal16 constants (496 bytes of the full __TEXT).
#pragma clang loop unroll(disable) vectorize(disable)
    for (uint64_t i = 2; i < 64; ++i) table[i] = i << 30 | 1ull << 11 | 1ull << 10 | 3ull << 8 | 1ull << 6 | 1ull;
    for (uintptr_t at = reinterpret_cast<uintptr_t>(table); at < reinterpret_cast<uintptr_t>(table) + 4096; at += 64)
        __asm__ volatile("dc cvac, %0" :: "r"(at) : "memory");
    barrier();
    IOByteCount length = 0;
    const uint64_t at = memory->getPhysicalSegment(0, &length, kIOMemoryMapperNone);
    if (at && !(at & 4095) && length >= 4096 && at < 1ull << 40) pa = at;
    return pa;
}
}  // namespace

const UsbBank &wuji_usb_bank(void) {return gBank;}

UsbBankResult wuji_usb_bank_on(volatile uint32_t *smmu, const UsbBankRoute *expected, bool (*idle)(void), bool dry) {
    if (gHeld) return UsbBankHeld;
    const uint64_t table = dry ? 0 : identityTable();
    if (gOn || (!dry && !table)) return UsbBankClean;
    AppsSmmuLock lock;
    if (!lock.ready()) return UsbBankClean;
    gIo = {const_cast<uint32_t *>(smmu), kSmmuBytes, ioRead32, nullptr, ioWrite32, nullptr, ioBarrier};
    UsbBankResult r = bankPlan(gIo, kSid, gBank);
    if (r != UsbBankOk || (expected && !sameRoute(gBank.route, *expected))) return UsbBankClean;
    if (!gFirst.pages) gFirst = gBank;
    if (!sameRoute(gBank.route, gFirst.route) || !bankIs(gIo, gBank, gFirst.saved)) return UsbBankClean;
    if (dry) return UsbBankOk;
    if (!idle()) return UsbBankClean;
    r = bankOn(gIo, gBank, table);
    gOn = r == UsbBankOk;
    gHeld = r == UsbBankHeld;
    return r;
}

UsbBankResult wuji_usb_bank_off(bool (*idle)(void)) {
    if (gHeld || !gOn) return gHeld ? UsbBankHeld : UsbBankClean;
    AppsSmmuLock lock;
    UsbBankRoute now;
    const UsbBankResult r = lock.ready() && idle() && bankRoute(gIo, kSid, now) && sameRoute(now, gBank.route) && bankIs(gIo, gBank, gBank.on) ?
                            bankOff(gIo, gBank) : UsbBankHeld;
    gOn = false;
    gHeld = r != UsbBankOk;
    return r;
}
