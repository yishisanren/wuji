// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji USB host mode, first part: our subclass of the original AppleUSBXHCI of macOS 27.3 (26C5035r), loaded and registered, never
// instantiated yet. From the OPPO Pad Mini port's Opd2515XhciHost.cpp (0.5.1), which has it from UniXNU-iceland and UniXNU-sheng; its
// provider (interrupts, polling), the start and the way out are the next step (docs 2026-12-23-usb-host-plan.md, 1d).
// Built without __mod_init_func: the class registers when wuji_xhci_load runs, after the kext below it.
#include "OriginalUsbXhciABI.h"
#include "WujiXhciHost.h"
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
extern kmod_info_t g_kernel_kmod_info;
extern "C" void wuji_xhci_static_init(void) __asm__("__GLOBAL__sub_I_WujiXhciHost.cpp");
#define XHCI_TEXT(name, text) static const char name[] __attribute__((section("__DATA_CONST,__const"))) = text
XHCI_TEXT(kKext, "com.apple.driver.usb.AppleUSBXHCI");
XHCI_TEXT(kFamily, "AppleUSBXHCI");
XHCI_TEXT(kOurs, "WujiXhciHost");

class WujiXhciHost : public AppleUSBXHCI {
    OSDeclareDefaultStructors(WujiXhciHost)
    // Gunyah: 32-bit accesses, never of the zero register.
    static uint32_t ld32(volatile uint32_t *a) {
        uint32_t v;
        __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(a) : "memory");
        return v;
    }
    static void st32(volatile uint32_t *a, uint32_t v) {__asm__ volatile("str %w0, [%1]\n\tdsb sy" :: "r"(v), "r"(a) : "memory");}
public:
    uint32_t XHCI_DESIRED_POWER() override {return 3;}
    // The DWC3's 64-bit registers: read low then high, written high then low.
    uint64_t XHCI_READ64(void *base, uint32_t offset) override {
        volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
        const uint64_t low = ld32(at);
        return low | static_cast<uint64_t>(ld32(at + 1)) << 32;
    }
    void XHCI_WRITE64(void *base, uint32_t offset, uint64_t value) override {
        volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
        st32(at + 1, static_cast<uint32_t>(value >> 32));
        st32(at, static_cast<uint32_t>(value));
    }
};
OSDefineMetaClassAndStructors(WujiXhciHost, AppleUSBXHCI)

static bool known(const char *name) {
    const OSSymbol *symbol = OSSymbol::withCString(name);
    const OSMetaClass *meta = symbol ? OSMetaClass::copyMetaClassWithName(symbol) : nullptr;
    if (meta) meta->releaseMetaClass();
    OSSafeReleaseNULL(symbol);
    return meta != nullptr;
}

bool wuji_xhci_load(WujiXhciLoad &result) {
    static int32_t registered, postmod;
    result = {};
    result.existed = known(kFamily);
    result.kext = OSKextLoadKextWithIdentifier(kKext);
    result.exists = known(kFamily);
    // A failed start (kOSKextReturnStartStopError) may leave the class there too, of a kext that is on its way out: nothing is built on that.
    const bool loaded = result.kext == kOSReturnSuccess && result.exists;
    if (loaded && !registered) {
        if (void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name)) {
            wuji_xhci_static_init();
            postmod = OSMetaClass::postModLoad(handle);
            registered = postmod != kOSReturnSuccess ? -2 : known(kOurs) ? 1 : -3;
        } else registered = -1;
    }
    result.registered = registered; result.postmod = postmod;
    return loaded && registered == 1;
}
