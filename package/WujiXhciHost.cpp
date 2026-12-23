// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji USB host mode, Apple's side: the provider of the original AppleUSBXHCI of macOS 27.3 (26C5035r) for the controller at 0x0a600000, our
// subclass of it, and the way in and out. From the OPPO Pad Mini port's Opd2515XhciHost.cpp (86ad1cd), which has it from UniXNU-iceland
// and UniXNU-sheng. Changed: the log, one caller instead of thread calls, an interrupt that is still being served is waited for, more than
// eight devices in one go, and a driver that does not stop is told to the caller.
// Three interrupt sources, as the driver asks for: 0 is the controller's line (SPI 133, level), 1 and 2 (transfers, isochronous) have none
// here and are looked at every 4 ms while something moves, else every 20 ms.
// Built without __mod_init_func: the class registers when wuji_xhci_load runs, after the kext below it.
#include "OriginalUsbXhciABI.h"
#include "WujiXhciHost.h"
#include "WujiLog.h"
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOInterrupts.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
extern kmod_info_t g_kernel_kmod_info;
extern "C" boolean_t ml_set_interrupts_enabled(boolean_t enable);
extern "C" int ml_io_increase_timeouts_phys(vm_offset_t base, unsigned int size, uint32_t read_us, uint32_t write_us);
extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" int armcpu_spi_mask(uint32_t, bool) __attribute__((weak_import));
extern "C" void wuji_pm_usb_host(int active);       // patch macos-0102: IOServicePM.cpp
extern "C" void wuji_xhci_static_init(void) __asm__("__GLOBAL__sub_I_WujiXhciHost.cpp");
#define XHCI_TEXT(name, text) static const char name[] __attribute__((section("__DATA_CONST,__const"))) = text
XHCI_TEXT(kKext, "com.apple.driver.usb.AppleUSBXHCI");
XHCI_TEXT(kFamily, "AppleUSBXHCI");
XHCI_TEXT(kOurs, "WujiXhciHost");
XHCI_TEXT(kNode, "usb-host0");
XHCI_TEXT(kBus, "bus-number");
XHCI_TEXT(kPort, "AppleUSBHostPort");
XHCI_TEXT(kDevice, "IOUSBHostDevice");
XHCI_TEXT(kHid, "IOUSBHostHIDDevice");
XHCI_TEXT(kDisk, "IOUSBMassStorageDriver");

namespace {
constexpr uint64_t kBase = 0x0a600000;
constexpr uint32_t kBytes = 0x8000, kLine = 165;        // SPI 133
constexpr uint32_t kStopMost = 4000, kFreeMost = 10000; // ms

// Gunyah: 32-bit accesses, never of the zero register.
uint32_t ld32(volatile uint32_t *a) {
    uint32_t v;
    __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(a) : "memory");
    return v;
}
void st32(volatile uint32_t *a, uint32_t v) {__asm__ volatile("str %w0, [%1]\n\tdsb sy" :: "r"(v), "r"(a) : "memory");}
template <class T> T get(T &from) {return __atomic_load_n(&from, __ATOMIC_ACQUIRE);}
template <class T, class V> void put(T &to, V value) {__atomic_store_n(&to, (T)value, __ATOMIC_RELEASE);}

uint32_t gInterrupts, gPolls, gSeen, gStopped, gFreed, gServed, gPrimary;     // atomics
}

// The provider: device memory, three interrupt sources, the bus number.
class WujiUsbHostNub : public IOService {
    OSDeclareDefaultStructors(WujiUsbHostNub)
    struct Source {IOInterruptAction action; OSObject *target; void *context; bool enabled;};
    static constexpr int kSources = 3;
    Source source[kSources];
    void mask() {if (&armcpu_spi_mask) (void)armcpu_spi_mask(kLine, !(get(source[0].enabled) && get(source[0].action)));}
    void call(int s) {
        // The action first: what unregisterInterrupt takes away it takes away in this order, and then waits. In one order with the mark that
        // it is being served, for all processors: an acquire alone may come before that mark.
        if (const IOInterruptAction action = __atomic_load_n(&source[s].action, __ATOMIC_SEQ_CST); action && get(source[s].enabled))
            action(source[s].target, source[s].context, this, s);
    }
public:
    static void primary(void *);
    bool polled() {return get(source[1].action) || get(source[2].action);}
    void secondary() {                      // interrupts masked; from the line's handler and from the poll, one at a time
        if (__atomic_exchange_n(&gServed, 1u, __ATOMIC_SEQ_CST)) return;
        for (int s = 1; s < kSources; ++s) call(s);
        put(gServed, 0u);
    }
    IOReturn getInterruptType(int s, int *type) override {
        if (s < 0 || s >= kSources || !type) return kIOReturnNoInterrupt;
        *type = s ? kIOInterruptTypeEdge : kIOInterruptTypeLevel;
        return kIOReturnSuccess;
    }
    IOReturn registerInterrupt(int s, OSObject *owner, IOInterruptAction handler, void *context) override;
    IOReturn unregisterInterrupt(int s) override {
        if (s < 0 || s >= kSources) return kIOReturnNoInterrupt;
        put(source[s].enabled, false);
        if (s == 0) mask();
        __atomic_store_n(&source[s].action, (IOInterruptAction)nullptr, __ATOMIC_SEQ_CST);
        // Whoever has read the action before that is in it now, on another processor, and its owner is about to go: as long as it takes. One
        // that never comes out ends in the guard's reset.
        while (__atomic_load_n(s ? &gServed : &gPrimary, __ATOMIC_SEQ_CST)) IODelay(1);
        return kIOReturnSuccess;
    }
    IOReturn enableInterrupt(int s) override {return enable(s, true);}
    IOReturn disableInterrupt(int s) override {return enable(s, false);}      // also from the handler itself: waits for nobody
private:
    IOReturn enable(int s, bool on) {
        if (s < 0 || s >= kSources) return kIOReturnNoInterrupt;
        put(source[s].enabled, on);
        if (s == 0) mask();
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(WujiUsbHostNub, IOService)

class WujiXhciHost : public AppleUSBXHCI {
    OSDeclareDefaultStructors(WujiXhciHost)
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
    void stop(IOService *provider) override {
        AppleUSBXHCI::stop(provider);
        put(gStopped, 1u);
    }
    void free() override {
        AppleUSBXHCI::free();
        put(gFreed, 1u);                    // no member after that
    }
    // AppleUSBHostController's own: the array of ports at 0x548, how many at 0x550 (26C5035r).
    void census(uint32_t &made, uint32_t &count) const {
        const uint8_t *self = reinterpret_cast<const uint8_t *>(this);
        void *const *ports = *reinterpret_cast<void *const *const *>(self + 0x548);
        count = *reinterpret_cast<const uint32_t *>(self + 0x550);
        made = 0;
        for (uint32_t i = 0; ports && i < count && i < 32; ++i) made += ports[i] != nullptr;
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

namespace {
WujiUsbHostNub *gActive;                    // atomic: whom the line and the poll serve
WujiUsbHostNub *gNub;                       // these two the caller's thread's own
WujiXhciHost *gHost;
thread_call_t gPoll;
volatile uint32_t *gRuntime;                // the interrupters' registers, for the poll
uint64_t gBusyUntil, gHold;
uint32_t gPowered[8], gPoweredCount;        // devices that have had their power state, the last eight

void pollIn(uint32_t ms) {
    uint64_t at;
    clock_interval_to_deadline(ms, kMillisecondScale, &at);
    thread_call_enter_delayed(gPoll, at);
}
void poll(thread_call_param_t, thread_call_param_t) {
    WujiUsbHostNub *const nub = get(gActive);
    if (!nub || !nub->polled()) return;
    __atomic_fetch_add(&gPolls, 1u, __ATOMIC_RELAXED);
    const uint32_t interrupts = get(gInterrupts);
    // IMAN of interrupters 1 and 2: bit 0, pending.
    const bool busy = interrupts != gSeen || (gRuntime && ((ld32(gRuntime + 0x40 / 4) | ld32(gRuntime + 0x60 / 4)) & 1u));
    gSeen = interrupts;
    const boolean_t was = ml_set_interrupts_enabled(FALSE);
    nub->secondary();
    ml_set_interrupts_enabled(was);
    const uint64_t now = mach_absolute_time();
    if (busy) gBusyUntil = now + gHold;
    if (get(gActive)) pollIn(now < gBusyUntil ? 4 : 20);
}
uint32_t instances(const char *name) {
    uint32_t n = 0;
    OSDictionary *match = IOService::serviceMatching(name);
    OSIterator *it = match ? IOService::getMatchingServices(match) : nullptr;
    while (it && it->getNextObject()) n++;
    OSSafeReleaseNULL(it);
    OSSafeReleaseNULL(match);
    return n;
}
// Nobody comes from the line or the poll any more, however long that takes.
void silence() {
    __atomic_store_n(&gActive, (WujiUsbHostNub *)nullptr, __ATOMIC_SEQ_CST);
    if (&armcpu_spi_mask) (void)armcpu_spi_mask(kLine, true);
    // With THREAD_CALL_OPTIONS_ONCE it waits for the one that runs, too, and not only if none was queued. One that this one still queues finds
    // nobody above.
    (void)thread_call_cancel_wait(gPoll);
    while (__atomic_load_n(&gPrimary, __ATOMIC_SEQ_CST)) IODelay(1);
}
// All references of the driver gone: only then is nothing of it left that could come back to the controller or to this file. ms: waited so far.
bool freed(uint32_t &ms) {
    for (uint32_t i = 0; i < kFreeMost && !get(gFreed); i += 10, ms += 10) IOSleep(10);
    return get(gFreed);
}
}

void WujiUsbHostNub::primary(void *) {
    __atomic_store_n(&gPrimary, 1u, __ATOMIC_SEQ_CST);
    WujiUsbHostNub *const nub = __atomic_load_n(&gActive, __ATOMIC_SEQ_CST);
    __atomic_fetch_add(&gInterrupts, 1u, __ATOMIC_RELAXED);
    if (nub && get(nub->source[0].enabled) && get(nub->source[0].action)) {
        nub->call(0);
        nub->secondary();
    } else if (&armcpu_spi_mask) (void)armcpu_spi_mask(kLine, true);      // a level nobody would take back
    put(gPrimary, 0u);
}
IOReturn WujiUsbHostNub::registerInterrupt(int s, OSObject *owner, IOInterruptAction handler, void *context) {
    static bool attached;                   // the line, for good
    if (s < 0 || s >= kSources || !handler) return kIOReturnNoInterrupt;
    if (get(source[s].action)) return kIOReturnNoResources;
    source[s].target = owner; source[s].context = context;
    put(source[s].enabled, false);
    put(source[s].action, handler);
    if (s) {
        pollIn(4);
        return kIOReturnSuccess;
    }
    if (!attached) {
        const int error = &armcpu_spi_attach ? armcpu_spi_attach(kLine, false, primary, nullptr, nullptr, nullptr) : (int)kIOReturnUnsupported;
        if (error) {
            WUJI_LOG("wuji xhci: interrupt %u not attached (%#x)\n", kLine, (unsigned)error);
            put(source[0].action, (IOInterruptAction)nullptr);
            return kIOReturnNoResources;
        }
        attached = true;
    }
    mask();
    return kIOReturnSuccess;
}

int wuji_xhci_enter(void) {
    static IOMemoryMap *map;
    if (gNub) return -1;
    if (!map) {
        // An access that Gunyah takes a while over is no reason for a panic (500 us otherwise).
        (void)ml_io_increase_timeouts_phys(kBase, kBytes, 50000, 50000);
        IODeviceMemory *memory = IODeviceMemory::withRange(kBase, kBytes);
        map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly) : nullptr;
        OSSafeReleaseNULL(memory);
        gPoll = map ? thread_call_allocate_with_options(poll, nullptr, THREAD_CALL_PRIORITY_HIGH, THREAD_CALL_OPTIONS_ONCE) : nullptr;
        nanoseconds_to_absolutetime(250000000, &gHold);
    }
    if (!map || !gPoll) return -2;
    volatile uint32_t *const registers = reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress());
    const uint32_t runtime = ld32(registers + 0x18 / 4) & ~0x1fu;       // RTSOFF
    gRuntime = runtime && runtime + 0x80 <= kBytes ? registers + runtime / 4 : nullptr;
    put(gStopped, 0u); put(gFreed, 0u);
    gPoweredCount = 0;
    gSeen = get(gInterrupts);
    gBusyUntil = mach_absolute_time() + gHold;
    wuji_pm_usb_host(1);

    int step = -3;
    WujiUsbHostNub *nub = OSTypeAlloc(WujiUsbHostNub);
    IODeviceMemory *range = IODeviceMemory::withRange(kBase, kBytes);
    const OSObject *only = range;
    OSArray *ranges = range ? OSArray::withObjects(&only, 1) : nullptr;
    const uint32_t zero = 0;
    OSData *bus = OSData::withBytes(&zero, sizeof zero);
    IOService *platform = IOService::getPlatform();
    bool attached = false, made = false;
    if (nub && nub->init() && ranges && bus && platform) {
        nub->setDeviceMemory(ranges);
        nub->setName(kNode);
        nub->setProperty(kBus, bus);
        step = -4;
        attached = nub->attach(platform);
    }
    if (attached) {
        nub->registerService();
        put(gActive, nub);
        WujiXhciHost *host = OSTypeAlloc(WujiXhciHost);
        made = host;
        if (!host || !host->init()) step = -5;
        else if (!host->attach(nub)) step = -6;
        else if (!host->start(nub)) {host->detach(nub); step = -7;}
        else {step = 0; gHost = host; host->retain();}
        OSSafeReleaseNULL(host);
    }
    OSSafeReleaseNULL(ranges);
    OSSafeReleaseNULL(range);
    OSSafeReleaseNULL(bus);
    if (!step) {
        gNub = nub;
        return 0;
    }
    if (attached) nub->terminate(kIOServiceSynchronous);
    uint32_t ms = 0;
    if (made && !freed(ms)) {               // somebody still has it, a power change that is under way: as wuji_xhci_leave
        WUJI_LOG("wuji xhci: step %d, and not freed after %u ms\n", step, ms);
        gNub = nub;
        return 1;
    }
    silence();
    OSSafeReleaseNULL(nub);
    wuji_pm_usb_host(0);
    return step;
}

bool wuji_xhci_leave(void) {
    WujiUsbHostNub *nub = gNub;
    if (!nub) return true;
    // AppleUSBHostController::didTerminate leaves the last power change, which saves the controller's registers, to a thread call: terminate
    // comes back before that. The line and the poll go on until the driver has really stopped (OPPO 86ad1cd: a panic otherwise).
    nub->terminate(kIOServiceSynchronous);
    uint32_t ms = 0;
    for (; ms < kStopMost && !get(gStopped); ms += 10) IOSleep(10);
    const bool stopped = get(gStopped);
    const int references = gHost->getRetainCount();     // 1: ours alone
    if (stopped) OSSafeReleaseNULL(gHost);
    const bool gone = stopped && freed(ms);
    WUJI_LOG("wuji xhci: stopped %d with %d references, freed %d, %u ms, %u interrupts, %u polls\n", stopped, references, gone, ms,
             get(gInterrupts), get(gPolls));
    if (!gone) return false;                // it still has everything it had, and there is no second one beside it
    silence();
    gNub = nullptr;
    nub->release();
    wuji_pm_usb_host(0);
    return true;
}

void wuji_xhci_power(void) {
    OSIterator *it = gHost ? gHost->getChildIterator(gIOServicePlane) : nullptr;
    while (OSObject *o = it ? it->getNextObject() : nullptr) {
        IOService *port = OSDynamicCast(IOService, o);
        if (!port || !port->metaCast(kPort)) continue;
        IORegistryEntry *child = port->copyChildEntry(gIOServicePlane);
        IOService *device = OSDynamicCast(IOService, child);
        if (device && device->metaCast(kDevice) && device->getPowerState() < 2) {
            const uint32_t id = static_cast<uint32_t>(device->getRegistryEntryID());
            bool seen = false;
            for (uint32_t i = 0; i < 8 && i < gPoweredCount; ++i) seen |= gPowered[i] == id;
            if (!seen) {
                gPowered[gPoweredCount++ % 8] = id;
                (void)device->powerStateDidChangeTo(kIOPMPowerOn, 3, port);
                WUJI_LOG("wuji xhci: a device gets its power state: %#x\n", (unsigned)device->setPowerState(2, device));
            }
        }
        OSSafeReleaseNULL(child);
    }
    OSSafeReleaseNULL(it);
}

void wuji_xhci_state(WujiXhciState &s) {
    s = {get(gInterrupts), get(gPolls), 0, 0, 0, 0, 0, 0};
    if (!gHost) return;
    s.power = static_cast<uint32_t>(gHost->getPowerState());
    gHost->census(s.made, s.ports);
    s.devices = instances(kDevice); s.hid = instances(kHid); s.disks = instances(kDisk);
}
