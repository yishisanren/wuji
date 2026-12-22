// SPDX-License-Identifier: BSD-2-Clause-Patent
// macOS: the second display, before there is hardware for it. A second subclass of the original IOMobileFramebufferLegacy beside
// NativeLegacyDisplay (GopFramebuffer), which stays as it is: the two share the original family and no line of code or state of ours. This one's
// frames go into ordinary memory (compose()), which is the part a real output replaces, and are reported done at 60 Hz.
//
// Boot-arg wuji-dp=2 makes it, unplugged; without it nothing here runs, not even the class's registration.
// kern.wuji_extdisp (root): 1 plugs a 1920 x 1080 display in, 2 a 2560 x 1440 one, 0 takes it out; read: state and counters. A change is made
// on the display's own workloop; the writer waits for it, 2 s at most. When WindowServer exits with it plugged in (wuji_extdisp_windowserver_exit,
// patches/xnu-12377/macos-0092) it is taken out and stays out for the rest of the boot, so that a display WindowServer cannot take does
// not send it into a loop.
//
// gLock: gExt and gCtl. Taken inside the workloop's gate, so nobody waits for the gate with it held.
//
// What macOS wants of an external display on this path (colorimetry 0, no ICC, external, the sRGB default, a piece smaller than the screen)
// is OPPO-Pad-Mini-macOS-Release's finding (board/opd2515, BSD-2-Clause-Patent).
#include "OriginalLegacyFramebufferABI.h"
#include "NativeLegacyRequest.h"
#include "NativeHalfCodes.h"
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pwr_mgt/IOPMpowerState.h>
#include <kern/clock.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <pexpert/pexpert.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <vm/vm_kern_xnu.h>
#include "WujiLog.h"
#include "WujiExtDisplayCore.h"

SYSCTL_DECL(_kern);
extern kmod_info_t g_kernel_kmod_info;
extern "C" {
void wuji_extdisp_static_init(void) __asm__("__GLOBAL__sub_I_WujiExtDisplay.cpp");
void wuji_extdisp_start(void);                   // LegacyDisplayProbe.cpp, once, after the built-in display
void wuji_extdisp_windowserver_exit(void);       // the kernel, for every exit of a process of that name
uint64_t mach_continuous_time(void);
void flush_dcache64(addr64_t addr, unsigned count, int phys);
// The original family and IOSurface, bound by the build (legacy-display-26C5035r.json).
IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *);
uint64_t native_legacy_surface_width(OSObject *), native_legacy_surface_height(OSObject *);
uint64_t native_legacy_surface_stride(OSObject *), native_legacy_surface_allocation(OSObject *);
uint32_t native_legacy_surface_format(OSObject *), native_legacy_surface_planes(OSObject *);
void native_legacy_vsync_notify(void *display, uint64_t timestamp, uint64_t continuousTime, uint64_t interval);
bool native_legacy_set_refresh_properties(void *display);
void native_legacy_swap_info_dispatch(void *display, void *blob);
IOReturn native_legacy_relbufinfo_notify_dispatch(void *display, uint32_t swapID, uint64_t time1, uint64_t time2);
void native_legacy_hotplug_notify(void *display, uint64_t state);
OSObject *native_legacy_ioav_timing(const void *data, uint32_t standardType, uint32_t timingStandard);
void native_legacy_ioav_timing_colors(OSObject *timing, OSArray *colors);
OSObject *native_legacy_ioav_color(uint32_t standardType, uint32_t depth, uint32_t encoding, uint32_t range, uint32_t eotf,
    uint32_t colorimetry, bool, const OSDictionary *, const OSDictionary *, const OSDictionary *, const OSSet *);
// What the GPU was given and has finished: two counters, read only. The compositor submits a frame when its commands are scheduled.
bool native_adreno_fences(uint32_t *submitted, uint32_t *retired) __attribute__((weak_import));
}
IOReturn extSendAsyncResult(io_user_reference_t *reference, IOReturn result, io_user_reference_t *args, UInt32 count, IOOptionBits options)
    __asm("__ZN12IOUserClient28sendAsyncResult64WithOptionsEPyiS0_jj");

class WujiExtDisplay;
namespace {
enum : uint32_t {
    kWaitMs = 2000,             // the writer of kern.wuji_extdisp
    kGpuPollUs = 1000, kGpuWaitUs = 250000,
    kColorID = 100, kTimingID = 2000,            // the built-in display's timing is 1000
    kRefusalsLogged = 4,        // a plug
};
const char kUuid[] = "57554A49-4558-5444-8053-500000000001";   // IOMFBUUID; without one QuartzCore makes one up at every plug

IOLock *gLock;
WujiExtDisplay *gExt;
ext_ctl gCtl;
struct { uint32_t received, copied, same, dropped, refused, buffers; uint64_t digest; } gStat;   // written on the workloop only

template <typename T> void put(T &field, T value) { __atomic_store_n(&field, value, __ATOMIC_RELAXED); }
template <typename T> T get(const T &field) { return __atomic_load_n(&field, __ATOMIC_RELAXED); }
void count(uint32_t &field) { put(field, field + 1); }

bool putNumber(OSDictionary *d, const char *key, uint64_t value) {
    OSNumber *n = OSNumber::withNumber(value, 32);
    const bool ok = n && d->setObject(key, n);
    OSSafeReleaseNULL(n);
    return ok;
}
bool putString(OSDictionary *d, const char *key, const char *value) {
    OSString *s = OSString::withCString(value);
    const bool ok = s && d->setObject(key, s);
    OSSafeReleaseNULL(s);
    return ok;
}
bool putPoint(OSDictionary *d, const char *key, uint32_t x, uint32_t y) {
    OSDictionary *p = OSDictionary::withCapacity(2);
    const bool ok = p && putNumber(p, "X", x) && putNumber(p, "Y", y) && d->setObject(key, p);
    OSSafeReleaseNULL(p);
    return ok;
}
// Marked as the external display, and read back: what does not carry the mark is not started.
bool isExternal(IORegistryEntry *e) { return e->getProperty("external") == kOSBooleanTrue && e->getProperty("IOMFBSupportsICC") == kOSBooleanFalse; }
bool markExternal(IORegistryEntry *e) {
    return e->setProperty("external", kOSBooleanTrue) && e->setProperty("IOMFBSupportsICC", kOSBooleanFalse) && isExternal(e);
}
}  // namespace

// No member has an initializer: IOKit objects are allocated zeroed (NativeLegacyDisplay's validatedAt says why).
class WujiExtDisplay : public IOMobileFramebufferLegacy {
    OSDeclareDefaultStructors(WujiExtDisplay)
    typedef const OriginalLegacySwapRequest *Request;
    IOTimerEventSource *timer;
    IOInterruptEventSource *doorbell;            // rung under gLock: gCtl has something to do
    IOService *monitor;                          // an IODisplay with the EDID, where CoreDisplay looks for one; made at the first plug
    bool powered, ending;
    // The workloop's, from here on.
    uint32_t mode;                               // EXT_*; 0: unplugged, no timer runs and no memory is held
    uint64_t period, next;                       // of the refresh; next: the coming one, while the timer is set
    bool armed;
    vm_offset_t buffers[2];                      // the picture on show, and the one being made
    vm_size_t bufferBytes;
    unsigned front;
    bool shown;                                  // buffers[front] holds a picture
    uint8_t *half;
    Request accepted[8];
    Request done;                                // in the picture on show; its owner hears of it at the next refresh
    Request waiting;                             // for the GPU, until its counter reaches target or since is kGpuWaitUs ago
    uint32_t target, refusals, colorRemap;
    uint64_t since, retiredAt, retiredAtContinuous;
    struct SwapInfo { uint32_t swapID, pad; uint64_t words[5]; } swapInfo[6];
    unsigned swapInfoRead, swapInfoWrite;

    bool isAccepted(Request r) const {
        for (Request a : accepted) if (r && a == r) return true;
        return false;
    }
    void forget(Request r) { for (Request &a : accepted) if (a == r) a = nullptr; }
    static uint64_t ticks(uint64_t ns) { uint64_t t = 0; nanoseconds_to_absolutetime(ns, &t); return t; }
    bool vsyncWanted() const {
        const void *client;
        memcpy(&client, reinterpret_cast<const uint8_t *>(this) + kLegacyVsyncClients, sizeof client);
        return client;
    }
    void arm() {
        if (!mode || !timer) return;
        if (!done && !waiting && !vsyncWanted()) { armed = false; return; }
        const uint64_t now = mach_absolute_time();
        if (!armed && next <= now) next = now + period;
        const uint64_t poll = now + ticks(kGpuPollUs * 1000ull);
        armed = true;
        timer->wakeAtTime(waiting && poll < next ? poll : next);
    }
    void refresh() {
        armed = false;
        if (!mode) return;
        const uint64_t now = mach_absolute_time();
        if (now >= next) {
            next += period;
            if (next <= now) next = now + period;
            if (Request r = done) { done = nullptr; retire(r); }
            if (vsyncWanted()) native_legacy_vsync_notify(this, now, mach_continuous_time(), period);
        }
        armed = true;                            // next is good
        present();
        arm();
    }
    // The head of the family's queue is finished: the family releases it and tells whoever waits. This may come back to kickSwapQueue.
    bool retire(Request r) {
        forget(r);
        if (!activateOnlyPendingSwap(r)) return false;
        retiredAt = mach_absolute_time();
        retiredAtContinuous = mach_continuous_time();
        IOMobileFramebufferLegacy::completeCurrentSwap();
        return true;
    }
    // Unplugged: what was accepted ends at once, unseen.
    void drain() {
        if (ending) return;
        ending = true;
        done = waiting = nullptr;
        for (Request r; (r = pendingSwapRequest()) && isAccepted(r); ) {
            count(gStat.dropped);
            if (!retire(r)) break;
        }
        ending = false;
    }
    void present() {
        if (done) return;
        Request r = pendingSwapRequest();
        if (!isAccepted(r)) { waiting = nullptr; return; }
        uint32_t submitted = 0, retired = 0;
        if (&native_adreno_fences && native_adreno_fences(&submitted, &retired)) {
            const uint64_t now = mach_absolute_time();
            if (waiting != r) { waiting = r; target = submitted; since = now; }
            if (static_cast<int32_t>(retired - target) < 0 && now - since < ticks(kGpuWaitUs * 1000ull)) return;
        }
        waiting = nullptr;
        done = r;                                // shown or not: it must not hold up those after it
        if (!compose(r)) count(gStat.dropped);
    }
    // The frame's way to where it is shown. A real output takes this function's place (and memoryUp's).
    // shortcut: the surface is mapped for every frame and read by the CPU, good for 1440p at 60 Hz; a larger or faster display needs the
    // GPU or the display controller to fetch it.
    bool compose(Request r) {
        const uint8_t *q = reinterpret_cast<const uint8_t *>(r);
        const struct ext_mode *m = ext_mode(mode);
        ext_frame f = {};
        f.width = m->w;
        f.height = m->h;
        OSObject *surface;
        memcpy(&surface, q + kRequestSurfaces, sizeof surface);
        IOMemoryMap *map = nullptr;
        if (surface) {
            uint32_t from[4], to[4];
            memcpy(from, q + kRequestRect0, sizeof from);
            memcpy(to, q + kRequestRect1, sizeof to);
            f.sx = from[0]; f.sy = from[1]; f.w = from[2]; f.h = from[3]; f.dx = to[0]; f.dy = to[1];
            f.stride = native_legacy_surface_stride(surface);
            if (isHalf(surface) && !(f.half = halfTable())) return false;
            IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
            map = memory ? memory->map(kIOMapAnywhere | kIOMapReadOnly | kIOMapCopybackCache) : nullptr;
            if (!map || !map->getVirtualAddress() || map->getLength() < native_legacy_surface_allocation(surface)) {
                OSSafeReleaseNULL(map);
                return false;
            }
            f.src = reinterpret_cast<const uint8_t *>(map->getVirtualAddress());
            // Lines of the frame before, in a surface the GPU wrote (NativeLegacyDisplay's copy does the same).
            flush_dcache64(static_cast<addr64_t>(map->getVirtualAddress()), static_cast<unsigned>(map->getLength()), false);
        }
        uint64_t digest;
        if (ext_compose(&f, reinterpret_cast<uint32_t *>(buffers[!front]), shown ? reinterpret_cast<uint32_t *>(buffers[front]) : nullptr, &digest)) {
            front = !front;
            shown = true;
            put(gStat.digest, digest);
            count(gStat.copied);
        } else {
            count(gStat.same);
        }
        OSSafeReleaseNULL(map);
        return true;
    }
    static bool isHalf(OSObject *surface) { return native_legacy_surface_format(surface) == 0x52476841 && !native_legacy_surface_planes(surface); }
    static bool isBgra(OSObject *surface) {
        const uint32_t format = native_legacy_surface_format(surface), planes = native_legacy_surface_planes(surface);
        return (format == 0x42475241 && !planes) || (format == 0x26424741 && planes <= 1);
    }
    const uint8_t *halfTable() {
        if (half || !(half = static_cast<uint8_t *>(IOMallocData(32768)))) return half;
        for (unsigned bits = 0, code = 0; bits < 32768; ++bits) {
            while (code < 255 && bits >= native_half::kLinear[code]) ++code;
            half[bits] = bits > 0x7c00 ? 0 : static_cast<uint8_t>(code);
        }
        return half;
    }
    bool memoryUp(const struct ext_mode *m) {
        bufferBytes = round_page(static_cast<vm_size_t>(m->w) * m->h * 4);
        for (vm_offset_t &b : buffers) {
            if (kmem_alloc(kernel_map, &b, bufferBytes, static_cast<kma_flags_t>(KMA_DATA_SHARED | KMA_ZERO), VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
                b = 0;
                return false;
            }
            put(gStat.buffers, gStat.buffers + 1);
        }
        return true;
    }
    void memoryDown() {
        for (vm_offset_t &b : buffers) {
            if (!b) continue;
            kmem_free(kernel_map, b, bufferBytes);
            b = 0;
            put(gStat.buffers, gStat.buffers - 1);
        }
        if (half) IOFreeData(half, 32768);
        half = nullptr;
        shown = false;
        front = 0;
    }

    int plug(uint32_t to) {
        const struct ext_mode *m = ext_mode(to);
        if (!memoryUp(m)) { memoryDown(); return ENOMEM; }
        installBootDimensions(m->w, m->h);
        if (!publishMode(to)) { memoryDown(); return EIO; }
        period = ticks(ext_period_ns(m));
        next = 0;
        armed = false;
        refusals = 0;
        put(gStat.received, 0u); put(gStat.copied, 0u); put(gStat.same, 0u); put(gStat.dropped, 0u); put(gStat.refused, 0u);
        put(gStat.digest, uint64_t(0));
        mode = to;
        native_legacy_set_refresh_properties(this);
        native_legacy_hotplug_notify(this, 1);
        arm();
        WUJI_LOG("wuji dp: %u x %u plugged in\n", m->w, m->h);
        return 0;
    }
    void unplug() {
        if (!mode) return;
        mode = EXT_OFF;
        timer->cancelTimeout();
        armed = false;
        drain();
        native_legacy_hotplug_notify(this, 0);
        memoryDown();
        WUJI_LOG("wuji dp: unplugged after %u frames: %u copied, %u the same, %u dropped, %u refused\n", gStat.received, gStat.copied, gStat.same,
                 gStat.dropped, gStat.refused);
    }
    void serve() {
        uint32_t to;
        IOLockLock(gLock);
        while (gExt == this && ext_next(&gCtl, &to)) {
            IOLockUnlock(gLock);
            int error = 0;
            if (to) error = plug(to); else unplug();
            IOLockLock(gLock);
            ext_did(&gCtl, to, error);
        }
        IOLockWakeup(gLock, &gCtl, false);
        IOLockUnlock(gLock);
    }
    static void timerFired(OSObject *me, IOTimerEventSource *) { static_cast<WujiExtDisplay *>(me)->refresh(); }
    static void doorbellRung(OSObject *me, IOInterruptEventSource *, int) { static_cast<WujiExtDisplay *>(me)->serve(); }

    // The display as macOS reads it: the properties of NativeLegacyDisplay::publishDisplayAttributes, for an external display.
    bool publishMode(uint32_t to) {
        const struct ext_mode *m = ext_mode(to);
        uint8_t raw[128];
        ext_edid(m, raw);
        uint32_t timingData[20] = {};
        timingData[1] = ext_htotal(m); timingData[2] = m->w; timingData[3] = m->hsync; timingData[4] = m->hback; timingData[5] = m->hfront;
        timingData[7] = 1;
        timingData[9] = ext_vtotal(m); timingData[10] = m->h; timingData[11] = m->vsync; timingData[12] = m->vback; timingData[13] = m->vfront;
        timingData[14] = ext_hz_16_16(m);
        timingData[17] = m->clock;
        OSObject *timing = native_legacy_ioav_timing(timingData, 2, 4), *color = native_legacy_ioav_color(2, 8, 0, 0, 0, 0, false, nullptr, nullptr, nullptr, nullptr);
        OSDictionary *attributes = OSDictionary::withCapacity(16), *product = OSDictionary::withCapacity(4), *chromaticity = OSDictionary::withCapacity(3);
        OSDictionary *white = OSDictionary::withCapacity(3), *transport = OSDictionary::withCapacity(2), *source = OSDictionary::withCapacity(5);
        OSDictionary *scaling = OSDictionary::withCapacity(2), *layers = OSDictionary::withCapacity(1);
        OSArray *colors = OSArray::withCapacity(1), *timings = OSArray::withCapacity(1);
        OSData *edid = OSData::withBytes(raw, sizeof raw);
        bool ok = false;
        if (timing && color && attributes && product && chromaticity && white && transport && source && scaling && layers && colors && timings && edid) {
            auto ident = [](OSObject *element, uint64_t id, uint32_t score) {   // IOAVElement: its ID at 16, its score at 24
                memcpy(reinterpret_cast<uint8_t *>(element) + 16, &id, sizeof id);
                memcpy(reinterpret_cast<uint8_t *>(element) + 24, &score, sizeof score);
            };
            ident(color, kColorID, kColorID);
            ident(timing, kTimingID + to, 3000);
            ok = colors->setObject(color) && timings->setObject(timing);
            if (ok) native_legacy_ioav_timing_colors(timing, colors);
            ok = ok && putString(product, "ManufacturerID", "WUJ") && putNumber(product, "ProductID", m->product) && putNumber(product, "SerialNumber", 0) &&
                 putString(product, "ProductName", m->name) &&
                 putPoint(chromaticity, "Red", 41943, 21627) && putPoint(chromaticity, "Green", 19661, 39322) && putPoint(chromaticity, "Blue", 9830, 3932) &&
                 putNumber(white, "X", 20493) && putNumber(white, "Y", 21561) && putNumber(white, "Gamma", 144179) &&
                 attributes->setObject("SupportsPQEOTF", kOSBooleanFalse) && attributes->setObject("ProductAttributes", product) &&
                 attributes->setObject("Chromaticity", chromaticity) && attributes->setObject("DefaultColorSpaceIsSRGB", kOSBooleanTrue) &&
                 attributes->setObject("DefaultWhitePoint", white) && attributes->setObject("SupportsStandby", kOSBooleanTrue) &&
                 putNumber(attributes, "ContinuousFrequencySupport", 3) && putNumber(attributes, "NativeFormatHorizontalPixels", m->w) &&
                 putNumber(attributes, "NativeFormatVerticalPixels", m->h) && putNumber(attributes, "PreciseAspectRatio", (static_cast<uint64_t>(m->w) << 16) / m->h) &&
                 putNumber(attributes, "MaxHorizontalImageSize", m->cmw) && putNumber(attributes, "MaxVerticalImageSize", m->cmh) &&
                 putString(transport, "Upstream", "DP") && putString(transport, "Downstream", "DP") &&
                 putNumber(source, "MaxSrcBufferWidth", 16384) && putNumber(source, "MaxSrcBufferHeight", 16384) && putNumber(source, "MaxSrcRectWidth", 8192) &&
                 putNumber(source, "MaxSrcRectTotal", 0) && putNumber(source, "IOMFBMaxCompressedSizeInBytes", 0) &&
                 putNumber(scaling, "RGBLayer_MinScaleFraction", 1) && putNumber(scaling, "RGBLayer_MaxScale", 1) && putNumber(layers, "MaxNumLayers", 1) &&
                 setProperty("DisplayAttributes", attributes) && setProperty("Transport", transport) && setProperty("ColorElements", colors) &&
                 setProperty("TimingElements", timings) && setProperty("IOMFBMaxSrcPixels", source) && setProperty("IOMFBScalingLimits", scaling) &&
                 setProperty("IOMFBNumLayers", layers) && setProperty("IOMFBUUID", kUuid);
            if (ok && monitor) {
                monitor->setProperty("IODisplayEDID", edid);
                monitor->setProperty("DisplayVendorID", EXT_VENDOR, 32);
                monitor->setProperty("DisplayProductID", m->product, 32);
            }
        }
        OSSafeReleaseNULL(timing); OSSafeReleaseNULL(color); OSSafeReleaseNULL(attributes); OSSafeReleaseNULL(product); OSSafeReleaseNULL(chromaticity);
        OSSafeReleaseNULL(white); OSSafeReleaseNULL(transport); OSSafeReleaseNULL(source); OSSafeReleaseNULL(scaling); OSSafeReleaseNULL(layers);
        OSSafeReleaseNULL(colors); OSSafeReleaseNULL(timings); OSSafeReleaseNULL(edid);
        return ok;
    }

public:
    void ring() { doorbell->interruptOccurred(nullptr, nullptr, 0); }   // under gLock
    // The writer's thread, before it rings: IOGraphicsFamily may have to be loaded first, which is nothing for the workloop.
    void makeMonitor() {
        if (monitor) return;
        const OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGraphicsFamily");
        OSObject *object = loaded == kOSReturnSuccess || loaded == kOSKextReturnStartStopError ? OSMetaClass::allocClassWithName("IODisplay") : nullptr;
        IOService *display = OSDynamicCast(IOService, object);
        if (display && display->init()) {
            display->setName("WujiExtMonitor");
            if (display->attach(this)) { monitor = display; return; }
        }
        WUJI_LOG("wuji dp: no IODisplay (%x), the display goes without\n", loaded);
        OSSafeReleaseNULL(object);
    }

    IOService *probe(IOService *provider, SInt32 *score) override {
        return provider && isExternal(provider) && isExternal(this) ? IOMobileFramebufferLegacy::probe(provider, score) : nullptr;
    }
    bool startHardware() override {
        const struct ext_mode *m = ext_mode(EXT_1080P);
        installBootDimensions(m->w, m->h);
        if (!installDefaultSurface(m->w, m->h) || !publishMode(EXT_1080P)) return false;
        setProperty("SupportRelbufInfoCb", 1ULL, 32);
        native_legacy_hotplug_notify(this, 0);
        return true;
    }
    bool start(IOService *provider) override {
        if (!IOMobileFramebufferLegacy::start(provider)) return false;
        // The original user clients wait for the powered word, as NativeLegacyDisplay::announcePoweredByFirmware explains.
        OriginalLegacyStateRequest on = { 1, 0, 0, 1, 1, {} };
        applyStateRequest(&on, false);
        colorRemap = 6;
        static IOPMPowerState states[2] = {};
        states[0].version = states[1].version = 1;
        states[1].capabilityFlags = kIOPMDeviceUsable;
        PMinit();
        powered = initialized;
        if (powered) {
            provider->joinPMtree(this);
            powered = registerPowerDriver(this, states, 2) == kIOReturnSuccess && changePowerStateToPriv(1) == kIOReturnSuccess;
            if (!powered) PMstop();
        }
        IOWorkLoop *loop = getWorkLoop();
        timer = IOTimerEventSource::timerEventSource(this, &WujiExtDisplay::timerFired);
        if (timer && (!loop || loop->addEventSource(timer) != kIOReturnSuccess)) OSSafeReleaseNULL(timer);
        doorbell = IOInterruptEventSource::interruptEventSource(this, &WujiExtDisplay::doorbellRung);
        if (doorbell && (!loop || loop->addEventSource(doorbell) != kIOReturnSuccess)) OSSafeReleaseNULL(doorbell);
        if (powered && timer && doorbell) { doorbell->enable(); return true; }
        WUJI_LOG("wuji dp: power %u, timer %u, doorbell %u\n", powered, timer != nullptr, doorbell != nullptr);
        stop(provider);
        return false;
    }
    void stop(IOService *provider) override {
        if (gLock) {
            IOLockLock(gLock);
            if (gExt == this) {
                gExt = nullptr;                  // nobody rings any more
                ext_gone(&gCtl);
                IOLockWakeup(gLock, &gCtl, false);
            }
            IOLockUnlock(gLock);
        }
        if (IOWorkLoop *loop = getWorkLoop()) {
            loop->runAction([](OSObject *me, void *, void *, void *, void *) -> IOReturn { static_cast<WujiExtDisplay *>(me)->unplug(); return kIOReturnSuccess; }, this);
            if (timer) loop->removeEventSource(timer);
            if (doorbell) loop->removeEventSource(doorbell);
        }
        OSSafeReleaseNULL(timer);
        OSSafeReleaseNULL(doorbell);
        if (monitor) monitor->detach(this);
        OSSafeReleaseNULL(monitor);
        if (powered) PMstop();
        powered = false;
        IOMobileFramebufferLegacy::stop(provider);
    }
    // As it is in the original; the build has no other name for this slot and newUserClient's, which NativeLegacyDisplay overrides.
    void free() override { IOMobileFramebufferLegacy::free(); }
    IOReturn setPowerState(unsigned long ordinal, IOService *device) override {
        return ordinal > 1 ? kIOReturnUnsupported : IOMobileFramebufferLegacy::setPowerState(ordinal, device);
    }
    void registerService(IOOptionBits options = 0) override {
        native_legacy_set_refresh_properties(this);
        IOService::registerService(options);
    }
    IOReturn newUserClient(task_t task, void *security, UInt32 type, IOUserClient **client) override {
        return IOMobileFramebufferLegacy::newUserClient(task, security, type, client);
    }
    bool isMainDisplay() override { return false; }
    // One fixed rate: the interval in 32.32 seconds and in mach time, shortest and longest.
    bool getRefreshAttributes(uint64_t *words, bool fixed) override {
        if (!IOMobileFramebufferLegacy::getRefreshAttributes(words, fixed) || !words) return false;
        const uint64_t ns = ext_period_ns(ext_mode(mode));
        words[0] = words[2] = (ns << 32) / 1000000000ull;
        words[1] = words[3] = ticks(ns);
        return true;
    }
    IOReturn getDotPitch(uint32_t *pitch) override {
        if (!pitch) return kIOReturnBadArgument;
        const struct ext_mode *m = ext_mode(mode);
        *pitch = m->w * 254u / (m->cmw * 100u);
        return kIOReturnSuccess;
    }

    void kickSwapQueue() override {
        if (!mode) { drain(); return; }
        present();
        arm();
    }
    bool validateSwap(Request r) override {
        const uint8_t *q = reinterpret_cast<const uint8_t *>(r);
        auto word = [q](unsigned at) { uint32_t v; memcpy(&v, q + at, sizeof v); return v; };
        uint32_t from[4] = {}, to[4] = {}, width = 0, height = 0;
        OSObject *surfaces[4] = {}, *surface = nullptr;
        bool ok = false;
        if (r) {
            memcpy(surfaces, q + kRequestSurfaces, sizeof surfaces);
            surface = surfaces[0];
            memcpy(from, q + kRequestRect0, sizeof from);
            memcpy(to, q + kRequestRect1, sizeof to);
            getDisplayDimensions(&width, &height);
            ok = !surfaces[1] && !surfaces[2] && !surfaces[3] && width && height && word(kRequestDims) == width && word(kRequestDims + 4) == height &&
                 !word(kRequestOptions) && !word(kRequestOptions + 4) && !word(kRequestOptions + 8);
        }
        const uint32_t masks[3] = { r ? word(kRequestMasks) : 0, r ? word(kRequestMasks + 4) : 0, r ? word(kRequestMasks + 8) : 0 };
        if (ok && !surface) {
            ok = native_legacy_blank_state(masks[0], masks[1], masks[2]);
        } else if (ok) {
            // One picture, unscaled, wherever it lies on the screen: a mirrored picture of another shape leaves the sides free.
            ok = native_legacy_single_layer_state(masks[0], masks[1], masks[2]) && surface->metaCast("IOSurface") && (isBgra(surface) || isHalf(surface)) &&
                 from[2] && from[3] && from[2] == to[2] && from[3] == to[3] && static_cast<uint64_t>(to[0]) + to[2] <= width && static_cast<uint64_t>(to[1]) + to[3] <= height;
            const uint64_t right = static_cast<uint64_t>(from[0]) + from[2], bottom = static_cast<uint64_t>(from[1]) + from[3];
            IOMemoryDescriptor *memory = ok ? native_legacy_surface_descriptor(surface) : nullptr;
            const uint64_t stride = ok ? native_legacy_surface_stride(surface) : 0;
            ok = ok && memory && memory->metaCast("IOMemoryDescriptor") && right <= native_legacy_surface_width(surface) && bottom <= native_legacy_surface_height(surface) &&
                 stride >= right * (isHalf(surface) ? 8 : 4) &&
                 native_legacy_surface_bounds(static_cast<uint32_t>(right), static_cast<uint32_t>(bottom), stride, native_legacy_surface_allocation(surface), memory->getLength()) &&
                 memory->getLength() <= UINT32_MAX;
        }
        forget(r);
        if (ok) {
            ok = false;
            for (Request &a : accepted) if (!a) { a = r; ok = true; break; }
        }
        if (ok) { count(gStat.received); return true; }
        count(gStat.refused);
        if (refusals++ < kRefusalsLogged)
            WUJI_LOG("wuji dp: swap refused: %u,%u %u x %u to %u,%u %u x %u of %u x %u, masks %x %x %x, format %x\n", from[0], from[1], from[2], from[3], to[0], to[1],
                     to[2], to[3], width, height, masks[0], masks[1], masks[2], surface && surface->metaCast("IOSurface") ? native_legacy_surface_format(surface) : 0);
        return false;
    }
    // The family gave up on a swap after 5 s and empties its queue next. The answer: no timing generator to reprogram.
    bool cancelSwapsAfterTimeout() override {
        done = waiting = nullptr;
        for (Request &a : accepted) a = nullptr;
        return false;
    }

    // From here on the family's hooks as NativeLegacyDisplay has them; its comments say what each is for.
    IOReturn collectCompletionReports(uint32_t swapID, void *, uint32_t *, uint32_t) override {
        static_assert(sizeof(SwapInfo) == 48, "IOMobileFramebufferLegacy::SwapInfoBlob");
        const uint8_t *self = reinterpret_cast<const uint8_t *>(this), *swap;
        memcpy(&swap, self + kLegacyCurrentSwap, sizeof swap);
        uint32_t dropped = 0, second;
        if (swap) memcpy(&dropped, swap + kRequestDropReasons, sizeof dropped);
        if (!swap || dropped) return kIOReturnUnsupported;
        if (swapID) (void)native_legacy_relbufinfo_notify_dispatch(this, swapID, retiredAt, retiredAt);
        SwapInfo &info = swapInfo[swapInfoWrite];
        info = {};
        info.swapID = swapID;
        info.words[0] = retiredAtContinuous;
        memcpy(&info.words[2], swap + kRequestSwapInfoA, 8);
        memcpy(&second, swap + kRequestSwapInfoB, 4);
        info.words[3] = second;
        uint16_t held;
        memcpy(&held, self + kLegacySwapInfoHeld, sizeof held);
        if (held) {
            swapInfoWrite = (swapInfoWrite + 1) % 6;
            if (swapInfoWrite == swapInfoRead) swapInfoRead = (swapInfoRead + 1) % 6;
            return kIOReturnSuccess;
        }
        for (; swapInfoRead != swapInfoWrite; swapInfoRead = (swapInfoRead + 1) % 6) native_legacy_swap_info_dispatch(this, &swapInfo[swapInfoRead]);
        native_legacy_swap_info_dispatch(this, &info);
        return kIOReturnSuccess;
    }
    IOReturn doSwapInfoNotify(void *request, const void *blob) override {
        uint8_t *r = static_cast<uint8_t *>(request);
        const SwapInfo *info = static_cast<const SwapInfo *>(blob);
        uint32_t mask;
        uint64_t last;
        memcpy(&mask, r + kNotifyMask, sizeof mask);
        memcpy(&last, r + kNotifyLastTime, sizeof last);
        io_user_reference_t args[12] = { mask, info->swapID };
        unsigned n = 2;
        for (unsigned w = 0; w < 5; ++w) {
            if (!(mask >> w & 1)) continue;
            const uint64_t value = w != 1 ? info->words[w] : last && info->words[0] >= last ? info->words[0] - last : 0;
            if (n + (mask >> 31 ? 2 : 1) > 12) break;
            if (mask >> 31) { args[n++] = static_cast<uint32_t>(value); args[n++] = value >> 32; }
            else args[n++] = value;
        }
        if (info->words[0]) memcpy(r + kNotifyLastTime, &info->words[0], 8);
        return extSendAsyncResult(reinterpret_cast<io_user_reference_t *>(r + kNotifyAsyncReference), kIOReturnSuccess, args, n, kIOUserNotifyOptionCanDrop);
    }
    IOReturn setNotifyTagMaskGated(uint32_t type, void *request, uint32_t mask) override {
        if (type != 3) return kIOReturnBadArgument;
        memcpy(static_cast<uint8_t *>(request) + kNotifyMask, &mask, sizeof mask);
        return kIOReturnSuccess;
    }
    bool finfoSupportIOSharedQueue() override { return false; }
    IOReturn supportedFrameInfo(uint32_t index, uint32_t *n, char *key, uint32_t *mask) override {
        static const char kKeys[3][24] = { "Presentation_time", "Presentation_delta", "Requested_presentation" };
        if (!n || !key || !mask) return kIOReturnBadArgument;
        *n = 3;
        *mask = 0;
        bzero(key, 64);
        if (index >= 3) return kIOReturnBadArgument;
        memcpy(key, kKeys[index], sizeof kKeys[index]);
        return kIOReturnSuccess;
    }
    IOReturn setFrameInfoNotificationState(void *request, bool enable) override {
        if (enable || !request) return kIOReturnSuccess;
        bzero(static_cast<uint8_t *>(request) + kNotifyMask, 4);
        bzero(static_cast<uint8_t *>(request) + kNotifyLastTime, 8);
        return kIOReturnSuccess;
    }
    IOReturn factoryPortal(void *, task_t) override { return kIOReturnUnsupported; }
    IOReturn executeFactoryConfigurations() override { return kIOReturnUnsupported; }
    IOReturn notifyCrcReady(uint32_t) override { return kIOReturnSuccess; }
    IOReturn setDigitalOutMode(uint32_t colorID, uint32_t timingID) override {
        if (colorID != kColorID || timingID != kTimingID + (mode ? mode : EXT_1080P)) return kIOReturnBadArgument;
        const struct ext_mode *m = ext_mode(mode);
        setProperty("DisplayWidth", m->w, 32);
        setProperty("DisplayHeight", m->h, 32);
        setProperty("DPTimingModeId", timingID, 32);
        return kIOReturnSuccess;
    }
    IOReturn setDisplayDevice(uint32_t) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(void *) override { return kIOReturnSuccess; }
    IOReturn setColorRemapMode(uint32_t remap) override { colorRemap = remap; return kIOReturnSuccess; }
    IOReturn getColorRemapMode(uint32_t *remap) override {
        if (!remap) return kIOReturnBadArgument;
        *remap = colorRemap;
        return kIOReturnSuccess;
    }
    IOReturn swapSetColorMatrix(void *, uint32_t, uint32_t) override { return kIOReturnSuccess; }
};
OSDefineMetaClassAndStructors(WujiExtDisplay, IOMobileFramebufferLegacy)

namespace {
int extAsk(uint32_t to) {
    IOLockLock(gLock);
    WujiExtDisplay *d = gExt;
    int error = d ? ext_ask(&gCtl, to) : ENXIO;
    if (error) { IOLockUnlock(gLock); return error; }
    const uint32_t ticket = gCtl.asked;
    d->retain();
    IOLockUnlock(gLock);
    if (to) d->makeMonitor();                    // one writer at a time comes here
    uint64_t deadline;
    clock_interval_to_deadline(kWaitMs, NSEC_PER_MSEC, &deadline);
    IOLockLock(gLock);
    if (gExt == d) d->ring();
    while (static_cast<int32_t>(gCtl.done - ticket) < 0) {
        if (IOLockSleepDeadline(gLock, &gCtl, deadline, THREAD_UNINT) != THREAD_TIMED_OUT) continue;
        if (static_cast<int32_t>(gCtl.done - ticket) >= 0) break;
        ext_give_up(&gCtl);
        error = ETIMEDOUT;
        break;
    }
    if (!error) error = gCtl.status;
    IOLockUnlock(gLock);
    d->release();
    if (error) WUJI_LOG("wuji dp: %u: error %d\n", to, error);
    return error;
}

int extSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    static const char kFormat[] = "state=%s received=%u copied=%u same=%u dropped=%u refused=%u digest=%016llx buffers=%u lock=%s";
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;   // the kernel itself keeps others from writing only
    char text[224];
    if (req->newptr) {
        if (req->newlen != 1 && req->newlen != 2) return EINVAL;   // a digit, with or without its NUL
        const int error = SYSCTL_IN(req, text, 1);
        return error ? error : text[0] < '0' ? EINVAL : extAsk(static_cast<uint32_t>(text[0] - '0'));
    }
    IOLockLock(gLock);
    const uint32_t now = gCtl.now, why = gCtl.why;
    IOLockUnlock(gLock);
    snprintf(text, sizeof text, kFormat, now ? ext_mode(now)->name + 10 : "off", get(gStat.received), get(gStat.copied), get(gStat.same), get(gStat.dropped),
             get(gStat.refused), static_cast<unsigned long long>(get(gStat.digest)), get(gStat.buffers), why ? "WindowServer exited" : "none");
    return SYSCTL_OUT(req, text, strlen(text) + 1);
}
struct sysctl_oid gOid;
}  // namespace

void wuji_extdisp_windowserver_exit(void) {
    if (!gLock) return;                          // no wuji-dp=2; set long before the first process
    IOLockLock(gLock);
    const bool locked = gExt && ext_lock_out(&gCtl, EXT_WINDOWSERVER);
    if (locked) gExt->ring();
    IOLockUnlock(gLock);
    if (locked) WUJI_LOG("wuji dp: WindowServer exited with the display plugged in: out, until the next boot\n");
}

void wuji_extdisp_start(void) {
    uint32_t on = 0;
    if (gLock || !PE_parse_boot_argn("wuji-dp", &on, sizeof on) || on != 2) return;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (handle) wuji_extdisp_static_init();
    if (!handle || OSMetaClass::postModLoad(handle)) { WUJI_LOG("wuji dp: the class did not register\n"); return; }
    WujiExtDisplay *display = OSTypeAlloc(WujiExtDisplay);
    IOService *nub = OSTypeAlloc(IOService), *parent = IOService::getResourceService();
    IORegistryEntry *tree = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
    OSData *type = OSData::withBytes("display-subsystem", sizeof "display-subsystem");
    IOLock *lock = IOLockAlloc();
    SInt32 score = 0;
    // Each step only after the one before; what failed is taken back below, the built-in display knows nothing of it.
    bool nubAttached = false, nubStarted = false, inTree = false, attached = false, started = false;
    const char *step = "memory";
    if (display && nub && parent && tree && type && lock && display->init() && nub->init()) {
        nub->setName("WujiExtFramebuffer");
        step = "identity";
        if (markExternal(nub) && markExternal(display) && nub->setProperty("device_type", type)) {
            step = "nub";
            nubAttached = nub->attach(parent);
            nubStarted = nubAttached && nub->start(parent);
            if (nubStarted) nub->setName("wuji-ext-display", gIODTPlane);
            inTree = nubStarted && nub->attachToParent(tree, gIODTPlane);
            if (inTree) step = "display";
            attached = inTree && display->probe(nub, &score) == display && display->attach(nub);
            started = attached && display->start(nub);
        }
    }
    if (started) {
        gExt = display;                          // for good, as is the nub
        gLock = lock;
        gOid.oid_parent = &sysctl__kern_children;
        gOid.oid_number = OID_AUTO;
        gOid.oid_kind = CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2;
        gOid.oid_name = "wuji_extdisp";
        gOid.oid_handler = extSysctl;
        gOid.oid_fmt = "A";
        gOid.oid_descr = "";
        gOid.oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(&gOid);
        WUJI_LOG("wuji dp: second display is there, unplugged; kern.wuji_extdisp=1 plugs it in\n");
    } else {
        WUJI_LOG("wuji dp: NO second display: %s\n", step);
        if (attached) display->detach(nub);
        if (inTree) nub->detachFromParent(tree, gIODTPlane);
        if (nubStarted) nub->stop(parent);
        if (nubAttached) nub->detach(parent);
        OSSafeReleaseNULL(display);
        OSSafeReleaseNULL(nub);
        if (lock) IOLockFree(lock);
    }
    OSSafeReleaseNULL(tree);
    OSSafeReleaseNULL(type);
}
