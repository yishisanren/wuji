// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, UniXNU contributors. All rights reserved.
//
// VideoToolbox's channel to the video core (macOS, or WUJI_VIDEO=1): the service, a program's connection, IOSurface. The decoders are in
// WujiVtHost.cpp. From kernel/VtParavirt.cpp and the surface part of kernel/VtHost.cpp of the OPPO Pad Mini port v0.5.1
// (UniXNU/QcomIris, BSD-2-Clause-Patent), with these differences: the message is copied before it is read, a program's calls run beside
// its close, the queue is small and never waited for, a picture is only written where it fits, and nothing of the encoder is here.
//
// VideoToolbox has a whole decoder for the guests of Apple's virtual machines and uses it when it finds the service of this name. Its
// framework's side, read from 26C5035r (docs/2026-12-23-video-step3.md has the table), IOServiceOpen type 0:
//   0  {size} -> {capacity, address of the send buffer, address of the queue}; asked again for a larger message
//   1  a session's UUID, 16 bytes; 2 takes it back. Nothing here depends on them
//   3  {bytes, 5 IOSurface IDs or 0} -> {status}: the message in the send buffer
//   4  the queue was emptied
//   notification port 0: something is in the queue, an IODataQueue of messages of at most 16 KiB
//
// kern.vt_paravirt=1 publishes it (WujiVideo.c). A program asks for it once in its life: those already running go on in software. The
// classes have Apple's names, which the sandbox profiles know; they are registered then and not before, so this file's initializer is
// taken out of the kernel's list (the build script), and nothing is published if a class or service has the name already.
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOSharedDataQueue.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/task.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <sys/errno.h>
#include "WujiLog.h"
#include "WujiVideo.h"
#include "WujiVt.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" int proc_selfpid(void);
extern "C" void proc_selfname(char *buf, int size);
extern "C" ipc_space_t get_task_ipcspace(task_t);
extern "C" kern_return_t mach_port_deallocate(ipc_space_t, mach_port_name_t);
extern "C" void wuji_vt_static_init(void) __asm__("__GLOBAL__sub_I_WujiVtParavirt.cpp");

#define VTLOG(format, ...) VI_LOG("vt: ", format, ##__VA_ARGS__)

static constexpr uint32_t KnownSurfaces = 32;   // a pool has a dozen
// `client`: one of IOSurface's for the program's task, opened here. As long as it is open every surface looked up with it stays where it
// is and its ID is nobody else's.
struct VtSurfaces {
    IOUserClient *client, *holder;              // holder: the program's own, retained
    VtSurface known[KnownSurfaces];
    uint32_t count, held;                       // held: the known ones, and those that were looked up and not taken
};

namespace {
constexpr uint32_t FirstBytes = 0x4000;         // the framework's first request
constexpr uint32_t QueueBytes = 256u << 10;     // some hundred messages: at most 16 pictures and 32 answers are under way
constexpr uint32_t MaxSurfaces = 5;

// IOSurfaceRootUserClient's methods (26C5035r)
enum : uint32_t { SurfaceLock = 2, SurfaceUnlock = 3, SurfaceLookup = 4, SurfaceFromPort = 0x22, SurfaceMakePort = 0x23 };
constexpr uint32_t SurfaceBytes = 0xc68;        // what a lookup and a lock return

IOService *surfaceRoot;                         // found by wuji_vt_publish(), kept

// The client was not opened by a program, so IOKit has not noted that its externalMethod is the 2022 one: that is called itself.
IOReturn surfaceCall(IOUserClient *client, uint32_t selector, const uint64_t *in, uint32_t ins, const void *structure, uint32_t bytes,
                     uint64_t *out, uint32_t outs, void *result, uint32_t *resultBytes) {
    IOExternalMethodArguments a = {};
    a.version = kIOExternalMethodArgumentsCurrentVersion;
    a.selector = selector;
    a.scalarInput = in;
    a.scalarInputCount = ins;
    a.structureInput = structure;
    a.structureInputSize = bytes;
    a.scalarOutput = out;
    a.scalarOutputCount = outs;
    a.structureOutput = result;
    a.structureOutputSize = resultBytes ? *resultBytes : 0;
    IOUserClient2022 *modern = OSDynamicCast(IOUserClient2022, client);
    const IOReturn r = modern ? modern->externalMethod(selector, reinterpret_cast<IOExternalMethodArgumentsOpaque *>(&a))
                              : client->callExternalMethod(selector, &a);
    if (resultBytes) *resultBytes = a.structureOutputSize;
    return r;
}

// The client this process opened itself: it holds the surfaces other processes gave it, which a lookup by ID refuses.
// The creator's name is "pid N, name".
IOUserClient *ownSurfaceClient() {
    OSIterator *clients = surfaceRoot->getClientIterator();
    if (!clients) return nullptr;
    char prefix[24];
    snprintf(prefix, sizeof prefix, "pid %d,", proc_selfpid());
    IOUserClient *found = nullptr;
    while (OSObject *object = clients->getNextObject()) {
        IOUserClient *client = OSDynamicCast(IOUserClient, object);
        OSObject *creator = client ? client->copyProperty(kIOUserClientCreatorKey) : nullptr;
        OSString *name = OSDynamicCast(OSString, creator);
        const bool ours = name && !strncmp(name->getCStringNoCopy(), prefix, strlen(prefix));
        OSSafeReleaseNULL(creator);
        if (ours) {
            found = client;
            found->retain();
            break;
        }
    }
    clients->release();
    return found;
}

// IOSurface's answer. Compressed planes, and those with no address of their own, have a flag: not for a copy.
bool readSurface(const uint8_t *r, uint32_t id, VtSurface &s) {
    auto u32 = [r](uint32_t at) { uint32_t v; memcpy(&v, r + at, 4); return v; };
    auto u64 = [r](uint32_t at) { uint64_t v; memcpy(&v, r + at, 8); return v; };
    if (u32(0x18) != id || u32(0x58) != 2) return false;
    s.id = id;
    s.address = u64(0);
    s.bytes = u64(0x20);
    s.format = u32(0x48);
    for (uint32_t i = 0; i < 2; ++i) {
        const uint32_t at = 0x88 + i * 0x98;
        if (r[at + 0x6c] & 1) return false;
        s.plane[i] = {u64(at + 0x18), u64(at + 0x20), u64(at), u64(at + 8)};
    }
    return s.address && s.bytes;
}
}  // namespace

class AppleVideoToolboxParavirtualizationDriver : public IOService {
    OSDeclareDefaultStructors(AppleVideoToolboxParavirtualizationDriver)
public:
    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        setProperty("IOUserClientClass", "AppleVideoToolboxParavirtualizationUserClient");
        // Processes whose profile stands in the way although they decode video (26C5035r's own profiles; the table is in the document):
        // VideoToolbox's service for the programs that may not do it themselves, Safari's, and the moving wallpapers'. A name is
        // compared by its first 16 letters, which all of WebKit's processes share: the client refuses the others.
        setProperty("NativeSandboxGrantProcess", "VTDecoderXPCService,com.apple.WebKit.GPU,WallpaperAerialsExtension");
        registerService(kIOServiceSynchronous); // there when the write of kern.vt_paravirt returns
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleVideoToolboxParavirtualizationDriver, IOService)

class AppleVideoToolboxParavirtualizationUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleVideoToolboxParavirtualizationUserClient)
    task_t task_;
    // Under the buffer lock: the send buffer, the client, and the making of the queue.
    IOLock *bufferLock_;
    IOBufferMemoryDescriptor *send_;
    IOMemoryMap *sendMap_;
    uint64_t capacity_;
    void *client_;                              // null once closed
    bool closed_;
    // Under the queue lock: the queue has one producer at a time.
    IOLock *queueLock_;
    IOSharedDataQueue *queue_;
    IOMemoryMap *queueMap_;
    mach_port_t port_;
    bool shut_;
    IOLock *surfaceLock_;                       // every session's VtSurfaces, and the calls to IOSurface

    IOReturn makeQueue();
    IOReturn buffers(uint64_t size, uint64_t *out);
    IOReturn message(uint64_t bytes, const uint64_t *surfaces, uint32_t count);
    void shut();
    bool look(VtSurfaces &seen, uint32_t id, VtSurface &surface);
    void changed(VtSurfaces *&seen, uint32_t id);
public:
    bool initWithTask(task_t task, void *token, UInt32 type) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    IOReturn clientClose() override;
    void free() override;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *a, IOExternalMethodDispatch *, OSObject *, void *) override;
    IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t) override;

    bool enqueue(const uint8_t *message, uint32_t bytes);
    bool surface(VtSurfaces *&seen, uint32_t id, VtSurface &surface);
    bool copy(VtSurfaces *&seen, const VtSurface &surface, const VtPicture &picture);
    void forget(VtSurfaces *&seen);
};
OSDefineMetaClassAndStructors(AppleVideoToolboxParavirtualizationUserClient, IOUserClient)
using Connection = AppleVideoToolboxParavirtualizationUserClient;

bool Connection::initWithTask(task_t task, void *token, UInt32 type) {
    if (type || !IOUserClient::initWithTask(task, token, type)) return false;
    char name[33] = {};
    proc_selfname(name, sizeof name);
    if (!strncmp(name, "com.apple.WebKit", 16) && strcmp(name, "com.apple.WebKit.GPU")) return false;
    task_reference(task);
    task_ = task;
    // Without IOKit's own locking: a close would wait for a dsta, and a dsta for the firmware.
    setProperty("IOUserClientDefaultLocking", kOSBooleanFalse);
    return (bufferLock_ = IOLockAlloc()) && (queueLock_ = IOLockAlloc()) && (surfaceLock_ = IOLockAlloc());
}
bool Connection::start(IOService *provider) {
    if (!OSDynamicCast(AppleVideoToolboxParavirtualizationDriver, provider) || !IOUserClient::start(provider)) return false;
    client_ = vt_client_open(this);             // last: from here on clientClose comes
    return client_;
}

// From now on nothing is taken and nothing is sent. The sessions end on their own, and hold this object until they have.
void Connection::shut() {
    IOLockLock(bufferLock_);
    void *client = client_;
    client_ = nullptr;
    closed_ = true;
    IOLockUnlock(bufferLock_);
    IOLockLock(queueLock_);
    shut_ = true;
    IOLockUnlock(queueLock_);
    if (client) vt_client_close(client);
}
IOReturn Connection::clientClose() {            // also what a program that dies gets
    shut();
    terminate();
    return kIOReturnSuccess;
}
void Connection::stop(IOService *provider) {
    shut();
    IOUserClient::stop(provider);
}
void Connection::free() {
    OSSafeReleaseNULL(sendMap_);
    OSSafeReleaseNULL(send_);
    OSSafeReleaseNULL(queueMap_);
    OSSafeReleaseNULL(queue_);
    if (port_) releaseNotificationPort(port_);
    if (bufferLock_) IOLockFree(bufferLock_);
    if (queueLock_) IOLockFree(queueLock_);
    if (surfaceLock_) IOLockFree(surfaceLock_);
    if (task_) task_deallocate(task_);
    IOUserClient::free();
}

IOReturn Connection::makeQueue() {              // the buffer lock held
    if (queue_) return kIOReturnSuccess;
    IOSharedDataQueue *made = IOSharedDataQueue::withCapacity(QueueBytes);
    IOMemoryDescriptor *memory = made ? made->getMemoryDescriptor() : nullptr;
    IOMemoryMap *map = memory ? memory->createMappingInTask(task_, 0, kIOMapAnywhere) : nullptr;
    OSSafeReleaseNULL(memory);
    if (!map) {
        OSSafeReleaseNULL(made);
        return kIOReturnNoMemory;
    }
    IOLockLock(queueLock_);
    queueMap_ = map;
    queue_ = made;
    IOLockUnlock(queueLock_);
    return kIOReturnSuccess;
}
IOReturn Connection::buffers(uint64_t size, uint64_t *out) {
    if (size > VtMessageBytes) return kIOReturnNoMemory;
    size = size < FirstBytes ? FirstBytes : round_page_64(size);
    IOLockLock(bufferLock_);
    IOReturn r = closed_ ? kIOReturnNotAttached : makeQueue();
    if (!r && size > capacity_) {
        IOBufferMemoryDescriptor *buffer = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
            IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryKernelUserShared), size, page_size);
        IOMemoryMap *map = buffer ? buffer->createMappingInTask(task_, 0, kIOMapAnywhere) : nullptr;
        if (map) {
            OSSafeReleaseNULL(sendMap_);
            OSSafeReleaseNULL(send_);
            send_ = buffer;
            sendMap_ = map;
            capacity_ = size;
        } else {
            OSSafeReleaseNULL(buffer);
            r = kIOReturnNoMemory;
        }
    }
    if (!r) {
        out[0] = capacity_;
        out[1] = sendMap_->getAddress();
        out[2] = queueMap_->getAddress();
    }
    IOLockUnlock(bufferLock_);
    return r;
}

// The program can write to the buffer at any time: one copy, and only that is looked at.
IOReturn Connection::message(uint64_t bytes, const uint64_t *surfaces, uint32_t count) {
    if (bytes < 48 || bytes > VtMessageBytes) return kIOReturnBadArgument;
    const uint32_t n = uint32_t(bytes);
    uint32_t ids[MaxSurfaces], idCount = 0;
    while (idCount < count && surfaces[idCount]) {
        if (surfaces[idCount] > UINT32_MAX) return kIOReturnBadArgument;
        ids[idCount] = uint32_t(surfaces[idCount]);
        ++idCount;
    }
    uint8_t *copy = static_cast<uint8_t *>(IOMallocDataShareable(n));
    if (!copy) return kIOReturnNoMemory;
    IOReturn r = kIOReturnSuccess;
    IOLockLock(bufferLock_);
    void *client = client_;
    if (!client) r = kIOReturnNotAttached;
    else if (n > capacity_) r = kIOReturnBadArgument;
    else {
        memcpy(copy, send_->getBytesNoCopy(), n);
        vt_client_retain(client);
    }
    IOLockUnlock(bufferLock_);
    const bool kept = !r && vt_client_message(client, copy, n, ids, idCount);
    if (!r) vt_client_done(client);
    if (!kept) IOFreeDataShareable(copy, n);
    return r;
}

IOReturn Connection::externalMethod(uint32_t selector, IOExternalMethodArguments *a, IOExternalMethodDispatch *, OSObject *, void *) {
    switch (selector) {
    case 0:
        if (a->scalarInputCount != 1 || a->scalarOutputCount != 3) return kIOReturnBadArgument;
        return buffers(a->scalarInput[0], a->scalarOutput);
    case 1: case 2:
        return a->structureInputSize == 16 ? kIOReturnSuccess : kIOReturnBadArgument;
    case 3:
        if (a->scalarInputCount < 1 || a->scalarInputCount > 1 + MaxSurfaces || a->scalarOutputCount != 1) return kIOReturnBadArgument;
        a->scalarOutput[0] = 0;
        return message(a->scalarInput[0], a->scalarInput + 1, a->scalarInputCount - 1);
    case 4:
        return kIOReturnSuccess;                // nobody waits for room
    default:
        return kIOReturnUnsupported;
    }
}

IOReturn Connection::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t) {
    if (type) return kIOReturnBadArgument;
    IOLockLock(bufferLock_);
    const IOReturn r = closed_ ? kIOReturnNotAttached : makeQueue();
    mach_port_t old = MACH_PORT_NULL;
    if (!r) {
        IOLockLock(queueLock_);
        queue_->setNotificationPort(port);
        old = port_;
        port_ = port;                           // its right is ours with this call, unless it fails
        IOLockUnlock(queueLock_);
    }
    IOLockUnlock(bufferLock_);
    if (old) releaseNotificationPort(old);
    return r;
}

bool Connection::enqueue(const uint8_t *message, uint32_t bytes) {
    IOLockLock(queueLock_);
    const bool sent = queue_ && !shut_ && queue_->enqueue(const_cast<uint8_t *>(message), bytes);
    IOLockUnlock(queueLock_);
    return sent;
}

// ---- IOSurface ----
bool Connection::look(VtSurfaces &seen, uint32_t id, VtSurface &surface) {       // the surface lock held
    for (uint32_t i = 0; i < seen.count; ++i) {
        if (seen.known[i].id == id) {
            surface = seen.known[i];
            return true;
        }
    }
    if (seen.held == KnownSurfaces) {           // another pool, and another: let the old ones go
        seen.client->clientClose();
        OSSafeReleaseNULL(seen.client);
        seen.count = seen.held = 0;
    }
    if (!seen.client) {
        const IOReturn r = surfaceRoot->newUserClient(task_, task_, 0, nullptr, &seen.client);
        if (r || !seen.client) {
            VTLOG("IOSurface gives no client: %#x", r);
            seen.client = nullptr;
            return false;
        }
    }
    uint8_t *result = static_cast<uint8_t *>(IOMallocZeroData(SurfaceBytes));
    if (!result) return false;
    const uint64_t in = id;
    uint32_t bytes = SurfaceBytes;
    IOReturn r = surfaceCall(seen.client, SurfaceLookup, &in, 1, nullptr, 0, nullptr, 0, result, &bytes);
    if (r) {
        // One that another process made (Safari's): a send right to it from the client that has it, as IOSurface.framework does it.
        // This is the process's own thread, so the right is in its space.
        if (!seen.holder) seen.holder = ownSurfaceClient();
        const uint64_t make[2] = {id, 0};
        uint64_t port = 0;
        r = seen.holder ? surfaceCall(seen.holder, SurfaceMakePort, make, 2, nullptr, 0, &port, 1, nullptr, nullptr) : kIOReturnNotFound;
        if (!r) {
            bytes = SurfaceBytes;
            r = surfaceCall(seen.client, SurfaceFromPort, &port, 1, nullptr, 0, nullptr, 0, result, &bytes);
            mach_port_deallocate(get_task_ipcspace(task_), mach_port_name_t(port));
        }
    }
    seen.held += !r;
    const bool good = !r && bytes == SurfaceBytes && readSurface(result, id, surface);
    if (!good) VTLOG("surface %u: %#x, %#x bytes, planes %u: not taken", id, r, bytes, result[0x58]);
    if (good) seen.known[seen.count++] = surface;
    IOFreeData(result, SurfaceBytes);
    return good;
}
bool Connection::surface(VtSurfaces *&seen, uint32_t id, VtSurface &surface) {
    IOLockLock(surfaceLock_);
    if (id && !seen) seen = static_cast<VtSurfaces *>(IOMallocZero(sizeof *seen));
    const bool good = id && seen && look(*seen, id, surface);
    IOLockUnlock(surfaceLock_);
    return good;
}
void Connection::forget(VtSurfaces *&seen) {
    IOLockLock(surfaceLock_);
    if (seen) {
        if (seen->client) seen->client->clientClose();
        OSSafeReleaseNULL(seen->client);
        OSSafeReleaseNULL(seen->holder);
        IOFree(seen, sizeof *seen);
        seen = nullptr;
    }
    IOLockUnlock(surfaceLock_);
}

// Locked for writing and unlocked: that counts up the surface's seed, by which the window server and the GPU know that what they keep of
// it is old. 2: kIOSurfaceLockAvoidSync.
void Connection::changed(VtSurfaces *&seen, uint32_t id) {
    uint8_t *result = static_cast<uint8_t *>(IOMallocZeroData(SurfaceBytes));
    if (!result) return;
    const uint32_t in[3] = {id, 2, 0};
    uint32_t bytes = SurfaceBytes, seed = 0, seedBytes = sizeof seed;
    IOLockLock(surfaceLock_);
    IOReturn r = kIOReturnNotOpen;
    if (seen && seen->client) r = surfaceCall(seen->client, SurfaceLock, nullptr, 0, in, sizeof in, nullptr, 0, result, &bytes);
    if (!r) r = surfaceCall(seen->client, SurfaceUnlock, nullptr, 0, in, sizeof in, nullptr, 0, &seed, &seedBytes);
    IOLockUnlock(surfaceLock_);
    static uint32_t told;                       // sessions of several programs come here
    if (r && __atomic_fetch_add(&told, 1, __ATOMIC_RELAXED) < 4) {
        VTLOG("surface %u: its seed stays: %#x", id, r);
    }
    IOFreeData(result, SurfaceBytes);
}

// Wired and mapped for one picture only: what the kernel kept wired would be in the way when the program frees it.
// The first pictures and every 512th say where the time goes (4K: 13 ms for 25 MB, 2026-12-23).
bool Connection::copy(VtSurfaces *&seen, const VtSurface &s, const VtPicture &p) {
    if (!vtFits(s, p)) return false;
    static uint32_t copies;                     // of all sessions
    uint64_t t[6] = {mach_absolute_time()};
    IOMemoryDescriptor *memory = IOMemoryDescriptor::withAddressRange(s.address, s.bytes, kIODirectionInOut, task_);
    if (!memory) return false;
    bool done = false;
    if (memory->prepare() == kIOReturnSuccess) {
        t[1] = mach_absolute_time();
        IOMemoryMap *map = memory->createMappingInTask(kernel_task, 0, kIOMapAnywhere);
        t[2] = mach_absolute_time();
        if (map && map->getLength() >= s.bytes) {
            uint8_t *const base = reinterpret_cast<uint8_t *>(map->getVirtualAddress());
            for (int i = 0; i < 2; ++i) {
                const uint32_t bytes = vtRowBytes(p, i), rows = vtRows(p, i);
                for (uint32_t y = 0; y < rows; ++y)
                    memcpy(base + s.plane[i].offset + y * s.plane[i].stride, p.plane[i] + uint64_t(y) * p.stride, bytes);
            }
            done = true;
        }
        t[3] = mach_absolute_time();
        OSSafeReleaseNULL(map);
        memory->complete();
    }
    memory->release();
    t[4] = mach_absolute_time();
    if (done) changed(seen, s.id);
    t[5] = mach_absolute_time();
    const uint32_t pictures = done ? __atomic_add_fetch(&copies, 1, __ATOMIC_RELAXED) : 0;
    if (done && (pictures <= 4 || pictures % 512 == 0)) {
        uint32_t us[5];
        for (int i = 0; i < 5; ++i) {
            uint64_t ns = 0;
            absolutetime_to_nanoseconds(t[i + 1] - t[i], &ns);
            us[i] = uint32_t(ns / 1000);
        }
        VTLOG("picture %u: wired %u us, mapped %u, copied %u, let go %u, told %u", pictures, us[0], us[1], us[2], us[3], us[4]);
    }
    return done;
}

void vt_transport_retain(void *t) { static_cast<Connection *>(t)->retain(); }
void vt_transport_release(void *t) { static_cast<Connection *>(t)->release(); }
bool vt_transport_send(void *t, const uint8_t *m, uint32_t n) { return static_cast<Connection *>(t)->enqueue(m, n); }
bool vt_transport_surface(void *t, VtSurfaces *&seen, uint32_t id, VtSurface &s) { return static_cast<Connection *>(t)->surface(seen, id, s); }
bool vt_transport_copy(void *t, VtSurfaces *&seen, const VtSurface &s, const VtPicture &p) { return static_cast<Connection *>(t)->copy(seen, s, p); }
void vt_transport_forget(void *t, VtSurfaces *&seen) { static_cast<Connection *>(t)->forget(seen); }

// ---- The service ----
// kern.vt_paravirt=1 (WujiVideo.c), which has looked at the system's version and at the firmware.
extern "C" int wuji_vt_publish(void) {
    enum : uint32_t { Never, Now, There };
    static uint32_t state;
    static const char *const names[2] = {"AppleVideoToolboxParavirtualizationDriver", "AppleVideoToolboxParavirtualizationUserClient"};
    uint32_t never = Never;
    if (!__atomic_compare_exchange_n(&state, &never, uint32_t(Now), false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return never == There ? EALREADY : EBUSY;
    int err = 0;
    for (const char *name : names) {
        const OSSymbol *symbol = OSSymbol::withCString(name);
        if (!symbol || OSMetaClass::getMetaClassWithName(symbol)) err = EEXIST;
        OSSafeReleaseNULL(symbol);
    }
    for (int byName = 0; byName < 2 && !err; ++byName) {
        OSDictionary *matching = byName ? IOService::nameMatching(names[0]) : IOService::serviceMatching(names[0]);
        IOService *there = matching ? IOService::copyMatchingService(matching) : nullptr;
        if (!matching) err = ENOMEM;
        if (there) err = EEXIST;
        OSSafeReleaseNULL(there);
        OSSafeReleaseNULL(matching);
    }
    if (!err && !surfaceRoot) {
        OSDictionary *matching = IOService::serviceMatching("IOSurfaceRoot");
        surfaceRoot = matching ? IOService::copyMatchingService(matching) : nullptr;
        OSSafeReleaseNULL(matching);
        if (!surfaceRoot) err = ENXIO;
    }
    if (err) {
        VTLOG("NOT PUBLISHED: %d (%s)", err, err == EEXIST ? "a class or a service has the name already" : "no IOSurfaceRoot, or no memory");
        __atomic_store_n(&state, uint32_t(Never), __ATOMIC_RELEASE);
        return err;
    }
    // The classes once: after a failure from here on it stays at "busy" until the reboot.
    void *module = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (module) wuji_vt_static_init();
    IOService *const parent = IOService::getResourceService();
    AppleVideoToolboxParavirtualizationDriver *service =
        module && !OSMetaClass::postModLoad(module) ? OSTypeAlloc(AppleVideoToolboxParavirtualizationDriver) : nullptr;
    const bool attached = service && service->init() && service->attach(parent);
    const bool on = attached && service->start(parent);
    if (attached && !on) service->detach(parent);
    OSSafeReleaseNULL(service);                 // its attachment keeps it
    VTLOG("%s", on ? "PUBLISHED: programs started from now on decode with the video core" : "NOT PUBLISHED: IOKit refuses");
    if (on) __atomic_store_n(&state, uint32_t(There), __ATOMIC_RELEASE);
    return on ? 0 : EIO;
}
