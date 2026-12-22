// SPDX-License-Identifier: BSD-2-Clause-Patent
// The front camera's service "WujiCamera" (boot-arg wuji-cam=1): methods and shared memory of WujiCameraProto.h, over the stream of
// WujiCameraStream.c. Nothing here touches hardware, and closing never waits: the stream's thread does what is left.
//
// The memory is an IOBufferMemoryDescriptor, whose references are the count the stream needs: one is the camera's for as long as it may
// write there, one the client's, and one each mapping's. It comes from the kernel's shared data range (IOBufferMemoryDescriptor.cpp
// allocates with KMA_DATA_SHARED unless told otherwise), not in one physical piece.
//
// The structure is UniXNU-OPPO 0.5.1 Opd2515CameraService.cpp's.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/OSAtomic.h>
#include <mach/kmod.h>
#include <sys/errno.h>
#include "WujiLog.h"
#include "WujiCameraIsp.h"
#include "WujiCameraProto.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" {
int32_t wuji_sensors_degrees(void) __attribute__((weak_import));     // WujiSensors.c: -1, nothing known
// This file's classes: the build takes the initializer out of __mod_init_func.
void wuji_camera_service_static_init(void) __asm__("__GLOBAL__sub_I_WujiCameraService.cpp");
}

#define SERVICE_CONST __attribute__((section("__DATA_CONST,__const")))
static const char kUserClient[] SERVICE_CONST = "WujiCameraUserClient";     // work/t91's entitlement names it
static const char kMayWatch[] SERVICE_CONST = "org.unixnu.wuji-camera";     // the camera extension's own: it has the user's word for its clients

// Else any program outside a sandbox could watch without the user being asked.
static bool mayWatch(task_t task) {
    OSObject *word = IOUserClient::copyClientEntitlement(task, kMayWatch);
    const bool has = word == kOSBooleanTrue;
    OSSafeReleaseNULL(word);
    return has || IOUserClient::clientHasPrivilege(task, kIOClientPrivilegeAdministrator) == kIOReturnSuccess;
}

void *wuji_cam_memory_new(void) {
    IOBufferMemoryDescriptor *memory = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, static_cast<IOOptionBits>(kIODirectionInOut) | kIOMemoryKernelUserShared, WUJI_CAM_BYTES, PAGE_SIZE);
    if (memory) bzero(memory->getBytesNoCopy(), WUJI_CAM_BYTES);
    return memory;
}
vm_offset_t wuji_cam_memory_at(void *memory) {
    return reinterpret_cast<vm_offset_t>(static_cast<IOBufferMemoryDescriptor *>(memory)->getBytesNoCopy());
}
void wuji_cam_memory_get(void *memory) {static_cast<IOBufferMemoryDescriptor *>(memory)->retain();}
void wuji_cam_memory_put(void *memory) {static_cast<IOBufferMemoryDescriptor *>(memory)->release();}

class WujiCamera : public IOService {
    OSDeclareDefaultStructors(WujiCamera)
public:
    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        setProperty("IOUserClientClass", kUserClient);
        registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(WujiCamera, IOService)

class WujiCameraUserClient : public IOUserClient {
    OSDeclareDefaultStructors(WujiCameraUserClient)
    wuji_cam_client client_;
    void *volatile memory_;     // of the last start: also needed to unmap it, which asks clientMemoryForType again
    IOLock *lock_;              // memory_

    static IOReturn result(int err) {
        switch (err) {
        case 0: return kIOReturnSuccess;
        case EBUSY: return kIOReturnBusy;
        case ENOMEM: return kIOReturnNoMemory;
        case ECANCELED: return kIOReturnAborted;
        case ENXIO: case EPERM: return kIOReturnNotReady;
        default: return kIOReturnIOError;
        }
    }
    void remember(void *memory) {
        IOLockLock(lock_);
        void *const old = memory_;
        memory_ = memory;
        IOLockUnlock(lock_);
        if (old) wuji_cam_memory_put(old);
    }

    static WujiCameraUserClient *self(OSObject *target) {return static_cast<WujiCameraUserClient *>(target);}
    static IOReturn caps(OSObject *, void *, IOExternalMethodArguments *args) {
        const int32_t degrees = &wuji_sensors_degrees ? wuji_sensors_degrees() : 0;
        args->scalarOutput[0] = WUJI_CAM_VERSION;
        args->scalarOutput[1] = wuji_cam_stream_busy();
        args->scalarOutput[2] = degrees > 0 ? static_cast<uint32_t>(degrees) : 0;
        args->scalarOutput[3] = 0;
        return kIOReturnSuccess;
    }
    static IOReturn begin(OSObject *target, void *, IOExternalMethodArguments *args) {
        void *memory = nullptr;
        // One old mapping may still be there. A program that never unmaps would take 40 MB more with each start.
        if (self(target)->mappings && self(target)->mappings->getCount() > 1) return kIOReturnNoResources;
        const int err = wuji_cam_stream_start(&self(target)->client_, &memory);
        if (err) return result(err);
        self(target)->remember(memory);
        args->scalarOutput[0] = WUJI_CAM_WIDTH;
        args->scalarOutput[1] = WUJI_CAM_HEIGHT;
        args->scalarOutput[2] = WUJI_CAM_STRIDE;
        args->scalarOutput[3] = WUJI_CAM_BYTES;
        return kIOReturnSuccess;
    }
    static IOReturn halt(OSObject *target, void *, IOExternalMethodArguments *) {
        const int err = wuji_cam_stream_stop(&self(target)->client_);
        return err == ETIMEDOUT ? kIOReturnTimeout : result(err);
    }
    static IOReturn wait(OSObject *target, void *, IOExternalMethodArguments *args) {
        uint64_t out[4] = {};
        const uint64_t ms = args->scalarInput[1];
        const int err = wuji_cam_stream_wait(&self(target)->client_, args->scalarInput[0], ms > 1000 ? 1000 : static_cast<uint32_t>(ms), out);
        if (err) return err == ETIMEDOUT ? kIOReturnTimeout : result(err);
        for (unsigned i = 0; i < 4; i++) args->scalarOutput[i] = out[i];
        return kIOReturnSuccess;
    }
    static IOReturn stats(OSObject *, void *, IOExternalMethodArguments *args) {
        uint64_t out[6];
        wuji_cam_stream_stats(out);
        for (unsigned i = 0; i < 6; i++) args->scalarOutput[i] = out[i];
        return kIOReturnSuccess;
    }
    static uint32_t narrow(uint64_t v) {return v > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(v);}
    static IOReturn expose(OSObject *target, void *, IOExternalMethodArguments *args) {
        uint32_t lines = narrow(args->scalarInput[0]), gain = narrow(args->scalarInput[1]);
        const int err = wuji_cam_stream_expose(&self(target)->client_, &lines, &gain);
        if (err) return result(err);
        args->scalarOutput[0] = lines;
        args->scalarOutput[1] = gain;
        return kIOReturnSuccess;
    }

public:
    bool initWithTask(task_t task, void *security, UInt32 type) override {
        if (!IOUserClient::initWithTask(task, security, type) || !mayWatch(task) || !(lock_ = IOLockAlloc())) return false;
        // Without IOKit's own locking: a close must not wait for a WujiCamWait in another thread.
        setProperty("IOUserClientDefaultLocking", kOSBooleanFalse);
        return true;
    }
    bool start(IOService *provider) override {return OSDynamicCast(WujiCamera, provider) && IOUserClient::start(provider);}
    // Also what a program that dies gets, from clientDied.
    IOReturn clientClose(void) override {
        wuji_cam_stream_close(&client_);
        terminate();
        return kIOReturnSuccess;
    }
    void stop(IOService *provider) override {
        wuji_cam_stream_close(&client_);
        IOUserClient::stop(provider);
    }
    void free(void) override {
        wuji_cam_stream_close(&client_);
        if (memory_) wuji_cam_memory_put(memory_);
        if (lock_) IOLockFree(lock_);
        IOUserClient::free();
    }
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override {
        if (type) return kIOReturnBadArgument;
        IOLockLock(lock_);
        if (memory_) wuji_cam_memory_get(memory_);     // the caller releases it
        *memory = static_cast<IOBufferMemoryDescriptor *>(memory_);
        IOLockUnlock(lock_);
        *options = kIOMapReadOnly;
        return *memory ? kIOReturnSuccess : kIOReturnNotReady;
    }
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *, OSObject *, void *) override {
        static const IOExternalMethodDispatch methods[WujiCamMethods] SERVICE_CONST = {
            {caps, 0, 0, 4, 0}, {begin, 0, 0, 4, 0}, {halt, 0, 0, 0, 0}, {wait, 2, 0, 4, 0}, {stats, 0, 0, 6, 0}, {expose, 2, 0, 2, 0},
        };
        if (selector >= WujiCamMethods) return kIOReturnUnsupported;
        return IOUserClient::externalMethod(selector, args, const_cast<IOExternalMethodDispatch *>(&methods[selector]), this, nullptr);
    }
};
OSDefineMetaClassAndStructors(WujiCameraUserClient, IOUserClient)

// WujiCamera.c, once, with the boot-arg and before launchd.
void wuji_cam_service_publish(void) {
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (handle) wuji_camera_service_static_init();
    IOService *const parent = IOService::getPlatform();
    WujiCamera *service = handle && !OSMetaClass::postModLoad(handle) ? OSTypeAlloc(WujiCamera) : nullptr;
    const bool attached = service && service->init() && service->attach(parent);
    const bool on = attached && service->start(parent);
    if (attached && !on) service->detach(parent);
    OSSafeReleaseNULL(service);     // the platform's attachment keeps it
    WUJI_LOG("wuji cam: service %s\n", on ? "is there" : "NOT PUBLISHED");
}
