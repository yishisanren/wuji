// Shared fake kernel header for WujiSleep.cpp in the joint WujiSleep + WujiDeep host test.
// Uses macOS errno values identically to fake-deep.h so both real translation units agree on every errno.
#pragma once
#define sync libc_sync
#include <unistd.h>
#undef sync
#include <atomic>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <pthread.h>
#include <string>
#include <thread>
#include <time.h>
#include <vector>

#undef EPERM
#undef ENOENT
#undef ESRCH
#undef EIO
#undef ENXIO
#undef ENOMEM
#undef EACCES
#undef EBUSY
#undef ENODEV
#undef EINVAL
#undef ENOSPC
#undef EAGAIN
#undef EALREADY
#undef ENOTSUP
#undef ENOTCONN
#undef ETIMEDOUT
#undef ECANCELED
#define ENXIO 6
enum {
    EPERM = 1, ENOENT = 2, ESRCH = 3, EIO = 5, ENOMEM = 12, EACCES = 13, EBUSY = 16,
    ENODEV = 19, EINVAL = 22, ENOSPC = 28, EAGAIN = 35, EALREADY = 37, ENOTSUP = 45,
    ENOTCONN = 57, ETIMEDOUT = 60, ECANCELED = 89
};

#define section(x) unused
#define CONFIG_SLEEP 1
#define HIBERNATION 0
#define XNU_TARGET_OS_OSX 1

typedef int boolean_t;
typedef int kern_return_t;
typedef int IOReturn;
typedef uint32_t natural_t;
typedef size_t vm_size_t;
typedef int wait_result_t;
typedef void *thread_t;
typedef void (*thread_continue_t)(void *, wait_result_t);
struct Cpu {int id;};
typedef Cpu *processor_t;

#define PROCESSOR_NULL nullptr
#define THREAD_CONTINUE_NULL nullptr
#define THREAD_UNINT 0
#define TRUE 1
#define KERN_SUCCESS 0
#define kIOReturnSuccess 0
#define kIOReturnBusy 5
#define kIOReturnError 6
#define kIOMessageSystemWillSleep 0x280u
#define kMillisecondScale 1000000u

struct IOPowerStateChangeNotification {void *powerRef; unsigned long returnValue;};
struct IOPMrootDomain;
struct IOService {static IOPMrootDomain *getPMRootDomain();};
enum {kPMMinutesToSleep = 2, kIOPMDriverAssertionCPUBit = 1, kIOPMDriverAssertionLevelOff = 0, kIOPMDriverAssertionLevelOn = 255};
struct IOPMrootDomain : IOService {
    void requestUserActive(IOService *, const char *);
    IOReturn getAggressiveness(unsigned long, unsigned long *);
    int getPMAssertionLevel(int);
};
struct IONotifier {int x;};
struct OSObject {virtual ~OSObject() {} void release() {}};
struct OSString : OSObject {std::string s; unsigned getLength() const {return (unsigned)s.size();}};
#define OSDynamicCast(T, o) dynamic_cast<T *>(o)
#define OSSafeReleaseNULL(o) do {if (o) (o)->release(); (o) = nullptr;} while (0)
static const char *const gIODTPlane = "IODeviceTree";
struct IORegistryEntry {
    static IORegistryEntry *fromPath(const char *, const char *);
    OSObject *copyProperty(const char *);
    bool setProperty(const char *, const char *);
    void release() {}
};
typedef IOReturn (*IOServiceInterestHandler)(void *, void *, natural_t, IOService *, void *, vm_size_t);
IONotifier *registerSleepWakeInterest(IOServiceInterestHandler, void *, void *);
IONotifier *registerPrioritySleepWakeInterest(IOServiceInterestHandler, void *, void *);
IOReturn acknowledgeSleepWakeNotification(void *);

struct IOLock {pthread_mutex_t m = PTHREAD_MUTEX_INITIALIZER; pthread_cond_t c = PTHREAD_COND_INITIALIZER;};
IOLock *IOLockAlloc();
void IOLockLock(IOLock *);
void IOLockUnlock(IOLock *);
int IOLockSleep(IOLock *, void *, int);
int IOLockSleepDeadline(IOLock *, void *, uint64_t, int);
void IOLockWakeup(IOLock *, void *, bool);
void *IOMallocZero(size_t);
uint64_t mach_absolute_time(), mach_continuous_time(), counter(), counterHz();
void waitOn();
void absolutetime_to_nanoseconds(uint64_t, uint64_t *);
void clock_interval_to_deadline(uint32_t, uint32_t, uint64_t *);
thread_t current_thread();
kern_return_t kernel_thread_start(thread_continue_t, void *, thread_t *);
void thread_deallocate(thread_t);
int thread_block(void *);
void thread_set_thread_name(thread_t, const char *);

extern "C" {
void IOSleep(unsigned ms);
void IODelay(unsigned us);
int PE_parse_boot_argn(const char *, void *, int);
void read_random(void *, unsigned);
void IOLog(const char *, ...) __attribute__((format(printf, 1, 2)));
}
#define WUJI_LOG(format, ...) IOLog(format, ##__VA_ARGS__)
