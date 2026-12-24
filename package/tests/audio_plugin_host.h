// CoreAudio, CoreFoundation, IOKit and libdispatch as far as hal/ShengAudioPlugIn.c uses them, for audio_plugin_host.c. The kAudio
// constants come from audio_plugin_host.sh (constants.inc): distinct numbers, the scopes with their own first letters.
#define _GNU_SOURCE
#include <assert.h>
#include <dlfcn.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#define TARGET_OS_OSX 1
typedef uint32_t UInt32, AudioObjectID, AudioClassID, AudioObjectPropertySelector, AudioObjectPropertyScope, AudioObjectPropertyElement;
typedef uint32_t AudioFormatID, AudioChannelLabel, AudioChannelLayoutTag;
typedef uint64_t UInt64;
typedef uint8_t UInt8;
typedef int32_t OSStatus, SInt32, HRESULT, kern_return_t;
typedef unsigned char Boolean;
typedef unsigned long ULONG;
typedef float Float32;
typedef double Float64;
typedef void *LPVOID, *CFAllocatorRef;
typedef const void *CFStringRef, *CFDictionaryRef, *CFUUIDRef, *CFTypeRef, *CFArrayRef, *CFURLRef;
typedef struct {uint8_t b[16];} REFIID;
enum {S_OK = 0, E_NOINTERFACE = -1, KERN_SUCCESS = 0, KERN_FAILURE = 5, kIOReturnSuccess = 0, kIOMapAnywhere = 1, kIOMainPortDefault = 0};
#include "constants.inc"
#define CFSTR(x) ((CFStringRef)(x))
#define IUnknownUUID ((CFUUIDRef)"unknown")
#define kAudioServerPlugInDriverInterfaceUUID ((CFUUIDRef)"driver")
#define kAudioServerPlugInTypeUUID ((CFUUIDRef)"type")
#define CFEqual(a, b) (!strcmp((a), (b)))
#define CFStringCompare(a, b, o) strcmp((a), (b))
#define kCFCompareEqualTo 0
#define CFRelease(x) ((void)(x))
#define CFRetain(x) (x)
#define kCFStringEncodingASCII 0
#define CFStringCreateWithCString(a, text, e) ((CFStringRef)strdup(text))
static inline CFStringRef CFStringCreateWithFormat(CFAllocatorRef a, CFDictionaryRef o, CFStringRef f, uint32_t v) {char *s = 0; (void)a; (void)o; return asprintf(&s, (const char *)f, v) < 0 ? 0 : s;}
#define CFUUIDCreateFromUUIDBytes(a, u) ((void)(u), kAudioServerPlugInDriverInterfaceUUID)
typedef struct {AudioObjectPropertySelector mSelector; AudioObjectPropertyScope mScope; AudioObjectPropertyElement mElement;} AudioObjectPropertyAddress;
typedef struct {Float64 mSampleRate; UInt32 mFormatID, mFormatFlags, mBytesPerPacket, mFramesPerPacket, mBytesPerFrame, mChannelsPerFrame, mBitsPerChannel, mReserved;} AudioStreamBasicDescription;
typedef struct {Float64 mMinimum, mMaximum;} AudioValueRange;
typedef struct {AudioStreamBasicDescription mFormat; AudioValueRange mSampleRateRange;} AudioStreamRangedDescription;
typedef struct {AudioChannelLabel mChannelLabel; UInt32 mChannelFlags; Float32 mCoordinates[3];} AudioChannelDescription;
typedef struct {AudioChannelLayoutTag mChannelLayoutTag; UInt32 mChannelBitmap, mNumberChannelDescriptions; AudioChannelDescription mChannelDescriptions[1];} AudioChannelLayout;
typedef struct {AudioObjectID mObjectID; pid_t mProcessID; Boolean mIsNativeEndian; CFStringRef mBundleID;} AudioServerPlugInClientInfo;
typedef struct {Float64 mSampleTime; UInt64 mHostTime;} AudioTimeStamp;
typedef struct {UInt64 mIOCycleCounter; UInt32 mNominalIOBufferFrameSize; AudioTimeStamp mCurrentTime, mInputTime, mOutputTime;} AudioServerPlugInIOCycleInfo;
typedef struct AudioServerPlugInHostInterface {OSStatus (*PropertiesChanged)(const void *, AudioObjectID, UInt32, const AudioObjectPropertyAddress *);} AudioServerPlugInHostInterface;
typedef const AudioServerPlugInHostInterface *AudioServerPlugInHostRef;
typedef struct AudioServerPlugInDriverInterface AudioServerPlugInDriverInterface, **AudioServerPlugInDriverRef;
#define D AudioServerPlugInDriverRef
#define O AudioObjectID
struct AudioServerPlugInDriverInterface {
    void *_reserved;
    HRESULT (*QueryInterface)(void *, REFIID, LPVOID *);
    ULONG (*AddRef)(void *);
    ULONG (*Release)(void *);
    OSStatus (*Initialize)(D, AudioServerPlugInHostRef);
    OSStatus (*CreateDevice)(D, CFDictionaryRef, const AudioServerPlugInClientInfo *, O *);
    OSStatus (*DestroyDevice)(D, O);
    OSStatus (*AddDeviceClient)(D, O, const AudioServerPlugInClientInfo *);
    OSStatus (*RemoveDeviceClient)(D, O, const AudioServerPlugInClientInfo *);
    OSStatus (*PerformDeviceConfigurationChange)(D, O, UInt64, void *);
    OSStatus (*AbortDeviceConfigurationChange)(D, O, UInt64, void *);
    Boolean (*HasProperty)(D, O, pid_t, const AudioObjectPropertyAddress *);
    OSStatus (*IsPropertySettable)(D, O, pid_t, const AudioObjectPropertyAddress *, Boolean *);
    OSStatus (*GetPropertyDataSize)(D, O, pid_t, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *);
    OSStatus (*GetPropertyData)(D, O, pid_t, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32, UInt32 *, void *);
    OSStatus (*SetPropertyData)(D, O, pid_t, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32, const void *);
    OSStatus (*StartIO)(D, O, UInt32);
    OSStatus (*StopIO)(D, O, UInt32);
    OSStatus (*GetZeroTimeStamp)(D, O, UInt32, Float64 *, UInt64 *, UInt64 *);
    OSStatus (*WillDoIOOperation)(D, O, UInt32, UInt32, Boolean *, Boolean *);
    OSStatus (*BeginIOOperation)(D, O, UInt32, UInt32, UInt32, const AudioServerPlugInIOCycleInfo *);
    OSStatus (*DoIOOperation)(D, O, AudioObjectID, UInt32, UInt32, UInt32, const AudioServerPlugInIOCycleInfo *, void *, void *);
    OSStatus (*EndIOOperation)(D, O, UInt32, UInt32, UInt32, const AudioServerPlugInIOCycleInfo *);
};
#undef D
#undef O
typedef uint32_t io_service_t, io_connect_t;
typedef uint64_t mach_vm_address_t, mach_vm_size_t;
typedef struct {uint32_t numer, denom;} mach_timebase_info_data_t;
#define mach_task_self() 0
#define mach_timebase_info(t) ((t)->numer = 625, (t)->denom = 12, 0)
#define IOServiceMatching(x) (x)
#define IOServiceGetMatchingService(a, b) 1
#define IOServiceOpen(s, t, n, c) (*(c) = 7, KERN_SUCCESS)
#define IOObjectRelease(s) ((void)(s))
void IOServiceClose(io_connect_t c);
kern_return_t IOConnectMapMemory64(io_connect_t c, uint32_t type, int task, mach_vm_address_t *address, mach_vm_size_t *size, uint32_t options);
kern_return_t IOConnectUnmapMemory64(io_connect_t c, uint32_t type, int task, mach_vm_address_t address);
kern_return_t IOConnectCallScalarMethod(io_connect_t c, uint32_t selector, const uint64_t *in, uint32_t count, uint64_t *out, uint32_t *outs);
uint64_t mach_absolute_time(void);
#define OS_LOG_DEFAULT 0
#define os_log_error(...) ((void)0)

/* The timer sources, run by the test: the input's, and the display's. */
typedef struct source {int suspended; void (*handler)(void *); uint64_t interval;} *dispatch_source_t;
enum {DISPATCH_SOURCE_TYPE_TIMER, DISPATCH_TIME_NOW = 0};
#define NSEC_PER_MSEC 1000000ull
dispatch_source_t dispatch_source_create(int type, uintptr_t handle, uintptr_t mask, void *queue);
void dispatch_source_set_event_handler_f(dispatch_source_t s, void (*f)(void *));
void dispatch_source_set_timer(dispatch_source_t s, uint64_t start, uint64_t interval, uint64_t leeway);
void dispatch_resume(dispatch_source_t s);
void dispatch_suspend(dispatch_source_t s);

/* DoIOOperation is real-time: no lock, no call, no allocation while it runs on this thread. */
extern _Thread_local int in_io, held;
static inline int lock_checked(pthread_mutex_t *m) {assert(!in_io && !held++); return pthread_mutex_lock(m);}
static inline int unlock_checked(pthread_mutex_t *m) {--held; return pthread_mutex_unlock(m);}
#define pthread_mutex_lock lock_checked
#define pthread_mutex_unlock unlock_checked
