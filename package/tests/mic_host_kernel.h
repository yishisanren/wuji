// The kernel as far as WujiAudio.cpp, WujiMic.c and WujiDpAudio.c use it, for wuji_mic_host.cpp and wuji_dpaudio_host.cpp (C and C++). The kernel's own headers are empty files
// there (wuji_mic_host.sh); this one is included before everything.
#ifndef MIC_HOST_KERNEL_H
#define MIC_HOST_KERNEL_H
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/param.h>
#define __unused __attribute__((unused))
#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif
typedef uintptr_t vm_offset_t, vm_size_t;
#ifdef __cplusplus
extern "C" {
#endif
uint64_t mach_absolute_time(void);
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns);
void IOSleep(unsigned ms);
void *IOMallocZero(size_t n);
int PE_parse_boot_argn(const char *name, void *value, int size);
void hostLog(const char *format, ...) __attribute__((format(printf, 1, 2)));
#define WUJI_LOG_H
#define WUJI_LOG(...) hostLog(__VA_ARGS__)

typedef struct {int unused;} lck_mtx_t;
#define LCK_GRP_DECLARE(id, text) static int id
#define LCK_MTX_DECLARE(id, group) static struct {int held, *of;} id = {0, group}
#define lck_mtx_lock(m) ((m)->held++ ? __builtin_trap() : (void)0)     // there is one thread here: it would wait for ever
#define lck_mtx_unlock(m) ((void)--(m)->held)
#define lck_mtx_try_lock(m) (!(m)->held && ++(m)->held)

struct sysctl_oid;
struct sysctl_oid_list {int unused;};
struct sysctl_req {const void *newptr; bool root; size_t newlen; char *out;};
#define SYSCTL_OUT(r, from, n) (memcpy((r)->out, (from), (n)), 0)
#define bzero(p, n) memset((p), 0, (n))
extern bool hostRoot;
#define kauth_cred_get() 0
#define kauth_cred_issuser(c) (hostRoot)
int scnprintf(char *to, size_t room, const char *format, ...) __attribute__((format(printf, 3, 4)));
void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t);
#define SYSCTL_IN(r, to, n) (memcpy((to), (r)->newptr, (n)), 0)
#define SYSCTL_DECL(x) static struct sysctl_oid_list sysctl_##x##_children
#define sysctl__kern_children sysctl__kern_children
#define OID_AUTO (-1)
#define CTLTYPE_INT 2
#define CTLTYPE_STRING 3
#define CTLFLAG_RD 0x80000000u
#define CTLFLAG_WR 0x40000000u
#define CTLFLAG_RW (CTLFLAG_RD | CTLFLAG_WR)
#define CTLFLAG_ANYBODY 0x10000000u
#define CTLFLAG_LOCKED 0x00800000u
#define CTLFLAG_OID2 0x00400000u
#define SYSCTL_OID_VERSION 1
struct sysctl_oid {
	struct sysctl_oid_list *oid_parent;
	int oid_number;
	unsigned oid_kind;
	const char *oid_name;
	int (*oid_handler)(struct sysctl_oid *, void *, int, struct sysctl_req *);
	const char *oid_fmt, *oid_descr;
	int oid_version;
};
void sysctl_register_oid(struct sysctl_oid *oid);
#ifdef __cplusplus
}

typedef const void *event_t;
typedef void *thread_t, *task_t;
typedef int wait_result_t;
struct mach_timebase_info_data_t {uint32_t numer, denom;};
struct kmod_info {char name[64];};
typedef kmod_info kmod_info_t;
#define THREAD_UNINT 0
#define THREAD_AWAKENED 0
#define THREAD_CONTINUE_NULL nullptr
#define KERN_SUCCESS 0
#define kMillisecondScale 1000000
void clock_timebase_info(mach_timebase_info_data_t *t);
void IODelay(unsigned us);
void assert_wait_timeout(event_t e, int interruptible, uint32_t ms, uint32_t scale);
void clear_wait(thread_t t, int result);
void thread_wakeup(event_t e);
void thread_block(void *continuation);
void *IOMallocData(size_t n);
int kernel_thread_start(void (*f)(void *, wait_result_t), void *a, thread_t *t);
void thread_deallocate(thread_t t);
thread_t current_thread(void);
void thread_set_thread_name(thread_t t, const char *name);
extern task_t kernel_task;

typedef uint32_t IOOptionBits;
enum {kIOMapAnywhere = 1, kIOMapInhibitCache = 2, kIODirectionInOut = 3, kIOMemoryKernelUserShared = 4};
void *hostWindow(uint64_t base);
struct IOMemoryMap {void *va; uintptr_t getVirtualAddress() {return (uintptr_t)va;}};
struct IODeviceMemory {
    uint64_t base;
    static IODeviceMemory *withRange(uint64_t b, uint64_t) {return new IODeviceMemory{b};}
    IOMemoryMap *map(int) {return new IOMemoryMap{hostWindow(base)};}
    void release() {delete this;}
};
struct IOBufferMemoryDescriptor {
    void *bytes;
    static IOBufferMemoryDescriptor *inTaskWithOptions(task_t, IOOptionBits, size_t n, size_t);
    void *getBytesNoCopy() {return bytes;}
    void retain() {}
    void release() {}
};
struct OSMetaClass {static void *preModLoad(const char *) {return &kernel_task;} static int postModLoad(void *) {return 0;}};
#endif
#endif
