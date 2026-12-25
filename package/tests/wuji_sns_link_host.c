// Host test of WujiSns.c as a whole: the real file, its real cores, the real router and page-table kit, against a played DSP. Time is
// simulated: whenever the sensor thread waits, milliseconds pass in which the audio thread's part runs (wuji_sns_service at the pace
// wuji_sns_idle_ms gives, messages delivered through the channel callbacks) and the DSP answers. The DSP reaches the buffer as the
// hardware does: stream 0x1005 through the SMR and S2CR we wrote, the bank's TTBR0 and our page tables.
//   T=$(mktemp -d); for h in sys/systm mach/mach_time kern/clock kern/thread vm/pmap vm/vm_kern vm/vm_kern_xnu arm/caches_internal \
//     pexpert/pexpert; do mkdir -p $T/${h%/*}; : > $T/$h.h; done
//   clang -std=gnu11 -Wall -Wextra -Werror -Wno-format -fsanitize=address,undefined -I$T -I<UniXNU kits/ArmSmmu4K> -o $T/t \
//     package/tests/wuji_sns_link_host.c <kits/ArmSmmu4K>/ArmSmmu4K{,Context,Program}.c -Ipackage && $T/t        (VERBOSE=1: the log)
// The two scenarios "looked at by another processor" once more with -fsanitize=thread alone and ONLY=50, ONLY=51.
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/param.h>
#include <sys/wait.h>
#include <ucontext.h>
#include <unistd.h>
#include "ArmSmmu4KStreams.h"

/* ---- the kernel, as far as WujiSns.c uses it ---- */
typedef uintptr_t vm_offset_t, vm_size_t, addr64_t;
typedef uint32_t ppnum_t;
typedef int wait_result_t, kern_return_t, boolean_t;
typedef const void *event_t;
typedef void *thread_t, *pmap_t;
#define THREAD_NULL 0
#define THREAD_UNINT 0
#define THREAD_AWAKENED 0
#define THREAD_CONTINUE_NULL 0
#define KERN_SUCCESS 0
#define NSEC_PER_MSEC 1000000
#undef PAGE_SIZE
#undef PAGE_MASK
#define PAGE_SIZE 4096
#define PAGE_MASK 4095
#define TRUE 1
#define KMA_DATA 0
#define KMA_ZERO 0
#define KMA_PERMANENT 0
#define VM_KERN_MEMORY_IOKIT 0
#define VM_WIMG_IO 0
#define VM_WIMG_WCOMB 0
#define ptoa_64(x) ((uint64_t)(x) << 12)
#define atop_64(x) ((uint64_t)(x) >> 12)
static pmap_t kernel_pmap;
static void *kernel_map;
static uint8_t gRegs[0x100000] __attribute__((aligned(4096))), gMemory[40][4096] __attribute__((aligned(4096)));
static unsigned gPages;
#define MEMORY_PA 0x8a0004000ull
static char gLog[1 << 20];
static size_t gLogged;
static uint64_t gNow = 45000;                                    /* ms since boot */
static uint64_t mach_absolute_time(void) {return gNow * 1000000;}
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = t;}
static __attribute__((format(printf, 1, 2))) void simLog(const char *format, ...)
{
    va_list ap;
    va_start(ap, format);
    const size_t at = gLogged;
    gLogged += (size_t)vsnprintf(gLog + gLogged, sizeof gLog - gLogged, format, ap);
    va_end(ap);
    assert(gLogged < sizeof gLog);
    if (getenv("VERBOSE")) printf("%7.3f %s", (double)gNow / 1000, gLog + at);
}
#define WUJI_LOG_H
#define WUJI_LOG(...) simLog(__VA_ARGS__)
static void *IOMallocZero(size_t n) {return calloc(1, n);}
static void *IOMallocZeroData(size_t n) {return calloc(1, n);}
static void *IOMallocData(size_t n) {return malloc(n);}
static unsigned gFreed;
static void IOFree(void *p, size_t n) {(void)n; ++gFreed; free(p);}
static void IOFreeData(void *p, size_t n) {(void)n; free(p);}
static bool gOff;
static int PE_parse_boot_argn(const char *name, void *value, int size) {(void)size; assert(!strcmp(name, "wuji-f")); *(uint32_t *)value = gOff ? 4 : 0x44; return 1;}
static void (*gThread)(void *, wait_result_t);
static void (*gStarting)(void);
static bool gNoThread;
static kern_return_t kernel_thread_start(void (*f)(void *, wait_result_t), void *a, thread_t *t) {(void)a; (void)t; gThread = f; if (gStarting) gStarting(); return gNoThread;}
static void thread_deallocate(thread_t t) {(void)t;}
static thread_t current_thread(void) {return 0;}
static void thread_set_thread_name(thread_t t, const char *n) {(void)t; (void)n;}
static uint32_t gWait;
static bool gWoken;
static void assert_wait_timeout(event_t e, int i, uint32_t ms, uint32_t scale) {(void)e; (void)i; (void)scale; gWait = ms; gWoken = false;}
static void clear_wait(thread_t t, int r) {(void)t; (void)r;}
static void thread_wakeup(event_t e) {(void)e; gWoken = true;}
static void tickMs(void);
static uint32_t gBlocks;
static void thread_block(void *c) {(void)c; ++gBlocks; while (gWait-- && !gWoken) tickMs();}
static ucontext_t gThreadContext, gCaller;                       /* wuji_sns_sleep's caller waits beside the sensor thread */
static uint64_t gCallerAt;
static void IOSleep(unsigned ms) {gCallerAt = gNow + ms; swapcontext(&gCaller, &gThreadContext);}
extern volatile uint32_t wuji_sleep_hold;
volatile uint32_t wuji_sleep_hold;
static bool gDark;                                               /* the screen, kern.wuji_idle, and WujiDisplayStandby.cpp's answer */
static int32_t gSwitch = 54;
bool wuji_dark(int32_t bit);
bool wuji_dark(int32_t bit) {assert(bit == 32); return gDark && gSwitch & bit;}
static kern_return_t kmem_alloc_contig(void *map, vm_offset_t *va, vm_size_t bytes, vm_offset_t mask, ppnum_t a, ppnum_t b, int f, int tag)
{
    (void)map; (void)mask; (void)a; (void)b; (void)f; (void)tag;
    assert(gPages + bytes / 4096 <= 40);
    *va = (vm_offset_t)gMemory[gPages];
    gPages += (unsigned)(bytes / 4096);
    return KERN_SUCCESS;
}
static void clean_dcache64(addr64_t a, unsigned n, int p) {(void)a; (void)n; (void)p;}
static void flush_dcache64(addr64_t a, unsigned n, int p) {(void)a; (void)n; (void)p;}

/* ---- the SMMU: memory, except that writing the FSR clears it, and what a scenario breaks ---- */
#define REG(at) (*(volatile uint32_t *)(gRegs + (at)))
enum {CB = 0x80000 + 78 * 0x1000};
static unsigned gStores;
static bool gAttachBroken, gArmed;                               /* the second SMR does not take: from then on gDeaf ignores what it names */
static struct {uint32_t at, value;} gDeaf;                       /* this value written there has no effect */
static bool gSyncHangs;
static void store32(vm_offset_t va, uint32_t v)
{
    const uint32_t at = (uint32_t)(va - (vm_offset_t)gRegs);
    assert(at < sizeof gRegs);
    ++gStores;
    if (gAttachBroken && v == 0x80201045) {gArmed = true; return;}
    if (gArmed && gDeaf.at == at && gDeaf.value == v) return;
    if (at >= 0x80000 && (at & 0xfff) == 0x58) v = 0;
    if (gArmed && gSyncHangs && at == CB + 0x7f0) REG(CB + 0x7f4) = 1;
    REG(at) = v;
}
static void store64(vm_offset_t va, uint64_t v) {++gStores; *(uint64_t *)va = v;}
#define WUJI_SNS_HOST_TEST
static uint32_t gIdr1 = 0x60000051, gScr0 = 0x2b0406, gGfsr;      /* the tablet's */
static void resetSmmu(void)
{
    static const uint32_t smr[] = {0x80000060, 0x80000540, 0x80000800, 0x800000b6, 0x800000a3, 0x80000040, 0x800000c0, 0x80000536, 0x80000523, 0x80001401, 0x80801001, 0x80201041};
    static const uint32_t s2cr[] = {0, 1, 2, 3, 3, 4, 5, 3, 3, 79, 3, 3};
    REG(0) = gScr0; REG(0x48) = gGfsr;
    REG(0x20) = 0x4c017e7a; REG(0x24) = gIdr1; REG(0x28) = 0x5211;
    for (unsigned i = 0; i < 12; ++i) {REG(0x800 + 4 * i) = smr[i]; REG(0xc00 + 4 * i) = s2cr[i];}
    REG(0xc00 + 4 * 12) = REG(0xc00 + 4 * 13) = 0x10007;         /* what a free slot's S2CR held */
    REG(0x80000 + 79 * 0x1000) = 1; *(uint64_t *)(gRegs + 0x80000 + 79 * 0x1000 + 0x20) = 1ull << 48;   /* Wi-Fi's bank, ASID 1 */
}
static vm_offset_t ml_io_map_unmappable(vm_offset_t pa, vm_size_t n, unsigned a) {(void)a; assert(pa == 0x15000000 && n == sizeof gRegs); return (vm_offset_t)gRegs;}
static void pmap_set_cache_attributes(ppnum_t p, unsigned a) {(void)p; (void)a;}
static ppnum_t pmap_find_phys(pmap_t p, addr64_t va)
{
    (void)p;
    return (ppnum_t)((va == (addr64_t)gRegs ? 0x15000000 : MEMORY_PA + (va - (addr64_t)gMemory)) >> 12);
}
static bool sm8850_apps_smmu_lock(void) {return true;}
static void sm8850_apps_smmu_unlock(void) {}

/* ---- WujiAudioPas.c, QcomGlink.c ---- */
static uint8_t gRegistry[4096];
static uint32_t gRegistryBytes;                                  /* 0: the file is not there */
static int wuji_audio_file(const char *dir, const char *name, uint8_t **data, size_t *size)
{
    assert(!strcmp(dir, "sensors") && !strcmp(name, "sensors_registry.bin"));
    if (!gRegistryBytes) return ENOENT;
    *data = malloc(gRegistryBytes);
    memcpy(*data, gRegistry, gRegistryBytes);
    *size = gRegistryBytes;
    return 0;
}
static void wuji_audio_file_free(uint8_t *data, size_t size) {(void)size; free(data);}
/* The barriers go: "volatile" as a qualifier is never followed by a parenthesis. */
#define __asm__
#define volatile(...)
#include "../WujiSnsCore.h"
static void popped(WsnRing *r);
#define wsn_ring_pop popped
#include "../WujiSns.c"
#undef wsn_ring_pop
#include "../WujiSensorsCore.c"
#undef volatile
#define le16 q_le16
#define le32 q_le32
#define put16 q_put16
#define put32 q_put32
#include "../QcomQrtr.c"
#undef le16
#undef le32
#undef put16
#undef put32
#include "../WujiSnsCore.c"
#include "../WujiSensors.c"

static bool gWatch;                                              /* whoever asks right now hears that it is not still */
static void popped(WsnRing *r)
{
    extern void sendsCounted(void);
    wsn_ring_pop(r);
    sendsCounted();
    if (gWatch && r == &gL->rx) assert(!settled(gL));
}

/* ---- the DSP ---- */
static struct {
    /* the script */
    bool deaf, noListener, longRequest, silent, late, never;     /* late: knows the sensor without a registry; never: not at all */
    uint32_t wantAttach;                                         /* attach's result */
    uint32_t hold;                                               /* this request, counted from 1, does not come by itself */
    uint32_t handle[2];                                          /* what opening the old listener and listener1 gives, 0x55 when 0 */
    bool zeroHandle, unsentNext, noIntent;                       /* noIntent: the DSP takes no message */
    uint32_t slow;                                               /* ms until the next piece of a long request comes */
    int stopSays;                                                /* the answer to a stream's stop: the error, -1 none */
    /* what happened */
    uint32_t attaches, early, answersLeft, requests, lookups, streams, stops, listener1, bytes;
    bool registered, initialized, waiting;
    uint32_t nextOut, nextIn;                                    /* IOVAs of next2's outputs */
    uint64_t nextContext;
    uint8_t fread[2000];
} gDsp;
static QcomGlinkChannel gChannels[2];
static struct {uint8_t data[4096]; uint32_t length, channel; uint64_t at;} gInbox[64];
static unsigned gInHead, gInTail, gAsked;                         /* gAsked: delivered up to here, the DSP's last request has reached us */
static uint64_t gGoneAt, gFaultAt, gSampleAt, gAudioAt, gEnd;
/* Its light sensor: found gFindMs after it was asked for and said once more gAgainMs later, as often as not when all is off; a sample at once and with every change. */
static uint32_t gFindMs = 30, gAgainMs = 300, gLuxStreams;
static uint64_t gLuxFoundAt[2], gLuxAt;
static struct {uint64_t at; int command;} gCommands[4];
static void (*gHook)(void);
static uint32_t gMinIdle = 1000, gMaxIdle, gRefused;             /* sends refused for good */
void sendsCounted(void);
void sendsCounted(void) {assert(gL->send_failed == gRefused);}   /* before an empty ring can be seen */
static bool gNoSound;                                            /* the audio thread ends before it serves */

static void deliver(uint32_t channel, const void *data, uint32_t length, uint32_t delay)
{
    const unsigned i = gInTail++ % 64;
    assert(gInTail - gInHead <= 64 && length <= 4096);
    memcpy(gInbox[i].data, data, length);
    gInbox[i].length = length; gInbox[i].channel = channel; gInbox[i].at = gNow + delay;
}
/* The hardware's way from a DSP address to memory. */
static uint8_t *reach(uint64_t address, uint32_t length)
{
    const uint32_t iova = (uint32_t)address;
    assert(address >> 56 == 5 && !(address >> 32 & 0xffffff) && length <= 65536);
    unsigned bank = 0, hits = 0;
    for (unsigned i = 0; i < 122; ++i) {
        const uint32_t smr = REG(0x800 + 4 * i);
        if (smr >> 31 && !((smr ^ 0x1005) & ~(smr >> 16) & 0x7fff)) {bank = REG(0xc00 + 4 * i) & 255; ++hits;}
    }
    assert(hits == 1 && bank == 78 && REG(0x80000 + bank * 0x1000) & 1 && !(REG(0x80000 + bank * 0x1000) & 64));
    const uint64_t ttbr = *(uint64_t *)(gRegs + 0x80000 + bank * 0x1000 + 0x20);
    assert(ttbr >> 48 == 2);                                     /* ASID 1 is Wi-Fi's */
    uint8_t *first = 0;
    for (uint64_t at = iova & ~4095u; at < (uint64_t)iova + length; at += 4096) {
        uint64_t table = ttbr & 0xfffffffff000ull;
        for (int shift = 30; shift >= 12; shift -= 9) {
            assert(table >= MEMORY_PA && table < MEMORY_PA + sizeof gMemory);
            table = ((uint64_t *)((uint8_t *)gMemory + (table - MEMORY_PA)))[at >> shift & (shift == 30 ? 3 : 511)];
            assert((table & 3) == 3);
            table &= 0xfffffffff000ull;
        }
        uint8_t *p = (uint8_t *)gMemory + (table - MEMORY_PA) + (at < iova ? iova & 4095 : 0);
        if (!first) first = p;
    }
    return first;
}
static void answer(uint64_t context, int32_t rv, uint32_t delay)
{
    uint8_t m[24] = {0};
    wr64(m, context); wr32(m + 8, (uint32_t)rv); wr32(m + 20, 2);
    wr32(m + 12, 1);
    deliver(1, m, 24, delay);                                    /* the early wake-up first */
    gDsp.early++;
    wr32(m + 12, 0);
    deliver(1, m, 24, delay + 1);
}
/* The next request to us through next2's outputs. */
static uint32_t put(uint8_t *b, uint32_t at, const void *p, uint32_t n)
{
    wr32(b + at, n); at += 4;
    if (n) {at = (at + 7) & ~7u; memcpy(b + at, p, n); at += n;}
    return at;
}
static uint8_t gRequest[65536];
static void request(void)
{
    if (!gDsp.waiting || (gDsp.hold && gDsp.requests + 1 == gDsp.hold)) return;
    uint8_t *b = gRequest;
    uint32_t handle = 1, sc, at = 0;
    const char dir[] = "/mnt/vendor/persist/sensors/registry/registry", file[] = "/mnt/vendor/persist/sensors/registry/registry/sns_x";
    memset(b, 0, sizeof gRequest);
    if (gDsp.requests == 0) {
        const uint32_t w[2] = {9, 256}, out[2] = {8, 256};
        at = put(b, put(b, 0, w, 8), "apps_std", 9); memcpy(b + at, out, 8); at += 8;
        handle = 0; sc = 0x00020200;
    } else if (gDsp.requests == 1) {
        const uint32_t w[2] = {31, sizeof dir};
        at = put(b, put(b, 0, w, 8), dir, sizeof dir); wr32(b + at, 96); at += 4;
        sc = 0x1f020100;
    } else if (gDsp.requests == 2) {
        const uint32_t w[4] = {gDsp.longRequest ? 30000 : 1, 1, sizeof file, 2};
        static const char env[30000];
        at = put(b, put(b, put(b, put(b, put(b, 0, w, 16), env, w[0]), "", 1), file, sizeof file), "r", 2); wr32(b + at, 4); at += 4;
        sc = 0x13050100;
    } else if (gDsp.requests == 3) {
        const uint32_t w[2] = {1, 2000}, out[2] = {8, 2000};
        at = put(b, 0, w, 8); memcpy(b + at, out, 8); at += 8;
        sc = 0x04010200;
    } else if (gDsp.requests == 4) {
        const uint32_t w = 1;
        at = put(b, 0, &w, 4);
        sc = 0x03010000;
    } else {
        return;                                                  /* nothing more to ask: next2 stays unanswered */
    }
    gDsp.bytes = at;
    const uint32_t out[4] = {0x700 + gDsp.requests, handle, sc, at};
    memcpy(reach(WSN_RPC_DSP(gDsp.nextOut), 16), out, 16);
    memcpy(reach(WSN_RPC_DSP(gDsp.nextIn), 16384), b, at < 16384 ? at : 16384);
    gDsp.requests++;
    gDsp.waiting = false;
    answer(gDsp.nextContext, 0, 1);
    gAsked = gInTail;
}
static void checkReply(uint32_t context, uint32_t result, const uint8_t *r, uint32_t n)
{
    if (!context) {assert(result == UINT32_MAX && !n); return;}
    if (context == 0x700) assert(!result && n == 24 + 256 && rd32(r + 8) == 1);
    if (context == 0x701) assert(!result && n == 104 && rd32(r + 8 + 24) == 040555);
    if (context == 0x702) assert(!result && n == 12 && rd32(r + 8) == 1);
    if (context == 0x703) assert(!result && n == 24 + 2000 && rd32(r + 8) == 1500 && rd32(r + 12) == 1 && r[24] == 'x' && r[24 + 1499] == 'x' && !r[24 + 1500]);
    if (context == 0x704) assert(!result && !n);
}
static void rpcMessage(const uint8_t *m, uint32_t length)
{
    assert(length == 40 && gDsp.early < 100000);
    const uint64_t context = rd64(m + 8), base = rd64(m + 24), used = rd64(m + 32);
    const uint32_t handle = rd32(m + 16), sc = rd32(m + 20), method = sc >> 24, nin = sc >> 16 & 255, n = nin + (sc >> 8 & 255);
    assert((context & 0xff) == 2 && used >= 4096 && !(used & 4095) && !(base & 4095));
    if (gDsp.deaf) return;
    const uint8_t *meta = reach(base, (uint32_t)used);
    uint64_t arg[8], len[8];
    for (uint32_t i = 0; i < n; ++i) {
        arg[i] = rd64(meta + 16 * i); len[i] = rd64(meta + 16 * i + 8);
        if (!len[i]) continue;
        assert(arg[i] >= (uint32_t)base + 4096 && arg[i] + len[i] <= (uint32_t)base + used);
        assert(rd64(meta + 24 * n + 16 * i) == (5ull << 56 | (arg[i] & ~4095ull)) && rd32(meta + 16 * n + 8 * i) == 1);
    }
#define IN(i) reach(WSN_RPC_DSP(arg[i]), (uint32_t)len[i])
    if (handle == 1) {                                           /* INIT_ATTACH */
        assert(sc == 0x00010000 && !rd32(m) && len[0] == 4);
        gDsp.attaches++;
        answer(context, (int32_t)gDsp.wantAttach, 3);
        if (!gDsp.wantAttach) {
            const uint32_t p[13] = {1, 4, 5, QCOM_QRTR_PORT_CTRL, 0, 20, 1, QCOM_QRTR_PORT_CTRL, 4, 400, 1, 5, 77};
            deliver(0, p, sizeof p, 300);
        }
        return;
    }
    assert(gDsp.attaches && rd32(m) == 1);
    if ((handle == 0 || handle == 8) && method == (handle ? 2u : 0u)) {
        const char *name = (const char *)IN(1);
        assert(sc == (handle ? 0x02020200u : 0x00020200u) && rd32(IN(0)) == len[1] && rd32(IN(0) + 4) == len[3] && !name[len[1] - 1]);
        assert(!strcmp(name, handle ? kListener1 : kListener));
        const bool ok = handle == 8 || !gDsp.noListener;
        const uint32_t h = gDsp.zeroHandle ? 0 : gDsp.handle[handle == 8] ? gDsp.handle[handle == 8] : 0x55;
        wr32(IN(2), ok ? h : 0); wr32(IN(2) + 4, ok ? 0 : 0x80000001);
        answer(context, 0, 2);
        return;
    }
    if (handle == 0x55) {assert(sc == (gDsp.listener1 ? 0x02000000u : 0)); gDsp.registered = true; answer(context, 0, 2); return;}
    if (handle == 7) gDsp.listener1 = 1;
    assert(handle == (gDsp.listener1 ? 7u : 3u));
    const uint32_t shift = gDsp.listener1 ? 2 : 0;
    if (method == 3 + shift) {assert(!n); gDsp.initialized = true; answer(context, 0, 2); return;}
    if (method == 5 + shift) {                                   /* get_in_bufs2(context, offset, length) */
        const uint32_t offset = rd32(IN(0) + 4), want = rd32(IN(0) + 8);
        assert(nin == 1 && n == 3 && len[2] == want && offset + want <= gDsp.bytes);
        wr32(IN(1), gDsp.bytes);
        memcpy(IN(2), gRequest + offset, want);
        answer(context, 0, gDsp.slow ? gDsp.slow : 2); gDsp.slow = 0;
        return;
    }
    assert(method == 4 + shift && nin == 2 && n == 4 && len[0] == 16 && len[2] == 16 && len[3] == 16384 && rd32(IN(0) + 12) == 16384);
    assert(gDsp.registered && gDsp.initialized && !gDsp.waiting);
    checkReply(rd32(IN(0)), rd32(IN(0) + 4), len[1] ? IN(1) : 0, rd32(IN(0) + 8));
    assert(len[1] == rd32(IN(0) + 8));
    gDsp.nextOut = (uint32_t)arg[2]; gDsp.nextIn = (uint32_t)arg[3]; gDsp.nextContext = context;
    gDsp.waiting = true;
    request();
}
static uint32_t field(uint8_t *p, uint32_t at, uint8_t key, const void *d, uint32_t n) {p[at++] = key; if ((key & 7) == 2) p[at++] = (uint8_t)n; memcpy(p + at, d, n); return at + n;}
static void indication(const uint64_t suid[2], uint32_t id, const uint8_t *payload, uint32_t length)
{
    uint8_t s[18], e[128], m[200], q[300];
    const uint64_t time = 1;
    uint32_t n = field(s, field(s, 0, 0x09, &suid[0], 8), 0x11, &suid[1], 8), k = field(e, 0, 0x0d, &id, 4);
    k = field(e, k, 0x11, &time, 8); k = field(e, k, 0x1a, payload, length);
    n = field(m, field(m, 0, 0x0a, s, n), 0x12, e, k);
    const uint32_t h[8] = {1, 1, 5, 77, 0, n + 12, 1, SensorPort};
    const uint8_t qmi[12] = {4, 0, 0, 0x21, 0, (uint8_t)(n + 5), 0, 2, (uint8_t)(n + 2), 0, (uint8_t)n, 0};
    memcpy(q, h, 32); memcpy(q + 32, qmi, 12); memcpy(q + 44, m, n);
    deliver(0, q, (44 + n + 3) & ~3u, 2);
}
static const uint64_t kFinder[2] = {WSN_SUID_LOOKUP_WORD, WSN_SUID_LOOKUP_WORD}, kImu[2] = {0x1111, 0x2222}, kLux[2] = {0x3333, 0x4444};
static void found(const char *type, const uint64_t suid[2])
{
    uint8_t p[40], s[18];
    const uint32_t n = field(s, field(s, 0, 0x09, &suid[0], 8), 0x11, &suid[1], 8);
    indication(kFinder, WSN_MSGID_SUID_EVENT, p, field(p, field(p, 0, 0x0a, type, (uint32_t)strlen(type)), 0x12, s, n));
}
static void routerMessage(const uint8_t *m, uint32_t length)
{
    const uint32_t type = rd32(m + 4);
    if (type == 2) {const uint32_t p[13] = {1, 2, 5, QCOM_QRTR_PORT_CTRL, 0, 20, 1, QCOM_QRTR_PORT_CTRL, 2}; deliver(0, p, sizeof p, 1);}
    if (type != 1) return;
    assert(rd32(m + 24) == 5 && rd32(m + 28) == 77 && rd32(m + 12) == SensorPort && length > 60);
    const uint8_t *q = m + 32;
    bool find = false, stop = false, light = false, lux = false;
    for (uint32_t i = 0; i + 5 <= length - 32; ++i) {
        stop |= q[i] == 0x15 && rd32(q + i + 1) == WSN_MSGID_CLIENT_DISABLE; lux |= rd32(q + i) == kLux[0];
        find |= !memcmp(q + i, "accel", 5); light |= !memcmp(q + i, "ambient_light", 5);
    }
    if (stop) {
        gDsp.stops += !lux;
        if (gDsp.stopSays >= 0) {
            uint32_t p[12] = {1, 1, 5, 77, 0, 14, 1, SensorPort};
            const uint8_t r[14] = {2, q[1], q[2], 0x20, 0, 7, 0, 2, 4, 0, (uint8_t)(gDsp.stopSays != 0), 0, (uint8_t)gDsp.stopSays, 0};
            memcpy(p + 8, r, 14);
            deliver(0, p, sizeof p, 30);
        }
        if (!gDsp.stopSays) *(lux ? &gLuxAt : &gSampleAt) = 0;
        return;
    }
    if (lux) {gLuxStreams++; gLuxAt = gNow + 5; return;}
    if (light) {if (gDsp.requests >= 5 || gDsp.late) {gLuxFoundAt[0] = gNow + gFindMs; gLuxFoundAt[1] = gNow + gFindMs + gAgainMs;} return;}
    if (!find) {gDsp.streams++; gSampleAt = gNow + 100; return;}
    gDsp.lookups++;
    if (gDsp.never || (gDsp.requests < 5 && !gDsp.late)) return;                 /* it does not know the sensor before it has read the registry */
    found("accel", kImu);
}
static QcomGlinkClient gClients[2];
static void *gContexts[2];
QcomGlinkChannel *qcom_glink_channel(QcomGlink *g, const char *name, uint32_t size, uint32_t count, uint8_t *storage, const QcomGlinkClient *client, void *context, int open_now)
{
    (void)g;
    const unsigned i = !strcmp(name, "IPCRTR") ? 0 : 1;
    assert(!open_now && size && count && count <= QCOM_GLINK_MAX_LOCAL_INTENTS && (i || !strcmp(name, "IPCRTR")));
    storage[size * count - 1] = 0;
    strcpy(gChannels[i].name, name);
    gClients[i] = *client; gContexts[i] = context;
    return &gChannels[i];
}
int qcom_glink_send(QcomGlink *g, QcomGlinkChannel *c, const void *data, uint32_t length)
{
    static unsigned n;
    (void)g;
    if (++n % 3 == 0 || gDsp.noIntent) return QcomGlinkAgain;                     /* no intent just now */
    const bool router = c == &gChannels[0];
    if (!router && gDsp.unsentNext && rd32((const uint8_t *)data + 16) == 3 && rd32((const uint8_t *)data + 20) >> 24 == 4) {gRefused++; return QcomGlinkNotOpen;}
    uint8_t exact[512];
    memcpy(exact, data, length);
    if (router) routerMessage(exact, length); else rpcMessage(exact, length);
    return QcomGlinkOk;
}

/* ---- one millisecond ---- */
static jmp_buf gDone;
static QcomGlink gGlink;
static bool gAudioWake;
void wuji_audio_wake(void) {gAudioWake = true;}
static void tickMs(void)
{
    if (++gNow >= gEnd) longjmp(gDone, 1);
    if (gHook) gHook();
    if (gCallerAt && gNow >= gCallerAt) {gCallerAt = 0; swapcontext(&gThreadContext, &gCaller);}
    for (unsigned i = 0; i < 4; ++i) if (gCommands[i].at == gNow) assert(!wuji_sns_command(gCommands[i].command));
    if (gFaultAt == gNow) {REG(0x80000 + 78 * 0x1000 + 0x58) = 2; REG(0x80000 + 78 * 0x1000 + 0x60) = 0xdead000;}
    if (gSampleAt && gNow >= gSampleAt) {
        gSampleAt = gNow + 100;
        const float v[3] = {9.8f, 0.1f, 0.2f};
        uint8_t p[14] = {0x0a, 12};
        memcpy(p + 2, v, 12);
        if (!gDsp.silent) indication(kImu, WSN_MSGID_STD_SENSOR_EVENT, p, 14);
    }
    for (unsigned i = 0; i < 2; ++i) if (gLuxFoundAt[i] && gNow >= gLuxFoundAt[i]) {gLuxFoundAt[i] = 0; found("ambient_light", kLux);}
    if (gLuxAt && gNow >= gLuxAt) {
        gLuxAt = gNow + 700;
        const uint8_t p[6] = {0x0a, 4, 0, 0, 0xc8, 0x42};        /* 100 lux */
        indication(kLux, WSN_MSGID_STD_SENSOR_EVENT, p, 6);
    }
    if (!gL->dead && wuji_sensors_quieted() && (wuji_sensors_resting() || gL->asleep == Still)) assert(!gLuxAt);   /* off is off, for the light sensor too */
    const uint32_t idle = wuji_sns_idle_ms();
    if (gNow < gAudioAt && !gAudioWake) return;
    gAudioWake = false;
    gAudioAt = gNow + idle;
    if (idle < gMinIdle) gMinIdle = idle;
    gMaxIdle = idle;
    const unsigned end = gInTail;
    for (unsigned k = gInHead; k != end; ++k) {                  /* the poll: messages that are due, in order */
        if (gInbox[k % 64].at > gNow) break;
        gInHead = k + 1;
        gClients[gInbox[k % 64].channel].receive(gContexts[gInbox[k % 64].channel], &gChannels[gInbox[k % 64].channel], gInbox[k % 64].data, gInbox[k % 64].length);
    }
    wuji_sns_service(&gGlink, gGoneAt && gNow >= gGoneAt);
}

static void pack(void)
{
    static const char *const names[] = {"sensors/registry/sns_x", "sensors/sns_reg_config"};
    memcpy(gRegistry, "OPDSNSR2", 8);
    wr32(gRegistry + 8, 2); wr32(gRegistry + 12, 16 + 256 + 1500 + 4);
    for (unsigned i = 0; i < 2; ++i) {
        memcpy(gRegistry + 16 + 128 * i, names[i], strlen(names[i]));
        wr32(gRegistry + 16 + 128 * i + 120, i ? 272 + 1500 : 272); wr32(gRegistry + 16 + 128 * i + 124, i ? 4 : 1500);
    }
    memset(gRegistry + 272, 'x', 1500);
    gRegistryBytes = 16 + 256 + 1500 + 4;
}
static int step(void) {int s = 99; assert(!wuji_sns_step(&s)); return s;}
static int said(const char *text) {int n = 0; for (const char *p = gLog; (p = strstr(p, text)); ++p) ++n; return n;}
static void play(uint32_t ms)
{
    resetSmmu();
    gEnd = gNow + ms;
    assert(!wuji_sns_channels(&gGlink) && gThread);
    for (unsigned i = 0; i < 2; ++i) {gChannels[i].up = 1; gClients[i].state(gContexts[i], &gChannels[i], 1);}
    if (!gNoSound) wuji_sns_serving();
    if (!setjmp(gDone)) gThread(0, 0);
}
static void screen(bool dark) {gDark = dark; wuji_sns_look();}
static int smrFree(void) {for (unsigned i = 12; i < 122; ++i) if (REG(0x800 + 4 * i) >> 31) return 0; return !(REG(0x80000 + 78 * 0x1000) & 1);}

/* ---- the scenarios, each in its own process ---- */
static void normal(void)
{
    pack(); play(8000);
    assert(step() == 12 && wuji_sensors_degrees() == 270 && wuji_sensors_accel[0] == 9800);
    assert(gDsp.attaches == 1 && gDsp.requests == 5 && gDsp.streams == 1 && gDsp.lookups == 1 && !gL->late && gL->early == gDsp.early && !gL->poisoned);
    assert(gMinIdle == 2 && gMaxIdle == 20 && !gDsp.listener1 && said("sns: smmu bank 78 slots 12 13 asid 2") == 1);
    /* every step has its line */
    const char *const lines[] = {"sns: channel IPCRTR up 1", "sns: channel fastrpcglink-apps-dsp up 1", "sns: qrtr node 5 hello", "sns: registry 2 files",
                                 "sns: attach to the sensors domain, try 1: rv 0", "sns: service 400 at 5:77", "sns: listener ready", "sns: fopen ok",
                                 "sns: accel SUID", "sns: first accel sample", "sns: orientation 270 degrees"};
    for (unsigned i = 0; i < sizeof lines / sizeof lines[0]; ++i) if (said(lines[i]) != 1) {printf("missing: %s\n", lines[i]); abort();}
}
static void listener1(void)
{
    gDsp.noListener = true; pack(); play(8000);
    assert(step() == 12 && gDsp.listener1 && said("trying adsp_listener1") == 1);
}
static void longRequest(void)
{
    gDsp.longRequest = true; pack(); play(8000);
    assert(step() == 12 && gDsp.bytes < 100 && said("requests 5"));
}
static void cureHook(void) {if (gNow == 45000 + 29000) gDsp.deaf = false;}
static void deafThenRetry(void)
{
    gDsp.deaf = true; pack();
    gHook = cureHook;
    gCommands[0].at = gNow + 30000; gCommands[0].command = 1;
    play(40000);
    assert(said("no answer from the DSP to handle 1 method 0") == 3 && gL->poisoned == 7 && said("sns: command 1 at step -7") == 1);
    assert(step() == 12 && wuji_sensors_degrees() == 270);
}
static void refusedAttach(void)
{
    gDsp.wantAttach = 0x3e; pack(); play(8000);
    assert(step() == -7 && gDsp.attaches == 3 && !gL->poisoned && wuji_sensors_degrees() == -1);
}
static void fileComesHook(void) {if (gNow == 45000 + 4000) pack();}
static void noRegistry(void)
{
    gHook = fileComesHook;
    gCommands[0].at = gNow + 3000; gCommands[0].command = 1;     /* still not there */
    gCommands[1].at = gNow + 5000; gCommands[1].command = 1;
    play(15000);
    assert(said("not read: error 2") == 2 && step() == 12 && gMaxIdle == 20 && gMinIdle == 2);
}
static void noRegistryLeft(void)
{
    play(5000);
    assert(step() == -5 && smrFree() && !gPages && !gDsp.attaches && !gStores);   /* neither hardware nor memory touched */
    assert(gMaxIdle == 250);                                     /* the link is not polled 50 times a second for nothing */
}
static void skipRegistry(void)
{
    gDsp.late = true;
    gCommands[0].at = gNow + 2000; gCommands[0].command = 2;
    const uint32_t p[13] = {1, 4, 5, QCOM_QRTR_PORT_CTRL, 0, 20, 1, QCOM_QRTR_PORT_CTRL, 4, 400, 1, 5, 77};
    deliver(0, p, sizeof p, 500);
    play(8000);
    assert(!gDsp.attaches && gDsp.streams == 1 && wuji_sensors_degrees() == 270);
}
static void smmuRefused(void)
{
    gIdr1 = 0x60000002; pack();
    play(3000);
    assert(step() == -6 && smrFree() && !gDsp.attaches && !gStores);
}
static void streamTaken(void)
{
    pack(); REG(0x800 + 4 * 30) = 0x80001045; REG(0xc00 + 4 * 30) = 3;
    play(3000);
    assert(step() == -6 && REG(0x800 + 4 * 30) == 0x80001045 && REG(0xc00 + 4 * 30) == 3 && !gDsp.attaches && said("plan -1") == 1 && !gStores);
}
static void dspDies(void)
{
    pack(); gGoneAt = gNow + 7000; play(9000);
    assert(step() == -12 && wuji_sensors_degrees() == -1 && wuji_sns_idle_ms() == 250 && said("sns: stopped for this boot") == 1);
    assert(wuji_sns_command(1) == ENXIO && wuji_sensors_accel[3] > 10);
}
static void dspDiesInCall(void)
{
    gDsp.deaf = true; pack(); gGoneAt = gNow + 1000; play(3000);
    assert(gL->dead && step() < 0 && gNow < 45000 + 1200);       /* at once, not after the call's 5 s */
}
static void smmuFaults(void)
{
    pack(); gFaultAt = gNow + 7000; play(12000);
    assert(gL->dead && wuji_sensors_degrees() == -1 && said("sns: smmu fault: fsr 0x2 far 0xdead000") == 1 && wuji_sns_idle_ms() == 250);
}
static void scr0Off(void) {gScr0 = 0x2b0407; pack(); play(3000); assert(step() == -6 && !gStores && !gDsp.attaches && said("scr0 0x2b0407") == 1);}
static void scr0Bypass(void) {gScr0 = 0x2b0006; pack(); play(3000); assert(step() == -6 && !gStores && !gDsp.attaches);}
static void newsHook(void) {if (gNow == 45000 + 7000) REG(0x48) = 0x80000002;}
static void globalFault(void)
{
    gGfsr = 2; gHook = newsHook; pack(); play(14000);
    assert(step() == 12 && wuji_sensors_degrees() == 270 && said("gfsr 0x80000002, was 0x2") == 1 && said("global fault status") == 1);
}
/* The second stream cannot be attached; then the way back, whole or with one step that does not take. */
static void takeBack(uint32_t at, uint32_t value)
{
    gAttachBroken = true; gDeaf.at = at; gDeaf.value = value;
    pack();
}
static void curedHook(void) {if (gNow == 45000 + 4000) gAttachBroken = gArmed = false;}
static void takenBack(void)
{
    takeBack(0, 0);
    gHook = curedHook;
    gCommands[0].at = gNow + 5000; gCommands[0].command = 1;
    play(12000);
    assert(said("checks 0x20") == 1 && said("sns: smmu taken back: sctlr 0") == 1 && said("sns: command 1 at step -6") == 1 && step() == 12);
}
static void takenBackLeft(void)
{
    takeBack(0, 0); play(4000);
    assert(step() == -6 && smrFree() && REG(0xc00 + 48) == 0x10007 && REG(0xc00 + 52) == 0x10007 && !gL->dead && !gDsp.attaches);
}
static void notTakenBack(const char *stage)
{
    play(4000);
    assert(gL->dead && step() == -6 && !gDsp.attaches && wuji_sns_command(1) == ENXIO && wuji_sns_idle_ms() == 250 && said(stage) == 1);
    assert(said("sns: stopped for this boot (the SMMU could not be taken back)") == 1);
}
static void faultNotTaken(void)
{
    takeBack(0xc00 + 48, 2u << 16);
    notTakenBack("stopped at 0x41 ");
    /* its match stays, its old S2CR is not written, and the bank goes on translating: the DSP reaches the buffer and nothing else */
    assert(REG(0xc00 + 48) == 78 && REG(0x800 + 48) == 0x80801005 && REG(CB) & 1 && REG(0xc00 + 52) == 0x10007 && !REG(0x800 + 52));
}
static void matchNotTaken(void)
{
    takeBack(0x800 + 48, 0);
    notTakenBack("stopped at 0x2 ");
    assert(REG(0xc00 + 48) == 2u << 16 && !REG(CB) && REG(0xc00 + 52) == 0x10007);
}
static void bankNotOff(void) {takeBack(CB, 0); notTakenBack("stopped at 0x10 "); assert(REG(CB) & 1 && REG(0xc00 + 48) == 0x10007);}
static void syncHangs(void) {takeBack(0, 0); gSyncHangs = true; notTakenBack("stopped at 0x20 "); assert(!REG(CB));}

/* next2 is out when a FastRPC message is lost: its pages stay, nothing is set up again. */
static void lost(const char *how)
{
    pack(); play(12000);
    assert(gL->dead && step() < 0 && wuji_sensors_degrees() == -1 && said(how) == 1 && said("sns: listener ready") == 1 && gDsp.attaches == 1);
    assert(wuji_sns_command(1) == ENXIO && gL->next_busy && said("stopped for this boot (a FastRPC message was lost") == 1);
}
static void fullHook(void)
{
    const uint8_t junk[512] = {0};
    if (gNow == 45000 + 7000) for (unsigned i = 0; i < 130; ++i) gClients[1].receive(gContexts[1], &gChannels[1], junk, sizeof junk);
}
static void ringFull(void) {gHook = fullHook; lost("message lost: 0x1 ");}
static void bounceHook(void)
{
    if (gNow == 45000 + 7000 || gNow == 45000 + 7001) gClients[1].state(gContexts[1], &gChannels[1], gNow == 45000 + 7001);
}
static void channelBounces(void) {gHook = bounceHook; lost("message lost: 0x2 ");}
static void nextUnsent(void) {gDsp.unsentNext = true; lost("message lost: 0x4 ");}

static void staticHandle(void)
{
    gDsp.handle[0] = 20; pack(); play(8000);
    assert(step() == 12 && gDsp.listener1 && said("handle 20 is none a DSP hands out") == 1);
}
static void zeroHandle(void)
{
    gDsp.zeroHandle = true; pack(); play(8000);
    assert(step() == -8 && !gDsp.registered && said("handle 0 is none") == 2);
}
static void soundFails(void)
{
    gNoSound = true; pack(); gGoneAt = gNow + 2000; play(9000);
    assert(gL->dead && gNow < 45000 + 2300 && !gStores && said("sns: stopped for this boot (the DSP or its link is gone, or the sound did not start)") == 1);
    /* WujiAudio.cpp cannot be built here: only that its thread says so on its way out */
    static char source[1 << 18];
    char path[1024];
    snprintf(path, sizeof path, "%.*s../WujiAudio.cpp", (int)(strrchr(__FILE__, '/') + 1 - __FILE__), __FILE__);
    FILE *f = fopen(path, "r");
    assert(f);
    source[fread(source, 1, sizeof source - 1, f)] = 0;
    fclose(f);
    char *body = strstr(source, "\nvoid audioThread("), *end = body ? strstr(body, "\n}\n") : 0;
    assert(end);
    *end = 0;
    const char *up = strstr(body, "\n    bringUp();");
    assert(up && strstr(up, "\n    if (g->sns) wuji_sns_service(&g->glink, 1);"));
}
static void silenceHook(void) {gDsp.silent = gNow > 45000 + 7000 && gNow < 45000 + 15000; if (gNow == 45000 + 13500) assert(wuji_sensors_degrees() == -1);}
static void samplesStop(void)
{
    pack(); gHook = silenceHook; play(20000);
    assert(step() == 12 && wuji_sensors_degrees() == 270 && said("sns: no samples for 5000 ms") >= 1 && gDsp.streams >= 2 && gDsp.attaches == 1);
}
/* The machine's sleep. The first lines of wuji_sns_sleep, whose caller waits; then wuji_sns_wake. */
static bool gStill;
static void sleepHook(void)
{
    if (gNow == 45000 + 7000) {
        gL->told = 0; gL->failed_before = gL->send_failed;
        __atomic_store_n(&gL->asleep, (uint32_t)Stop, __ATOMIC_RELEASE);
        wakeThread();
    }
    if (gNow == 45000 + 7999) {gL->still_at = (uint32_t)wuji_sensors_accel[3]; gL->still_work = gL->work;}
    if (gNow == 45000 + 8000) {gStill = wuji_sns_still(); assert(gDsp.stops == 1);}
    if (gNow == 45000 + 9000) {assert(gStill == wuji_sns_still() && gDsp.stops == 1 && gDsp.streams == 1); wuji_sns_wake(); assert(!wuji_sns_woke());}
    if (gNow == 45000 + 11000) assert(wuji_sns_woke() == 1);    /* by the wake itself, not by the 5 s without samples */
}
static void sleeps(void)
{
    pack(); gHook = sleepHook; play(20000);
    assert(gStill && step() == 12 && gDsp.streams == 2 && wuji_sensors_degrees() == 270 && wuji_sns_woke() == 1 && gDsp.attaches == 1);
}
static void sleepRefused(void)
{
    gDsp.stopSays = 3; pack(); gHook = sleepHook; play(20000);
    assert(!gStill && step() == 12 && wuji_sensors_degrees() == 270 && wuji_sns_woke() == 1);
}
static void sleepUnanswered(void) {gDsp.stopSays = -1; pack(); gHook = sleepHook; play(20000); assert(!gStill && wuji_sns_woke() == 1);}
/* The whole of wuji_sns_sleep. The router chatters on after the stop; then the DSP asks for a file, 30 KB of it to be fetched in pieces. */
static int gSlept = -1;
static uint64_t gSleptAt;
static void sleeper(void) {gSlept = wuji_sns_sleep(5000); gSleptAt = gNow; swapcontext(&gCaller, &gThreadContext);}
static void crossHook(void)
{
    static char stack[1 << 18];
    const uint64_t t = gNow - 45000;
    const uint32_t junk[8] = {1, 99, 5, 77};
    if (t == 8000) {
        gWatch = true;
        getcontext(&gCaller); gCaller.uc_stack.ss_sp = stack; gCaller.uc_stack.ss_size = sizeof stack;
        makecontext(&gCaller, sleeper, 0); gCallerAt = gNow;
    }
    if (t >= 8000 && t <= 9000 && t % 200 == 0) deliver(0, junk, sizeof junk, 0);
    if (t < 10000) return;
    if (t == 10000) assert(gSlept == 0 && gSleptAt >= 45000 + 9300 && gSleptAt < 45000 + 9400 && wuji_sns_still());
    if (t == 10001) {gDsp.hold = 0; gDsp.longRequest = true; request(); assert(!gDsp.waiting);}
    if (t > 10001 && gInHead >= gAsked && !gDsp.waiting) assert(!settled(gL) && !wuji_sns_still());
    if (t == 11000) {
        assert(gDsp.waiting && settled(gL) && !wuji_sns_still());            /* all is done, but it has come since */
        gL->still_work = gL->work; assert(wuji_sns_still());
        gL->send_failed++; assert(!settled(gL)); gL->send_failed--;
        gL->rpc_lost = LostUnsent; assert(!settled(gL)); gL->rpc_lost = 0;
        gL->next_done = 1; assert(!settled(gL)); gL->next_done = 0;
        gL->rx.tail += 8; assert(!settled(gL)); gL->rx.tail -= 8;
        assert(settled(gL)); gWatch = false; wuji_sns_wake();
    }
}
/* The DSP asks in the 300 quiet ms, and its request hangs for 1.5 s: nothing moves, and yet it is not quiet. */
static void stuckHook(void)
{
    static char stack[1 << 18];
    const uint64_t t = gNow - 45000;
    if (t == 8000) {
        getcontext(&gCaller); gCaller.uc_stack.ss_sp = stack; gCaller.uc_stack.ss_size = sizeof stack;
        makecontext(&gCaller, sleeper, 0); gCallerAt = gNow;
    }
    if (t == 8200) {assert(gL->asleep == Still && gSlept == -1); gDsp.hold = 0; gDsp.longRequest = true; gDsp.slow = 1500; request(); assert(!gDsp.waiting);}
    if (t == 9000) assert(gL->work & 1 && gSlept == -1);
    if (t > 8200 && !gDsp.waiting) assert(gSlept == -1);
    if (t == 11000) {assert(gSlept == 0 && gSleptAt >= 45000 + 10000 && wuji_sns_still()); wuji_sns_wake();}
}
static void sleepStuck(void)
{
    gDsp.hold = 3; gDsp.late = true; pack(); gHook = stuckHook; play(20000);
    assert(gSlept == 0 && gDsp.requests == 5 && step() == 12 && gDsp.streams == 2 && wuji_sns_woke() == 1);
}
static void sleepCrossed(void)
{
    gDsp.hold = 3; gDsp.late = true; pack(); gHook = crossHook; play(20000);
    assert(gSlept == 0 && gDsp.requests == 5 && gDsp.bytes < 100 && step() == 12 && gDsp.streams == 2 && wuji_sns_woke() == 1 && !gL->depth);
}
/* The dark. Every line of the table for the sensors: lit, just dark, dark, in use while dark, just lit. */
static uint32_t gDarkSamples, gLitAt, gLitMs;
static bool resting(void) {return wuji_sensors_resting() && wuji_sensors_degrees() == -1 && wuji_sns_idle_ms() == 250;}
static void lit(void) {screen(false); gLitAt = (uint32_t)(gNow - 45000);}
static void since(void) {if (gLitAt && !gLitMs && wuji_sensors_degrees() == 270) gLitMs = (uint32_t)(gNow - 45000) - gLitAt;}
static void darkHook(void)
{
    const uint64_t t = gNow - 45000;
    since();
    if (t == 7000) screen(true);
    if (t == 7400) {assert(resting() && gDsp.stops == 1); gDarkSamples = (uint32_t)wuji_sensors_accel[3]; gBlocks = 0;}
    if (t > 7400 && t < 27000) assert(resting() && gMaxIdle == 250 && gDsp.stops == 1 && gDsp.streams == 1 && gDsp.lookups == 1 && (uint32_t)wuji_sensors_accel[3] == gDarkSamples);
    if (t == 27000) {assert(gBlocks <= 21); lit();}             /* the sensor thread: once a second */
}
static void dark(void)
{
    pack(); gHook = darkHook; play(35000);
    assert(step() == 12 && gDsp.streams == 2 && gDsp.stops == 1 && wuji_sensors_degrees() == 270 && gMaxIdle == 20 && gLitMs && gLitMs <= 300 && !said("sns: no samples"));
    printf("      a direction %u ms after the light, the first sample 100 ms after the request\n", gLitMs);
}
static void switchHook(void)
{
    const uint64_t t = gNow - 45000;
    since();
    if (t == 7000) screen(true);
    if (t == 9000) {assert(resting()); gSwitch = 22; wuji_sns_look(); gLitAt = 9000;}
    if (t > 9300 && t < 12000) assert(wuji_sensors_degrees() == 270 && !wuji_sensors_resting() && gMaxIdle == 20);
    if (t == 12000) {gSwitch = 54; wuji_sns_look();}
    if (t == 12400) assert(resting());
}
static void darkSwitch(void) {pack(); gHook = switchHook; play(14000); assert(gDsp.streams == 2 && gDsp.stops == 2 && gLitMs && gLitMs <= 300 && resting());}
static void darkOffHook(void) {if (gNow == 45000 + 7000) screen(true); if (gNow > 45000 + 7000) assert(wuji_sensors_degrees() == 270 && !wuji_sensors_resting() && gMaxIdle <= 20);}
static void darkOff(void) {gSwitch = 22; pack(); gHook = darkOffHook; play(14000); assert(gDsp.streams == 1 && !gDsp.stops);}
/* The sensors come up in the dark: found and heard once, then off. */
static void darkBoot(void)
{
    gDark = true; pack(); play(12000);
    assert(resting() && gDsp.attaches == 1 && gDsp.requests == 5 && gDsp.streams == 1 && gDsp.stops == 1 && step() == 11 && gMinIdle == 2);
}
/* It says no, or nothing: the samples go on, and the audio thread at its 20 ms, until the light. */
static void refusedHook(void)
{
    since();
    if (gNow == 45000 + 7000) screen(true);
    if (gNow == 45000 + 11999 && !gL->dead) assert(wuji_sensors_resting() && wuji_sensors_degrees() == -1 && gMaxIdle == 20);
    if (gNow == 45000 + 12000) lit();
}
static void darkRefused(int says) {gDsp.stopSays = says; pack(); gHook = refusedHook; play(16000); assert(gDsp.stops == 1 && wuji_sensors_degrees() == 270 && gLitMs && gLitMs <= 300);}
static void darkNo(void) {darkRefused(3);}
static void darkUnanswered(void) {darkRefused(-1);}
static void darkDies(void) {pack(); gHook = refusedHook; gGoneAt = gNow + 9000; play(16000); assert(gL->dead && step() == -12 && wuji_sensors_degrees() == -1);}
/* The stop cannot even be queued: asked again until there is room, and nothing started for it. */
static void darkFullHook(void)
{
    static const uint32_t none[8] = {1, 9};
    const uint64_t t = gNow - 45000;
    if (t == 7000) screen(true);
    if (t >= 7000 && t < 8000) while (!wsn_ring_push(&gL->tx[Router], 0, none, sizeof none)) {}
    gDsp.noIntent = t >= 7000 && t < 8000;
    if (t == 7999) assert(!gDsp.stops && wuji_sensors_degrees() == -1);
    if (t == 10500) assert(resting() && gDsp.stops == 1);        /* behind all that stood in the queue */
}
static void darkFull(void) {pack(); gHook = darkFullHook; play(12000); assert(resting() && gDsp.stops == 1 && gDsp.streams == 1);}
static void darkCommandHook(void) {if (gNow == 45000 + 7000) screen(true); if (gNow == 45000 + 12000) assert(resting() && gDsp.streams == 2);}
static void darkCommand(void)
{
    gCommands[0].at = gNow + 9000; gCommands[0].command = 1;     /* looked up again, heard once, off again */
    pack(); gHook = darkCommandHook; play(13000); assert(gDsp.stops == 2 && resting());
}
/* The machine sleeps in the dark, wakes dark, and is lit later. */
static uint32_t gWokeMs;
static void darkSleepHook(void)
{
    const uint64_t t = gNow - 45000;
    since();
    if (t == 6500) screen(true);
    sleepHook();
    if (gL->asleep == Wake) assert(wuji_sns_idle_ms() == 20);
    if (t > 9000 && !gWokeMs && wuji_sns_woke() == 1) gWokeMs = (uint32_t)t - 9000;
    if (t == 10500) assert(wuji_sns_woke() == 1 && resting() && gDsp.stops == 2 && gDsp.streams == 2);
    if (t == 15000) lit();
}
static void darkSleep(void)
{
    pack(); gHook = darkSleepHook; play(20000);
    assert(gStill && gDsp.streams == 3 && wuji_sensors_degrees() == 270 && gLitMs <= 300 && gWokeMs && gWokeMs <= 400);
    printf("      a sample %u ms after the machine woke\n", gWokeMs);
}
/* The light sensor is found late, or said to be there once more, when all is off already: the invariant in tickMs. In each its own process. */
static void lateLight(void)
{
    static const uint16_t finds[] = {1, 80, 100, 110, 120, 130, 150, 200, 500, 1200, 2500, 6000};
    static void (*const runs[])(void) = {darkBoot, dark, darkSwitch, darkFull, darkCommand, darkSleep};
    unsigned late = 0;
    bool bad = false;
    for (unsigned i = 0; i < 12 * 6; ++i) {
        int out[2], status = 0;
        uint32_t streams = 0;
        fflush(stdout);
        assert(!pipe(out));
        const pid_t pid = fork();
        if (!pid) {
            assert(freopen("/dev/null", "w", stdout));
            gFindMs = finds[i / 6]; runs[i % 6]();
            assert(write(out[1], &gLuxStreams, 4) == 4);
            _exit(0);
        }
        waitpid(pid, &status, 0);
        if (status) {printf("BAD: found after %u ms, scenario %u\n", finds[i / 6], i % 6); bad = true; continue;}
        assert(read(out[0], &streams, 4) == 4);
        close(out[0]); close(out[1]);
        late += !streams;
        if (i % 6 && finds[i / 6] < 80) assert(streams);
    }
    assert(!bad && late);                                         /* some never had it: found at rest only */
}
/* The same while the machine is about to sleep, lit: no rest then. On again with the rest once it is awake. */
static void lateSleepHook(void)
{
    sleepHook();
    if (gNow == 45000 + 7300) gLuxFoundAt[0] = gNow;
    if (gNow == 45000 + 9000) {assert(!gLuxStreams && gS.known[kLight]); gFindMs = 30;}
}
static void sleepLateLight(void) {gFindMs = 1 << 20; pack(); gHook = lateSleepHook; play(20000); assert(gStill && gLuxStreams == 1 && gLuxAt && wuji_sns_woke() == 1);}
/* The display turns dark on another processor just as all this is made, or cannot be made. For -fsanitize=thread. */
static struct sns *gMade;
static uint32_t gLooks, gOver;
static void *looker(void *unused)
{
    while (!__atomic_load_n(&gOver, __ATOMIC_RELAXED)) {wuji_sns_look(); (void)__atomic_fetch_add(&gLooks, 1, __ATOMIC_RELAXED);}
    return unused;
}
static void looks(void) {const uint32_t n = __atomic_load_n(&gLooks, __ATOMIC_RELAXED); while (__atomic_load_n(&gLooks, __ATOMIC_RELAXED) - n < 100) {}}
static void making(void) {gMade = gL; looks();}
static void beingMade(void)
{
    pthread_t other;
    gStarting = making;
    assert(!pthread_create(&other, 0, looker, 0));
    looks();
    const int none = wuji_sns_channels(&gGlink);
    looks();
    __atomic_store_n(&gOver, 1u, __ATOMIC_RELAXED);
    assert(!pthread_join(other, 0) && none == -gNoThread && gMade && gL == gMade && gL->wake && !gFreed);
}
static void neverMade(void) {gNoThread = true; beingMade(); assert(gL->dead && wuji_sns_command(1) == ENXIO && wuji_sns_sleep(10) == ENXIO && !step() && said("no memory or thread") == 1);}
/* On and off at every distance from each other: what counts is the last. */
static uint32_t gStep, gFlips;
static void flickerHook(void)
{
    const uint64_t t = gNow - 45000;
    since();
    if (t >= 7000 && gFlips < 41 && (t - 7000) % gStep == 0) {screen(!gDark); gFlips++;}
    if (gFlips == 41 && t == 7000 + 40 * gStep + 500) assert(resting());
    if (t == 7000 + 40 * gStep + 1000) lit();
}
static void flicker(void)
{
    static const uint16_t steps[] = {1, 2, 3, 7, 19, 29, 31, 50, 97, 103, 128, 130, 151, 207, 311, 500};
    for (unsigned i = 0; i < 16 && !gStep; ++i) {                /* each in its own process again */
        fflush(stdout);
        const pid_t pid = fork();
        int status = 0;
        if (!pid) gStep = steps[i];
        else {waitpid(pid, &status, 0); if (status) {printf("BAD: every %u ms\n", steps[i]); abort();}}
    }
    if (!gStep) return;
    pack(); gHook = flickerHook; play(7000 + 41 * gStep + 6000);
    assert(gFlips == 41 && wuji_sensors_degrees() == 270 && gLitMs && gLitMs <= 300 && step() == 12 && !gRefused && !said("sns: no samples"));
}
static void neverFound(void)
{
    pack(); gDsp.never = true;
    play(150000);
    assert(step() == -10 && gDsp.lookups == Lookups && said("no accelerometer after 60 lookups") == 1);
}
static void axes(void)
{
    pack(); gCommands[0].at = gNow + 5000; gCommands[0].command = 16 + WUJI_AXES_SWAP_XY; gCommands[1].at = gNow + 6000; gCommands[1].command = 3;
    play(8000);
    assert(wuji_sensors_degrees() == 0 && wuji_sensors_accel[1] == 9800 && said("sns: step 12") == 1);
    assert(wuji_sns_command(0) == EINVAL && wuji_sns_command(24) == EINVAL);
}
static void off(void)
{
    int s;
    gOff = true;
    wuji_sns_look();                                             /* the display goes dark long before there is anything here */
    assert(wuji_sns_step(&s) == ENOTSUP && wuji_sns_command(1) == ENOTSUP && wuji_sensors_degrees() == -1 && !gLogged);
}

int main(void)
{
    static const struct {const char *name; void (*run)(void);} all[] = {
        {"registry served, accelerometer found, orientation 270, a line for every step", normal},
        {"old listener refused: adsp_listener1", listener1}, {"a 30 KB request fetched with get_in_bufs2", longRequest},
        {"attach unanswered 3 times, slots retired, kern.wuji_sns=1 goes on to the end", deafThenRetry},
        {"attach refused: stops at step 7", refusedAttach}, {"registry missing, then there: retried without a reboot", noRegistry},
        {"registry missing: hardware untouched", noRegistryLeft}, {"kern.wuji_sns=2 without the registry", skipRegistry},
        {"unknown SMMU: nothing written", smmuRefused}, {"stream already taken: nothing written", streamTaken},
        {"DSP dies: orientation -1, off for this boot", dspDies}, {"DSP dies during a call: no 5 s wait", dspDiesInCall},
        {"SMMU fault: off for this boot", smmuFaults}, {"samples stop for 5 s: -1, then recovery", samplesStop},
        {"no accelerometer: 60 lookups, then step -10", neverFound}, {"axes and state commands", axes}, {"wuji-f 0x40 clear: nothing", off},
        {"sCR0 off: nothing written", scr0Off}, {"sCR0 lets strangers bypass: nothing written", scr0Bypass},
        {"old global fault ignored, a new one logged once", globalFault},
        {"attach fails: taken back, kern.wuji_sns=1 goes on to the end", takenBack}, {"attach fails: slots as before, bank off", takenBackLeft},
        {"way back: S2CR stays", faultNotTaken}, {"way back: SMR stays", matchNotTaken}, {"way back: bank stays on", bankNotOff},
        {"way back: TLB sync hangs", syncHangs}, {"next2 pending, ring full: off for this boot", ringFull},
        {"next2 pending, channel down and up: off for this boot", channelBounces}, {"next2 not sent: off for this boot", nextUnsent},
        {"a static handle for the listener: refused", staticHandle}, {"handle 0 twice: step -8", zeroHandle},
        {"the sound does not start: the thread ends", soundFails},
        {"the machine sleeps: the stream off with the DSP's yes, and on again", sleeps},
        {"the DSP refuses to stop the stream: not still", sleepRefused}, {"no answer to the stop: not still", sleepUnanswered},
        {"messages while it is being asked, and after: not still", sleepCrossed},
        {"a request that hangs in the quiet time: not quiet", sleepStuck},
        {"dark for 20 s: the stream off, 250 ms, no message; lit: a direction within 300 ms", dark},
        {"kern.wuji_idle written in the dark: off at once, on again", darkSwitch}, {"dark with the switch off: as lit", darkOff},
        {"started in the dark: up to the first sample, then off", darkBoot}, {"the DSP refuses the stop in the dark", darkNo},
        {"no answer to the stop in the dark", darkUnanswered}, {"no room for the stop in the dark", darkFull}, {"the DSP dies in the dark", darkDies}, {"kern.wuji_sns=1 in the dark", darkCommand},
        {"the machine sleeps and wakes in the dark, lit later", darkSleep}, {"41 times on and off, 1 to 500 ms apart", flicker},
        {"the light sensor found late, at rest", lateLight}, {"the light sensor found while the machine is about to sleep", sleepLateLight},
        {"looked at by another processor while it is made", beingMade}, {"looked at by another processor, no thread for it", neverMade},
    };
    int bad = 0;
    enum {All = sizeof all / sizeof all[0], Lit = 37};           /* the first 37 once more, dark and with the switch off */
    for (unsigned n = 0; n < All + Lit; ++n) {
        const unsigned i = n % All;
        if (getenv("ONLY") && atoi(getenv("ONLY")) != (int)i) continue;
        fflush(stdout);
        const pid_t pid = fork();
        if (!pid) {if (n >= All) {gDark = true; gSwitch = 22;} all[i].run(); fflush(stdout); _exit(0);}
        int status = 0;
        waitpid(pid, &status, 0);
        printf("%s  %u %s%s\n", status ? "BAD" : "ok ", i, all[i].name, n >= All ? " (dark, off)" : "");
        bad |= status;
    }
    printf(bad ? "FAILED\n" : "all passed\n");
    return bad != 0;
}
