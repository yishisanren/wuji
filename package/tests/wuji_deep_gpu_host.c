/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* What wuji_deep_gpu_host.py has cut out of the driver, on XNU services and a bus that are variables. Whatever stands for a register, or for memory the
 * GPU walks, says touch(): with `inaccessible` set that ends the test, as it would the machine. argv[1]: the case. */
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include "WujiDeep.h"          /* after errno.h: the errors are the target's */
#include "WujiDeepGpuPort.h"
#include "ArmSmmu4KStreams.h"
#include "ArmSmmu4KProgram.h"
#include "ArmSmmu4KMmio.h"
#include "QcomQmp.h"
typedef struct NativeAdrenoAbiSubmitBuffer NativeAdrenoAbiSubmitBuffer;
static uint32_t gpu_seqno;
#include "adreno/NativeAdrenoABI.h"
#define TYPE(n) typedef struct NativeAdrenoAbi##n NativeAdrenoAbi##n
TYPE(Submit); TYPE(SubmitBuffer); TYPE(SubmitManifest); TYPE(SubmitReply);
typedef uint64_t vm_offset_t, vm_size_t, ppnum_t;
typedef int boolean_t;
typedef void *event_t;
typedef pthread_mutex_t lck_mtx_t;
static lck_mtx_t gpu_lock = PTHREAD_MUTEX_INITIALIZER, pg_scm_lock = PTHREAD_MUTEX_INITIALIZER;
#ifndef NOLOCK
lck_mtx_t wuji_aoss_lock = PTHREAD_MUTEX_INITIALIZER;
#endif
static pthread_cond_t opened = PTHREAD_COND_INITIALIZER;
static bool inaccessible, gpu_full = true, silent, threaded, gpu_zap_ok;
static int level = 15, gpu_chan, accesses, kicks, pins, waits, pooled;
static uint32_t int_status, data[0x20000 / 4], box[256], ipcc[256];
static char torn_log[600];       /* the line about the TLB */
static uint64_t gpu_pool_pa = 0x80000000, gpu_pool_bytes, gpu_ext_len[1];
static vm_offset_t gpu_cc, gpu_gcc71, gpu_gcc52, gpu_smmu_va, gpu_gmu, gpu_regs;
static unsigned gpu_next;
static void (*on_say)(const char *line);
static unsigned fence_probes;
static void (*after_fence_probe)(unsigned n);
static void fence_probe_hook(void) {
    const unsigned n = __atomic_add_fetch(&fence_probes, 1, __ATOMIC_RELAXED);
    if (after_fence_probe) after_fence_probe(n);
}
static void touch(void)
{
    if (__atomic_load_n(&inaccessible, __ATOMIC_ACQUIRE)) { fprintf(stderr, "the GPU is touched behind the door\n"); abort(); }
    __atomic_fetch_add(&accesses, 1, __ATOMIC_RELAXED);
}
static void watch_tick(void);
static uint32_t bus(uint32_t reg);
static void lck_mtx_lock(lck_mtx_t *l) { assert(!pthread_mutex_lock(l)); }
static bool lck_mtx_try_lock(lck_mtx_t *l) { return !pthread_mutex_trylock(l); }
static void lck_mtx_unlock(lck_mtx_t *l) { assert(!pthread_mutex_unlock(l)); }
static int lck_mtx_sleep(lck_mtx_t *l, int mode, void *event, int how);
static void thread_wakeup(void *channel) { if (threaded) pthread_cond_broadcast(&opened); }
static void (*in_zero)(void);
static bool pool_full_mock;
static uint64_t gpu_pool_alloc(uint64_t bytes, uint64_t align) { if (pool_full_mock) return ~0ull; pooled++; return 0x10000; }
static void gpu_pool_free(uint64_t off, uint64_t bytes) { pooled--; }
static void gpu_pool_zero(uint64_t off, uint64_t bytes) { if (in_zero) in_zero(); }
#define LCK_SLEEP_DEFAULT 0
#define THREAD_TIMED_OUT 1
static bool watching;
static void (*in_kalloc)(void);
static void *grab(size_t n) {
    static void *watch[64];
    static unsigned w;
    if (in_kalloc) in_kalloc();
    void *p = calloc(1, n);
    if (watching) watch[w++] = p;
    return p;
}   /* (gpu_watch never returns it) */
#define kalloc_data(n, f) grab(n)
#define kfree_data(x, n) free(x)
#define PAGE_SHIFT 14
#define PAGE_SIZE 16384
#define PAGE_MASK (PAGE_SIZE-1)
#define GPU_POOL_EXTENTS 1
#define gpu_pool_sync(a,b,c) ((void)0)
#define gpu_pool_map(a,b) ((uintptr_t)data)
#define gpu_pool_unmap(a,b,c) ((void)0)
#define pmap_is_modified(p) false
#define pmap_clear_modify(p) abort()
#define ml_phys_read_word(p) 0
#define gpu_hang_dump(s) abort()
#define proc_selfpid() 1
#define proc_selfname(p,n) strcpy(p,"app")
#define strlcpy(p,s,n) strcpy(p,s)
#define gw(r,v) touch()
#define gpu_wr(a,r,v) touch()
#define WUJI_LOG(...) ((void)0)
#define IOSleep(x) abort()
#define kIOReturnNotReady -1
static void wait_us(uint64_t us);
#define delay(us) wait_us(us)
static unsigned aoss_maps;
static uintptr_t mock_io_map(uint64_t a, size_t n) {
    (void)n;
    aoss_maps++;
    return (uintptr_t)(a == 0xc300000u ? box : ipcc);
}
#define ml_io_map(a,n) mock_io_map((a),(n))
#define nanoseconds_to_absolutetime(x,p) (*(p)=(x))
#define clean_dcache64(a,n,p) touch()
static void ring_kick(void) { touch(); kicks++; }
static bool pmap_valid_mock;
boolean_t pmap_valid_address(uint64_t pa) { (void)pa; return pmap_valid_mock ? 1 : 0; }
void pandora_gpu_release_ref(void *ref) { if (ref) __atomic_fetch_sub(&pins, 1, __ATOMIC_RELAXED); }
void pandora_gpu_retain_ref(void *ref) { if (ref) __atomic_fetch_add(&pins, 1, __ATOMIC_RELAXED); }
static bool sys_alloc_ok;
static void (*in_sys_alloc)(void);
void *pandora_gpu_sys_alloc(uint64_t n, uint64_t *p) {
    if (in_sys_alloc) in_sys_alloc();
    if (!sys_alloc_ok) return NULL;
    for (uint64_t i = 0; i < (n >> 12); i++) p[i] = 0x90000000ull + (i << 12);
    __atomic_fetch_add(&pins, 1, __ATOMIC_RELAXED);
    return &pins;
}
void wuji_gpu_irq_report(uint64_t);
#include "fake.inc"
static void (*in_irq)(void);    /* while the interrupt reads its status */
static uint32_t bus(uint32_t r) { return r == CP_RB_RPTR ? ring_wptr : r == RBBM_INT_0_STATUS ? (in_irq ? in_irq() : (void)0, __atomic_load_n(&int_status, __ATOMIC_RELAXED)) : 0; }
#include "control.inc"
#ifdef BEFORE                   /* be5d88b, to see the cases fail: it has neither */
static struct wuji_gpu_view_v2 gpu_view;
#define gpu_dp_fault gpu_fault_seen
#endif
#ifdef BEFORE_BG                /* the voting threads as they were */
static uint32_t gpu_bg;
static bool gpu_bg_sleep(unsigned ms) { gpu_sleep(ms); return true; }
#endif
static unsigned masked;
int armcpu_spi_attach(uint32_t n, bool edge, void (*f)(void *), void *to, uint32_t *back, uint64_t *router) { return 0; }
int armcpu_spi_mask(uint32_t n, bool on) { CHECK(on); masked++; return 0; }   /* nothing here ever unmasks it */
#include "irq.inc"

/* The door. One thread: at_door is what the others do while this one waits, the n-th time. */
static void (*at_door)(int n);
static int lck_mtx_sleep(lck_mtx_t *l, int mode, void *event, int how)
{
    CHECK(l == &gpu_lock && event == &gpu_held);
    if (threaded) { pthread_cond_wait(&opened, l); return 0; }
    CHECK(at_door);
    lck_mtx_unlock(l); at_door(++waits); lck_mtx_lock(l);
    return 0;
}
static void second_time(int n) { CHECK(n <= 2); if (n == 2) { inaccessible = false; wuji_gpu_hold(false); } }   /* the first wake-up is nobody's */
static void shut(void) { waits = 0; at_door = second_time; wuji_gpu_hold(true); inaccessible = true; }

/* The user client's submission. */
#define kIOReturnBadArgument (-101)
#define kIOReturnTimeout (-102)
#define pudding_gpu_ret(x) (x)
#define IOMallocData malloc
#define IOFreeData(p,n) free(p)
static int uc(int m, int client_, const uint8_t *in, size_t in_len, void *out)
{
    switch (m) {
#include "uc.inc"
    default: abort();
    }
}

static void (*in_wait)(void);
static void wait_us(uint64_t us) { if (threaded) usleep(us); __atomic_fetch_add(&now_ns, us * 1000, __ATOMIC_RELAXED); if (in_wait) in_wait(); }

#ifndef SLEEP_LINK
static uint32_t gcc;
static uint32_t *domains_page;
static unsigned mapped;
static uint64_t mock_ticks = 1000ull * 19200000ull;
static void (*on_ticks)(void);
static void (*on_gcc)(void);
uint64_t ticks(void) { if (on_ticks) on_ticks(); return __atomic_load_n(&mock_ticks, __ATOMIC_RELAXED); }
uint32_t wuji_deep_gcc(uint32_t reg) { CHECK(reg == 0x71004); if (on_gcc) on_gcc(); return gcc; }
void *wuji_registers(uint64_t pa, size_t bytes) { CHECK(pa == 0x3d99080 && bytes <= 0x1000); mapped++; return domains_page; }
#endif

static int read32(void *c, size_t off, uint32_t *v) { touch(); *v = silent; return 0; }
static int write32(void *c, size_t off, uint32_t v) { touch(); return 0; }
static int write64(void *c, size_t off, uint64_t v) { touch(); return 0; }
static int barrier(void *c) { return 0; }
static const uint64_t va = 1ull << 32, panel = 0xb8000000;
static uint64_t handle;
static int client;
static struct gpu_bo bos[16];
static void setup(void)
{
    static uint64_t table[64 * 512] __attribute__((aligned(4096)));
    static struct gpu_hist hist[GPU_HIST];
    static struct gpu_freed freed[GPU_FREED];
    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_settype(&ma, PTHREAD_MUTEX_ERRORCHECK);
    pthread_mutex_init(&gpu_lock, &ma);
    pthread_mutexattr_destroy(&ma);
    gpu_hist = hist; gpu_freed = freed; gpu_bos = bos; gpu_bo_limit = 16;
    gpu_smmu = (struct smmu_ctx){.tcfg = {39,40,0x90000000,1}, .tva = (uintptr_t)table, .tpages = 64, .cb = 0x10000};
    gpu_smmu.ctx.asid = 7;
    ArmSmmu4KRange dummy = {0x100000,0x81000000,0x1000,ArmSmmu4KRead,0,2};
    CHECK(!ArmSmmu4KBuild(&gpu_smmu.tcfg, &dummy, 1, table, 64, &gpu_smmu.tables));
    gpu_smmu.tnext = gpu_smmu.tables.table_pages;
    smmu_io = (ArmSmmu4KIo){NULL, 0x20000, read32, NULL, write32, write64, barrier};
    gpu_bufs[0].va = (uintptr_t)data; gpu_bufs[0].bytes = 0x8000;
    gpu_bufs[2].va = (uintptr_t)ring_mem; gmu_bufs[3].va = (uintptr_t)hfi_mem;
    client = pandora_gpu_open();
    CHECK(client == 0);
    uint64_t pages[] = {panel, panel + 0x1000};
    CHECK(!pandora_gpu_bo_import(client, pages, 2, &pins, false, &handle));
    pins = 1;
}
static const struct wuji_gpu_view_v2 *view(void) { const struct wuji_gpu_view_v2 *v = wuji_gpu_view_v2(); CHECK(v); return v; }
static uint64_t epoch(void) { return view()->epoch; }
static uint32_t state(void) { return view()->state; }
static int gate(uint32_t from, uint32_t to) { return wuji_gpu_gate_v2(epoch(), from, to, NULL); }
#define IS(s) (!strcmp(test_name,s))
static jmp_buf watch_done;
static unsigned watch_ticks;
static void watch_tick(void) { if (watch_ticks++) longjmp(watch_done, 1); }
static void watch_once(void) { watch_ticks = 0; watching = true; if (!setjmp(watch_done)) gpu_watch(); watching = false; }

/* What the machine's sleep (WujiSleep.cpp) hears in every state. */
static void row(const char *name, bool up, int there, bool woke, bool quiet, bool worked)
{
    const bool u = wuji_gpu_up(), k = wuji_gpu_woke(), q = wuji_gpu_quiet(), w = wuji_gpu_worked();
    const int t = wuji_gpu_there();
    if (u != up || t != there || k != woke || q != quiet || w != worked) {
        fprintf(stderr, "%s: up %d there %d woke %d quiet %d worked %d; want %d %d %d %d %d\n", name, u, t, k, q, w, up, there, woke, quiet, worked);
        exit(1);
    }
}
static void table(void)
{
    row("run", 1, 0, 1, 1, 1);
    gpu_seqno = 1;
    row("run, busy", 1, 0, 1, 0, 0);
    retired = 1;
    row("run, some of it done", 1, 0, 1, 1, 1);
    lck_mtx_lock(&gpu_lock);
    CHECK(!wuji_gpu_quiet() && wuji_gpu_worked());              /* somebody has the lock: no waiting */
    lck_mtx_unlock(&gpu_lock);
    wuji_gpu_hold(true); inaccessible = true;                   /* from here on nobody reads a register */
    row("held", 0, ENXIO, 0, 1, 0);
    gpu_seqno = 2;
    row("held, busy", 0, ENXIO, 0, 0, 0);
    lck_mtx_lock(&gpu_lock);
    CHECK(!wuji_gpu_quiet());
    lck_mtx_unlock(&gpu_lock);
    CHECK(gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == ENOTSUP);
    retired = 2;
    CHECK(!gate(WUJI_GPU_RUN, WUJI_GPU_PARKING));
    row("parking", 0, ENXIO, 0, 0, 0);
    CHECK(!gate(WUJI_GPU_PARKING, WUJI_GPU_READY));
    row("ready", 0, ENXIO, 0, 1, 0);
    lck_mtx_lock(&gpu_lock);
    CHECK(wuji_gpu_quiet());                                    /* WujiSleep.cpp's lastLooks: 500 ms, whoever has the lock */
    lck_mtx_unlock(&gpu_lock);
    inaccessible = false; wuji_gpu_hold(false);
    row("run again", 1, 0, 1, 1, 1);
    wuji_gpu_hold(true); inaccessible = true;
    CHECK(!gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) && !gate(WUJI_GPU_PARKING, WUJI_GPU_OFF));
    row("off", 0, ENXIO, 0, 1, 0);
    lck_mtx_lock(&gpu_lock);
    CHECK(wuji_gpu_quiet());
    lck_mtx_unlock(&gpu_lock);
    CHECK(!gate(WUJI_GPU_OFF, WUJI_GPU_RESTORING));
    row("restoring", 0, ENXIO, 0, 0, 0);
    CHECK(!gate(WUJI_GPU_RESTORING, WUJI_GPU_DEAD));
    row("dead", 0, ENXIO, 0, 0, 0);
    wuji_gpu_hold(false);
    row("dead, let go", 0, ENXIO, 0, 0, 0);

    __atomic_store_n(&gpu_view.state, WUJI_GPU_RUN, __ATOMIC_RELEASE); gpu_held = false; inaccessible = false;
    fsr = 0x402;
    CHECK(wuji_gpu_there() == ENXIO && !wuji_gpu_up() && !wuji_gpu_woke());         /* a fault */
    fsr = 0x400; gpu_bad = 0;
    gpu_full = false; inaccessible = true;
    row("coming up", 0, ENXIO, 0, 0, 0);
    gpu_ready = false;
    row("coming up, or it never did", 0, ENXIO, 0, 0, 0);
    for (level = 0; level >= -1; level--) {
        row("no GPU in this start", 0, ENOTSUP, 1, 1, 1);
        wuji_gpu_hold(true);                                    /* WujiSleep.cpp's Gpu part, depth 0 to 3, and its confirm */
        row("no GPU, held", 0, ENOTSUP, 1, 1, 1);
#ifdef BEFORE_VIEW
        CHECK(gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == ENOTSUP && view()->flags == (WUJI_GPU_DISABLED | WUJI_GPU_HELD));
#else
        CHECK(gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == ENOTSUP && view()->flags == (WUJI_GPU_DISABLED | WUJI_GPU_HELD | WUJI_GPU_LOCKS));
#endif
        wuji_gpu_hold(false);
        row("no GPU, let go", 0, ENOTSUP, 1, 1, 1);
    }
}

static void to_state(uint32_t s)
{
    __atomic_store_n(&gpu_view.state, WUJI_GPU_RUN, __ATOMIC_RELEASE); gpu_held = false;
    wuji_gpu_hold(true);
    if (s) CHECK(!gate(WUJI_GPU_RUN, WUJI_GPU_PARKING));
    if (s == WUJI_GPU_RESTORING || s == WUJI_GPU_OFF || s == WUJI_GPU_READY || s == WUJI_GPU_DEAD) CHECK(!gate(WUJI_GPU_PARKING, s));
    CHECK(state() == s);
}
static void gates(void)
{
    static const uint8_t legal[6] = {1 << 1, 1 << 2 | 1 << 3 | 1 << 4 | 1 << 5, 1 << 3 | 1 << 5, 1 << 5, 1 << 5, 0};
    inaccessible = true;
    for (uint32_t s = 0; s < 6; s++) for (uint32_t from = 0; from < 9; from++) for (uint32_t to = 0; to < 40; to++) {
        to_state(s);
        const bool ok = from == s && to < 6 && (legal[s] >> to & 1);
        CHECK(wuji_gpu_gate_v2(epoch() - 1, from, to, NULL) == ENOTSUP && wuji_gpu_gate_v2(epoch() + 1, from, to, NULL) == ENOTSUP);
        const struct wuji_gpu_resume_v2 commit = {0};
        CHECK(wuji_gpu_gate_v2(epoch(), from, to, &commit) == ENOTSUP && state() == s);     /* not kept: so not taken */
        const int rc = gate(from, to);
        if (rc != (ok ? 0 : ENOTSUP) || state() != (ok ? to : s)) { fprintf(stderr, "state %u, %u -> %u: %d, now %u\n", s, from, to, rc, state()); exit(1); }
    }
    for (uint32_t s = 0; s < 6; s++) {                          /* only a GPU that runs or is ready is given back */
        to_state(s);
        const uint64_t e = epoch();
        wuji_gpu_hold(true); CHECK(epoch() == e);               /* the same round */
        wuji_gpu_hold(false);
        const bool runs = s == WUJI_GPU_RUN || s == WUJI_GPU_READY;
        CHECK(state() == (runs ? WUJI_GPU_RUN : s) && !(view()->flags & WUJI_GPU_HELD) == runs);
        if (runs) { wuji_gpu_hold(true); CHECK(epoch() == e + 1); }
    }
    to_state(WUJI_GPU_RUN);
    lck_mtx_lock(&gpu_lock);
    CHECK(gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == EBUSY && state() == WUJI_GPU_RUN);
    lck_mtx_unlock(&gpu_lock);
    to_state(WUJI_GPU_PARKING);
    lck_mtx_lock(&gpu_lock);
    CHECK(gate(WUJI_GPU_PARKING, WUJI_GPU_OFF) == EBUSY && !gate(WUJI_GPU_PARKING, WUJI_GPU_DEAD));     /* a failure waits for nobody */
    lck_mtx_unlock(&gpu_lock);
    to_state(WUJI_GPU_RUN);
    wuji_gpu_hold(false);
    CHECK(gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == ENOTSUP);     /* not held */
    wuji_gpu_hold(true); gpu_level_unknown = true;
    CHECK(gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == ENOTSUP && (view()->flags & WUJI_GPU_BAD));
    gpu_level_unknown = false; gpu_bad = GPU_BAD_GMU;
    CHECK(gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == ENOTSUP && (view()->flags & WUJI_GPU_BAD));
    gpu_bad = 0;
#ifndef BEFORE_VIEW
    /* Lock-internal epoch re-check: stale gpu_epoch vs gpu_view.epoch must refuse even when outer check passed. */
    to_state(WUJI_GPU_RUN);
    const uint64_t stale_e = epoch();
    gpu_epoch = stale_e + 1;
    CHECK(wuji_gpu_gate_v2(stale_e, WUJI_GPU_RUN, WUJI_GPU_PARKING, NULL) == ENOTSUP && state() == WUJI_GPU_RUN);
    gpu_epoch = stale_e;
    /* One-shot bring-up resource metadata & PARKING cursor snapshot (U8R #7). */
    gpu_regs = 0x11110000; gpu_gmu = 0x22220000; gpu_cc = 0x33330000;
    gpu_smmu_va = 0x44440000; gpu_gcc52 = 0x55550000; gpu_aoss_va = 0x66660000; gpu_ipcc_va = 0x77770000;
    gmu_smmu.bank = GMU_BANK; gmu_smmu.cb = 0x11000; gmu_smmu.ctx.asid = GMU_ASID; gmu_smmu.tpages = 64; gmu_smmu.tnext = 9;
    gpu_smmu.bank = GPU_BANK; gpu_smmu.cb = 0x10000; gpu_smmu.ctx.asid = 7; gpu_smmu.tpages = 64; gpu_smmu.tnext = 12;
    gmu_bufs[0].va = 0xaa00; gmu_bufs[0].pa = 0xbb00; gpu_bufs[1].va = 0xcc00; gpu_bufs[1].pa = 0xdd00;
    gpu_zap_ok = true; gpu_view_bits = WUJI_GPU_AOSS_ACCEPTED | WUJI_GPU_ACD_DONE | WUJI_GPU_CLX_DONE;
    gpu_view_publish();
    gpu_seqno = retired = 42; ring_wptr = 17; ring_kicked = 15; hfi_seq = 99; gpu_fixed_perf = 11; gpu_fixed_bw = 4;
    gpu_last_client = 3; /* file-scope lifted */
    CHECK(!gate(WUJI_GPU_RUN, WUJI_GPU_PARKING));
    const struct wuji_gpu_view_v2 *v = view();
    CHECK(v->gpu == gpu_regs && v->gmu == gpu_gmu && v->gpucc == gpu_cc && v->smmu == gpu_smmu_va);
    CHECK(v->gcc52 == gpu_gcc52 && v->aoss == gpu_aoss_va && v->ipcc == gpu_ipcc_va);
    CHECK(v->gmu_bank.sid == GMU_SID && v->gmu_bank.slot == GMU_SLOT && v->gmu_bank.tnext == 9);
    CHECK(v->gpu_bank.sid == GPU_SID && v->gpu_bank.slot == GPU_SLOT && v->gpu_bank.tnext == 12);
    CHECK(v->gmu_bufs[0].va == 0xaa00 && v->gmu_bufs[0].pa == 0xbb00 && v->gpu_bufs[1].va == 0xcc00 && v->gpu_bufs[1].pa == 0xdd00);
    CHECK(v->seq == 42 && v->wptr == 17 && v->kicked == 15 && v->hfi_seq == 99 && v->perf == 11 && v->bw == 4);
    const uint32_t want_flags = WUJI_GPU_REQUESTED | WUJI_GPU_FULL | WUJI_GPU_HELD | WUJI_GPU_ZAP_OK |
        WUJI_GPU_AOSS_ACCEPTED | WUJI_GPU_ACD_DONE | WUJI_GPU_CLX_DONE | WUJI_GPU_LOCKS;
    CHECK(v->flags == want_flags);
    gpu_zap_ok = false; gpu_view_bits = 0;
#endif
#ifndef NOLOCK
    for (int which = -1; which < 4; which++) for (int take = 0; take < 3; take++) {         /* refused, and no lock is touched */
        lck_mtx_lock(&pg_scm_lock); lck_mtx_lock(&wuji_aoss_lock);
        CHECK(wuji_gpu_lock_v2(which, take) == ENOTSUP && !lck_mtx_try_lock(&pg_scm_lock) && !lck_mtx_try_lock(&wuji_aoss_lock));
        lck_mtx_unlock(&pg_scm_lock); lck_mtx_unlock(&wuji_aoss_lock);
    }
#endif
}

/* Whoever comes while the machine sleeps waits, looks again after each wake-up and only then goes on. */
static void door(void)
{
    uint64_t h, page = 0x83000000;
    const uint32_t before = gpu_seqno;
#define WAITS(x) do { shut(); CHECK(x); CHECK(waits == 2); } while (0)
    WAITS(!pandora_gpu_bo_map(client, handle, va, 3));
    WAITS((pandora_gpu_timestamp(), true));
    WAITS((pandora_gpu_set_noncoherent(panel, 0x2000), gpu_nc_lo == panel && gpu_nc_hi == panel + 0x2000));
    gpu_spare_pa = 0xa0000000;
    WAITS(pandora_gpu_scanout(false));
    WAITS(pandora_gpu_scanout(true));
    WAITS(!pandora_gpu_bo_import(client, &page, 1, &pins, false, &h));
    WAITS(!pandora_gpu_bo_free(client, h)); pins++;
    WAITS(!pandora_gpu_bo_alloc(client, 0x4000, 12, false, &h));
    WAITS((watch_once(), true));
    int c;
    WAITS((c = pandora_gpu_open()) == 1);
    WAITS((pandora_gpu_close(c), !gpu_clients[c].used));
    CHECK(gpu_seqno == before && !kicks);
    /* What is only memory does not wait, not for the lock either: the display and a client's fence. */
    shut(); lck_mtx_lock(&gpu_lock);
    uint32_t last;
    gpu_submitted_seqno = gpu_seqno = retired = 7;
    CHECK(pandora_gpu_issued() == 7 && pandora_gpu_last(&last) && last == 7 && !pandora_gpu_wait(7, 0));
    retired = 6;
    CHECK(pandora_gpu_wait(7, 0) == ETIMEDOUT && pandora_gpu_wait(8, 0) == EINVAL && !waits);
    lck_mtx_unlock(&gpu_lock);
}

/* Blocker #2: cross-door generation checks, free/close latest fence re-check, copy-phase reuse, both PENDING paths. */
static void next_owner(int n) { gpu_clients[1].opens++; inaccessible = false; wuji_gpu_hold(false); }
static void shut_now(void) { waits = 0; at_door = next_owner; wuji_gpu_hold(true); inaccessible = true; }
static unsigned gone_step;
static bool gone_stick_next;
static void free_submit_next(void) {
    gone_step++;
    if (gone_step == 1) {
        retired = 10;
        gpu_seqno = 11;
        gpu_clients[1].fence = 11;
    } else if (!gone_stick_next) {
        retired = 11;
    } else {
        now_ns += 3ull * NSEC_PER_SEC;
    }
}
static void free_timeout_then_retire_at_door(int n) {
    if (n == 1) { retired = 12; inaccessible = false; wuji_gpu_hold(false); }
}
static void free_timeout_while_shut(void) {
    in_wait = NULL;
    now_ns += 3ull * NSEC_PER_SEC;
    waits = 0; at_door = free_timeout_then_retire_at_door; wuji_gpu_hold(true); inaccessible = true;
}
static void close_submit_next(void) {
    gone_step++;
    if (gone_step == 1) {
        retired = 20;
        gpu_seqno = 21;
        gpu_clients[1].fence = 21;
    } else {
        now_ns += 3ull * NSEC_PER_SEC;
    }
}
static void close_reused_while_waiting(void) {
    in_wait = NULL;
    gpu_clients[1].opens++;
    retired = gpu_seqno;
}
static void bump_opens_once(void) { in_kalloc = NULL; gpu_clients[1].opens++; }
static void sys_alloc_reuse(void) { in_sys_alloc = NULL; shut_now(); }
static void pace_reuse(void) { in_wait = NULL; gpu_clients[1].opens++; retired = gpu_seqno; }

static void gone(void)
{
    uint64_t h = 0, page = 0x83000000, at = va, bytes = 8, fence;
    CHECK(pandora_gpu_open() == 1);
    const uint64_t c1_va = gpu_clients[1].va_start;

    /* 1. import: reuse at door AND reuse during kalloc_data/memcpy before door */
    shut_now(); CHECK(pandora_gpu_bo_import(1, &page, 1, &pins, false, &h) == EBADF && waits == 1 && !bos[1].used && pins == 1);
    in_kalloc = bump_opens_once;
    CHECK(pandora_gpu_bo_import(1, &page, 1, &pins, false, &h) == EBADF && !bos[1].used && pins == 1);

    /* 2. alloc: pool PENDING reuse */
    in_zero = shut_now;
    CHECK(pandora_gpu_bo_alloc(1, 0x4000, 12, true, &h) == EBADF && waits == 1 && !h && !pooled && !bos[1].used);
    in_zero = NULL;

    /* 3. alloc: sys PENDING reuse (both ref != NULL and ref == NULL) and normal sys alloc+free */
    pool_full_mock = true; gpu_sys_limit = 64ull << 20; gpu_sys_bytes = 0;
    sys_alloc_ok = true; in_sys_alloc = sys_alloc_reuse;
    CHECK(pandora_gpu_bo_alloc(1, 0x4000, 12, false, &h) == EBADF && waits == 1 && !gpu_sys_bytes && pins == 1 && !bos[1].used);
    sys_alloc_ok = false; in_sys_alloc = sys_alloc_reuse;
    CHECK(pandora_gpu_bo_alloc(1, 0x4000, 12, false, &h) == EBADF && waits == 1 && !gpu_sys_bytes && pins == 1 && !bos[1].used);
    sys_alloc_ok = true; in_sys_alloc = NULL;
    CHECK(!pandora_gpu_bo_alloc(1, 0x4000, 12, false, &h) && gpu_sys_bytes == GPU_SYS_CHARGE(0x4000) && pins == 2);
    CHECK(!pandora_gpu_bo_free(1, h) && !gpu_sys_bytes && pins == 1);
    pool_full_mock = false;

    /* 4. submit: reuse at door, reuse during kalloc_data, and reuse during gpu_pace wait */
    shut_now(); CHECK(pandora_gpu_submit(1, &at, &bytes, NULL, 1, NULL, 0, &fence) == EBADF && waits == 1 && !kicks);
    in_kalloc = bump_opens_once;
    CHECK(pandora_gpu_submit(1, &at, &bytes, NULL, 1, NULL, 0, &fence) == EBADF && !kicks);
    CHECK(!pandora_gpu_bo_alloc(1, 0x4000, 12, true, &h) && !pandora_gpu_bo_map(1, h, c1_va, 3));
    gpu_seqno = 30; retired = 29; gpu_clients[1].before[1] = 30; gpu_clients[1].fence = 30;
    in_wait = pace_reuse; at = c1_va;
    CHECK(pandora_gpu_submit(1, &at, &bytes, &h, 1, NULL, 0, &fence) == EBADF && !kicks);
    gpu_clients[1].before[1] = 0; gpu_clients[1].fence = 0;

    /* 5. free: same client submits N+1 while unlocked -> retries on N+1; if N+1 sticks -> EBUSY & BO stays mapped */
    gone_step = 0; gone_stick_next = true;
    gpu_seqno = 10; retired = 9; gpu_clients[1].fence = 10;
    in_wait = free_submit_next;
    CHECK(pandora_gpu_bo_free(1, h) == EBUSY && gone_step >= 2);
    struct gpu_bo *b1 = gpu_bo_get(1, h);
    CHECK(b1 && b1->used && b1->iova == c1_va);                 /* NOT unmapped/freed on stale fence 10 */
    /* Retry where N+1 retires -> succeeds */
    gone_step = 0; gone_stick_next = false;
    gpu_seqno = 10; retired = 9; gpu_clients[1].fence = 10;
    CHECK(!pandora_gpu_bo_free(1, h) && gone_step >= 2 && !gpu_bo_get(1, h));
    in_wait = NULL;

    /* 6. free: wait times out across sleep door, fence retires before re-lock -> returns 0 (NOT stale EBUSY) */
    CHECK(!pandora_gpu_bo_alloc(1, 0x4000, 12, true, &h) && !pandora_gpu_bo_map(1, h, c1_va, 3));
    gpu_seqno = 12; retired = 11; gpu_clients[1].fence = 12;
    in_wait = free_timeout_while_shut;
    CHECK(!pandora_gpu_bo_free(1, h) && waits == 1 && !gpu_bo_get(1, h));
    in_wait = NULL;

    /* 7. free: client closed/reused while waiting -> EBADF, BO untouched */
    CHECK(!pandora_gpu_bo_alloc(1, 0x4000, 12, true, &h) && !pandora_gpu_bo_map(1, h, c1_va, 3));
    gpu_seqno = 14; retired = 13; gpu_clients[1].fence = 14;
    in_wait = close_reused_while_waiting;
    CHECK(pandora_gpu_bo_free(1, h) == EBADF && gpu_bo_get(1, h) != NULL);
    in_wait = NULL;

    /* 8. close: client reused while waiting -> no-op (new generation's client & BO stay live!) */
    const uint32_t saved_opens = gpu_clients[1].opens;
    gpu_seqno = 16; retired = 15; gpu_clients[1].fence = 16;
    in_wait = close_reused_while_waiting;
    pandora_gpu_close(1);
    in_wait = NULL;
    CHECK(gpu_clients[1].used && gpu_clients[1].opens == saved_opens + 1 && gpu_bo_get(1, h) && gpu_bo_get(1, h)->iova == c1_va);

    /* 9. close: same client submits N+1 while close waits -> zombie keeps latest fence 21 */
    gone_step = 0;
    gpu_seqno = 20; retired = 19; gpu_clients[1].fence = 20;
    in_wait = close_submit_next;
    pandora_gpu_close(1);
    in_wait = NULL;
    CHECK(!gpu_clients[1].used && gpu_zombies >= 1);
    bool found_z21 = false;
    for (unsigned i = 0; i < gpu_bo_limit; i++) {
        if (bos[i].used && bos[i].client == GPU_BO_ZOMBIE && bos[i].map_seq == 21) found_z21 = true;
    }
    CHECK(found_z21);
    retired = 21;
    gpu_bo_reap();
    CHECK(!gpu_zombies);
}

/* Blocker #3: WaitFence poll & IRQ timeout re-read + negative controls + UC Submit/SubmitManifest over sleep. */
static uint32_t probe_retire_seq;
static uint64_t probe_jump_ns;
static void probe_complete_and_expire(unsigned n) {
    if (n == 1) {
        if (probe_retire_seq) retired = probe_retire_seq;
        __atomic_fetch_add(&now_ns, probe_jump_ns, __ATOMIC_RELAXED);
    }
}
static void submits(void)
{
    CHECK(!pandora_gpu_bo_map(client, handle, va, 3));
    for (unsigned i = 0; i < 2; ++i) {
        NativeAdrenoAbiSubmitManifest m = {0};
        NativeAdrenoAbiSubmit *a = (void *)&m;
        a->buffer_count = 1; a->buffers[0].iova = va; a->buffers[0].bytes = 8; a->buffers[0].handle = handle;
        gpu_submitted_seqno = gpu_seqno = retired = a->wait_fence = i + 1;
        NativeAdrenoAbiSubmitReply r;
        const int method = i ? NativeAdrenoMethodSubmitManifest : NativeAdrenoMethodSubmit;
        shut();
        CHECK(!uc(method, client, (void *)&m, sizeof m, &r) && r.fence == i + 2 && waits == 2 && kicks == i + 1);
        CHECK(gpu_clients[client].submits == i + 1 && pandora_gpu_issued() == i + 2);
        a->wait_fence = 1ull << 32;
        CHECK(uc(method, client, (void *)&m, sizeof m, &r) == kIOReturnTimeout && kicks == i + 1);
    }

    /* Both poll (gpu_irq_on=false) and IRQ (gpu_irq_on=true) timeout exits:
     * 1st probe sees unretired -> completion + clock jump past deadline -> timeout exit re-reads -> returns 0. */
    for (int irq_mode = 0; irq_mode < 2; irq_mode++) {
        gpu_irq_on = irq_mode != 0;
        gpu_seqno = 50;

        /* Positive: completes between 1st read and timeout check -> 0 (RED on R1) */
        retired = 49; fence_probes = 0; probe_retire_seq = 50; probe_jump_ns = 10ull * NSEC_PER_MSEC;
        after_fence_probe = probe_complete_and_expire;
        CHECK(pandora_gpu_wait(50, 5ull * NSEC_PER_MSEC) == 0 && fence_probes == 2);

        /* Negative control 1: truly unretired past deadline -> ETIMEDOUT */
        retired = 49; fence_probes = 0; probe_retire_seq = 0; probe_jump_ns = 10ull * NSEC_PER_MSEC;
        CHECK(pandora_gpu_wait(50, 5ull * NSEC_PER_MSEC) == ETIMEDOUT && fence_probes == 2);

        /* Negative control 2: timeout_ns == 0 probes ONCE even if retired right after 1st probe */
        retired = 49; fence_probes = 0; probe_retire_seq = 50; probe_jump_ns = 0;
        CHECK(pandora_gpu_wait(50, 0) == ETIMEDOUT && fence_probes == 1);

        /* Negative control 3: invalid high-32-bit and future fence -> EINVAL with 0 probes */
        after_fence_probe = NULL; fence_probes = 0;
        CHECK(pandora_gpu_wait((1ull << 32) | 50, 5ull * NSEC_PER_MSEC) == EINVAL && !fence_probes);
        CHECK(pandora_gpu_wait(51, 5ull * NSEC_PER_MSEC) == EINVAL && !fence_probes);
    }
    gpu_irq_on = false;
}

/* The external display's copies: held while the look for a fault is still to come, plus DP private cmd admit (U8R #7). */
static void done_and_shut(void) { in_wait = NULL; retired = gpu_seqno; shut(); }
static void dp_check_unwritten(int n) {
    CHECK(data[0] == 0xfeedfaceu);                              /* command buffer NOT written before door opened */
    if (n == 2) { inaccessible = false; wuji_gpu_hold(false); }
}
static void copies(void)
{
    uint32_t ib = 0x12345678u;
    gpu_dp.client = client; gpu_dp.base = va; gpu_dp.va = (uintptr_t)data;
    CHECK(!pandora_gpu_bo_map(client, handle, va, 3));
    retired = gpu_seqno;
    CHECK(gpu_dp_run(&ib, 1) == ETIMEDOUT && kicks == 1);
    in_wait = done_and_shut;
    CHECK(!gpu_dp_run(&ib, 1) && waits == 2 && kicks == 2);
    /* Short admit BEFORE private command buffer write: held waits before writing data[0] */
    data[0] = 0xfeedfaceu;
    waits = 0; at_door = dp_check_unwritten; wuji_gpu_hold(true); inaccessible = true;
    in_wait = done_and_shut;
    /* done_and_shut retires & shuts again during fault check; re-open on 2nd wait */
    retired = gpu_seqno + 1;
    in_wait = NULL;
    CHECK(!gpu_dp_run(&ib, 1) && waits == 2 && data[0] == ib);
    shut(); CHECK(!gpu_dp_fault() && waits == 2);
    const uint64_t blocks[2] = {panel, panel + 0x100000};
    const char *why;
    shut(); CHECK(wuji_gpu_blocks(blocks, 0x1000, &why) == ENOTSUP && strstr(why, "another GPU") && waits == 2);
    /* Torn state: gpu_dp_run refuses ENXIO before touching gpu_dp.va or MMIO */
    gpu_bad = GPU_BAD_TLB; inaccessible = true; data[0] = 0xcafebabeu;
    CHECK(gpu_dp_run(&ib, 1) == ENXIO && data[0] == 0xcafebabeu && gpu_dp_fault());
    gpu_bad = 0; inaccessible = false;
}

/* Blocker #7: Quarantine record real fields, immutability, scanout range lock, zero MMIO when torn. */
#ifdef BEFORE_TLB
#define GPU_BO_QUARANTINE (-3)
#define GPU_BAD_TLB 4u
#endif
static void unanswered(void)
{
    static const char *const all[] = {"free", "close", "close, busy", "part of a map", "part of a map, legacy", "legacy", "scanout", "map without the scanout", "refused"};
    unsigned bad = 0;
    for (unsigned i = 0; i < sizeof all / sizeof all[0]; i++) {
        const pid_t child = fork();
        if (child) { int said; CHECK(waitpid(child, &said, 0) == child); if (said) { fprintf(stderr, "FAILED: %s\n", all[i]); bad++; } continue; }
        test_name = all[i];
        const int peer = pandora_gpu_open();
        uint64_t mine, other, page = 0x83000000, at, bytes = 8, fence, scan[] = {panel, panel + 0x1000};
        CHECK(peer == 1 && gpu_clients[peer].window == gpu_clients[client].window && !pandora_gpu_bo_import(peer, &page, 1, &pins, false, &other));
        CHECK(!pandora_gpu_bo_map(peer, other, va + 0x100000, 3) && !pandora_gpu_bo_import(client, scan, 2, &pins, false, &mine));
        const uint32_t opens = gpu_clients[client].opens;
        uint64_t *const pages = bos[0].pages;
        if (IS("part of a map") || IS("part of a map, legacy") || IS("refused")) pages[1]++;     /* the second page cannot be mapped */
        if (strstr(test_name, "legacy")) smmu_legacy = 1;
        pandora_gpu_set_noncoherent(panel, 0x2000); gpu_spare_pa = 0xa0000000;
        if (IS("map without the scanout")) CHECK(pandora_gpu_scanout(false));
        const bool early = !strstr(test_name, "close") && !IS("free") && !IS("scanout");
        pins = 7;
        silent = early && !IS("refused");
        const int rc = pandora_gpu_bo_map(client, handle, va, 3);
        if (IS("refused")) {                                    /* undone, and the SMMU knows */
            CHECK(rc == EEXIST && !bos[0].iova && !gpu_bad && !pandora_gpu_bo_free(client, handle) && pins == 6 && !pandora_gpu_bo_map(client, mine, va, 3));
            exit(0);
        }
        CHECK(early ? rc : !rc);
        silent = true;
        if (IS("free")) CHECK(pandora_gpu_bo_free(client, handle));
        if (IS("scanout")) CHECK(!pandora_gpu_scanout(false));
        if (IS("close, busy")) { gpu_seqno = 5; retired = 4; gpu_clients[client].fence = 5; }
        const int asks = accesses;
        pandora_gpu_close(client);
        silent = false; retired = gpu_seqno;                    /* it answers again: too late */
        CHECK(strstr(test_name, "close") || accesses == asks);  /* nothing else is taken apart */
        wuji_gpu_hold(true); wuji_gpu_hold(false);
        watch_once();
        CHECK(bos[0].used && bos[0].client == GPU_BO_QUARANTINE && bos[0].scope == client && bos[0].iova == va && bos[0].bytes == 0x2000);
        CHECK(bos[0].pages == pages && bos[0].ref == &pins && pins == 7 && gpu_clients[client].used && gpu_clients[client].opens == opens);
        CHECK((gpu_bad & (GPU_BAD_SMMU | GPU_BAD_TLB)) == (GPU_BAD_SMMU | GPU_BAD_TLB));
        const uint64_t want_prefix = strstr(test_name, "part") ? 0x1000ull : 0x2000ull;
        CHECK(strstr(torn_log, want_prefix == 0x1000ull ? "know 0x100000000+0x1000;" : "know 0x100000000+0x2000;"));
#ifndef BEFORE_Q
        /* Assert real resident quarantine struct fields (not just log text) and immutability. */
        const bool want_scanout_off = IS("scanout") || IS("map without the scanout");
        CHECK(gpu_quarantine.latched && gpu_quarantine.scanout_off == want_scanout_off);
        CHECK(gpu_quarantine.client == client && gpu_quarantine.opens == opens && gpu_quarantine.window == gpu_clients[client].window);
        CHECK(gpu_quarantine.iova == va && gpu_quarantine.bytes == 0x2000 && gpu_quarantine.prefix == want_prefix);
        CHECK(gpu_quarantine.spare_pa == gpu_spare_pa && gpu_quarantine.nc_lo == panel && gpu_quarantine.nc_hi == panel + 0x2000);
        struct gpu_bo decoy = {.used = true, .client = peer, .iova = va + 0x100000, .bytes = 0x1000};
        gpu_bo_quarantine(&decoy);                              /* second fault must NOT overwrite first record */
        CHECK(gpu_quarantine.client == client && gpu_quarantine.iova == va && gpu_quarantine.prefix == want_prefix);
#endif
        /* Scanout range cannot be modified after quarantine (U8R #7). */
        pandora_gpu_set_noncoherent(0xdead0000ull, 0x4000);
        CHECK(gpu_nc_lo == panel && gpu_nc_hi == panel + 0x2000);
        const uint32_t next = gpu_smmu.tnext;
        accesses = 0;
        inaccessible = true;                                    /* even NOT held: zero MMIO in torn state */
        CHECK(pandora_gpu_timestamp() == 0 && gpu_dp_fault() && !wuji_gpu_up() && !wuji_gpu_woke() && wuji_gpu_there() == ENXIO);
        watch_once();
        at = va + 0x100000;
        CHECK(pandora_gpu_open() < 0 && pandora_gpu_bo_map(peer, other, va, 3) && pandora_gpu_bo_free(peer, other) && !pandora_gpu_scanout(true) && !pandora_gpu_scanout(false));
        CHECK(pandora_gpu_bo_alloc(peer, 0x4000, 12, true, &mine) && !pooled && pandora_gpu_bo_import(peer, &page, 1, &pins, false, &mine));
        CHECK(pandora_gpu_submit(peer, &at, &bytes, NULL, 1, NULL, 0, &fence) && !kicks && pandora_gpu_bo_free(client, handle));
        pandora_gpu_close(peer);
        CHECK(gpu_clients[peer].used && bos[1].iova == at && gpu_smmu.tnext == next && !accesses && pins == 7);
        CHECK(!wuji_gpu_quiet() && !wuji_gpu_worked());
        wuji_gpu_hold(true);
        CHECK(!wuji_gpu_quiet() && gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == ENOTSUP && (view()->flags & WUJI_GPU_BAD));
        exit(0);
    }
    if (bad) exit(1);
}

/* Blocker #4: voting threads, pre-sleep door-close race, GT serialization & PARKING exclusion, baseline resets. */
static struct { const char *name; void (*thread)(void *, int); bool in_vote; bool end_gt; } voter;
static bool parked;
static void behind_the_door(unsigned n) { CHECK(!"a vote behind the door"); }
static void shut_in_vote(unsigned n)                            /* the GMU has the vote, its ack is not there yet */
{
    on_vote = behind_the_door;
    watch_once();
    wuji_gpu_hold(true);
    CHECK(!wuji_gpu_quiet() && gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == ENOTSUP);
}
static void park_if_quiet(void)
{
    if (gpu_held && !parked && wuji_gpu_quiet()) {
        const bool gt_busy = voter.thread == gpu_test_thread && !voter.end_gt;
        if (gpu_level_unknown || gt_busy) CHECK(gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == ENOTSUP);
        else CHECK(!gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) && !gate(WUJI_GPU_PARKING, WUJI_GPU_OFF));
        parked = inaccessible = true;
    }
}
static void beside(uint64_t ms)
{
    if (voter.thread == gpu_test_thread && AT(0.15)) CHECK(!put(V(10, 3, 0, 0, 0)));
    if (voter.end_gt && AT(1.5)) CHECK(!put(0));                /* release GT lease so it returns home and settles */
    if (!voter.in_vote && AT(2.503)) { wuji_gpu_hold(true); CHECK(wuji_gpu_quiet()); }        /* between two looks */
    park_if_quiet();
}
static void waits_there(int n) { if (n == 1) park_if_quiet(); CHECK(parked && n < 4); if (n == 3) longjmp(done, 1); }
static void voters(void)
{
    static const typeof(voter) all[] = {
        {"DCVS", gpu_dcvs_thread, false, false}, {"DCVS, in a vote", gpu_dcvs_thread, true, false},
        {"governor", gpu_gov_thread, false, false}, {"governor, in a vote", gpu_gov_thread, true, false},
        {"test (leased)", gpu_test_thread, false, false}, {"test, in a vote (leased)", gpu_test_thread, true, false},
        {"test (settled)", gpu_test_thread, false, true},
        {"a lost vote", gpu_dcvs_thread, true, false},
        {"the busy row", gpu_busy_thread, false, false}, {"the busy row after a lost vote", gpu_dcvs_thread, false, false},
    };
    for (unsigned i = 0; i < sizeof all / sizeof all[0]; i++) {
        voter = all[i];
        good(); parked = inaccessible = false; waits = 0; at_door = waits_there; gpu_bg = 1; gpu_fixed_perf = 9;
#ifndef BEFORE_GT_DONE
        gpu_bg_epoch = gpu_epoch;
#endif
        __atomic_store_n(&gpu_view.state, WUJI_GPU_RUN, __ATOMIC_RELEASE); gpu_held = false;
        if (voter.in_vote) on_vote = shut_in_vote;
        if (strstr(voter.name, "lost")) lose_from = 1;
        run(voter.name, voter.thread, 60000, beside);
        CHECK(parked && waits == 3);
    }
}

/* Pre-sleep door close race (single close so epoch only bumps once) & separate double-close test. */
static bool presleep_fired, presleep_double;
static unsigned presleep_opens;
static void reopen_presleep(int n) {
    presleep_opens++;
    if (presleep_double && n == 1) { wuji_gpu_hold(false); wuji_gpu_hold(true); }   /* re-shut before wake completes */
    else { inaccessible = false; wuji_gpu_hold(false); }
}
static void close_before_200ms_sleep(const char *line) {
    if (!presleep_fired && (strstr(line, "VOTE LOST") || strstr(line, "GT 1:"))) {
        presleep_fired = true;
        waits = 0; presleep_opens = 0; at_door = reopen_presleep;
        wuji_gpu_hold(true);                                    /* closes BEFORE gpu_bg_sleep(200) is entered! */
        inaccessible = true;
    }
}
static void round_between(uint64_t ms)
{
    if (!IS("lost") && AT(0.15)) CHECK(!put(V(10, 3, 0, 0, 0) | (IS("test, quiet") ? GT_QUIET : 0)));
    if (AT(IS("lost") ? 1.1 : 0.25)) {                          /* its line is out, the vote is 200 ms away */
        wuji_gpu_hold(true);
        CHECK(wuji_gpu_quiet());
        /* U8R #4: active/pending GT MUST refuse PARKING (unlike lost which also refuses). */
        CHECK(gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == ENOTSUP);
        wuji_gpu_hold(false);
    }
}
static void work(uint64_t ms) {
    if (ms % 8 == 0 && !gpu_held) { gpu_seqno++; retired = gpu_seqno; }
    if (AT(3)) {
        if (voter.thread == gpu_dcvs_thread) gpu_dcvs_kick = 1;
        if (voter.thread == gpu_gov_thread) gpu_frame_longest_abs = 50ull * NSEC_PER_MSEC;
        wuji_gpu_hold(true);
    }
}
static unsigned votes_then;
static void an_hour(int n)                                      /* the counter says anything after it: here, that the GPU was busy all the time */
{
    now_ns += 3600 * NSEC_PER_SEC; busy_ticks += 3600 * 19200000ull; end_ns = now_ns + (voter.thread == gpu_busy_thread ? 28 : 1) * NSEC_PER_SEC;
    wuji_cpu_thermal_at = native_battery_at = now_ns;
    votes_then = nsent; wuji_gpu_hold(false);
}
static void gt_put_events(uint64_t ms) {
    if (AT(0.15)) CHECK(!put(V(10, 3, 0, 0, 0) | (IS("test, quiet, presleep") ? GT_QUIET : 0)));
}
static void rounds(void)
{
    /* 1. Pre-sleep close race (door closes BEFORE gpu_bg_sleep(200), single open AND double-close): NO stale 500 MHz retry! */
    for (int dbl = 0; dbl < 2; dbl++) {
        good(); gpu_bg = 1; lose_from = 1; presleep_fired = false; presleep_double = dbl != 0; on_say = close_before_200ms_sleep;
#ifndef BEFORE_GT_DONE
        gpu_bg_epoch = gpu_epoch;
#endif
        run(dbl ? "lost, presleep, double" : "lost, presleep", gpu_dcvs_thread, 1500, NULL);
        on_say = NULL;
        CHECK(presleep_fired && presleep_opens == (unsigned)(dbl ? 2 : 1) && nsent == 1 && gpu_level_unknown);
    }

    /* 2. Pre-sleep close race in gpu_test_vote (normal & quiet): drops stale GT 1 vote, re-evaluates GT 2 at >= 5500 ms */
    for (unsigned quiet = 0; quiet < 2; quiet++) {
        good(); gpu_bg = 1; presleep_fired = false; presleep_double = false; on_say = close_before_200ms_sleep;
#ifndef BEFORE_GT_DONE
        gpu_bg_epoch = gpu_epoch;
#endif
        run(quiet ? "test, quiet, presleep" : "test, presleep", gpu_test_thread, 1500, gt_put_events);
        on_say = NULL;
        CHECK(presleep_fired && presleep_opens == 1 && nsent == 1 && sent[0].perf == 10 && sent[0].ms >= 5500);
    }

    /* 3. Mid-sleep round_between (H:482-486 fixed: GT refuses PARKING while leased/pending) */
    good(); gpu_bg = 1; lose_from = 1;
#ifndef BEFORE_GT_DONE
    gpu_bg_epoch = gpu_epoch;
#endif
    run("lost", gpu_dcvs_thread, 1500, round_between);
    CHECK(nsent == 1 && gpu_level_unknown);
    for (unsigned quiet = 0; quiet < 2; quiet++) {
        good(); gpu_bg = 1;
#ifndef BEFORE_GT_DONE
        gpu_bg_epoch = gpu_epoch;
#endif
        run(quiet ? "test, quiet" : "test", gpu_test_thread, 1500, round_between);
        CHECK(nsent == 1 && sent[0].perf == 10 && sent[0].ms >= 5600);
    }

    /* 4. GT sysctl mailbox write serialized with door + refused on torn + pending write refuses PARKING */
    gt_state = GT_ON; gt_cap = 16; gt_mail = 0;
#ifndef BEFORE_GT_DONE
    gt_done = 0;
#endif
    shut(); CHECK(!put(V(9, 2, 0, 0, 0)) && waits == 2);        /* waited at door before writing gt_mail */
    wuji_gpu_hold(true); gpu_bg = 0;
    CHECK(gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) == ENOTSUP);     /* pending mail (gt_mail != gt_done) refuses PARKING */
    wuji_gpu_hold(false);
    gpu_bad = GPU_BAD_TLB;
    CHECK(put(V(9, 2, 0, 0, 0)) == ENXIO);                      /* torn refuses GT write */
    gpu_bad = 0; gt_mail = 0;
#ifndef BEFORE_GT_DONE
    gt_done = 0;
#endif

    /* 5. Fault latched triggers gpu_vote_lost without sending 500 MHz retry */
    good(); gpu_bg = 1; fsr = 0x402;
#ifndef BEFORE_GT_DONE
    gpu_bg_epoch = gpu_epoch;
#endif
    run("fault", gpu_dcvs_thread, 1500, NULL);
    CHECK(nsent == 0 && (gpu_bad & GPU_BAD_SMMU) && gpu_level_unknown);

    /* 6. Cross-epoch baseline resets (DCVS kick/window, gov longest_abs/submitted, busy row) */
    static const typeof(voter) all[] = {{"DCVS over a sleep", gpu_dcvs_thread}, {"governor over a sleep", gpu_gov_thread}, {"busy row over a sleep", gpu_busy_thread}};
    for (unsigned i = 0; i < 3; i++) {
        voter = all[i]; good(); gpu_bg = 1; gpu_fixed_perf = 3; busy_percent = 30; at_door = an_hour; votes_then = 0;
#ifndef BEFORE_GT_DONE
        gpu_bg_epoch = gpu_epoch;
#endif
        run(voter.name, voter.thread, 60000, work);
        for (unsigned k = votes_then; k < nsent; k++) CHECK(sent[k].perf <= (i == 0 ? 6u : 10u));
        if (i == 0) CHECK(!gpu_dcvs_kick);
        if (i == 1) CHECK(!gpu_frame_longest_abs);
        if (i == 2) CHECK(strstr(last_log, "busiest second 30%"));
    }
}

/* Blocker #8: display reader paths (WujiDpuPresent / WujiExtDisplay / WujiAdrenoPublish) under lock contention & OFF. */
static bool lock_holder_ready, lock_holder_done;
static void *hold_gpu_lock_thread(void *arg) {
    (void)arg;
    lck_mtx_lock(&gpu_lock);
    __atomic_store_n(&lock_holder_ready, true, __ATOMIC_RELEASE);
    while (!__atomic_load_n(&lock_holder_done, __ATOMIC_ACQUIRE)) usleep(1000);
    lck_mtx_unlock(&gpu_lock);
    return NULL;
}
static void readers(void)
{
    uint32_t last = 99;
    gpu_submitted_seqno = 0; gpu_sub_abs[0] = 0;
    CHECK(pandora_gpu_issued() == 0 && !pandora_gpu_last(&last) && last == 0);
    gpu_sub_abs[0] = 12345;                                     /* wrapped 2^32 submissions: fence 0 is valid */
    CHECK(pandora_gpu_last(&last) && last == 0);

    gpu_submitted_seqno = gpu_seqno = retired = 77;
    wuji_gpu_hold(true);
    CHECK(!gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) && !gate(WUJI_GPU_PARKING, WUJI_GPU_OFF));
    inaccessible = true; accesses = 0;
    pthread_t t;
    lock_holder_ready = lock_holder_done = false;
    pthread_create(&t, NULL, hold_gpu_lock_thread, NULL);
    while (!__atomic_load_n(&lock_holder_ready, __ATOMIC_ACQUIRE)) usleep(500);

    /* WujiDpuPresent: pandora_gpu_issued() + pandora_gpu_wait(f, 50ms) */
    const uint32_t dpu_f = pandora_gpu_issued();
    CHECK(dpu_f == 77 && pandora_gpu_wait(dpu_f, 50ull * NSEC_PER_MSEC) == 0);
    /* WujiExtDisplay: pandora_gpu_last(&f) + pandora_gpu_wait(f, 0) */
    uint32_t ext_f = 0;
    CHECK(pandora_gpu_last(&ext_f) && ext_f == 77 && pandora_gpu_wait(ext_f, 0) == 0);
    retired = 76;
    CHECK(pandora_gpu_wait(ext_f, 0) == ETIMEDOUT && pandora_gpu_wait(78, 0) == EINVAL);
    /* WujiAdrenoPublish: pandora_gpu_issued() */
    CHECK(pandora_gpu_issued() == 77);
    /* OFF state quiet check also lock-free */
    CHECK(wuji_gpu_quiet() && !accesses);

    __atomic_store_n(&lock_holder_done, true, __ATOMIC_RELEASE);
    pthread_join(t, NULL);
}

/* Clients on four threads, and one that votes, while the machine goes to sleep and comes back; in between the GPU is off. */
static bool enough;
static void *user(void *arg)
{
    const int c = pandora_gpu_open();
    assert(c >= 0);
    uint64_t at = gpu_clients[c].va_start + ((uint64_t)(uintptr_t)arg << 24), page = 0x83000000 + ((uint64_t)(uintptr_t)arg << 12);
    while (!__atomic_load_n(&enough, __ATOMIC_ACQUIRE)) {
        uint64_t h, fence, bytes = 8;
        assert(!pandora_gpu_bo_import(c, &page, 1, NULL, false, &h) && !pandora_gpu_bo_map(c, h, at, 3));
        assert(!pandora_gpu_submit(c, &at, &bytes, &h, 1, NULL, 0, &fence));
        (void)pandora_gpu_timestamp();
        assert(!pandora_gpu_bo_free(c, h));
    }
    return NULL;
}
static void *votes(void *arg) { while (!__atomic_load_n(&enough, __ATOMIC_ACQUIRE)) { touch(); (void)gpu_bg_sleep(1); } return NULL; }
static void sleeps(void)
{
    pthread_t t[5];
    threaded = true; retired = ring_mem[1] = 1000000000;       /* whatever is submitted is done */
    for (uintptr_t i = 0; i < 4; i++) pthread_create(&t[i], NULL, user, (void *)(i + 1));
    gpu_bg = 1;
#ifndef BEFORE_GT_DONE
    gpu_bg_epoch = gpu_epoch;
#endif
    pthread_create(&t[4], NULL, votes, NULL);
    unsigned rounds = 0;
    for (unsigned k = 0; k < 20000 && rounds < 300; k++) {
        wuji_gpu_hold(true);
        if (wuji_gpu_quiet() && !gate(WUJI_GPU_RUN, WUJI_GPU_PARKING)) {
            __atomic_store_n(&inaccessible, true, __ATOMIC_RELEASE);
            for (unsigned spin = 0; spin < 2000; spin++) assert(!wuji_gpu_up() && !wuji_gpu_worked());
            __atomic_store_n(&inaccessible, false, __ATOMIC_RELEASE);
            assert(!gate(WUJI_GPU_PARKING, WUJI_GPU_READY));
            rounds++;
        }
        wuji_gpu_hold(false);
        sched_yield();
    }
    __atomic_store_n(&enough, true, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < 5; i++) pthread_join(t[i], NULL);
    fprintf(stderr, "%u rounds, %d submissions\n", rounds, kicks);
    CHECK(rounds == 300 && kicks);
}

/* Blocker #8: UC noncoherent range concurrency under TSan/ASan across door transitions. */
static void *nc_writer(void *arg) {
    (void)arg;
    for (unsigned i = 0; !__atomic_load_n(&enough, __ATOMIC_ACQUIRE); i++) {
        pandora_gpu_set_noncoherent((i & 1) ? panel : (panel + 0x100000ull), 0x2000);
        sched_yield();
    }
    return NULL;
}
static void *nc_mapper(void *arg) {
    (void)arg;
    const int c = pandora_gpu_open();
    assert(c >= 0);
    uint64_t at = gpu_clients[c].va_start, page = panel;
    while (!__atomic_load_n(&enough, __ATOMIC_ACQUIRE)) {
        uint64_t h = 0;
        assert(!pandora_gpu_bo_import(c, &page, 1, NULL, false, &h));
        assert(!pandora_gpu_bo_map(c, h, at, 3));
        assert(!pandora_gpu_bo_free(c, h));
    }
    pandora_gpu_close(c);
    return NULL;
}
static void nc_threads(void)
{
    pthread_t tw, tm;
    threaded = true; retired = ring_mem[1] = 1000000000;
    gpu_coherent = gpu_hw_coherent = gpu_import_rw_coherent = 1;
    pmap_valid_mock = true;
    pandora_gpu_set_noncoherent(panel, 0x2000);
    pthread_create(&tw, NULL, nc_writer, NULL);
    pthread_create(&tm, NULL, nc_mapper, NULL);
    for (unsigned k = 0; k < 200; k++) {
        wuji_gpu_hold(true);
        lck_mtx_lock(&gpu_lock);
        CHECK(gpu_nc_hi - gpu_nc_lo == 0x2000 && (gpu_nc_lo == panel || gpu_nc_lo == panel + 0x100000ull));
        lck_mtx_unlock(&gpu_lock);
        wuji_gpu_hold(false);
        usleep(100);
    }
    __atomic_store_n(&enough, true, __ATOMIC_RELEASE);
    pthread_join(tw, NULL);
    pthread_join(tm, NULL);
}

/* Blocker #7: Two-layer IRQ gate, direct-call negative control, real storm limit, and 500-submit silent refusal. */
#define LINE(x) CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_QUERY) == (x))
enum { LINE_ON = WUJI_GPU_IRQ_ATTACHED | WUJI_GPU_IRQ_ON | 2u << WUJI_GPU_IRQ_SHIFT, LINE_OFF = WUJI_GPU_IRQ_ATTACHED | 3u << WUJI_GPU_IRQ_SHIFT };
#ifdef BEFORE_IRQ2
#define LINE_DEPTH 1u
#else
#define LINE_DEPTH 2u
#endif
static void close_inside(void)
{
    in_irq = NULL;
    LINE(LINE_ON | LINE_DEPTH);
    CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_CLOSE) == (WUJI_GPU_IRQ_CLOSED | LINE_ON | LINE_DEPTH));
    CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_OPEN) == WUJI_GPU_IRQ_ERROR);            /* handler still in there */
    LINE(WUJI_GPU_IRQ_CLOSED | LINE_ON | LINE_DEPTH);
    wuji_gpu_irq(NULL);                                                         /* no other one gets in */
    LINE(WUJI_GPU_IRQ_CLOSED | LINE_ON | LINE_DEPTH);
}
static void line(void)
{
    LINE(0);
    irq_second_abs = NSEC_PER_SEC; irq_window_abs = now_ns; irq_attached = true; gpu_irq_state = 2; gpu_irq_on = true;
    LINE(LINE_ON);
    int_status = RBBM_INT_CP_CACHE_FLUSH_TS;
    wuji_gpu_irq(NULL);
    CHECK(gpu_irq_count == 1 && gpu_irq_fences == 1 && irq_in_window == 1);
    in_irq = close_inside;
    wuji_gpu_irq(NULL);
    LINE(WUJI_GPU_IRQ_CLOSED | LINE_ON);
    CHECK(gpu_irq_count == 2 && irq_in_window == 2);
    irq_in_window = WUJI_GPU_IRQ_STORM; gpu_irq_empty_run = 63; int_status = 0; inaccessible = true;
    accesses = 0;
    for (unsigned i = 0; i < 30000; i++) wuji_gpu_irq(NULL);
    /* Direct-call negative control: pandora_gpu_irq() while closed reads zero registers (U8R #7). */
    for (unsigned i = 0; i < 10; i++) CHECK(pandora_gpu_irq() == 0);
    CHECK(!accesses && gpu_irq_count == 2 && !gpu_irq_empty && gpu_irq_empty_run == 63 && irq_in_window == WUJI_GPU_IRQ_STORM && !masked && !irq_storms);
    CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_CLOSE) == (WUJI_GPU_IRQ_CLOSED | LINE_ON));
    for (uint32_t bit = 3; bit; bit <<= 1) { CHECK(wuji_gpu_irq_v2(bit) == WUJI_GPU_IRQ_ERROR); LINE(WUJI_GPU_IRQ_CLOSED | LINE_ON); }
    CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_OPEN) == LINE_ON);
    CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_OPEN) == WUJI_GPU_IRQ_ERROR);            /* it is not closed */
#ifndef BEFORE_IRQ2
    /* Nested mid-call close: outer entered (depth 1), close sets CLOSED, inner returns -1 zero MMIO. */
    CHECK(wuji_gpu_irq_enter());
    CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_CLOSE) == (WUJI_GPU_IRQ_CLOSED | LINE_ON | 1));
    accesses = 0;
    CHECK(pandora_gpu_irq_gate() == -1 && !accesses);
    wuji_gpu_irq_exit();
    LINE(WUJI_GPU_IRQ_CLOSED | LINE_ON);
    CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_OPEN) == LINE_ON);
#endif
    inaccessible = false;
    /* Real storm limit (20000 ok, 20001st masks and refuses) in isolated child */
    {
        const pid_t c = fork();
        if (!c) {
            int_status = RBBM_INT_CP_CACHE_FLUSH_TS;
            for (unsigned i = 0; i < WUJI_GPU_IRQ_STORM; i++) wuji_gpu_irq(NULL);
            LINE(LINE_ON); CHECK(!masked && !irq_storms && irq_in_window == WUJI_GPU_IRQ_STORM);
            wuji_gpu_irq(NULL);
            LINE(LINE_OFF); CHECK(masked == 1 && irq_storms == 1);
            CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_CLOSE) == (WUJI_GPU_IRQ_CLOSED | LINE_OFF) && wuji_gpu_irq_v2(WUJI_GPU_IRQ_OPEN) == LINE_OFF);
            exit(0);
        }
        int st = 0; CHECK(waitpid(c, &st, 0) == c && st == 0);
    }
    /* 500-submit silent refusal (0 IRQs + missed waits) in isolated child */
    {
        const pid_t c = fork();
        if (!c) {
            gpu_irq_count = 0; gpu_wait_missed = 1;
            wuji_gpu_irq_report(499);
            LINE(LINE_ON); CHECK(!masked);
            wuji_gpu_irq_report(500);
            LINE(LINE_OFF); CHECK(masked == 1);
            CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_CLOSE) == (WUJI_GPU_IRQ_CLOSED | LINE_OFF) && wuji_gpu_irq_v2(WUJI_GPU_IRQ_OPEN) == LINE_OFF);
            exit(0);
        }
        int st = 0; CHECK(waitpid(c, &st, 0) == c && st == 0);
    }
    for (unsigned i = 0; i < 63; i++) wuji_gpu_irq(NULL);
    LINE(LINE_ON); CHECK(!masked && irq_in_window == 63);
    wuji_gpu_irq(NULL);                                                         /* 64 empty ones in a row: given up */
    LINE(LINE_OFF); CHECK(masked == 1);
    CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_CLOSE) == (WUJI_GPU_IRQ_CLOSED | LINE_OFF) && wuji_gpu_irq_v2(WUJI_GPU_IRQ_OPEN) == LINE_OFF);
#ifndef BEFORE_IRQ
#ifdef BEFORE_IRQ2
    irq_gate = WUJI_GPU_IRQ_COUNT;
#else
    wuji_gpu_irq_gate = WUJI_GPU_IRQ_COUNT;
#endif
    inaccessible = true;                                                        /* no count is left */
    wuji_gpu_irq(NULL);
    LINE(LINE_OFF | WUJI_GPU_IRQ_COUNT);
#endif
}
/* The interrupt on its own core, all the time. */
static void *fires(void *arg) { while (!__atomic_load_n(&enough, __ATOMIC_ACQUIRE)) wuji_gpu_irq(NULL); return NULL; }
static void line_threads(void)
{
    pthread_t t;
    threaded = true; irq_attached = true; gpu_irq_state = 2; gpu_irq_on = true; int_status = RBBM_INT_CP_CACHE_FLUSH_TS;
    pthread_create(&t, NULL, fires, NULL);
    uint64_t seen = 0;
    for (unsigned round = 0; round < 3000; round++) {
        uint32_t now = wuji_gpu_irq_v2(WUJI_GPU_IRQ_CLOSE);
        while (now & WUJI_GPU_IRQ_COUNT) { CHECK(now != WUJI_GPU_IRQ_ERROR); sched_yield(); now = wuji_gpu_irq_v2(WUJI_GPU_IRQ_QUERY); }
        __atomic_store_n(&inaccessible, true, __ATOMIC_RELEASE);
        const uint64_t n = gpu_irq_count;
        for (volatile unsigned spin = 0; spin < 500; spin++) { }
        CHECK(gpu_irq_count == n);
        seen = n;
        __atomic_store_n(&inaccessible, false, __ATOMIC_RELEASE);
        CHECK(wuji_gpu_irq_v2(WUJI_GPU_IRQ_OPEN) == LINE_ON);
        for (volatile unsigned spin = 0; spin < 500; spin++) { }
    }
    __atomic_store_n(&enough, true, __ATOMIC_RELEASE);
    pthread_join(t, NULL);
    CHECK(seen && gpu_irq_count && !masked);
}

/* Blocker #5: AOSS mailbox under shared lock, timeout stays in box, late-answer & subsequent sender, and standalone nolock refusal. */
#ifndef NOLOCK
static unsigned looks, open_at, answer_at;
static void mailbox(void)
{
    CHECK(!lck_mtx_try_lock(&wuji_aoss_lock));                  /* nobody else comes in between */
    if (++looks == open_at) box[5] = 0xffff;
    if (looks == answer_at) box[16] = 0;
}
static bool mail(unsigned opens, unsigned answers, uint32_t there)
{
    memset(box, 0, sizeof box); looks = 0; open_at = opens; answer_at = answers; ipcc[3] = 7; in_wait = mailbox;
    box[0] = 0x4d41494c; box[1] = 1; box[9] = box[10] = box[11] = box[12] = 0xffff; box[13] = 128; box[14] = 64; box[16] = there;
    const bool ok = gpu_aoss_acd();
    in_wait = NULL;
    CHECK(lck_mtx_try_lock(&wuji_aoss_lock)); lck_mtx_unlock(&wuji_aoss_lock);
    return ok;
}
static void dummy_kick(void *ctx) { (void)ctx; ipcc[3] = 0; }
static void mails(void)
{
    static const char text[] = "{class: gpu, res: acd, val: 1}";
    CHECK(mail(3, 8, 0) && looks == 8 && !box[16] && !memcmp(box + 17, text, sizeof text));
    CHECK(!mail(3, 0, 0) && box[16] == QCOM_QMP_MESSAGE && !memcmp(box + 17, text, sizeof text));
    /* Late-answer & subsequent-sender test: while GPU's unanswered message sits in box[16], another sender sees Busy and does NOT overwrite. */
    QcomQmp other;
    qcom_qmp_init(&other, (volatile uint32_t *)box, 0x400, dummy_kick, NULL);
    CHECK(qcom_qmp_step(&other) == QcomQmpOpen);
    CHECK(qcom_qmp_send(&other, "{class: audio, val: 1}") == QcomQmpBusy);
    CHECK(box[16] == QCOM_QMP_MESSAGE && !memcmp(box + 17, text, sizeof text));
    /* AOP late-clears box[16] = 0 -> subsequent sender now succeeds cleanly. */
    box[16] = 0;
    CHECK(qcom_qmp_send(&other, "{class: audio, val: 1}") == QcomQmpSending);
    box[16] = 0;
    CHECK(qcom_qmp_step(&other) == QcomQmpOpen);

    CHECK(!mail(3, 0, 20) && box[16] == 20 && !box[17]);        /* somebody's is in there: not written over */
    CHECK(!mail(0, 0, 0) && !box[16] && !box[17]);              /* the channel does not open */
}
#else
static void mail_nolock(void)
{
    memset(box, 0x5a, sizeof box);
    memset(ipcc, 0x5a, sizeof ipcc);
    aoss_maps = 0;
    CHECK(!gpu_aoss_acd());
    CHECK(aoss_maps == 0);                                      /* zero mapping when wuji_aoss_lock is absent */
    for (unsigned i = 0; i < 256; i++) CHECK(box[i] == 0x5a5a5a5au && ipcc[i] == 0x5a5a5a5au);
    CHECK(!(view()->flags & WUJI_GPU_LOCKS) && !(view()->flags & WUJI_GPU_AOSS_ACCEPTED));
}
#endif

/* Blocker #1: WujiDeepGpu.c — bit0==1 && bit31==0, conflicting flags, pre/post-cache PROT_NONE non-read, deadline & back look. */
#ifndef SLEEP_LINK
static int rests_look(uint32_t limit, struct wuji_deep_look *look) {
    memset(look, 0, sizeof *look);
    const int rc = wuji_deep_gpu.rest(limit, look);
    CHECK(look->step);
    return rc;
}
static int rests(uint32_t limit) { struct wuji_deep_look look; return rests_look(limit, &look); }
static uint64_t ticks_step_on_gcc;
static void bump_ticks_on_gcc(void) { mock_ticks += ticks_step_on_gcc; }
static unsigned ticks_calls_limit;
static uint64_t ticks_jump_on_call;
static void bump_ticks_late(void) { if (ticks_calls_limit && --ticks_calls_limit == 0) mock_ticks += ticks_jump_on_call; }

static void component(void)
{
    enum { ON = 1u << 31 };                                     /* domain PWR_ON / clock branch CLK_OFF */
    domains_page = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    CHECK(domains_page != MAP_FAILED);
    domains_page[0] = domains_page[5] = 0;

    /* Running GPU: never ENXIO regardless of gcc */
    gcc = 1;
    CHECK(rests(1000) == ENOTSUP);
    gcc = ON;
    CHECK(rests(1000) == ENOTSUP);
    wuji_gpu_hold(true); CHECK(rests(1000) == ENOTSUP);
    CHECK(!gate(WUJI_GPU_RUN, WUJI_GPU_PARKING) && rests(1000) == ENOTSUP && !gate(WUJI_GPU_PARKING, WUJI_GPU_OFF) && rests(1000) == ENOTSUP);
    __atomic_store_n(&gpu_view.state, WUJI_GPU_RUN, __ATOMIC_RELEASE); wuji_gpu_hold(false);
    gpu_full = false; CHECK(rests(1000) == ENOTSUP);
    CHECK(!mapped);

    /* Disabled GPU with conflicting flags (FULL / BAD / non-RUN state): ENOTSUP even with valid gcc=1 & off domains! */
    level = 0; gcc = 1u;
    gpu_full = true; CHECK(rests(1000) == ENOTSUP && !mapped);
    gpu_full = false; gpu_bad = GPU_BAD_GMU; CHECK(rests(1000) == ENOTSUP && !mapped);
    gpu_bad = 0; __atomic_store_n(&gpu_view.state, WUJI_GPU_OFF, __ATOMIC_RELEASE);
    CHECK(rests(1000) == ENOTSUP && !mapped);
    __atomic_store_n(&gpu_view.state, WUJI_GPU_RUN, __ATOMIC_RELEASE);

    /* Zero budget -> ETIMEDOUT before touching hardware */
    struct wuji_deep_look look;
    CHECK(rests_look(0, &look) == ETIMEDOUT && look.step == 1 && !mapped);

    /* Pre-cache non-dereference: PROT_NONE page; gcc=0, ON, ON|1, ~0u MUST return ENOTSUP without mapping or reading domain */
    CHECK(mprotect(domains_page, 4096, PROT_NONE) == 0);
    const uint32_t bad_gcc[] = {0u, ON, ON | 1u, ~0u};
    for (unsigned i = 0; i < 4; i++) { gcc = bad_gcc[i]; CHECK(rests(1000) == ENOTSUP && !mapped); }

    /* Valid bus clock (bit0==1 && bit31==0): 9 combinations of domains[0], domains[5] -> ONLY (0,0) is ENXIO */
    CHECK(mprotect(domains_page, 4096, PROT_READ | PROT_WRITE) == 0);
    gcc = 1u;
    for (unsigned i = 0; i < 9; i++) {
        static const uint32_t says[3] = {0, ON, ~0u};
        domains_page[0] = says[i % 3]; domains_page[5] = says[i / 3];
        CHECK(rests(1000) == (i ? ENOTSUP : ENXIO) && mapped == 1);
    }

    /* Post-cache non-dereference: domain is now cached, set page back to PROT_NONE; bad gcc MUST NOT touch cached domain! */
    CHECK(mprotect(domains_page, 4096, PROT_NONE) == 0);
    for (unsigned i = 0; i < 4; i++) { gcc = bad_gcc[i]; CHECK(rests(1000) == ENOTSUP && mapped == 1); }

    /* Positive-budget deadline expiry (during gcc read and after domain read) & UINT64_MAX overflow safety */
    CHECK(mprotect(domains_page, 4096, PROT_READ | PROT_WRITE) == 0);
    domains_page[0] = domains_page[5] = 0; gcc = 1u;
    ticks_step_on_gcc = 60ull * 19200ull; on_gcc = bump_ticks_on_gcc;
    CHECK(rests_look(50, &look) == ETIMEDOUT && look.step == 3);
    on_gcc = NULL;
    /* Advance ticks right after domain read (last gpu_expired check) */
    ticks_calls_limit = 5; ticks_jump_on_call = 60ull * 19200ull; on_ticks = bump_ticks_late;
    CHECK(rests_look(50, &look) == ETIMEDOUT && look.step == 3);
    on_ticks = NULL;
    /* Near UINT64_MAX saturation: must not wrap and falsely time out */
    mock_ticks = UINT64_MAX - 100ull;
    CHECK(rests(1000) == ENXIO);
    mock_ticks = 1000ull * 19200000ull;

    /* off() and back() first-cause look + zero/positive timeout */
    CHECK(wuji_deep_gpu.off() == ENOTSUP);
    memset(&look, 0, sizeof look);
    CHECK(wuji_deep_gpu.back(1000, &look) == ENOTSUP && look.step == 10 && look.value[0] == WUJI_GPU_RUN &&
          look.value[1] == view()->flags && look.value[2] == 1000 && look.value[3] == 0);
    memset(&look, 0, sizeof look);
    CHECK(wuji_deep_gpu.back(0, &look) == ETIMEDOUT && look.step == 10 && look.value[2] == 0);
    ticks_calls_limit = 2; ticks_jump_on_call = 60ull * 19200ull; on_ticks = bump_ticks_late;
    memset(&look, 0, sizeof look);
    CHECK(wuji_deep_gpu.back(50, &look) == ETIMEDOUT && look.step == 10 && look.value[2] == 50);
    on_ticks = NULL;

    accesses = 0; domains_page[0] = ON;
    CHECK(rests(1000) == ENOTSUP && !accesses);
    munmap(domains_page, 4096);
}
#endif

#ifdef SLEEP_LINK
void sleep_gpu_init(int boot_level, bool full) {
    setup();
    threaded = true;
    level = boot_level;
    gpu_ready = boot_level > 0;
    __atomic_store_n(&gpu_full, full, __ATOMIC_RELEASE);
    gpu_seqno = 0;
    retired = ring_mem[1] = 0;
    fsr = 0x400;
    gpu_bad = 0;
    gpu_level_unknown = false;
    __atomic_store_n(&inaccessible, false, __ATOMIC_RELEASE);
}
void sleep_gpu_set_fsr(uint32_t v) { fsr = v; }
void sleep_gpu_set_inaccessible(bool on) { __atomic_store_n(&inaccessible, on, __ATOMIC_RELEASE); }
void sleep_gpu_lock_take(void) { lck_mtx_lock(&gpu_lock); }
void sleep_gpu_lock_give(void) { lck_mtx_unlock(&gpu_lock); }
int sleep_gpu_transition(uint32_t from, uint32_t to) { return wuji_gpu_gate_v2(wuji_gpu_view_v2()->epoch, from, to, NULL); }
uint32_t sleep_gpu_state(void) { return wuji_gpu_view_v2()->state; }
void sleep_gpu_latch_tlbi(void) {
    silent = true;
    CHECK(!pandora_gpu_bo_map(client, handle, va, 3));
    CHECK(pandora_gpu_bo_free(client, handle) != 0);
    silent = false;
}
void sleep_gpu_force_stuck_work(void) { gpu_seqno++; }
void sleep_gpu_retire_work(void) { retired = gpu_seqno; ring_mem[1] = retired; }
#define main other_main
#endif

#ifdef BRIDGE                   /* for wuji_deep_gpu_bridge.cpp: the driver behind a user client */
int driver_import(uint64_t bytes, uint64_t *h)
{
    static uint64_t next = 0x83000000;
    uint64_t pages[16];
    assert(bytes >> 12 <= 16);
    for (unsigned i = 0; i < bytes >> 12; i++) pages[i] = __atomic_fetch_add(&next, 0x1000, __ATOMIC_RELAXED);
    return pandora_gpu_bo_import(client, pages, (uint32_t)(bytes >> 12), &pins, false, h);
}
int driver_map(uint64_t h, uint64_t iova) { return pandora_gpu_bo_map(client, h, iova, 3); }
int driver_free(uint64_t h) { return pandora_gpu_bo_free(client, h); }
int driver_submit(int method, const void *in, size_t n, void *out) { return uc(method, client, in, n, out); }
static bool gpu_auto_retire = true;
static uint32_t bridge_slice_count;
static uint32_t bridge_retire_on_slice;
static bool bridge_fast_slice;
static bool in_driver_wait;
int driver_wait(uint64_t fence, uint64_t ns) {
    const bool timed = ns > 0;
    if (timed) __atomic_store_n(&in_driver_wait, true, __ATOMIC_RELEASE);
    const int rc = pandora_gpu_wait(fence, ns);
    if (timed) __atomic_store_n(&in_driver_wait, false, __ATOMIC_RELEASE);
    return rc;
}
static void bridge_slice_probe(unsigned n) {
    if (!__atomic_load_n(&in_driver_wait, __ATOMIC_ACQUIRE) || !bridge_fast_slice || n != 1) return;
    const uint32_t s = __atomic_add_fetch(&bridge_slice_count, 1, __ATOMIC_RELAXED);
    if (bridge_retire_on_slice && s >= bridge_retire_on_slice) {
        __atomic_store_n(&retired, (uint32_t)pandora_gpu_issued(), __ATOMIC_RELEASE);
    }
    __atomic_fetch_add(&now_ns, 3ull * NSEC_PER_SEC, __ATOMIC_RELAXED);
}
void driver_set_auto_retire(bool on) { __atomic_store_n(&gpu_auto_retire, on, __ATOMIC_RELEASE); }
void driver_set_irq_mode(bool on) { __atomic_store_n(&gpu_irq_on, on, __ATOMIC_RELEASE); }
void driver_set_fast_slice(bool on, uint32_t retire_on_slice) {
    bridge_slice_count = 0;
    bridge_retire_on_slice = retire_on_slice;
    bridge_fast_slice = on;
    after_fence_probe = on ? bridge_slice_probe : NULL;
}
void driver_reset_probes(void) { __atomic_store_n(&fence_probes, 0, __ATOMIC_RELAXED); }
void driver_retire_all(void) { __atomic_store_n(&retired, (uint32_t)pandora_gpu_issued(), __ATOMIC_RELEASE); }
static void *gpu(void *arg) {
    (void)arg;
    for (;;) {
        usleep(200);
        if (__atomic_load_n(&gpu_auto_retire, __ATOMIC_ACQUIRE))
            __atomic_store_n(&retired, (uint32_t)pandora_gpu_issued(), __ATOMIC_RELAXED);
    }
}
void driver_start(void) { pthread_t t; setup(); threaded = true; pthread_create(&t, NULL, gpu, NULL); }
void driver_tlb_is_silent(void) { silent = true; }
void driver_sleep(bool on)
{
    if (on) {
        wuji_gpu_hold(true);
#ifdef BEFORE
        while (!wuji_gpu_quiet()) usleep(50);
#else
        while (!wuji_gpu_quiet() || gate(WUJI_GPU_RUN, WUJI_GPU_PARKING)) usleep(50);
#endif
    } else {
#ifndef BEFORE
        assert(!gate(WUJI_GPU_PARKING, WUJI_GPU_READY));        /* as a rest that gave up: nothing comes back from OFF yet */
#endif
    }
    __atomic_store_n(&inaccessible, on, __ATOMIC_RELEASE);
    if (!on) wuji_gpu_hold(false);
}
#define main other_main
#endif

int main(int argc, char **argv)
{
    test_name = argc > 1 ? argv[1] : "";
    setup();
#ifdef NOLOCK
    if (IS("mail_nolock")) mail_nolock();
    else { fprintf(stderr, "no nolock case %s\n", test_name); return 2; }
#elif !defined(SLEEP_LINK)
    if (IS("table")) table();
    else if (IS("gate")) gates();
    else if (IS("door")) door();
    else if (IS("gone")) gone();
    else if (IS("wait")) submits();
    else if (IS("dp")) copies();
    else if (IS("tlb")) unanswered();
    else if (IS("voters")) voters();
    else if (IS("rounds")) rounds();
    else if (IS("readers")) readers();
    else if (IS("threads")) sleeps();
    else if (IS("nc_threads")) nc_threads();
    else if (IS("mail")) mails();
    else if (IS("component")) component();
    else if (IS("line")) line();
    else if (IS("line, threads")) line_threads();
    else { fprintf(stderr, "no case %s\n", test_name); return 2; }
#endif
    return 0;
}
