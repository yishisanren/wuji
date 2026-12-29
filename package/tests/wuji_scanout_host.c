// Host test of pandora_gpu_scanout (WujiGpu.c): the right to write the display's scanout, taken from the GPU and given back in its page table.
// Run it with wuji_scanout_host.sh, which cuts the code out, with the SMMU kit as it is. The model keeps apart what the CPU wrote into a table and what
// was cleaned to memory, for only that is what the SMMU's walk finds; and the SMMU keeps a translation until it is told, and answers that it knows.
// The GPU writes all the time, also between any two steps of the code, everywhere it has something mapped.
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ArmSmmu4KProgram.h"
#include "ArmSmmu4KStreams.h"
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s: %s\n", __FILE__, __LINE__, test_name, #x); exit(1); } } while (0)
#define TRUE 1
#define GPU_LOG(...) printf(__VA_ARGS__)
#define printf(...) ((void)(verbose && printf(__VA_ARGS__)))
static const char *test_name = "";
static int verbose;
typedef uint64_t addr64_t; typedef uintptr_t vm_offset_t; typedef uint64_t vm_size_t; typedef int boolean_t;
typedef struct { bool held; } lck_mtx_t;
static lck_mtx_t gpu_lock;
static void lck_mtx_lock(lck_mtx_t *l) { CHECK(!l->held); l->held = true; }
static void lck_mtx_unlock(lck_mtx_t *l) { CHECK(l->held); l->held = false; }
#define LCK_SLEEP_DEFAULT 0
#define THREAD_UNINT 0
typedef void *event_t;
static int lck_mtx_sleep(lck_mtx_t *l, int mode, event_t e, int how) { abort(); }   // nobody shuts the door here
static bool PE_parse_boot_argn(const char *name, void *to, int n) { (void)name; memset(to, 0, n); return false; }
boolean_t pmap_valid_address(uint64_t addr) { return addr < 0xb0000000u; }

enum { kTables = 64, kCb = 0x10000, kAsid = 7, kPanelPages = 1000 };
static const uint64_t kPool = 0x90000000, kPanel = 0xb8000000, kSpare = 0xa0000000, kWindow = 0x400000000;
static uint64_t cpu[kTables * 512] __attribute__((aligned(4096))), mem[kTables * 512];   // the tables: as the CPU sees them, and in memory
static bool gpu_writes(void);
static unsigned cleans;
static void clean_dcache64(addr64_t pa, unsigned bytes, int phys) {
    CHECK(phys && pa >= kPool && pa + bytes <= kPool + sizeof cpu);
    memcpy((char *)mem + (pa - kPool), (char *)cpu + (pa - kPool), bytes); cleans++; gpu_writes();
}
// The SMMU: what it keeps, what it was told to forget, and whether it says that it has.
static struct { uint64_t va, leaf; bool gone; } tlb[8192]; static unsigned tlb_n; static bool silent; static unsigned asked;
static void delay(int us) { (void)us; }
static int rd32(void *c, size_t at, uint32_t *v) { (void)c; CHECK(at == kCb + 0x7f4); *v = silent; if (!silent) { unsigned n = 0; for (unsigned i = 0; i < tlb_n; i++) if (!tlb[i].gone) tlb[n++] = tlb[i]; tlb_n = n; } gpu_writes(); return 0; }
static int wr32(void *c, size_t at, uint32_t v) { (void)c; if (at == kCb + 0x610) { CHECK(v == kAsid); asked++; for (unsigned i = 0; i < tlb_n; i++) tlb[i].gone = true; } else CHECK(at == kCb + 0x7f0); return 0; }
static int wr64(void *c, size_t at, uint64_t v) { (void)c; CHECK(at == kCb + 0x620 && v >> 48 == kAsid); asked++; for (unsigned i = 0; i < tlb_n; i++) if (tlb[i].va >> 12 == (v & 0xfffffffffffull)) tlb[i].gone = true; return 0; }
static int barrier(void *c) { (void)c; return 0; }
static uint64_t gpu_seqno;
static uint64_t gpu_pool_pa = 0x80000000u;
#include "scanout.inc"

static struct gpu_bo bos[8]; static uint64_t pages[8][kPanelPages]; static unsigned next_bo;
static struct gpu_bo *gpu_bo_get(int client, uint64_t handle) { return handle < next_bo && bos[handle].client == client ? &bos[handle] : NULL; }

static unsigned to_panel, to_spare;             // written since the last look
static uint32_t seed = 1;
static uint32_t any(uint32_t n) { seed = seed * 1103515245u + 12345u; return (seed >> 8) % n; }
// One write of the GPU at VA: the physical page, and a fault ends the test.
static uint64_t translate(uint64_t va) {
    for (unsigned i = tlb_n; i--;) if (tlb[i].va == (va & ~0xfffull)) return tlb[i].leaf;
    const uint64_t *t = mem; const unsigned in = gpu_smmu.tcfg.input_bits;
    for (unsigned level = gpu_smmu.tables.start_level; level < 3; level++) { const unsigned shift = 39 - 9 * level, width = level == gpu_smmu.tables.start_level ? in - shift : 9; const uint64_t e = t[(va >> shift) & ((1u << width) - 1)]; if (!(e & 1)) return 0; t = mem + ((e & 0xfffffffff000ull) - kPool) / 8; }
    const uint64_t leaf = t[(va >> 12) & 511];
    if (leaf) { CHECK(tlb_n < sizeof tlb / sizeof tlb[0]); tlb[tlb_n].va = va & ~0xfffull; tlb[tlb_n].leaf = leaf; tlb[tlb_n++].gone = false; }
    return leaf;
}
static void write_page(const struct gpu_bo *b, uint64_t page) {
    const uint64_t leaf = translate(b->iova + page * 0x1000), pa = leaf & 0xfffffffff000ull, own = b->pages ? b->pages[page] : gpu_pool_pa + b->off + page * 0x1000; const bool panel = own >= kPanel;
    CHECK(leaf);                                // never an empty leaf: a fault
    CHECK(pa == own || (panel && pa == kSpare)); to_panel += pa >= kPanel; to_spare += pa == kSpare;
}
static bool gpu_writes(void) { for (unsigned i = 0; i < next_bo; i++) if (bos[i].iova) for (unsigned n = 0; n < 2; n++) write_page(&bos[i], any((uint32_t)(bos[i].bytes >> 12))); return true; }
static void everywhere(unsigned *panel, unsigned *spare) { to_panel = to_spare = 0; for (unsigned i = 0; i < next_bo; i++) if (bos[i].iova) for (uint64_t p = 0; p < bos[i].bytes >> 12; p++) write_page(&bos[i], p); *panel = to_panel; *spare = to_spare; }
static unsigned buffer(uint64_t first, unsigned n, bool mixed) {    // imported: its pages in a row, or anywhere
    struct gpu_bo *b = &bos[next_bo]; *b = (struct gpu_bo){ .used = true, .client = 1, .bytes = n * 0x1000ull, .pages = pages[next_bo] };
    for (unsigned i = 0; i < n; i++) b->pages[i] = first + 0x1000ull * (mixed ? i * 7 % n : i);
    return next_bo++;
}
static void start(const char *name) {
    static ArmSmmu4KRange none = { 0x100000, 0x81000000u, 0x1000, ArmSmmu4KRead | ArmSmmu4KWrite, 0, 2 };
    test_name = name; memset(cpu, 0, sizeof cpu); memset(mem, 0, sizeof mem); memset(bos, 0, sizeof bos); next_bo = tlb_n = 0; silent = false; gpu_scanout_off = false; gpu_bad = 0; gpu_ready = true;
    gpu_smmu = (struct smmu_ctx){ .tcfg = { 39, 40, kPool, 1 }, .tva = (vm_offset_t)cpu, .tpages = kTables, .cb = kCb }; gpu_smmu.ctx.asid = kAsid;
    CHECK(ArmSmmu4KBuild(&gpu_smmu.tcfg, &none, 1, cpu, kTables, &gpu_smmu.tables) == ArmSmmu4KSuccess); gpu_smmu.tnext = (unsigned)gpu_smmu.tables.table_pages; memcpy(mem, cpu, sizeof mem);
    smmu_io = (ArmSmmu4KIo){ NULL, 0x20000, rd32, NULL, wr32, wr64, barrier }; gpu_spare_pa = kSpare; gpu_clients[1].used = true; gpu_clients[1].va_start = kWindow; gpu_clients[1].va_size = 1ull << 32; gpu_bo_limit = 8;
    memset(&gpu_quarantine, 0, sizeof gpu_quarantine);
    pandora_gpu_set_noncoherent(kPanel, kPanelPages * 0x1000ull);
}
int main(void) {
    verbose = getenv("SAY") != NULL; unsigned panel, spare;
    for (unsigned round = 0; round < 6; round++) {
        start("taken away, and given back");    // the panel twice, once across a table's end; a surface; one of the pool
        const unsigned whole = buffer(kPanel, kPanelPages, false), part = buffer(kPanel, 300, false), other = buffer(0x88000000u, 200, true); bos[next_bo++] = (struct gpu_bo){ .used = true, .client = 1, .off = 0x5000, .bytes = 0x3000 };
        CHECK(!pandora_gpu_bo_map(1, whole, kWindow + 0x1f0000, 3)); CHECK(!pandora_gpu_bo_map(1, part, kWindow + 0x8000000, 3)); CHECK(!pandora_gpu_bo_map(1, other, kWindow + 0x10000000, 3)); CHECK(!pandora_gpu_bo_map(1, 3, kWindow + 0x18000000, 3));
        everywhere(&panel, &spare); CHECK(panel == kPanelPages + 300 && !spare); static uint64_t was[kTables * 512]; memcpy(was, cpu, sizeof was);
        cleans = asked = 0; CHECK(pandora_gpu_scanout(true) && !cleans && !asked); if (round & 1) tlb_n = 0;
        silent = round == 4; CHECK(pandora_gpu_scanout(false) == !silent); if (silent) { silent = false; asked = cleans = 0; CHECK(!pandora_gpu_scanout(false) && !pandora_gpu_scanout(true) && gpu_torn() && !asked && !cleans); continue; }   // it did not answer: not certain, and never again in this start
        everywhere(&panel, &spare); CHECK(!panel && spare == kPanelPages + 300); cleans = asked = 0; CHECK(pandora_gpu_scanout(false) && !cleans && !asked);
        // Mapped meanwhile: the panel, and a surface.
        const unsigned late = buffer(kPanel, 100, false), mine = buffer(0x89000000u, 50, true); CHECK(!pandora_gpu_bo_map(1, late, kWindow + 0x20000000, 3)); CHECK(!pandora_gpu_bo_map(1, mine, kWindow + 0x28000000, 1)); to_panel = 0; everywhere(&panel, &spare); CHECK(!panel && spare == kPanelPages + 400);
        silent = round == 5; CHECK(pandora_gpu_scanout(true) == !silent); if (silent) { silent = false; CHECK(!pandora_gpu_scanout(true) && gpu_torn()); continue; } CHECK(pandora_gpu_scanout(true)); everywhere(&panel, &spare); CHECK(panel == kPanelPages + 400 && !spare);
        CHECK(!smmu_leaf(&gpu_smmu, kWindow + 0x1ef000) && !smmu_leaf(&gpu_smmu, 1ull << 39) && smmu_leaf(&gpu_smmu, kWindow + 0x1f0000) >> 53 == 3);
        for (unsigned i = late; i <= mine; i++) { const uint64_t at = bos[i].iova; bos[i].iova = 0; CHECK(smmu_unmap(&gpu_smmu, at, bos[i].bytes)); } for (unsigned i = 0; i < kTables * 512; i++) if (was[i]) CHECK(cpu[i] == was[i] && mem[i] == was[i]);   // to the last bit
    }
    start("there is no GPU"); gpu_ready = false; const unsigned b = buffer(kPanel, 4, false); bos[b].iova = 0; CHECK(pandora_gpu_scanout(false) && !gpu_scanout_off);
#undef printf
    puts("PASS: with its right taken away no write of the GPU reaches the panel's memory, whenever it was given to it; none faults, and no other buffer notices");
}
