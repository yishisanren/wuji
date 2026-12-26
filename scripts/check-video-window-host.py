#!/usr/bin/env python3
"""window_tables() of WujiVideo.c on the host: 4 KiB kernel pages that lie apart, a guard page behind what kmem_alloc gave.
usage: check-video-window-host.py [WujiVideo.c]   Walks the tables as the SMMU does for one page in each 2 MiB of the window."""
import re, subprocess, sys, tempfile, pathlib
src = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else pathlib.Path(__file__).parent.parent / "package/WujiVideo.c").read_text()
body = src[src.index('static uint64_t physical(vm_offset_t va)'):]
body = body[:body.index('#endif')]
size = re.search(r'kmem_alloc\(kernel_map, &vi\.window, (.*?), KMA', src)[1]
C = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
typedef uintptr_t vm_offset_t; typedef uint64_t addr64_t;
#define PAGE_SIZE 4096ul
#define PAGE_MASK 4095ul
#define VID_IOVA 0xff900000u
#define VID_WINDOW 0x40000000u
#define VID_WINDOW_BYTES 0xbf800000u
#define VID_LEAF_ADDRESS 0x0000fffffffff000ull
#define VI_WINDOW_LEAVES (VID_WINDOW_BYTES / 4096u * 8u)
#define VI_WINDOW_TABLES (VID_WINDOW_BYTES >> 21)
static struct { vm_offset_t tables, window; uint64_t tables_pa, leaf; unsigned reach; } vi;
static int kernel_pmap; static uint64_t root_[2048] __attribute__((aligned(4096)));
/* page n of the allocation is at physical page 0x100000 + 3n: never two together */
static bool last_high;
static uint64_t pmap_find_phys(int m, addr64_t va) {(void)m; if (last_high && va == vi.window + VI_WINDOW_LEAVES + 4096) return 1ull << 24; return 0x100000 + (va - vi.window) / 4096 * 3;}
static uint64_t ptoa_64(uint64_t p) {return p << 12;}
static vm_offset_t flushed;
static void FlushPoC_DcacheRegion(vm_offset_t a, unsigned n) {assert(a == vi.window); flushed = a + n;}
static uint64_t *at_pa(uint64_t entry) {
	const uint64_t pa = entry & VID_LEAF_ADDRESS;
	if ((entry & 3) != 3) return NULL;
	if (pa - vi.tables_pa < 16384) return (uint64_t *)(vi.tables + (pa - vi.tables_pa));
	const uint64_t n = (pa >> 12) - 0x100000;
	return n % 3 || n / 3 * 4096 >= GIVEN ? NULL : (uint64_t *)(vi.window + n / 3 * 4096);
}
BODY
int main(void) {
	uint8_t *p = mmap(0, GIVEN + 4096, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	assert(p != MAP_FAILED);
	if (!GUARD) memset(p + GIVEN, 0, 4096); else assert(!mprotect(p + GIVEN, 4096, PROT_NONE));
	vi.window = (vm_offset_t)p; vi.tables = (vm_offset_t)root_; vi.tables_pa = 0xa0000000;
	root_[VID_IOVA >> 30] = (vi.tables_pa + 4096) | 3;
	root_[512 + (VID_IOVA >> 21 & 511)] = (vi.tables_pa + 8192) | 3;
	root_[1024 + (VID_IOVA >> 12 & 511)] = 0x12345000 | 0x703;
	assert(window_tables(36)); assert(vi.leaf == 0x703); assert(flushed >= vi.window + VI_WINDOW_LEAVES + 8192);
	/* the last page is the highest: a limit just below it has to be seen */
	last_high = true; assert(!window_tables(36)); last_high = false; assert(window_tables(36));
	unsigned bad = 0, seen = 0; uint64_t first = 0;
	for (uint64_t a = VID_WINDOW; a < (uint64_t)VID_WINDOW + VID_WINDOW_BYTES; a += 2u << 20, seen++) {
		((uint64_t *)vi.window)[(a - VID_WINDOW) / 4096] = a | 3;       /* a leaf that says its own address */
		uint64_t *t = at_pa(root_[a >> 30]), *l = t ? at_pa(t[a >> 21 & 511]) : NULL;
		if (!l || l[a >> 12 & 511] != (a | 3)) {first = bad++ ? first : a;}
	}
	unsigned over = 0;
	if (!GUARD) for (unsigned i = 0; i < 512; i++) over += ((uint64_t *)(p + GIVEN))[i] != 0;
	printf("%u addresses, %u do not translate, the first %#llx; %u words written behind the allocation\n", seen, bad, (unsigned long long)first, over);
	return bad || over;
}
'''
with tempfile.TemporaryDirectory() as d:
    bad = 0
    for guard in (0, 1):
        c = pathlib.Path(d, 'w.c'); c.write_text(C.replace('BODY', body).replace('GIVEN', f'(({size}))').replace('GUARD', str(guard)))
        subprocess.run(['cc', '-Wall', '-O1', '-o', d + '/w', str(c)], check=True)
        r = subprocess.run([d + '/w']); print('guard page:' if guard else 'open:', 'ok' if not r.returncode else f'FAILS ({r.returncode})', flush=True); bad |= r.returncode != 0
sys.exit(bad)
