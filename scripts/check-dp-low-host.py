#!/usr/bin/env python3
"""Host check of macos-0113: the memory below 4 GiB that wuji-dp-low=1 sets aside for the external display.

usage: check-dp-low-host.py XNU_TREE [--mutate]     (a tree with the macOS patches applied)

Compiles arm_vm_outside_init() with its helpers and arm_vm_dp_low() as they are in the tree, over a device tree and boot arguments made here, and
compares the runs that are left with those of a model: first with the tables of this tablet, then with random ones. Exits 1 when one is wrong.
--mutate also breaks the source in one place at a time and expects a failure."""
import ctypes, pathlib, random, struct, subprocess, sys, tempfile

ARGS = [a for a in sys.argv[1:] if a != '--mutate']
SOURCE = (pathlib.Path(ARGS[0]) / 'osfmk/arm64/arm_vm_init.c').read_text()
START, END = '#define ARM_VM_OUTSIDE_RANGES 64\n', '\treturn arm_vm_dp_low_base;\n}\n'
HEAD = '''
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#define SECURITY_READ_ONLY_LATE(type) type
#define PAGE_MASK 4095
#define ARM_TT_TWIG_OFFMASK 0x1fffffULL
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
typedef uint64_t pmap_paddr_t, vm_map_address_t;
typedef const char *DTEntry;
enum { kSuccess = 1 };
typedef struct { pmap_paddr_t base, end; } arm_vm_excluded_range_t;
uint64_t gDramBase, gDramSize, gPhysBase;
static const void *table, *kept; static unsigned int table_size, kept_size; static int outside, low;       /* below 0: not there */
static bool PE_parse_boot_argn(const char *name, void *value, int size) {
	const int said = !strcmp(name, "memory-outside") ? outside : !strcmp(name, "wuji-dp-low") ? low : -1;
	if (said < 0 || size != 4) return false;
	memcpy(value, &said, 4); return true;
}
static int SecureDTLookupEntry(const DTEntry from, const char *path, DTEntry *entry) { *entry = path; return !from && !strcmp(path, "/chosen"); }
static int SecureDTGetProperty(DTEntry entry, const char *name, const void **value, unsigned int *size) {
	const bool runs = !strcmp(name, "darwinboot-memory-outside"), less = !strcmp(name, "darwinboot-memory-outside-kept");
	if (!entry || !(runs ? table : less ? kept : 0)) return 0;
	*value = runs ? table : kept; *size = runs ? table_size : kept_size; return kSuccess;
}
'''
TAIL = '''
void boot(const void *t, unsigned int ts, const void *k, unsigned int ks, int o, int l, uint64_t base, uint64_t size, uint64_t phys) {
	table = t; table_size = ts; kept = k; kept_size = ks; outside = o; low = l; gDramBase = base; gDramSize = size; gPhysBase = phys;
	arm_vm_outside_base = arm_vm_outside_end = arm_vm_outside_count = 0; FORGET arm_vm_outside_init();
}
'''
PICTURES = 0xe0000000, 0xe7080000
DRAM, PHYS = (0xb0000000, 0xc00000000 - 0xb0000000), 0x886004000


def library(source, folder, name):
    cut = source[source.index(START):source.index('/*\n * Bounds of the kernelcache')]
    code = source[source.index('/* One (base, size) pair of a device tree property'):]
    if END in code: code, forget = code[:code.index(END) + len(END)], 'arm_vm_dp_low_base = 0;'
    else: code, forget = code[:code.index('/* allocate a page for a page table')] + 'uint64_t arm_vm_dp_low(uint64_t *bytes) { *bytes = 0; return 0; }\n', ''       # before macos-0113
    file = pathlib.Path(folder) / f'{name}.c'; file.write_text(HEAD + cut + code + TAIL.replace('FORGET', forget))
    subprocess.run(['clang', '-std=gnu11', '-O1', '-shared', '-fPIC', '-Wall', '-Werror', '-Wno-unused-variable', str(file), '-o', str(file.with_suffix('.so'))], check=True)
    lib = ctypes.CDLL(str(file.with_suffix('.so'))); u = ctypes.c_uint64
    lib.boot.argtypes = [ctypes.c_char_p, ctypes.c_uint] * 2 + [ctypes.c_int] * 2 + [u] * 3
    lib.arm_vm_outside_range.argtypes, lib.arm_vm_outside_range.restype, lib.arm_vm_dp_low.restype = [ctypes.c_uint, ctypes.POINTER(u), ctypes.POINTER(u)], ctypes.c_bool, u
    return lib


def boot(lib, table, kept=None, outside=-1, low=-1, dram=DRAM, phys=PHYS):
    """(what is set aside, the runs, the span) of a boot with this table of the loader: [(base, end)], None: there is none."""
    pack = lambda pairs: None if pairs is None else b''.join(struct.pack('<QQ', a, b - a) for a, b in pairs).ljust(1024, b'\0')
    t, k = pack(table), pack(kept); lib.boot(t, len(t or b''), k, len(k or b''), outside, low, *dram, phys)
    a, b = ctypes.c_uint64(), ctypes.c_uint64(); at = lib.arm_vm_dp_low(ctypes.byref(a)); runs = []; aside = (at, at + a.value)
    while lib.arm_vm_outside_range(len(runs), ctypes.byref(a), ctypes.byref(b)): runs.append((a.value, b.value))
    return aside, runs, (ctypes.c_uint64.in_dll(lib, 'arm_vm_outside_base').value, ctypes.c_uint64.in_dll(lib, 'arm_vm_outside_end').value)


def minus(runs, less):
    for lo, hi in less: runs = [(a, b) for x, y in runs for a, b in ((x, min(y, lo)), (max(x, hi), y)) if a < b] if lo < hi else runs
    return runs


def model(table, kept=None, outside=-1, low=-1, dram=DRAM, phys=PHYS):
    runs = [(a, b) for a, b in table or [] if a < b and a >= dram[0] and b <= phys and b - dram[0] <= dram[1]]
    aside = low == 1 and any(a <= PICTURES[0] and b >= PICTURES[1] for a, b in runs)
    left = minus(minus(runs, [PICTURES] if aside else []), kept or []) if outside else []
    left = sorted((a, b) for a, b in ((a + 4095 & ~4095, b & ~4095) for a, b in left) if a < b)
    return (PICTURES if aside else (0, 0)), left, (left[0][0] & ~0x1fffff, max(b for _, b in left) + 0x1fffff & ~0x1fffff) if left else (0, 0)


KEPT = [(0xaf000000, 0xaf010000), (0xaf100000, 0xaf110000), (0xc2000000, 0xc2400000), (0xc3dd0000, 0xc4800000), (0xd8800000, 0xdfda0000), (0xfc800000, 0xff300000), (0xff800000, 0x100000000)]
HEAP = (0xb00f0000, 0xc3dd0000)
TABLE = [HEAP, (0xc4800000, 0xc6e00000), (0xc6e02000, 0xc6e05000), (0xc6e0d000, 0xc7800000), (0xcb7ff000, 0xd77ff000), (0xe0000000, 0xf3800000)]       # firmware B and C
C3 = [*TABLE[:-1], (0xe0000000, 0xfc800000)]
D_KEPT = KEPT + minus([(0xb0000000, 1 << 32)], minus(minus(C3, KEPT), [PICTURES]))      # what a D keeps that is packed from a C with the argument
CASES = {       # name: arguments of boot(), what is set aside, how many bytes are left below 4 GiB
    'A: no table': (dict(table=None, low=1), 0, 0),
    'B, E: nothing adopted': (dict(table=TABLE, kept=KEPT, outside=0, low=1), 1, 0),
    'B, E without it': (dict(table=TABLE, kept=KEPT, outside=0), 0, 0),
    'C, D': (dict(table=C3, kept=KEPT, low=1), 1, None),
    'C, D without it': (dict(table=C3, kept=KEPT), 0, None),
    'D that keeps it': (dict(table=C3, kept=D_KEPT, low=1), 1, None),
    'firmware C': (dict(table=TABLE, kept=KEPT, low=1), 1, None),
    'said with 0': (dict(table=C3, kept=KEPT, low=0), 0, None),
    'said with 2': (dict(table=C3, kept=KEPT, low=2), 0, None),
    'said with 2, nothing adopted': (dict(table=C3, kept=KEPT, low=2, outside=0), 0, 0),
    'the first page is in use': (dict(table=[*TABLE[:-1], (0xe0001000, 0xf3800000)], low=1), 0, None),
    'the last page is in use': (dict(table=[*TABLE[:-1], (0xe0000000, 0xe707f000), (0xe7080000, 0xf3800000)], low=1), 0, None),
    'a page in the middle is in use': (dict(table=[*TABLE[:-1], (0xe0000000, 0xe3840000), (0xe3841000, 0xf3800000)], low=1), 0, None),
    'in two runs': (dict(table=[(0xe0000000, 0xe3840000), (0xe3840000, 0xf3800000)], low=1), 0, None),
    'a run of just that': (dict(table=[PICTURES], low=1), 1, 0),
    'a run around it': (dict(table=[(0xdfda0000, 0xe7081000)], low=1), 1, 0x260000 + 0x1000),
    'not RAM of the device tree': (dict(table=C3, low=1, dram=(0x8c0000000, 0x340000000), phys=0x8c0004000), 0, 0),
    'the RAM ends in it': (dict(table=C3, low=1, dram=(0xb0000000, 0x35000000)), 0, None),
}


def suite(lib, rounds=3000):
    """What is wrong, or None."""
    for name, (given, aside, left) in CASES.items():
        got = boot(lib, **given); want = model(**given)
        if (got[0], sorted(got[1]), got[2]) != want or bool(got[0][0]) != bool(aside) or left is not None and sum(b - a for a, b in got[1]) != left: return name, got, want
    # The argument takes these bytes of what is adopted, and nothing else of it.
    size = lambda **more: sum(b - a for a, b in boot(lib, C3, KEPT, **more)[1])
    if size() - size(low=1) != 2 * 58982400 or size() != 258262 * 4096: return 'the bytes of the tablet', size(), size(low=1)
    rng = random.Random(303)
    for i in range(rounds):
        cuts = sorted(rng.choice((rng.randrange(0xafe00, 0x100000) << 12, rng.choice(PICTURES) + rng.randrange(-2, 3) * 4096, rng.randrange(0xb0000000, 1 << 32))) for _ in range(rng.choice((2, 2, 4, 8, 12))))
        table = list(zip(cuts[::2], cuts[1::2])); more = sorted(rng.randrange(0xb0000, 0x100000) << 12 for _ in range(rng.choice((0, 2, 6))))
        given = dict(table=table, kept=rng.choice((None, KEPT, list(zip(more[::2], more[1::2])))), outside=rng.choice((-1, -1, 0, 1)), low=rng.choice((-1, 0, 1, 1, 1, 2)))
        got, want = boot(lib, **given), model(**given)
        if (got[0], sorted(got[1]), got[2]) != want: return f'random {i}', given, got, want


BROKEN = [
    ('\tif (SecureDTLookupEntry(NULL, "/chosen", &chosen) != kSuccess ||\n\t    SecureDTGetProperty(chosen, "darwinboot-memory-outside",', '\tif (!wanted || SecureDTLookupEntry(NULL, "/chosen", &chosen) != kSuccess ||\n\t    SecureDTGetProperty(chosen, "darwinboot-memory-outside",'), ('pictures = 0;', 'pictures = 1;'), ('if (pictures == 1 && base', 'if (pictures && base'), ('if (pictures == 1 && base', 'if (base'),
    ('base <= ARM_VM_DP_LOW_BASE &&', 'base < ARM_VM_DP_LOW_BASE &&'), ('base <= ARM_VM_DP_LOW_BASE &&', ''), ('&& end >= ARM_VM_DP_LOW_BASE + ARM_VM_DP_LOW_BYTES', ''), ('end >= ARM_VM_DP_LOW_BASE + ARM_VM_DP_LOW_BYTES)', 'end > ARM_VM_DP_LOW_BASE + ARM_VM_DP_LOW_BYTES)'),
    ('\t\t\tarm_vm_outside_add(base, ARM_VM_DP_LOW_BASE, reserved, reserved_size, 0);\n', ''), ('\t\t\tbase = ARM_VM_DP_LOW_BASE + ARM_VM_DP_LOW_BYTES;\n', ''), ('\t\t\tarm_vm_dp_low_base = ARM_VM_DP_LOW_BASE;\n', ''),
    ('arm_vm_outside_add(base, ARM_VM_DP_LOW_BASE, reserved, reserved_size, 0)', 'arm_vm_outside_add(base, ARM_VM_DP_LOW_BASE, NULL, 0, 0)'), ('\tif (!wanted) {\n', '\tif (0) {\n'), ('(2ULL * 5120 * 2880 * 4)', '(2ULL * 5120 * 2160 * 4)'), ('LOW_BASE      0xe0000000ULL', 'LOW_BASE      0xe0001000ULL'),
    ('*bytes = arm_vm_dp_low_base != 0 ? ARM_VM_DP_LOW_BYTES : 0;', '*bytes = ARM_VM_DP_LOW_BYTES;'),
]
if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as folder:
        fault = suite(library(SOURCE, folder, 'good'))
        if fault: sys.exit(f'WRONG: {fault}')
        print(f'memory for the external display: {len(CASES) + 1} cases and 3000 random tables')
        for n, (old, new) in enumerate(BROKEN if '--mutate' in sys.argv else ()):
            assert SOURCE.count(old) == 1, old
            if not suite(library(SOURCE.replace(old, new), folder, f'broken{n}')): sys.exit(f'NOT CAUGHT: {old} -> {new}')
        if '--mutate' in sys.argv: print(f'{len(BROKEN)} changes of the source caught')
