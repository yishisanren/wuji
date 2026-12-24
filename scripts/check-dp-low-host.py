#!/usr/bin/env python3
"""Host check of macos-0113: the memory below 4 GiB that wuji-dp-low=1 sets aside for the external display.

usage: check-dp-low-host.py XNU_TREE BOARD/scripts/wuji-memory-check.py B=FD C=FD C4=FD [--mutate]
       (XNU_TREE: with the macOS patches applied; FD: the firmware volume of that step)

Compiles arm_vm_outside_init() with its helpers and arm_vm_dp_low() as they are in the tree, over a device tree and boot arguments made here, and
compares the runs that are left with those of a model: first with the table that DarwinBoot makes of each firmware and the board's kept list, then with
random ones. Exits 1 when one is wrong. --mutate also breaks the source in one place at a time and expects a failure."""
import ctypes, importlib.util, pathlib, random, struct, subprocess, sys, tempfile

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
static const void *table, *kept; static unsigned int table_size, kept_size, asked; static int outside, low;       /* below 0: not there */
static bool PE_parse_boot_argn(const char *name, void *value, int size) {
	const int said = !strcmp(name, "memory-outside") ? outside : !strcmp(name, "wuji-dp-low") ? low : -1;
	if (said < 0 || size != 4) return false;
	memcpy(value, &said, 4); return true;
}
static int SecureDTLookupEntry(const DTEntry from, const char *path, DTEntry *entry) { asked++; *entry = path; return !from && !strcmp(path, "/chosen"); }
static int SecureDTGetProperty(DTEntry entry, const char *name, const void **value, unsigned int *size) {
	const bool runs = !strcmp(name, "darwinboot-memory-outside"), less = !strcmp(name, "darwinboot-memory-outside-kept");
	if (!entry || !(runs ? table : less ? kept : 0)) return 0;
	*value = runs ? table : kept; *size = runs ? table_size : kept_size; return kSuccess;
}
'''
TAIL = '''
void boot(const void *t, unsigned int ts, const void *k, unsigned int ks, int o, int l, uint64_t base, uint64_t size, uint64_t phys) {
	table = t; table_size = ts; kept = k; kept_size = ks; outside = o; low = l; gDramBase = base; gDramSize = size; gPhysBase = phys; asked = 0;
	memset(arm_vm_outside_table, 0, sizeof arm_vm_outside_table);
	arm_vm_outside_base = arm_vm_outside_end = arm_vm_outside_count = 0; FORGET arm_vm_outside_init();
}
const char *fault(void) { return FAULT; }
/* What a boot that takes nothing leaves behind: 0, if it did not even look for the table. */
unsigned int touched(void) { return asked + (arm_vm_outside_table[0].end != 0); }
'''
PICTURES = 0xe0000000, 0xe7080000
DRAM, PHYS = (0xb0000000, 0x50000000), 0x886004000
DISORDER, FULL = ' TABLE NOT IN ORDER', ' TABLE FULL'


def library(source, folder, name):
    cut = source[source.index(START):source.index('/*\n * Bounds of the kernelcache')]
    code = source[source.index('/* One (base, size) pair of a device tree property'):]
    if END in code: code, forget = code[:code.index(END) + len(END)], 'arm_vm_dp_low_base = 0;'
    else: code, forget = code[:code.index('/* allocate a page for a page table')] + 'uint64_t arm_vm_dp_low(uint64_t *bytes) { *bytes = 0; return 0; }\n', ''       # before macos-0113
    says = 'arm_vm_outside_fault' if 'arm_vm_outside_fault' in cut else '""'
    if says != '""': forget += f' {says} = "";'
    file = pathlib.Path(folder) / f'{name}.c'; file.write_text(HEAD + cut + code + TAIL.replace('FORGET', forget).replace('FAULT', says))
    subprocess.run(['clang', '-std=gnu11', '-O1', '-shared', '-fPIC', '-Wall', '-Werror', '-Wno-unused-variable', str(file), '-o', str(file.with_suffix('.so'))], check=True)
    lib = ctypes.CDLL(str(file.with_suffix('.so'))); u = ctypes.c_uint64
    lib.boot.argtypes = [ctypes.c_char_p, ctypes.c_uint] * 2 + [ctypes.c_int] * 2 + [u] * 3; lib.fault.restype = ctypes.c_char_p
    lib.arm_vm_outside_range.argtypes, lib.arm_vm_outside_range.restype, lib.arm_vm_dp_low.restype = [ctypes.c_uint, ctypes.POINTER(u), ctypes.POINTER(u)], ctypes.c_bool, u
    return lib


def boot(lib, table, kept=None, outside=-1, low=-1, dram=DRAM, phys=PHYS):
    """(what is set aside, the runs, the span) of a boot with this table of the loader: [(base, end)], None: there is none."""
    pack = lambda pairs: None if pairs is None else b''.join(struct.pack('<QQ', a, b - a & (1 << 64) - 1) for a, b in pairs).ljust(1024, b'\0')
    t, k = pack(table), pack(kept); lib.boot(t, len(t or b''), k, len(k or b''), outside, low, *dram, phys)
    a, b = ctypes.c_uint64(), ctypes.c_uint64(); at = lib.arm_vm_dp_low(ctypes.byref(a)); runs = []; aside = (at, at + a.value)
    while lib.arm_vm_outside_range(len(runs), ctypes.byref(a), ctypes.byref(b)): runs.append((a.value, b.value))
    return aside, runs, (ctypes.c_uint64.in_dll(lib, 'arm_vm_outside_base').value, ctypes.c_uint64.in_dll(lib, 'arm_vm_outside_end').value)


def minus(runs, less):
    for lo, hi in less: runs = [(a, b) for x, y in runs for a, b in ((x, min(y, lo)), (max(x, hi), y)) if a < b] if lo < hi else runs
    return runs


def model(table, kept=None, outside=-1, low=-1, dram=DRAM, phys=PHYS):
    said = [(a, b) for a, b in table or [] if a != b]
    if low == 1 and (any(a > b for a, b in said) or any(a[1] > b[0] for a, b in zip(said, said[1:]))): return (0, 0), [], (0, 0), DISORDER
    runs = [(a, b) for a, b in said if a < b and a >= dram[0] and b <= phys and b - dram[0] <= dram[1]]
    aside = low == 1 and any(a <= PICTURES[0] and b >= PICTURES[1] for a, b in runs)
    left = minus(minus(runs, [PICTURES] if aside else []), kept or []) if outside else []
    left = sorted((a, b) for a, b in ((a + 4095 & ~4095, b & ~4095) for a, b in left) if a < b)
    return (PICTURES if aside else (0, 0)), left, (left[0][0] & ~0x1fffff, max(b for _, b in left) + 0x1fffff & ~0x1fffff) if left else (0, 0), ''


def asked(lib, given):
    aside, runs, span = boot(lib, **given); return aside, sorted(runs), span, lib.fault().decode()


KEPT, TABLES, PAGES, CASES = [], {}, {'B': None, 'C': 221398, 'C4': 227542, 'C3': 258262}, {}      # pages: what a D adopts without the argument
if len(ARGS) > 1:
    spec = importlib.util.spec_from_file_location('check', ARGS[1]); check = importlib.util.module_from_spec(spec); spec.loader.exec_module(check)
    KEPT = check.KEPT; assert (check.PICTURES, check.LOW) == (PICTURES, DRAM)
    TABLES = {name: check.low_runs(check.uefi_table(pathlib.Path(fd).read_bytes()), [])[0] for name, fd in (a.split('=', 1) for a in ARGS[2:])}
for name, table in TABLES.items():      # name: arguments of boot(), what is set aside, how many bytes are left below 4 GiB
    unchecked = minus([(0xb0000000, 1 << 32)], minus(minus(table, KEPT), [PICTURES]))      # what a D keeps besides that is packed from a C with the argument
    size = None if PAGES[name] is None else PAGES[name] * 4096
    CASES |= {f'{name}, nothing adopted': (dict(table=table, kept=KEPT, outside=0, low=1), 1, 0), f'{name}, nothing adopted, without it': (dict(table=table, kept=KEPT, outside=0), 0, 0),
              f'{name}': (dict(table=table, kept=KEPT, low=1), 1, size and size - 2 * 58982400), f'{name} without it': (dict(table=table, kept=KEPT), 0, size),
              f'{name}, a D that keeps it': (dict(table=table, kept=KEPT + unchecked, low=1), 1, size and size - 2 * 58982400),
              f'{name}, said with 0': (dict(table=table, kept=KEPT, low=0), 0, size), f'{name}, said with 2': (dict(table=table, kept=KEPT, low=2), 0, size)}
AROUND = [(0xb1000000, 0xb1100000), (0xdfda0000, 0xf3800000)]
CASES |= {
    'A: no table': (dict(table=None, low=1), 0, 0),
    'said with 2, nothing adopted': (dict(table=AROUND, low=2, outside=0), 0, 0),
    'the first page is in use': (dict(table=[(0xe0001000, 0xf3800000)], low=1), 0, None),
    'the last page is in use': (dict(table=[(0xe0000000, 0xe707f000), (0xe7080000, 0xf3800000)], low=1), 0, None),
    'a page in the middle is in use': (dict(table=[(0xe0000000, 0xe3840000), (0xe3841000, 0xf3800000)], low=1), 0, None),
    'in two runs': (dict(table=[(0xe0000000, 0xe3840000), (0xe3840000, 0xf3800000)], low=1), 0, 0x13800000),
    'a run of just that': (dict(table=[PICTURES], low=1), 1, 0),
    'a run around it': (dict(table=[(0xdfda0000, 0xe7081000)], low=1), 1, 0x260000 + 0x1000),
    'not RAM of the device tree': (dict(table=AROUND, low=1, dram=(0x8c0000000, 0x340000000), phys=0x8c0004000), 0, 0),
    'the RAM ends in it': (dict(table=AROUND, low=1, dram=(0xb0000000, 0x35000000)), 0, 0x100000),
    # The kernel does not ask the kept list: wuji-memory-check.py refuses such an image.
    'kept by hand': (dict(table=AROUND, kept=[PICTURES], low=1), 1, 0x100000 + 0x260000 + 0xc780000), 'kept by hand, nothing adopted': (dict(table=AROUND, kept=[PICTURES], low=1, outside=0), 1, 0),
    'more than that kept by hand': (dict(table=AROUND, kept=[(0xdf000000, 0xe8000000)], low=1), 1, 0x100000 + 0xb800000), 'a page of it kept by hand': (dict(table=AROUND, kept=[(0xe0000000, 0xe0001000)], low=1), 1, None),
    # A table that DarwinBoot does not make: neither memory for the display nor any below 4 GiB. Without the argument it is as it always was.
    'the other way round': (dict(table=AROUND[::-1], low=1), 0, 0), 'the other way round, nothing adopted': (dict(table=AROUND[::-1], low=1, outside=0), 0, 0), 'the other way round, without it': (dict(table=AROUND[::-1]), 0, 0x100000 + 0x13a60000),
    'a page of it once more': (dict(table=[PICTURES, (0xe0001000, 0xe0002000)], low=1), 0, 0), 'a page of it before': (dict(table=[(0xe0001000, 0xe0002000), PICTURES], low=1), 0, 0),
    'a page of it once more, nothing adopted': (dict(table=[PICTURES, (0xe0001000, 0xe0002000)], low=1, outside=0), 0, 0), 'it twice': (dict(table=[PICTURES, PICTURES], low=1), 0, 0),
    'runs that overlap elsewhere': (dict(table=[(0xb1000000, 0xb1100000), (0xb10ff000, 0xb1200000), PICTURES], low=1), 0, 0), 'past the end of memory': (dict(table=[PICTURES, (0xf0000000, 0x1000)], low=1), 0, 0),
    'an empty one between': (dict(table=[AROUND[0], (0, 0), AROUND[1]], low=1), 1, 0x100000 + 0x13a60000 - 2 * 58982400),
}


def suite(lib, rounds=3000):
    """What is wrong, or None."""
    for name, (given, aside, left) in CASES.items():
        got = asked(lib, given); want = model(**given)
        if got != want or bool(got[0][0]) != bool(aside) or left is not None and sum(b - a for a, b in got[1]) != left: return name, got, want
        if given.get('outside') == 0 and given.get('low') != 1 and lib.touched(): return name, 'the table is read for nothing'
    # 64 runs are all there is room for: the 65th is lost, and the kernel says so.
    crowd = [(0xb1000000 + i * 8192, 0xb1001000 + i * 8192) for i in range(63)]
    for more, said, count in (((0xe0000000, 0xe7081000), '', 64), ((0xdffff000, 0xe7081000), FULL, 64), ((0xdffff000, 0xe7080000), '', 64)):
        aside, runs, _, fault = asked(lib, dict(table=crowd + [more], low=1))
        if (aside, len(runs), fault) != (PICTURES, count, said) or minus(runs, [PICTURES]) != runs: return 'the table is full', more, aside, len(runs), fault
    rng = random.Random(303)
    for i in range(rounds):
        cuts = sorted(rng.choice((rng.randrange(0xafe00, 0x100000) << 12, rng.choice(PICTURES) + rng.randrange(-2, 3) * 4096, rng.randrange(0xb0000000, 1 << 32))) for _ in range(rng.choice((2, 2, 4, 8, 12))))
        table = list(zip(cuts[::2], cuts[1::2])); more = sorted(rng.randrange(0xb0000, 0x100000) << 12 for _ in range(rng.choice((0, 2, 6))))
        odd = rng.randrange(6)      # one table in three is out of order, or has a part of one run twice
        if odd == 0: rng.shuffle(table)
        if odd == 1: lo, hi = rng.choice(table); table.insert(rng.randrange(len(table) + 1), (lo, (lo + hi) // 2))
        given = dict(table=table, kept=rng.choice((None, KEPT, list(zip(more[::2], more[1::2])))), outside=rng.choice((-1, -1, 0, 1)), low=rng.choice((-1, 0, 1, 1, 1, 2)))
        got, want = asked(lib, given), model(**given)
        if got != want: return f'random {i}', given, got, want
        if got[0][0] and minus(got[1], [PICTURES]) != got[1]: return f'random {i}', given, 'a run has a page of the pictures'


BROKEN = [
    ('((!wanted && pictures != 1) || SecureDT', '(!wanted || SecureDT'), ('((!wanted && pictures != 1) || SecureDT', '(SecureDT'), ('pictures = 0;', 'pictures = 1;'), ('if (pictures == 1 && base', 'if (pictures && base'), ('if (pictures == 1 && base', 'if (base'),
    ('base <= ARM_VM_DP_LOW_BASE &&', 'base < ARM_VM_DP_LOW_BASE &&'), ('base <= ARM_VM_DP_LOW_BASE &&', ''), ('&& end >= ARM_VM_DP_LOW_BASE + ARM_VM_DP_LOW_BYTES', ''), ('end >= ARM_VM_DP_LOW_BASE + ARM_VM_DP_LOW_BYTES)', 'end > ARM_VM_DP_LOW_BASE + ARM_VM_DP_LOW_BYTES)'),
    ('\t\t\tarm_vm_outside_add(base, ARM_VM_DP_LOW_BASE, reserved, reserved_size, 0);\n', ''), ('\t\t\tbase = ARM_VM_DP_LOW_BASE + ARM_VM_DP_LOW_BYTES;\n', ''), ('\t\t\tarm_vm_dp_low_base = ARM_VM_DP_LOW_BASE;\n', ''),
    ('arm_vm_outside_add(base, ARM_VM_DP_LOW_BASE, reserved, reserved_size, 0)', 'arm_vm_outside_add(base, ARM_VM_DP_LOW_BASE, NULL, 0, 0)'), ('\t\tif (wanted) {\n', '\t\tif (1) {\n'), ('\t\t\tif (!wanted) {\n\t\t\t\treturn;\n\t\t\t}\n', ''), ('(2ULL * 5120 * 2880 * 4)', '(2ULL * 5120 * 2160 * 4)'), ('LOW_BASE      0xe0000000ULL', 'LOW_BASE      0xe0001000ULL'),
    ('*bytes = arm_vm_dp_low_base != 0 ? ARM_VM_DP_LOW_BYTES : 0;', '*bytes = ARM_VM_DP_LOW_BYTES;'),
    # the order of the table, and its room
    ('i = 0; pictures == 1 && arm_vm_outside_pair', 'i = 0; arm_vm_outside_pair'), ('i = 0; pictures == 1 && arm_vm_outside_pair', 'i = 0; false && arm_vm_outside_pair'), ('if (end < base || base < last)', 'if (end < base || (0 && base < last))'), ('if (end < base || base < last)', 'if (base < last)'),
    ('if (end < base || base < last)', 'if (end < base || base <= last)'), ('\t\tlast = end;\n', ''), ('\t\tif (end == base) {\n\t\t\tcontinue;\n\t\t}\n', ''), ('\t\t\tarm_vm_outside_fault = " TABLE NOT IN ORDER";\n\t\t\treturn;\n', '\t\t\tarm_vm_outside_fault = " TABLE NOT IN ORDER";\n'),
    ('\t\t\tarm_vm_outside_fault = " TABLE NOT IN ORDER";\n', ''), ('\t\tarm_vm_outside_fault = " TABLE FULL";\n', ''),
]
if __name__ == '__main__':
    if not {'B', 'C', 'C4'} <= TABLES.keys(): sys.exit(__doc__)
    with tempfile.TemporaryDirectory() as folder:
        fault = suite(library(SOURCE, folder, 'good'))
        if fault: sys.exit(f'WRONG: {fault}')
        print(f'memory for the external display: {len(CASES) + 3} cases and 3000 random tables')
        for n, (old, new) in enumerate(BROKEN if '--mutate' in sys.argv else ()):
            assert SOURCE.count(old) == 1, old
            if not suite(library(SOURCE.replace(old, new), folder, f'broken{n}')): sys.exit(f'NOT CAUGHT: {old} -> {new}')
        if '--mutate' in sys.argv: print(f'{len(BROKEN)} changes of the source caught')
