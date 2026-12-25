#!/usr/bin/env python3
"""Host check of the kernel components: wuji-prelink.py, wuji_component_check.py, build-wuji-c.py and the files that go with them.

usage: check-wuji-component-host.py NATIVE KERNELCACHE XNU_PRELINK PROFILE.toml WORK [--case REGEX] [--mutate] [--real NAME OBJECT...]...
       (NATIVE: a macOS kernel as it goes into emit_prelink.py; WORK: a directory for objects, not /tmp, kept between runs)

Assembles the collection as the build does, without components and with one and two of them, and decodes the result again: every relocation against
the symbol it names, every byte that is not ours against the collection without components. Then come objects that must be refused and finished
images with one thing wrong that the self-check must name. Exits 1 when a case fails. --mutate also breaks the scripts in one place at a time and
expects the case named with it to fail. Two processes, two minutes, with --mutate about three; --case takes a part of either. --real assembles the
objects of a real driver, each file by itself and in one archive, with a kmod_info where none of them has one."""
import argparse
import copy
import hashlib
import multiprocessing
import os
import pickle
import plistlib
import re
import struct
import subprocess
import sys
import tomllib
import traceback
import types
import uuid
from collections import Counter
from pathlib import Path

parser = argparse.ArgumentParser(usage=__doc__)
for argument in ('native', 'cache', 'xnu', 'profile', 'work'):
    parser.add_argument(argument, type=lambda a: Path(a).resolve())
parser.add_argument('--case', default='')
parser.add_argument('--mutate', action='store_true')
parser.add_argument('--real', action='append', nargs='+', default=[])
OPTIONS = parser.parse_args()
NATIVE, CACHE, XNU, PROFILE, WORK = OPTIONS.native, OPTIONS.cache, OPTIONS.xnu, OPTIONS.profile, OPTIONS.work
HERE = Path(__file__).resolve().parent
REPO = HERE.parent
os.environ['XNU_PRELINK'] = str(XNU)
sys.path[:0] = [str(XNU)]
import emit_prelink
import fileset_emit
import fileset_segmented
from kc_image import Image, signed

BASE = fileset_segmented.SegmentedEmit
NATIVE_CHAINS, CHAIN_READER = BASE.rewrite_native_chains, fileset_segmented.ChainReader
# Collections that ran on the tablet: LC_UUID of the native kernel -> SHA-256 of what emit_prelink.py made of it and macOS 27.3 (26C5035r).
KNOWN = {'5f07b1cf-7c26-3a93-b781-656467ceae68': '223331beba217e4d97d97e792ff956ce72fa5b2af7b8c03cc4dd2c47aa9a0c41',   # 36i
         'bd2853e3-4f0b-3e68-af31-8d9ac51c5d9f': 'f620ec812245f25af1d4d323b2e92c13b17c0a4b93bcd427799040bf6603e00b'}   # 36m
S = types.SimpleNamespace(alias={'_wuji_bt_register': '_native_legacy_display_late_probe', '_wuji_video_register': '_native_legacy_set_refresh_properties',
                                 '_wuji_video_now': '_native_legacy_default_surface_create', '_wuji_video_thread': '_native_legacy_relbufinfo_notify_dispatch',
                                 '_wuji_wifi_register': '_wuji_ar_open_dp_device', '_wuji_memory': '_wuji_ar_parse', '_wuji_memory_clean': '_wuji_ar_prm_clock',
                                 '_wuji_memory_free': '_wuji_ar_dp_write', '_wuji_memory_physical': '_wuji_ar_graph_command',
                                 '_wuji_memory_uncached': '_wuji_ar_open_dp_stream', '_wuji_registers': '_wuji_ar_prm_vote'}, checked=0)   # the finished collection without components, and where the emitter stood; the workers inherit it


# ---- running the scripts

def load(name, changes=()):
    source = (HERE / name).read_text()
    for old, new in changes:
        if source.count(old) != 1:
            raise SystemExit(f'{name} has {source.count(old)} times: {old}')
        source = source.replace(old, new)
    module = types.ModuleType(name.removesuffix('.py'))
    module.__file__ = str(HERE / name)
    exec(compile(source, name, 'exec'), module.__dict__)
    return module


def scripts(changes=()):
    """Both scripts, each with the changes meant for it."""
    fileset_segmented.SegmentedEmit = BASE   # what wuji-prelink.py derives its class from
    checker = sys.modules['wuji_component_check'] = load('wuji_component_check.py', [c[1:] for c in changes if c[0] == 'check'])
    prelink = load('wuji-prelink.py', [c[1:] for c in changes if c[0] == 'prelink'])
    prelink.EXPORTS = WORK / 'exports.txt'
    return types.SimpleNamespace(prelink=prelink, check=checker.check)


def files(component):
    """A component in these tests is one path or a list of them."""
    return component if isinstance(component, list) else [component]


def command(main, *components):
    """Run a script's main() with the build's arguments; the image comes back instead of being written."""
    images = []
    fileset_emit.write_candidate = lambda image, *_: images.append(image)
    fileset_segmented.SegmentedEmit, BASE.rewrite_native_chains, fileset_segmented.ChainReader = BASE, NATIVE_CHAINS, CHAIN_READER
    spec = tomllib.loads(PROFILE.read_text())['kernel']['prelink']
    sys.argv = ['x', *(x for c in components for x in ('--component', *map(str, files(c)))), '--kernel', str(NATIVE), '--prelinked', str(CACHE), '--slide=0',
                *(x for r in spec['roots'] for x in ('--root', r)), '--early-security-init', spec['early_security_init'],
                '--output', str(WORK / 'never-written.macho')]
    main()
    return images[0]


class Watch(BASE):
    def rewrite_native_chains(self):
        super().rewrite_native_chains()
        S.emit = self


def snapshot():
    """Kept in WORK for the next run; the cases "none" and "command" go the whole way and would show a stale one."""
    def main():
        fileset_segmented.SegmentedEmit = Watch
        emit_prelink.main()
    key = hashlib.sha256(b''.join(p.read_bytes() for p in (NATIVE, CACHE, PROFILE, *sorted(XNU.glob('*.py'))))).hexdigest()
    kept = WORK / f'snapshot-{key[:16]}.pickle'
    if kept.exists():
        S.__dict__.update(pickle.loads(kept.read_bytes()))
        return
    S.data = command(main)
    S.fixups, S.starts_at = Image(S.data).fixups(), S.emit.starts_at
    S.emit = types.SimpleNamespace(**S.emit.__dict__)
    kept.write_bytes(pickle.dumps({k: getattr(S, k) for k in ('data', 'fixups', 'starts_at', 'emit')}))


def assemble(prelink, objects, before=None, between=None):
    """What emit_images() does with components, from the finished collection without them; case "one" shows that it comes to the same."""
    BASE.rewrite_native_chains = lambda self: None
    fileset_segmented.ChainReader = lambda *_: types.SimpleNamespace(pages=lambda name: {})   # S.fixups has what it reads from Apple's collection
    emit = object.__new__(prelink.Emit)
    emit.__dict__.update(S.emit.__dict__)
    emit.data, emit.native_pointers, emit.layout = bytearray(S.data), dict(S.fixups), copy.copy(S.emit.layout)
    emit.layout.occupied, emit.layout.roots = list(S.emit.layout.occupied), {k: dict(v) for k, v in S.emit.layout.roots.items()}
    emit.table_cursor = emit.layout.table_begin
    prelink.Emit.components = [prelink.Component(files(c)) for c in objects]
    if before:
        before(emit)
    emit.rewrite_native_chains()
    if between:
        between(emit)
    emit.rebuild_linkedit()
    if emit.starts_at != S.starts_at and not between:   # between: for the self-check only
        raise RuntimeError('the shortcut does not hold for this component: the fixup table grew')
    emit.patch_headers()
    return bytes(emit.data)


# ---- objects

KEXT = (REPO / 'components/WujiKext.h').read_text().replace('#pragma once\n', '')
SAMPLE = (REPO / 'components/sample/WujiComponentSample.c').read_text().replace('#include "../WujiKext.h"\n', KEXT)
# Every relocation in every form that wuji-prelink.py knows, with addends of both signs and each load width.
MORE = r'''
extern const char version[];
static const char message[] = "hello world";
static int numbers[16] = {1, 2, 3};
const char *const middle = message + 6;
const char *third = version + 3;
int *const back = &numbers[5];
int far(void) { return version[4097] + numbers[9]; }
int near(int x) { return printf("%s %d", middle, x + version_major) + *back + *third; }
__asm__(".text\n.p2align 2\n.globl _uses\n_uses:\n"
	"adrp x0, _numbers@PAGE+16\nadd x0, x0, _numbers@PAGEOFF+16\nadrp x1, _wide@PAGE\n.arch_extension fp\nldr q0, [x1, _wide@PAGEOFF+16]\n"
	"ldrb w2, [x1, _wide@PAGEOFF+3]\nldrh w2, [x1, _wide@PAGEOFF+2]\nldr x2, [x1, _wide@PAGEOFF+8]\nstr w2, [x1, _wide@PAGEOFF+4]\n"
	"bl _far+4\nb _printf\n"
	".section __DATA,__data\n.p2align 4\n_wide: .quad 1, 2\n.quad _numbers-8\n.quad (_numbers-8)@AUTH(da,1234,addr)\n.quad _version@AUTH(ib,7)\n"
	".long _uses-_wide-4\n.long _wide-_uses\n.quad _wide-_uses+16\n"
	".section __DATA,__const\n.p2align 3\n.globl _delta\n_delta: .quad _near-_far\n.long _far-_delta\n.long _near-_delta+4\n"
	".section __TEXT,__const\n.p2align 3\n.quad _far-_near\n.long _near-_far+8\n");
'''
SECOND = SAMPLE.replace('wuji.component.sample", "1.0"', 'wuji.test.second", "2.1.3"') + MORE
UNSIGNED, SUBTRACTOR, BRANCH, PAGE, PAGEOFF, GOT_PAGE, GOT_PAGEOFF, POINTER_TO_GOT, TLVP, TLVP_OFF, ADDEND, AUTHENTICATED = range(12)
# One component of three objects: each uses the others' functions and data, all three have a "value" and a "kept" of their own and the last a "first",
# the second has a constant table of functions of all three and of the kernel and a pointer to the kernel's data, and no section is aligned as in the one before.
FIRST = SAMPLE.replace('wuji.component.sample', 'wuji.test.several').replace('static int starts;', 'static int starts; int total(int);').replace(
    'current(++starts);', 'current(++starts); if (total(3) < 0) return 5;') + r'''
extern int third(int); extern int (*const table[4])(int); extern const int *const darwin; extern int shared[3];
static char kept = 1;
__attribute__((noinline)) static int value(void) {return ++kept;}
int first(int x) {return value() + third(x) + shared[2];}
int total(int x) {return first(x) + table[x & 3](x) + *darwin;}
'''
MIDDLE = r'''
extern const int version_major; extern int printf(const char *format, ...); extern int first(int), third(int);
__attribute__((aligned(64))) static int kept = 7;
__attribute__((noinline)) static int value(void) {return kept -= 2;}
static int local(int x) {return printf("%d", x) + value();}
int shared[3] = {1, 2, 3};
int (*const table[4])(int) = {first, local, third, local};
const int *const darwin = &version_major;
'''
LAST = r'''
extern int shared[3];
static long long kept;
__attribute__((noinline)) static int value(void) {return (int)++kept;}
__attribute__((noinline)) static int first(void) {return (int)--kept;}
__attribute__((visibility("hidden"))) int third(int x) {return value() + first() + shared[x & 1];}
int (*const constant)(int) = third;
'''


class Object:
    """A second reader of .o files, for the expected values and for spoiling them."""

    def __init__(self, path):
        self.path, self.raw = path, bytearray(path.read_bytes())
        self.sections, self.symbols, at = [], [], 32
        for _ in range(struct.unpack_from('<I', self.raw, 16)[0]):
            kind, length = struct.unpack_from('<2I', self.raw, at)
            if kind == 0x19:
                for s in range(at + 72, at + length, 80):
                    names = [self.raw[s + i:s + i + 16].rstrip(b'\0').decode() for i in (16, 0)]
                    self.sections.append((*names, *struct.unpack_from('<2Q2I2I', self.raw, s + 32), s))
            elif kind == 2:
                table, count, strings, _ = struct.unpack_from('<4I', self.raw, at + 8)
                for n in range(count):
                    name, flags, section, _, value = struct.unpack_from('<I2BHQ', self.raw, table + 16 * n)
                    self.symbols.append((self.raw[strings + name:self.raw.index(b'\0', strings + name)].decode(), flags, section, value, table + 16 * n))
            at += length

    def records(self):
        """(segment, section, record's file offset, place's file offset, address, symbol, pcrel, length, extern, type)"""
        for segment, name, _, _, offset, _, table, count, _ in self.sections:
            for n in range(count):
                at, word = struct.unpack_from('<iI', self.raw, table + 8 * n)
                yield (segment, name, table + 8 * n, offset + at, at, word & 0xffffff, word >> 24 & 1, word >> 25 & 3, word >> 27 & 1, word >> 28)

    def record(self, kind, length=None, n=0):
        return [r for r in self.records() if r[9] == kind and length in (None, r[7])][n]

    def rewrite(self, r, at=None, symbol=None, pcrel=None, length=None, external=None, kind=None):
        old = (r[4], *r[5:])
        at, symbol, pcrel, length, external, kind = (o if n is None else n for o, n in zip(old, (at, symbol, pcrel, length, external, kind)))
        struct.pack_into('<iI', self.raw, r[2], at, symbol | pcrel << 24 | length << 25 | external << 27 | kind << 28)

    def number(self, name):
        return [s[0] for s in self.symbols].index(name)


def compiled(name, source, script=(), extra=()):
    """Build SOURCE with build-wuji-c.py, or with a copy of it that has other options."""
    text = (HERE / 'build-wuji-c.py').read_text()
    for old, new in script:
        if text.count(old) != 1:
            raise SystemExit(f'build-wuji-c.py has {text.count(old)} times: {old}')
        text = text.replace(old, new)
    (WORK / f'{name}.c').write_text(source)
    (WORK / f'{name}-build.py').write_text(text)
    subprocess.run([sys.executable, '-B', str(WORK / f'{name}-build.py'), str(WORK / f'{name}.c'), str(WORK / f'{name}.o'), *extra], check=True)
    return WORK / f'{name}.o'


def spoiled(name, change, source='second'):
    o = Object(WORK / f'{source}.o')
    change(o)
    (WORK / f'{name}.o').write_bytes(o.raw)
    return WORK / f'{name}.o'


def negative(o):
    """clang writes an addend below zero over the type of its record (type 15, which is refused); as ld64 reads it, it has 24 bits."""
    both = [r for r in o.records() if r[9] == ADDEND and r[5] == 16]
    if len(both) < 2:
        raise SystemExit('the second object has no addend to turn')
    for r in both:
        o.rewrite(r, symbol=-16 & 0xffffff)


# ---- decoding the result

HOME = {('__TEXT', '__text'): '__TEXT_EXEC', ('__TEXT', '__const'): '__TEXT', ('__TEXT', '__cstring'): '__TEXT', ('__DATA', '__const'): '__DATA_CONST',
        ('__TEXT', '__literal16'): '__TEXT', ('__TEXT', '__ustring'): '__TEXT', ('__TEXT', '__literal8'): '__TEXT', ('__DATA_CONST', '__const'): '__DATA_CONST',
        ('__DATA', '__data'): '__DATA', ('__DATA', '__bss'): '__DATA', ('__DATA', '__common'): '__DATA', ('__TEXT', '__literal4'): '__TEXT'}


def exported(image):
    """The finished collection's own symbol table: global name -> address."""
    kernel = Image(image, Image(image).entries['com.apple.kernel'][1])
    table, count, strings, _ = struct.unpack_from('<4I', image, kernel.command(2)[0] + 8)
    return {image[strings + n:image.index(b'\0', strings + n)].decode(): value for n, kind, _, _, value
            in struct.iter_unpack('<I2BHQ', image[table:table + 16 * count]) if kind & 0xee == 0x0e and kind & 1}


def verify(image, objects):
    wrong, final = [], Image(image)
    fixups, kernel, expected, ranges, names = final.fixups(), exported(image), set(), [], []

    def word(site, width=4):
        return int.from_bytes(image[site - final.base:site - final.base + width], 'little')

    for component in objects:
        members = [Object(path) for path in files(component)]
        kmod, holder = next((s, o) for o in members for s in o.symbols if s[0] == '_kmod_info')
        raw = holder.sections[kmod[2] - 1]
        at = raw[4] + kmod[3] - raw[2] + 16
        name = holder.raw[at:at + 64].split(b'\0')[0].decode()
        names.append(name)
        kext = Image(image, final.entries[name][1])
        ranges += [(s['va'], s['va'] + s['size']) for s in kext.segments]
        # The sections of one name and kind lie one behind the other, in the order of the objects.
        room = {}
        for s in kext.segments:
            for at in range(s['command_offset'] + 72, s['command_offset'] + 72 + 80 * struct.unpack_from('<I', image, s['command_offset'] + 64)[0], 80):
                va, size, _, power, _, _, flags = struct.unpack_from('<2Q5I', image, at + 32)
                room[s['name'], image[at:at + 16].rstrip(b'\0').decode(), flags] = [va, va + size, power, 0]
        bases = {}
        for o in members:
            for index, (segment, section, _, size, _, power, _, _, header) in enumerate(o.sections):
                if size and segment != '__LD' and not o.raw[header + 67] & 0x02:   # S_ATTR_DEBUG
                    place = room.get((HOME.get((segment, section)), section, *struct.unpack_from('<I', o.raw, header + 64)))
                    if not place:
                        return [f'{name}: {segment},{section} is missing: {kext.sections}']
                    base = place[0] + (1 << power) - 1 & -(1 << power)
                    if any(image[place[0] - final.base:base - final.base]):
                        wrong.append(f'{name}: old bytes before {segment},{section} of an object')
                    bases[o, index], place[0], place[3] = base, base + size, max(place[3], power)
        for (segment, section, _), (at, end, power, widest) in room.items():
            if at != end or power != widest:
                wrong.append(f'{name}: {segment},{section} ends at {end:#x}, not {at:#x}, with alignment {power}, not {widest}')
        own = {o: [bases.get((o, s[2] - 1), 0) + s[3] - o.sections[s[2] - 1][2] if s[1] & 0xee == 0x0e else None for s in o.symbols] for o in members}
        shared = {s[0]: va for o in members for s, va in zip(o.symbols, own[o]) if va is not None and s[1] & 1}
        for o in members:
            symbols = [va if va is not None else shared.get(s[0], kernel.get(S.alias.get(s[0], s[0]))) for s, va in zip(o.symbols, own[o])]
            free, half = {}, None
            for segment, section, _, offset, at, number, _, length, _, kind in o.records():
                index = [s[:2] for s in o.sections].index((segment, section))
                if (o, index) not in bases:
                    continue
                site, width = bases[o, index] + at, 1 << length
                old, new = int.from_bytes(o.raw[offset:offset + width], 'little'), word(site, width)
                free.setdefault(index, set()).update(range(at, at + width))
                if kind == ADDEND:
                    half = signed(number, 24)
                    continue
                if kind == SUBTRACTOR:
                    half = -symbols[number]
                    continue
                target, half, pair = symbols[number] + (half or 0), None, half is not None
                if kind == UNSIGNED and pair:
                    good = signed(new, 8 * width) == target + signed(old, 8 * width)
                elif kind == UNSIGNED:
                    good = fixups.get(site) == (target + signed(old, 64), 0, None, None, None)
                    expected.add(site)
                elif kind == AUTHENTICATED:
                    good = fixups.get(site) == (target + signed(old & 0xffffffff, 32), 1, old >> 49 & 3, old >> 32 & 0xffff, old >> 48 & 1)
                    expected.add(site)
                elif kind == BRANCH:
                    good = new >> 26 == old >> 26 and site + 4 * signed(new & 0x3ffffff, 26) == target
                elif kind in (PAGE, GOT_PAGE):
                    pages = signed((new >> 5 & 0x7ffff) << 2 | new >> 29 & 3, 21)
                    good = new & 0x9f00001f == old and (site & ~4095) + 4096 * pages == target & ~4095
                elif kind == GOT_PAGEOFF:
                    good = new & 0xffc00000 == 0x91000000 and new & 0x3ff == old & 0x3ff and new >> 10 & 4095 == target & 4095
                else:
                    bytes_ = 1 << (old >> 30) if old & 0x3b000000 == 0x39000000 else 1
                    bytes_ = 16 if old & 0x3f800000 == 0x3d800000 else bytes_
                    good = new & 0xffc003ff == old and (new >> 10 & 4095) * bytes_ == target & 4095
                if not good:
                    wrong.append(f'{name}: {o.path}: {segment},{section}+{at:#x} type {kind} to {o.symbols[number][0]} is {new:#x}')
                S.checked += 1
            for index, (segment, section, address, size, offset, _, _, _, header) in enumerate(o.sections):
                if (o, index) not in bases:
                    continue
                zero = o.raw[header + 64] == 1
                old = bytes(size) if zero else o.raw[offset:offset + size]
                new = image[bases[o, index] - final.base:bases[o, index] - final.base + size]
                skip = free.get(index, set())
                if o is holder and index == kmod[2] - 1:
                    skip |= set(range(kmod[3] - address + 156, kmod[3] - address + 180))
                if any(a != b and i not in skip for i, (a, b) in enumerate(zip(old, new))) or len(new) != size:
                    wrong.append(f'{name}: {o.path}: {segment},{section} is not what the object has')
        filled = sorted([(s['va'], s['va'] + s['size']) for s in kext.sections]
                        + [(kext.base, kext.base + 32 + struct.unpack_from('<I', image, kext.base - final.base + 20)[0])])
        for s in kext.segments:
            ends = [s['va']] + [e for b, e in filled if s['va'] <= b < s['va'] + s['size']]
            begins = [b for b, e in filled if s['va'] <= b < s['va'] + s['size']] + [s['va'] + s['size']]
            if any(any(image[e - final.base:b - final.base]) for e, b in zip(ends, begins)):
                wrong.append(f"{name}: old bytes between the sections of {s['name']}")
    inside = {site for begin, end in ranges for site in fixups if begin <= site < end}
    if inside != expected:
        wrong.append(f'pointers without a relocation: {sorted(map(hex, inside ^ expected))}')
    if {k: v for k, v in fixups.items() if k not in inside} != S.fixups:
        wrong.append('a pointer that is not ours changed')
    # Every other byte is the one of the collection without components.
    roots, layout = S.emit.layout.roots, S.emit.layout
    ranges += [(final.base, final.base + roots['__TEXT']['filesize']), (final.base + layout.table_begin, final.base + layout.table_end),
               (roots['__PRELINK_INFO']['va'], roots['__PRELINK_INFO']['va'] + roots['__PRELINK_INFO']['filesize'])]
    if len(image) != len(S.data):
        wrong.append('the image has another size')
    for block in range(0, len(image), 4096):
        if image[block:block + 4096] != S.data[block:block + 4096]:
            for i in range(block, block + 4096):
                va = final.base + i
                if image[i] != S.data[i] and not any(b <= va < e for b, e in ranges) and not any(va - n in fixups for n in range(8)):
                    wrong.append(f'the byte at {va:#x} is not ours')
                    break
    listed, before = (fileset_emit.prelink_info(Image(d))[1] for d in (image, S.data))
    if [i for i in listed['_PrelinkInfoDictionary'] if i['CFBundleIdentifier'] not in names] != before['_PrelinkInfoDictionary']:
        wrong.append("the property list of Apple's kexts changed")
    if {n: e for n, e in final.entries.items() if n not in names} != Image(S.data).entries or len(names) != len(set(names)):
        wrong.append("the root entries of Apple's kexts changed")
    return wrong


# ---- cases: name -> (rows of the plan's state table, function(scripts) -> what is wrong or None)

CASES = {}
NONE, ONE, TWO = '不带组件', '带一个', '带两个'


def case(name, *cells):
    def add(function):
        CASES[name] = cells, function
    return add


def refused(name, row, path, pattern, **options):
    """An object that must stop the assembly with this message, alone and behind a good one."""
    other = WORK / ('sample.o' if any(b'wuji.test.second' in p.read_bytes() for p in files(path)) else 'second.o')
    for column, objects in ((ONE, [path]), (TWO, [other, path])):
        def run(s, objects=objects):
            try:
                assemble(s.prelink, objects, **options)
            except (SystemExit, ValueError) as error:
                return None if re.search(pattern, str(error)) else f'refused, but with: {str(error)[:600]}'
            return 'accepted'
        CASES[f'{name}/{column}'] = ((row, column),), run


def damaged(name, pattern, change):
    """The good image with one thing changed: the self-check must say what."""
    def run(s):
        image = bytearray(S.one)
        change(image, S.at)
        found = s.check(bytes(image), ['wuji.component.sample'])
        return None if any(re.search(pattern, line) for line in found) else f'found {found or "nothing"}'
    CASES[f'坏/{name}'] = (('自检抓到改坏的成品', ONE),), run


@case('none', ('正常', NONE))
def _(s):
    ours, theirs = command(s.prelink.main), command(emit_prelink.main)
    if ours != theirs or ours != S.data:
        return 'without components the output is not emit_prelink.py\'s'
    if S.known and hashlib.sha256(ours).hexdigest() != S.known:
        return 'the output is not the collection that runs on the tablet'


@case('one', ('正常', ONE))
def _(s):
    image = assemble(s.prelink, [WORK / 'sample.o'])
    return '\n'.join(verify(image, [WORK / 'sample.o'])) or None


@case('two', ('正常', TWO))
def _(s):
    objects = [WORK / 'sample.o', WORK / 'second.o']
    return '\n'.join(verify(assemble(s.prelink, objects), objects)) or None


@case('tight', ('正常', ONE))
def _(s):
    """The component fills a hole up to its last byte, in the page where the next kext begins."""
    return '\n'.join(verify(assemble(s.prelink, [WORK / 'tight.o']), [WORK / 'tight.o'])) or None


@case('old bytes', ('正常', ONE))
def _(s):
    """What removed kexts left in the hole does not show between the sections."""
    clean = assemble(s.prelink, [WORK / 'gap.o'])

    data, bss = (x for x in Image(clean, Image(clean).entries['wuji.component.sample'][1]).sections if x['segment'] == '__DATA')
    if data['va'] + data['size'] == bss['va']:
        return 'the object has no gap'

    def dirty(emit):
        for segment in locate(clean).segments.values():
            emit.data[segment['fileoff']:segment['fileoff'] + segment['size']] = b'\xff' * segment['size']
    return None if assemble(s.prelink, [WORK / 'gap.o'], before=dirty) == clean else 'old bytes stay'


@case('command', ('正常', ONE), ('正常', TWO))
def _(s):
    """The whole command gives what the shortcut in assemble() gives."""
    for objects in ([WORK / 'sample.o'], [WORK / 'sample.o', WORK / 'second.o']):
        if command(s.prelink.main, *objects) != assemble(s.prelink, objects):
            return 'the command and the shortcut disagree'


@case('bypassed', ('正常', ONE))
def _(s):
    """A later XnuPrelink that no longer takes the class from where it is replaced must not pass for a success."""
    original = emit_prelink.main
    emit_prelink.main = lambda: None
    try:
        s.prelink.sys.argv = ['x', '--component', str(WORK / 'sample.o')]
        s.prelink.main()
    except SystemExit as error:
        return None if 'did not go through' in str(error) else str(error)
    finally:
        emit_prelink.main = original
    return 'accepted'


@case('instructions', ('段、重定位、r_extern 不支持', ONE))
def _(s):
    """What no small object can show: distances, and words that are not the instruction the relocation is for."""
    f, site = s.prelink.Component.instruction, 0xfffffff008000000
    good = [(BRANCH, 0x94000000, site + (1 << 27) - 4, 0x95ffffff), (BRANCH, 0x14000000, site - (1 << 27), 0x16000000),
            (PAGE, 0x90000001, site + ((1 << 20) - 1 << 12), 0xf07fffe1), (PAGE, 0x90000001, site - (1 << 32), 0x90800001)]
    bad = [(BRANCH, 0x94000000, site + (1 << 27)), (BRANCH, 0x94000000, site - (1 << 27) - 4), (BRANCH, 0x94000000, site + 2),
           (BRANCH, 0x94000001, site), (BRANCH, 0x54000000, site), (PAGE, 0x90000001, site + (1 << 32)), (PAGE, 0x90000001, site - (1 << 32) - 1),
           (PAGE, 0x90000021, site), (PAGE, 0x10000001, site), (GOT_PAGE, 0x10000001, site), (GOT_PAGEOFF, 0xb9400000, site),
           (GOT_PAGEOFF, 0xf9400400, site), (GOT_PAGEOFF, 0xf9000000, site), (PAGEOFF, 0x91000400, site), (PAGEOFF, 0x91400000, site),
           (PAGEOFF, 0x11000000, site), (PAGEOFF, 0xd1000000, site), (PAGEOFF, 0xf9400000, site + 4), (PAGEOFF, 0x3dc00000, site + 8)]
    for kind, word, target, result in good:
        if f(kind, word, site, target, 'x') != result:
            return f'type {kind} to {target:#x}: {f(kind, word, site, target, "x"):#x}'
    for kind, word, target in bad:
        try:
            return f'type {kind}: {word:#x} to {target:#x} accepted as {f(kind, word, site, target, "x"):#x}'
        except SystemExit:
            pass


@case('build script', ('占位和构建', NONE))
def _(s):
    """As board.toml calls it, in a tree with the two archives of an earlier build, and with the macOS SDK that xcrun puts into the environment."""
    tree = WORK / f'tree-{multiprocessing.current_process().name}'
    out = tree / 'build/corecrypto-2023'
    for folder in (out, tree / 'kits/wuji', tree / 'scripts'):
        folder.mkdir(parents=True, exist_ok=True)
    (tree / 'kits/wuji/WujiNoCorecrypto.c').write_text(S.files['package/WujiNoCorecrypto.c'])
    (tree / 'scripts/build-wuji-c.py').write_text(S.files['scripts/build-wuji-c.py'])
    archives = [out / f'libcorecrypto_kernel_noasm{n}.a' for n in ('', '-namespaced')]
    for a in archives:
        a.write_bytes(b'old')
    script, *arguments = board_line().split()
    subprocess.run([sys.executable, '-B', f'scripts/{script}', *arguments], cwd=tree, check=True, env={**os.environ, 'SDKROOT': str(WORK / 'MacOSX.sdk')})
    left = [a for a in archives if a.exists() and a.read_bytes()[:8] != b'!<arch>\n']
    if left or [a.exists() for a in archives] != [False, True]:
        return f'old archives stay: {left}'
    o = Object(archives[1].with_suffix('.o'))
    symbols = {n: (flags, struct.unpack_from('<H', o.raw, at + 6)[0], section) for n, flags, section, _, at in o.symbols}
    defined = {n for n, (flags, _, _) in symbols.items() if flags & 1 and flags & 0x0e}
    field = [x for x in o.sections if x[:2] == ('__TEXT', '__fips_hmacs')]
    if defined != {'_corecrypto_kext_start', '_wuji_fips_hmac_placeholder'} or [n for n, v in symbols.items() if v[0] == 1 and not v[2]] != ['_panic']:
        return f'the archive defines {defined}'
    if len(field) != 1 or field[0][3] != 32 or not symbols['_wuji_fips_hmac_placeholder'][1] & 0x20:   # N_NO_DEAD_STRIP
        return 'the link will strip the HMAC field'


@case('board and hook', ('占位和构建', NONE))
def _(s):
    """What only the Mac build runs: the archive lists, the hook and the compiler options."""
    board = tomllib.loads(S.files['board.toml'])['os_overrides']
    for name, override in board.items():
        lines = [a for a in override.get('kernel', {}).get('archives', []) if 'corecrypto' in a.lower()]
        if name.startswith('macos-27.3') and (len(lines) != 1 or lines[0] != board_line()):
            return f'{name}: {lines}'
        if name.startswith('ipados') and any('build-wuji-c.py' in line for line in lines):
            return f'{name} lost its corecrypto'
    hook, stack, seen = S.files['package/LegacyDisplayProbe.cpp'], [], []
    if '\n#include <libkern/c++/OSKext.h>\n' not in hook:
        return 'the hook has no declaration of OSKext'
    for line in hook.splitlines():
        if re.match(r'#\s*if', line):
            stack.append(line)
        elif re.match(r'#\s*endif', line):
            stack.pop()
        elif '"wuji.component.' in line or 'loadKextWithIdentifier(' in line:
            seen.append((list(stack), line))
    if (len(seen) != 2 or any(where != ['#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX'] for where, _ in seen) or '"wuji.component.sample"' not in seen[0][1]
            or not re.fullmatch(r'\s*for \(const char \*name : components\) WUJI_LOG\(.*, name, OSKext::loadKextWithIdentifier\(name, false\)\);', seen[1][1])):
        return f'the hook is not for macOS only: {seen}'
    missing = [f for f in ('-fptrauth-calls', '-fptrauth-intrinsics', '-fptrauth-function-pointer-type-discrimination', '-mbranch-protection=bti')
               if f"'{f}'" not in S.files['scripts/build-wuji-c.py']]
    if missing:
        return f'compiler options missing: {missing}'
    if 'com.apple.kec.corecrypto' not in Image(S.data).entries:
        return "Apple's corecrypto is not in the collection"


def board_line():
    return tomllib.loads(S.files['board.toml'])['os_overrides']['macos-27.3-26C5035r']['kernel']['archives'][0]


def native_name(wanted):
    """A symbol of this kernel of the wanted sort, for the objects that must not get one."""
    native, table = S.emit.native, {}
    at, count, strings, _ = struct.unpack_from('<4I', native.data, native.command(2)[0] + 8)
    for n in range(count):
        name, kind, _, _, value = struct.unpack_from('<I2BHQ', native.data, at + 16 * n)
        if not kind & 0xe0 and kind & 0x0e == 0x0e:
            table.setdefault(native.data[strings + name:native.data.index(b'\0', strings + name)].decode(), []).append((kind, value, at + 16 * n))
    home = {s['name']: (s['va'], s['va'] + s['size']) for s in native.segments}
    return wanted(table, home)


def refusals():
    row = '符号没有、static、重名、段不对'
    fit = re.compile('_[a-z][a-z0-9_]*')
    static = native_name(lambda t, h: min(n for n, v in t.items() if fit.fullmatch(n) and len(v) == 1 and not v[0][0] & 0x11))
    boot = native_name(lambda t, h: min(n for n, v in t.items() if fit.fullmatch(n) and len(v) == 1 and v[0][0] & 1
                                        and any(h[s][0] <= v[0][1] < h[s][1] for s in ('__KLD', '__BOOTDATA', '__KLDDATA') if s in h)))

    with (WORK / 'exports.txt').open('a') as public:   # so that nothing but their place is wrong
        public.write(f'{static} {boot}\n')

    def uses(name):
        return SAMPLE.replace('current(++starts);', f'{name[1:]}(); current(++starts);').replace('static int starts;', f'static int starts; extern void {name[1:]}(void);')
    refused('no such symbol', row, compiled('missing', uses('_wuji_no_such_thing')), '_wuji_no_such_thing does not exist')
    refused('static symbol', row, compiled('static', uses(static)), re.escape(static) + ' is static to one file')
    refused('boot symbol', row, compiled('boot', uses(boot)), re.escape(boot) + ' is in __')
    printf, other = native_name(lambda t, h: (t['_printf'][0], t['_panic'][0]))

    def twice(emit):
        emit.native = copy.copy(emit.native)
        data = bytearray(emit.native.data)
        data[other[2]:other[2] + 4] = data[printf[2]:printf[2] + 4]
        emit.native.data = bytes(data)
    refused('ambiguous symbol', row, WORK / 'sample.o', '_printf has more than one definition', before=twice)
    refused('common symbol', row, compiled('common', SAMPLE.replace('static int starts;', 'int starts;'), [("'-fno-common'", "'-fcommon'")]),
            r'common\.o: _starts is a weak or common symbol')

    def debug(name, source='sample'):   # the same symbol as an entry for debuggers (N_STAB)
        def apply(o):
            at = o.symbols[o.number(name)][4] + 4
            o.raw[at], o.raw[at + 2] = o.raw[at] & 0x0e | 0x20, 0xc0   # its n_desc is no sign of a weak one
        return spoiled('stab' + name, apply, source)
    refused('debug symbol', row, debug('_say'), 'refers to _say, an absolute or debug symbol')
    refused('debug symbol without a value', row, debug('_printf'), 'refers to _printf, an absolute or debug symbol')

    row = '段、重定位、r_extern 不支持'
    refused('section', row, compiled('section', SAMPLE.replace('static int starts;', '__attribute__((section("__DATA,__odd"))) static int starts = 1;')),
            'no place for section __DATA,__odd')
    refused('alignment', row, compiled('aligned', SAMPLE.replace('static int starts;', 'static int starts; __attribute__((used, aligned(32768))) static char far;')),
            'wants more than a page of alignment')
    say = lambda kind: f'relocation type {kind} of this form'

    def change(name, which, pattern, n=0, **fields):
        refused(name, row, spoiled('r-' + re.sub(r'\W+', '-', name), lambda o: o.rewrite(o.record(which, None, n), **fields)), pattern)
    row = '指针不在可写段'
    for name, extra in (('authenticated pointer', 'int (*const table[1])(const char *, ...) __attribute__((used, section("__TEXT,__const"))) = {printf};'),
                        ('plain pointer', 'const char *const text[1] __attribute__((used, section("__TEXT,__const"))) = {version};'),
                        ('pointer in the code', '__asm__(".text\\n.p2align 3\\n.quad _version");'),
                        ('pointer to its own data', 'const void *const own[1] __attribute__((used, section("__TEXT,__const"))) = {&starts};')):
        refused(name + ' among constants' * ('code' not in name), row, compiled('p-' + name.replace(' ', '-'), SAMPLE + 'extern const char version[];' + extra),
                r'__TEXT,__(const|text)\+0x[0-9a-f]+: a pointer in memory that is not for data')
    row = '段、重定位、r_extern 不支持'
    change('section-relative relocation', PAGE, say(PAGE), external=0)
    change('external addend', ADDEND, say(ADDEND), external=1)
    for kind in (POINTER_TO_GOT, TLVP, TLVP_OFF, 12):
        change(f'type {kind}', UNSIGNED, say(kind), kind=kind)
    change('absolute branch', BRANCH, say(BRANCH), pcrel=0)
    change('relative pointer', UNSIGNED, say(UNSIGNED), pcrel=1)
    change('long branch', BRANCH, say(BRANCH), length=3)
    change('short authenticated pointer', AUTHENTICATED, say(AUTHENTICATED), length=2)
    change('pointer of 2 bytes', UNSIGNED, say(UNSIGNED), length=1)
    change('relocation before the section', PAGE, say(PAGE), at=-4)
    change('relocation behind the section', PAGE, say(PAGE), at=1 << 20)
    change('relocation between two instructions', PAGE, say(PAGE), n=-1, at=2)
    lone = next(i for i, r in enumerate([r for r in Object(WORK / 'second.o').records() if r[9] == UNSIGNED and r[7] == 3]) if r[1] == '__const' and r[4] >= 16)
    refused('lone pointer of 4 bytes', row, spoiled('r-lone4', lambda o: o.rewrite(o.record(UNSIGNED, 3, lone), length=2)), 'a pointer of this form')
    change('addend without its other half', ADDEND, 'without its other half|half a relocation', at=0)
    refused('addend for a pointer', row, spoiled('r-addend-pointer', lambda o: o.rewrite(o.record(SUBTRACTOR, 3), kind=ADDEND, external=0, length=2)),
            'without its other half')
    refused('two lengths in a difference', row, spoiled('r-lengths', lambda o: o.rewrite(o.record(SUBTRACTOR, 2), length=3)), 'without its other half|of this form')

    def last(o):   # the last record of a section becomes a subtractor
        r = [r for r in o.records() if r[1] == '__text'][-1]
        o.rewrite(r, kind=SUBTRACTOR, pcrel=0)
    refused('difference without its other half', row, spoiled('r-last', last, 'sample'), 'ends with half a relocation')

    def content(kind, length, function, n=0):
        def apply(o):
            r = o.record(kind, length, n)
            width = 1 << length
            value = function(int.from_bytes(o.raw[r[3]:r[3] + width], 'little'))
            o.raw[r[3]:r[3] + width] = value.to_bytes(width, 'little')
        return apply
    for name, value in (('difference too large', 0x7fffffff), ('difference too small', 0x80000000)):
        refused(name, row, spoiled('r-' + name.replace(' ', '-'), lambda o: [content(SUBTRACTOR, 2, lambda _: value, n)(o) for n in range(4)]), 'the difference does not fit')
    refused('authenticated bind', row, spoiled('r-bind', content(AUTHENTICATED, 3, lambda v: v | 1 << 62)), 'a pointer of this form')
    refused('unsigned as authenticated', row, spoiled('r-plain', content(AUTHENTICATED, 3, lambda v: v & (1 << 63) - 1)), 'a pointer of this form')
    refused('chained as authenticated', row, spoiled('r-next', content(AUTHENTICATED, 3, lambda v: v | 1 << 51)), 'a pointer of this form')
    refused('instruction', row, spoiled('r-instruction', content(PAGEOFF, 2, lambda v: v | 1 << 10)), 'cannot reach')

    def overlap(o):   # two that are both well-formed, four bytes apart
        current, stop = ([r for r in o.records() if r[9] == AUTHENTICATED and o.symbols[r[5]][0] == name and r[1] == '__data'][0] for name in ('_say', '_stop'))
        o.rewrite(stop, at=current[4] - 4)
        struct.pack_into('<3I', o.raw, current[3] - 4, 0, 0x8000e4fe, 0x8000e4fe)
    refused('overlapping pointers', row, spoiled('r-overlap', overlap, 'sample'), 'two relocations overlap')

    def twice_here(o):   # two pointers in one place
        current, stop = ([r for r in o.records() if r[9] == AUTHENTICATED and o.symbols[r[5]][0] == name and r[1] == '__data'][0] for name in ('_say', '_stop'))
        o.rewrite(stop, at=current[4])
    refused('two pointers in one place', row, spoiled('r-twice', twice_here, 'sample'), 'two relocations overlap')

    def inside(o):   # a difference of 4 bytes in the second half of a pointer
        both = [r for r in o.records() if r[1] == '__data']
        n = next(i for i, r in enumerate(both) if r[9] == SUBTRACTOR and r[7] == 2)
        pointer = next(r for r in both if r[9] == UNSIGNED and r[7] == 3 and both[both.index(r) - 1][9] != SUBTRACTOR)
        for r in both[n:n + 2]:
            o.rewrite(r, at=pointer[4] + 4)
    refused('difference inside a pointer', row, spoiled('r-inside', inside), 'two relocations overlap')

    row = '不是 arm64e .o'
    refused('arm64 object', row, compiled('arm64', SAMPLE, [("'arm64e-apple-ios'", "'arm64-apple-ios'"), ("'-fptrauth-calls', '-fptrauth-intrinsics', "
            "'-fptrauth-function-pointer-type-discrimination',\n", "\n")]), 'is not an arm64e object')
    (WORK / 'text.o').write_text('not an object\n' * 9)
    (WORK / 'empty.o').write_bytes(b'')
    refused('text', row, WORK / 'text.o', 'is not an arm64e object')
    refused('empty', row, WORK / 'empty.o', 'is not an arm64e object')

    def other_cpu(o):
        o.raw[4:8] = struct.pack('<I', 0x01000007)
    refused('other CPU', row, spoiled('cpu', other_cpu, 'sample'), 'is not an arm64e object')

    def linked(o):
        o.raw[12] = 11
    refused('kext bundle', row, spoiled('linked', linked), 'is not an arm64e object')

    def odd_type(o):
        o.raw[13] = 1
    refused('file type 0x101', row, spoiled('oddtype', odd_type), 'is not an arm64e object')

    row = 'kmod_info 不对'
    last_line = 'kmod_info_t kmod_info = {'
    refused('no kmod_info', row, compiled('nokmod', SAMPLE.replace(last_line, 'kmod_info_t info = {')), 'has no kmod_info')
    refused('read-only kmod_info', row, compiled('constkmod', SAMPLE.replace(last_line, 'const ' + last_line)), 'has no kmod_info in __DATA')
    refused('static kmod_info', row, compiled('statickmod', SAMPLE.replace(last_line, '__attribute__((used)) static ' + last_line)), 'has no kmod_info')
    def debug_kmod(o):
        o.raw[o.symbols[o.number('_kmod_info')][4] + 4] |= 0x20
    refused('kmod_info for debuggers', row, spoiled('stabkmod', debug_kmod, 'sample'), 'has no kmod_info')
    refused('short kmod_info', row, compiled('shortkmod', 'int kmod_info = 1;'), 'has no kmod_info in __DATA')
    for name, old, new, pattern in (
            ('info_version', '{0, 1, -1U', '{0, 2, -1U', 'kmod_info is'), ('id', '{0, 1, -1U', '{0, 1, 0', 'kmod_info is'),
            ('reference count', '"1.0", -1', '"1.0", 0', 'kmod_info is'), ('name of Apple', 'wuji.component', 'com.apple', 'is not a name and version'),
            ('no name', '"wuji.component.sample"', '""', 'is not a name and version'),
            ('version', '"1.0"', '"1.x"', 'is not a name and version'), ('no version', '"1.0"', '""', 'is not a name and version'),
            ('name without an end', '"wuji.component.sample"', '"' + 'w' * 64 + '"', 'is not a name and version')):
        refused(f'kmod_info: {name}', row, compiled('k-' + name.replace(' ', '-'), SAMPLE.replace(old, new)), pattern)
    refused('start without a type', row, compiled('nodiscrimination', SAMPLE, [("'-fptrauth-function-pointer-type-discrimination',", '')]), 'start is')
    refused('start not signed', row, compiled('nocalls', SAMPLE, [("'-fptrauth-calls', '-fptrauth-intrinsics', "
            "'-fptrauth-function-pointer-type-discrimination',", '')]), 'start is')
    refused('stop without a landing', row, compiled('nobti', SAMPLE, [("'-mbranch-protection=bti', ", '')]), 'stop is')

    def data_target(o):
        r = next(r for r in o.records() if r[9] == AUTHENTICATED and o.symbols[r[5]][0] == '_stop')
        o.rewrite(r, symbol=o.number('_starts'))
    refused('stop outside the code', row, spoiled('stopdata', data_target, 'sample'), 'stop is')

    row = '段、清单、根头放不下'
    refused('too much data', row, compiled('huge', SAMPLE.replace('static int starts;', 'static int starts; __attribute__((used)) static char fill[1 << 28];')), 'No room for')

    def full(root, room):
        def shrink(emit):
            emit.layout.roots[root]['filesize'] = room(emit)
        return shrink
    refused('full property list', row, WORK / 'sample.o', 'the property list has no room',
            before=full('__PRELINK_INFO', lambda e: S.data.index(b'\0', e.layout.roots['__PRELINK_INFO']['fileoff']) + 9 - e.layout.roots['__PRELINK_INFO']['fileoff']))
    refused('full root header', row, WORK / 'sample.o', 'the root header has no room',
            before=full('__TEXT', lambda e: 32 + struct.unpack_from('<I', S.data, 20)[0] + 16))


def archived(name, *paths, kind='darwin'):
    if (WORK / f'{name}.a').exists():   # ar would keep its members
        (WORK / f'{name}.a').replace(WORK / f'trash/{name}.a')
    subprocess.run(['llvm-ar', f'--format={kind}', 'rcs', str(WORK / f'{name}.a'), *map(str, paths)], check=True)
    return WORK / f'{name}.a'


SEVERAL = '一个组件多个 .o'


@case('several objects', (SEVERAL, ONE))
def _(s):
    image = assemble(s.prelink, [S.several])
    return '\n'.join(verify(image, [S.several])) or None


@case('several objects in another order', (SEVERAL, ONE))
def _(s):
    objects = S.several[::-1]
    return '\n'.join(verify(assemble(s.prelink, [objects]), [objects])) or None


@case('archive', (SEVERAL, ONE))
def _(s):
    return '\n'.join(verify(assemble(s.prelink, [S.archive]), [S.several])) or None


@case('UUID of all objects', (SEVERAL, ONE))
def _(s):
    uuids = []
    for objects in (S.several, [*S.several[:2], WORK / 'last2.o']):
        data = assemble(s.prelink, [objects])
        kext = Image(data, next(v for k, v in Image(data).entries.items() if k.startswith('wuji.'))[1])
        uuids.append(data[kext.command(0x1b)[0] + 8:][:16])
    if uuids[0] == uuids[1]:
        return 'another last object, the same UUID'


@case('archive and object', (SEVERAL, TWO))
def _(s):
    """One component from an archive and a file, behind another; the archive has members with short names and of odd lengths."""
    bodies = [p.read_bytes() + b'!' * (1 - p.stat().st_size % 2) for p in S.several[1:]]   # llvm-ar would fill them up to eight bytes
    (WORK / 'pair.a').write_bytes(b'!<arch>\n' + b''.join(f'{n:<16}{0:<12}{0:<6}{0:<6}{100644:<8}{len(b):<10}`\n'.encode() + b + b'\n' for n, b in zip(('middle.o', 'last.o'), bodies)))
    return '\n'.join(verify(assemble(s.prelink, [WORK / 'second.o', [WORK / 'pair.a', S.several[0]]]), [WORK / 'second.o', [S.several[1], S.several[2], S.several[0]]])) or None


@case('several through the command', (SEVERAL, ONE), (SEVERAL, TWO))
def _(s):
    if command(s.prelink.main, S.several, WORK / 'second.o') != assemble(s.prelink, [S.several, WORK / 'second.o']):
        return 'the command and the shortcut disagree'


def several():
    first, middle, last = S.several = [compiled(n, t) for n, t in (('first', FIRST), ('middle', MIDDLE), ('last', LAST))]
    S.archive = archived('several', *S.several)

    def kinds(o):
        o.raw[next(x[8] for x in o.sections if x[:2] == ('__DATA', '__const')) + 67] |= 0x10
    refused('sections of two kinds', '段、重定位、r_extern 不支持', [first, middle, spoiled('kinds', kinds, 'last')], r'kinds\.o: section __DATA,__const has flags 0x10000000, unlike')
    compiled('last2', LAST + 'int more(void) {return 5;}')
    aligned = {o.sections[[x[1] for x in o.sections].index('__data')][5] for o in map(Object, S.several[:2])}
    if len(aligned) != 2:
        raise SystemExit('the objects have the same alignment')
    row = '多个 .o：重名'
    both = lambda a, b, name: rf'{name} is in \S*{a}\.o\)? and in \S*{b}\.o'
    unclear = lambda a, name='_third': rf'{a}\.o: {name} is a weak or common symbol'
    twice = compiled('twice', 'int third(int x) {return x;}')
    weak = compiled('weak', '__attribute__((weak)) int third(int x) {return x + 1;}')
    weak2 = compiled('weak2', '__attribute__((weak)) int third(int x) {return x + 2;}')
    common = compiled('common1', 'int third[4];', [("'-fno-common'", "'-fcommon'")])
    common2 = compiled('common2', 'int third[8];', [("'-fno-common'", "'-fcommon'")])
    refused('two definitions', row, [first, middle, last, twice], both('last', 'twice', '_third'))
    refused('two definitions in an archive', row, [archived('twice', first, middle, last, twice)], both('last', 'twice', '_third'))
    refused('strong and weak', row, [first, middle, last, weak], unclear('weak'))
    refused('weak and strong', row, [weak, first, middle, last], unclear('weak'))
    refused('weak and weak', row, [first, middle, weak, weak2], unclear('weak'))
    refused('strong and common', row, [first, middle, last, common], unclear('common1'))
    refused('common and common', row, [first, middle, common, common2], unclear('common1'))
    refused('two kmod_info', row, [first, middle, last, WORK / 'sample.o'], both('first', 'sample', '_kmod_info'))
    refused('one common', row, [first, middle, common], unclear('common1'))
    row = '弱符号、公共符号'
    refused('one weak', row, [first, middle, weak], unclear('weak'))
    refused('weak in an archive', row, [archived('withweak', first, middle, weak)], r'withweak\.a\(weak\.o\): _third is a weak or common symbol')
    refused('weak, the name of a kernel function', row, [WORK / 'sample.o', compiled('weakprintf', '__attribute__((weak)) int printf(const char *f, ...) {return !f;}')],
            unclear('weakprintf', '_printf'))
    refused('weak data', row, [first, middle, last, compiled('weakdata', '__attribute__((weak)) int more[2] = {1, 2};')], unclear('weakdata', '_more'))
    refused('weak and hidden', row, [first, middle, last, compiled('weakhidden', '__attribute__((weak, visibility("hidden"))) int more(void) {return 1;}')], unclear('weakhidden', '_more'))
    refused('common that nothing uses', row, [first, middle, last, compiled('unused', 'int more;', [("'-fno-common'", "'-fcommon'")])], unclear('unused', '_more'))
    refused('weak reference', row, compiled('weakref', SAMPLE.replace('extern int printf(', 'extern __attribute__((weak_import)) int printf(')), unclear('weakref', '_printf'))
    refused('weak reference to another object', row, [compiled('weakref2', FIRST.replace('extern int third(int);', 'extern __attribute__((weak_import)) int third(int);')), middle, last],
            unclear('weakref2', '_third'))
    row = '多个 .o：重名'
    absolute = compiled('absolute', '__asm__(".globl _third\\n.set _third, 0x1000");')
    refused('absolute symbol', row, [first, middle, absolute], r'first\.o: \S* refers to _third, an absolute')

    row = '多个 .o：名字找不到'
    refused('one object missing', row, [first, middle], '_third does not exist')
    hidden = compiled('hidden', LAST.replace('__attribute__((visibility("hidden"))) int third', '__attribute__((used)) static int third'))
    refused('static in another object', row, [first, middle, hidden], '_third does not exist')

    row = '名字不在公开清单'
    public = native_name(lambda t, h: '_delay' if len(t['_delay']) == 1 else None)
    refused('not in exports.txt', row, compiled('private', SAMPLE.replace('extern int printf', 'extern void delay(int); extern int printf').replace('current(++starts);', 'delay(1); current(++starts);')),
            f'{public} is not in exports.txt')
    refused('commented out in exports.txt', row, compiled('comment', SAMPLE.replace('extern int printf', 'extern void IOPause(unsigned); extern int printf').replace('current(++starts);', 'IOPause(1); current(++starts);')),
            '_IOPause is not in exports.txt')

    row = '归档坏了'
    whole = S.archive.read_bytes()

    def broken(name, data, pattern):
        (WORK / f'{name}.a').write_bytes(data)
        refused(name.replace('-', ' '), row, WORK / f'{name}.a', pattern)
    broken('archive-cut-in-a-header', whole[:8 + 30], 'cannot read the archive at 0x8')
    broken('archive-cut-in-a-member', whole[:-40], 'cannot read the archive at')
    broken('archive-size', whole[:56] + b'12x       ' + whole[66:], 'cannot read the archive at 0x8')
    broken('archive-mark', whole[:66] + b'``' + whole[68:], 'cannot read the archive at 0x8')
    broken('archive-empty', whole[:8], 'has no kmod_info')
    broken('archive-thin', b'!<thin>\n' + whole[8:], 'is not an arm64e object')
    refused('archive of GNU', row, archived('gnu', *S.several, kind='gnu'), 'cannot read the archive at')
    (WORK / 'note.txt').write_text('no object\n' * 9)
    refused('archive with a text', row, archived('note', first, WORK / 'note.txt'), r'note\.a\(note\.txt\) is not an arm64e object')


# ---- real drivers

def real(name, paths):
    """The objects as they are and as one archive, linked against this kernel: every relocation is decoded again."""
    paths, kept = [Path(p).resolve() for p in paths], [Path(p) for p in paths]
    members = [Object(p) for p in paths]
    if not any(s[0] == '_kmod_info' for o in members for s in o.symbols):
        paths = [compiled(f'kext-{name}', KEXT + f'WUJI_KEXT("wuji.real.{name}", "1.0", 0);'), *paths]
    have = {s[0] for p in paths for s in Object(p).symbols if s[1] & 0xef == 0x0f}
    wanted = {s[0] for p in paths for s in Object(p).symbols if s[1] & 0xef == 1 and not s[3]} - have

    def run(s):
        s.prelink.EXPORTS = WORK / f'exports-{name}.txt'
        s.prelink.EXPORTS.write_text(' '.join(wanted))
        for component in (paths, [archived(f'real-{name}', *paths)]):
            S.checked = 0
            wrong = verify(assemble(s.prelink, [component], before=stand_in), [paths])
            if wrong:
                return '\n'.join(wrong[:20])
        print(f'  real {name}: {len(paths)} objects, {S.checked} relocations, {len(wanted)} names of the kernel')
    CASES[f'real {name}'] = (('真实驱动的目标文件', ONE),), run


def stand_in(emit):
    """Names of this branch that the kernel at hand does not have yet: another function of it answers to them."""
    emit.native = copy.copy(emit.native)
    for new, old in S.alias.items():
        if emit.native.data.count(b'\0' + old.encode() + b'\0') != 1:
            raise RuntimeError(f'{old} cannot stand in')
        emit.native.data = emit.native.data.replace(b'\0' + old.encode() + b'\0', b'\0' + new.encode().ljust(len(old), b'\0') + b'\0')


@case('the same name twice/带两个', ('标识重复', TWO))
def _(s):
    try:
        assemble(s.prelink, [WORK / 'sample.o', WORK / 'sample.o'])
    except SystemExit as error:
        return None if 'already has a wuji.component.sample' in str(error) else str(error)
    return 'accepted'


@case('the name of a kext that is there/带一个', ('标识重复', ONE))
def _(s):
    def taken(emit):
        info = emit.layout.roots['__PRELINK_INFO']
        plist = plistlib.loads(bytes(emit.data[info['fileoff']:info['fileoff'] + info['filesize']]).split(b'\0')[0])
        plist['_PrelinkInfoDictionary'][-1]['CFBundleIdentifier'] = 'wuji.component.sample'
        blob = plistlib.dumps(plist, sort_keys=False) + b'\0'
        emit.data[info['fileoff']:info['fileoff'] + len(blob)] = blob
    try:
        assemble(s.prelink, [WORK / 'sample.o'], before=taken)
    except SystemExit as error:
        return None if 'already has a wuji.component.sample' in str(error) else str(error)
    return 'accepted'


def chained(site):
    def add(emit):
        component = emit.components[-1]
        member, = component.members
        data = next(s for s in member.sections if s['name'] == '__data')
        kmod = next(v for n, k, x, v in member.symbols if n == '_kmod_info') - data['address']
        emit.native_pointers[data['va'] + kmod + site] = (component.va['__TEXT'], 0, None, None, None)
    return add


# ---- the finished image, damaged

def locate(image):
    final = Image(image)
    header = final.entries['wuji.component.sample'][1]
    kext = Image(image, header)
    info = fileset_emit.prelink_info(final)
    entry = next(i for i in info[1]['_PrelinkInfoDictionary'] if i['CFBundleIdentifier'] == 'wuji.component.sample')
    root = next(at for kind, at, length in final.commands if kind == 0x80000035 and b'wuji.component.sample\0' in image[at:at + length])
    kernel = {s['name']: s for s in Image(image, final.entries['com.apple.kernel'][1]).segments}
    return types.SimpleNamespace(final=final, base=final.base, header=header, segments={s['name']: s for s in kext.segments}, kernel=kernel, root=root,
                                 uuid=kext.command(0x1b)[0], kmod=(entry['_PrelinkKmodInfo'] & (1 << 64) - 1) - final.base, info=info[0])


def damages():
    def put(form, where, *values):
        return lambda d, at: struct.pack_into(form, d, where(at), *values)

    def add(form, where, delta):
        return lambda d, at: struct.pack_into(form, d, where(at), struct.unpack_from(form, d, where(at))[0] + delta & (1 << 8 * struct.calcsize(form)) - 1)

    def segment(name, field):
        return lambda at: at.segments[name]['command_offset'] + field

    def plist(change):
        def apply(d, at):
            start, room = at.info['fileoff'], at.info['filesize']
            value = plistlib.loads(bytes(d[start:start + room]).split(b'\0')[0])
            entry = next(i for i in value['_PrelinkInfoDictionary'] if i['CFBundleIdentifier'] == 'wuji.component.sample')
            change(entry, value['_PrelinkInfoDictionary'], at)
            d[start:start + room] = (plistlib.dumps(value, sort_keys=False) + b'\0').ljust(room, b'\0')
        return apply

    def key(name, value):
        return plist(lambda e, _, at: e.update({name: value(e, at) if callable(value) else value}))

    def without(name):
        return plist(lambda e, _, at: e.pop(name))

    # Mach-O header
    damaged('header: subtype', 'header is', put('<I', lambda at: at.header + 8, 0x80000002))
    damaged('header: file type', 'header is', put('<I', lambda at: at.header + 12, 2))
    damaged('header: no MH_DYLIB_IN_CACHE', 'header is', put('<I', lambda at: at.header + 24, 0x85))
    damaged('header: flags', 'header is', put('<I', lambda at: at.header + 24, 0x80000001))
    damaged('header: reserved', 'header is', put('<I', lambda at: at.header + 28, 1))
    damaged('header: magic', 'cannot be read', put('<I', lambda at: at.header, 0xfeedface))
    damaged('UUID: zero', 'UUID is', put('<2Q', lambda at: at.uuid + 8, 0, 0))
    damaged('UUID: none', 'UUID is', put('<I', lambda at: at.uuid, 0x1a))

    def swap(d, at):
        a, b = at.segments['__DATA']['command_offset'], at.segments['__DATA_CONST']['command_offset']
        end = at.uuid
        d[a:end] = d[b:end] + d[a:b]
    damaged('segments: order', 'first segments is', swap)
    damaged('segments: one missing', 'cannot be read|first segments', put('16s', segment('__DATA', 8), b'__DATB'))
    damaged('segments: a name Apple does not use', '__ODD segment is', put('16s', segment('__DATA_CONST', 8), b'__ODD'))
    for name in ('__TEXT', '__TEXT_EXEC', '__DATA', '__DATA_CONST'):
        damaged(f'segments: protection of {name}', f'{name} segment is', put('<2I', segment(name, 56), 7, 7))
        damaged(f'segments: file offset of {name}', f'{name} segment is', add('<Q', segment(name, 40), 0x4000))
        damaged(f'segments: file size of {name}', f'{name} segment is', add('<Q', segment(name, 48), 8))
        damaged(f'segments: section outside {name}', f'{name} segment is', add('<Q', segment(name, 72 + 40), 0x100000))
    damaged('segments: section before its segment', '__DATA segment is', lambda d, at: (add('<Q', segment('__DATA', 72 + 32), -8)(d, at), add('<I', segment('__DATA', 72 + 48), -8)(d, at)))
    damaged('segments: section offset', '__TEXT_EXEC segment is', add('<I', segment('__TEXT_EXEC', 72 + 48), 4))
    damaged('segments: zero-fill offset', '__DATA segment is', put('<I', segment('__DATA', 72 + 80 + 48), 4))
    damaged('segments: relocations left', '__TEXT_EXEC segment is', put('<I', segment('__TEXT_EXEC', 72 + 60), 1))
    damaged('segments: wrong root', '__DATA_CONST segment is', lambda d, at: move(d, at, '__DATA_CONST', at.segments['__TEXT']['va'] + 0x2000))

    # Where they lie
    def move(d, at, name, va):
        s = at.segments[name]
        struct.pack_into('<Q', d, s['command_offset'] + 24, va)
        struct.pack_into('<Q', d, s['command_offset'] + 40, va - at.base)
        for n in range(struct.unpack_from('<I', d, s['command_offset'] + 64)[0]):
            section = s['command_offset'] + 72 + 80 * n
            add('<Q', lambda at: section + 32, va - s['va'])(d, at)
            if d[section + 64] & 0xff != 1:
                add('<I', lambda at: section + 48, va - s['va'])(d, at)
    damaged('place: code behind the kernel', 'code before the kernel is',
            lambda d, at: move(d, at, '__TEXT_EXEC', at.kernel['__TEXT_EXEC']['va'] + at.kernel['__TEXT_EXEC']['size']))
    damaged('place: constants before the kernel ends', 'constants behind the kernel is', lambda d, at: move(d, at, '__DATA_CONST', at.kernel['__LASTDATA_CONST']['va']))
    damaged('place: data before the kernel ends', 'data behind the kernel is', lambda d, at: move(d, at, '__DATA', at.kernel['__DATA']['va'] + 0x4000))
    damaged('place: over the kernel', 'com.apple.kernel overlaps|overlaps com.apple.kernel', lambda d, at: move(d, at, '__DATA', at.kernel['__DATA']['va'] + 0x4000))
    damaged('place: over another kext', r'overlaps', add('<Q', segment('__DATA', 32), 0x100000))

    # Root entry
    damaged('root entry: address', 'root entry is', add('<Q', lambda at: at.root + 8, 0x4000))
    damaged('root entry: offset without a header', 'cannot be read', add('<Q', lambda at: at.root + 16, 0x100))

    def elsewhere(address):   # the same header at another offset, so that nothing else is wrong
        def apply(d, at):
            free = S.emit.layout.table_end - 0x4000
            d[free:free + 0x400] = d[at.header:at.header + 0x400]
            struct.pack_into('<2Q', d, at.root + 8, at.base + (free if address else at.header), free)
        return apply
    damaged('root entry: offset', 'root entry is', elsewhere(False))
    damaged('root entry: address of a copy', 'root entry is', elsewhere(True))
    damaged('root entry: reserved', 'root entry is', put('<I', lambda at: at.root + 28, 1))

    def longer(by, name_at=32):   # ours is the last command
        def apply(d, at):
            size, = struct.unpack_from('<I', d, at.root + 4)
            name = bytes(d[at.root + 32:at.root + size])
            d[at.root + name_at:at.root + name_at + len(name)] = name
            struct.pack_into('<I', d, at.root + 4, size + by)
            struct.pack_into('<I', d, at.root + 24, name_at)
            struct.pack_into('<I', d, 20, struct.unpack_from('<I', d, 20)[0] + by)
        return apply
    damaged('root entry: size', 'root entry is', longer(4))
    damaged('root entry: name', 'root entry is', longer(8, 40))
    damaged('root entry: none', 'cannot be read', put('4s', lambda at: at.root + 32, b'wujj'))

    # Property list
    for name in ('CFBundleExecutable', '_PrelinkExecutableSize', '_PrelinkExecutableLoadAddr', '_PrelinkExecutableSourceAddr', '_PrelinkKmodInfo',
                 '_PrelinkExecutableRelativePath', 'OSBundleLibraries', 'CFBundleVersion', 'CFBundleName', 'CFBundlePackageType', '_PrelinkBundlePath',
                 'CFBundleInfoDictionaryVersion'):
        damaged(f'list: no {name}', f'cannot be read: KeyError\\(.{name}|key {name} is None', without(name))
    damaged('list: another executable', 'executable is', key('CFBundleExecutable', 'other'))
    damaged('list: empty executable', 'executable is', plist(lambda e, _, at: e.update(CFBundleExecutable='', _PrelinkExecutableRelativePath='')))
    damaged('list: source address', 'load address is', key('_PrelinkExecutableSourceAddr', lambda e, at: e['_PrelinkExecutableSourceAddr'] + 0x4000))
    damaged('list: both addresses', 'load address is', plist(lambda e, _, at: e.update(
        {k: e[k] + 0x4000 for k in ('_PrelinkExecutableSourceAddr', '_PrelinkExecutableLoadAddr')})))
    damaged('list: address without a sign', 'load address is', plist(lambda e, _, at: e.update(
        {k: e[k] + (1 << 64) for k in ('_PrelinkExecutableSourceAddr', '_PrelinkExecutableLoadAddr')})))
    damaged('list: size', 'executable size is', key('_PrelinkExecutableSize', lambda e, at: at.segments['__TEXT']['size']))
    damaged('list: library too new', 'libraries is', key('OSBundleLibraries', {'com.apple.kpi.libkern': '99.0'}))
    damaged('list: library too old', 'libraries is', key('OSBundleLibraries', {'com.apple.kpi.libkern': '7.9.9'}))
    damaged('list: library unknown', 'libraries is', key('OSBundleLibraries', {'com.apple.kpi.libkerm': '20.0'}))
    damaged('list: library empty', 'libraries is', key('OSBundleLibraries', {}))
    damaged('list: type', 'key CFBundleName is', key('CFBundleName', 1))
    damaged('list: no entry', 'no entry', plist(lambda e, everything, at: everything.remove(e)))

    # kmod_info
    for name, form, where, value in (('next', '<Q', 0, 8), ('info_version', '<i', 8, 2), ('id', '<I', 12, 0), ('reference count', '<i', 144, 0),
                                     ('reference list', '<Q', 148, 8), ('address zero', '<Q', 156, 0), ('hdr_size', '<Q', 172, 0x4000)):
        damaged(f'kmod_info: {name}', 'kmod_info is', put(form, lambda at, where=where: at.kmod + where, value))
    damaged('kmod_info: size of everything', 'kmod_info is', lambda d, at: struct.pack_into('<Q', d, at.kmod + 164, sum(s['size'] for s in at.segments.values())))
    damaged('kmod_info: name without an end', 'kmod_info names is', put('64s', lambda at: at.kmod + 16, b'w' * 64))
    damaged('kmod_info: version without an end', 'kmod_info names is', put('64s', lambda at: at.kmod + 80, b'1' * 64))
    damaged('kmod_info: in constants', 'kmod_info in is', key('_PrelinkKmodInfo', lambda e, at: signed(at.segments['__DATA_CONST']['va'], 64)))
    for name, where in (('start', 180), ('stop', 188)):
        for what, bits in (('key', 1 << 49), ('diversity', 1 << 32), ('address diversity', 1 << 48), ('not signed', 1 << 63)):
            damaged(f'{name}: {what}', f'{name} is', lambda d, at, where=where, bits=bits: struct.pack_into(
                '<Q', d, at.kmod + where, struct.unpack_from('<Q', d, at.kmod + where)[0] ^ bits))
        damaged(f'{name}: outside the code', f'{name} is', lambda d, at, where=where: struct.pack_into(
            '<Q', d, at.kmod + where, struct.unpack_from('<Q', d, at.kmod + where)[0] & ~0x3fffffff | at.header))

        def land(d, at, where=where):
            struct.pack_into('<I', d, struct.unpack_from('<Q', d, at.kmod + where)[0] & 0x3fffffff, 0xd503201f)
        damaged(f'{name}: no landing', f'{name} is', land)

        def between(d, at, where=where):   # a landing instruction where none can be: two bytes on
            old, = struct.unpack_from('<Q', d, at.kmod + where)
            struct.pack_into('<Q', d, at.kmod + where, old + 2)
            struct.pack_into('<I', d, (old & 0x3fffffff) + 2, 0xd503245f)
        damaged(f'{name}: between two instructions', f'{name} is', between)

        def cut(d, at, where=where):   # the last instruction, and the segment ends inside it
            code = at.segments['__TEXT_EXEC']
            end = code['va'] + code['size'] - at.base
            struct.pack_into('<Q', d, at.kmod + where, struct.unpack_from('<Q', d, at.kmod + where)[0] & ~0x3fffffff | end - 4)
            struct.pack_into('<I', d, end - 4, 0xd503245f)
            struct.pack_into('<Q', d, code['command_offset'] + 32, code['size'] - 2)
        damaged(f'{name}: half outside the code', f'{name} is', cut)


@case('坏/kmod_info: address in the chain', ('自检抓到改坏的成品', ONE))
def _(s):
    for site in (156, 164, 172, 0, 148):
        try:
            assemble(s.prelink, [WORK / 'sample.o'], between=chained(site))
        except SystemExit as error:
            if 'kmod_info chained is' not in str(error):
                return str(error)
        else:
            return f'+{site} accepted'


@case('坏/pointer outside the data', ('自检抓到改坏的成品', ONE))
def _(s):
    for name, at in (('__TEXT', lambda c, size: c.header_size + 7 & ~7), ('__TEXT', lambda c, size: size - 8 & ~7), ('__TEXT_EXEC', lambda c, size: 4), ('__TEXT_EXEC', lambda c, size: size - 8 & ~7)):
        def add(emit):
            component = emit.components[-1]
            emit.native_pointers[component.va[name] + at(component, component.sizes[name])] = (component.va['__DATA'], 0, None, None, None)
        try:
            assemble(s.prelink, [WORK / 'sample.o'], between=add)
        except SystemExit as error:
            if f'a pointer in {name}\n' not in f'{error}\n'.replace(';', '\n'):
                return str(error)
        else:
            return f'{name}: accepted'


def tight():
    """The sample, with zero-fill data that takes the rest of a hole whose end is not on a page."""
    layout, component = S.emit.layout, scripts().prelink.Component([WORK / 'sample.o'])
    root = layout.roots['__DATA']
    taken = sorted(o for o in layout.occupied + [(layout.placements['__DATA'], layout.end('__DATA'))] if root['va'] <= o[0] < root['va'] + root['size'])
    fits = copy.copy(layout)
    fits.occupied = layout.occupied + [(layout.placements['__DATA'], layout.end('__DATA'))]
    for (_, begin), (end, _) in zip(taken, taken[1:]):
        begin = begin + 0x3fff & ~0x3fff
        if end % 0x4000 and end - begin > 0x100 and fits.hole('__DATA', end - begin) == begin:
            break
    else:
        raise SystemExit('no hole ends inside a page')
    size = end - begin - component.sizes['__DATA']
    for _ in range(4):
        path = compiled('tight', SAMPLE.replace('static int starts;', f'static int starts; __attribute__((used)) static char fill[{size}];'))
        over = scripts().prelink.Component([path]).sizes['__DATA'] - (end - begin)
        if not over:
            return
        size -= over
    raise SystemExit('cannot fill the hole')


def prepare():
    WORK.mkdir(parents=True, exist_ok=True)
    (WORK / 'bin').mkdir(exist_ok=True)
    (WORK / 'trash').mkdir(exist_ok=True)
    (WORK / 'bin/gio').write_text(f'#!/bin/sh\n[ "$1" = trash ] && exec mv -f -- "$2" "{WORK}/trash/"\n')   # a trash of our own
    (WORK / 'bin/gio').chmod(0o755)
    os.environ['PATH'] = f"{WORK / 'bin'}:{os.environ['PATH']}"
    S.files = {n: (REPO / n).read_text() for n in ('board.toml', 'package/LegacyDisplayProbe.cpp', 'package/WujiNoCorecrypto.c', 'scripts/build-wuji-c.py')}
    snapshot()
    native = Image(NATIVE.read_bytes())
    at = native.command(0x1b)[0] + 8
    S.known = KNOWN.get(str(uuid.UUID(bytes=native.data[at:at + 16])))
    if not S.known:
        print('  this kernel is not one that ran on the tablet: "none" compares with emit_prelink.py only')
    (WORK / 'MacOSX.sdk').mkdir(exist_ok=True)
    (WORK / 'MacOSX.sdk/SDKSettings.json').write_text('{"CanonicalName": "macosx27.0", "Version": "27.0", "MaximumDeploymentTarget": "27.0.99"}')
    (WORK / 'exports.txt').write_text((REPO / 'components/exports.txt').read_text() + '_version  # _IOPause\n')
    compiled('sample', SAMPLE)
    compiled('second', SECOND)
    spoiled('second', negative)
    compiled('gap', SAMPLE + '__attribute__((used, aligned(256))) static char far[256];')   # so .bss does not begin where .data ends
    tight()
    S.one = assemble(scripts().prelink, [WORK / 'sample.o'])
    S.at = locate(S.one)
    refusals()
    several()
    damages()
    for name, *paths in OPTIONS.real:
        real(name, paths)


def run(task):
    name, changes = task
    files, S.files = S.files, dict(S.files)
    try:
        for path, old, new in changes:
            if path in S.files:
                if old not in S.files[path]:
                    raise SystemExit(f'{path} has no: {old}')
                S.files[path] = S.files[path].replace(old, new)
        return name, CASES[name][1](scripts([c for c in changes if c[0] not in S.files]))
    except (Exception, SystemExit) as error:
        return name, f'{type(error).__name__}: {str(error)[:900]}' + ('' if changes or isinstance(error, SystemExit) else '\n' + traceback.format_exc())
    finally:
        S.files = files


# What the pre-review found (its number first), then what the review of the first version found (8), then every other condition of the scripts: file, text, broken text, the case that must fail.
MUTATIONS = [
    ('1 no CFBundleExecutable', 'prelink', "'CFBundleExecutable': short, ", '', 'one'),
    ('1 library version too new', 'prelink', "'20.0'", "'99.0'", 'one'),
    ('1 library version too old', 'prelink', "'20.0'", "'7.0'", 'one'),
    ('1 self-check: executable', 'check', "info['CFBundleExecutable'] == info['_PrelinkExecutableRelativePath'].rsplit('/', 1)[-1] != ''",
     "'CFBundleExecutable' in info", '坏/list: another executable'),
    ('1 self-check: empty executable', 'check', "[-1] != ''", '[-1]', '坏/list: empty executable'),
    ('1 self-check: library range', 'check', 'number(versions[name][0]) <= number(wanted) <= number(versions[name][1])',
     'number(versions[name][0]) <= number(wanted)', '坏/list: library too new'),
    ('1 self-check: library range below', 'check', 'number(versions[name][0]) <= number(wanted) <= number(versions[name][1])',
     'number(wanted) <= number(versions[name][1])', '坏/list: library too old'),
    ('1 self-check: library there', 'check', 'name in versions and number', 'name not in versions or number', '坏/list: library unknown'),
    ('1 self-check: any library', 'check', "bool(info['OSBundleLibraries']) and ", '', '坏/list: library empty'),
    ('2 flags without MH_DYLIB_IN_CACHE', 'prelink', '0x80000085, 0)', '0x85, 0)', 'one'),
    ('2 file type', 'prelink', '0xc0000002, 11,', '0xc0000002, 2,', 'one'),
    ('2 CPU subtype', 'prelink', '0x100000c, 0xc0000002', '0x100000c, 0x80000002', 'one'),
    ('2 one load command short', 'prelink', '11, len(self.parts) + 1,', '11, len(self.parts),', 'one'),
    ('2 protection', 'prelink', "'__TEXT_EXEC': (5,", "'__TEXT_EXEC': (7,", 'one'),
    ('2 segment order', 'prelink', "'__DATA': (3, '__DATA'), '__DATA_CONST': (3, '__DATA_CONST')",
     "'__DATA_CONST': (3, '__DATA_CONST'), '__DATA': (3, '__DATA')", 'one'),
    ('2 segment file offset', 'prelink', 'name.encode(), va, size, va - base, size,',
     'name.encode(), va, size, va - base + 0x4000, size,', 'one'),
    ('2 no UUID', 'prelink', "hashlib.sha256(b''.join(m.raw for m in self.members)).digest()[:16]", 'bytes(16)', 'one'),
    ('2 random UUID', 'prelink', "hashlib.sha256(b''.join(m.raw for m in self.members)).digest()[:16]", 'os.urandom(16)', 'command'),
    ('2 root entry address', 'prelink', '32 + len(name), va, va - self.cache.base', '32 + len(name), va - self.cache.base, va - self.cache.base', 'one'),
    ('2 root entry offset', 'prelink', '32 + len(name), va, va - self.cache.base', '32 + len(name), va, va - self.cache.base + 0x4000', 'one'),
    ('2 root entry reserved', 'prelink', '32, 0) + name', '32, 1) + name', 'one'),
    ('2 root entry size', 'prelink', "name.ljust(align(len(name), 8), b'\\0')", 'name', 'one'),
    ('2 root entry not counted', 'prelink', 'count, size = count + 1, size + len(entry)', 'size = size + len(entry)', 'one'),
    ('2 self-check: address', 'check', "(va == start['va'], ", '(True, ', '坏/root entry: address of a copy'),
    ('2 self-check: offset', 'check', 'fileoff == va - image.base, name_at', 'True, name_at', '坏/root entry: offset'),
    ('2 self-check: name', 'check', 'name_at, reserved, length % 8)', '32, reserved, length % 8)', '坏/root entry: name'),
    ('2 self-check: reserved', 'check', 'name_at, reserved, length % 8)', 'name_at, 0, length % 8)', '坏/root entry: reserved'),
    ('2 self-check: size', 'check', 'name_at, reserved, length % 8)', 'name_at, reserved, 0)', '坏/root entry: size'),
    ('2 self-check: subtype and type', 'check', "struct.unpack_from('<4I', data, fileoff) + ", '', '坏/header: subtype'),
    ('2 self-check: file type', 'check', "struct.unpack_from('<4I', data, fileoff) + ",
     "struct.unpack_from('<3I', data, fileoff) + ", '坏/header: file type'),
    ('2 self-check: flags', 'check', " + struct.unpack_from('<2I', data, fileoff + 24)", '', '坏/header: no MH_DYLIB_IN_CACHE'),
    ('2 self-check: reserved word', 'check', "struct.unpack_from('<2I', data, fileoff + 24)",
     "struct.unpack_from('<I', data, fileoff + 24)", '坏/header: reserved'),
    ('2 self-check: segment order', 'check', 'tuple(segments)[:3]', '3', '坏/segments: order'),
    ('2 self-check: UUID', 'check', 'any(command == 0x1b and any(data[at + 8:at + 24])', 'any(command == 0x1b', '坏/UUID: zero'),
    ('2 self-check: UUID there', 'check', 'any(command == 0x1b and any(data[at + 8:at + 24]) for command, at, _ in kext.commands)',
     'True', '坏/UUID: none'),
    ('2 self-check: root segment', 'check', "[r['name'] for r in image.segments if r['va'] <= s['va'] and s['va'] + s['size'] <= r['va'] + r['size']]",
     '0', '坏/segments: wrong root'),
    ('2 self-check: protection', 'check', "struct.unpack_from('<2I', data, at + 56)", '0', '坏/segments: protection of __DATA'),
    ('2 self-check: segment file offset', 'check', "s['fileoff'] == s['va'] - image.base", '0', '坏/segments: file offset of __DATA_CONST'),
    ('2 self-check: segment file size', 'check', "s['filesize'] <= s['size']", '0', '坏/segments: file size of __TEXT'),
    ('2 self-check: section inside', 'check', "s['va'] <= a and a + size <= s['va'] + s['size'] and ",
     "s['va'] <= a and ", '坏/segments: section outside __TEXT_EXEC'),
    ('2 self-check: section not before', 'check', "s['va'] <= a and a + size <= s['va'] + s['size'] and ",
     "a + size <= s['va'] + s['size'] and ", '坏/segments: section before its segment'),
    ('2 self-check: section offset', 'check', 'offset in ((0,) if flags & 0xff == 1 else (a - image.base,))', 'True', '坏/segments: section offset'),
    ('2 self-check: zero-fill offset', 'check', '((0,) if flags & 0xff == 1 else (a - image.base,))',
     '((offset,) if flags & 0xff == 1 else (a - image.base,))', '坏/segments: zero-fill offset'),
    ('2 self-check: relocations left', 'check', 'not relocations | count', 'True', '坏/segments: relocations left'),
    ('3 the kernel not occupied', 'prelink', "        layout.occupied += [(layout.placements[s['name']], layout.end(s['name'])) for s in layout.native.segments if s['size']]\n",
     '', 'one'),
    ('3 placed segments not occupied', 'prelink', '            layout.occupied.append((va, va + size))\n', '', 'two'),
    ('3 cleared to the end of the page', 'prelink', 'emit.data[va - layout.cache.base:va - layout.cache.base + size] = bytes(size)',
     'emit.data[va - layout.cache.base:va - layout.cache.base + align(size)] = bytes(align(size))', 'tight'),
    ('3 not cleared', 'prelink', 'emit.data[va - layout.cache.base:va - layout.cache.base + size] = bytes(size)', 'pass', 'old bytes'),
    ('3 another root', 'prelink', "(3, '__DATA_CONST')", "(3, '__DATA')", 'one'),
    ('3 self-check: code', 'check', "segments['__TEXT_EXEC']['va'] + segments['__TEXT_EXEC']['size'] <= kernel['__TEXT_EXEC']['va']",
     'True', '坏/place: code behind the kernel'),
    ('3 self-check: data', 'check', "segments['__DATA']['va'] >= kernel['__DATA']['va'] + kernel['__DATA']['size']",
     'True', '坏/place: data before the kernel ends'),
    ('3 self-check: constants', 'check', "segments['__DATA_CONST']['va'] >= kernel['__LASTDATA_CONST']['va'] + kernel['__LASTDATA_CONST']['size']",
     'True', '坏/place: constants before the kernel ends'),
    ('3 self-check: overlap', 'check', 'if b[0] < a[1]', 'if b[0] < a[0]', '坏/place: over another kext'),
    ('3 self-check: overlap with the kernel', 'check', "for s in kernel.values() if s['size']]", 'for s in ()]', '坏/place: over the kernel'),
    ('4 kmod_info.size of everything', 'prelink', "start, self.sizes['__TEXT'], 0)", 'start, sum(self.sizes.values()), 0)', 'one'),
    ('4 _PrelinkExecutableSize of __TEXT', 'prelink', "'_PrelinkExecutableSize': sum(self.sizes.values())",
     "'_PrelinkExecutableSize': self.sizes['__TEXT']", 'one'),
    ('4 address in the chain', 'prelink', "        struct.pack_into('<3Q', emit.data, kmod",
     "        emit.native_pointers[kmod + 156] = start, 0, None, None, None\n        struct.pack_into('<3Q', emit.data, kmod", 'one'),
    ('4 address left out', 'prelink', 'kmod - base + 156, start, self', 'kmod - base + 156, 0, self', 'one'),
    ('4 hdr_size', 'prelink', "start, self.sizes['__TEXT'], 0)", "start, self.sizes['__TEXT'], self.header_size)", 'one'),
    ('4 kmod_info in constants', 'prelink', "if section['segment'] == '__DATA' else -1", "if section['segment'] else -1", 'read-only kmod_info/带一个'),
    ('4 kmod_info cut short', 'prelink', "section['size'] - KMOD_SIZE", "section['size']", 'short kmod_info/带一个'),
    ('4 kmod_info static', 'prelink', 'if kind & 0xe1 == 1 and kind', 'if kind & 0xe0 == 0 and kind', 'static kmod_info/带一个'),
    ('4 kmod_info not there', 'prelink', 'if kind & 0x0e == 0x0e else', 'if True else', 'no kmod_info/带一个'),
    ('4 self-check: next', 'check', '(next_, version, number_,', '(0, version, number_,', '坏/kmod_info: next'),
    ('4 self-check: version', 'check', '(next_, version, number_,', '(next_, 1, number_,', '坏/kmod_info: info_version'),
    ('4 self-check: id', 'check', '(next_, version, number_,', '(next_, version, 0,', '坏/kmod_info: id'),
    ('4 self-check: reference count', 'check', 'number_, references, listed,', 'number_, 0, listed,', '坏/kmod_info: reference count'),
    ('4 self-check: reference list', 'check', 'number_, references, listed,', 'number_, references, 0,', '坏/kmod_info: reference list'),
    ('4 self-check: address', 'check', "listed, address == start['va'],", 'listed, True,', '坏/kmod_info: address zero'),
    ('4 self-check: size', 'check', "size == start['size'], header)", 'True, header)', '坏/kmod_info: size of everything'),
    ('4 self-check: hdr_size', 'check', "size == start['size'], header)", "size == start['size'], 0)", '坏/kmod_info: hdr_size'),
    ('4 self-check: names', 'check', 'for at in (16, 80))', 'for at in (80,))', '坏/kmod_info: name without an end'),
    ('4 self-check: version text', 'check', 'for at in (16, 80))', 'for at in (16,))', '坏/kmod_info: version without an end'),
    ('4 self-check: segment', 'check', "[s['name'] for s in kext.segments if s['va'] <= kmod and kmod + 196 <= s['va'] + s['size']]",
     '0', '坏/kmod_info: in constants'),
    ('4 self-check: chained', 'check', 'any(site in pointers for site in range(kmod - 7, kmod + 180))', 'False', '坏/kmod_info: address in the chain'),
    ('4 self-check: size', 'check', "info['_PrelinkExecutableSize'] == sum(s['size'] for s in segments.values())", 'True', '坏/list: size'),
    ('4 self-check: key', 'check', "(signature, target", "([], target", '坏/start: key'),
    ('4 self-check: diversity', 'check', "(signature, target", "([], target", '坏/start: diversity'),
    ('4 self-check: address diversity', 'check', "(signature, target", "([], target", '坏/start: address diversity'),
    ('4 self-check: not signed', 'check', "(signature, target", "([], target", '坏/start: not signed'),
    ('4 self-check: stop', 'check', "('stop', kmod + 188)", "('stop', kmod + 180)", '坏/stop: diversity'),
    ('4 self-check: target', 'check', "target % 4 == 0 and code['va'] <= target <= code['va'] + code['size'] - 4\n                        and struct.unpack_from('<I', data, target - image.base)[0] in LANDING",
     'True', '坏/start: outside the code'),
    ('4 self-check: landing', 'check', "struct.unpack_from('<I', data, target - image.base)[0] in LANDING", 'True', '坏/stop: no landing'),
    ('5 not translated', 'prelink', 'emit.layout.translate(shared[0])', 'shared[0]', 'one'),
    ('5 GOT load kept', 'prelink', '0x91000000 | word & 0x3ff | (target & 0xfff) << 10', 'word | (target & 0xfff) >> 3 << 10', 'one'),
    ('5 GOT load: any word', 'prelink', 'word & 0xfffffc00 == 0xf9400000', 'word & 0xffc00000 == 0xf9400000', 'instructions'),
    ('5 pointer of 4 bytes chained', 'prelink', 'elif kind == UNSIGNED and length == 3:', 'elif kind == UNSIGNED:', 'lone pointer of 4 bytes/带一个'),
    ('5 difference chained', 'prelink', '                    emit.data[here] = (word &',
     '                    pointers[site] = target, 0, None, None, None\n                    emit.data[here] = (word &', 'two'),
    ('5 difference: no overflow', 'prelink', 'if not -1 << 8 * width - 1 <= word < 1 << 8 * width - 1:', 'if False:', 'difference too large/带一个'),
    ('5 difference: no underflow', 'prelink', 'if not -1 << 8 * width - 1 <= word < 1 << 8 * width - 1:',
     'if not word < 1 << 8 * width - 1:', 'difference too small/带一个'),
    ('5 difference: content', 'prelink', 'target + signed(word, 8 * width) - previous[3]', 'target - previous[3]', 'two'),
    ('5 addend without a sign', 'prelink', 'signed(number, 24) if', 'number if', 'two'),
    ('5 pointer content without a sign', 'prelink', 'target + signed(word, 64), 0,', 'target + word, 0,', 'two'),
    ('5 authenticated content without a sign', 'prelink', 'target + signed(word & 0xffffffff, 32), 1', 'target + (word & 0xffffffff), 1', 'two'),
    ('5 r_extern', 'prelink', 'external != (kind != ADDEND)', 'False', 'section-relative relocation/带一个'),
    ('5 addend not next to its relocation', 'prelink', 'if held and (at != held[1] or ', 'if held and (', 'addend without its other half/带一个'),
    ('5 addend for anything', 'prelink', 'ADDEND: ((BRANCH, 2), (PAGE, 2), (PAGEOFF, 2))',
     'ADDEND: ((BRANCH, 2), (PAGE, 2), (PAGEOFF, 2), (UNSIGNED, 3))', 'addend for a pointer/带一个'),
    ('5 difference of two lengths', 'prelink', 'SUBTRACTOR: ((UNSIGNED, held[2]),)',
     'SUBTRACTOR: ((UNSIGNED, 2), (UNSIGNED, 3))', 'two lengths in a difference/带一个'),
    ('5 half a relocation at the end', 'prelink', '            if held:\n', '            if False:\n', 'difference without its other half/带一个'),
    ('5 addend dropped', 'prelink', 'target + (previous[3] if previous else 0), where', 'target, where', 'two'),
    ('5 pcrel', 'prelink', 'pcrel != SHAPES[kind][0]', 'False', 'absolute branch/带一个'),
    ('5 length', 'prelink', 'length not in SHAPES[kind][1]', 'False', 'long branch/带一个'),
    ('5 behind the section', 'prelink', "not 0 <= at <= s['size'] - width", 'at < 0', 'relocation behind the section/带一个'),
    ('5 before the section', 'prelink', "not 0 <= at <= s['size'] - width", "at > s['size'] - width", 'relocation before the section/带一个'),
    ('5 between two instructions', 'prelink', 'pcrel | (kind in (PAGEOFF, GOT_PAGEOFF)) and at % 4', 'False', 'relocation between two instructions/带一个'),
    ('5 authenticated word', 'prelink', 'word >> 51 == 1 << 12', 'word >> 63', 'authenticated bind/带一个'),
    ('5 authenticated word plain', 'prelink', 'word >> 51 == 1 << 12', 'not word >> 51 & 0xfff', 'unsigned as authenticated/带一个'),
    ('5 overlapping pointers', 'prelink', 'places.append((site, site + width))', 'places.append((site, site + 4))', 'overlapping pointers/带一个'),
    ('5 branch: other word', 'prelink', 'word & 0x7fffffff == 0x14000000', 'word & 0x7c000000 == 0x14000000', 'instructions'),
    ('5 branch: address', 'prelink', 'not target % 4 and -1 << 27', '-1 << 27', 'instructions'),
    ('5 branch: too far', 'prelink', 'target - site < 1 << 27', 'target - site <= 1 << 27', 'instructions'),
    ('5 branch: too far back', 'prelink', '-1 << 27 <= target - site', '-1 << 28 <= target - site', 'instructions'),
    ('5 page: other word', 'prelink', 'word & 0xffffffe0 == 0x90000000', 'word & 0x9f000000 == 0x90000000', 'instructions'),
    ('5 page: too far', 'prelink', 'pages < 1 << 20', 'pages <= 1 << 20', 'instructions'),
    ('5 page: too far back', 'prelink', '-1 << 20 <= pages', '-1 << 21 <= pages', 'instructions'),
    ('5 page: low bits', 'prelink', '(pages & 3) << 29', '0', 'instructions'),
    ('5 offset: old immediate', 'prelink', 'not word & 0x3ffc00 and (load', '(load', 'instructions'),
    ('5 offset: other word', 'prelink', '(load or word & 0xffc00000 == 0x91000000)', '(load or word & 0x1f000000 == 0x11000000)', 'instructions'),
    ('5 offset: alignment', 'prelink', ' and not target % (1 << scale):', ':', 'instructions'),
    ('5 offset: 16-byte loads', 'prelink', '4 if word & 0x04800000 == 0x04800000 else word >> 30', 'word >> 30', 'two'),
    ("5 option '-fptrauth-calls', ", 'scripts/build-wuji-c.py', "'-fptrauth-calls', ", '', 'board and hook'),
    ("5 option '-fptrauth-intrinsics', ", 'scripts/build-wuji-c.py', "'-fptrauth-intrinsics', ", '', 'board and hook'),
    ("5 option '-fptrauth-function-pointer-type-discrimination',", 'scripts/build-wuji-c.py', "'-fptrauth-function-pointer-type-discrimination',",
     '', 'board and hook'),
    ("5 option '-mbranch-protection=bti', ", 'scripts/build-wuji-c.py', "'-mbranch-protection=bti', ", '', 'board and hook'),
    ('6 placeholder not used', 'package/WujiNoCorecrypto.c', 'used, ', '', 'build script'),
    ('6 placeholder too short', 'package/WujiNoCorecrypto.c', '[32]', '[16]', 'build script'),
    ('6 placeholder in another section', 'package/WujiNoCorecrypto.c', '__fips_hmacs', '__fips_hmac', 'build script'),
    ('6 path in the device tree', 'board.toml', 'kits/wuji/WujiNoCorecrypto.c', 'package/WujiNoCorecrypto.c', 'build script'),
    ('6 path with scripts/', 'board.toml', '"build-wuji-c.py kits', '"scripts/build-wuji-c.py kits', 'build script'),
    ('6 one old archive stays', 'board.toml', ' build/corecrypto-2023/libcorecrypto_kernel_noasm.a', '', 'build script'),
    ('6 old files not moved', 'scripts/build-wuji-c.py', 'for old in (output, *replaced):', 'for old in (output,):', 'build script'),
    ('6 source corecrypto still built', 'board.toml', '  "build-wuji-c.py kits', '  "build-corecrypto-14.py",\n  "build-wuji-c.py kits', 'board and hook'),
    ('7 hook without its header', 'package/LegacyDisplayProbe.cpp', '#include <libkern/c++/OSKext.h>\n', '', 'board and hook'),
    ('7 hook in the iPadOS kernel', 'package/LegacyDisplayProbe.cpp', '#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX\n    // Our components', '#if 1\n    // Our components',
     'board and hook'),
    ('7 hook asks for another name', 'package/LegacyDisplayProbe.cpp', '"wuji.component.sample"', '"wuji.component.samples"', 'board and hook'),
    ('8 the macOS SDK is an error', 'scripts/build-wuji-c.py', "'-Wno-incompatible-sysroot'", "'-Wincompatible-sysroot'", 'build script'),
    ('8 alignment', 'prelink', 'if power > 14:', 'if power > 15:', 'alignment/带一个'),
    ('8 one byte of the file type', 'prelink', "('<2IB3xI', self.raw)", "('<2IB3xB', self.raw)", 'file type 0x101/带一个'),
    ('8 debug symbol', 'prelink', 'if kind & 0xee == 0x0e and home', 'if kind & 0x0e == 0x0e and home', 'debug symbol/带一个'),
    ('8 debug symbol without a value', 'prelink', 'return kernel[name] if kind & 0xee == 0', 'return kernel[name] if kind & 0x0e == 0', 'debug symbol without a value/带一个'),
    ('8 debug kmod_info', 'prelink', 'if kind & 0xe1 == 1 and kind', 'if kind & 1 and kind', 'kmod_info for debuggers/带一个'),
    ('8 two relocations in one place', 'prelink', 'if any(b[0] < a[1] for', 'if any(a[0] < b[0] < a[1] for', 'two pointers in one place/带一个'),
    ('8 only pointers may not overlap', 'prelink', '                places.append((site, site + width))\n',
     '                places += [(site, site + width)] * (length == 3)\n', 'difference inside a pointer/带一个'),
    ('8 self-check: whole instructions', 'check', 'target % 4 == 0 and ', '', '坏/start: between two instructions'),
    ('8 self-check: the last instruction', 'check', "<= code['va'] + code['size'] - 4", "< code['va'] + code['size']", '坏/stop: half outside the code'),
    ('0 no such symbol', 'prelink', "' does not exist'", "' is static to one file'", 'no such symbol/带一个'),
    ('0 static', 'prelink', 'bool(kind & 0x11)', 'True', 'static symbol/带一个'),
    ('0 ambiguous', 'prelink', "if len(shared) == 1 and s['va'] <= shared[0]", "if shared and s['va'] <= shared[0]", 'ambiguous symbol/带一个'),
    ('0 boot segment', 'prelink', 'if home and home[0] in SEGMENTS and name', 'if home and name', 'boot symbol/带一个'),
    ('0 common', 'prelink', ' or kind & 0x0f == 1 and value)', ')', 'common symbol/带一个'),
    ('0 absolute', 'prelink', 'return kernel[name] if kind & 0xee == 0 else', 'return kernel.get(name, 0) if True else', 'absolute symbol/带一个'),
    ('0 unknown section', 'prelink', "if size and not place and segment != '__LD' and not flags & 0x02000000:", 'if False:', 'section/带一个'),
    ('0 arm64 object', 'prelink', "('<2IB3xI', self.raw) != (0xfeedfacf, 0x100000c, 2, 1)", "('<2I4xI', self.raw) != (0xfeedfacf, 0x100000c, 1)", 'arm64 object/带一个'),
    ('0 not an object', 'prelink', "('<2IB3xI', self.raw) != (0xfeedfacf, 0x100000c, 2, 1)", "('<2IB', self.raw) != (0xfeedfacf, 0x100000c, 2)", 'kext bundle/带一个'),
    ('0 empty file', 'prelink', 'len(self.raw) < 32 or ', '', 'empty/带一个'),
    ('0 not a Mach-O', 'prelink', "('<2IB3xI', self.raw) != (0xfeedfacf, 0x100000c, 2, 1)", "('<I4xB3xI', self.raw) != (0xfeedfacf, 2, 1)", 'other CPU/带一个'),
    ("0 Apple's name", 'prelink', '(?!com\\.apple\\.)', '', 'kmod_info: name of Apple/带一个'),
    ('0 name', 'prelink', '[A-Za-z][\\w.-]{0,62}', '.*', 'kmod_info: no name/带一个'),
    ('0 version', 'prelink', '\\d{1,4}(\\.\\d{1,2}){0,2}', '.*', 'kmod_info: version/带一个'),
    ('0 same name twice', 'prelink', "if any(entry['CFBundleIdentifier'] == self.name for entry in metadata):", 'if False:', 'the same name twice/带两个'),
    ('0 name taken', 'prelink', "if any(entry['CFBundleIdentifier'] == self.name for entry in metadata):",
     'if False:', 'the name of a kext that is there/带一个'),
    ('0 full list', 'prelink', "if len(blob) > info['filesize']:", 'if False:', 'full property list/带一个'),
    ('0 full header', 'prelink', "if 32 + size + len(entry) > self.layout.roots['__TEXT']['filesize']:", 'if False:', 'full root header/带一个'),
    ('0 self-check ignored', 'prelink', '        if problems:\n', '        if False:\n', 'kmod_info: id/带一个'),
    ('0 other emitter', 'prelink', 'if Emit.components and not Emit.checked:', 'if False:', 'bypassed'),
    ('0 arguments', 'prelink', '*rest]', '*rest[:-4], *rest[-2:]]', 'none'),
    ('0 self-check: keys', 'check', 'type(value).__name__', '0', '坏/list: type'),
    ('0 self-check: missing keys', 'check', ' | set.intersection(*map(set, apple))', '', '坏/list: no _PrelinkBundlePath'),
    ('0 self-check: no entry', 'check', "[f'{name}: no entry' for name in names if name not in",
     "[f'{name}: no entry' for name in () if name not in", '坏/list: no entry'),
    ('0 self-check: unreadable', 'check', "problems.append(f'{name}: cannot be read: {error!r}')", 'pass', '坏/header: magic'),
    ('0 self-check: load address', 'check', "== signed(start['va'], 64)", '!= 0', '坏/list: both addresses'),
    ('0 self-check: source address', 'check', "info['_PrelinkExecutableLoadAddr'] == info['_PrelinkExecutableSourceAddr'] ==",
     "info['_PrelinkExecutableLoadAddr'] ==", '坏/list: source address'),
    ('9 the first object only', 'prelink', 'for path in paths for o in objects(path)]', 'for path in paths[:1] for o in objects(path)]', 'several objects'),
    ('9 the first member only', 'prelink', "            yield Object(f'{path}({name})', body)\n", "            yield Object(f'{path}({name})', body)\n            return\n", 'archive'),
    ('9 the second definition taken', 'prelink', "stop(f'{name} is in {self.shared[name][0].path} and in {member.path}')", 'pass', 'two definitions/带一个'),
    ('10 weak definitions', 'prelink', 'about & 0xc0', 'about & 0x40', 'one weak/带一个'),
    ('10 weak definitions that hide the kernel', 'prelink', 'about & 0xc0', 'about & 0x40', 'weak, the name of a kernel function/带一个'),
    ('10 weak references', 'prelink', 'about & 0xc0', 'about & 0x80', 'weak reference/带一个'),
    ('10 common that nothing uses', 'prelink', ' or kind & 0x0f == 1 and value)', ')', 'common that nothing uses/带一个'),
    ('10 symbols for debuggers taken for weak', 'prelink', 'if not kind & 0xe0 and (about', 'if (about', 'debug symbol/带一个'),
    ('10 authenticated pointer among constants', 'prelink', 'if kind in (UNSIGNED, AUTHENTICATED) and not held', 'if kind == UNSIGNED and not held', 'authenticated pointer among constants/带一个'),
    ('10 plain pointer among constants', 'prelink', 'if kind in (UNSIGNED, AUTHENTICATED) and not held', 'if kind == AUTHENTICATED and not held', 'plain pointer among constants/带一个'),
    ('10 pointer in the code', 'prelink', "not in ('__DATA', '__DATA_CONST'):\n                    stop", "not in ('__DATA', '__DATA_CONST', '__TEXT_EXEC'):\n                    stop", 'pointer in the code/带一个'),
    ('10 differences refused', 'prelink', 'AUTHENTICATED) and not held and', 'AUTHENTICATED) and', 'two'),
    ('10 self-check: pointer outside the data', 'check', "s['name'] not in ('__DATA', '__DATA_CONST') and any(", 'False and any(', '坏/pointer outside the data'),
    ('10 self-check: pointer in the code', 'check', "s['name'] not in ('__DATA', '__DATA_CONST') and any(", "s['name'] == '__TEXT' and any(", '坏/pointer outside the data'),
    ('10 self-check: the first instruction only', 'check', "range(s['va'], s['va'] + s['size'], 4))]", "range(s['va'], s['va'] + s['size'], 16))]", '坏/pointer outside the data'),
    ('9 statics shared', 'prelink', 'if kind & 0xe1 == 1 and kind', 'if kind & 0xe0 == 0 and kind', 'several objects'),
    ('9 a static of another object', 'prelink', 'if kind & 0xee == 0 and name in self.shared else', 'if name in self.shared else', 'several objects'),
    ('9 the kernel before the component', 'prelink', 'and name not in c.shared}', '}', 'several objects'),
    ('9 sections of other flags together', 'prelink', "if s['flags'] != found", "if False and s['flags'] != found", 'sections of two kinds/带一个'),
    ('9 alignment of the first only', 'prelink', "max(s['align'] for s in part)", "part[0]['align']", 'several objects'),
    ('9 no alignment between objects', 'prelink', "s['offset'] = align(size, 1 << s['align'])", "s['offset'] = align(size, 1 << (s['align'] if s is part[0] else 0))", 'several objects'),
    ('9 size of the first part', 'prelink', "last['va'] + last['size'] - s['va']", "s['size']", 'several objects'),
    ('9 names not of an object', 'prelink', "where, site, width = f\"{member.path}: ", "where, site, width = f\"{self.path}: ", 'absolute symbol/带一个'),
    ('9 UUID of the first object', 'prelink', "b''.join(m.raw for m in self.members)", 'self.members[0].raw', 'UUID of all objects'),
    ('9 archive: names in front not taken off', 'prelink', "if name[:3] == '#1/':", 'if False:', 'archive'),
    ('9 archive: odd length', 'prelink', '+ int(size) % 2', '', 'archive and object'),
    ('9 archive: table of contents', 'prelink', "if not name.startswith('__.SYMDEF'):", 'if True:', 'archive'),
    ('9 archive: cut', 'prelink', ' or at + 60 + int(size) > len(raw)', '', 'archive cut in a member/带一个'),
    ('9 archive: size', 'prelink', ' or not size.isdigit()', '', 'archive size/带一个'),
    ('9 archive: mark', 'prelink', "raw[at + 58:at + 60] != b'`\\n' or ", '', 'archive mark/带一个'),
    ('9 archive: GNU', 'prelink', " or name[:1] == '/'", '', 'archive of GNU/带一个'),
    ('9 any name of the kernel', 'prelink', ' in SEGMENTS and name in public:', ' in SEGMENTS:', 'not in exports.txt/带一个'),
    ('9 comments in exports.txt', 'prelink', "line.split('#')[0].split()", 'line.split()', 'commented out in exports.txt/带一个'),
]


def main():
    prepare()
    with multiprocessing.get_context('fork').Pool(2) as pool:
        if OPTIONS.mutate:
            tasks = [m for m in MUTATIONS if re.search(OPTIONS.case, f'{m[0]} {m[4]}')]
            results = pool.map(run, [(m[4], [m[1:4]]) for m in tasks], chunksize=1)
            for m, (_, wrong) in zip(tasks, results):
                print(f"{'caught' if wrong else 'MISSED'}  {m[0]}: {m[4]}: {(wrong or '').splitlines()[0][:150] if wrong else ''}")
            missed = [m for m, (_, wrong) in zip(tasks, results) if not wrong or re.search('^SystemExit: .* has (no|[0-9]+ times): ', wrong)]
            print(f'{len(tasks) - len(missed)} of {len(tasks)} breaks caught')
            return bool(missed)
        results = pool.map(run, [(name, ()) for name in CASES if re.search(OPTIONS.case, name)], chunksize=1)
    failed = [f'{name}: {wrong}' for name, wrong in results if wrong]
    print('\n'.join(failed))
    hits = Counter(cell for name, wrong in results if not wrong for cell in CASES[name][0])
    for (row, column), count in hits.items():
        print(f'  {row} × {column}: {count}')
    print(f'{len(results) - len(failed)} of {len(results)} cases as expected')
    return bool(failed)


if __name__ == '__main__':
    sys.exit(main())
