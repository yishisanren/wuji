#!/usr/bin/env python3
"""wuji-prelink.py [--component FILE...]... EMIT_PRELINK_ARGUMENTS: XnuPrelink's emit_prelink.py, plus our components as kexts of their own.

A component is arm64e objects, as they are or in archives, one of which defines kmod_info; its name and version there become the kext's. It is laid
out in free room between Apple's kexts, linked against itself and those of the kernel's global symbols that components/exports.txt lists, and listed
in the collection the way Apple's kexts are; wuji_component_check.py then reads the result back and compares, and nothing is written unless it
agrees. Anything here that is not known to work stops the build. Without --component the output is emit_prelink.py's own. XnuPrelink is used as it
is, from $XNU_PRELINK or kits/XnuPrelink."""
import argparse
import hashlib
import os
import plistlib
import re
import struct
import sys
from collections import defaultdict
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent), os.environ.get('XNU_PRELINK') or str(Path(__file__).resolve().parents[1] / 'kits/XnuPrelink')]
import emit_prelink
import fileset_segmented
from fileset_layout import align
from kc_image import LC_FILESET_ENTRY, LC_SEGMENT_64, LC_SYMTAB, signed
from wuji_component_check import check

MASK, KMOD_SIZE = (1 << 64) - 1, 196
EXPORTS = Path(__file__).resolve().parents[1] / 'components/exports.txt'
# Segment of a component: its protection and the root segment it lies in, in the order Apple's kexts have them.
SEGMENTS = {'__TEXT': (1, '__PRELINK_TEXT'), '__TEXT_EXEC': (5, '__TEXT_EXEC'), '__DATA': (3, '__DATA'), '__DATA_CONST': (3, '__DATA_CONST')}
PLACES = {('__TEXT', '__text'): '__TEXT_EXEC', ('__DATA', '__const'): '__DATA_CONST', ('__DATA_CONST', '__const'): '__DATA_CONST',
          **{('__TEXT', name): '__TEXT' for name in ('__const', '__cstring', '__literal4', '__literal8', '__literal16', '__ustring')},
          **{('__DATA', name): '__DATA' for name in ('__data', '__bss', '__common')}}
UNSIGNED, SUBTRACTOR, BRANCH, PAGE, PAGEOFF, GOT_PAGE, GOT_PAGEOFF, ADDEND, AUTHENTICATED = 0, 1, 2, 3, 4, 5, 6, 10, 11
# Relocation -> pc-relative, lengths (log2). ld64's others (POINTER_TO_GOT and the two TLVP) have no place in a kext.
SHAPES = {UNSIGNED: (0, (2, 3)), SUBTRACTOR: (0, (2, 3)), BRANCH: (1, (2,)), PAGE: (1, (2,)), PAGEOFF: (0, (2,)), GOT_PAGE: (1, (2,)),
          GOT_PAGEOFF: (0, (2,)), ADDEND: (0, (2,)), AUTHENTICATED: (0, (3,))}


def stop(message):
    raise SystemExit(f'wuji-prelink: {message}')


def text(raw):
    return bytes(raw).split(b'\0', 1)[0].decode('ascii', 'replace')


def objects(path):
    """The objects in a file: its members when it is an archive as ar, libtool and llvm-ar make them for Darwin, else the file."""
    raw, at = path.read_bytes(), 8
    if raw[:8] != b'!<arch>\n':
        yield Object(path, raw)
        return
    while at < len(raw):
        name, size = raw[at:at + 16].decode('ascii', 'replace').strip(), raw[at + 48:at + 58].strip()
        if raw[at + 58:at + 60] != b'`\n' or not size.isdigit() or at + 60 + int(size) > len(raw) or name[:1] == '/':
            stop(f'{path}: cannot read the archive at {at:#x}')
        body, at = raw[at + 60:at + 60 + int(size)], at + 60 + int(size) + int(size) % 2
        if name[:3] == '#1/':   # the name stands before the contents
            name, body = text(body[:int(name[3:])]), body[int(name[3:]):]
        if not name.startswith('__.SYMDEF'):
            yield Object(f'{path}({name})', body)


class Object:
    """One object: its sections and symbols."""

    def __init__(self, path, raw):
        self.path, self.raw = path, raw
        if len(self.raw) < 32 or struct.unpack_from('<2IB3xI', self.raw) != (0xfeedfacf, 0x100000c, 2, 1):
            stop(f'{path} is not an arm64e object')
        self.sections, self.symbols, at = [], [], 32
        for _ in range(struct.unpack_from('<I', self.raw, 16)[0]):
            command, length = struct.unpack_from('<2I', self.raw, at)
            if command == LC_SEGMENT_64:
                self.sections += [self.section(s) for s in range(at + 72, at + length, 80)]
            elif command == LC_SYMTAB:
                symbols, count, strings, _ = struct.unpack_from('<4I', self.raw, at + 8)
                for name, kind, section, about, value in struct.iter_unpack('<IBBHQ', self.raw[symbols:symbols + 16 * count]):
                    name = text(self.raw[strings + name:self.raw.index(b'\0', strings + name)])
                    if not kind & 0xe0 and (about & 0xc0 or kind & 0x0f == 1 and value):   # N_WEAK_REF, N_WEAK_DEF
                        stop(f'{path}: {name} is a weak or common symbol: which definition is meant?')
                    self.symbols.append((name, kind, section, value))
            at += length

    def section(self, at):
        name, segment = text(self.raw[at:at + 16]), text(self.raw[at + 16:at + 32])
        address, size, offset, power, relocations, count, flags = struct.unpack_from('<2Q5I', self.raw, at + 32)
        place = PLACES.get((segment, name))
        if size and not place and segment != '__LD' and not flags & 0x02000000:   # S_ATTR_DEBUG
            stop(f'{self.path}: there is no place for section {segment},{name}')
        if power > 14:   # hole() finds the begin of a page
            stop(f'{self.path}: section {segment},{name} wants more than a page of alignment')
        return {'name': name, 'segment': place if size else None, 'address': address, 'size': size, 'align': power, 'flags': flags, 'old': segment,
                'bytes': bytes(size) if flags & 0xff == 1 else self.raw[offset:offset + size],   # S_ZEROFILL
                'relocations': struct.iter_unpack('<iI', self.raw[relocations:relocations + 8 * count])}


class Component:
    """One kext of ours: the objects, their sections by segment and by name in it, and once placed the address of each."""

    def __init__(self, paths):
        self.members, self.path = [o for path in paths for o in objects(path)], ' '.join(map(str, paths))
        self.shared, found = {}, {}   # name -> object, kind, section, value: what one object has for the others
        for member in self.members:
            for name, kind, section, value in member.symbols:
                if kind & 0xe1 == 1 and kind & 0x0e:
                    if name in self.shared:
                        stop(f'{name} is in {self.shared[name][0].path} and in {member.path}')
                    self.shared[name] = member, kind, section, value
            for s in member.sections:
                if s['segment']:
                    found.setdefault((s['segment'], s['name']), []).append(s)
                    if s['flags'] != found[s['segment'], s['name']][0]['flags']:
                        stop(f"{member.path}: section {s['old']},{s['name']} has flags {s['flags']:#x}, unlike the one before")
        parts = {name: [part for (segment, _), part in found.items() if segment == name] for name in SEGMENTS}
        self.parts = {name: found for name, found in parts.items() if found or name == '__TEXT'}
        self.header_size = 32 + sum(72 + 80 * len(parts) for parts in self.parts.values()) + 24
        self.sizes, self.va = {}, {}
        for name, parts in self.parts.items():
            size = self.header_size if name == '__TEXT' else 0
            for part in parts:
                part[0]['align'] = max(s['align'] for s in part)   # the section of the kext begins with it
                for s in part:
                    s['offset'] = align(size, 1 << s['align'])
                    size = s['offset'] + s['size']
            self.sizes[name] = size

    def place(self, emit):
        layout = emit.layout
        for name, size in self.sizes.items():
            self.va[name] = va = layout.hole(SEGMENTS[name][1], size)
            layout.occupied.append((va, va + size))
            emit.data[va - layout.cache.base:va - layout.cache.base + size] = bytes(size)
            for s in sum(self.parts[name], []):
                s['va'] = va + s['offset']
                emit.data[s['va'] - layout.cache.base:s['va'] - layout.cache.base + s['size']] = s['bytes']

    def link(self, emit, kernel):
        """Resolve every symbol a relocation names, then apply the relocations; pointers go to the emitter, which chains them."""
        base, pointers, places = emit.layout.cache.base, {}, []

        def resolve(number, where):
            name, kind, section, value = member.symbols[number]
            home, kind, section, value = self.shared[name] if kind & 0xee == 0 and name in self.shared else (member, kind, section, value)
            if kind & 0xee == 0x0e and home.sections[section - 1]['segment']:
                return home.sections[section - 1]['va'] + value - home.sections[section - 1]['address']
            return kernel[name] if kind & 0xee == 0 else stop(f'{where} refers to {name}, an absolute or debug symbol')

        for member, s in [(member, s) for member in self.members for s in member.sections if s['segment']]:
            held = None   # an ADDEND or SUBTRACTOR, which belongs to the record right behind it
            for at, bits in s['relocations']:
                number, pcrel, length, external, kind = bits & 0xffffff, bits >> 24 & 1, bits >> 25 & 3, bits >> 27 & 1, bits >> 28
                where, site, width = f"{member.path}: {s['old']},{s['name']}+{at:#x}", s['va'] + at, 1 << length
                if (kind not in SHAPES or pcrel != SHAPES[kind][0] or length not in SHAPES[kind][1] or external != (kind != ADDEND)
                        or not 0 <= at <= s['size'] - width or pcrel | (kind in (PAGEOFF, GOT_PAGEOFF)) and at % 4):
                    stop(f'{where}: relocation type {kind} of this form is not supported')
                if held and (at != held[1] or (kind, length) not in {ADDEND: ((BRANCH, 2), (PAGE, 2), (PAGEOFF, 2)),
                                                                     SUBTRACTOR: ((UNSIGNED, held[2]),)}[held[0]]):
                    stop(f'{where}: a relocation of type {held[0]} without its other half')
                if kind in (ADDEND, SUBTRACTOR):
                    held = kind, at, length, signed(number, 24) if kind == ADDEND else resolve(number, where)
                    continue
                if kind in (UNSIGNED, AUTHENTICATED) and not held and s['segment'] not in ('__DATA', '__DATA_CONST'):
                    stop(f'{where}: a pointer in memory that is not for data')
                target, previous, held = resolve(number, where), held, None
                places.append((site, site + width))
                here = slice(site - base, site - base + width)
                word = int.from_bytes(emit.data[here], 'little')
                if kind == UNSIGNED and previous:
                    word = target + signed(word, 8 * width) - previous[3]
                    if not -1 << 8 * width - 1 <= word < 1 << 8 * width - 1:
                        stop(f'{where}: the difference does not fit')
                    emit.data[here] = (word & (1 << 8 * width) - 1).to_bytes(width, 'little')
                elif kind == UNSIGNED and length == 3:
                    pointers[site] = target + signed(word, 64), 0, None, None, None
                elif kind == AUTHENTICATED and word >> 51 == 1 << 12:
                    pointers[site] = target + signed(word & 0xffffffff, 32), 1, word >> 49 & 3, word >> 32 & 0xffff, word >> 48 & 1
                elif kind in (UNSIGNED, AUTHENTICATED):
                    stop(f'{where}: a pointer of this form cannot be relocated')
                else:
                    emit.data[here] = self.instruction(kind, word, site, target + (previous[3] if previous else 0), where).to_bytes(4, 'little')
            if held:
                stop(f"{member.path}: {s['old']},{s['name']} ends with half a relocation")
        places.sort()
        if any(b[0] < a[1] for a, b in zip(places, places[1:])):
            stop(f'{self.path}: two relocations overlap')
        emit.native_pointers.update(pointers)

    @staticmethod
    def instruction(kind, word, site, target, where):
        if kind == BRANCH and word & 0x7fffffff == 0x14000000 and not target % 4 and -1 << 27 <= target - site < 1 << 27:
            return word | target - site >> 2 & 0x3ffffff
        pages = (target >> 12) - (site >> 12)
        if kind in (PAGE, GOT_PAGE) and word & 0xffffffe0 == 0x90000000 and -1 << 20 <= pages < 1 << 20:
            return word | (pages >> 2 & 0x7ffff) << 5 | (pages & 3) << 29
        if kind == GOT_PAGEOFF and word & 0xfffffc00 == 0xf9400000:
            return 0x91000000 | word & 0x3ff | (target & 0xfff) << 10   # there is no GOT: the load of the address becomes an ADD
        load = word & 0x3b000000 == 0x39000000
        scale = 0 if not load else 4 if word & 0x04800000 == 0x04800000 else word >> 30
        if kind == PAGEOFF and not word & 0x3ffc00 and (load or word & 0xffc00000 == 0x91000000) and not target % (1 << scale):
            return word | (target & 0xfff) >> scale << 10
        stop(f'{where}: instruction {word:#010x} cannot reach {target:#x} by relocation type {kind}')

    def describe(self, emit, metadata):
        """The Mach-O header, kmod_info's three numbers and the property list entry."""
        base = emit.layout.cache.base
        member, kind, number, value = self.shared.get('_kmod_info', (None, 0, 0, 0))
        section = member.sections[number - 1] if kind & 0x0e == 0x0e else {'segment': None}
        offset = value - section['address'] if section['segment'] == '__DATA' else -1
        if not 0 <= offset <= section['size'] - KMOD_SIZE:
            stop(f'{self.path} has no kmod_info in __DATA')
        kmod, start = section['va'] + offset, self.va['__TEXT']
        self.name, version = (text(emit.data[kmod - base + at:kmod - base + at + 64]) for at in (16, 80))
        if not re.fullmatch(r'(?!com\.apple\.)[A-Za-z][\w.-]{0,62}', self.name, re.A) or not re.fullmatch(r'\d{1,4}(\.\d{1,2}){0,2}', version, re.A):
            stop(f'{self.path}: {self.name!r} {version!r} is not a name and version for a kext of ours')
        if any(entry['CFBundleIdentifier'] == self.name for entry in metadata):
            stop(f'{self.path}: the collection already has a {self.name}')
        struct.pack_into('<3Q', emit.data, kmod - base + 156, start, self.sizes['__TEXT'], 0)
        header = struct.pack('<8I', 0xfeedfacf, 0x100000c, 0xc0000002, 11, len(self.parts) + 1, self.header_size - 32, 0x80000085, 0)
        for name, parts in self.parts.items():
            va, size, protection = self.va[name], self.sizes[name], SEGMENTS[name][0]
            header += struct.pack('<2I16s4Q4I', LC_SEGMENT_64, 72 + 80 * len(parts), name.encode(), va, size, va - base, size,
                                  protection, protection, len(parts), 0)
            for part in parts:
                s, last = part[0], part[-1]
                header += struct.pack('<16s16s2Q8I', s['name'].encode(), name.encode(), s['va'], last['va'] + last['size'] - s['va'],
                                      0 if s['flags'] & 0xff == 1 else s['va'] - base, s['align'], 0, 0, s['flags'], 0, 0, 0)
        header += struct.pack('<2I', 0x1b, 24) + hashlib.sha256(b''.join(m.raw for m in self.members)).digest()[:16]
        emit.data[start - base:start - base + len(header)] = header
        short = self.name.rsplit('.', 1)[-1]
        metadata.append({
            'CFBundleIdentifier': self.name, 'CFBundleName': short, 'CFBundleExecutable': short, 'CFBundleVersion': version,
            'CFBundlePackageType': 'KEXT', 'CFBundleInfoDictionaryVersion': '6.0', 'OSBundleLibraries': {'com.apple.kpi.libkern': '20.0'},
            '_PrelinkBundlePath': f'/Library/Extensions/{short}.kext', '_PrelinkExecutableRelativePath': f'Contents/MacOS/{short}',
            '_PrelinkExecutableLoadAddr': signed(start, 64), '_PrelinkExecutableSourceAddr': signed(start, 64),
            '_PrelinkExecutableSize': sum(self.sizes.values()), '_PrelinkKmodInfo': signed(kmod, 64)})


def kernel_symbols(emit, wanted):
    """The kernel's global definitions of the wanted names, where they are in the collection. All that cannot be had are named at once."""
    native, found, problems = emit.native, defaultdict(set), []
    if re.search(rb'/(?:Users/(?!Shared/unixnu-test|unixnu/Library/Logs/DiagnosticReports)|home/)', native.data):
        stop('kernel contains local paths: rebuild with -ffile-prefix-map and strip -S')
    symbols, count, strings, _ = struct.unpack_from('<4I', native.data, native.command(LC_SYMTAB)[0] + 8)
    for at, kind, _, _, value in struct.iter_unpack('<IBBHQ', native.data[symbols:symbols + 16 * count]):
        if not kind & 0xe0 and kind & 0x0e == 0x0e:
            found[native.data[strings + at:native.data.index(b'\0', strings + at)].decode()].add((value, bool(kind & 0x11)))
    result, public = {}, {word for line in EXPORTS.read_text().splitlines() for word in line.split('#')[0].split()}
    for name in sorted(wanted):
        shared = [value for value, is_global in found.get(name, ()) if is_global]
        home = [s['name'] for s in native.segments if len(shared) == 1 and s['va'] <= shared[0] < s['va'] + s['size']]
        if home and home[0] in SEGMENTS and name in public:
            result[name] = emit.layout.translate(shared[0])
        else:
            problems.append(name + (f' is not in {EXPORTS.name}' if home and home[0] in SEGMENTS else f' is in {home[0]}, which does not outlive the boot'
                                    if home else ' has more than one definition' if shared
                                    else ' is static to one file' if name in found else ' does not exist'))
    return result if not problems else stop('the kernel cannot provide:\n  ' + '\n  '.join(problems))


class Emit(fileset_segmented.SegmentedEmit):
    components, checked = [], False

    def rewrite_native_chains(self):
        super().rewrite_native_chains()
        layout, info = self.layout, self.layout.roots['__PRELINK_INFO']
        # hole() knows Apple's kexts only; what it must not hand out is also the kernel itself and each component placed before.
        layout.occupied += [(layout.placements[s['name']], layout.end(s['name'])) for s in layout.native.segments if s['size']]
        kernel = kernel_symbols(self, {name for c in self.components for m in c.members for name, kind, _, value in m.symbols
                                       if not kind & 0xee and name not in c.shared})
        where = slice(info['fileoff'], info['fileoff'] + info['filesize'])
        metadata = plistlib.loads(bytes(self.data[where]).split(b'\0', 1)[0])
        for component in self.components:
            component.place(self)
            component.link(self, kernel)
            component.describe(self, metadata['_PrelinkInfoDictionary'])
        blob = plistlib.dumps(metadata, sort_keys=False) + b'\0'
        if len(blob) > info['filesize']:
            stop('the property list has no room for the components')
        self.data[where] = blob.ljust(info['filesize'], b'\0')

    def patch_headers(self):
        super().patch_headers()
        count, size = struct.unpack_from('<2I', self.data, 16)
        for component in self.components:
            va, name = component.va['__TEXT'], component.name.encode() + b'\0'
            name = name.ljust(align(len(name), 8), b'\0')
            entry = struct.pack('<2I2Q2I', LC_FILESET_ENTRY, 32 + len(name), va, va - self.cache.base, 32, 0) + name
            if 32 + size + len(entry) > self.layout.roots['__TEXT']['filesize']:
                stop('the root header has no room for the components')
            self.data[32 + size:32 + size + len(entry)] = entry
            count, size = count + 1, size + len(entry)
        struct.pack_into('<2I', self.data, 16, count, size)
        problems = check(bytes(self.data), [c.name for c in self.components])
        if problems:
            stop('the result does not look like Apple\'s kexts, nothing written:\n  ' + '\n  '.join(problems))
        Emit.checked = True


def main():
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument('--component', action='append', nargs='+', default=[], type=Path)
    options, rest = parser.parse_known_args()
    sys.argv = [emit_prelink.__file__, *rest]
    if options.component:
        Emit.components = [Component(paths) for paths in options.component]
        fileset_segmented.SegmentedEmit = Emit   # emit_images() imports it by name when it starts
    emit_prelink.main()
    if Emit.components and not Emit.checked:
        stop('XnuPrelink did not go through this script: its output has no components')


if __name__ == '__main__':
    main()
