#!/usr/bin/env python3
"""wuji_component_check.py KERNEL.macho IDENTIFIER...: are our components described in the boot collection the way Apple's kexts are?

Reads the finished image only. The facts below are taken from every Apple kext in it; what they all agree on is the rule, and ours must give the
same answer. A wrong entry hangs the tablet before its watchdog runs, so wuji-prelink.py calls this before it writes anything."""
import os
import re
import struct
import sys
from pathlib import Path

sys.path[:0] = [os.environ.get('XNU_PRELINK') or str(Path(__file__).resolve().parents[1] / 'kits/XnuPrelink')]
from fileset_emit import prelink_info
from kc_image import LC_FILESET_ENTRY, Image, signed

# Keys that XNU never reads, or only hands on to user space.
NOT_READ = ('BuildMachineOSBuild', 'CFBundleNumericVersion', 'CFBundleShortVersionString', 'CFBundleSupportedPlatforms', 'OSBundleUUID', '_InfoPlistDigest')
LANDING = (0xd503245f, 0xd503237f)   # bti c, pacibsp


def number(version):
    return [int(part or 0) for part in re.match(r'(\d+)(?:\.(\d+))?(?:\.(\d+))?', version).groups()]   # without a stage such as b1


def facts(image, entry, info, pointers, kernel, versions):
    va, fileoff, name_at, reserved, length = entry
    kext, data = Image(image.data, fileoff), image.data
    segments = {s['name']: s for s in kext.segments if s['name'] != '__LINKEDIT'}   # symbols, which ours do without
    start, kmod = segments['__TEXT'], info['_PrelinkKmodInfo'] & (1 << 64) - 1
    result = {
        'root entry': (va == start['va'], fileoff == va - image.base, name_at, reserved, length % 8),
        'header': struct.unpack_from('<4I', data, fileoff) + struct.unpack_from('<2I', data, fileoff + 24),
        'first segments': tuple(segments)[:3],
        'UUID': any(command == 0x1b and any(data[at + 8:at + 24]) for command, at, _ in kext.commands),
        'load address': info['_PrelinkExecutableLoadAddr'] == info['_PrelinkExecutableSourceAddr'] == signed(start['va'], 64),
        'executable': info['CFBundleExecutable'] == info['_PrelinkExecutableRelativePath'].rsplit('/', 1)[-1] != '',
        'libraries': bool(info['OSBundleLibraries']) and all(
            name in versions and number(versions[name][0]) <= number(wanted) <= number(versions[name][1])
            for name, wanted in info['OSBundleLibraries'].items()),
        'code before the kernel': segments['__TEXT_EXEC']['va'] + segments['__TEXT_EXEC']['size'] <= kernel['__TEXT_EXEC']['va'],
        'data behind the kernel': segments['__DATA']['va'] >= kernel['__DATA']['va'] + kernel['__DATA']['size'],
        'kmod_info in': [s['name'] for s in kext.segments if s['va'] <= kmod and kmod + 196 <= s['va'] + s['size']],
        'kmod_info chained': any(site in pointers for site in range(kmod - 7, kmod + 180)),
    }
    if '__DATA_CONST' in segments:
        result['constants behind the kernel'] = segments['__DATA_CONST']['va'] >= kernel['__LASTDATA_CONST']['va'] + kernel['__LASTDATA_CONST']['size']
    if '__LINKINFO' not in segments:   # the six kexts that have one do not count it
        result['executable size'] = info['_PrelinkExecutableSize'] == sum(s['size'] for s in segments.values())
    for name, s in segments.items():
        at = s['command_offset']
        count, = struct.unpack_from('<I', data, at + 64)
        sections = [struct.unpack_from('<2Q5I', data, at + 72 + 80 * n + 32) for n in range(count)]
        result[f'{name} segment'] = (
            [r['name'] for r in image.segments if r['va'] <= s['va'] and s['va'] + s['size'] <= r['va'] + r['size']],
            struct.unpack_from('<2I', data, at + 56), s['fileoff'] == s['va'] - image.base, s['filesize'] <= s['size'],
            all(s['va'] <= a and a + size <= s['va'] + s['size'] and offset in ((0,) if flags & 0xff == 1 else (a - image.base,))
                and not relocations | count for a, size, offset, _, relocations, count, flags in sections))
    next_, version, number_ = struct.unpack_from('<QiI', data, kmod - image.base)
    references, listed, address, size, header = struct.unpack_from('<i4Q', data, kmod - image.base + 144)
    result['kmod_info'] = (next_, version, number_, references, listed, address == start['va'], size == start['size'], header)
    result['kmod_info names'] = all(0 in data[kmod - image.base + at:kmod - image.base + at + 64] for at in (16, 80))
    code = segments['__TEXT_EXEC']
    for name, site in (('start', kmod + 180), ('stop', kmod + 188)):
        target, *signature = pointers.get(site, (0,))
        result[name] = (signature, target % 4 == 0 and code['va'] <= target <= code['va'] + code['size'] - 4
                        and struct.unpack_from('<I', data, target - image.base)[0] in LANDING)
    result.update({f'key {key}': type(value).__name__ for key, value in info.items() if key not in NOT_READ and not key.startswith('DT')})
    return result


def check(data, names):
    """Everything that is wrong with the named kexts, as text; empty when they are like Apple's."""
    image = Image(data)
    entries = {}
    for command, at, length in image.commands:
        if command == LC_FILESET_ENTRY:
            va, fileoff, name_at, reserved = struct.unpack_from('<2Q2I', data, at + 8)
            entries[data[at + name_at:data.index(b'\0', at + name_at)].decode()] = va, fileoff, name_at, reserved, length
    listed = prelink_info(image)[1]['_PrelinkInfoDictionary']
    versions = {i['CFBundleIdentifier']: (i['OSBundleCompatibleVersion'], i['CFBundleVersion']) for i in listed if 'OSBundleCompatibleVersion' in i}
    kernel = {s['name']: s for s in Image(data, entries['com.apple.kernel'][1]).segments if s['name'] != '__LINKEDIT'}
    pointers, table, problems = image.fixups(), {}, []
    spans = [(s['va'], s['va'] + s['size'], 'com.apple.kernel') for s in kernel.values() if s['size']]
    for info in listed:
        name = info['CFBundleIdentifier']
        if '_PrelinkKmodInfo' in info or name in names:
            try:
                table[name] = facts(image, entries[name], info, pointers, kernel, versions)
                spans += [(s['va'], s['va'] + s['size'], name) for s in Image(data, entries[name][1]).segments if s['size'] and s['name'] != '__LINKEDIT']
            except (KeyError, ValueError, struct.error) as error:
                problems.append(f'{name}: cannot be read: {error!r}')
    apple = [table[name] for name in table if name not in names]
    for name in [n for n in names if n in table]:
        for fact in sorted(set(table[name]) | set.intersection(*map(set, apple))):
            ours, rule = repr(table[name].get(fact)), {repr(a[fact]) for a in apple if fact in a}
            if rule != {ours}:
                problems.append(f"{name}: {fact} is {ours}, Apple's kexts have {' or '.join(sorted(rule)[:3]) or 'no such thing'}")
    problems += [f'{name}: no entry' for name in names if name not in [i['CFBundleIdentifier'] for i in listed]]
    problems += [f"{name}: a pointer in {s['name']}" for name in names if name in table for s in Image(data, entries[name][1]).segments
                 if s['name'] not in ('__DATA', '__DATA_CONST') and any(at in pointers for at in range(s['va'], s['va'] + s['size'], 4))]
    spans.sort()
    return problems + [f'{b[2]} overlaps {a[2]}' for a, b in zip(spans, spans[1:]) if b[0] < a[1]]


if __name__ == '__main__':
    found = check(Path(sys.argv[1]).read_bytes(), sys.argv[2:])
    print('\n'.join(found) or f'{", ".join(sys.argv[2:])}: like Apple\'s kexts')
    sys.exit(bool(found))
