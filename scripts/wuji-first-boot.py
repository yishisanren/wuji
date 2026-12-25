#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""What a tablet needs from the computer before macOS boots on it for the first time.

    wuji-first-boot.py disk UNIXNU SEED OUTDIR --names NAME [NAME ...] [--install]

disk: the pinned files of the Data disk, through the adb in PATH, under Android as root. The window in them is made empty for SEED (a skeleton
of wuji-skeleton-seed.py), so the kernel finds an overlay of that seed at the first boot already and `data-reset`, which would clear one that is
in use, stays 0. Their positions, for the kernel's table, go to OUTDIR/NAME.json. A file is written only while it is called NAME.img.new; what
has its final name is refused and never touched. Interrupted, the same command goes on."""
import argparse, json, re, struct, subprocess, sys, zlib
from pathlib import Path

DIR, PIN, DEV = '/data/unixnu', '/data/local/tmp/pinfile', '/dev/block/by-name/userdata'
B, SPARE, BIGGEST = 4096, 262144, 65536 * 256  # blocks: more in the files than the disk has pages (NativeUfs), and in one file of pinfile's


def tablet(command, data=b''):
    done = subprocess.run(['adb', 'shell', '-T', f"su -c '{command}'"], input=data, capture_output=True)
    if done.returncode:
        raise SystemExit(f'On the tablet: {command}\n{(done.stderr or done.stdout).decode(errors="replace").strip()}')
    return done.stdout


def expect(command, text, data=b''):
    said = tablet(command, data).decode(errors='replace')
    if text not in said:
        raise SystemExit(f'On the tablet: {command}\nexpected: {text}\nit said: {said.strip()}')


def layout(file, blocks):
    """The JSON of pinfile extents, or None unless the file is whole. rawreadat makes the checks that a raw write makes: pinned, every
    block allocated, one after the other, inside the partition, on nothing that another device maps."""
    text = tablet(f'{PIN} extents {DIR}/{file} --json')
    if json.loads(text)['size'] != blocks * B:
        return None
    try:
        return text if len(tablet(f'{PIN} rawreadat {DIR}/{file} {DEV} 0 {B} 2>/dev/null')) == B else None
    except SystemExit:
        return None


def window(pages, identity):
    """Its header (encodeHeader of drivers/RamBlock/PersistOverlay.h) and a bitmap with no page in it."""
    head = b'SHNGDATA' + struct.pack('<IIQ', 1, 64, pages) + bytes.fromhex(identity) + struct.pack('<I', 1)
    return (head + struct.pack('<I', zlib.crc32(head))).ljust(B * (1 + -(-pages // (8 * B))), b'\0')


def disk(args):
    sys.path.insert(0, str(args.unixnu / 'drivers/DarwinBoot/Test'))
    import packed_ramdisk
    facts, names = packed_ramdisk.inspect(args.seed)[0], args.names
    pages = facts['bytes'] // B
    new, blocks = window(pages, facts['sha256']), pages + SPARE
    sizes = [min(BIGGEST, blocks - at) for at in range(0, blocks, BIGGEST)]
    at = SPARE * B - len(new)
    if facts['bytes'] <= packed_ramdisk.PLAIN_HASH_LIMIT or len(sizes) != len(names) or len(set(names)) != len(names):
        raise SystemExit(f'{facts["bytes"] >> 30} GiB needs {len(sizes)} names')
    if not all(re.fullmatch('[a-z0-9-]+', n) for n in names) or any('macos-data' in n for n in names) and not args.install:
        raise SystemExit('Refused: these are the names of the disk that is in use; only an installer has --install')
    there = set(tablet(f'ls {DIR}').decode().split())
    final, begun = [n for n in names if f'{n}.img' in there], [n for n in names if f'{n}.img.new' in there]
    if names[0] in final or set(final) & set(begun):
        raise SystemExit(f'Refused: {" ".join(final)} exist already, and no file with its final name is written')

    def head(): return tablet(f'{PIN} rawreadat {DIR}/{names[0]}.img.new {DEV} {at} {len(new)} 2>/dev/null')
    if not final:
        for name, size in zip(names, sizes):
            if name in begun and layout(f'{name}.img.new', size) is None:
                tablet(f'rm {DIR}/{name}.img.new')  # cut short while it was made: nothing was ever in it
                begun.remove(name)
        needed = sum(s for n, s in zip(names, sizes) if n not in begun) * B
        free, unit = map(int, tablet(f'stat -f -c "%a %S" {DIR}').split())
        if needed and free * unit < needed + (8 << 30):
            raise SystemExit(f'{needed >> 30} GiB and 8 more for Android are needed, {free * unit >> 30} are free')
        for name, size in zip(names, sizes):
            if name not in begun:
                expect(f'{PIN} create {DIR}/{name}.img.new {size // 256}', 'created ')
        expect(f'head -c {SPARE * B} /dev/zero | {PIN} rawwrite {DIR}/{names[0]}.img.new {DEV} {SPARE} --yes', f'wrote {SPARE} blocks ')
        if head() != bytes(len(new)):
            raise SystemExit('The place of the window is not empty after it was cleared')
        expect(f'{PIN} rawwriteat {DIR}/{names[0]}.img.new {DEV} {at} {packed_ramdisk.hashlib.sha256(bytes(B)).hexdigest()} --yes', 'wrote 4096 bytes ', new[:B])
    if head() != new:
        raise SystemExit('Refused: what is in the window is not what this seed needs')
    was = {n: layout(f'{n}.img' if n in final else f'{n}.img.new', s) for n, s in zip(names, sizes)}
    if None in was.values():
        raise SystemExit('Refused: one of the files is not whole')
    for name in [n for n in reversed(names) if n not in final]:  # the first one last: with its name the disk is complete
        tablet(f'sync; [ ! -e {DIR}/{name}.img ] && mv {DIR}/{name}.img.new {DIR}/{name}.img && sync')
    args.outdir.mkdir(parents=True, exist_ok=True)
    for name, size in zip(names, sizes):
        text = layout(f'{name}.img', size)
        if text is None or json.loads(text)['extents'] != json.loads(was[name])['extents']:
            raise SystemExit(f'{name}.img is not where it was before it got its name')
        (args.outdir / f'{name}.json').write_bytes(text)
    print(json.dumps(dict(identity=facts['sha256'], pages=pages, blocks=blocks, header_block=at // B, files=names)))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(required=True)
    one = commands.add_parser('disk')
    for name in ('unixnu', 'seed', 'outdir'):
        one.add_argument(name, type=Path)
    one.add_argument('--names', nargs='+', required=True)
    one.add_argument('--install', action='store_true')
    one.set_defaults(run=disk)
    args = parser.parse_args()
    args.run(args)


if __name__ == '__main__':
    main()
