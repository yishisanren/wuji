#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""The macOS Data seed that may be handed out: the directories and links of a new Data volume, and none of Apple's files.

    sudo python3 wuji-skeleton-seed.py UNIXNU OS OUTDIR [--gib N ...]

Runs on any macOS, the tablet's own too (OS is then /); otherwise OS is the mounted system volume or its image. UNIXNU is the checkout whose
make-macos-data-seed.py does the work: this removes the files which that keeps as real ones, and adds three of our own and MARK. While MARK is
there, tools/first-boot/apfs_boot_util.c copies the missing files from the tablet's own system volume at boot and makes the account. One seed
per container size, because the size is part of the seed's identity. Nothing appears in OUTDIR that did not pass check() and leaks()."""
import argparse, contextlib, importlib.util, json, os, platform, plistlib, pwd, stat, subprocess, sys, tempfile, uuid
from pathlib import Path

VOLUME = uuid.UUID('4B845140-6674-4731-A937-1F07EBD65FC1')  # CONFIG_XNU_OWNER_DATA_VOLUME_UUID of the macOS kernels
MARK, SETUP_DONE = 'private/var/db/.wuji-skeleton', 'private/var/db/.AppleSetupDone'


def entries(root):
    """{path from root: lstat} of everything below root, without what macOS adds to a mounted volume."""
    found = {}
    for current, dirs, files in os.walk(root):
        dirs[:] = [d for d in dirs if d not in ('.fseventsd', '.Spotlight-V100', '.Trashes')]
        found.update({os.path.relpath(os.path.join(current, name), root): os.lstat(os.path.join(current, name)) for name in dirs + files})
    return found


def fill(u, template, scratch):
    u.copy_template(template, scratch)
    u.link_template_directories(scratch)
    u.link_template_files(scratch)
    for name in [n for n, st in entries(scratch).items() if stat.S_ISREG(st.st_mode)]:
        os.chflags(scratch / name, 0)
        (scratch / name).unlink()
    for name, data in (MARK, b''), (SETUP_DONE, b''), (u.SETUP_SKIP, plistlib.dumps({'SkipSetupItems': u.SETUP_SKIP_ITEMS})):
        u.write_root(scratch / name, data, 0o644)
    u.add_keyboard_types(scratch, ['0-0-0=40', '1-1575-0=40'])
    u.remove_volume_logs(scratch)


def check(u, template, seed):
    """What is wrong with the mounted seed: a file that is not ours, or a directory or link that is missing or not as in the template."""
    def facts(st): return stat.S_IFMT(st.st_mode), stat.S_IMODE(st.st_mode), st.st_uid, st.st_gid
    have, wrong = entries(seed), []
    files = {n for n, st in have.items() if not stat.S_ISDIR(st.st_mode) and not stat.S_ISLNK(st.st_mode)}
    for name, st in entries(template).items():
        if name.startswith(tuple(d + '/' for d in u.READONLY)) or stat.S_ISREG(st.st_mode) and name.startswith(u.KEEP):
            continue
        link = f'/{u.TEMPLATE}/{name}' if stat.S_ISREG(st.st_mode) or name in u.READONLY else os.readlink(template / name) if stat.S_ISLNK(st.st_mode) else None
        good = name in have and (os.path.islink(seed / name) and os.readlink(seed / name) == link if link else facts(have[name]) == facts(st))
        wrong += [] if good else [f'not as in the template: {name} {facts(st)} {facts(have[name]) if name in have else None}']
    return wrong + [f'not ours, or missing: {n}' for n in files ^ {MARK, SETUP_DONE, u.SETUP_SKIP, u.KEYBOARD_TYPE}]


def leaks(u, template, packed, mine):
    """What the packed seed holds that it must not: a page of a file that was left out, a compressed file, or a name of this machine."""
    extents, names = u.packed_ramdisk.regions(packed.read_bytes())[1], entries(template)
    whole = b''.join(bytes(data) for _, data in extents)
    pages, found = {whole[at:at + 4096] for at in range(0, len(whole), 4096)}, []
    for name in [n for n, st in names.items() if stat.S_ISREG(st.st_mode) and n.startswith(u.KEEP)]:
        data = (template / name).read_bytes()
        found += [f"Apple's {name}"] if any(data[at:at + 4096].ljust(4096, b'\0') in pages for at in range(0, len(data), 4096)) else []
    return found + [n for n in ('com.apple.decmpfs', *mine) if len(n) > 3 and n not in '\n'.join(names) and n.encode() in whole]


def build(u, point, outdir, sizes, mine):
    template = point / u.TEMPLATE
    outdir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.skeleton-', dir=outdir) as td:
        work = Path(td)
        with u.new_volume(work / 'scratch.cdr', '2g') as scratch:
            fill(u, template, scratch)
            with u.new_volume(work / 'seed.cdr', '512m') as seed:  # a second volume: the first still has the blocks of what was removed
                subprocess.run(['ditto', scratch, seed], check=True)
                wrong = check(u, template, seed)
                u.remove_volume_logs(seed)  # last: fseventsd makes its directory again within a moment
        u.set_volume_uuid(work / 'seed.cdr', VOLUME)
        u.packed_ramdisk.pack(work / 'seed.cdr', work / 'base.dbr')
        for gib in sizes:
            made, out = work / f'{gib}.dbr', outdir / f'macos-skeleton-{gib}.dbr'
            subprocess.run([sys.executable, u.ROOT / 'scripts/seed-data-grow.py', '--gib', str(gib), work / 'base.dbr', made], check=True, stdout=sys.stderr)
            wrong += leaks(u, template, made, mine)
            if wrong:
                raise SystemExit('The skeleton is wrong:\n' + '\n'.join(wrong[:40]))
            print(json.dumps(dict(u.packed_ramdisk.inspect(made)[0], file=out.name)), flush=True)
            made.replace(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ('unixnu', 'os', 'outdir'):
        parser.add_argument(name, type=Path)
    parser.add_argument('--gib', type=int, nargs='+', default=[15, 63, 95, 127, 255])
    args = parser.parse_args()
    if os.geteuid() != 0 or any((args.outdir / f'macos-skeleton-{gib}.dbr').exists() for gib in args.gib):
        parser.error('run as root (the directories keep their owners), and not over a seed that exists: it is the identity of the volumes made from it')
    sys.path.insert(0, str(args.unixnu / 'scripts'))
    spec = importlib.util.spec_from_file_location('seed', args.unixnu.resolve() / 'scripts/make-macos-data-seed.py')
    u = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(u)
    people = [name for user in pwd.getpwall() if 500 < user.pw_uid < 10000 for name in (user.pw_name, user.pw_gecos)]
    mine = [str(args.outdir.resolve()), platform.node().split('.')[0], *people]
    with u.os_mount(args.os) if args.os.is_file() else contextlib.nullcontext(args.os) as point:
        build(u, point, args.outdir.resolve(), args.gib, mine)


if __name__ == '__main__':
    main()
