#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Installer library. Only the first addon gets ('setup/account.plist', 0o600, account(...)).
create_disk writes temporary files only. Never use data-reset to initialize a disk."""
import hashlib, json, os, plistlib, re, struct, uuid, zlib
from pathlib import Path

DIR, PIN, DEV = '/data/unixnu', '/data/local/tmp/pinfile', '/dev/block/by-name/userdata'
B, SPARE, BIGGEST = 4096, 262144, 65536 * 256  # blocks: extra GiB in the window, and pinfile's maximum


def account(name: str, password: str) -> bytes:
    """Same fields as make-macos-data-seed.py:add_user, without storing a password."""
    if not re.fullmatch('[a-z][a-z0-9_-]{0,31}', name) or name in ('root', 'daemon', 'nobody', 'shared'):
        raise ValueError('Invalid or reserved account name')
    if not password or '\0' in password:
        raise ValueError('A nonempty password without NUL is required')
    salt, iterations = os.urandom(32), 50000
    entropy = hashlib.pbkdf2_hmac('sha512', password.encode(), salt, iterations, 128)
    shadow = plistlib.dumps({'SALTED-SHA512-PBKDF2': {'entropy': entropy, 'iterations': iterations, 'salt': salt}},
                            fmt=plistlib.FMT_BINARY)
    return plistlib.dumps({
        'name': [name], 'realname': [name], 'uid': ['501'], 'gid': ['20'], 'home': ['/Users/' + name], 'shell': ['/bin/zsh'],
        'generateduid': [str(uuid.uuid4()).upper()], 'passwd': ['********'], 'authentication_authority': [';ShadowHash;HASHLIST:<SALTED-SHA512-PBKDF2>'],
        'ShadowHashData': [shadow], '_writers_passwd': [name], '_writers_realname': [name], '_writers_hint': [name]},
        fmt=plistlib.FMT_BINARY)


def window(seed, pages):
    """DBRDISK1 and SHNGSEED2 as in SeedDisk.h. The header and empty bitmap follow PersistOverlay.h."""
    if not 32 <= seed.stat().st_size <= 256 << 20:
        raise ValueError('Invalid packed seed size')
    blob = seed.read_bytes()
    magic, version, page, size, count = struct.unpack_from('<8sIIQQ', blob)
    cursor, end = 32 + 16 * count, 0
    if (magic, version, page, size) != (b'DBRDISK1', 1, B, pages * B) or not 0 < count <= 65536 or cursor > len(blob):
        raise ValueError('Invalid packed seed or wrong disk size')
    identity = hashlib.sha256(b'SHNGSEED2' + struct.pack('<Q', size))
    for at, length in struct.iter_unpack('<QQ', blob[32:cursor]):
        if at < end or not length or (at | length) % B or at + length > size or cursor + length > len(blob):
            raise ValueError('Invalid packed seed extent')
        end = at + length
        for index in range(at // B, end // B):
            data = blob[cursor:cursor + B]
            if any(data):
                identity.update(struct.pack('<Q', index) + data)
            cursor += B
    if cursor != len(blob):
        raise ValueError('Trailing packed seed bytes')
    head = struct.pack('<8sIIQ32sI', b'SHNGDATA', 1, 64, pages, identity.digest(), 1)
    return (head + struct.pack('<I', zlib.crc32(head))).ljust(B * (1 + -(-pages // (8 * B))), b'\0')


def create_disk(seed: Path, outdir: Path, data_gib: int, adb) -> list[str]:
    if data_gib not in (64, 96, 128, 256):
        raise ValueError('Select 64, 96, 128 or 256 GiB')
    blocks = data_gib << 18
    new = window(seed, blocks - SPARE)
    at = SPARE * B - len(new)
    sizes = {f'macos-data{i}': min(BIGGEST, blocks - start) for i, start in enumerate(range(0, blocks, BIGGEST))}

    def tablet(cmd, data=b'', check=True):
        return adb('shell', '-T', f"su -c '{cmd}'", input=data, binary=True, timeout=3600, check=check)

    def expect(cmd, phrase, data=b''):
        result = tablet(cmd, data, check=False)
        if result.returncode:
            reason = (result.stderr or result.stdout).decode(errors='replace').strip()
            raise OSError(f'pinfile {cmd.split(PIN)[1].split()[0]} failed: {reason or result.returncode}')
        if phrase not in result.stdout:
            raise OSError(f'pinfile did not confirm {phrase.decode().strip()}')

    def layout(path, size, resume=False):
        single = f'[ -f {path} ] && [ ! -L {path} ] && [ "$(stat -c %h {path})" = 1 ]'
        text = tablet(f'if {single}; then {PIN} extents {path} --json; fi')
        if not text or (info := json.loads(text)).get('file') != path:
            raise ValueError(f'Expected a regular data file without other links: {path}')
        if info['size'] == size * B and info['extents']:
            probe = tablet(f'{PIN} rawreadat {path} {DEV} 0 {B} 2>&1 >/dev/null && echo read-ok', check=False)
            if not probe.returncode and probe.stdout.rstrip().endswith(b'read-ok'):
                return text
            error = (probe.stderr or probe.stdout).decode(errors='replace').strip()
            if not any('pinfile: refused: ' + why in error for why in ('file is not pinned', 'extent with an unexpected flag')):
                raise OSError(f'pinfile rawreadat {path}: {error or "read failed"}')
        else:
            error = f'incomplete file ({info["size"]} bytes, expected {size * B})'
        if not resume:
            raise ValueError(f'{path}: {error}')
        # Keep interrupted allocations recoverable in a private Android trash directory.
        trash = f'{DIR}/.Trash-{uuid.uuid4().hex}'
        tablet(f'for f in {DIR}/macos-data*.img; do [ ! -e "$f" ] && [ ! -L "$f" ] || exit 1; done; '
               f'{single} && mkdir -m 700 {trash} && mv -n {path} {trash}/{Path(path).name} && [ ! -e {path} ]')

    there = set(tablet(f'ls -1 {DIR}').decode().splitlines())
    if any(n.startswith('macos-data') and n.endswith('.img') for n in there):
        raise FileExistsError('A macOS data disk already exists, refusing to overwrite it')
    was = {}
    for name, size in sizes.items():
        if f'{name}.img.new' in there and (text := layout(f'{DIR}/{name}.img.new', size, resume=True)):
            was[name] = json.loads(text)['extents']
    needed = sum(s for n, s in sizes.items() if n not in was) * B
    free, unit = map(int, tablet(f'stat -f -c "%a %S" {DIR}').split())
    if needed and free * unit < needed + (8 << 30):
        raise OSError(f'Need {needed >> 30} GiB plus 8 GiB free for Android; check {DIR}/.Trash-* for interrupted allocations')
    for name, size in sizes.items():
        if name not in was:
            path = f'{DIR}/{name}.img.new'
            expect(f'{PIN} create {path} {size // 256}', b'created ')
            was[name] = json.loads(layout(path, size))['extents']

    first = f'{DIR}/macos-data0.img.new'
    read = f'{PIN} rawreadat {first} {DEV} {at} {len(new)} 2>/dev/null'
    expect(f'head -c {SPARE * B} /dev/zero | {PIN} rawwrite {first} {DEV} {SPARE} --yes', f'wrote {SPARE} blocks '.encode())
    if tablet(read) != bytes(len(new)):
        raise OSError('Window header and bitmap did not read back as zeros')
    expect(f'{PIN} rawwriteat {first} {DEV} {at} {hashlib.sha256(bytes(B)).hexdigest()} --yes', b'wrote 4096 bytes ', new[:B])
    if tablet(read) != new:
        raise OSError('Data window verification failed')
    outdir.mkdir(parents=True, exist_ok=True)
    for name in reversed(sizes):  # data0 last
        path = f'{DIR}/{name}.img'
        tablet(f'sync && [ ! -e {path} ] && mv -n {path}.new {path} && [ ! -e {path}.new ] && sync')
        text = layout(path, sizes[name])
        if json.loads(text)['extents'] != was[name]:
            raise OSError(f'{name}.img moved during rename')
        (outdir / f'{name}.json').write_bytes(text)
    return list(sizes)
