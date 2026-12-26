#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Installer library. Only the first addon gets ('setup/account.plist', 0o600, account(...)).
create_disk only initializes a manifest-owned staging file. Never use data-reset to initialize a disk."""
import hashlib, json, os, plistlib, re, struct, uuid, zlib
from pathlib import Path

DIR, PIN, UNPIN = globals().get('INSTALL_PATHS', ('/data/unixnu','/data/local/tmp/pinfile','/data/local/tmp/wuji-unpin'))
DEV = '/dev/block/by-name/userdata'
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


def layout(su, path):
    """Only a manifest-owned pending allocation may be rebuilt."""
    single = f'[ ! -L {DIR} ] && [ -f {path} ] && [ ! -L {path} ] && [ "$(stat -c %h {path})" = 1 ]'
    probe = su(f'{single} && {PIN} rawreadat {path} {DEV} 0 {B} >/dev/null && echo read-ok', check=False)
    if not probe.returncode and probe.stdout.rstrip().endswith(b'read-ok'): return True
    error = probe.stderr + b'\n' + probe.stdout
    incomplete = (b'file is not pinned', b'extent with an unexpected flag', b'not a regular file of whole',
                  b'extents are not contiguous', b'extents do not cover exactly the file', b'no extent list')
    if any(b'pinfile: refused: ' + why in error for why in incomplete): return False
    raise OSError('Cannot verify incomplete allocation')


def reclaim(su, path, ino, target=None):
    cmd = f'[ ! -L {DIR} ] && [ ! -L {Path(path).parent.as_posix()} ] && {UNPIN} {path} {ino}'
    if target:
        cmd += f' && mkdir -m 700 {Path(target).parent.as_posix()} && mv -n {path} {target} && [ ! -e {path} ]'
    if su(cmd+' && sync', check=False, timeout=600).returncode: raise OSError('Cannot truncate or archive file')


def create_disk(seed: Path, outdir: Path, data_gib: int, adb) -> str:
    """Initialize only the checked first staging file. Caller owns allocation and rename."""
    state = json.loads((outdir.parent / 'installed.json').read_bytes())
    if state['ready'] or state['data_gib'] != data_gib or data_gib not in (64, 96, 128, 256):
        raise ValueError('Data disk already installed or wrong size')
    if 'macos-data0' in state['verified'] or not all(n in state['verified'] for n in ('macos-root','macos-vroot')):
        raise ValueError('Data disk already initialized or missing system verification')
    first = f"{DIR}/macos-data0.img.{state['id']}.new"
    info = state['files']['macos-data0']
    if not re.fullmatch('[0-9a-f]{32}',state['id']) or info['file'] != first or info['size'] != BIGGEST * B:
        raise ValueError('Data file not owned by this installation')
    new = window(seed, (data_gib << 18) - SPARE)
    at = SPARE * B - len(new)

    def tablet(cmd, data=b'', check=True):
        return adb('shell', '-T', f"su -c '{cmd}'", input=data, binary=True, timeout=3600, check=check)

    def expect(cmd, phrase, data=b''):
        result = tablet(cmd, data, check=False)
        if result.returncode:
            raise OSError(f'pinfile failed (exit {result.returncode})')
        if phrase not in result.stdout:
            raise OSError(f'pinfile did not confirm {phrase.decode().strip()}')

    live = tablet(f'[ -f {first} ] && [ ! -L {first} ] && [ "$(stat -c %h {first})" = 1 ] && {PIN} extents {first} --json')
    if json.loads(live) != info:
        raise ValueError('Data file moved before initialization')
    read = f'{PIN} rawreadat {first} {DEV} {at} {len(new)} 2>/dev/null'
    expect(f'head -c {SPARE * B} /dev/zero | {PIN} rawwrite {first} {DEV} {SPARE} --yes', f'wrote {SPARE} blocks '.encode())
    if tablet(read) != bytes(len(new)):
        raise OSError('Window header and bitmap did not read back as zeros')
    expect(f'{PIN} rawwriteat {first} {DEV} {at} {hashlib.sha256(bytes(B)).hexdigest()} --yes', b'wrote 4096 bytes ', new[:B])
    if tablet(read) != new:
        raise OSError('Data window verification failed')
    return hashlib.sha256(new).hexdigest()
