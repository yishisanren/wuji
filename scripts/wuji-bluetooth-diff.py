#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Release builder: wuji-bluetooth-diff.py UNIXNU SYSTEM_BLUETOOTHD GPUADDON.BIN OUTPUT.diff
26C5035r, arm64e. The input can also be its lipo -thin arm64e slice."""
import hashlib, runpy, struct, sys
from pathlib import Path

unixnu, system, addon, output = map(Path, sys.argv[1:])
read = runpy.run_path(str(unixnu / 'scripts/addon-add-dir.py'))['read']
target, = [body for name, _, body in read(addon) if name == 'sbin/bluetoothd']
offset, length = 12795904, 12475696  # fat_arch
raw = system.read_bytes()
original = raw if len(raw) == length else raw[offset:offset + length]
source, result = (hashlib.sha256(data).digest() for data in (original, target))
if source.hex() != '82e244d5dcafbc150e820416ac7037debc9def106eae043ee51ed4e2c84e7721' or \
   result.hex() != '1583ec8efe0fcc0fc68eae058f829786a9ac757eb40de2e78fdb84f0938c001a':
    sys.exit('Expected the 26C5035r arm64e slice and the matching Bluetooth addon')
origin, size = 12429477, 28206  # XML and DER entitlements in this verified arm64e slice.
dest = target.index(original[origin:origin + size])
rebuilt = bytearray(original.ljust(len(target), b'\0'))
rebuilt[dest:dest + size] = original[origin:origin + size]
runs = []
for start in range(0, len(target), 4096):
    stop = min(start + 4096, len(target))
    if rebuilt[start:stop] != target[start:stop]:
        for i in range(start, stop):
            if rebuilt[i] != target[i]:
                if not runs or runs[-1][1] != i:
                    runs.append([i, i])
                runs[-1][1] += 1
patch = struct.pack('<8s32s32s7I', b'WUJIBTD2', source, result, offset, length, len(runs), len(target), origin, dest, size)
cursor = len(patch)
patch += b''.join(struct.pack('<II', a, b - a) + target[a:b] for a, b in runs)
windows = {patch[i:i + 64] for i in range(len(patch) - 63)}
if any(raw[i:i + 64] in windows for i in range(len(raw) - 63)):
    sys.exit('Release patch contains a 64-byte sequence from the system program')
for _ in runs:
    at, size = struct.unpack_from('<II', patch, cursor)
    rebuilt[at:at + size] = patch[cursor + 8:cursor + 8 + size]
    cursor += 8 + size
if rebuilt != target:
    sys.exit('Bluetooth reconstruction differs from addon')
with output.open('xb') as stream:
    stream.write(patch)
print(f'{len(runs)} runs, {len(patch)} bytes, reconstruction identical')
