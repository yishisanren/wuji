#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Release builder: wuji-bluetooth-diff.py UNIXNU SYSTEM_BLUETOOTHD GPUADDON.BIN OUTPUT.diff
26C5035r, arm64e. The input can also be its lipo -thin arm64e slice."""
import hashlib, runpy, struct, sys
from pathlib import Path

unixnu, system, addon, output = map(Path, sys.argv[1:])
read = runpy.run_path(str(unixnu / 'scripts/addon-add-dir.py'))['read']
target, = [body for name, _, body in read(addon) if name == 'sbin/bluetoothd']
offset, length, signature = 12795904, 12475696, 12404768  # fat_arch and LC_CODE_SIGNATURE
original = system.read_bytes()
if len(original) != length:
    original = original[offset:offset + length]
source, result = (hashlib.sha256(data).digest() for data in (original, target))
if source.hex() != '82e244d5dcafbc150e820416ac7037debc9def106eae043ee51ed4e2c84e7721' or \
   result.hex() != '1583ec8efe0fcc0fc68eae058f829786a9ac757eb40de2e78fdb84f0938c001a':
    sys.exit('Expected the 26C5035r arm64e slice and the matching Bluetooth addon')
runs = []
for start in range(0, signature, 4096):
    stop = min(start + 4096, signature)
    if original[start:stop] != target[start:stop]:
        for i in range(start, stop):
            if original[i] != target[i]:
                if not runs or runs[-1][1] != i:
                    runs.append([i, i])
                runs[-1][1] += 1
patch = struct.pack('<8s32s32sIIII', b'WUJIBTD1', source, result, offset, length, len(runs), len(target) - signature)
patch += b''.join(struct.pack('<II', a, b - a) + target[a:b] for a, b in runs)
patch += struct.pack('<I', signature) + target[signature:]
rebuilt, cursor = bytearray(original), 88
for _ in runs:
    at, size = struct.unpack_from('<II', patch, cursor)
    rebuilt[at:at + size] = patch[cursor + 8:cursor + 8 + size]
    cursor += 8 + size
rebuilt[struct.unpack_from('<I', patch, cursor)[0]:] = patch[cursor + 4:]
if rebuilt != target:
    sys.exit('Bluetooth reconstruction differs from addon')
with output.open('xb') as stream:
    stream.write(patch)
print(f'{len(runs)} runs, {len(patch)} bytes, reconstruction identical')
