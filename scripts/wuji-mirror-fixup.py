#!/usr/bin/env python3
"""The text fixup a mirrored external display needs (QuartzCore 26C5035r; OPPO-Pad-Mini-macOS-Release, board/opd2515/board.toml: without it the
mirrored picture stands still). A switch of its own, off by default: only for images booted with wuji-dp=2.
usage: wuji-mirror-fixup.py on CACHE     CACHE = dyld_shared_cache_arm64e.03 of that system: compares the original bytes, then adds the entry to board.toml
       wuji-mirror-fixup.py off          takes it out again
       wuji-mirror-fixup.py              the firmware step's preflight: with the entry in board.toml the bytes must match those of
                                         $WUJI_DYLD_CACHE_03, or the build stops; without the entry there is nothing to check"""
import os
from pathlib import Path
import sys
import tomllib

FIXUP = 'dyld_shared_cache_arm64e.03,5dfde50,c332082a,e303162a'      # orr w3, w22, w8, lsl #12 -> mov w3, w22
BOARD = Path(os.environ.get('UNIXNU_DEVICE') or Path(__file__).resolve().parents[1]) / 'board.toml'
text = BOARD.read_text()
_, offset, original, _ = FIXUP.split(',')
entry = f', "{FIXUP}"]\n'


def check(path):
    if not path or not Path(path).is_file():
        sys.exit('mirror fixup: the original bytes cannot be compared without dyld_shared_cache_arm64e.03 (WUJI_DYLD_CACHE_03)')
    with open(path, 'rb') as f:
        f.seek(int(offset, 16))
        found = f.read(len(original) // 2).hex()
    if found != original:
        sys.exit(f'mirror fixup: {path} has {found or "nothing"} at 0x{offset}, not {original}: another system build, not to be patched')


listed = FIXUP in tomllib.loads(text)['os_overrides']['macos-27.3-26C5035r']['payload']['text_fixups']
if sys.argv[1:] == []:
    if listed:
        check(os.environ.get('WUJI_DYLD_CACHE_03'))
elif sys.argv[1] == 'on' and len(sys.argv) == 3:
    check(sys.argv[2])
    if not listed:
        line = next(x for x in text.splitlines(True) if x.startswith('text_fixups = ["dyld_shared_cache_arm64e.03,'))
        BOARD.write_text(text.replace(line, line[:-2] + entry))
elif sys.argv[1:] == ['off']:
    BOARD.write_text(text.replace(entry, ']\n'))
else:
    sys.exit(__doc__)
listed = FIXUP in tomllib.loads(BOARD.read_text())['os_overrides']['macos-27.3-26C5035r']['payload']['text_fixups']
print('mirror fixup:', 'in the image' if listed else 'off')
