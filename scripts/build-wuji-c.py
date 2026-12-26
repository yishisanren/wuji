#!/usr/bin/env python3
"""build-wuji-c.py SOURCE.c OUTPUT.o|OUTPUT.a [REPLACED...]: compile one C file that includes no header but ours, for the kernel or as a component.

It needs no SDK and no Apple header, so any clang that knows arm64e will do. OUTPUT and the REPLACED files of an earlier build go to the trash
first: a link that takes whatever archive it finds must not find an old one."""
import os
import subprocess
import sys
from pathlib import Path

MAC = sys.platform == 'darwin'
CLANG, AR = (['xcrun', 'clang'], ['xcrun', 'ar', 'rcs']) if MAC else (['clang'], ['llvm-ar', '--format=darwin', 'rcs'])
# The four pointer authentication and branch target options are how Apple builds kexts; the kernel signs and checks kmod_info's start that way.
FLAGS = ['-target', 'arm64e-apple-ios' + os.environ.get('UNIXNU_IOS_VERSION', '27.0'), '-mkernel', '-Os', '-ffreestanding', '-fno-builtin',
         '-fno-common', '-mgeneral-regs-only', '-fptrauth-calls', '-fptrauth-intrinsics', '-fptrauth-function-pointer-type-discrimination',
         '-mbranch-protection=bti', '-Wall', '-Werror',
         '-Wno-incompatible-sysroot']   # xcrun hands over the macOS SDK, which nothing here reads

source, output, *replaced = map(Path, sys.argv[1:])
for old in (output, *replaced):
    if old.exists():
        subprocess.run([*(['/usr/bin/trash'] if MAC else ['gio', 'trash']), str(old)], check=True)
output.parent.mkdir(parents=True, exist_ok=True)
subprocess.run([*CLANG, *FLAGS, '-c', str(source), '-o', str(output.with_suffix('.o'))], check=True)
if output.suffix == '.a':
    subprocess.run([*AR, str(output), str(output.with_suffix('.o'))], check=True)
