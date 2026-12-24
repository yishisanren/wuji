#!/usr/bin/env python3
"""build-wuji-patched.py COMPONENT: rebuild a driver component with wuji's patches (patches/COMPONENT/*.patch), right after component:COMPONENT.

build-arm-driver.py compiles drivers/COMPONENT of the resolved tree, a link to UniXNU's checkout that the tree resolution keeps, and records the
command in compile-command.json next to its archive. Listed after component:COMPONENT in board.toml, this step compiles a patched copy with that same
command and replaces the archive, so UniXNU's checkout stays untouched. AppleKeyStoreState is not in that list: build-wuji-legacy-display-27.py
compiles and links it, and calls this in between.
"""
import json
import shutil
import subprocess
import sys
from pathlib import Path

SOURCES = {'ArmCpu': ('armcpu', 'ArmCpu.cpp'), 'AppleKeyStoreState': ('apple-key-store-state', 'NativeKeyStoreEvents.cpp')}


def main():
    name = sys.argv[1]
    directory, source = SOURCES[name]
    tree = Path.cwd().resolve()
    out = tree / 'build' / directory
    patches = sorted(((tree / 'kits/wuji').resolve().parent / 'patches' / name).glob('*.patch'))
    if not patches:
        sys.exit(f'patches/{name} has no patch')
    command = json.loads((out / 'compile-command.json').read_text())
    original = str(tree / 'drivers' / name / source)
    if original not in command:
        sys.exit(f'build/{directory}/compile-command.json does not compile drivers/{name}/{source}')
    work = tree / 'build' / f'wuji-{directory}'
    if work.exists():
        shutil.rmtree(work)
    shutil.copytree((tree / 'drivers' / name).resolve(), work / 'src', ignore=shutil.ignore_patterns('.git'))
    for patch in patches:
        subprocess.run(['patch', '-p1', '--forward', '--quiet', '-F', '0', '-i', str(patch)], cwd=work / 'src', check=True)
    obj = Path(command[command.index('-o') + 1])
    command = [str(work / 'src' / source) if a == original else a for a in command]
    record = json.loads((tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json')
                        .read_text().strip().rstrip(','))
    result = subprocess.run(command, cwd=record['directory'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    (work / 'compile.log').write_text(result.stdout)
    if result.returncode:
        sys.exit(result.stdout[-3500:])
    archive = out / f'lib{name}.a'
    archive.unlink(missing_ok=True)
    subprocess.run(['xcrun', 'ar', 'rcs', str(archive), str(obj)], check=True)
    print(f'wuji-patched: {name} + {", ".join(p.name for p in patches)} -> {archive}')


if __name__ == '__main__':
    main()
