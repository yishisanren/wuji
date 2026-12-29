#!/usr/bin/env python3
"""Host check of our components: package/WujiComponent.h, the two sides of each (WujiBtComponent, WujiVideoComponent, WujiWifiComponent), the
kernel's callers and the build script.

usage: check-wuji-component-sides-host.py QCA_BLUETOOTH ATH12K_WIFI ARM_SMMU_4K WORK [--fast] [--case REGEX] [--mutate]
       (ATH12K_WIFI: the module with out/wuji-src, as build-ath12k-wifi.py leaves it; ARM_SMMU_4K: UniXNU's kits/ArmSmmu4K; WORK: a directory for the
       objects, not /tmp; llvm-ar, clang and binutils' objcopy are needed)

Runs the Bluetooth, the video and the Wi-Fi part of build-wuji-legacy-display-27.py itself, for macOS and for iPadOS, with the local clang for arm64e. Then the
kernel's side, the component and wuji_bt_early/wuji_bt_start as they stand in WujiBt.cpp run here against QcaBluetooth's model of the controller, and
kern.wuji_video and kern.vt_paravirt as they stand in WujiVideo.c against a decoder that notes what it is asked, and
what the kernel does with the Wi-Fi (its boot arguments, AWDL's, the sleep, the counters) against a module that does the same, with address and undefined behaviour
checks or, with --fast, optimized without them: each state of the component times each event. --mutate breaks one place at a time and expects the case
named with it to fail. Under a minute; --mutate two, two processes; --case takes a part of either."""
import argparse
import builtins
import hashlib
import json
import multiprocessing
import os
import re
import shlex
import shutil
import struct
import subprocess
import sys
import types
from collections import Counter
from pathlib import Path

parser = argparse.ArgumentParser(usage=__doc__)
parser.add_argument('qca', type=lambda a: Path(a).resolve())
parser.add_argument('wifi', type=lambda a: Path(a).resolve())
parser.add_argument('smmu', type=lambda a: Path(a).resolve())
parser.add_argument('work', type=lambda a: Path(a).resolve())
parser.add_argument('--fast', action='store_true')
parser.add_argument('--case', default='')
parser.add_argument('--mutate', action='store_true')
OPTIONS = parser.parse_args()
REPO, WORK = Path(__file__).resolve().parents[1], OPTIONS.work / ('fast' if OPTIONS.fast else 'full')
GPL = ['btqca.o', 'qbt_core.o', 'qbt_linux.o']
SOURCES = ['package/WujiComponent.h', 'package/WujiBtComponent.h', 'package/WujiBtComponent.c', 'package/WujiBt.h', 'package/WujiBt.cpp', 'package/WujiLog.h',
           'package/LegacyDisplayProbe.cpp', 'components/WujiKext.h', 'components/bluetooth/WujiBtKext.c', 'components/exports.txt',
           'components/include/sys/errno.h', 'components/include/sys/systm.h',
           'patches/QcaBluetooth/0001-qbt-board-variant-peach.patch', 'scripts/build-wuji-legacy-display-27.py', 'scripts/build-wuji-c.py',
           *(f'package/{n}' for n in ('WujiVideoComponent.h', 'WujiVideoComponent.c', 'WujiKernel.h', 'WujiAudio.h', 'WujiVideo.h', 'WujiVideo.c', 'WujiVideoCore.h', 'WujiVideoMedia.h',
                                      'WujiVideoMedia.c', 'WujiVideoDecode.c', 'WujiVt.h', 'WujiVtHost.cpp', 'WujiVtParavirt.cpp', 'WujiVtWire.h')), 'components/video/WujiVideoKext.c',
           *(str(p.relative_to(REPO)) for p in sorted((REPO / 'package/qcom_iris').rglob('*.[ch]'))),
           *(f'package/{n}' for n in ('WujiWifiComponent.h', 'WujiWifiComponent.c', 'WujiWifi.h', 'WujiWifi.c', 'WujiWifiPcieData.h', 'WujiWifiProbe.cpp', 'WujiWifiPark.h', 'WifiNet.cpp', 'WifiAwdl.cpp',
                                      'WujiMemory.h', 'WujiMemory.c', 'WujiWcnPower.h', 'QcomRpmh.h', 'Sm8850Platform/Sm8850Rpmh.h', 'Sm8850Platform/Sm8850GeniUart.h', 'BootLog.c', 'BootDiagExport.c',
                                      'ShengEthernet.cpp', 'WujiSourceDefaults.c')), 'components/wifi/WujiWifiKext.c', 'patches/Ath12kWifi/series', 'scripts/build-ath12k-wifi.py',
           *(str(p.relative_to(REPO)) for p in sorted(REPO.glob('package/WujiDeep*'))), 'components/sleep/WujiDeepKext.c', 'package/WujiSleep.cpp', 'package/WujiSleep.h', 'package/QcomSmem.c', 'package/QcomSmem.h',
           'package/QcomRpmh.c', 'package/Sm8850Platform/Sm8850RpmhSleep.h', 'package/WujiMemory.h', 'package/WujiGpu.c', 'package/WujiGpuPerf.c']
GPL_VIDEO = ['IrisBuffers.o', 'IrisHfi.o', 'IrisSession.o', 'WujiVideoDecode.o', 'WujiVideoMedia.o', 'iris_vpu_buffer.o']
HERE = ['qbt_core.c', 'qbt_linux.c', 'btqca.c', 'WujiBtComponent.c', 'WujiBtKext.c', 'WujiVideoComponent.c', 'WujiVideoKext.c', 'WujiWifiComponent.c', 'WujiWifiKext.c', 'WujiWifi.c', 'WujiDeepComponent.c', *(f'{n[:-2]}.c' for n in GPL_VIDEO)]   # no header of XNU but those below
HEADERS = {   # what the sources take from XNU, for the arm64e objects; on the host only the first
    'IOKit/IOLib.h': '#pragma once\n#include <stdarg.h>\n#ifdef __cplusplus\nextern "C"\n#endif\nvoid IOLogv(const char *, va_list);\n',
    'string.h': '#pragma once\n#include <stddef.h>\nvoid *memcpy(void *, const void *, size_t); void *memset(void *, int, size_t); void *memmove(void *, const void *, size_t);\n'
                'int memcmp(const void *, const void *, size_t); size_t strlen(const char *); int strcmp(const char *, const char *);\n'
                'char *strchr(const char *, int); char *strrchr(const char *, int);\n',
    'sys/systm.h': '#pragma once\n#include <stdarg.h>\n#include <string.h>\nint snprintf(char *, size_t, const char *, ...); int vsnprintf(char *, size_t, const char *, va_list);\n',
    'sys/errno.h': '#pragma once\n' + ''.join(f'#define {n} {v}\n' for n, v in dict(EPERM=1, ENOENT=2, EIO=5, ENXIO=6, ENOMEM=12, EFAULT=14, EBUSY=16, ENODEV=19, EINVAL=22, EFBIG=27, ENOSPC=28, ERANGE=34,
        EAGAIN=35, EALREADY=37, EMSGSIZE=40, ENOTSUP=45, ENETDOWN=50, ENOBUFS=55, ETIMEDOUT=60, ECANCELED=89, EILSEQ=92, EBADMSG=94, ENODATA=96, EPROTO=100, EOPNOTSUPP=102).items())}


def tree(changes):
    """The device repository's files that matter here, with the changes made."""
    top = WORK / ('tree' + (hashlib.sha256(repr(changes).encode()).hexdigest()[:8] if changes else ''))
    top.mkdir(parents=True, exist_ok=True)
    for name in SOURCES:
        text = (REPO / name).read_text()
        for path, old, new in changes:
            if path == name:
                if text.count(old) != 1:
                    raise SystemExit(f'{name} has {text.count(old)} times: {old}')
                text = text.replace(old, new)
        write(top / name, text)
    for name, text in HEADERS.items():
        for at in ('kernel', 'host')[:2 if name == 'IOKit/IOLib.h' else 1]:
            write(top / at / name, text)
    write(top / 'empty.c', '')
    return top


def write(path, text):   # not when it is there already: the other process may be reading it
    if not path.exists() or path.read_text() != text:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)


def between(text, begin, end):
    at = text.index(begin)
    return text[at:text.index(end, at)]


def build(top, macos, name, video=None, wifi=False, sleep=False):
    """The Bluetooth part of the build script, or with video, which is WUJI_VIDEO on its command line, the video part, or the Wi-Fi's, or the deep sleep's; with stand-ins for its compile helpers and for ar."""
    script, options = ((top / 'scripts' / n).read_text() for n in ('build-wuji-legacy-display-27.py', 'build-wuji-c.py'))
    root = top / name
    (root / 'kits').mkdir(parents=True, exist_ok=True)
    if not (root / 'kits/wuji').exists():
        (root / 'kits/wuji').symlink_to(top / 'package')
    out, compiled = root / 'out', {}
    (out / 'qca-bluetooth').mkdir(parents=True, exist_ok=True)
    flags = eval(between(options, "['-target'", '\n\n').split(']   #')[0] + ']', {'os': os})

    def compile_c(src, dst, recipe='', extra=(), cc_only=True):
        extra = [str(x) for x in extra]
        if Path(dst) != Path('/dev/null'):
            compiled[Path(dst)] = Path(src), extra
        if Path(src).name not in HERE:   # needs XNU's headers
            if '-MD' in extra:   # which it opens can be said without them
                extra = [*extra[:extra.index('-E' if '-E' in extra else '-MD')], '-M', '-MG', '-Wno-unused-command-line-argument']
            else:
                src = top / 'empty.c'
        return subprocess.check_output(['clang', *flags, '-DKERNEL', '-DCONFIG_SLEEP=1', '-DHIBERNATION=0', f'-DXNU_TARGET_OS_OSX={macos:d}', '-I', str(top / 'kernel'), '-I', str(root / 'kits/wuji'),
                                        *(['-I', str(root / 'kits/ArmSmmu4K')] if cc_only else []), *extra, '-c', str(src), '-o', '-' if '-MG' in extra else str(dst)])

    def run(cmd, **kw):
        cmd = [str(x) for x in cmd]
        if cmd == ['xcrun', '-f', 'clang']:
            return shutil.which('clang')
        if '-mkernel' in cmd and cmd[-1] != '/dev/null':   # compile_kext()
            compiled[Path(cmd[-1])] = Path(cmd[-3]), cmd[2:-6]
        return subprocess.check_output(cmd, **kw)

    def require(value, why):
        if not value:
            raise SystemExit(why)
    space = dict(__file__=str(top / 'scripts/build-wuji-legacy-display-27.py'), ROOT=root, OUT=out, MACOS=macos, Path=Path, os=os, sys=sys, re=re, struct=struct, shutil=shutil, hashlib=hashlib, compile_c=compile_c, run=run, require=require, json=json, shlex=shlex, TRIPLE=flags[1],
                 llvm=Path('/usr/bin'), compile_cpp=lambda src, dst, extra=(): compile_c(src, dst, '', extra, False), input_objects=[], print=lambda *_: None, sha=lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest())
    os.environ['QCA_BLUETOOTH_DIR'] = str(OPTIONS.qca)
    if wifi or sleep:
        for header in OPTIONS.smmu.glob('*.h'):
            write(root / 'kits/ArmSmmu4K' / header.name, header.read_text())
    if sleep:
        space.update(GPU_OUT=out, gpu_objects=[])
        exec('if 1:\n' + between(script, '    gpu_flags = (', '    # display120'), space)
        compiled.clear()
        exec(between(script, "WUJI_DEVICE = (ROOT / 'kits/wuji')", '\n# wuji sensors') + '\nif 1:\n' +
             between(script, '    sleep_flags = [', '    data_const_strings(OUT / \'WujiSleep.o\')') +
             between(script, '    deep_sources = [', "\narchive = OUT / 'libNative"), space)
        return types.SimpleNamespace(**{k: space.get(k) for k in ('input_objects', 'bt_src', 'components', 'gpu_deps', 'check_gpu_port')}, compiled=compiled, out=out, root=root)
    if wifi:
        for header in (OPTIONS.wifi / 'out/wuji-src/include').glob('*.h'):   # the module as it comes; its script lays the patched ones out
            write(root / 'module/include' / header.name, header.read_text() + MORE.replace('more', header.stem))
        os.environ['ATH12K_WIFI_DIR'] = str(root / 'module')
        space.update(subprocess=types.SimpleNamespace(check_output=lambda cmd, text: module(top, root, flags, *cmd[1:])))
        exec(between(script, "WUJI_DEVICE = (ROOT / 'kits/wuji')", '\n# wuji sensors') + '\ngpl_source = lambda *_: None\n' + between(script, "\nDEVICE = Path(os.environ.get('UNIXNU_DEVICE')", "\n# The audio service iOS's"), space)
        return types.SimpleNamespace(**{k: space.get(k) for k in ('input_objects', 'bt_src', 'data_const_strings', 'components')}, compiled=compiled, out=out, root=root)
    os.environ['WUJI_VIDEO'] = video or ''
    exec(between(script, "WUJI_DEVICE = (ROOT / 'kits/wuji')", '\n# wuji sensors') + (between(script, 'qbt_flags = [', "# UniXNU-sheng's touch core") if video is None else
                                                                                   between(script, '\nVIDEO = ', '\nqbt_flags = [')), space)
    return types.SimpleNamespace(**{k: space.get(k) for k in ('input_objects', 'bt_src', 'data_const_strings', 'components')}, compiled=compiled, out=out, root=root)


CASES = {}


def case(name, *cells):
    def add(function):
        CASES[name] = cells, function
    return add


# ---- the build

def members_own(b, member, linked):
    """What is wrong with a component's object. It has its own options, so not the code of the one that a kernel has linked in, but its names; and no path of this computer."""
    names = [subprocess.check_output(['llvm-nm', '-j', '--extern-only', '--defined-only', o], text=True) for o in (member, linked)]
    if names[0] != names[1]:
        yield f'{member.name} gives {names[0].split()} and not {names[1].split()}'
    if str(WORK).encode() in member.read_bytes() or str(REPO).encode() in member.read_bytes():
        yield f'{member.name} names a directory of this computer'
    if member.name == 'btqca.o':   # it has literals
        moved = member.with_name('moved.o')
        moved.write_bytes(member.read_bytes())
        b.data_const_strings(moved)
        if moved.read_bytes() == member.read_bytes():
            yield f'{member.name} has its literals moved in the archive'


@case('macOS build', ('构建', 'macOS'))
def _(top):
    b, other = build(top, True, 'macos'), build(top, False, 'before')
    linked = sorted(p.name for p in b.input_objects)
    if set(linked) & set(GPL) or not {'WujiBtComponent.o', 'qbt_tty.o', 'WujiBt.o'} <= set(linked):
        return f'the kernel gets {linked}'
    for p in b.input_objects:   # whatever goes into the kernel is not under the GPL
        source, _ = b.compiled[p]
        here = REPO / 'package' / source.relative_to(b.root / 'kits/wuji') if source.is_relative_to(b.root / 'kits/wuji') else source
        line = here.read_text().split('\n', 1)[0]
        if not re.search(r'SPDX-License-Identifier: BSD-2-Clause-Patent\b', line):
            return f'{source.name} in the kernel: {line}'
    folder = b.out / 'members'
    folder.mkdir(exist_ok=True)
    members = subprocess.check_output(['llvm-ar', 't', b.bt_src / 'out/WujiBluetooth.a'], text=True).split()
    subprocess.run(['llvm-ar', 'x', b.bt_src / 'out/WujiBluetooth.a'], cwd=folder, check=True)
    if sorted(members) != sorted(['WujiBtKext.o', *GPL]):
        return f'the archive has {members}'
    wrong = [w for name in GPL for w in members_own(b, folder / name, other.out / f'qca-bluetooth/{name}')]
    if wrong:
        return wrong[0]
    names = lambda option: {line.split()[-1] for m in members for line in subprocess.check_output(['llvm-nm', option, folder / m], text=True).splitlines() if line.strip()}
    public = {w for line in (top / 'components/exports.txt').read_text().splitlines() for w in line.split('#')[0].split()}
    missing = names('--undefined-only') - names('--defined-only') - public
    if missing:
        return f'not in exports.txt: {missing}'
    hashes = {p.name: [x for x in extra if x.startswith('-DWUJI_BT_INTERFACE=')] for p, (_, extra) in b.compiled.items() if 'Component' in p.name or 'Kext' in p.name}
    if len(hashes) != 2 or len({tuple(h) for h in hashes.values()}) != 1 or not re.fullmatch(r'-DWUJI_BT_INTERFACE=0x[0-9a-f]{16}ull', hashes['WujiBtKext.o'][0]):
        return f'the two sides have {hashes}'


@case('iPadOS build', ('构建', 'iPadOS'))
def _(top):
    b = build(top, False, 'ipados')
    linked = [p.name for p in b.input_objects]
    if linked != ['qbt_core.o', 'qbt_linux.o', 'qbt_transport.o', 'btqca.o', 'Sm8850GeniUart.o', 'Sm8850Gcc.o', 'WujiBtCore.o', 'QcaBtFirmware.o', 'WujiBt.o'] or list(b.bt_src.glob('out/*.a')):
        return f'the kernel gets {linked}'


@case('sleep build', ('构建，深睡组件', 'macOS'))
def _(top):
    b = build(top, True, 'sleep', sleep=True)
    if [p.name for p in b.input_objects] != ['WujiDeepComponent.o']:
        return f'the kernel gets {[p.name for p in b.input_objects]}'
    archive, folder = b.bt_src / 'out/WujiSleep.a', b.out / 'members'
    if b.components != {'sleep': hashlib.sha256(archive.read_bytes()).hexdigest()}:
        return f'the report has {b.components}'
    folder.mkdir(exist_ok=True)
    members = subprocess.check_output(['llvm-ar', 't', archive], text=True).split()
    subprocess.run(['llvm-ar', 'x', archive], cwd=folder, check=True)
    devices = sorted(p.stem + '.o' for p in REPO.glob('package/WujiDeep*.c') if p.stem != 'WujiDeepComponent')
    if sorted(members) != sorted(['WujiDeepKext.o', 'WujiDeep.o', 'QcomSmem.o', *devices]):
        return f'the archive has {members}'
    for source in [b.compiled[p][0] for p in b.compiled if p.stem not in ('WujiDeepKext', 'WujiSleep')]:
        if not re.search(r'SPDX-License-Identifier: BSD-2-Clause-Patent\b', (REPO / 'package' / source.name).read_text().split('\n', 1)[0]):
            return f'{source.name}: licence'
    names = lambda option: {line.split()[-1] for m in members for line in subprocess.check_output(['llvm-nm', option, folder / m], text=True).splitlines() if line.strip()}
    public = {w for line in (top / 'components/exports.txt').read_text().splitlines() for w in line.split('#')[0].split()}
    if missing := names('--undefined-only') - names('--defined-only') - public:
        return f'not in exports.txt: {missing}'
    imports = {'_wuji_gpu_gate_v2', '_wuji_gpu_view_v2', '_wuji_gpu_irq_v2', '_wuji_gpu_lock_v2', '_ArmSmmu4KInvalidateAllOwnedContext'}
    if missing := imports - (names('--undefined-only') - names('--defined-only')):
        return f'GPU imports stripped or defined in the component: {missing}'
    providers = [top / 'package/WujiGpu.c', top / 'package/WujiGpuPerf.c', OPTIONS.smmu / 'ArmSmmu4KProgram.c']
    if missing := imports - {f'_{s}' for p in providers for s in gives(p, ['-DXNU_TARGET_OS_OSX=1'])}:
        return f'kernel definitions missing: {missing}'
    if str(b.root / 'kits/ArmSmmu4K') not in b.compiled[b.out / 'WujiSleep.o'][1]:
        return 'WujiSleep.cpp: no kit path'
    if len(set(hashes(b, ('WujiDeepComponent.o', 'WujiDeepKext.o')))) != 1:
        return 'the two sides differ'


@case('sleep: GPU port', ('构建，深睡组件', 'GPU'))
def _(top):
    own = copy(top, 'gpu-port')
    b = build(own, True, 'same', sleep=True)
    port = own / 'package/WujiDeepGpuPort.h'
    original = port.read_text()
    # Another file with identical bytes, then another version at the original path.
    shadow = own / 'other' / port.name
    write(shadow, original)
    for source, deps in b.gpu_deps.items():
        for name in (port.name, 'ArmSmmu4KProgram.h', 'ArmSmmu4KContext.h', 'ArmSmmu4K.h'):
            try:
                b.check_gpu_port(source, deps.replace(name.encode(), b'missing.h'))
            except SystemExit:
                continue
            return f'{source.name}: accepted missing {name}'
        try:
            b.check_gpu_port(source, deps.replace(b'kits/wuji/WujiDeepGpuPort.h', b'../other/WujiDeepGpuPort.h'))
        except SystemExit:
            continue
        return f'{source.name}: accepted a different path'
    tag, = hashes(b, ('WujiDeepComponent.o',))
    tags = [tag]
    for label, old, new in (('bit', 'WUJI_GPU_HELD = 1u << 3', 'WUJI_GPU_HELD = 1u << 10'),
                            ('prototype', 'uint32_t action', 'uint64_t action'),
                            ('offset', 'state, flags, seq', 'flags, state, seq')):
        changed = original.replace(old, new)
        if label == 'offset':  # A consistent new layout. A stale assertion must fail separately.
            changed = changed.replace('view, state, 8', 'view, state, 12').replace('view, flags, 12', 'view, flags, 8')
        port.write_text(changed)
        for source, deps in b.gpu_deps.items():
            try:
                b.check_gpu_port(source, deps)
            except SystemExit:
                continue
            return f'{source.name}: accepted a changed {label}'
        other = build(own, True, label, sleep=True)
        tags.extend(hashes(other, ('WujiDeepComponent.o',)))
    if len(set(tags)) != 4:
        return 'a changed bit, prototype or field offset did not change the deep interface'
    port.write_text(original)
    # Exercise the kernel's real register function with each mismatched tag and each new size slot.
    write(b.out / 'register.c', r'''
#include <assert.h>
#include "WujiDeepComponent.c"
void IOLogv(const char *format, va_list ap) {(void)format; (void)ap;}
int main(void) {
    struct wuji_deep_table offer = {WUJI_DEEP_INTERFACE, {WUJI_DEEP_STRUCTURES(WUJI_SIZE)}};
    const uint64_t wrong[] = {@tags@};
    for (unsigned i = 0; i < 3; ++i) {
        offer.interface = wrong[i];
        assert(wuji_deep_register(&offer) && !wuji_deep_there());
    }
    offer.interface = WUJI_DEEP_INTERFACE;
    assert(offer.sizes[2] == sizeof(struct wuji_gpu_view_v2) && offer.sizes[3] == sizeof(struct wuji_gpu_resume_v2));
    for (unsigned i = 2; i < 4; ++i) {
        offer.sizes[i]++;
        assert(wuji_deep_register(&offer) && !wuji_deep_there());
        offer.sizes[i]--;
    }
    assert(!wuji_deep_register(&offer) && wuji_deep_there());
}
'''.replace('@tags@', ', '.join(t.split('=')[1] for t in tags[1:])))
    subprocess.run(['clang', '-Werror', '-std=gnu11', tag, '-I', top / 'host', '-I', own / 'package', '-I', OPTIONS.smmu,
                    b.out / 'register.c', '-o', b.out / 'register'], check=True)
    subprocess.run([b.out / 'register'], check=True)


def hashes(b, names=('WujiBtComponent.o', 'WujiBtKext.o')):
    return [next(x for x in next(v for k, v in b.compiled.items() if k.name == name)[1] if 'INTERFACE' in x) for name in names]


MORE = '\nstruct wuji_more {int more;};\n'   # what another version of a header has
FLAGS, CPP = "    recipe = 'bsd/DEVELOPMENT/wuji_ufs.o.json'\n", "compile_cpp, ROOT / 'kits/wuji/WujiBt.cpp', ['-I', "
SHADOWS = {   # where else a compiler finds a header of ours: that part of the build script changed, and where, and who has other headers than the component's side. The build stops
    "beside the component's source": ('', '', 'components/bluetooth/WujiBtComponent.h', 'WujiBtComponent.c'),
    'joined -I': (FLAGS, FLAGS + "    flags = [f'-I{WUJI_DEVICE}/other', *flags]\n", 'other/qbt.h', 'WujiBtComponent.c'),
    '-iquote': (FLAGS, FLAGS + "    flags = ['-iquote', str(WUJI_DEVICE / 'other'), *flags]\n", 'other/qbt.h', 'WujiBtComponent.c'),
    'kits/ArmSmmu4K before qbt': ('', '', 'macos/kits/ArmSmmu4K/qbt.h', 'WujiBt.cpp'),
    "WujiBt.cpp's path": (CPP, CPP.replace("['-I', ", "['-I', str(WUJI_DEVICE / 'other'), '-I', "), 'other/qbt.h', 'WujiBt.cpp'),
}


def copy(top, name):
    own = top / name
    for part in ('package', 'components', 'patches', 'scripts', 'kernel'):   # headers are changed below
        shutil.copytree(top / part, own / part, dirs_exist_ok=True)
    write(own / 'empty.c', '')
    return own


for _at, _shadow in SHADOWS.items():
    @case(f'other header: {_at}', ('构建，两边头文件不同', _at))
    def _(top, at=_at, shadow=_shadow):
        """The compiler takes another header there; so must the hash."""
        old, new, path, other = shadow
        own = copy(top, 'shadow-' + re.sub(r'\W+', '-', at))
        for left in (own / 'macos/kits/ArmSmmu4K/qbt.h', own / 'components/bluetooth/WujiBtComponent.h'):   # an earlier run's
            if left.exists():
                left.rename(left.with_suffix('.old'))
        plain = build(own, True, 'macos')
        script = own / 'scripts/build-wuji-legacy-display-27.py'
        text = script.read_text()
        if text.count(old) != 1 and old:
            return f'the build script has {text.count(old)} times {old}'
        text = text.replace(old, new) if old else text
        script.write_text(text)
        real = plain.bt_src / 'include/qbt.h' if path.endswith('qbt.h') else own / 'package/WujiBtComponent.h'
        write(own / path, real.read_text().replace('#define QBT_H\n', '#define QBT_H' + MORE).replace('#include "qbt.h"\n', '#include "qbt.h"' + MORE))
        try:
            build(own, True, 'macos')
        except SystemExit as stop:
            return None if str(stop) == f'{other} is compiled with other headers than WujiBtKext.c' else f'stops: {stop}'
        return 'the build goes on'


for _name, _block, _how, _shims in (('bluetooth', 'Bt', {}, lambda b: [b.bt_src / 'shim']), ('video', 'Video', {'video': ''}, lambda b: [b.root / 'kits/wuji/qcom_iris/shim']),
                                    ('wifi', 'Wifi', {'wifi': True}, lambda b: [b.root / 'module/shim' / n for n in ('', 'libc', 'include')])):
    @case(f'{_name}: stand-ins', ('构建，组件的 shim 里有同名的头', {'bluetooth': '蓝牙', 'video': '视频', 'wifi': 'Wi-Fi'}[_name]))
    def _(top, name=_name, block=_block, how=_how, shims=_shims):
        """Headers named as the kernel's are among the component's own. Its side takes them; no source of ours that goes into the kernel does, though its options come first here."""
        own = copy(top, f'stand-ins-{name}')
        b = build(own, True, 'macos', **how)
        folders = [f.resolve() for f in (*shims(b), own / 'components')]
        for folder in folders:
            for header in ('string.h', 'sys/errno.h', 'WujiLog.h'):
                write(folder / header, '\n')

        def taken(obj):
            source, extra = b.compiled[obj.with_name(obj.name.replace('.late.', '.'))]
            if b.bt_src in source.parents or not source.exists():   # QcaBluetooth's own; not in this tree
                return []
            opened = subprocess.check_output(['clang', '-target', 'arm64e-apple-macosx27.0', '-M', '-MG', '-DKERNEL', '-DXNU_TARGET_OS_OSX=1', *extra,
                                              *(f'-I{d}' for d in (own / 'kernel', b.root / 'kits/wuji', b.root / 'kits/ArmSmmu4K')), source], text=True).replace('\\\n', ' ').split()[1:]
            return [p for p in opened if {*folders} & {*Path(p).resolve().parents}]
        wrong = {p.name: taken(p) for p in b.input_objects if taken(p)}
        if wrong or not taken(b.bt_src / f'out/Wuji{block}Kext.o') or b.out / f'Wuji{block}Component.o' not in b.input_objects:
            return f"the kernel's side takes {wrong}, the component's {taken(b.bt_src / f'out/Wuji{block}Kext.o')}"
        if b.components != {name: hashlib.sha256((b.bt_src / f'out/Wuji{name.title()}.a').read_bytes()).hexdigest()}:
            return f'the report has {b.components}'


@case('source table', ('构建', '源码表'))
def _(top):
    """The report has every source of the components and the shared headers, whatever the build's options are: the kernel is not linked with an archive that is older."""
    script = (top / 'scripts/build-wuji-legacy-display-27.py').read_text()

    class Other(dict):   # what else the table names
        def __missing__(self, name):
            if name in known or hasattr(builtins, name):
                raise KeyError(name)
            return Path('/nowhere')
    shared = {f'/root/kits/wuji/{n}' for n in ('WujiComponent.h', 'WujiBtComponent.h', 'WujiVideoComponent.h', 'WujiVideoMedia.h', 'WujiWifiComponent.h', 'WujiKernel.h', 'WujiMemory.h')}
    own = {'/device/components/WujiKext.h', *(f'/device/components/{n}/Wuji{b}Kext.c' for n, b in (('bluetooth', 'Bt'), ('video', 'Video'), ('wifi', 'Wifi'), ('sleep', 'Deep')))}
    for macos in (False, True):
        known, names = dict(ROOT=Path('/root'), WUJI_DEVICE=Path('/device'), MACOS=macos, BUILD='', Path=Path, __file__='/nowhere/x'), Other(video_sources=[], deep_sources=[], gpu_headers=[])
        exec('sources = [' + between(script, '\nsources = [', "\n(OUT / 'build-report.json')").split('sources = [', 1)[1], known, names)
        table = {str(p) for p in names['sources']}
        if not shared <= table or own & table != (own if macos else set()):
            return f'macOS {macos}: without {(shared | own) - table}'
        gone = [p for p in table for at, real in (('/root/kits/wuji/', 'package/'), ('/device/', '')) if p.startswith(at) and not (REPO / (real + p[len(at):])).exists()]
        if gone:
            return f'no such files: {gone}'
    if 'component_sha256=components,' not in between(script, "(OUT / 'build-report.json')", ", indent=2)"):
        return "the archives' hashes are not in the report"


@case('interface hash', ('构建', 'macOS'))
def _(top):
    """A change in any shared header, or in one that it includes, changes the hash; one in a header that is not shared does not."""
    own = copy(top, 'hash')
    first = hashes(build(own, True, 'macos'))
    if first[0] != first[1]:
        return f'{first}'
    seen = {}
    script, beside = own / 'scripts/build-wuji-legacy-display-27.py', own / 'package/WujiBtMore.h'
    for name in ('WujiComponent.h', 'WujiBtComponent.h', 'WujiKext.h', 'WujiBtMore.h', 'WujiBtMore.h again'):
        path = own / ('components' if name == 'WujiKext.h' else 'package') / ('WujiBtComponent.h' if name.startswith('WujiBtMore.h') else name)
        text = path.read_text()
        if name.startswith('WujiBtMore.h'):
            path.write_text(text.replace('#include "qbt.h"', '#include "qbt.h"\n#include "WujiBtMore.h"'))
            beside.write_text('#pragma once\nstruct wuji_bt_more {int  more;};\n' if name == 'WujiBtMore.h' else '#pragma once\nstruct wuji_bt_more {long more;};\n')
        else:
            path.write_text(text.replace('#pragma once', '#pragma once' + MORE) if '#pragma once' in text else text.replace('#ifdef __cplusplus', MORE + '#ifdef __cplusplus') if name == 'WujiComponent.h' else text + MORE)
        pair = hashes(build(own, True, 'macos'))
        path.write_text(text)
        if pair[0] != pair[1]:
            return f'{name}: {pair}'
        seen[name] = pair[0]
    if seen.pop('WujiKext.h') != first[0]:
        return 'WujiKext.h is not shared, and changes the hash'
    if first[0] in seen.values() or len(set(seen.values())) != 4:
        return f'{first[0]}: {seen}'


for _name, _line, _said in (('a macro of the build', '#if WUJI_BT_FAST\n#endif\n', 'depends on a macro'), ('ifdef', '# ifdef XNU_KERNEL_PRIVATE\n#endif\n', 'depends on a macro'),
                            ('elif', '#ifdef __cplusplus\n#elif WUJI_BT_FAST\n#endif\n', 'depends on a macro'),
                            ('on the next line', '#if defined(__cplusplus) || \\\n    WUJI_BT_FAST\n#endif\n', 'depends on a macro'), ('its own', '#if defined(__cplusplus) || !defined(WUJI_COMPONENT_H)\n#endif\n', None)):
    @case(f'condition: {_name}', ('构建，头文件里有条件编译', _name))
    def _(top, name=_name, line=_line, said=_said):
        own = copy(top, 'condition-' + name.replace(' ', '-'))
        path = own / 'package/WujiBtComponent.h'
        path.write_text(path.read_text().replace('#include "qbt.h"\n', '#include "qbt.h"\n' + line))
        try:
            build(own, True, 'macos')
        except SystemExit as stop:
            return None if said and said in str(stop) else f'stops: {stop}'
        return 'the build goes on' if said else None


def licence(b, linked):
    """Whatever goes into the kernel is not under the GPL, nor is a header of ours that its source opens."""
    for p in linked:
        source, extra = b.compiled[p.with_name(p.name.replace('.late.', '.'))]
        opened = subprocess.check_output(['clang', '-target', 'arm64e-apple-ios27.0', '-M', '-MG', '-DKERNEL', '-DXNU_TARGET_OS_OSX=1', '-I', str(b.root.parent / 'kernel'), '-I', str(source.parent), *extra, str(source)],
                                         text=True).replace('\\\n', ' ').split()[1:] if source.exists() else []
        for path in {source, *map(Path, opened)}:
            here = REPO / 'package' / path.name if path.parent.name == 'wuji' or path.parent.name == 'package' else path
            if here.exists() and str(b.root.parent) in str(path) and 'kernel' not in path.parts and 'GPL' in here.read_text().split('\n', 1)[0]:
                return f'{source.name} in the kernel: {path} is under the GPL'


VIDEO_SIDES = 'WujiVideoComponent.o', 'WujiVideoKext.o'


@case('video: macOS build', ('构建', '视频，macOS'))
def _(top):
    b, other = build(top, True, 'video', ''), build(top, False, 'video-before', '1')
    linked = [p.name for p in b.input_objects]
    if set(linked) & {*GPL_VIDEO, 'WujiVideoKext.o'} or not {'WujiVideo.o', 'WujiVtHost.o', 'WujiVtParavirt.late.o', 'WujiVideoComponent.o'} <= set(linked):
        return f'the kernel gets {linked}'
    if licence(b, b.input_objects):
        return licence(b, b.input_objects)
    if '-DWUJI_VIDEO=1' not in b.compiled[b.out / 'WujiVideo.o'][1]:
        return 'WujiVideo.c is without the channel'
    archive, folder = b.bt_src / 'out/WujiVideo.a', b.out / 'members'
    folder.mkdir(exist_ok=True)
    members = subprocess.check_output(['llvm-ar', 't', archive], text=True).split()
    subprocess.run(['llvm-ar', 'x', archive], cwd=folder, check=True)
    if sorted(members) != sorted(['WujiVideoKext.o', *GPL_VIDEO]):
        return f'the archive has {members}'
    wrong = [w for name in GPL_VIDEO for w in members_own(b, folder / name, other.out / name)]
    if wrong:
        return wrong[0]
    names = lambda option: {line.split()[-1] for m in members for line in subprocess.check_output(['llvm-nm', option, folder / m], text=True).splitlines() if line.strip()}
    public = {w for line in (top / 'components/exports.txt').read_text().splitlines() for w in line.split('#')[0].split()}
    missing = names('--undefined-only') - names('--defined-only') - public
    if missing:
        return f'not in exports.txt: {missing}'
    kernel = (top / 'package/WujiVideo.c').read_text() + (top / 'package/WujiAudioPas.c').read_text() if (top / 'package/WujiAudioPas.c').exists() else (REPO / 'package/WujiAudioPas.c').read_text() + (top / 'package/WujiVideo.c').read_text()
    nowhere = [n for n in public if re.match('_wuji_(video|audio)_', n) and not n.endswith('_register') and not re.search(rf'^(\w[\w *]* \*?)?{n[1:]}(\(|[,;])|^uint32_t .*\b{n[1:]}\b.*;', kernel, re.M)]
    if nowhere:
        return f'the kernel has no {nowhere}'
    pair = hashes(b, VIDEO_SIDES)
    if pair[0] != pair[1] or not re.fullmatch('-DWUJI_VIDEO_INTERFACE=0x[0-9a-f]{16}ull', pair[0]):
        return f'the two sides have {pair}'


@case('video: iPadOS build', ('构建', '视频，iPadOS，没写 WUJI_VIDEO'), ('构建', '视频，iPadOS，WUJI_VIDEO=1'))
def _(top):
    none, linked = build(top, False, 'video-none', ''), build(top, False, 'video-linked', '1')
    if [p.name for p in none.input_objects if 'Video' in p.name or 'Vt' in p.name or p.name in GPL_VIDEO] != ['WujiVideo.o'] or '-DWUJI_VIDEO=0' not in none.compiled[none.out / 'WujiVideo.o'][1]:
        return f'without the word: {[p.name for p in none.input_objects]}'
    names = [p.name for p in linked.input_objects]
    if not {*GPL_VIDEO, 'WujiVideo.o', 'WujiVtHost.o', 'WujiVtParavirt.late.o'} <= set(names) or {*VIDEO_SIDES} & set(names):
        return f'with it: {names}'
    if [*none.bt_src.glob('out/*.a'), *linked.bt_src.glob('out/*.a')]:
        return 'a component on iPadOS'


@case('video: interface hash', ('构建', '视频，macOS'))
def _(top):
    """A change in any header that the decoder and the kernel share changes the hash; none of them may depend on a macro of the build."""
    own, seen = copy(top, 'video-hash'), {}
    first = hashes(build(own, True, 'macos', ''), VIDEO_SIDES)[0]
    for name in ('WujiVideo.h', 'WujiVideoMedia.h', 'WujiAudio.h', 'WujiComponent.h', 'WujiVideoComponent.h', 'WujiKernel.h', 'WujiVt.h'):
        path = own / 'package' / name
        text = path.read_text()
        path.write_text(text + MORE.replace('wuji_more', f'wuji_more_{len(name)}'))
        pair = hashes(build(own, True, 'macos', ''), VIDEO_SIDES)
        path.write_text(text)
        if pair[0] != pair[1]:
            return f'{name}: {pair}'
        seen[name] = pair[0]
    if {seen.pop('WujiKernel.h'), seen.pop('WujiVt.h')} != {first} or first in seen.values() or len({*seen.values()}) != 5:
        return f'{first}: {seen}'
    (own / 'package/WujiVideo.h').write_text((own / 'package/WujiVideo.h').read_text().replace('#define VI_LINES', '#ifndef WUJI_VIDEO_FAST\n#endif\n#define VI_LINES'))
    try:
        build(own, True, 'macos', '')
    except SystemExit as stop:
        return None if 'WujiVideo.h depends on a macro' in str(stop) else str(stop)
    return 'a switch in WujiVideo.h accepted'


for _at, _path in (("beside the component's source", 'components/video/WujiVideoMedia.h'), ('in the calculator of Linux', 'package/qcom_iris/include/WujiVideo.h'),
                   ('kits/ArmSmmu4K', 'macos/kits/ArmSmmu4K/WujiVideoMedia.h')):
    @case(f'video: other header: {_at}', ('构建，两边头文件不同', f'视频，{_at}'))
    def _(top, at=_at, path=_path):
        """These places come after the source's own directory: only a header that the compiler takes there may stop the build."""
        own = copy(top, 'video-shadow-' + re.sub(r'\W+', '-', at))
        for left in (own / path,):
            if left.exists():
                left.rename(left.with_suffix('.old'))
        first = hashes(build(own, True, 'macos', ''), VIDEO_SIDES)
        write(own / path, (own / 'package' / Path(path).name).read_text() + MORE)
        return None if hashes(build(own, True, 'macos', ''), VIDEO_SIDES) == first else 'a header that nobody takes changes the hash'


@case("video: the caller's own header", ('构建，两边头文件不同', '视频，通道那一侧'))
def _(top):
    own = copy(top, 'video-caller')
    host = own / 'package/WujiVtHost.cpp'
    host.write_text((top / 'package/WujiVtHost.cpp').read_text().replace('#include "WujiVideoComponent.h"', '#include "other/WujiVideoComponent.h"'))
    write(own / 'package/other/WujiVideoComponent.h', (own / 'package/WujiVideoComponent.h').read_text() + MORE)
    try:
        build(own, True, 'macos', '')
    except SystemExit as stop:
        return None if 'WujiVtHost.cpp is compiled with other headers than ' in str(stop) else str(stop)
    return 'the build goes on'


@case('video: kernel names', ('构建', '视频，macOS'))
def _(top):
    """WujiKernel.h beside the kernel's own headers: the same values and prototypes, or the compiler stops."""
    text = (top / 'package/WujiKernel.h').read_text()
    values = dict(re.findall(r'\b(E[A-Z]+) = (\d+)', text))
    kernel = dict(re.findall(r'#define (E[A-Z]+) (\d+)', HEADERS['sys/errno.h']))
    if len(values) < 10 or any(kernel.get(k) != v for k, v in values.items()):
        return f'{values}'
    used = {w for n in ('WujiVideoMedia.c', 'WujiVideoDecode.c') for w in re.findall(r'\bE[A-Z]{2,}\b', (top / 'package' / n).read_text())} - {'ENCODER'}
    if used - set(values):
        return f'without a value: {used - set(values)}'
    for name in ('WujiVideoMedia.c', 'WujiVideoDecode.c'):
        named = re.findall(r'#include [<"]([^>"]+)', (top / 'package' / name).read_text())
        if named != ['QcomIrisSession.h', 'WujiKernel.h', 'WujiVideoComponent.h']:
            return f'{name} includes {named}'


@case('hook', ('构建', 'macOS'))
def _(top):
    """The component starts before the first function that asks for it, under the name it has, and on macOS only."""
    probe = (top / 'package/LegacyDisplayProbe.cpp').read_text()
    body = between(probe, 'void native_legacy_display_late_probe(void) {', '\n}\n')
    name = re.search(r'WUJI_KEXT\("([^"]+)"', (top / 'components/bluetooth/WujiBtKext.c').read_text())[1]
    at = [body.index(x) for x in (f'"{name}"', '"wuji.component.video"', '"wuji.component.wifi"', 'loadKextWithIdentifier(name, false)', '#endif', 'wuji_wifi_publish_mac();', 'sheng_ethernet_probe();', 'wuji_bt_early();', 'wuji_video_init();', 'wuji_wifi_reserve_early();')]
    if any(f'WUJI_KEXT("wuji.component.{n.lower()}", ' not in (top / f'components/{n.lower()}/Wuji{n}Kext.c').read_text() for n in ('Video', 'Wifi')):
        return 'the hook asks for another name'
    if at != sorted(at) or probe.count(f'"{name}"') != 1 or probe.count('"wuji.component.video"') != 1 or probe.count('"wuji.component.wifi"') != 1 or '#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX\n' not in body[at[0] - 400:at[0]]:
        return f'order {at}'
    listed = (top / 'components/exports.txt').read_text().split()
    if not {'_wuji_bt_register', '_wuji_video_register', '_wuji_wifi_register'} <= set(listed):
        return 'the registration is not public'


# ---- the build of the Wi-Fi

def functions(top):
    """WUJI_WIFI_FUNCTIONS: name -> its type, its parameters and what it answers without the component."""
    text = re.sub(r'\\\n\s*', '', between((top / 'package/WujiWifiComponent.h').read_text(), '#define WUJI_WIFI_FUNCTIONS(F)', 'WUJI_WIFI_FUNCTIONS(WUJI_DECLARE)'))
    found = {}
    for kind, name, rest in re.findall(r'F\((\w+), (\w+), (.*?)(?=\) +F\(|\)\s*$)', text, re.S):
        depth, parts = 0, ['']
        for c in rest:
            depth += (c == '(') - (c == ')')
            if c == ',' and not depth:
                parts.append('')
            else:
                parts[-1] += c
        found[name] = kind, parts[0].strip(), parts[2].strip()
    return found


def split(parameters):
    """'(const char *a, int (*b)(int, int))' -> its parameters' types and names."""
    depth, parts = 0, ['']
    for c in parameters[1:-1]:
        depth += (c == '(') - (c == ')')
        if c == ',' and not depth:
            parts.append('')
        else:
            parts[-1] += c
    return [] if parts == ['void'] else [p.strip() for p in parts]


def module(top, root, flags, script, wifi, out, option, patches):
    """What build-ath12k-wifi.py leaves: the patched headers, 128 objects, one with literals, and the list of what each opened."""
    if (option, Path(patches).name, Path(script).name) != ('--patches', 'Ath12kWifi', 'build-ath12k-wifi.py'):
        raise SystemExit(f'the module is built with {script} {option} {patches}')
    for header in (OPTIONS.wifi / 'out/wuji-src/include').glob('*.h'):
        write(Path(wifi) / 'out/wuji-src/include' / header.name, header.read_text())
    raw, objects = Path(out) / 'raw', [Path(out) / f'{n}.o' for n in ('ath12k_wmi', 'ath12k_mac', 'nw_awdl_bridge', *(f'part{i}' for i in range(125)))]
    raw.mkdir(parents=True, exist_ok=True)
    text = '#include "nw_abi.h"\n#include "nw_control_endpoint.h"\n#include <stdbool.h>\nstruct nw_wifi_stats nw_wifi_stats; volatile uint64_t nw_wifi_where[4]; const char *nw_text(void) {return "a literal";}\n'
    text += 'uint32_t nw_control_held;\n'  # src-0006, defined by nw_control.c in the module
    text += ''.join(f'{kind} {name}{parameters} {{{"" if kind == "void" else "return 0;"}}}\n' for name, (kind, parameters, _) in functions(top).items() if name.startswith('nw_'))
    write(raw / 'module.c', text)
    for source, obj in ((raw / 'module.c', objects[0]), (top / 'empty.c', objects[1])):
        subprocess.check_call(['clang', *flags, '-Wno-unused-parameter', '-I', str(Path(wifi) / 'out/wuji-src/include'), '-c', str(source), '-o', str(obj)])
    for obj in objects[2:]:
        obj.write_bytes(objects[1].read_bytes())
    include = Path(wifi) / os.environ.get('MODULE_INCLUDE', 'out/wuji-src/include')
    write(raw / 'module.inputs.json', json.dumps({'dependencies': {str(include / n): '' for n in ('nw_abi.h', 'nw_control.h', 'nw_control_endpoint.h')}}))
    return ''.join(f'OBJ {o}\n' for o in objects)


WIFI_SIDES = 'WujiWifiComponent.o', 'WujiWifiKext.o'
WIFI_USERS = 'WujiWifiProbe.cpp', 'WifiNet.cpp', 'WifiAwdl.cpp'


def literals(obj):
    return [m for m in re.findall(r'\((__\w+),(__\w+)\)', subprocess.check_output(['llvm-nm', '-m', obj], text=True)) if m[1] in ('__cstring', '__const')]


@case('wifi: macOS build', ('构建', 'Wi-Fi，macOS'))
def _(top):
    b = build(top, True, 'wifi', wifi=True)
    linked = [p.name for p in b.input_objects]
    if sorted(linked) != sorted(['WujiWifiProbe.o', 'WifiNet.late.o', 'WifiAwdl.o', 'WujiWifiComponent.o']):
        return f'the kernel gets {linked}'
    if licence(b, b.input_objects):
        return licence(b, b.input_objects)
    archive, folder = b.bt_src / 'out/WujiWifi.a', b.out / 'members'
    folder.mkdir(exist_ok=True)
    members = subprocess.check_output(['llvm-ar', 't', archive], text=True).split()
    subprocess.run(['llvm-ar', 'x', archive], cwd=folder, check=True)
    if len(members) != 130 or len(set(members)) != 130 or not {'WujiWifiKext.o', 'WujiWifi.o', 'ath12k_wmi.o', 'part124.o'} <= set(members):
        return f'the archive has {len(members)}: {members}'
    names = lambda option: {line.split()[-1] for m in ('WujiWifiKext.o', 'WujiWifi.o', 'ath12k_wmi.o') for line in subprocess.check_output(['llvm-nm', option, folder / m], text=True).splitlines() if line.strip()}
    public = {w for line in (top / 'components/exports.txt').read_text().splitlines() for w in line.split('#')[0].split()}
    missing = names('--undefined-only') - names('--defined-only') - public
    if missing:
        return f'not in exports.txt: {missing}'
    for name in ('WujiWifi.o', 'ath12k_wmi.o'):   # a component has room for them
        if not any(segment == '__TEXT' for segment, _ in literals(folder / name)):
            return f'{name} has its literals moved in the archive'
    pair = hashes(b, WIFI_SIDES)
    if pair[0] != pair[1] or not re.fullmatch('-DWUJI_WIFI_INTERFACE=0x[0-9a-f]{16}ull', pair[0]):
        return f'the two sides have {pair}'


@case('wifi: iPadOS build', ('构建', 'Wi-Fi，iPadOS'))
def _(top):
    b = build(top, False, 'wifi-ipados', wifi=True)
    linked = [p.name for p in b.input_objects]
    if linked[:4] != ['WujiWifiProbe.o', 'WifiNet.late.o', 'WujiWifi.o', 'ath12k_wmi.o'] or len(linked) != 131 or list(b.bt_src.glob('out/*.a')):
        return f'the kernel gets {linked}'
    if any(segment == '__TEXT' for segment, _ in literals(b.out / 'WujiWifi.o')):   # the kernel's __TEXT is full
        return "WujiWifi.o's literals are in __TEXT"


@case('wifi: interface hash', ('构建', 'Wi-Fi，macOS'))
def _(top):
    """A change in any header that the module, WujiWifi.c and the kernel share changes the hash, and no other does."""
    own, seen = copy(top, 'wifi-hash'), {}
    first = hashes(build(own, True, 'macos', wifi=True), WIFI_SIDES)[0]
    shared = 'WujiWifiComponent.h', 'WujiComponent.h', 'WujiWifi.h', 'WujiMemory.h', 'WujiWcnPower.h', 'QcomRpmh.h', 'Sm8850Platform/Sm8850Rpmh.h', 'Sm8850Platform/Sm8850GeniUart.h'
    for n, name in enumerate((*shared, 'WujiKernel.h', 'WujiVideo.h', 'WujiWifiPcieData.h')):
        path = own / 'package' / name
        text = path.read_text()
        path.write_text(text + MORE.replace('wuji_more', f'wuji_more_{n}'))
        pair = hashes(build(own, True, 'macos', wifi=True), WIFI_SIDES)
        path.write_text(text)
        if pair[0] != pair[1]:
            return f'{name}: {pair}'
        if (pair[0] != first) != (name in shared):
            return f'{name}: {pair[0]}, and {first} without the change'
        seen[pair[0]] = name
    real = OPTIONS.smmu, OPTIONS.wifi
    try:   # the module's headers and the SMMU's are not ours: another set of them
        for n, (at, name, old) in enumerate(((0, 'ArmSmmu4K.h', real[0]), (0, 'ArmSmmu4KContext.h', real[0]), (0, 'ArmSmmu4KStreams.h', real[0]), (1, 'nw_abi.h', real[1] / 'out/wuji-src/include'),
                                             (1, 'nw_control.h', real[1] / 'out/wuji-src/include'), (1, 'nw_control_endpoint.h', real[1] / 'out/wuji-src/include'), (1, 'nw_awdl_bridge.h', real[1] / 'out/wuji-src/include'))):
            other = own / f'other{n}'
            for header in old.glob('*.h'):
                write((other if not at else other / 'out/wuji-src/include') / header.name, header.read_text() + (MORE.replace('wuji_more', f'wuji_more_{20 + n}') if header.name == name else ''))
            OPTIONS.smmu, OPTIONS.wifi = (other, real[1]) if not at else (real[0], other)
            got = hashes(build(own, True, 'macos', wifi=True), WIFI_SIDES)[0]
            if (got != first) != (name != 'nw_awdl_bridge.h'):
                return f'{name}: {got}, and {first} without the change'
            seen[got] = name
    finally:
        OPTIONS.smmu, OPTIONS.wifi = real
    if len(seen) != len(shared) + 6 + 1:
        return f'{seen}'


for _user in ('WujiWifi.c', *WIFI_USERS):
    @case(f'wifi: other header: {_user}', ('构建，两边头文件不同', f'Wi-Fi，{_user}'))
    def _(top, user=_user):
        own = copy(top, 'wifi-caller-' + user.split('.')[0])
        path = own / 'package' / user
        path.write_text((top / 'package' / user).read_text().replace('#include "WujiWifiComponent.h"', '#include "other/WujiWifiComponent.h"'))
        write(own / 'package/other/WujiWifiComponent.h', (own / 'package/WujiWifiComponent.h').read_text() + MORE)
        try:
            build(own, True, 'macos', wifi=True)
        except SystemExit as stop:
            return None if f'{user} is compiled with other headers than ' in str(stop) else str(stop)
        return 'the build goes on'


@case("wifi: the module's own header", ('构建，两边头文件不同', 'Wi-Fi，模块'))
def _(top):
    """The module's sources do not know the list: its script says what they opened."""
    own = copy(top, 'wifi-module')
    for left in own.glob('package/nw_*.h'):
        left.rename(left.with_suffix('.old'))
    build(own, True, 'macos', wifi=True)
    for change in ('unpatched', 'beside'):
        os.environ['MODULE_INCLUDE'] = 'include' if change == 'unpatched' else 'out/wuji-src/include'
        if change == 'beside':
            write(own / 'package/nw_control.h', (OPTIONS.wifi / 'out/wuji-src/include/nw_control.h').read_text())
        try:
            build(own, True, 'macos', wifi=True)
        except SystemExit as stop:
            if not str(stop).startswith('nw_'):
                return f'{change}: {stop}'
        else:
            return f'{change}: the build goes on'
        finally:
            os.environ.pop('MODULE_INCLUDE', None)


@case('wifi: kernel names', ('构建', 'Wi-Fi，macOS'))
def _(top):
    """WujiWifi.c includes nothing of the kernel, and whatever the kernel's files use of the Wi-Fi is in the list."""
    read = lambda name: re.sub(r'/\*.*?\*/|//[^\n]*', '', (top / 'package' / name).read_text(), flags=re.S)
    board = read('WujiWifi.c')
    if re.findall(r'#include (\S+)', board) != ['"WujiKernel.h"', '"WujiWifiComponent.h"', '"WujiWifiPcieData.h"', '"WujiVideo.h"']:
        return f"WujiWifi.c includes {re.findall(r'#include (.+)', board)}"
    values = set(re.findall(r'\b(E[A-Z]+) = \d+', read('WujiKernel.h')))
    used = {w for w in re.findall(r'\bE[A-Z]{3,}\b', re.sub(r'"[^"]*"', '', board))} - values
    if used:
        return f'without a value: {used}'
    listed = set(functions(top))
    for name in (*WIFI_USERS, 'WujiWifiPark.h', 'BootLog.c', 'BootDiagExport.c', 'ShengEthernet.cpp', 'LegacyDisplayProbe.cpp', 'WujiSourceDefaults.c'):
        text = re.sub(r'"[^"\n]*"', '', read(name))
        called = {w for w in re.findall(r'\b(nw_\w+|wuji_wifi_board_\w+|wuji_wifi_reserve_early|wuji_wifi_counts)\(', text)} - listed - {'wuji_wifi_board_flags'}
        data = re.findall(r'(?<!struct )\bnw_wifi_(?:stats|where)\b(?! \{)', text)
        if called or data:
            return f'{name} uses {called or data}, which is not in the list'
    fields = lambda text: re.search(r'^struct nw_wifi_stats \{\s*(.*?)\s*\};', text, re.M)[1]   # the diagnosis has its own copy: it is compiled without the module's headers
    if fields(read('BootLog.c')) != fields((OPTIONS.wifi / 'out/wuji-src/include/nw_abi.h').read_text()):
        return 'BootLog.c has another struct nw_wifi_stats'
    if not re.search(r'^extern void wuji_wifi_counts\(.*\) __attribute__\(\(weak_import\)\);$', read('BootLog.c'), re.M):   # the official script makes the default out of one line
        return 'BootLog.c: the declaration is not one line'
    ether = read('ShengEthernet.cpp')
    if ether.count('OSTypeAlloc(ShengEthernet)') != 2 or not re.search(r'if \(wuji_awdl_on\(\)\) \{\s*ShengEthernet \*awdlCtrl = OSTypeAlloc', ether) or 'parse_boot_argn("awdl"' in (top / 'package/ShengEthernet.cpp').read_text():
        return 'awdl0 is built without a look at the Wi-Fi'


# ---- what the components need of the kernel

def gives(source, options):
    """The functions and variables that a source of the kernel gives the others with these options. Its own #if are the compiler's to decide; what it includes is left out."""
    text = re.sub(r'^[ \t]*#[ \t]*(include|error|pragma)\b.*', '', source.read_text(), flags=re.M)
    text = subprocess.run(['clang', '-E', '-P', '-x', 'c++' if source.suffix == '.cpp' else 'c', *(o for o in options if o.startswith('-D')), '-'], input=text, capture_output=True, text=True, check=True).stdout
    names, head, depth = {f'wuji_{block}_register' for block in re.findall(r'^WUJI_KERNEL_SIDE\((\w+),', text, re.M)}, '', 0   # WujiComponent.h
    for part in re.split(r'([{};])', re.sub(r'"(?:\\.|[^"\\\n])*"', '""', text).replace('extern "" {', '')):
        if part in '{;' and part and not depth and not re.search(r'\b(static|typedef)\b|\bextern\b(?! "")' + r'|\bextern\b[^=]*$' * (part == ';'), head):
            function = re.search(r'(\w+)\s*\((?:[^()]|\([^()]*\))*\)\s*$', head)
            names |= {function[1]} if part == '{' and function else {*re.findall(r'(\w+)\s*(?:\[[^\]]*\]\s*)*(?=[=,]|$)', re.sub(r'=[^,]*', '=', head))} if '(' not in head else set()
        depth = max(depth + (part == '{') - (part == '}'), 0)
        if part == ';' and not depth or part == '}' and not depth and '(' in head:   # after another } comes the name of a structure's variable
            head = ''
        elif part not in ('{', '}', ';') and not depth:
            head += part
    return names


for _system, _macos, _word in (('macOS', True, ''), ('iPadOS', False, ''), ('iPadOS, WUJI_VIDEO=1', False, '1')):
    @case(f'names: {_system}', ('构建，组件引用的符号底座都有', _system))
    def _(top, macos=_macos, word=_word):
        """Whatever the components' objects leave open, linked into the kernel or not, is the kernel's own (exports.txt has those first) or in a source of ours that this very build compiles, with its options."""
        builds = [build(top, macos, f'names-{macos:d}{word}-{n}', **how) for n, how in (('bt', {}), ('video', {'video': word}), ('wifi', {'wifi': True}))]
        theirs = {'WujiBtKext.o', 'WujiVideoKext.o', 'WujiWifiKext.o', 'WujiWifi.o', 'ath12k_wmi.o', *GPL, *GPL_VIDEO}
        objects = [p for b in builds for p in {**b.compiled, b.out / 'ath12k-wifi/ath12k_wmi.o': 0} if p.name in theirs and p.exists()]
        if len(objects) != (14 if macos else 11 if word else 5):
            return f'the components are {sorted(p.name for p in objects)}'
        names = lambda option: {w for p in objects for w in subprocess.check_output(['llvm-nm', '-j', option, p], text=True).split()}
        # parts of the build script that do not run here, the same for both systems
        always = [(REPO / 'package' / n, []) for n in ('QcomRpmh.c', 'Sm8850Platform/Sm8850Rpmh.c', 'WujiWcnPower.c', 'WujiAudioPas.c')] + [(p, []) for p in OPTIONS.smmu.glob('ArmSmmu4K*.c')]
        here = lambda source: source if source.exists() else REPO / 'package' / str(source).split('/kits/wuji/')[1]
        ours = always + [b.compiled[p.with_name(p.name.replace('.late.', '.'))] for b in builds for p in b.input_objects if p.name not in theirs and p.with_name(p.name.replace('.late.', '.')) in b.compiled]
        given = set().union(*(gives(here(source), [*options, f'-DXNU_TARGET_OS_OSX={macos:d}']) for source, options in ours))
        own = {w for line in (top / 'components/exports.txt').read_text().split('# Handing over')[0].splitlines() for w in line.split('#')[0].split()}
        missing = names('--undefined-only') - names('--defined-only') - own - {f'_{n}' for n in given}
        return f'nobody has {sorted(missing)}' if missing else None


# ---- the two sides and WujiBt.cpp's start, running here

EARLY = r'''
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "WujiLog.h"
#include "WujiBt.h"
#include "WujiBtComponent.h"
#include "qbt_transport.h"
#define DC
#define KERN_SUCCESS 0
typedef int wait_result_t; typedef struct thread *thread_t;
extern "C" {
struct bt_state {unsigned published, transports, threads, failed, wakes, started, hardware, zeroed; uint64_t stats[32]; struct qbt *core;} bt_state;
struct qbt_platform bt_board;
unsigned bt_flags; int bt_flags_there;
void bt_snapshot(void);
}
#define native_bluetooth_stats bt_state.stats
namespace {
struct Bt {struct qbt *core;};
Bt *gBt, room; uint32_t gStarted, gHardware;
int fail(int step) {bt_state.failed = step; return -step;}
unsigned publish() {bt_state.published++; return 15;}
void *IOMallocZeroData(size_t) {bt_state.zeroed++; return &room;}
bool PE_parse_boot_argn(const char *name, void *value, size_t) {if (!strcmp(name, "wuji-f")) memcpy(value, &bt_flags, 4); return bt_flags_there;}
int kernel_thread_start(void (*)(void *, wait_result_t), void *, thread_t *) {bt_state.threads++; return 0;}
void thread_deallocate(thread_t) {}
void wake(void *) {bt_state.wakes++;}
int requestPower(void *, bool) {return 0;}
void worker(void *, wait_result_t) {}
void processWatch(void *, wait_result_t) {}
void *qAllocate(void *, size_t n) {return bt_board.allocate(bt_board.context, n);}
void qRelease(void *, void *p, size_t n) {bt_board.release(bt_board.context, p, n);}
uint64_t qNow(void *) {return bt_board.now_ns(bt_board.context);}
size_t qWrite(void *, const uint8_t *p, size_t n) {return bt_board.uart_write(bt_board.context, p, n);}
bool qDrained(void *) {return bt_board.uart_drained(bt_board.context);}
int qSpeed(void *, uint32_t baud) {return bt_board.uart_speed(bt_board.context, baud);}
int qFlow(void *, bool on) {return bt_board.uart_flow(bt_board.context, on);}
int qClock(void *, bool on) {return bt_board.clock(bt_board.context, on);}
void qPump(void *) {bt_board.pump(bt_board.context);}
void qWait(void *, uint64_t at) {bt_board.wait_until(bt_board.context, at);}
size_t qReceive(void *, const uint8_t *p, size_t n) {return bt_board.receive(bt_board.context, p, n);}
int qFirmware(void *, const char *name, const uint8_t **p, size_t *n) {return bt_board.firmware_get(bt_board.context, name, p, n);}
void qFirmwarePut(void *, const uint8_t *p, size_t n) {bt_board.firmware_put(bt_board.context, p, n);}
void qLog(void *, int, const char *) {}
@wanted@
}
extern "C" int qbt_transport_init(const struct qbt_transport_ops *) {bt_state.transports++; return 0;}
void bt_snapshot(void) {bt_state.started = gStarted; bt_state.hardware = gHardware; bt_state.core = gBt ? gBt->core : nullptr;}
@early@
'''
TEST = r'''
#include "qbt.h"
#include <stdarg.h>
extern struct qbt_platform bt_board;
static bool no_core;
/* Without the component the controller's model gets no core; only its functions are of use then. */
static struct qbt *model_core(const struct qbt_platform *p) {bt_board = *p; struct qbt *q = qbt_create(p); return no_core && !q ? (struct qbt *)1 : q;}
#define main upstream
#define qbt_create model_core
#include "tests/runtime.c"
#undef qbt_create
#undef main
#include "WujiBtComponent.h"
#include "WujiKext.h"
extern struct bt_state {unsigned published, transports, threads, failed, wakes, started, hardware, zeroed; uint64_t stats[32]; struct qbt *core;} bt_state;
extern unsigned bt_flags; extern int bt_flags_there;
void bt_snapshot(void), wuji_bt_early(void), wuji_bt_start(void);
extern kmod_info_t kmod_good, kmod_interface, kmod_failed, kmod_size0, kmod_size1, kmod_size2, kmod_size3;
static unsigned logged;
void IOLogv(const char *format, va_list ap) {char line[300]; vsnprintf(line, sizeof line, format, ap); logged += !!strstr(line, "component bt has interface");}
static int start(kmod_info_t *k) {return k->start(k, NULL);}

/* Every function through a table of our own: each argument and each result arrives as it was. */
static unsigned called; static struct qbt *const Q = (struct qbt *)0x1230; static uint8_t bytes[6]; static struct qbt_variant peach;
static struct qbt_platform board; static struct qbt_info *info_at; static struct qbt_stats *stats_at;
static struct qbt *t_create(const struct qbt_platform *p) {assert(p == &board); called |= 1; return Q;}
static size_t t_receive(struct qbt *q, const uint8_t *p, size_t n) {assert(q == Q && p == bytes && n == 0x123456789ull); called |= 2; return n - 1;}
static int t_transmit(struct qbt *q, const uint8_t *p, size_t n) {assert(q == Q && p == bytes + 1 && n == 0x223456789ull); called |= 4; return -7;}
static size_t t_capacity(const struct qbt *q) {assert(q == Q); called |= 8; return 0x323456789ull;}
static void t_step(struct qbt *q) {assert(q == Q); called |= 16;}
static uint64_t t_deadline(const struct qbt *q) {assert(q == Q); called |= 32; return 0x423456789ull;}
static void t_service(struct qbt *q, bool on) {assert(q == Q); called |= on ? 64 : 128;}
static int t_boot(struct qbt *q, uint32_t baud, const uint8_t a[6], const struct qbt_variant *v) {assert(q == Q && baud == 3200000 && a == bytes && v == &peach); called |= 256; return -8;}
static int t_shutdown(struct qbt *q) {assert(q == Q); called |= 512; return -9;}
static void t_info(const struct qbt *q, struct qbt_info *i) {assert(q == Q && i == info_at); called |= 1024;}
static void t_stats(const struct qbt *q, struct qbt_stats *s) {assert(q == Q && s == stats_at); called |= 2048;}
static void through(void) {
    static struct wuji_bt_table t = {WUJI_BT_INTERFACE, {WUJI_BT_STRUCTURES(WUJI_SIZE)}, t_create, t_receive, t_transmit, t_capacity, t_step, t_deadline, t_service, t_boot, t_shutdown, t_info, t_stats};
    struct qbt_info info; struct qbt_stats stats; info_at = &info; stats_at = &stats;
    assert(!wuji_bt_there() && !wuji_bt_register(&t) && wuji_bt_there());
    assert(qbt_create(&board) == Q && qbt_receive(Q, bytes, 0x123456789ull) == 0x123456788ull && qbt_transmit(Q, bytes + 1, 0x223456789ull) == -7);
    assert(qbt_transmit_capacity(Q) == 0x323456789ull && qbt_deadline(Q) == 0x423456789ull); qbt_step(Q); qbt_set_service(Q, true); qbt_set_service(Q, false);
    assert(qbt_boot_variant(Q, 3200000, bytes, &peach) == -8 && qbt_shutdown(Q) == -9); qbt_get_info(Q, &info); qbt_get_stats(Q, &stats);
    assert(called == 4095);
}
/* Without a table the driver has nothing to hold on to: the written results, and cleared structures. */
static void nothing(void) {
    struct qbt_info info; struct qbt_stats stats; static const struct qbt_info no_info; static const struct qbt_stats no_stats;
    memset(&info, 1, sizeof info); memset(&stats, 1, sizeof stats);
    assert(!wuji_bt_there() && !qbt_create(&board) && !qbt_receive(Q, bytes, 6) && qbt_transmit(Q, bytes, 6) == -ENODEV && !qbt_transmit_capacity(Q));
    qbt_step(Q); qbt_set_service(Q, true); qbt_set_service(Q, false);
    assert(qbt_deadline(Q) == UINT64_MAX && qbt_boot_variant(Q, 3200000, bytes, &peach) == -ENODEV && qbt_shutdown(Q) == -ENODEV);
    qbt_get_info(Q, &info); qbt_get_stats(Q, &stats);
    assert(!memcmp(&info, &no_info, sizeof info) && !memcmp(&stats, &no_stats, sizeof stats));
}
static const uint8_t address[] = {2, 2, 3, 4, 5, 7};
static const struct qbt_variant board_names = {"brhbtfw20.tlv", "brhbtnv20", true};
/* What the worker does with the core: the controller comes up, bluetoothd's bytes go out and the replies come back. */
static void serve(struct fixture *f) {
    struct qbt_info info; struct qbt_stats stats; const uint8_t reset[] = {1, 3, 12, 0};
    f->speed_command_at = 0; f->peri_packets = 0; f->variant = true; f->board_specific = true;
    assert(!qbt_boot_variant(f->q, 3200000, address, &board_names)); qbt_get_info(f->q, &info); assert(info.state == 2 && info.baud == 3200000 && f->peri_packets == 1);
    qbt_set_service(f->q, true); f->received_length = 0; assert(qbt_transmit_capacity(f->q) >= sizeof reset && !qbt_transmit(f->q, reset, sizeof reset)); drive(f, 60);
    assert(f->received_length == 7 && f->received[0] == 4 && f->received[4] == 3 && f->received[5] == 12);
    qbt_get_stats(f->q, &stats); assert(!stats.timeouts && !stats.hardware_errors && stats.tlv_sent && stats.delivered_bytes >= 7);
}
static void down(struct fixture *f) {
    struct qbt_info info; qbt_set_service(f->q, false); assert(!qbt_transmit_capacity(f->q)); drive(f, 60); assert(!qbt_shutdown(f->q)); qbt_get_info(f->q, &info); assert(!info.state);
}
int main(int argc, char **argv) {
    assert(argc == 4); const char *state = argv[1], *event = argv[2]; const bool bit = atoi(argv[3]);
    kmod_info_t *const all[] = {&kmod_good, &kmod_interface, &kmod_failed, &kmod_size0, &kmod_size1, &kmod_size2, &kmod_size3};
    static const char *const names[] = {"good", "interface", "failed", "size0", "size1", "size2", "size3"};
    if (!strcmp(state, "through")) {through(); return 0;}
    if (!strcmp(state, "upstream")) {assert(!start(&kmod_good)); return upstream();}
    if (!strcmp(state, "stop")) {assert(!start(&kmod_good)); assert(kmod_good.stop(&kmod_good, NULL) && wuji_bt_there()); return 0;}
    if (!strcmp(state, "kept")) {assert(!start(&kmod_good) && start(&kmod_interface) && wuji_bt_there()); return 0;}   /* a bad one does not take a good one's place */
    static struct fixture f; static const struct bt_state none;
    if (strcmp(state, "absent")) for (unsigned i = 0; i < 7; i++) if (!strcmp(state, names[i])) {
        assert(!start(all[i]) == (i == 0) && logged == (i != 0 && i != 2)); goto known;
    }
    assert(!strcmp(state, "absent"));
known:
    bt_flags = bit ? 0x82 : 0x7f; bt_flags_there = strcmp(event, "no-argument") != 0;
    no_core = !IPADOS && strcmp(state, "good"); make(&f, 3); if (!no_core) qbt_destroy(f.q);
    /* boot: the late probe, then the feature step, which may also come first */
    if (strcmp(event, "step-first")) wuji_bt_early();
    bt_snapshot();
#if IPADOS
    const bool on = bit && bt_flags_there;
#else
    const bool on = !strcmp(state, "good") && bit && bt_flags_there;
#endif
    if (strcmp(event, "step-first")) assert(on ? bt_state.published == 1 && bt_state.transports == 1 && bt_state.threads == 2 && !bt_state.wakes && !bt_state.hardware : !memcmp(&bt_state, &none, sizeof none));
    wuji_bt_start(); wuji_bt_early(); bt_snapshot();
    if (!on) {
        assert(!memcmp(&bt_state, &none, sizeof none));   /* no service, no transport, no thread: as without the bit */
        if (strcmp(state, "good")) nothing();
        return 0;
    }
    assert(bt_state.published == 1 && bt_state.transports == 1 && bt_state.threads == 2 && bt_state.wakes == 1 && bt_state.started && bt_state.hardware && bt_state.zeroed == 1 && !bt_state.failed);
    f.q = bt_state.core; assert(f.q); serve(&f);
    if (!strcmp(event, "boot") || !strcmp(event, "step-first")) {down(&f); qbt_destroy(f.q); assert(f.allocations == f.frees); return 0;}
    if (!strcmp(event, "shutdown")) {qbt_destroy(f.q); return 0;}   /* nothing is asked of the driver: the machine goes off with the controller up */
    down(&f);                                                        /* sleep: bluetoothd closes the channel, the worker switches off */
    unsigned commands = f.commands; f.now += 600000000000ull; qbt_step(f.q); assert(f.commands == commands && f.tx_count == 0);
    if (!strcmp(event, "wake")) for (unsigned i = 0; i < 3; i++) {serve(&f); down(&f);}
    qbt_destroy(f.q); assert(f.allocations == f.frees); return 0;
}
'''
STATES = {'good': '在', 'absent': '不在', 'interface': '装错：头文件不同', 'size0': '装错：结构大小不同', 'size1': '装错：结构大小不同', 'size2': '装错：结构大小不同',
          'size3': '装错：结构大小不同', 'failed': '启动失败'}
EVENTS = {'boot': '开机', 'step-first': '开机', 'no-argument': '开机', 'sleep': '睡眠', 'wake': '醒来', 'shutdown': '关机'}
FUNCTIONS = 'create receive transmit transmit_capacity step deadline set_service boot_variant shutdown get_info get_stats'.split()


def program(top, ipados=False):
    """Kernel side, component and test as one Linux program; the component's functions and the kernel's have the same names, so its own get a prefix."""
    out = top / ('host-ipados' if ipados else 'host-macos')
    done = out / 'test'
    if done.exists():
        return done
    b = build(top, True, out.name + '-build')
    out.mkdir(exist_ok=True)
    include = [x for d in (top / 'host', top / 'package', *(b.bt_src / d for d in ('include', 'src', 'shim', 'out/linux', '.')), top / 'components') for x in ('-I', str(d))]
    check = ['-O2'] if OPTIONS.fast else ['-O1', '-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=all']
    common = [*check, '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-sign-compare', '-Wno-shadow', '-Wno-unused-function', f'-DIPADOS={ipados:d}']
    interface = hashes(b)[0]
    theirs = hashes(b)[1]
    objects = []

    def cc(name, source, *extra, rename=(), language='c11'):
        obj = out / f'{name}.o'
        subprocess.run(['clang++' if language != 'c11' else 'clang', f'-std={language}', *common, *extra, *include, '-c', str(source), '-o', str(obj)], check=True)
        if rename:
            subprocess.run(['objcopy', *(f'--redefine-sym={a}={c}' for a, c in rename), str(obj)], check=True)
        objects.append(str(obj))
    own = [] if ipados else [(f'qbt_{f}', f'core_qbt_{f}') for f in FUNCTIONS]
    for source in ('src/qbt_core.c', 'src/qbt_linux.c', 'out/linux/btqca.c'):
        cc(Path(source).stem, b.bt_src / source, rename=own)
    other = f"{theirs[:-4]}{int(theirs[-4], 16) ^ 1:x}ull"

    def kext(state, *extra, source='#include "bluetooth/WujiBtKext.c"\n'):   # a file of its own for each, or the address checker takes them for one
        (out / f'kext-{state}.c').write_text(f'#include "WujiKext.h"\n#define kmod_info kmod_{state}\n{source}')
        cc(f'kext-{state}', out / f'kext-{state}.c', *extra, rename=own)
    if not ipados:
        cc('kernel-side', top / 'package/WujiBtComponent.c', interface)
        kext('good', theirs)
        kext('interface', other)
        kext('failed', source='WUJI_KEXT("wuji.component.bluetooth", "1.0", 5);\n')
        for n, structure in enumerate(('qbt_platform', 'qbt_variant', 'qbt_info', 'qbt_stats')):
            text = (b.bt_src / 'include/qbt.h').read_text()
            at = text.index(f'struct {structure} {{') + len(f'struct {structure} {{')
            (out / f'size{n}').mkdir(exist_ok=True)
            (out / f'size{n}/qbt.h').write_text(text[:at] + ' uint64_t more;' + text[at:])
            kext(f'size{n}', '-I', str(out / f'size{n}'), theirs)
    probe = (top / 'package/WujiBt.cpp').read_text()
    early = EARLY.replace('@wanted@', between(probe, 'bool wanted(void) {', '\n}\n') + '\n}').replace(
        '@early@', between(probe, 'extern "C" void wuji_bt_early(void) {', '\n}\n') + '\n}\n' + between(probe, 'extern "C" void wuji_bt_start(void) {', '\n}\n') + '\n}\n')
    (out / 'early.cpp').write_text(early)
    cc('early', out / 'early.cpp', f'-DXNU_TARGET_OS_OSX={not ipados:d}', language='gnu++17')
    test = TEST
    if ipados:   # the core is in the kernel: no table, no component
        test = re.sub(r'static void through\(void\) \{.*?\n\}\n', 'static void through(void) {}\n', test, flags=re.S)
        test = re.sub(r'static void nothing\(void\) \{.*?\n\}\n', 'static void nothing(void) {}\n', test, flags=re.S)
        test = test.replace('extern kmod_info_t ', 'static kmod_info_t ') + 'bool wuji_bt_there(void) {abort();}\n'
    (out / 'test.c').write_text(test)
    cc('test', out / 'test.c', interface, '-Wno-unused-const-variable', '-Wno-unused-variable', '-Wno-return-type', *(['-Wno-unused-but-set-global'] if ipados else []))
    subprocess.run(['clang++', *check, *objects, '-o', str(done) + '.new'], check=True)
    os.replace(str(done) + '.new', done)
    return done


# ---- the video core's two switches and the decoder's functions, running here

VIDEO_KERNEL = r'''
#define WUJI_VIDEO_HOST_TEST 1
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "WujiLog.h"
#include "WujiVideoComponent.h"
#define VI_STR(id, text) static const char id[] = text
VI_STR(kOidName, "wuji_video"); VI_STR(kOidFmt, "I"); VI_STR(kEmpty, ""); VI_STR(kVtOidName, "vt_paravirt"); VI_STR(kSystem, "26C5035r");
struct sysctl_req {int *newptr;};
struct sysctl_oid {void *oid_parent; int oid_number, oid_kind; const char *oid_name; int (*oid_handler)(struct sysctl_oid *, void *, int, struct sysctl_req *); const char *oid_fmt, *oid_descr; int oid_version;};
enum {OID_AUTO, CTLTYPE_INT = 2, CTLFLAG_WR = 4, CTLFLAG_LOCKED = 8, CTLFLAG_OID2 = 16, SYSCTL_OID_VERSION = 1, Steps = 11};
#define SYSCTL_DECL(name) static int sysctl__kern_children
#define SYSCTL_IN(req, at, bytes) (memcpy(at, (req)->newptr, bytes), 0)
#define __unused __attribute__((__unused__))
#define lck_mtx_lock(l) (did.locks++)
#define lck_mtx_unlock(l) ((void)0)
/* what of the core and of the system was used */
struct did {unsigned locks, starts, downs, votes, published, lines, oids; const char *names[4];} did;
struct sysctl_oid *oids[4]; char osversion[16] = "26C5035r"; int start_result, vt_result; bool asleep;
static struct {bool manual, stuck, on, ready; uint32_t users;} vi;
uint32_t wuji_video_lines, wuji_video_runs;
void IOLogv(const char *format, va_list ap) {char line[400]; vsnprintf(line, sizeof line, format, ap); did.lines++;}
static void sysctl_register_oid(struct sysctl_oid *o) {oids[did.oids] = o; did.names[did.oids++] = o->oid_name;}
static bool wuji_sleep_holds(void) {return asleep;}
static int start(void) {did.starts++; vi.on = !start_result; return start_result;}
static int take_down(unsigned n) {did.downs += n == Steps; return 0;}
static int __unused votes_back(void) {did.votes++; return 0;}
bool wuji_video_ready(void) {return vi.ready;}
int wuji_vt_publish(void) {did.published++; return vt_result;}
bool wuji_video_busy(void);
void wuji_video_init(void), set_users(unsigned n);
void set_users(unsigned n) {vi.users = n;}
@source@
'''
VIDEO_TEST = r'''
#undef NDEBUG
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "WujiVideoComponent.h"
#include "WujiKext.h"
struct sysctl_req {int *newptr;};
struct sysctl_oid {void *oid_parent; int oid_number, oid_kind; const char *oid_name; int (*oid_handler)(struct sysctl_oid *, void *, int, struct sysctl_req *);};
extern struct did {unsigned locks, starts, downs, votes, published, lines, oids; const char *names[4];} did;
extern struct sysctl_oid *oids[4]; extern char osversion[16]; extern int start_result, vt_result; extern bool asleep;
void wuji_video_init(void), set_users(unsigned n); bool wuji_video_busy(void);
/* The decoder: every argument and each result arrives as it was. */
static unsigned called; static char clips[16]; static int clip_result[4];
static struct wuji_media *const M = (struct wuji_media *)0x1230; static struct wuji_media_format format; static struct wuji_media_picture picture; static uint8_t bytes[4];
static bool cancel; static struct wuji_media *opened; static uint32_t news, capacity; static uint8_t *cpu; static void wake(void *p) {called |= p == bytes ? 4096 : 0;}
int core_wuji_media_open(const struct wuji_media_format *f, uint64_t deadline, void (*w)(void *), void *context, const bool *c, struct wuji_media **m) {
    assert(f == &format && deadline == 0x123456789ull && w == wake && context == bytes && c == &cancel && m == &opened); w(context); *m = M; called |= 1; return -1;}
void core_wuji_media_leave(struct wuji_media *m) {assert(m == M); called |= 2;}
void core_wuji_media_close(struct wuji_media *m) {assert(m == M); called |= 4;}
int core_wuji_media_step(struct wuji_media *m, uint32_t *n, struct wuji_media_format *f) {assert(m == M && n == &news && f == &format); called |= 8; return -2;}
bool core_wuji_media_picture(struct wuji_media *m, struct wuji_media_picture *p) {assert(m == M && p == &picture); called |= 16; return true;}
void core_wuji_media_picture_done(struct wuji_media *m, uint32_t i) {assert(m == M && i == 0x87654321u); called |= 32;}
int core_wuji_media_input_space(struct wuji_media *m, uint8_t **c, uint32_t *n) {assert(m == M && c == &cpu && n == &capacity); called |= 64; return 3;}
int core_wuji_media_input(struct wuji_media *m, uint32_t i, uint32_t n, uint64_t tag) {assert(m == M && i == 2 && n == 0x89abcdefu && tag == 0x223456789ull); called |= 128; return -3;}
int core_wuji_media_drain(struct wuji_media *m) {assert(m == M); called |= 256; return -4;}
uint64_t core_wuji_media_quiet(struct wuji_media *m) {assert(m == M); called |= 512; return 0x323456789ull;}
int core_wuji_video_decode(unsigned clip) {assert(clip >= 1 && clip <= 3); clips[strlen(clips)] = (char)('0' + clip); called |= 1024; return clip_result[clip];}
static void through(void) {
    assert(wuji_media_open(&format, 0x123456789ull, wake, bytes, &cancel, &opened) == -1 && opened == M); wuji_media_leave(M); wuji_media_close(M);
    assert(wuji_media_step(M, &news, &format) == -2 && wuji_media_picture(M, &picture)); wuji_media_picture_done(M, 0x87654321u);
    assert(wuji_media_input_space(M, &cpu, &capacity) == 3 && wuji_media_input(M, 2, 0x89abcdefu, 0x223456789ull) == -3 && wuji_media_drain(M) == -4);
    assert(wuji_media_quiet(M) == 0x323456789ull && wuji_video_decode(2) == 0 && called == 1024 + 4096 + 1023);
}
/* Without a table: nothing decodes, and nothing is written. */
static void nothing(void) {
    static struct wuji_media_picture none;
    assert(wuji_media_open(&format, 1, wake, bytes, &cancel, &opened) == ENOTSUP && !opened); wuji_media_leave(M); wuji_media_close(M);
    assert(wuji_media_step(M, &news, &format) == ENOTSUP && !news && !wuji_media_picture(M, &picture) && !memcmp(&picture, &none, sizeof none)); wuji_media_picture_done(M, 1);
    assert(wuji_media_input_space(M, &cpu, &capacity) == -1 && !cpu && wuji_media_input(M, 0, 1, 1) == ENOTSUP && wuji_media_drain(M) == ENOTSUP);
    assert(!wuji_media_quiet(M) && wuji_video_decode(1) == ENOTSUP && !called);
}
static int set(const char *name, int value) {   /* sysctl kern.NAME=value; -1: there is no such name */
    struct sysctl_req req = {&value};
    for (unsigned i = 0; i < did.oids; i++) if (!strcmp(did.names[i], name)) return oids[i]->oid_handler(oids[i], NULL, 0, &req);
    return -1;
}
#define video(v) set("wuji_video", v)
#if !LINKED
extern kmod_info_t kmod_good, kmod_interface, kmod_failed, kmod_size0, kmod_size1, kmod_size2, kmod_size3;
#endif
int main(int argc, char **argv) {
    assert(argc == 3); const char *state = argv[1], *event = argv[2]; bool decoder = LINKED;
#if !LINKED && OSX
    kmod_info_t *const all[] = {&kmod_good, &kmod_interface, &kmod_failed, &kmod_size0, &kmod_size1, &kmod_size2, &kmod_size3};
    static const char *const names[] = {"good", "interface", "failed", "size0", "size1", "size2", "size3"};
    bool known = !strcmp(state, "absent");
    for (unsigned i = 0; i < 7; i++) if (!strcmp(state, names[i])) {
        assert(!all[i]->start(all[i], NULL) == (i == 0) && did.lines == (i != 0 && i != 2)); known = true; decoder = !i;
        assert(all[i]->stop(all[i], NULL));
    }
    assert(known && wuji_video_there() == decoder);
#else
    (void)state;
#endif
    did = (struct did){0};
    wuji_video_init();
    static const struct did none; struct did now = did;
    assert(did.oids == 1u + decoder && !strcmp(did.names[0], "wuji_video")); now.oids = 0; memset(now.names, 0, sizeof now.names);
    assert(!memcmp(&now, &none, sizeof none));      /* names only */
    if (!strcmp(event, "boot")) {assert(!wuji_video_busy()); if (LINKED || !OSX) return 0; decoder ? through() : nothing(); return 0;}
    if (!strcmp(event, "selftest")) {   /* the firmware by itself, the same with and without a decoder */
        assert(video(0) == EINVAL && video(4) == EINVAL && video(30) == EINVAL && video(34) == EINVAL && !did.starts && !did.lines);
        assert(!video(1) && did.starts == 1 && did.lines == 2 && video(1) == EALREADY && did.starts == 1 && wuji_video_runs == 1);
        assert(!video(2) && did.downs == 1 && did.votes == (WITH ? 1 : 0) && video(2) == EALREADY && did.downs == 1);
        start_result = EIO; assert(video(1) == EIO && did.starts == 2 && video(2) == EALREADY && !called); return 0;
    }
    if (!strcmp(event, "clips")) {
        for (int on = 0; on < 2; on++) {
            if (on) assert(!video(1));
            for (unsigned i = 0; i < 4; i++) {
                const struct did before = did; const int value = (int[]){3, 31, 32, 33}[i]; clips[0] = clips[1] = clips[2] = clips[3] = 0;
                const int r = video(value);
                if (!decoder) assert(r == ENOTSUP && !memcmp(&before, &did, sizeof did) && !called);     /* no lock, no line, nothing of the core */
                else assert(on ? !r && !strcmp(clips, (const char *[]){"123", "1", "2", "3"}[i]) : r == ENXIO && !clips[0]);
            }
        }
        if (decoder) {clip_result[2] = EIO; memset(clips, 0, sizeof clips); assert(video(3) == EIO && !strcmp(clips, "12"));}
        assert(did.starts == 1); return 0;
    }
    if (!strcmp(event, "channel")) {   /* what the tablet's start does: the firmware, then the service; in software when either says no */
        if (!decoder) {assert(set("vt_paravirt", 1) == -1 && !did.published && !video(1) && set("vt_paravirt", 1) == -1 && !did.published); return 0;}
        assert(set("vt_paravirt", 1) == ENXIO && set("vt_paravirt", 0) == EINVAL && !did.published && !did.starts);
        assert(!video(1) && !set("vt_paravirt", 1) && did.published == 1); vt_result = EEXIST; assert(set("vt_paravirt", 1) == EEXIST);
        strcpy(osversion, "26C9999z"); assert(set("vt_paravirt", 1) == ENOTSUP && did.published == 2); set_users(1); assert(video(2) == EBUSY && wuji_video_busy()); return 0;
    }
    assert(!strcmp(event, "sleep"));   /* the machine wants to sleep, then wakes */
    assert(!wuji_video_busy() && !video(1)); asleep = true; assert(video(2) == EBUSY && video(31) == (decoder ? EBUSY : ENOTSUP) && !wuji_video_busy() && !did.downs);
    asleep = false; assert(!video(2) && did.downs == 1 && !called); return 0;
}
'''
VIDEO_FUNCTIONS = [*(f'wuji_media_{n}' for n in 'open leave close step picture picture_done input_space input drain quiet'.split()), 'wuji_video_decode']
VIDEO_EVENTS = {'boot': '开机', 'selftest': 'kern.wuji_video=1、=2', 'clips': 'kern.wuji_video=3、=31 到 33', 'channel': 'kern.vt_paravirt=1', 'sleep': '睡眠、醒来'}


def video_program(top, system):
    """system: 'macos', or iPadOS 'without' or 'with' WUJI_VIDEO=1 on the build command line."""
    out = top / f'host-video-{system}'
    done = out / 'test'
    if done.exists():
        return done
    macos, linked = system == 'macos', system == 'with'
    b = build(top, True, out.name + '-build', '')
    out.mkdir(exist_ok=True)
    interface, theirs = hashes(b, VIDEO_SIDES)
    check = ['-O2'] if OPTIONS.fast else ['-O1', '-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=all']
    objects = []

    def cc(name, source, *extra, rename=False):
        obj = out / f'{name}.o'
        subprocess.run(['clang', '-std=gnu11', *check, '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unused-function', '-Wno-missing-field-initializers', '-Wno-format', *extra,
                        '-I', str(top / 'host'), '-I', str(top / 'package'), '-I', str(top / 'components'), '-c', str(source), '-o', str(obj)], check=True)
        if rename:
            subprocess.run(['objcopy', *(f'--redefine-sym={f}=core_{f}' for f in VIDEO_FUNCTIONS), str(obj)], check=True)
        objects.append(str(obj))
    text = (top / 'package/WujiVideo.c').read_text()
    source = between(text, '#if defined(XNU_TARGET_OS_OSX)', '\n#define VI_STR') + '\n' + ('' if system == 'without' else between(text, 'static int\ndecode(int value)', '\n}\n') + '\n}\n') + between(
        text, 'static int\nvideo(int value)', '\n}\n') + '\n}\n' + text[text.index('static int\nvideo_sysctl('):]
    (out / 'kernel.c').write_text(VIDEO_KERNEL.replace('@source@', source))
    word = [f'-DWUJI_VIDEO={system != "without":d}', f'-DXNU_TARGET_OS_OSX={macos:d}']
    cc('kernel', out / 'kernel.c', *word, '-Wno-unused-const-variable')
    if macos:
        cc('side', top / 'package/WujiVideoComponent.c', interface)
        for state in ('good', 'interface', 'failed', 'size0', 'size1', 'size2', 'size3'):
            extra, body = [], '#include "video/WujiVideoKext.c"\n'
            if state == 'failed':
                body = 'WUJI_KEXT("wuji.component.video", "1.0", 5);\n'
            elif state.startswith('size'):
                structure = ('wuji_media_format', 'wuji_media_picture', 'wuji_video_need', 'wuji_video_buffer')[int(state[4])]
                for header in ('WujiVideoComponent.h', 'WujiComponent.h', 'WujiAudio.h', 'WujiVideo.h', 'WujiVideoMedia.h'):
                    write(out / state / header, (top / 'package' / header).read_text().replace(f'struct {structure} {{', f'struct {structure} {{ uint64_t more;'))
                extra = ['-I', str(out / state)]
            hashed = theirs if state != 'interface' else f"{theirs[:-4]}{int(theirs[-4], 16) ^ 1:x}ull"
            (out / f'kext-{state}.c').write_text(f'#include "WujiKext.h"\n#define kmod_info kmod_{state}\n{body}')
            cc(f'kext-{state}', out / f'kext-{state}.c', *extra, hashed, rename=True)
    (out / 'test.c').write_text(VIDEO_TEST)
    cc('test', out / 'test.c', f'-DOSX={macos:d}', f'-DLINKED={linked:d}', f'-DWITH={system != "without":d}', '-Wno-unused-variable', '-Wno-unused-const-variable')
    if linked:   # the decoder itself is in the kernel, under its own names
        subprocess.run(['objcopy', *(f'--redefine-sym=core_{f}={f}' for f in VIDEO_FUNCTIONS), objects[-1]], check=True)
    subprocess.run(['clang', *check, *objects, '-Wl,--unresolved-symbols=ignore-all' if system == 'without' else '-g', '-o', str(done) + '.new'], check=True)
    os.replace(str(done) + '.new', done)
    return done


# ---- the memory and the registers of the components, running here

MEMORY_HEADERS = {'vm/pmap.h': r'''#pragma once
#include <stddef.h>
#include <stdint.h>
typedef uintptr_t vm_offset_t; typedef size_t vm_size_t; typedef uint32_t ppnum_t; typedef uint64_t addr64_t; typedef int *pmap_t, *vm_map_t; typedef int kern_return_t, vm_tag_t;
enum {KERN_SUCCESS, TRUE = 1, PAGE_SIZE = 4096, PAGE_SHIFT = 12, PAGE_MASK = 4095, VM_WIMG_IO = 7, VM_WIMG_WCOMB = 6, VM_KERN_MEMORY_IOKIT = 3};
#define atop_64(x) ((uint64_t)(x) >> 12)
#define ptoa_64(x) ((uint64_t)(x) << 12)
extern pmap_t kernel_pmap; extern vm_map_t kernel_map;
''', 'vm/vm_kern.h': '#pragma once\n', 'vm/vm_kern_xnu.h': r'''#pragma once
typedef enum {KMA_NONE = 0, KMA_NOPAGEWAIT = 4, KMA_ZERO = 0x100, KMA_PERMANENT = 0x800, KMA_DATA = 0x4000} kma_flags_t;
kern_return_t kmem_alloc_contig(vm_map_t map, vm_offset_t *at, vm_size_t size, vm_offset_t mask, ppnum_t max_pnum, ppnum_t pnum_mask, kma_flags_t flags, vm_tag_t tag);
kern_return_t kmem_alloc(vm_map_t map, vm_offset_t *at, vm_size_t size, kma_flags_t flags, vm_tag_t tag);
void kmem_free(vm_map_t map, vm_offset_t at, vm_size_t size);
''', 'arm/caches_internal.h': '#pragma once\nvoid clean_dcache64(addr64_t at, unsigned count, int phys);\n'}   # flush_dcache64: for MACH_KERNEL_PRIVATE only
MEMORY_TEST = r'''
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "WujiMemory.c"
static int one, two, fails, wrong; pmap_t kernel_pmap = &one; vm_map_t kernel_map = &two; static char said[2000];
#define SAY(...) snprintf(said + strlen(said), sizeof said - strlen(said), __VA_ARGS__)
static void is(const char *what) {if (strcmp(said, what)) {fprintf(stderr, "%s, and not %s\\n", said, what); assert(0);} said[0] = 0;}
kern_return_t kmem_alloc_contig(vm_map_t map, vm_offset_t *at, vm_size_t size, vm_offset_t mask, ppnum_t max, ppnum_t pages, kma_flags_t flags, vm_tag_t tag) {
    assert(map == &two && mask == 4095 && !max && tag == 3); SAY("contig %zu %x %x;", size, pages, flags); *at = fails ? 0x666 : 0x10000; return fails;}
kern_return_t kmem_alloc(vm_map_t map, vm_offset_t *at, vm_size_t size, kma_flags_t flags, vm_tag_t tag) {assert(map == &two && tag == 3); SAY("wired %zu %x;", size, flags); *at = fails ? 0x666 : 0x20000; return fails;}
void kmem_free(vm_map_t map, vm_offset_t at, vm_size_t size) {assert(map == &two); SAY("free %zx %zu;", at, size);}
/* As io_map() and pmap_find_phys() are: whole pages are mapped, the address keeps its place in the first, and a page's number comes back. */
static struct {uint64_t va, pa, bytes;} mapped = {0x7ffff012000, 0x880123000, 4096};
ppnum_t pmap_find_phys(pmap_t pmap, addr64_t at) {assert(pmap == &one); return at - mapped.va < mapped.bytes ? (ppnum_t)((mapped.pa + at - mapped.va) >> 12) : 0;}
void pmap_set_cache_attributes(ppnum_t page, unsigned kind) {SAY("page %x %u;", page, kind);}
vm_offset_t ml_io_map_unmappable(vm_offset_t at, vm_size_t size, unsigned kind) {SAY("map %zx %zu %u;", at, size, kind); if (fails) return 0;
    const vm_offset_t start_offset = at & 4095; mapped.va += 0x10000000; mapped.pa = at - start_offset; mapped.bytes = (size + start_offset + 4095) & ~4095ull;
    if (wrong == 1) mapped.pa += 4096; if (wrong == 2) mapped.pa = 0; if (wrong == 3) mapped.pa ^= 1ull << 32; if (wrong == 4) mapped.bytes = 0;
    return mapped.va + (wrong == 5 ? start_offset ^ 0x200 : start_offset);}
void flush_dcache64(addr64_t at, unsigned count, int phys) {assert(phys); SAY("flush %llx %u;", at + 0ull, count);}
void clean_dcache64(addr64_t at, unsigned count, int phys) {assert(phys); SAY("clean %llx %u;", at + 0ull, count);}
/* WujiWifi.c's windows and wifi_map(), as they are there. None of it may be used when it is not where the table says: EFAULT; the address and every byte of the window are. */
#define EFAULT 14
#define ENOMEM 12
#define WUJI_LOG(...) (void)0
#define IOSleep(ms) (void)0
#define WIFI_CONST
#include "WujiWifiPcieData.h"
@windows@
static const char *wifi_step __attribute__((unused)) = "";
@map@
static void windows(void) {
    unsigned inside = 0; assert(W_NWIN == 16);
    for (wrong = 0; wrong < 7; wrong++) for (unsigned i = 0; i < W_NWIN; i++) {
        const struct wifi_window *w = &wifi_windows[i]; char what[80]; snprintf(what, sizeof what, "map %llx %u 7;", w->pa + 0ull, w->bytes); wifi_va[i] = 0; fails = wrong == 6;
        const int r = wifi_map(i); is(what); assert(r == (!wrong ? 0 : fails ? ENOMEM : EFAULT) && !wifi_va[i] == !!wrong);
        if (r) continue;
        assert(!((wifi_va[i] ^ w->pa) & 4095)); inside += (w->pa & 4095) != 0;
        for (unsigned at = 0; at < w->bytes; at += 4) assert(wuji_memory_physical((void *)(wifi_va[i] + at)) == w->pa + at);
        assert(!wifi_map(i)); is("");          /* once */
    }
    assert(inside);                            /* one at least does not begin with a page */
}
int main(void) {
    for (fails = 0; fails < 2; fails++) for (unsigned how = 0; how < 16; how++) {
        char what[80]; const unsigned flags = 0x4100 + (how & 4 ? 0x800 : 0) + (how & 8 ? 4 : 0);
        if (how & 3) snprintf(what, sizeof what, "contig 100663296 %x %x;", how & 2 ? 511 : 0, flags); else snprintf(what, sizeof what, "wired 100663296 %x;", flags);
        assert(wuji_memory(96u << 20, how) == (void *)(fails ? 0ul : how & 3 ? 0x10000ul : 0x20000ul)); is(what);
    }
    fails = 1; assert(!wuji_registers(0x400000000, 65536)); is("map 400000000 65536 7;"); fails = 0;
    wuji_memory_free((void *)0x20000, 100); is("free 20000 100;");
    assert(wuji_memory_physical((void *)0x7ffff012000) == 0x880123000 && wuji_memory_physical((void *)0x7ffff012fff) == 0x880123fff && !wuji_memory_physical((void *)0x7ffff013000)); is("");
    wuji_memory_uncached(0x880123000, 3 * 4096); is("page 880123 6;page 880124 6;page 880125 6;flush 880123000 12288;");
    wuji_memory_clean(0x880123000, 4096); is("clean 880123000 4096;"); windows(); return 0;
}
'''


@case('wifi: memory', ('组件用的内存和寄存器', '每种要法 × 有没有'), ('组件用的内存和寄存器', '缓存属性、物理地址、释放'), ('组件用的内存和寄存器', '16 个窗口 × 映射对、错 5 种、没有'))
def _(top):
    out = top / 'host-memory'
    for name, text in MEMORY_HEADERS.items():
        write(out / name, text)
    board = (top / 'package/WujiWifi.c').read_text()
    write(out / 'test.c', MEMORY_TEST.replace('@windows@', between(board, 'enum { W_GCC,', 'static int wifi_fault;')).replace('@map@', between(board, 'static int\nwifi_map(unsigned index)', 'static int wifi_bar_gate(void);')))
    subprocess.run(['clang', '-std=gnu11', '-O1', '-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=all', '-Wall', '-Wextra', '-Werror', '-I', str(out), '-I', str(top / 'package'), str(out / 'test.c'), '-o', str(out / 'memory')], check=True)
    return execute(out / 'memory')


# ---- what the kernel does with the Wi-Fi, running here

WIFI_KERNEL = r'''
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "WujiLog.h"
#include "WujiWifiComponent.h"
#define K(s) s
extern "C" {
extern struct did {unsigned mac, threads, sleeps, wakes, lines, asked;} did;
extern long argument_f, argument_awdl;   /* -1: not written */
extern int worker; extern bool power; extern volatile uint32_t native_wifi_mhi[16], native_wifi_stats[16];
struct did did; long argument_f = -1, argument_awdl = -1; int worker; bool power = true; volatile uint32_t native_wifi_mhi[16], native_wifi_stats[16];
void IOLogv(const char *format, va_list ap) {char line[400]; vsnprintf(line, sizeof line, format, ap); did.lines++;}
void IOLog(const char *format, ...) {va_list ap; va_start(ap, format); IOLogv(format, ap); va_end(ap);}
int PE_parse_boot_argn(const char *name, void *to, int bytes) {
    const long value = !strcmp(name, "wuji-f") ? argument_f : !strcmp(name, "awdl") ? argument_awdl : -1; const uint32_t v = (uint32_t)value;
    did.asked++; if (bytes != 4) abort(); if (value < 0) return 0; memcpy(to, &v, 4); return 1;}
void sheng_wifi_wake(void) {did.wakes++;}
int sheng_wifi_net_power(void) {return power;}
enum { AwdlCheck }; bool wuji_awdl_pair(void) {return false;} bool sheng_wifi_awdl_park(int) {return false;}
bool wuji_sleep_holds(void) {return false;}
}
typedef int kern_return_t, wait_result_t; typedef struct thread *thread_t; enum {KERN_SUCCESS};
typedef struct {int held;} IOLock;
static void IOSleep(unsigned); static uint64_t now; static uint64_t pNow() {return now;}
static void *IOMallocZeroData(size_t n) {return calloc(1, n);} static void IOFreeData(void *p, size_t) {free(p);}
static IOLock *IOLockAlloc() {return (IOLock *)calloc(1, sizeof(IOLock));} static void IOLockLock(IOLock *l) {l->held++;} static void IOLockUnlock(IOLock *l) {l->held--;}
static kern_return_t kernel_thread_start(void (*)(void *, wait_result_t), void *, thread_t *t) {did.threads++; *t = nullptr; return KERN_SUCCESS;}
static void thread_deallocate(thread_t) {}
static unsigned publishMac() {did.mac++; return 3;}
static void wifiThread(void *, wait_result_t) {}
static size_t copy(char *to, const char *from, size_t n) {snprintf(to, n, "%s", from); return strlen(from);}
#define strlcpy copy
@head@
struct ParkSeen {int none;}; static bool parkStill(ParkSeen *) {return true;}
@tail@
static bool gStarted;
@probe@
static void IOSleep(unsigned ms) {   /* the Wi-Fi's thread takes the request, or does not */
    now += ms; did.sleeps++;
    if (worker && gParkAsk == kParkSleep) {gParkAsk = kParkTaken; if (worker == 1) gParkStopped = 1; else parkOver(-1);}
}
extern "C" void again(void) {did = {}; gStarted = false; gParkAsk = 0; gParkLet = 0; gParkStopped = 0; gParkOdd = 0; gParkEnd = 0;}
extern "C" struct nw_wifi_stats counted(void) {return wifiCounts();}
'''
WIFI_DIAGNOSIS = r'''
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "WujiWifi.h"
struct sysctl_req {int *newptr; char *text; int value;};
struct sysctl_oid {int none;};
#define SYSCTL_HANDLER_ARGS (struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
#define SYSCTL_PROC(parent, number, name, access, at, argument, handler, format, about) int (*const proc_##name)(struct sysctl_oid *, void *, int, struct sysctl_req *) = handler; const char *const about_##name = about
#define SYSCTL_OUT(req, from, bytes) (memcpy((req)->text, from, bytes), 0)
#define IOMallocData malloc
#define IOFreeData(at, bytes) free(at)
static int sysctl_handle_int(struct sysctl_oid *oid, int *value, int n, struct sysctl_req *req) {req->value = *value; if (req->newptr) *value = *req->newptr; return 0;}
@handlers@
/* BootLog.c's rows; the struct is its own */
#define nw_wifi_stats bootlog_wifi_stats
@declarations@
static unsigned native_wifi_text_n = 7;
static size_t put(char *out, size_t at, size_t cap, const char *row, size_t n) {return at + (size_t)snprintf(out + at, cap - at, "%s\n", row);}
size_t rows(char *out, size_t cap) {
    char row[400]; size_t at = 0;
    @rows@ }
    return at;
}
'''
WIFI_TEST = r'''
#undef NDEBUG
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "WujiWifiComponent.h"
#include "WujiKext.h"
extern struct did {unsigned mac, threads, sleeps, wakes, lines, asked;} did;
extern long argument_f, argument_awdl; extern int worker; extern bool power; extern volatile uint32_t native_wifi_mhi[16];
void again(void), wuji_wifi_publish_mac(void), wuji_wifi_probe(void), wuji_wifi_wake(void); struct nw_wifi_stats counted(void); size_t rows(char *, size_t);
int wuji_wifi_sleep(uint32_t), wuji_wifi_woke(void), wuji_wifi_park_command(const char *); bool wuji_wifi_idle(void), wuji_wifi_still(void); size_t wuji_wifi_park_text(char *, size_t);
struct sysctl_req {int *newptr; char *text; int value;}; struct sysctl_oid;
extern int (*const proc_unixnu_awdl_rxcfg)(struct sysctl_oid *, void *, int, struct sysctl_req *), (*const proc_unixnu_awdl_diag)(struct sysctl_oid *, void *, int, struct sysctl_req *), (*const proc_unixnu_awdl_demand)(struct sysctl_oid *, void *, int, struct sysctl_req *);
/* The component's functions: each argument as it was, each result as it is. */
static unsigned called, calls[80]; static bool counting = true;
#define SEEN(i) (called++, calls[i]++)
@core@
static void through(void) {
@through@
    for (unsigned i = 0; i < @count@; i++) assert(calls[i] == 1);
}
static void nothing(void) {      /* every pointer is wild: a function that touches one without the component ends here */
@nothing@
    assert(!called);
}
/* AWDL's side of the Wi-Fi, WifiAwdl.cpp: nothing before awdl0 has started */
static bool started; static int demand;
size_t sheng_wifi_awdl_diag_text(char *out, size_t n) {assert(n == 32 * 1024); if (!started) return 0; strcpy(out, "awdl"); return 5;}
int sheng_wifi_awdl_demand(int set, int rows_) {if (!started) return -1; if (set) demand = rows_; return demand;}
#if !LINKED
extern kmod_info_t kmod_good, kmod_interface, kmod_failed@sizes@;
#endif
static const long F[] = {-1, 0, 0x2, 0x20000, 0x20002, 0x10002, 0x30002, 0x40020002, 0xffcdfffd}, A[] = {-1, 0, 1, 2};
int main(int argc, char **argv) {
    assert(argc == 3); const char *state = argv[1], *event = argv[2]; bool there = LINKED; char text[4000];
#if !LINKED
    kmod_info_t *const all[] = {&kmod_good, &kmod_interface, &kmod_failed@addresses@}; bool known = !strcmp(state, "absent");
    static const char *const names[] = {"good", "interface", "failed"@names@};
    for (unsigned i = 0; i < sizeof all / sizeof *all; i++) if (!strcmp(state, names[i])) {
        assert(!all[i]->start(all[i], NULL) == !i && did.lines == (i != 0 && i != 2) && all[i]->stop(all[i], NULL)); known = true; there = !i;
    }
    assert(known && wuji_wifi_there() == there);
#endif
    if (!strcmp(event, "through")) {there ? through() : nothing(); return 0;}
    for (unsigned f = 0; f < sizeof F / sizeof *F; f++) for (unsigned a = 0; a < sizeof A / sizeof *A; a++) {
        const uint32_t written = F[f] < 0 ? 0 : (uint32_t)F[f], bits = there ? written : written & ~0x30002u; const bool wifi = bits & 2, stack = (bits & 0x30002) == 0x20002, awdl = stack && A[a] == 1;
        argument_f = F[f]; argument_awdl = A[a]; again(); called = 0; memset(calls, 0, sizeof calls);
        assert(wuji_wifi_board_flags() == bits && !wuji_awdl_on() == !awdl);
        if (!strcmp(event, "boot")) {          /* native_legacy_display_late_probe and the feature thread, in their order */
            wuji_wifi_publish_mac(); assert(did.mac == wifi);
            wuji_wifi_reserve_early(); assert(called == there && calls[@early@] == there);
            wuji_wifi_probe(); wuji_wifi_probe(); assert(did.threads == wifi && called == there);
        } else if (!strcmp(event, "awdl")) {
            for (int up = 0; up < 2; up++) {
                started = up; demand = 0; int value = 5; struct sysctl_req get = {.text = text}, set = {.newptr = &value, .text = text};
                assert(proc_unixnu_awdl_demand(NULL, NULL, 0, &get) == (!awdl ? ENOTSUP : up ? 0 : ENOENT) && proc_unixnu_awdl_diag(NULL, NULL, 0, &get) == (!awdl ? ENOTSUP : up ? 0 : ENOENT));
                assert(proc_unixnu_awdl_demand(NULL, NULL, 0, &set) == (!awdl ? ENOTSUP : up ? 0 : ENOENT) && demand == (awdl && up ? 5 : 0) && !called);
                rxcfg = up ? 1 : -1;
                assert(proc_unixnu_awdl_rxcfg(NULL, NULL, 0, &get) == (!awdl ? ENOTSUP : up ? 0 : ENOENT) && (!awdl || !up || get.value == 1));
                assert(proc_unixnu_awdl_rxcfg(NULL, NULL, 0, &set) == (!awdl ? ENOTSUP : up ? 0 : ENOENT) && (rxcfg == 5) == (awdl && up) && !called == !awdl); called = 0;
            }
        } else if (!strcmp(event, "sleep")) {  /* the machine's, WujiSleep.cpp, with the Wi-Fi's thread away, at it, or lost */
            for (int up = 0; up < 2; up++) for (worker = 0; worker < 3; worker++) {
                again(); native_wifi_mhi[0] = up && wifi ? 21 : 0; stats.stage = up ? 4 : 0;
                assert(wuji_wifi_idle() == (!wifi || up));
                const int r = wuji_wifi_sleep(50);
                assert(r == (!wifi ? ENOTSUP : !up || !worker ? EAGAIN : worker == 1 ? 0 : EIO) && did.wakes == (wifi && up));
                if (!r) {assert(wuji_wifi_still()); wuji_wifi_wake(); assert(!wuji_wifi_still() && !wuji_wifi_woke());}
                assert(wuji_wifi_idle() == (!wifi || up));
            }
        } else {
            assert(!strcmp(event, "counts"));  /* the diagnosis, kern.wuji_wifi_park and its text */
            stats = (struct nw_wifi_stats){4, 5, 6, 7, 8, -9}; for (unsigned i = 0; i < 4; i++) where[i] = 0x100000001ull * (i + 1);
            memset(text, 0, sizeof text); assert(rows(text, sizeof text) == strlen(text));
            assert(!strcmp(text, there ? "[wifi-nw] stage=4 scans=5 frames=6 beacons=7 networks=8 err=-9 lines=7\n[wifi-where] kind=4294967297 fn=200000002 depth=12884901891 ms=17179869188\n"
                                       : "[wifi-nw] stage=0 scans=0 frames=0 beacons=0 networks=0 err=0 lines=7\n[wifi-where] kind=0 fn=0 depth=0 ms=0\n"));
            const struct nw_wifi_stats c = counted(), none = {0}; assert(!memcmp(&c, there ? &stats : &none, sizeof c));
            for (int up = 0; up < 2; up++) for (int on = 1; on >= !there; on--) {   /* the switch is on from the start (WifiNet.cpp gPower), and nobody turns it without a Wi-Fi */
                again(); native_wifi_mhi[0] = up && stack ? 21 : 0; stats.stage = up ? 4 : 0; power = on;
                assert(wuji_wifi_park_command("20") == (awdl ? ENOTSUP : !on ? ENETDOWN : !up || !stack ? ENXIO : 0) && wuji_wifi_park_command("0") == EINVAL && !wuji_wifi_park_text(text, sizeof text));
                assert(there || wuji_wifi_park_command("20") == ENXIO);
            }
            power = true;
        }
    }
    return 0;
}
'''
WIFI_EVENTS = {'through': '每个函数的参数和返回值', 'boot': '开机', 'awdl': 'awdl0 和它的三个系统参数', 'sleep': '睡眠、醒来', 'counts': '诊断读计数、kern.wuji_wifi_park'}
ZERO = ['nw_wifi_tx_room', 'nw_wifi_bss_count', 'nw_wifi_teardown_pending', 'nw_wifi_step', 'nw_wifi_park_mgmt', 'nw_wifi_awdl_diag_text', 'nw_ath12k_power_save', 'wuji_wifi_held', 'wuji_wifi_board_decodes', 'wuji_wifi_board_fault']   # nothing there, nothing to do
WIFI_STRUCTURES = ['lx_platform', 'nw_board', 'nw_wifi_stats', 'nw_buffer_stats', 'nw_bss_info', 'nw_wifi_status', 'nw_wifi_events', 'nw_wifi_awdl_status', 'nw_wifi_awdl_action_meta', 'nw_wifi_awdl_events',
                   'nw_control_transport', 'nw_control_stats', 'wuji_wifi_ep', 'wuji_wifi_arena', 'ArmSmmu4KIo', 'ArmSmmu4KRange', 'ArmSmmu4KConfig', 'ArmSmmu4KResult', 'ArmSmmu4KContextConfig',
                   'ArmSmmu4KProgramResult', 'ArmSmmu4KStream', 'ArmSmmu4KStreamState', 'ArmSmmu4KStreamResult', 'QcomRpmhResource']

FOURS = {'nw_wifi_stats', 'nw_bss_info', 'nw_wifi_status', 'nw_wifi_awdl_status', 'ArmSmmu4KStream', 'ArmSmmu4KStreamState', 'QcomRpmhResource'}   # aligned to 4 bytes


def played(top):
    """The component's functions, a call of each and what is expected of it, from their parameters; neither from the list's arguments."""
    core, through, nothing = [], [], []
    for i, (name, (kind, parameters, _)) in enumerate(functions(top).items()):
        checks, values = [], []
        for n, parameter in enumerate(split(parameters)):
            word = re.search(r'\(\*(\w+)\)', parameter) or re.search(r'(\w+)(?:\[\w*\])?$', parameter)
            pointer = '*' in parameter or '[' in parameter or 'nw_packet_reader' in parameter
            value = f'(void *)0x{16 * (64 * i + n + 1):x}' if pointer else 'true' if parameter.startswith('bool') else str(100 * i + n + 1)
            values.append(value)
            checks.append(f'(uintptr_t){word[1]} == (uintptr_t){value}')
        result = '' if kind == 'void' else f'return {1000 + i};'
        if name == 'nw_awdl_diag_rxcfg':
            result = 'if (!counting) {called++; if (set) rxcfg = value; return rxcfg;} return 0;'.replace('return 0;', f'return {1000 + i};')
        if name == 'wuji_wifi_counts':
            result = 'for (unsigned i = 0; to && i < 4; i++) to[i] = where[i]; *stats_ = stats;'
            core.append(f'static struct nw_wifi_stats stats; static uint64_t where[4];\nvoid core_{name}(struct nw_wifi_stats *stats_, uint64_t to[4]) {{SEEN({i}); {result}}}')
            through.append(f'    {{struct nw_wifi_stats s; uint64_t w[4]; stats.scans = 77; where[3] = 78; {name}(&s, w); assert(s.scans == 77 && w[3] == 78);}}')
            nothing.append(f'    {name}((void *)16, (void *)16);')
            continue
        asserts = f'if (counting) assert({" && ".join(checks)}); ' if checks else ''
        if name == 'nw_awdl_diag_rxcfg':
            core.append('static int rxcfg;')
            core.append(f'int core_{name}{parameters} {{if (counting) {{{asserts}SEEN({i}); return {1000 + i};}} called++; if (set) rxcfg = value; return rxcfg;}}')
        else:
            core.append(f'{kind} core_{name}{parameters} {{{asserts}SEEN({i}); {result}}}')
        call = f'{name}({", ".join(values)})'
        through.append(f'    {call};' if kind == 'void' else f'    assert({call} == {1000 + i});')
        expected = f'{call} == 1' if name == 'nw_wifi_wait_ms' else f'!{call}' if name in ZERO else call
        nothing.append(f'    {call};' if kind == 'void' else f'    assert({expected.replace(call + " == 1", call + " == " + (values or ["0"])[0])});')
    return core, through, nothing


def wifi_program(top, linked=False):
    """linked: iPadOS, the module is in the kernel."""
    out = top / f"host-wifi-{'linked' if linked else 'macos'}"
    done = out / 'test'
    if done.exists():
        return done
    b = build(top, True, out.name + '-build', wifi=True)
    out.mkdir(exist_ok=True)
    interface, theirs = hashes(b, WIFI_SIDES)
    check = ['-O2'] if OPTIONS.fast else ['-O1', '-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=all']
    listed, objects = functions(top), []
    include = [x for d in (top / 'host', top / 'package', b.root / 'module/out/wuji-src/include', b.root / 'kits/ArmSmmu4K', top / 'components') for x in ('-I', str(d))]

    def cc(name, source, *extra, rename=False):
        obj, cpp = out / f'{name}.o', str(source).endswith('.cpp')
        subprocess.run(['clang++' if cpp else 'clang', '-std=gnu++20' if cpp else '-std=gnu11', *check, '-Wall', '-Wextra', '-Werror', *(f'-Wno-{w}' for w in (
            'unused-parameter', 'unused-function', 'unused-variable', 'unused-const-variable', 'missing-field-initializers', 'format', 'int-to-void-pointer-cast', 'unknown-pragmas', 'ignored-attributes',
            'tautological-pointer-compare', 'pointer-bool-conversion', 'missing-braces')), f'-DXNU_TARGET_OS_OSX={not linked:d}', f'-DLINKED={linked:d}', *extra, *include, '-c', str(source), '-o', str(obj)], check=True)
        if rename:
            subprocess.run(['objcopy', *(f'--redefine-sym={f}=core_{f}' for f in listed), str(obj)], check=True)
        objects.append(str(obj))
    park, probe, diagnosis, log = ((top / f'package/{n}').read_text() for n in ('WujiWifiPark.h', 'WujiWifiProbe.cpp', 'BootDiagExport.c', 'BootLog.c'))
    (out / 'kernel.cpp').write_text(WIFI_KERNEL.replace('@head@', between(park, 'namespace {\nstruct nw_wifi_stats wifiCounts()', '\nvoid parkNote(') + '\n}').replace(
        '@tail@', 'namespace {\n' + park[park.index('int parkRequest(uint32_t ask) {'):]).replace('@probe@', probe[probe.index('extern "C" uint32_t wuji_wifi_board_flags(void) {'):]))
    cc('kernel', out / 'kernel.cpp')
    (out / 'diagnosis.c').write_text(WIFI_DIAGNOSIS.replace('@handlers@', between(diagnosis, 'extern int nw_awdl_diag_rxcfg(', "\n// The tablet's sensors")).replace(
        '@declarations@', between(log, 'struct nw_wifi_stats {', 'extern volatile uint32_t native_dpu_stats')).replace('@rows@', between(log, 'if (&wuji_wifi_counts) {', 'uint32_t f[10] = {0};')))
    cc('diagnosis', out / 'diagnosis.c')
    if not linked:
        cc('side', top / 'package/WujiWifiComponent.c', interface)
        for state in ('good', 'interface', 'failed', *(f'size{n}' for n in range(len(WIFI_STRUCTURES)))):
            extra, body = [], '#include "wifi/WujiWifiKext.c"\n'
            if state == 'failed':
                body = 'WUJI_KEXT("wuji.component.wifi", "1.0", 5);\n'
            elif state.startswith('size'):
                structure, changed = WIFI_STRUCTURES[int(state[4:])], 0
                word = 'uint32_t' if structure in FOURS else 'uint64_t'   # as little as its size can grow by
                for folder in include[1::2][1:4]:
                    for header in [*Path(folder).glob('ArmSmmu4K*.h'), *Path(folder).glob('nw_*.h'), *(Path(folder) / n for n in ('WujiWifiComponent.h', 'WujiWifi.h', 'QcomRpmh.h', 'WujiMemory.h', 'WujiWcnPower.h'))]:
                        if header.exists():
                            text = header.read_text()
                            more = re.sub(rf'^((?:typedef )?struct {structure} ?\{{)', rf'\1 {word} more;', text, flags=re.M)
                            if more == text:   # without a tag its name is at the end
                                more = re.sub(rf'typedef struct ?\{{([^{{}}]*(?:\{{[^{{}}]*\}}[^{{}}]*)*)\}} ?{structure};', rf'typedef struct {{ {word} more; \1}} {structure};', text)
                            changed += more != text
                            write(out / state / header.name, more)
                for header in ('Sm8850Rpmh.h', 'Sm8850GeniUart.h'):
                    write(out / state / 'Sm8850Platform' / header, (top / 'package/Sm8850Platform' / header).read_text())
                write(out / state / 'WujiComponent.h', (top / 'package/WujiComponent.h').read_text())
                if changed != 1:
                    raise RuntimeError(f'{structure} is in {changed} headers')
                extra = ['-I', str(out / state)]
            hashed = theirs if state != 'interface' else f"{theirs[:-4]}{int(theirs[-4], 16) ^ 1:x}ull"
            (out / f'kext-{state}.c').write_text(f'#include "WujiKext.h"\n#define kmod_info kmod_{state}\n{body}')
            include, plain = [*extra, *include], include
            cc(f'kext-{state}', out / f'kext-{state}.c', hashed, rename=True)
            include = plain
    core, through, nothing = played(top)
    sizes = [f'size{n}' for n in range(len(WIFI_STRUCTURES))]
    (out / 'test.c').write_text(WIFI_TEST.replace('@core@', '\n'.join(core)).replace('@through@', '\n'.join(through)).replace('@nothing@', '\n'.join(nothing)).replace('@count@', str(len(core) - 1)).replace(
        '@early@', str(list(listed).index('wuji_wifi_reserve_early'))).replace('@sizes@', ''.join(f', kmod_{s}' for s in sizes)).replace('@addresses@', ''.join(f', &kmod_{s}' for s in sizes)).replace(
        '@names@', ''.join(f', "{s}"' for s in sizes)).replace('there ? through() : nothing(); return 0;}', 'there ? through() : nothing(); return 0;}\n    counting = false;'))
    cc('test', out / 'test.c')
    if linked:
        subprocess.run(['objcopy', *(f'--redefine-sym=core_{f}={f}' for f in listed), objects[-1]], check=True)
    subprocess.run(['clang++', *check, *objects, '-o', str(done) + '.new'], check=True)
    os.replace(str(done) + '.new', done)
    return done


def execute(path, *arguments):
    result = subprocess.run([str(path), *arguments], capture_output=True, text=True, timeout=60)
    return None if not result.returncode else f'exit {result.returncode}: {(result.stderr or result.stdout)[:500]}'


def running(name, cells, *arguments, ipados=False):
    CASES[name] = cells, lambda top: execute(program(top, ipados), *arguments)


for _state, _row in STATES.items():
    for _event, _column in EVENTS.items():
        for _bit in '10':
            running(f'{_state} {_event} {_bit}', ((_row if _bit == '1' else _row + '，没写 0x80', _column),), _state, _event, _bit)
running('iPadOS bit', (('iPadOS，核心在内核里', '开机'),), 'absent', 'boot', '1', ipados=True)
running('iPadOS no bit', (('iPadOS，核心在内核里', '开机'),), 'absent', 'boot', '0', ipados=True)
running('through', (('转接', '每个函数的参数和返回值'),), 'through', '', '1')
running("QcaBluetooth's own test", (('转接', '上游自带的控制器测试'),), 'upstream', '', '1')
running('stop', (('在', '卸载'),), 'stop', '', '1')
running('kept', (('在', '又来一个装错的'),), 'kept', '', '1')

def running_video(name, cells, system, state, event):
    CASES[name] = cells, lambda top: execute(video_program(top, system), state, event)


for _event, _column in VIDEO_EVENTS.items():
    for _state, _row in STATES.items():
        running_video(f'video: {_state} {_event}', ((f'视频，{_row}', _column),), 'macos', _state, _event)
    running_video(f'video: iPadOS without {_event}', (('视频，iPadOS，没写 WUJI_VIDEO', _column),), 'without', 'absent', _event)
    running_video(f'video: iPadOS with {_event}', (('视频，iPadOS，WUJI_VIDEO=1', _column),), 'with', 'absent', _event)

def running_wifi(name, cells, linked, state, event):
    CASES[name] = cells, lambda top: execute(wifi_program(top, linked), state, event)


for _event, _column in WIFI_EVENTS.items():
    for _state, _row in {**{k: v for k, v in STATES.items() if not k.startswith('size')}, **{f'size{n}': '装错：结构大小不同' for n in range(len(WIFI_STRUCTURES))}}.items():
        running_wifi(f'wifi: {_state} {_event}', ((f'Wi-Fi，{_row}', _column),), False, _state, _event)
    running_wifi(f'wifi: iPadOS {_event}', (('Wi-Fi，iPadOS，模块在内核里', _column),), True, 'linked', _event)

V, H, P, W, M = 'package/WujiVideo.c', 'package/WujiVideoComponent.h', 'package/WujiWifiProbe.cpp', 'package/WujiWifiComponent.h', 'package/WujiMemory.c'
C, B, K, T, S = 'package/WujiComponent.h', 'package/WujiBtComponent.h', 'components/WujiKext.h', 'package/WujiBt.cpp', 'scripts/build-wuji-legacy-display-27.py'
NOW = between((REPO / V).read_text(), 'uint64_t        /* the Wi-Fi', '#if WUJI_VIDEO\n/* ----')
MUTATIONS = [
    ('sleep: stale offset', 'package/WujiDeepGpuPort.h', 'state, flags, seq', 'flags, state, seq', 'sleep build'),
    ('sleep: missing export', 'components/exports.txt', '_wuji_gpu_gate_v2 ', '', 'sleep build'),
    ('sleep: missing definition', 'package/WujiGpuPerf.c', 'wuji_gpu_irq_v2(', 'lost_irq(', 'sleep build'),
    ('sleep: no import', 'package/WujiDeepGpu.c', 'REQUIRE_GPU(wuji_gpu_view_v2);', '', 'sleep build'),
    ('sleep: GPU without the port', 'package/WujiGpu.c', '#include "WujiDeepGpuPort.h"', '', 'sleep build'),
    ('sleep: wrong kit path', S, "sleep_flags = ['-fno-jump-tables', '-I', str(ROOT / 'kits/ArmSmmu4K')]", "sleep_flags = ['-fno-jump-tables']", 'sleep build'),
    ('no look for the table', C, 'if (!t) return otherwise; ', '', 'absent boot 1'),
    ('hash not compared', C, 'offer->interface == INTERFACE && ', '', 'interface boot 1'),
    ('sizes not compared', C, '!memcmp(offer->sizes, sizes, sizeof sizes)', 'sizes[0]', 'size0 boot 1'),
    ('only the first size compared', C, 'sizeof sizes);', 'sizeof sizes[0]);', 'size3 boot 1'),
    ('taken although refused', C, 'if (fits) __atomic_store_n(&table, offer, __ATOMIC_RELEASE);', '__atomic_store_n(&table, offer, __ATOMIC_RELEASE); if (fits) ;', 'interface boot 1'),
    ('refused without an error', C, 'return fits ? 0 : 4;', 'return 0;', 'interface boot 1'),
    ('not taken', C, 'if (fits) __atomic_store_n(&table, offer, __ATOMIC_RELEASE);', 'if (fits) ;', 'good boot 1'),
    ('a structure not listed', B, ' S(struct qbt_stats)', '', 'size3 boot 1'),
    ('a function not listed', B, '    F(int, qbt_shutdown, (struct qbt *q), (q), -ENODEV) \\\n', '', 'good boot 1'),
    ('arguments in another order', B, '(q, baud, address, v)', '(q, baud, address + 1, v)', 'through'),
    ('result without the component', B, '(q), UINT64_MAX)', '(q), 0)', 'absent boot 1'),
    ('structure not cleared', B, '(void)memset(info, 0, sizeof *info)', '', 'absent boot 1'),
    ('stop agrees', K, 'return 5;}', 'return 0;}', 'stop'),
    ('start ignores the refusal', K, 'return OFFER;}', '(void)(OFFER); return 0;}', 'interface boot 1'),
    ('early: component not asked for', T, 'if (!wuji_bt_there()) return false;', '', 'absent boot 1'),
    ('early: asked for on iPadOS', T, '#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX\n    if (!wuji_bt_there())', '#if 1\n    if (!wuji_bt_there())', 'iPadOS bit'),
    ('early: bit not looked at', T, ' && (features & WUJI_F_BLUETOOTH);', ';', 'good boot 0'),
    ('early: argument not looked at', T, 'return PE_parse_boot_argn(kArg, &features, sizeof features) &&', 'return PE_parse_boot_argn(kArg, &features, sizeof features) |', 'good no-argument 1'),
    ('start without the look', T, 'extern "C" void wuji_bt_start(void) {\n    if (!wanted()) return;', 'extern "C" void wuji_bt_start(void) {', 'absent step-first 1'),
    ('build: GPL files stay in the kernel', S, "gpl = MACOS and 'GPL' in", "gpl = False and 'GPL' in", 'macOS build'),
    ('build: only one licence line counts', S, "gpl = MACOS and 'GPL' in", "gpl = MACOS and '// SPDX-License-Identifier: GPL' in", 'macOS build'),
    ('build: iPadOS split too', S, "gpl = MACOS and 'GPL' in", "gpl = 'GPL' in", 'iPadOS build'),
    ('build: literals of the component moved', S, '        bt_component.append(obj)\n', '        bt_component.append(obj)\n        data_const_strings(obj)\n', 'macOS build'),
    ('build: an object left out of the archive', S, ".o', *objects]", ".o', *objects[:2]]", 'macOS build'),
    ('build: what a shared header includes left out', S, 'names += sorted(', 'sorted(', 'interface hash'),
    ('build: the hash without the text', S, "(name.encode(), len(text)) + text", "(name.encode(), len(text))", 'interface hash'),
    ('build: the compiler asked without its options', S, "[*flags, '-E', '-MD'", "['-I', str(bt_src / 'include'), '-I', str(WUJI_DEVICE / 'components'), '-E', '-MD'", 'other header: joined -I'),
    ("build: the callers' headers not compared", S, 'require(shared == interface(', 'require(True or shared == interface(', "other header: WujiBt.cpp's path"),
    ('build: the two sides not compared', S, "((compile_c, kernel, recipe, kernel_flags), *callers)", "callers", "other header: beside the component's source"),
    ("build: the component's options on the kernel's side", S, "[*kernel_flags, shared])", "[*flags, shared])", 'bluetooth: stand-ins'),
    ("build: a header left out of the table", S, "ROOT / 'kits/wuji/WujiVideoMedia.h', ROOT", 'ROOT', 'source table'),
    ("build: a component's source left out of the table", S, "'video/WujiVideoKext.c', ", '', 'source table'),
    ("build: the archives' hashes not in the report", S, "    component_sha256=components,\n", '', 'source table'),
    ("build: another hash in the report", S, "component_objects[archive] = sha(archive), ", "component_objects[archive] = sha(OUT / f'Wuji{block}Component.o'), ", 'bluetooth: stand-ins'),
    ('build: conditions allowed', S, "require(re.fullmatch(", "require(True or re.fullmatch(", 'condition: a macro of the build'),
    ('build: a condition on two lines not seen', S, r"text.replace(b'\\\n', b'')", 'text', 'condition: on the next line'),
    ('build: elif not seen', S, "(?:el)?if", "if", 'condition: elif'),
    ('build: the kernel side not linked', S, "    input_objects.append(OUT / f'Wuji{block}Component.o')\n", '', 'macOS build'),
    ('exports: a name missing', 'components/exports.txt', '_strrchr ', '', 'macOS build'),
    ('exports: the registration missing', 'components/exports.txt', '\n_wuji_bt_register', '\n# _wuji_bt_register', 'macOS build'),
    ('hook asks for another name', 'package/LegacyDisplayProbe.cpp', '"wuji.component.bluetooth"', '"wuji.component.bt"', 'hook'),
    ('hook after the first use', 'package/LegacyDisplayProbe.cpp', '    wuji_usb_xdci_start();\n', '    wuji_usb_xdci_start();\n    wuji_wifi_publish_mac();\n    wuji_bt_early();\n', 'hook'),
    ('video: clips without a look for the decoder', V, 'if (clip && !DECODER) {', 'if (false) {', 'video: absent clips'),
    ('video: clips refused after the lock', V, '	if (clip && !DECODER) {\n		return ENOTSUP;\n	}\n	lck_mtx_lock(&vi_lock);\n', '	lck_mtx_lock(&vi_lock);\n	if (clip && !DECODER) {\n		return ENOTSUP;\n	}\n', 'video: absent clips'),
    ('video: the channel offered without a decoder', V, '	if (DECODER) {\n		sysctl_register_oid', '	if (true) {\n		sysctl_register_oid', 'video: absent channel'),
    ('video: a refused component counts', V, '#define DECODER wuji_video_there()', '#define DECODER true', 'video: interface channel'),
    ('video: iPadOS without the decoder', V, '#define DECODER WUJI_VIDEO', '#define DECODER false', 'video: iPadOS with channel'),
    ('video: the votes stay', V, 'const int kept = votes_back();', 'const int kept = 0;', 'video: good selftest'),
    *((f'video: {n} not listed', H, f' S(struct {n})', '', f'video: size{i} boot') for i, n in enumerate(('wuji_media_format', 'wuji_media_picture', 'wuji_video_need', 'wuji_video_buffer'))),
    ('video: a result without the component', H, '(m, cpu, capacity), -1)', '(m, cpu, capacity), 0)', 'video: absent boot'),
    ('video: arguments in another order', H, '(m, index, bytes, tag)', '(m, bytes, index, tag)', 'video: good boot'),
    ('video: arguments mixed up', H, '(f, deadline, wake, context, cancel, m)', '(f, deadline + 1, wake, context, cancel, m)', 'video: good boot'),
    ('video: hook asks for another name', 'package/LegacyDisplayProbe.cpp', '"wuji.component.video"', '"wuji.component.vid"', 'hook'),
    ('video: the core first', 'package/LegacyDisplayProbe.cpp', '    wuji_usb_xdci_start();\n', '    wuji_usb_xdci_start();\n    wuji_video_init();\n', 'hook'),
    ('video build: GPL files stay in the kernel', S, "        if not MACOS:\n            data_const_strings", "        if True:\n            data_const_strings", 'video: macOS build'),
    ('video build: macOS without the channel', S, "VIDEO = MACOS or", "VIDEO =", 'video: macOS build'),
    ('video build: iPadOS always with the decoder', S, "VIDEO = MACOS or os.environ.get('WUJI_VIDEO') == '1'", 'VIDEO = True', 'video: iPadOS build'),
    ('video build: a component on iPadOS', S, "    if MACOS:\n        component('Video'", "    if True:\n        component('Video'", 'video: iPadOS build'),
    ('video build: an object left out of the archive', S, "for src in video_sources], iris_flags,", "for src in video_sources[:5]], iris_flags,", 'video: macOS build'),
    ("video build: the channel's headers not compared", S, "(compile_cpp, channel[0], ['-fno-jump-tables']),", '', "video: the caller's own header"),
    ("video build: the component's options on the kernel's side", S, "[*kernel_flags, shared])", "[*flags, shared])", 'video: stand-ins'),
    ('video exports: a function missing', 'components/exports.txt', '_wuji_video_seal ', '', 'video: macOS build'),
    ('video exports: a name of the kernel missing', 'components/exports.txt', '_crc32 ', '', 'video: macOS build'),
    ('video exports: a name that is not there', 'components/exports.txt', '_wuji_video_seal ', '_wuji_video_seal _wuji_video_seals ', 'video: macOS build'),
    ('wifi: the Wi-Fi bits stay without the component', P, 'if (!wuji_wifi_there()) f &= ', 'if (false) f &= ', 'wifi: absent boot'),
    ('wifi: a refused component counts', P, 'if (!wuji_wifi_there()) f &= ', 'if (!f) f &= ', 'wifi: interface sleep'),
    ('wifi: the stack bit stays', P, '~(WUJI_F_WIFI | WUJI_F_WIFI_SURVEY | WUJI_F_WIFI_STACK)', '~(WUJI_F_WIFI | WUJI_F_WIFI_SURVEY)', 'wifi: absent boot'),
    ('wifi: the bits go on iPadOS too', P, '#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX\n    if (!wuji_wifi_there())', '#if 1\n    if (LINKED)', 'wifi: iPadOS boot'),
    ('wifi: AWDL without the component', P, '(wuji_wifi_board_flags() & (WUJI_F_WIFI | WUJI_F_WIFI_SURVEY | WUJI_F_WIFI_STACK)) == (WUJI_F_WIFI | WUJI_F_WIFI_STACK) &&\n', '', 'wifi: absent awdl'),
    ('wifi: AWDL with one of the two bits', P, 'WUJI_F_WIFI_STACK)) == (WUJI_F_WIFI | WUJI_F_WIFI_STACK) &&', 'WUJI_F_WIFI_STACK)) &&', 'wifi: good awdl'),
    ('wifi: AWDL although the stack stays away', P, '(WUJI_F_WIFI | WUJI_F_WIFI_SURVEY | WUJI_F_WIFI_STACK)) ==', '(WUJI_F_WIFI | WUJI_F_WIFI_STACK)) ==', 'wifi: good awdl'),
    ('wifi: the parking asks the argument itself', 'package/WujiWifiPark.h', 'if (wuji_awdl_on()) return ENOTSUP;', 'if (unsigned awdl = 0; PE_parse_boot_argn(K("awdl"), &awdl, sizeof awdl) && awdl) return ENOTSUP;', 'wifi: absent counts'),
    ('wifi: the parking does not ask', 'package/WujiWifiPark.h', 'if (wuji_awdl_on()) return ENOTSUP;', '', 'wifi: good counts'),
    ('wifi: AWDL with any argument', P, 'sizeof awdl) && awdl == 1;', 'sizeof awdl);', 'wifi: good awdl'),
    ('wifi: a system parameter without the look', 'package/BootDiagExport.c', '!&sheng_wifi_awdl_demand || !wuji_awdl_on()', '!&sheng_wifi_awdl_demand', 'wifi: absent awdl'),
    ('wifi: awdl0 without the look', 'package/ShengEthernet.cpp', 'if (wuji_awdl_on()) {', 'unsigned awdl = 0;\n        if (PE_parse_boot_argn("awdl", &awdl, sizeof awdl) && awdl == 1) {', 'wifi: kernel names'),
    ('wifi: the counters read directly', 'package/WujiWifiPark.h', 'wuji_wifi_counts(&s, nullptr); return s;', 's = nw_wifi_stats; return s;', 'wifi: kernel names'),
    ('wifi: the counters not cleared', 'package/WujiWifiPark.h', 'struct nw_wifi_stats s{};', 'struct nw_wifi_stats s; s.stage = 4;', 'wifi: absent counts'),
    ('wifi: the diagnosis without where', 'package/BootLog.c', 'wuji_wifi_counts(&nw, where);', 'wuji_wifi_counts(&nw, 0);', 'wifi: good counts'),
    ('wifi: the diagnosis with another struct', 'package/BootLog.c', 'uint32_t stage, scans, frames, beacons, bss_seen; int last_err;', 'uint32_t stage, scans, beacons, frames, bss_seen; int last_err;', 'wifi: kernel names'),
    ('wifi: the sleep waits without the Wi-Fi', 'package/WujiWifiPark.h', 'return !(wuji_wifi_board_flags() & WUJI_F_WIFI) || (native', 'return (native', 'wifi: absent sleep'),
    ('wifi: a function not listed', W, '    F(void, nw_wifi_poll, (void), (), ) \\\n', '', 'wifi: kernel names'),
    ('wifi: transmit room missing', W, '    F(unsigned, nw_wifi_tx_room, (void), (), 0) \\\n', '', 'wifi: kernel names'),
    ('wifi: room callback missing', W, '    F(void, nw_wifi_set_tx_room, (void (*cb)(void)), (cb), ) \\\n', '', 'wifi: kernel names'),
    ('wifi: arguments mixed up', W, '(ssid, len, mhz, count)', '(ssid, count, mhz, len)', 'wifi: good through'),
    ('wifi: a result without the component', W, '(maximum), maximum)', '(maximum), 0)', 'wifi: absent through'),
    ('wifi: no error without the component', W, '(ep), ENOTSUP)', '(ep), 0)', 'wifi: absent through'),
    *((f'wifi: {n} not listed', W, f'S(struct {n})' if n.islower() else f'S({n})', '', f'wifi: size{i} boot') for i, n in enumerate(WIFI_STRUCTURES) if n not in ('ArmSmmu4KProgramResult', 'ArmSmmu4KStream')),   # these two are parts of others too
    ('wifi: a kernel header in the board file', 'package/WujiWifi.c', '#include "WujiKernel.h"\n', '#include "WujiKernel.h"\n#include <string.h>\n', 'wifi: kernel names'),
    ('wifi: hook without it', 'package/LegacyDisplayProbe.cpp', '"wuji.component.wifi", ', '', 'hook'),
    ('wifi: the address before the hook', 'package/LegacyDisplayProbe.cpp', '    wuji_usb_xdci_start();\n', '    wuji_usb_xdci_start();\n    wuji_wifi_publish_mac();\n', 'hook'),
    ('wifi: memory: only the address aligned', M, '(2u << 20 >> PAGE_SHIFT) - 1', '0', 'wifi: memory'),
    ('wifi: memory: not contiguous', M, 'how & (WUJI_CONTIGUOUS | WUJI_ALIGNED) ?', 'how & WUJI_ALIGNED ?', 'wifi: memory'),
    ('wifi: memory: waits for pages', M, 'how & WUJI_NOW ? KMA_NOPAGEWAIT : 0', '0', 'wifi: memory'),
    ('wifi: memory: may be freed', M, 'how & WUJI_KEPT ? KMA_PERMANENT : 0', '0', 'wifi: memory'),
    ('wifi: memory: not cleared', M, 'KMA_DATA | KMA_ZERO |', 'KMA_DATA |', 'wifi: memory'),
    ('wifi: memory: a failure handed on', M, 'return error == KERN_SUCCESS ? (void *)at : NULL;', 'return error == 77 ? NULL : (void *)at;', 'wifi: memory'),
    ('wifi: memory: every fourth page', M, 'at += PAGE_SIZE', 'at += 4 * PAGE_SIZE', 'wifi: memory'),
    ('wifi: memory: cached', M, 'VM_WIMG_WCOMB', 'VM_WIMG_IO', 'wifi: memory'),
    ('wifi: memory: the page instead of the byte', M, ' | ((uintptr_t)memory & PAGE_MASK)', '', 'wifi: memory'),
    ('wifi: memory: something where nothing is', M, 'return page ? ', 'return page | 1 ? ', 'wifi: memory'),
    ('wifi: memory: a declaration of the kernel gone', M, 'extern void flush_dcache64(', '// (', 'wifi: memory'),
    ('wifi: a window that is elsewhere', 'package/WujiWifi.c', 'if (pa != w->pa) {', 'if (!pa) {', 'wifi: memory'),
    ('wifi: only the page of a window compared', 'package/WujiWifi.c', 'if (pa != w->pa) {', 'if (pa >> 12 != w->pa >> 12) {', 'wifi: memory'),
    ('wifi: memory: registers that may be merged', M, 'bytes, VM_WIMG_IO)', 'bytes, VM_WIMG_WCOMB)', 'wifi: memory'),
    ('wifi build: the module stays in the kernel', S, "else:\n    data_const_strings(OUT / 'WujiWifi.o')\n", "if True:\n    data_const_strings(OUT / 'WujiWifi.o')\n", 'wifi: macOS build'),
    ('wifi build: a component on iPadOS', S, "if MACOS:\n    data_const_strings(OUT / 'WifiAwdl.o')", "if True:\n    data_const_strings(OUT / 'WujiWifiProbe.o')", 'wifi: iPadOS build'),
    ('wifi build: the board file left out', S, "wifi_objects.insert(0, OUT / 'WujiWifi.o')\n", '', 'wifi: macOS build'),
    ('wifi build: literals stay on iPadOS', S, "else:\n    data_const_strings(OUT / 'WujiWifi.o')\n", 'else:\n', 'wifi: iPadOS build'),
    ('wifi build: the unpatched headers', S, "wifi_flags = ['-I', str(WIFI / 'out/wuji-src/include'),", "wifi_flags = ['-I', str(WIFI / 'include'),", 'wifi: macOS build'),
    ("wifi build: the callers' headers not compared", S, "*((compile_cpp, src, wifi_flags) for src in wifi_users)", "*((compile_cpp, src, wifi_flags) for src in wifi_users[:2])", 'wifi: other header: WifiAwdl.cpp'),
    ("wifi build: the module's headers not looked at", S, "    require(opened == {", "    require(True or opened == {", "wifi: the module's own header"),
    ("wifi build: the component's options on the kernel's side", S, "compile_c(kernel, ", "compile_kext(kernel, ", 'wifi: stand-ins'),
    ("build: the components with debug information", S, "['-target', TRIPLE, '-mkernel', ", "['-target', TRIPLE, '-mkernel', '-g', ", 'macOS build'),
    ("wifi build: the module's shim for everybody", S, "str(ROOT / 'kits/ArmSmmu4K')]   # the patched", "str(ROOT / 'kits/ArmSmmu4K'), '-I', str(WIFI / 'shim/libc')]   # the patched", 'wifi: stand-ins'),
    ('wifi build: a second copy not seen', S, " and not (ROOT / 'kits/wuji' / name).exists()", '', "wifi: the module's own header"),
    ('wifi exports: a name missing', 'components/exports.txt', '_wuji_memory_clean ', '', 'wifi: macOS build'),
    ('wifi exports: the registration missing', 'components/exports.txt', ' _wuji_wifi_register', '', 'hook'),
    ('names: the clock with the decoder only', V, NOW + '#if WUJI_VIDEO\n', '#if WUJI_VIDEO\n' + NOW, 'names: iPadOS'),
    ('names: the memory on macOS only', S, "                     ('WujiMemory', 'bsd/DEVELOPMENT/wuji_ufs.o.json'),", "                     *([('WujiMemory', 'bsd/DEVELOPMENT/wuji_ufs.o.json')] if MACOS else []),", 'names: iPadOS'),
    ('names: a function that the kernel keeps to itself', V, '\nvoid\nwuji_video_flush(', '\nstatic void\nwuji_video_flush(', 'names: iPadOS, WUJI_VIDEO=1'),
    ('names: declared, and not there', V, NOW, 'extern uint64_t wuji_video_now(void);\n', 'names: iPadOS'),
    ('video: an errno of another system', 'package/WujiKernel.h', 'EAGAIN = 35', 'EAGAIN = 11', 'video: kernel names'),
    ('video: an XNU header in the decoder', 'package/WujiVideoDecode.c', '#include "WujiKernel.h"\n', '#include "WujiKernel.h"\n#include <string.h>\n', 'video: kernel names'),
]


def run(task):
    name, changes = task
    try:
        return name, CASES[name][1](tree(changes))
    except (Exception, SystemExit) as error:
        return name, f'{type(error).__name__}: {str(error)[:900]}'


def main():
    for old in WORK.glob('tree*/host-*/test'):   # the programs of an earlier run
        old.replace(old.with_name('test.old'))
    with multiprocessing.get_context('fork').Pool(2) as pool:
        if OPTIONS.mutate:
            tasks = [m for m in MUTATIONS if re.search(OPTIONS.case, f'{m[0]}: {m[4]}')]
            results = pool.map(run, [(m[4], [m[1:4]]) for m in tasks], chunksize=1)
            for m, (_, wrong) in zip(tasks, results):
                print(f"{'caught' if wrong else 'MISSED'}  {m[0]}: {m[4]}: {' '.join((wrong or '').split())[:170]}")
            missed = [m for m, (_, wrong) in zip(tasks, results) if not wrong or re.search('^SystemExit: .* has [0-9]+ times: ', wrong)]
            print(f'{len(tasks) - len(missed)} of {len(tasks)} breaks caught')
            return bool(missed)
        names = [n for n in CASES if re.search(OPTIONS.case, n)]
        first = [n for n in ('through', 'iPadOS bit', 'video: good boot', 'video: iPadOS without boot', 'video: iPadOS with boot', 'wifi: good boot', 'wifi: iPadOS boot') if any(  # they build the programs, the others only run them
            re.match('video|wifi|', n)[0] == re.match('video|wifi|', k)[0] for k in names)]
        results = pool.map(run, [(n, ()) for n in first], chunksize=1)
        if any('CalledProcessError' in (wrong or '') for _, wrong in results):
            return print('\n'.join(f'{name}: {wrong}' for name, wrong in results if wrong)) or 1
        results += pool.map(run, [(n, ()) for n in names if n not in first], chunksize=1)
    failed = [f'{name}: {wrong}' for name, wrong in results if wrong]
    print('\n'.join(failed))
    hits = Counter(cell for name, wrong in results if not wrong for cell in CASES[name][0])
    for (row, column), count in hits.items():
        print(f'  {row} × {column}: {count}')
    print(f'{len(results) - len(failed)} of {len(results)} cases as expected')
    return bool(failed)


if __name__ == '__main__':
    sys.exit(main())
