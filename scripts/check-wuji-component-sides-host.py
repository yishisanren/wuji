#!/usr/bin/env python3
"""Host check of our components: package/WujiComponent.h, the two sides of each (WujiBtComponent, WujiVideoComponent), the kernel's callers and the build script.

usage: check-wuji-component-sides-host.py QCA_BLUETOOTH WORK [--fast] [--case REGEX] [--mutate]
       (WORK: a directory for the objects, not /tmp; llvm-ar, clang and binutils' objcopy are needed)

Runs the Bluetooth and the video part of build-wuji-legacy-display-27.py itself, for macOS and for iPadOS, with the local clang for arm64e. Then the
kernel's side, the component and wuji_bt_early/wuji_bt_start as they stand in WujiBt.cpp run here against QcaBluetooth's model of the controller, and
kern.wuji_video and kern.vt_paravirt as they stand in WujiVideo.c against a decoder that notes what it is asked, with address and undefined behaviour
checks or, with --fast, optimized without them: each state of the component times each event. --mutate breaks one place at a time and expects the case
named with it to fail. Half a minute; --mutate one and a half, two processes."""
import argparse
import hashlib
import multiprocessing
import os
import re
import shutil
import struct
import subprocess
import sys
import types
from collections import Counter
from pathlib import Path

parser = argparse.ArgumentParser(usage=__doc__)
parser.add_argument('qca', type=lambda a: Path(a).resolve())
parser.add_argument('work', type=lambda a: Path(a).resolve())
parser.add_argument('--fast', action='store_true')
parser.add_argument('--case', default='')
parser.add_argument('--mutate', action='store_true')
OPTIONS = parser.parse_args()
REPO, WORK = Path(__file__).resolve().parents[1], OPTIONS.work / ('fast' if OPTIONS.fast else 'full')
GPL = ['btqca.o', 'qbt_core.o', 'qbt_linux.o']
SOURCES = ['package/WujiComponent.h', 'package/WujiBtComponent.h', 'package/WujiBtComponent.c', 'package/WujiBt.h', 'package/WujiBt.cpp', 'package/WujiLog.h',
           'package/LegacyDisplayProbe.cpp', 'components/WujiKext.h', 'components/bluetooth/WujiBtKext.c', 'components/exports.txt',
           'patches/QcaBluetooth/0001-qbt-board-variant-peach.patch', 'scripts/build-wuji-legacy-display-27.py', 'scripts/build-wuji-c.py',
           *(f'package/{n}' for n in ('WujiVideoComponent.h', 'WujiVideoComponent.c', 'WujiKernel.h', 'WujiAudio.h', 'WujiVideo.h', 'WujiVideo.c', 'WujiVideoCore.h', 'WujiVideoMedia.h',
                                      'WujiVideoMedia.c', 'WujiVideoDecode.c', 'WujiVt.h', 'WujiVtHost.cpp', 'WujiVtParavirt.cpp', 'WujiVtWire.h')), 'components/video/WujiVideoKext.c',
           *(str(p.relative_to(REPO)) for p in sorted((REPO / 'package/qcom_iris').rglob('*.[ch]')))]
GPL_VIDEO = ['IrisBuffers.o', 'IrisHfi.o', 'IrisSession.o', 'WujiVideoDecode.o', 'WujiVideoMedia.o', 'iris_vpu_buffer.o']
HERE = ['qbt_core.c', 'qbt_linux.c', 'btqca.c', 'WujiBtComponent.c', 'WujiBtKext.c', 'WujiVideoComponent.c', 'WujiVideoKext.c', *(f'{n[:-2]}.c' for n in GPL_VIDEO)]   # no header of XNU but those below
HEADERS = {   # what the sources take from XNU, for the arm64e objects; on the host only the first
    'IOKit/IOLib.h': '#pragma once\n#include <stdarg.h>\n#ifdef __cplusplus\nextern "C"\n#endif\nvoid IOLogv(const char *, va_list);\n',
    'string.h': '#pragma once\n#include <stddef.h>\nvoid *memcpy(void *, const void *, size_t); void *memset(void *, int, size_t); void *memmove(void *, const void *, size_t);\n'
                'int memcmp(const void *, const void *, size_t); size_t strlen(const char *); int strcmp(const char *, const char *);\n'
                'char *strchr(const char *, int); char *strrchr(const char *, int);\n',
    'sys/systm.h': '#pragma once\n#include <stdarg.h>\n#include <string.h>\nint snprintf(char *, size_t, const char *, ...); int vsnprintf(char *, size_t, const char *, va_list);\n',
    'sys/errno.h': '#pragma once\n' + ''.join(f'#define {n} {v}\n' for n, v in dict(ENOENT=2, EIO=5, ENXIO=6, ENOMEM=12, EFAULT=14, EBUSY=16, ENODEV=19, EINVAL=22, EFBIG=27, ENOSPC=28, ERANGE=34,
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


def build(top, macos, name, video=None):
    """The Bluetooth part of the build script, or with video, which is WUJI_VIDEO on its command line, the video part; with stand-ins for its compile helpers and for ar."""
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
                extra = [*extra[:extra.index('-E')], '-M', '-MG', '-Wno-unused-command-line-argument']
            else:
                src = top / 'empty.c'
        return subprocess.check_output(['clang', *flags, '-DKERNEL', '-I', str(top / 'kernel'), '-I', str(root / 'kits/wuji'),
                                        *(['-I', str(root / 'kits/ArmSmmu4K')] if cc_only else []), *extra, '-c', str(src), '-o', '-' if '-MG' in extra else str(dst)])

    def run(cmd, **kw):
        cmd = [str(x) for x in cmd]
        return subprocess.check_output(['llvm-ar', '--format=darwin', *cmd[2:]] if cmd[:2] == ['xcrun', 'ar'] else cmd, **kw)

    def require(value, why):
        if not value:
            raise SystemExit(why)
    space = dict(ROOT=root, OUT=out, MACOS=macos, Path=Path, os=os, sys=sys, re=re, struct=struct, shutil=shutil, hashlib=hashlib, compile_c=compile_c, run=run, require=require,
                 llvm=Path('/usr/bin'), compile_cpp=lambda src, dst, extra=(): compile_c(src, dst, '', extra, False), input_objects=[], print=lambda *_: None, sha=lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest())
    os.environ['QCA_BLUETOOTH_DIR'] = str(OPTIONS.qca)
    os.environ['WUJI_VIDEO'] = video or ''
    exec(between(script, "WUJI_DEVICE = (ROOT / 'kits/wuji')", '\n# wuji sensors') + (between(script, 'qbt_flags = [', "# UniXNU-sheng's touch core") if video is None else
                                                                                   between(script, '\nVIDEO = ', '\nqbt_flags = [')), space)
    return types.SimpleNamespace(**{k: space.get(k) for k in ('input_objects', 'bt_src', 'data_const_strings')}, compiled=compiled, out=out, root=root)


CASES = {}


def case(name, *cells):
    def add(function):
        CASES[name] = cells, function
    return add


# ---- the build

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
    for name in GPL:   # the objects of the kernel before the split, but for the move of their literals
        moved = folder / f'moved-{name}'
        moved.write_bytes((folder / name).read_bytes())
        other.data_const_strings(moved)
        if name == 'btqca.o' and moved.read_bytes() == (folder / name).read_bytes():   # the only one with literals
            return f'{name} has its literals moved in the archive'
        size = (other.out / f'qca-bluetooth/{name}').stat().st_size
        if moved.read_bytes()[:size] != (other.out / f'qca-bluetooth/{name}').read_bytes() or moved.read_bytes()[size:].strip(b'\n\0'):
            return f'{name} is not the object that the kernel had'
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


def hashes(b, names=('WujiBtComponent.o', 'WujiBtKext.o')):
    return [next(x for x in next(v for k, v in b.compiled.items() if k.name == name)[1] if 'INTERFACE' in x) for name in names]


MORE = '\nstruct wuji_more {int more;};\n'   # what another version of a header has
FLAGS, CPP = "recipe, flags = 'bsd/DEVELOPMENT/wuji_ufs.o.json', [*flags, ", "compile_cpp, ROOT / 'kits/wuji/WujiBt.cpp', ['-I', "
SHADOWS = {   # where else a compiler finds a header of ours: that part of the build script changed, and where. The build stops: the kernel's callers have other ones
    "beside the component's source": ('', '', 'components/bluetooth/WujiBtComponent.h'),
    'joined -I': (FLAGS, FLAGS.replace('[', "[f'-I{WUJI_DEVICE}/other', "), 'other/qbt.h'),
    '-iquote': (FLAGS, FLAGS + "'-iquote', str(WUJI_DEVICE / 'other'), ", 'other/qbt.h'),
    'kits/ArmSmmu4K before qbt': ('', '', 'macos/kits/ArmSmmu4K/qbt.h'),
    "WujiBt.cpp's path": (CPP, CPP.replace("['-I', ", "['-I', str(WUJI_DEVICE / 'other'), '-I', "), 'other/qbt.h'),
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
        old, new, path = shadow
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
            return None if 'WujiBt.cpp is compiled with other headers than ' in str(stop) else f'stops: {stop}'
        return 'the build goes on'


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
        opened = subprocess.check_output(['clang', '-target', 'arm64e-apple-ios27.0', '-M', '-MG', '-DKERNEL', '-I', str(b.root.parent / 'kernel'), '-I', str(source.parent), *extra, str(source)],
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
    for name in GPL_VIDEO:   # the objects of a kernel with the decoder in it, but for the move of their literals
        moved = folder / f'moved-{name}'
        moved.write_bytes((folder / name).read_bytes())
        b.data_const_strings(moved)
        new, old = moved.read_bytes(), (other.out / name).read_bytes()
        if new[:len(old)] != old or new[len(old):].strip(b'\n\0'):
            return f'{name} is not the object that such a kernel had'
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
    at = [body.index(x) for x in (f'"{name}"', '"wuji.component.video"', 'loadKextWithIdentifier(name, false)', '#endif', 'wuji_wifi_publish_mac();', 'wuji_bt_early();', 'wuji_video_init();')]
    if 'WUJI_KEXT("wuji.component.video", ' not in (top / 'components/video/WujiVideoKext.c').read_text():
        return 'the hook asks for another name'
    if at != sorted(at) or probe.count(f'"{name}"') != 1 or probe.count('"wuji.component.video"') != 1 or '#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX\n' not in body[at[0] - 400:at[0]]:
        return f'order {at}'
    listed = (top / 'components/exports.txt').read_text().split()
    if not {'_wuji_bt_register', '_wuji_video_register'} <= set(listed):
        return 'the registration is not public'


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

V, H = 'package/WujiVideo.c', 'package/WujiVideoComponent.h'
C, B, K, T, S = 'package/WujiComponent.h', 'package/WujiBtComponent.h', 'components/WujiKext.h', 'package/WujiBt.cpp', 'scripts/build-wuji-legacy-display-27.py'
MUTATIONS = [
    ('no look for the table', C, 'if (!t) return otherwise; ', '', 'absent boot 1'),
    ('hash not compared', C, 'offer->interface == INTERFACE && ', '', 'interface boot 1'),
    ('sizes not compared', C, '!memcmp(offer->sizes, sizes, sizeof sizes)', 'sizes[0]', 'size0 boot 1'),
    ('only the first size compared', C, 'sizeof sizes);', 'sizeof sizes[0]);', 'size3 boot 1'),
    ('taken although refused', C, 'if (fits) __atomic_store_n(&table, offer, __ATOMIC_RELEASE);', '__atomic_store_n(&table, offer, __ATOMIC_RELEASE); if (fits) ;', 'interface boot 1'),
    ('refused without an error', C, 'return fits ? 0 : 4;', 'return 0;', 'interface boot 1'),
    ('not taken', C, 'if (fits) __atomic_store_n(&table, offer, __ATOMIC_RELEASE);', 'if (fits) ;', 'good boot 1'),
    ('a structure not listed', B, ' S(qbt_stats)', '', 'size3 boot 1'),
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
    ('build: GPL files stay in the kernel', S, "if MACOS and 'GPL' in", "if False and 'GPL' in", 'macOS build'),
    ('build: only one licence line counts', S, "if MACOS and 'GPL' in", "if MACOS and '// SPDX-License-Identifier: GPL' in", 'macOS build'),
    ('build: iPadOS split too', S, "if MACOS and 'GPL' in", "if 'GPL' in", 'iPadOS build'),
    ('build: literals of the component moved', S, '        bt_component.append(obj)\n', '        bt_component.append(obj)\n        data_const_strings(obj)\n', 'macOS build'),
    ('build: an object left out of the archive', S, "Kext.o', *objects]", "Kext.o', *objects[:2]]", 'macOS build'),
    ('build: what a shared header includes left out', S, 'names += sorted(', 'sorted(', 'interface hash'),
    ('build: the hash without the text', S, "(name.encode(), len(text)) + text", "(name.encode(), len(text))", 'interface hash'),
    ('build: the compiler asked without its options', S, "[*flags, '-E', '-MD'", "['-I', str(bt_src / 'include'), '-I', str(WUJI_DEVICE / 'components'), '-E', '-MD'", 'other header: joined -I'),
    ("build: the callers' headers not compared", S, 'require(shared == interface(', 'require(True or shared == interface(', "other header: WujiBt.cpp's path"),
    ('build: the callers compared with one side only', S, "        for compiler, *what, options in callers:\n", "        for compiler, *what, options in callers if 'Kext' not in src.name else ():\n", "other header: beside the component's source"),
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
    *((f'video: {n} not listed', H, f' S({n})', '', f'video: size{i} boot') for i, n in enumerate(('wuji_media_format', 'wuji_media_picture', 'wuji_video_need', 'wuji_video_buffer'))),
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
    ('video exports: a function missing', 'components/exports.txt', '_wuji_video_seal ', '', 'video: macOS build'),
    ('video exports: a name of the kernel missing', 'components/exports.txt', '_crc32 ', '', 'video: macOS build'),
    ('video exports: a name that is not there', 'components/exports.txt', '_wuji_video_seal ', '_wuji_video_seal _wuji_video_seals ', 'video: macOS build'),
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
        first = [n for n in ('through', 'iPadOS bit', 'video: good boot', 'video: iPadOS without boot', 'video: iPadOS with boot') if any(  # they build the programs, the others only run them
            n.startswith('video') == k.startswith('video') for k in names)]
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
