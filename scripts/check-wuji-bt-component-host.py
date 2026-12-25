#!/usr/bin/env python3
"""Host check of the Bluetooth component: package/WujiComponent.h, WujiBtComponent.[ch], components/, WujiBt.cpp's start and the build script.

usage: check-wuji-bt-component-host.py QCA_BLUETOOTH WORK [--fast] [--case REGEX] [--mutate]
       (WORK: a directory for the objects, not /tmp; llvm-ar, clang and binutils' objcopy are needed)

Runs the Bluetooth part of build-wuji-legacy-display-27.py itself, for macOS and for iPadOS, with the local clang for arm64e. Then the kernel's side,
the component and wuji_bt_early/wuji_bt_start as they stand in WujiBt.cpp run here against QcaBluetooth's model of the controller, with address and
undefined behaviour checks or, with --fast, optimized without them: each state of the component times each event. --mutate breaks one place at a time
and expects the case named with it to fail. Half a minute; --mutate one and a half, two processes."""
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
           'patches/QcaBluetooth/0001-qbt-board-variant-peach.patch', 'scripts/build-wuji-legacy-display-27.py', 'scripts/build-wuji-c.py']
HEADERS = {   # what the sources take from XNU, for the arm64e objects; on the host only the first
    'IOKit/IOLib.h': '#pragma once\n#include <stdarg.h>\n#ifdef __cplusplus\nextern "C"\n#endif\nvoid IOLogv(const char *, va_list);\n',
    'string.h': '#pragma once\n#include <stddef.h>\nvoid *memcpy(void *, const void *, size_t); void *memset(void *, int, size_t); void *memmove(void *, const void *, size_t);\n'
                'int memcmp(const void *, const void *, size_t); size_t strlen(const char *); int strcmp(const char *, const char *);\n'
                'char *strchr(const char *, int); char *strrchr(const char *, int);\n',
    'sys/systm.h': '#pragma once\n#include <stdarg.h>\n#include <string.h>\nint snprintf(char *, size_t, const char *, ...); int vsnprintf(char *, size_t, const char *, va_list);\n',
    'sys/errno.h': '#pragma once\n' + ''.join(f'#define {n} {v}\n' for n, v in dict(ENOENT=2, EIO=5, ENXIO=6, ENOMEM=12, EFAULT=14, EBUSY=16, ENODEV=19, EINVAL=22, ERANGE=34,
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


def build(top, macos, name):
    """The Bluetooth part of the build script, run with stand-ins for its compile helpers and for ar."""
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
        if Path(src).name not in ('qbt_core.c', 'qbt_linux.c', 'btqca.c', 'WujiBtComponent.c', 'WujiBtKext.c'):   # needs XNU's headers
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
                 compile_cpp=lambda src, dst, extra=(): compile_c(src, dst, '', extra, False), input_objects=[], print=lambda *_: None, sha=lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest())
    os.environ['QCA_BLUETOOTH_DIR'] = str(OPTIONS.qca)
    exec(between(script, "WUJI_DEVICE = (ROOT / 'kits/wuji')", '\n# wuji sensors') + between(script, 'qbt_flags = [', "# UniXNU-sheng's touch core"), space)
    return types.SimpleNamespace(**{k: space.get(k) for k in ('input_objects', 'bt_src', 'bt_archive', 'interface', 'data_const_strings')}, compiled=compiled, out=out, root=root)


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
    members = subprocess.check_output(['llvm-ar', 't', b.bt_archive], text=True).split()
    subprocess.run(['llvm-ar', 'x', b.bt_archive], cwd=folder, check=True)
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
    if linked != ['qbt_core.o', 'qbt_linux.o', 'qbt_transport.o', 'btqca.o', 'Sm8850GeniUart.o', 'Sm8850Gcc.o', 'WujiBtCore.o', 'QcaBtFirmware.o', 'WujiBt.o'] or b.bt_archive:
        return f'the kernel gets {linked}'


def hashes(b):
    return [next(x for x in b.compiled[b.out / name][1] if 'INTERFACE' in x) for name in ('WujiBtComponent.o', 'qca-bluetooth/WujiBtKext.o')]


MORE = '\nstruct wuji_more {int more;};\n'   # what another version of a header has
KEXT_PATH, SIDE_PATH, CPP_PATH = "[*qbt_flags, '-I', ", "OUT / 'WujiBtComponent.o', ['-I', ", "kits/wuji/WujiBt.cpp', OUT / 'WujiBt.o', ['-I', "
SHADOWS = {   # where else a compiler finds a header of ours: that part of the build script changed, where, and whether the build stops or only the two hashes differ
    "beside the component's source": ('', '', 'components/bluetooth/WujiBtComponent.h', True),
    'joined -I': (KEXT_PATH, "[f'-I{WUJI_DEVICE}/other', *qbt_flags, '-I', ", 'other/qbt.h', True),
    '-iquote': (KEXT_PATH, "['-iquote', str(WUJI_DEVICE / 'other'), *qbt_flags, '-I', ", 'other/qbt.h', True),
    'kits/ArmSmmu4K before qbt': ('', '', 'macos/kits/ArmSmmu4K/qbt.h', True),
    "WujiBt.cpp's path": (CPP_PATH, CPP_PATH.replace("['-I', ", "['-I', str(WUJI_DEVICE / 'other'), '-I', "), 'other/qbt.h', True),
    "the kernel side's path": (SIDE_PATH, SIDE_PATH.replace("['-I', ", "[f'-I{WUJI_DEVICE}/other', '-I', "), 'other/qbt.h', False),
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
        old, new, path, stops = shadow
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
        if old == CPP_PATH:   # the compiler is asked with the options of the compilation
            text = text.replace("kits/wuji/WujiBt.cpp', flags=['-I', ", "kits/wuji/WujiBt.cpp', flags=['-I', str(WUJI_DEVICE / 'other'), '-I', ")
        script.write_text(text)
        real = plain.bt_src / 'include/qbt.h' if path.endswith('qbt.h') else own / 'package/WujiBtComponent.h'
        write(own / path, real.read_text().replace('#define QBT_H\n', '#define QBT_H' + MORE).replace('#include "qbt.h"\n', '#include "qbt.h"' + MORE))
        try:
            pair = hashes(build(own, True, 'macos'))
        except SystemExit as stop:
            return None if stops and 'WujiBt.cpp is compiled with other headers' in str(stop) else f'stops: {stop}'
        return 'the build goes on' + ', both sides have one hash' * (pair[0] == pair[1]) if stops or pair[0] == pair[1] else None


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


@case('hook', ('构建', 'macOS'))
def _(top):
    """The component starts before the first function that asks for it, under the name it has, and on macOS only."""
    probe = (top / 'package/LegacyDisplayProbe.cpp').read_text()
    body = between(probe, 'void native_legacy_display_late_probe(void) {', '\n}\n')
    name = re.search(r'WUJI_KEXT\("([^"]+)"', (top / 'components/bluetooth/WujiBtKext.c').read_text())[1]
    at = [body.index(x) for x in (f'"{name}"', 'loadKextWithIdentifier(name, false)', '#endif', 'wuji_wifi_publish_mac();', 'wuji_bt_early();')]
    if at != sorted(at) or probe.count(f'"{name}"') != 1 or '#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX\n' not in body[at[0] - 400:at[0]]:
        return f'order {at}'
    listed = (top / 'components/exports.txt').read_text().split()
    if '_wuji_bt_register' not in listed:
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
    interface = next(x for x in b.compiled[b.out / 'WujiBtComponent.o'][1] if 'INTERFACE' in x)
    theirs = next(x for x in b.compiled[b.out / 'qca-bluetooth/WujiBtKext.o'][1] if 'INTERFACE' in x)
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
    ('build: an object left out of the archive', S, "BT_OUT / 'WujiBtKext.o', *bt_component]", "BT_OUT / 'WujiBtKext.o', *bt_component[:2]]", 'macOS build'),
    ('build: what a shared header includes left out', S, 'names += sorted(', 'sorted(', 'interface hash'),
    ('build: the hash without the text', S, "(name.encode(), len(text)) + text", "(name.encode(), len(text))", 'interface hash'),
    ('build: the compiler asked without its options', S, "[*flags, '-E', '-MD'", "['-I', str(bt_src / 'include'), '-I', str(WUJI_DEVICE / 'components'), '-E', '-MD'", 'other header: joined -I'),
    ("build: WujiBt.cpp's headers not compared", S, 'require(not MACOS or bt_interface == ', 'require(True or bt_interface == ', "other header: WujiBt.cpp's path"),
    ('build: conditions allowed', S, "require(re.fullmatch(", "require(True or re.fullmatch(", 'condition: a macro of the build'),
    ('build: a condition on two lines not seen', S, r"text.replace(b'\\\n', b'')", 'text', 'condition: on the next line'),
    ('build: elif not seen', S, "(?:el)?if", "if", 'condition: elif'),
    ('build: the kernel side not linked', S, "    input_objects.append(OUT / 'WujiBtComponent.o')\n", '', 'macOS build'),
    ('exports: a name missing', 'components/exports.txt', '_strrchr ', '', 'macOS build'),
    ('exports: the registration missing', 'components/exports.txt', '\n_wuji_bt_register', '\n# _wuji_bt_register', 'macOS build'),
    ('hook asks for another name', 'package/LegacyDisplayProbe.cpp', '"wuji.component.bluetooth"', '"wuji.component.bt"', 'hook'),
    ('hook after the first use', 'package/LegacyDisplayProbe.cpp', '    wuji_usb_xdci_start();\n', '    wuji_usb_xdci_start();\n    wuji_wifi_publish_mac();\n    wuji_bt_early();\n', 'hook'),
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
        first = ['through', 'iPadOS bit']   # they build the two programs, the others only run them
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
