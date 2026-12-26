"""Check a wuji lab window against a captured Android memory map, offline.

Only a necessary condition. Does not infer a SKU, validate UEFI ownership,
enable a new profile or authorize using an image on a different device.
"""
import argparse
import hashlib
import mmap
import subprocess
import re
import struct
from pathlib import Path

BASE = 0x8C0000000
MIB = 1 << 20
MARGIN = 256 * MIB
OWNED = (12 << 30, 0x32FE00000)      # board.toml owned_memory_size: before 2026-12-22, and now


def coverage_end(entries):
    end = BASE
    for lo, hi in sorted(entries):
        if lo > end:
            break
        end = max(end, hi)
    return end


def limit(dt, system, excluded):
    end = min(coverage_end(dt), coverage_end(system))
    for lo, hi in excluded:
        if hi > BASE:
            end = min(end, max(BASE, lo))
    return end


def read_map(directory):
    dt, denied = [], []
    for lo, length in struct.iter_unpack('>QQ', (directory / 'reg.bin').read_bytes()):
        if lo + length > 1 << 64:
            raise ValueError('invalid DT range')
        if length:
            dt.append((lo, lo + length))
    for line in (directory / 'reserved.txt').read_text().splitlines():
        _, start, stop = line.split()
        a, b = int(start, 0), int(stop, 0)
        if a > b:
            raise ValueError('reversed reserved-memory range')
        if a < b:
            denied.append((a, b))
    if not denied:
        raise ValueError('missing DT reservations')
    return check_iomem(dt, denied, (directory / 'iomem.txt').read_text())


def check_iomem(dt, denied, text):
    system = []
    for line in text.splitlines():
        # Indented lines are what this Linux put into its RAM (its memmap, from the top of the bank); the firmware's own
        # reservations are top-level lines or in denied, from the device tree's nodes and its memory reservation block.
        if not line.strip() or line[0] == ' ':
            continue
        m = re.fullmatch(r'\s*([0-9a-fA-F]+)-([0-9a-fA-F]+)\s*:\s*(.+)', line)
        if not m:
            raise ValueError('invalid iomem line')
        a, b = int(m[1], 16), int(m[2], 16) + 1
        if b <= a:
            raise ValueError('invalid iomem range')
        (system if m[3] == 'System RAM' else denied).append((a, b))
    return limit(dt, system, denied)


def memreserve(fdt):
    """What the bootloader itself reserved: the FDT's memory reservation block, which no reserved-memory node shows."""
    if len(fdt) < 40 or fdt[:4] != b'\xd0\x0d\xfe\xed':
        raise ValueError('not an FDT')
    entries, at = [], struct.unpack_from('>I', fdt, 16)[0]
    while True:
        if at + 16 > len(fdt):
            raise ValueError('the FDT memory reservation block has no end')
        start, size = struct.unpack_from('>QQ', fdt, at)
        if not (start or size):
            return entries
        entries.append((start, start + size))
        at += 16


def check_arguments(data):
    """This check cannot verify a trial's board, firmware or kernel."""
    lines = re.findall(rb'\nargs = "([^"\n]*)"', data)
    if len(lines) != 1:
        raise SystemExit(f'REJECT: {len(lines)} lines of arguments')
    given = lines[0].decode().split()
    # The kernel takes 02, 0x2 and the bare name for numbers as well, and one of two: each is there once, as it is compared below.
    for name, value in (('wuji-sleep', '[012]'), ('awdl', '[01]'), ('wuji-outside', '.*')):
        said = [a for a in given if a.split('=')[0] == name]
        if len(said) > 1 or said and not re.fullmatch(f'{name}=({value})', said[0]):
            raise SystemExit(f'REJECT: {" ".join(said)}: once, and a plain number')
    if set(given) & {'wuji-sleep=1', 'wuji-sleep=2'}:
        if set(given) & {'awdl=1', 'wuji-outside=check', 'wuji-outside=adopt', 'wuji-stage=C', 'wuji-stage=D'}:
            raise SystemExit('REJECT: this image cannot combine sleep with AWDL or memory below 4 GiB')
        timers = [a for a in given if a.split('=')[0] == 'wuji-autoreset']
        if timers and timers != ['wuji-autoreset=14400']:
            raise SystemExit('REJECT: unverified sleep timer')


def check_boot(image, serial):
    """Refuse the expanded ADT on an unverified Android layout before clearing logs."""
    with image.open('rb') as f, mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) as data:
        check_arguments(data)
        def attribute(key, value):
            return data.find(key.ljust(32, b'\0') + struct.pack('<IQ', 8, value)) >= 0
        found = [(size, attribute(b'darwinboot-memory-size', size), attribute(b'dram-size', size + MARGIN)) for size in OWNED]
        found = [f for f in found if any(f[1:])]
        if not found:
            return
        if len(found) != 1 or not all(found[0]) or not attribute(b'dram-base', BASE):
            raise SystemExit('REJECT: inconsistent Wuji 16 GB ADT')
        owned = found[0][0]
    if not serial:
        raise SystemExit('REJECT: start the 16 GB RAM boot from Android for the memory check')

    def read(path):
        return subprocess.check_output(['adb', '-s', serial, 'exec-out',
                                        "su -c 'cat " + path + "'"], timeout=12)

    reg = read('/proc/device-tree/memory/reg')
    # Exact 16 GB DT layout used in the 24A446 trials. Recheck movable reservations below.
    if hashlib.sha256(reg).hexdigest() != '6211c6413daba8443ba83fb1e4cde9997384d31029147737194bacce2076db71':
        raise SystemExit('REJECT: unverified physical RAM map, do not boot the 16 GB image')
    dt = [(a, a + n) for a, n in struct.iter_unpack('>QQ', reg)]
    # Every fixed reservation has a "reg" of <address size> pairs, two cells each.
    fixed = read('/proc/device-tree/reserved-memory/*/reg')
    if not fixed or len(fixed) % 16:
        raise SystemExit('REJECT: cannot read the reserved-memory nodes')
    denied = [(a, a + n) for a, n in struct.iter_unpack('>QQ', fixed)]
    # Where this bootloader puts a ramdisk: ours goes the same way, and must not land in the high bank.
    initrd = [read('/proc/device-tree/chosen/linux,initrd-' + end) for end in ('start', 'end')]
    if any(len(x) not in (4, 8) for x in initrd):
        raise SystemExit('REJECT: cannot read where the bootloader puts the ramdisk')
    denied.append(tuple(int.from_bytes(x, 'big') for x in initrd))
    try:
        end = check_iomem(dt, denied + memreserve(read('/sys/firmware/fdt')), read('/proc/iomem').decode())
    except ValueError as e:
        raise SystemExit(f'REJECT: {e}')
    if end < BASE + owned + MARGIN:
        raise SystemExit('REJECT: Android RAM does not cover the expanded high bank')
    print(f'Wuji 16 GB map and {owned >> 20} MiB plus loader headroom checked')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--boot', action='store_true', help='check a RAM boot image against live Android')
    parser.add_argument('--serial', default='')
    parser.add_argument('capture', type=Path)
    parser.add_argument('gib', type=int, nargs='?', choices=(6, 8, 10, 12))
    args = parser.parse_args()
    if args.boot:
        check_boot(args.capture, args.serial)
        raise SystemExit(0)
    if args.gib is None:
        parser.error('offline checking requires a window in GiB')
    end = read_map(args.capture)
    required = BASE + (args.gib << 30) + MARGIN
    print(f'base={BASE:#x}, contiguous_end={end:#x}, required_end={required:#x}')
    if end < required:
        raise SystemExit('REJECT: window plus margin not fully covered')
    print(f'Android map covers {args.gib} GiB + 256 MiB, headroom={(end-required)/MIB:.2f} MiB')
