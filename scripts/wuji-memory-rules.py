#!/usr/bin/env python3
"""Which TB324ZC this is and what RAM it has, from the device tree that its boot loader filled in. Anything unknown stops, nothing is guessed.
usage: wuji-memory-rules.py TREE [--as-12-gb]     TREE is /sys/firmware/fdt of the tablet's Android. Prints one JSON object; exit 0: known, 1: stop.

The rules, their order, their names and their ranges are those of the firmware (uefi-wuji, PlatformSec.c), which asks them again at every start: a test
runs both over the same trees. Needs nothing but Python: the installer takes this one file. Tried on a tablet: 16 GB. 12 and 24 GB are worked out."""
import hashlib, json, re, struct, sys
from pathlib import Path

FORMAT = 1
GIB, MIB, PAGE, MOST = 1 << 30, 1 << 20, 4096, (1 << 64) - 1      # MOST: the firmware counts in 64 bits
HIGH, CLEAN = 0x880000000, 0x8C0000000      # where the RAM above 4 GiB starts, and from where on no hole is known
OFFERED = 0x886000000                       # the 96 MiB before it are Android's lcp_dare pool: described to nobody
AS_12_GB = 0xAFFE00000                      # the end of the RAM to a firmware with try=3
HEAD = 192 * MIB + 24 * GIB // 64           # in one piece from OFFERED on: the kernel with what is loaded with it, and 1/64 of the largest window (DARWIN_WINDOW_RESERVE)
LOADER = 0x886004000, 0x4000                # where DarwinBoot starts the kernel's window, and how far it ends past the RAM
ROOM = 96                                   # ranges of a kind the firmware has room for
MARK = re.compile(rb'WUJI-RAM more=([0-3]) try=([0-3])\0')      # in a firmware that asks these rules: its WUJI_MORE_RAM and WUJI_RAM_TRY
WHY = {'NO-FDT': 'no device tree that can be read', 'NO-DDR': 'the boot loader left /ddr-regions empty', 'NO-MEMORY': 'no /memory above or below 4 GiB',
       'SIZE': 'the RAM is not 12, 16 or 24 GiB', 'BANK0': 'the low bank is not 2 GiB at 80000000', 'BANKS': 'the high banks do not follow each other from 880000000',
       'ORDER': '/memory overlaps or is not in pages', 'LOW': "/memory below 4 GiB is not this tablet's", 'RESERVED': "/reserved-memory is not this tablet's (another ROM?)",
       'TOP': '/memory does not end at the top of the RAM', 'HOLES': 'a hole above 4 GiB where none is known'}
# /memory below 4 GiB, as the boot loader fills it: base and size in hex.
LOW = [tuple(int(x, 16) for x in r.split('+')) for r in '''81960000+a0000 81a60000+1a0000 81cf4000+c000 82478000+28000 82600000+100000 82800000+2200000 8a980000+80000
    9959c000+64000 9ce80000+2e00000 9ffe0000+70000 a0910000+a70000 a5a00000+1e3d0000 c4800000+13000000 d79c0000+40000 d7c00000+400000 dfda0000+1fa60000'''.split()]
# The nodes of /reserved-memory with an address, without what follows the @.
RESERVED = [(int(b, 16), int(s, 16), name) for b, s, name in (r.replace('+', ' ').split() for r in '''80000000+e00000 gunyah_hyp_region, 80e00000+400000 reserved_region,
    81200000+200000 cpucp_pdp_region, 81a00000+60000 xbl_dtlog_region, 81c00000+60000 aop_image_region, 81c60000+20000 aop_cmd_db_region, 81c80000+74000 aop_tme_uefi_merged_region,
    81d00000+200000 smem_region, 81f00000+100000 pdp_ns_shared_region, 82000000+380000 cpucp_scandump_region, 82380000+20000 adsp_mhi_region, 823a0000+40000 soccp_sdi_region,
    823e0000+80000 pmic_minii_dump_region, 82460000+18000 qup_fw_region, 824a0000+100000 pvm_fw_region, 82700000+100000 tz_stat_region, 82800000+2000000 qdss_apps_region,
    84a00000+5500000 dsm_partition_1_region, 89f00000+a80000 dsm_partition_2_region, 8aa00000+eb00000 mpss_region, 99500000+80000 q6_mpss_dtb_region, 99580000+10000 ipa_fw_region,
    99590000+a000 ipa_gsi_region, 9959a000+2000 gpu_microcode_region, 99600000+800000 camera_region, 99e00000+800000 camera_2_region, 9a600000+800000 video_region,
    9ae00000+700000 cvp_region, 9b500000+1900000 cdsp_region, 9ce00000+80000 q6_cdsp_dtb_region, 9fc80000+40000 spu_secure_shared_memory_region,
    9fcc0000+40000 spu_secure_shared_memory_region, 9fd00000+2e0000 spss_region_region, a0050000+80000 dcp_dtb_region, a00d0000+300000 dcp_region, a03d0000+500000 soccp_region,
    a08d0000+40000 soccp_dtb_region, a1380000+80000 q6_adsp_dtb_region, a1400000+4600000 adspslpi_region, c3dd0000+a30000 hypervisor_extended_heap_region, d7800000+1c0000 xbl_ramdump_region,
    d7a00000+200000 global_sync_region, d8000000+800000 tz_merged_region, f3800000+4000000 trust_ui_vm_region, f7c00000+4c00000 oem_vm_region, fc800000+2b00000 splash_region,
    ff800000+800000 llcc_lpi_region, 880000000+6000000 lcp_dare_region'''.split(','))]


def fdt_nodes(fdt):
    """{path: {property: bytes}} of a flattened device tree."""
    at, strings = struct.unpack_from('>II', fdt, 8)
    nodes, path = {}, []
    while True:
        token, = struct.unpack_from('>I', fdt, at)
        at += 4
        if token == 1:
            end = fdt.index(b'\0', at)
            path.append(fdt[at:end].decode())
            nodes['/'.join(path)] = {}
            at = (end + 4) & ~3
        elif token == 2:
            path.pop()
        elif token == 3:
            size, name = struct.unpack_from('>II', fdt, at)
            name = fdt[strings + name:fdt.index(b'\0', strings + name)].decode()
            nodes['/'.join(path)][name] = fdt[at + 8:at + 8 + size]
            at = (at + 8 + size + 3) & ~3
        elif token == 9:
            return nodes
        elif token != 4:
            raise ValueError('damaged FDT')


def ranges(data, name=''):
    """[(base, size, name)] of pairs of big-endian 64-bit numbers, without the empty ones."""
    return [(a, n, name) for a, n in struct.iter_unpack('>QQ', data[:len(data) // 16 * 16]) if n]


def read_tree(fdt):
    """What the rules look at, each sorted: /memory, /ddr-regions, the nodes of /reserved-memory that have an address."""
    magic, size, struct_, _, reserve, version, oldest = struct.unpack_from('>7I', fdt)
    if magic != 0xD00DFEED or not 40 <= size <= min(len(fdt), 2 * MIB) or struct_ % 4 or reserve % 8 or version < 16 or oldest > 17:
        raise ValueError('not a whole device tree')
    nodes = fdt_nodes(fdt)
    found = ([r for path, p in nodes.items() if re.fullmatch('/memory(@[^/]*)?', path) for r in ranges(p.get('reg', b''))],
             [r for key, value in nodes.get('/ddr-regions', {}).items() if key.startswith('region') for r in ranges(value[:16])],     # then come the chips
             [r for path, p in nodes.items() if re.fullmatch('/reserved-memory/[^/]+', path) for r in ranges(p.get('reg', b''), path.split('/')[2])])
    if max(map(len, found)) > ROOM:
        raise ValueError(f'more than {ROOM} ranges of a kind')
    return [sorted(r) for r in found]


def unlike(got, want):
    """Where two sorted lists first differ: (want, got), or None."""
    nothing = (0, 0, 'nothing')
    for i in range(max(len(got), len(want))):
        w, g = want[i] if i < len(want) else nothing, got[i] if i < len(got) else nothing
        if w[:2] != g[:2] or g[2] != w[2] and not g[2].startswith(w[2] + '@'):
            return w, g
    return None


def capacity(ddr): return min(sum(s for _, s, _ in ddr), MOST)


def rules(memory, ddr, reserved, low=LOW):
    """(code, what it should be, what it is) of the first rule that is broken, or ('OK', GiB, the banks above 4 GiB)."""
    total, below, high = capacity(ddr), [r for r in memory if r[0] < 4 * GIB], [r for r in memory if r[0] >= 4 * GIB]
    if not ddr: return 'NO-DDR', None, None
    if not below or not high: return 'NO-MEMORY', None, None
    if total not in (12 * GIB, 16 * GIB, 24 * GIB): return 'SIZE', None, None
    end = 2 * GIB
    for i, got in enumerate(ddr):
        want = (end, got[1] if i else 2 * GIB, '')
        if got != want: return 'BANKS' if i else 'BANK0', want, got
        end = got[0] + got[1] if i else HIGH
    end = 0
    for got in memory:
        if (got[0] | got[1]) % PAGE or got[0] < end or got[0] + got[1] > MOST: return 'ORDER', (end, 0, 'or higher'), got
        end = got[0] + got[1]
    for code, is_, should in (('LOW', below, [(*r, '') for r in low]), ('RESERVED', reserved, RESERVED)):
        if other := unlike(is_, should): return code, *other
    last, top = memory[-1], HIGH + total - 2 * GIB
    if last[0] + last[1] != top: return 'TOP', (last[0], top - last[0], ''), last
    end, gaps, holes, banks = HIGH, 0, 0, []
    for base, size, _ in high:
        gap = base - end; gaps += gap > 0; holes += gap
        if gap and (not banks or gaps > 4 or holes > 256 * MIB or base > CLEAN or end < OFFERED + HEAD and base > OFFERED):      # the last: LOADER starts there
            return 'HOLES', (end, 0, 'no hole'), (end, gap, 'hole')
        if gap or not banks: banks.append([base, base])
        end = banks[-1][1] = base + size
    banks[-1][1] -= 2 * MIB      # whole MiB, and the last two stay out: Android itself reserves the last page
    banks = [((a + MIB - 1) // MIB * MIB, b // MIB * MIB) for a, b in banks]
    return 'OK', total // GIB, [(a, b) for a, b in banks if a < b]


def spans(banks): return ' '.join(f'{a:#x}-{b:#x}' for a, b in banks)


def recognize(fdt, as_12_gb=False):
    """The JSON object. Known: code OK, and what a start of the all-banks layout has to show. Else the code, why, and where a range is wrong, want and got."""
    found = {'format': FORMAT, 'code': 'NO-FDT', 'why': WHY['NO-FDT'], 'tree_sha256': hashlib.sha256(fdt).hexdigest()}
    try:
        tree = read_tree(fdt)
    except (struct.error, ValueError, IndexError, KeyError) as e:
        return {**found, 'why': f"{found['why']}: {e}"}
    code, want, got = rules(*tree)
    if code != 'OK':
        said = {key: f'{r[0]:#x}-{r[0] + r[1]:#x} {r[2]}'.rstrip() for key, r in (('want', want), ('got', got)) if r}
        return {**found, 'code': code, 'why': WHY[code], 'ram_mib': capacity(tree[1]) // MIB, **said}
    banks = [(a, min(b, AS_12_GB)) for a, b in got] if as_12_gb else got
    offered = [(max(a, OFFERED), b) for a, b in banks if b > OFFERED]
    window = offered[-1][1] + LOADER[1] - LOADER[0]
    excluded = (sum(b[0] - a[1] for a, b in zip(offered, offered[1:])) + LOADER[1]) // PAGE
    return {**found, 'code': 'OK', 'why': '', 'gib': want, 'ram_mib': want * 1024, 'as_12_gb': as_12_gb, 'banks': spans(offered), 'window_start': f'{LOADER[0]:#x}',
            'window_size': f'{window:#x}', 'pages_excluded': excluded, 'hw_memsize': window - excluded * PAGE, 'memfill_mib': 4096 if as_12_gb or want == 12 else 6144}


def described(banks, more):
    """[(name, base, end, EFI memory type)] that a firmware with WUJI_MORE_RAM=more adds to its table for these banks (PlatformSec.c, FillTable)."""
    parts = [(lo, hi) for a, b in (tuple(int(x, 16) for x in part.split('-')) for part in banks.split()) for lo, hi in ((a, min(b, CLEAN)), (max(a, CLEAN), b)) if lo < hi]
    low = [r for r in parts if r[0] < CLEAN and more]
    return [(f'High_RAM_{i}', *r, 4 if more == 1 else 7) for i, r in enumerate(low, 1)] + [('HLOS_High_RAM', *r, 7) for r in parts if r[0] >= CLEAN]


if __name__ == '__main__':
    if len(sys.argv) not in (2, 3) or sys.argv[2:] not in ([], ['--as-12-gb']):
        sys.exit(__doc__)
    result = recognize(Path(sys.argv[1]).read_bytes(), len(sys.argv) == 3)
    print(json.dumps(result, indent=1))
    sys.exit(result['code'] != 'OK')
