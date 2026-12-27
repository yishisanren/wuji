#!/usr/bin/env python3
"""Host + mutation + arm64 compile test for macos-0126-wuji-owner-stamp.patch.

Usage:
  XNU_DIR=<replayed xnu with macos-series> python3 -I scripts/check-owner-stamp-host.py STAMP_SH
"""
import hashlib, json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
XNU = Path(os.environ['XNU_DIR']).resolve()
STAMP_SH = Path(sys.argv[1]).resolve()
OUT = Path(os.environ.get('OUT_DIR', str(ROOT / 'out/owner-stamp-host'))).resolve()

UFS = (XNU / 'bsd/dev/wuji_ufs.c').read_text()

# 1. Assert probe ordering: GPT userdata_first -> wuji_stamp_check() -> SHNGROOT -> ready release.
probe = UFS[UFS.index('wuji_ufs_probe(void)'):UFS.index('wuji_ufs_rootdev(dev_t *dev)')]
p_gpt = probe.index('wuji_userdata_first = first;')
p_stamp = probe.index('wuji_stamp_check();')
p_shng = probe.index('/* Sanity check: the pinned image starts with the SHNGROOT manifest. */')
p_ready = probe.index('os_atomic_store(&wuji_ufs.ready, TRUE, release);')
assert 0 < p_gpt < p_stamp < p_shng < p_ready, (p_gpt, p_stamp, p_shng, p_ready)

# 2. Extract real patched kernel code slices from bsd/dev/wuji_ufs.c.
def slice_between(text, start_marker, end_marker):
    a = text.index(start_marker)
    b = text.index(end_marker, a)
    return text[a:b]

le32_fn = slice_between(UFS, 'static uint32_t\nufs_gpt_le32', 'static uint64_t\nufs_gpt_le64')
map_fn = slice_between(UFS, 'static const struct wuji_vud_segment *\nwuji_map_run', 'static int\nufs_read_file_blocks')
stamp_fns = slice_between(UFS, '/* ---- owner stamp check', '/* ---- probe and registration')
log_defs = slice_between(UFS, '#define WUJI_LOG_FILE_BLOCKS', '/* One FUA WRITE(10)')
log_write = slice_between(UFS, 'static int\nwuji_log_write', 'static void wuji_log_flush_body')
log_flush = slice_between(UFS, '/* wuji_log_lock held. */\nstatic void\nwuji_log_flush_body', 'void wuji_log_flush_final')

KERNEL = '\n'.join([le32_fn, map_fn, stamp_fns, log_defs, log_write, log_flush])

# 3. Generate test vectors using the REAL shared stamp.sh (proves script <-> kernel format agreement).
OUT.mkdir(parents=True, exist_ok=True)
VECTORS = [
    # Vector 0: synthetic table and a head containing zero, percent, backslash and high bytes.
    ('58a40df0548a10d9e94a26f5d8b2b2f038a5d0badb5bf331e79f03915160f4f5',
     bytes([0x00, 0x01, 0x25, 0x5c, 0x7f, 0x80, 0xfe, 0xff]) * 512),
    # Vector 1: synthetic table_sha256 with boundary bytes
    ('0001255c7f80feff0001255c7f80feff0001255c7f80feff0001255c7f80feff',
     bytes((i * 37 + 13) & 0xff for i in range(4096))),
]

vec_paths = []
for idx, (tsha_hex, head_bytes) in enumerate(VECTORS):
    hsha_hex = hashlib.sha256(head_bytes).hexdigest()
    r = subprocess.run(['sh', str(STAMP_SH), tsha_hex, hsha_hex], capture_output=True, check=True)
    assert len(r.stdout) == 4096, f'stamp.sh produced {len(r.stdout)} bytes'
    sb = OUT / f'stamp-{idx}.bin'
    hb = OUT / f'head-{idx}.bin'
    tb = OUT / f'tsha-{idx}.bin'
    sb.write_bytes(r.stdout)
    hb.write_bytes(head_bytes)
    tb.write_bytes(bytes.fromhex(tsha_hex))
    vec_paths.append((sb, hb, tb))

CASES = [
    'good', 'zero', 'bad_magic', 'old_ver', 'new_ver', 'bad_reserved',
    'bad_pad', 'bad_self', 'bad_table', 'head_changed', 'read_fail',
    'head_read_fail', 'unmapped', 'log_forbid_8191', 'log_wrap',
]

# Every check in the kernel must be caught when mutated / removed.
BROKEN = [
    ('!wuji_map_run(WUJI_VUD_BLOCKS + WUJI_STAMP_BLOCK, 1, &lba, &run) || run != 1', '0', 'unmapped'),
    ('ufs_read_blocks(lba, 1, buf) != 0', '0', 'read_fail'),
    ('memcmp(buf, "WUJISTMP", 8) != 0', '0', 'bad_magic'),
    ('z == 0 ? "owner stamp: missing" : "owner stamp: bad magic"', '((void)z, "owner stamp: bad magic")', 'zero'),
    ('ufs_gpt_le32(buf + 8) != WUJI_STAMP_VERSION', '0', 'old_ver'),
    ('ufs_gpt_le32(buf + 12) != 0', '0', 'bad_reserved'),
    ('if (buf[i] != 0) { return "owner stamp: bad padding"; }', 'if (0) { return "owner stamp: bad padding"; }', 'bad_pad'),
    ('!wuji_stamp_sha_eq(buf + 80, buf, 80)', '0', 'bad_self'),
    ('memcmp(buf + 16, wuji_fill()->row_sha256, 32) != 0', '0', 'bad_table'),
    ('ufs_read_blocks(wuji_userdata_first, 1, head) != 0', '0', 'head_read_fail'),
    ('!wuji_stamp_sha_eq(buf + 48, head, WUJI_UFS_BLOCK)', '0', 'head_changed'),
    ('if (&boot_reset_watchdog_stop) boot_reset_watchdog_stop();', '', 'zero'),
    ('#define WUJI_LOG_RING_BLOCKS (WUJI_STAMP_BLOCK - 1)', '#define WUJI_LOG_RING_BLOCKS (WUJI_LOG_FILE_BLOCKS - 1)', 'log_wrap'),
    ('file_block >= WUJI_STAMP_BLOCK || blocks > WUJI_STAMP_BLOCK - file_block',
     'file_block >= WUJI_LOG_FILE_BLOCKS || blocks > WUJI_LOG_FILE_BLOCKS - file_block', 'log_forbid_8191'),
]

def build(folder, text):
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'owner_stamp_kernel.inc').write_text(text)
    cmd = ['clang', '-std=gnu11', '-O1', '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
           '-Wall', '-Werror', '-Wno-unused-function', '-Wno-unused-variable',
           f'-I{folder}', f'-I{XNU / "bsd/dev"}',
           str(ROOT / 'package/tests/owner_stamp_host.c'), '-o', str(folder / 'test')]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        raise SystemExit(r.stderr)
    return folder / 'test'

def run_case(exe, case, vec_idx=0, extra=()):
    sb, hb, tb = vec_paths[vec_idx]
    return subprocess.run([str(exe), case, str(sb), str(hb), str(tb), *extra],
                          capture_output=True, text=True, timeout=30,
                          env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})

# 4. Run all good & negative cases on all vectors + verify wuji-log-read.py decoding after wrap.
good_exe = build(OUT / 'good', KERNEL)
with ThreadPoolExecutor(4) as pool:
    for v_idx in range(len(VECTORS)):
        futs = [(c, pool.submit(run_case, good_exe, c, v_idx)) for c in CASES]
        for c, f in futs:
            r = f.result()
            if r.returncode != 0:
                raise SystemExit(f'FAIL vec={v_idx} case={c}: {r.stderr}')

# Verify wrapped log dump decodes cleanly with wuji-log-read.py (must use header ring_bytes = 8190*4096).
log_dump = OUT / 'con-wrapped.bin'
log_txt = OUT / 'con-wrapped.txt'
r = run_case(good_exe, 'log_wrap', 0, (str(log_dump),))
assert r.returncode == 0, r.stderr
dec = subprocess.run(['python3', '-I', str(ROOT / 'scripts/wuji-log-read.py'), str(log_dump), str(log_txt)],
                     capture_output=True, text=True, check=True)
hdr = json.loads(dec.stdout)
assert hdr['ring_bytes'] == 8190 * 4096 and hdr['wrapped'] is True and hdr['final'] is True, hdr
txt = log_txt.read_bytes()
assert len(txt) == 8190 * 4096, len(txt)

# 5. Mutation testing: every single check must turn red when broken.
def check_mutant(item):
    idx, (old, new, case) = item
    assert KERNEL.count(old) == 1, (KERNEL.count(old), old)
    exe = build(OUT / f'mut-{idx}', KERNEL.replace(old, new, 1))
    r = run_case(exe, case, 0)
    assert r.returncode != 0, f'MUTANT NOT CAUGHT #{idx} ({case}): {old}'

with ThreadPoolExecutor(4) as pool:
    list(pool.map(check_mutant, enumerate(BROKEN)))

# 6. Cross-compile check for arm64 (catches type errors like pmap_paddr_t and measures code size).
arm_c = OUT / 'arm64_check.c'
arm_o = OUT / 'arm64_check.o'
arm_c.write_text('''
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef int boolean_t;
#define TRUE 1
#define FALSE 0
#define EINVAL 22
#define MIN(a,b) ((a)<(b)?(a):(b))
#define __offsetof(t, f) __builtin_offsetof(t, f)
#define WUJI_UFS_BLOCK 4096ULL
#define DATA_BYTES (128 * 1024)
#define SHA256_DIGEST_LENGTH 32
typedef struct { uint32_t s[28]; } SHA256_CTX;
extern void SHA256_Init(SHA256_CTX *);
extern void SHA256_Update(SHA256_CTX *, const void *, size_t);
extern void SHA256_Final(uint8_t *, SHA256_CTX *);
extern int memcmp(const void *, const void *, size_t);
#include "wuji_fill.h"
#define WUJI_VUD_BLOCKS ((uint64_t)wuji_fill()->total_blocks)
extern struct { uint8_t *bounce; uint32_t dma_blocks; } wuji_ufs;
extern uint64_t wuji_userdata_first, wuji_userdata_blocks;
extern boolean_t wuji_disk_ready(void);
extern int ufs_read_blocks(uint64_t lba, uint32_t blocks, void *dst);
extern int ufs_write_blocks_fua(uint64_t lba, uint32_t blocks, const void *src);
''' + le32_fn + '\n' + map_fn + '\n' + stamp_fns + '\n' + '''
#define WUJI_LOG_FILE_BLOCKS 8192ULL
#define WUJI_LOG_RING_BLOCKS (WUJI_STAMP_BLOCK - 1)
_Static_assert(WUJI_STAMP_BLOCK == WUJI_LOG_FILE_BLOCKS - 1, "stamp occupies last block of wuji-con.img");
''' + log_write + '\nvoid *keep_syms[] = { (void*)wuji_stamp_check, (void*)wuji_log_write };\n')

r = subprocess.run(['clang', '--target=aarch64-unknown-none-elf', '-Os', '-Wall', '-Werror', '-Wextra',
                    '-Wno-unused-function', f'-I{XNU / "bsd/dev"}', '-c', str(arm_c), '-o', str(arm_o)],
                   capture_output=True, text=True)
if r.returncode:
    raise SystemExit('arm64 compile failed:\n' + r.stderr)
nm = subprocess.run(['llvm-nm', '-S', '--size-sort', str(arm_o)], capture_output=True, text=True, check=True)
sizes = {}
for line in nm.stdout.splitlines():
    parts = line.split()
    if len(parts) >= 4 and parts[3] in ('wuji_stamp_sha_eq', 'wuji_stamp_verdict', 'wuji_stamp_check'):
        sizes[parts[3]] = int(parts[1], 16)
total_bytes = sum(sizes.values())
print(f'owner stamp host test PASS: {len(CASES)} cases x {len(VECTORS)} vectors, {len(BROKEN)} mutants caught, arm64 new code {total_bytes} B ({sizes})')
