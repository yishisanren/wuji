#!/bin/bash
# Host test of pandora_gpu_scanout, with the code that maps and unmaps as it is, cut out of WujiGpu.c (wuji_scanout_host.c).
# usage: KIT=<UniXNU kits/ArmSmmu4K> [SRC=DIR] package/tests/wuji_scanout_host.sh      SRC: the sources in DIR instead of this tree's
set -euo pipefail
T=$(cd "$(dirname "$0")" && pwd); P=${SRC:-$T/..}; O=${TMPDIR:-$HOME/.cache}/wuji-scanout-host.$$; mkdir -p "$O"
python3 -I - "$P/WujiGpu.c" > "$O/scanout.inc" <<'PY'
import sys
t = open(sys.argv[1]).read()
def cut(a, b):
    assert t.count(a) == 1 and b in t, (a, b)
    i = t.index(a); return t[i:t.index(b, i)]
print('\n'.join([cut('static ArmSmmu4KMmio smmu_mmio;', '/*\n * Physically contiguous, zeroed, wired for good;').replace('static ArmSmmu4KMmio smmu_mmio;', ''),
    cut('#define GPU_BAD_SMMU', '/* cmd-db aux data'), cut('/*\n * The door (wuji_gpu_hold)', '/*\n * The voting thread is the one') if 'gpu_door(void)' in t else '',
    cut('static bool\nsmmu_map_pages(struct smmu_ctx *c, uint64_t iova, uint64_t pa, const uint64_t *pages, uint64_t bytes,\n    unsigned perm);', '/* The buffer pool: physically contiguous, 1 GiB'),
    cut('struct gpu_bo {', '/* wuji: allocated by pandora_gpu_init (576 KiB)'),
    cut('/* Under the lock, after GPU_BAD_TLB: B keeps', '/* Under the lock: take a buffer'),
    '#define GPU_MAX_CLIENTS 2u\nstatic struct gpu_bo bos[8], *gpu_bos = bos; static unsigned gpu_bo_limit; static struct { uint64_t va_start, va_size; unsigned window, maps, opens; bool used; } gpu_clients[2]; static bool gpu_ready; static struct gpu_bo *gpu_bo_get(int, uint64_t);',
    cut('static __attribute__((noinline, minsize)) int\ngpu_door_as(', '/* Under gpu_lock (CLIENT snapped') if 'gpu_snap_lock(' in t else '',
    cut('static bool\nsmmu_unmap(struct smmu_ctx *c, uint64_t iova, uint64_t bytes)\n{', '/* wuji: whether mapped buffer B holds [va, va + len)'),
    cut('static bool\ngpu_map_coherent(', '/* 0327: the last GPU_FREED buffers'), cut('static uint64_t\nsmmu_leaf(struct smmu_ctx *c', '/* 0325: ')]).replace('"dsb sy"', '""'))
PY
${CC:-clang} -std=gnu11 -O1 -g -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-variable -Wno-unused-parameter -Wno-sign-compare -Wno-format -fsanitize=address,undefined -fno-sanitize-recover=all \
  -I "$O" -I "$KIT" -o "$O/t" "$T/wuji_scanout_host.c" "$KIT/ArmSmmu4K.c" "$KIT/ArmSmmu4KContext.c" "$KIT/ArmSmmu4KProgram.c"
"$O/t"
