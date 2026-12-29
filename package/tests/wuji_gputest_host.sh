#!/bin/bash
# Host test of kern.wuji_gpu_test, the DCVS thread and the governor: the code itself (the HFI transport and the fault check included), cut
# out of WujiGpu.c, against a clock, a GMU and sensors that are variables (wuji_gputest_host.c); then the battery's time stamp, cut out of
# WujiBattery.cpp, with the real message codec (wuji_battstamp_host.cpp). usage: package/tests/wuji_gputest_host.sh [CASE]
# SRC=DIR tests the sources in DIR instead of this tree's: with those of ca05425, the T28 cases fail; with d5e641b's, 9-queue and battstamp.
set -euo pipefail
T=$(cd "$(dirname "$0")" && pwd); P=${SRC:-$T/..}; O=$(mktemp -d); trap 'rm -rf "$O"' EXIT
cut_out() { python3 -I - "$P/$1" "$2" "$3" <<'PY'
import sys
t = open(sys.argv[1]).read(); a, b = (s.encode().decode('unicode_escape') for s in sys.argv[2:])
assert t.count(a) == 1 and b in t, (a, b)
i = t.index(a); print(t[i:t.index(b, i)].replace('"dsb sy"', '""'))
PY
}
cut_out WujiGpu.c 'struct gpu_opp {' '/* cmd-db aux data' > "$O/tables.inc"
grep -E '^#define (DCVS_|GMU_|HFI_|RBBM_STATUS_A8XX|UCHE_CLIENT)' "$P/WujiGpu.c" > "$O/defines.inc"
cut_out WujiGpu.c 'enum { GMU_RING_PAD_WORD' '/* a8xx_hfi_send_perf_table. */' > "$O/hfi.inc"
cut_out WujiGpu.c '/*\n * The door (wuji_gpu_hold)' '#if XNU_TARGET_OS_OSX\n/* The macOS desktop' > "$O/door.inc" 2>/dev/null || :   # (sources of before the door)
cut_out WujiGpu.c 'static uint32_t gpu_fault_fsr' 'static uint64_t\ngpu_busy_ticks(void)' > "$O/fault.inc"
cut_out WujiGpu.c '/* The lowest level up to TOP whose' 'static int\ngpu_boot_level(void)' > "$O/threads.inc"
cut_out WujiGpu.c '/* The last fence the ring retired' '/* The lowest level up to TOP whose' > "$O/vote.inc"
W="-O2 -g -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -Wno-sign-compare -Wno-unused-variable -Wno-address
  -Wno-missing-field-initializers -Wno-format -fsanitize=address,undefined -fno-sanitize-recover=all"
${CC:-clang} -std=gnu11 $W -I "$O" -I "$P" -o "$O/t" "$T/wuji_gputest_host.c"
bad=0
"$O/t" "$@" || bad=1
if [ $# = 0 ] && grep -q native_battery_at "$P/WujiBattery.cpp"; then
  cut_out WujiBattery.cpp '    void resetCodec() {' '    static void dspReceive(' > "$O/battery.inc"
  ${CC:-clang} -std=gnu11 -c -o "$O/codec.o" "$P/ShengBattmgr.c"
  ${CXX:-clang++} -std=gnu++17 $W -I "$O" -I "$P" -o "$O/b" "$T/wuji_battstamp_host.cpp" "$O/codec.o"
  "$O/b" || bad=1
fi
exit $bad
