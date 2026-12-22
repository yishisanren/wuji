#!/bin/bash
# Host test of kern.wuji_gpu_test, the DCVS thread and the governor: the code itself, cut out of WujiGpu.c, against a clock and a GMU that
# are variables (wuji_gputest_host.c). usage: package/tests/wuji_gputest_host.sh
set -euo pipefail
P=$(cd "$(dirname "$0")/.." && pwd); O=$(mktemp -d); trap 'rm -rf "$O"' EXIT
cut_out() { python3 -I - "$P/WujiGpu.c" "$1" "$2" <<'PY'
import sys
t = open(sys.argv[1]).read(); a, b = (s.encode().decode('unicode_escape') for s in sys.argv[2:])
assert t.count(a) == 1 and b in t, (a, b)
i = t.index(a); print(t[i:t.index(b, i)])
PY
}
cut_out 'struct gpu_opp {' 'static uint32_t hfi_seq;' > "$O/tables.inc"
grep -E '^#define (DCVS_|GMU_|HFI_H2F_MSG_GX|RBBM_STATUS_A8XX)' "$P/WujiGpu.c" > "$O/defines.inc"
cut_out 'static bool\ngpu_vote(uint32_t perf)' 'static int\ngpu_boot_level(void)' > "$O/threads.inc"
${CC:-clang} -std=gnu11 -O2 -g -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -Wno-sign-compare -Wno-unused-variable \
  -Wno-missing-field-initializers -Wno-address -Wno-format -fsanitize=address,undefined -fno-sanitize-recover=all -I "$O" -I "$P" -o "$O/t" \
  "$P/tests/wuji_gputest_host.c"
"$O/t" "$@"
