#!/bin/bash
# Host tests of kern.wuji_panel_hz: the scenarios of wuji_rate_host.cpp, and what the panel and INTF1 see while no rate is asked for against the commit
# before it. MUTATE=1: each deliberate defect of wuji_rate_mutants.sh must make a scenario fail; PART=k/n: only every nth of them, from the kth.
# usage: [MUTATE=1] [PART=1/4] [SEEDS=n] [BASE=<commit>] package/tests/wuji_rate_host.sh
set -euo pipefail
P=$(cd "$(dirname "$0")/.." && pwd); O=${OUT:-$HOME/.cache/wuji-rate-host}; mkdir -p "$O"    # used again by the next run
BASE=${BASE:-ec5034a}; SEEDS=${SEEDS:-120}; JOBS=${JOBS:-4}; CXX=${CXX:-clang++}
for h in IOKit/{IOLib,IOLocks} kern/{thread,clock,sched_prim} mach/mach_time pexpert/pexpert libkern/libkern; do
  mkdir -p "$O/stub/${h%/*}"; : > "$O/stub/$h.h"; done
FLAGS="-std=gnu++20 -O1 -g -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -Wno-unused-variable -Wno-unused-const-variable -Wno-c99-designator
  -Wno-reorder-init-list -Wno-missing-field-initializers -Wno-tautological-pointer-compare -Wno-c99-extensions -Wno-pointer-bool-conversion -fsanitize=undefined -fno-sanitize-recover=all
  -I$O/stub -DXNU_TARGET_OS_OSX=1 -Dweak_import=weak"
# macOS declares getcontext and the others only then, and before any other header.
if [ "$(uname)" = Darwin ]; then FLAGS+=" -D_XOPEN_SOURCE=600 -D_DARWIN_C_SOURCE -include ucontext.h -Wno-deprecated-declarations"; fi
build() { # <package> <out> [flags]: the sources as they are, but for the barrier
  local d=$1 out=$2; shift 2; mkdir -p "$out"
  python3 -I - "$d" "$out" "$*" <<'PY'
import sys
from pathlib import Path
d, out = Path(sys.argv[1]), Path(sys.argv[2])
def cut(s, a, b):
    assert s.count(a) == 1, (s.count(a), a)
    s = s[s.index(a):]
    return s[:s.index(b)] if b else s
s = (d / 'WujiDpu.c').read_text().replace('__asm__ volatile ("dsb sy" ::: "memory");', ';')
regs = '\n'.join(l for l in s.splitlines() if l.startswith(('#define DPU_MDSS_PA', '#define DPU_MDP ', '#define DPU_INTF(', '#define INTF_FRAME', '#define INTF_TEAR_C',
                                                            '#define INTF_TEAR_S', '#define INTF_TEAR_L', '#define INTF_AUTO', '#define AUTOREFRESH_EN')))
(out / 'dpu.inc').write_text(regs + '\n' + cut(s, '#define DPU_TE_SAMPLES', '/* pudding_dpu.c:235-302') + cut(s, 'uint32_t\nwuji_dpu_transfers(void)', None))
s = (d / 'WujiBacklight.cpp').read_text()
(out / 'backlight.inc').write_text((cut(s, 'bool kickLevel(', '}  // namespace') if 'bool kickLevel(' in s else cut(s, 'bool sendLevel(', '}  // namespace')) +
                                   cut(s, '// For WujiDisplayStandby.cpp (same archive)', None))
s = (d / 'WujiDisplayStandby.cpp').read_text()
(out / 'WujiDisplayStandby.cpp').write_text(s)
if 'OLD' not in sys.argv[3]:
    s = (d / 'WujiDpuPresent.cpp').read_text()
    (out / 'present.inc').write_text(cut(s, '#if defined(XNU_TARGET_OS_OSX)', 'namespace {') + 'namespace {\n' + cut(s, 'void startThread(', 'extern "C" void wuji_dpu_note_prepare'))
    s = (d / 'BootDiagExport.c').read_text()
    (out / 'sysctl.inc').write_text(cut(s, 'static int wuji_panel_hz SYSCTL', 'SNS_TEXT(d_panel_hz'))
PY
  $CXX $FLAGS "$@" -I"$out" -I"$d" -o "$out/t" "$P/tests/wuji_rate_host.cpp"
}
B=$O/base-$BASE; mkdir -p "$B"; git -C "$P" archive "$BASE" . | tar -x -C "$B"
build "$P" "$O/new" & a=$!; build "$B" "$O/old" -DOLD -Wno-unknown-warning-option -Wno-unused-but-set-global & b=$!; wait $a; wait $b
"$O/old/t" trace > "$O/old.trace"; "$O/new/t" trace > "$O/new.trace"; cmp "$O/old.trace" "$O/new.trace"
echo "no rate asked for: $(wc -l < "$O/new.trace") reads, writes and commands, the same and at the same time as $BASE"
"$O/new/t" list | xargs -P "$JOBS" -I{} timeout 100 "$O/new/t" {} "$SEEDS"
[ -n "${MUTATE:-}" ] || exit 0
n=0 PART=${PART:-1/1} ran=()
one() {
  local n=$1 m="$O/m$1" what="${3//$'\n'/ } -> ${4:-nothing}" why
  mkdir -p "$m"; cp "$P"/{WujiDpu.c,WujiDisplayStandby.cpp,WujiDpuPresent.cpp,WujiBacklight.cpp,BootDiagExport.c} "$P"/*.h "$m"
  python3 -I - "$m/$2" "$3" "$4" <<'PY' || { echo "BROKEN $n: $what"; return; }
import sys
p, a, b = sys.argv[1:]; t = open(p).read(); assert t.count(a) == 1, (t.count(a), a); open(p, 'w').write(t.replace(a, b))
PY
  build "$m" "$m/out" 2> "$m/err" || { echo "BROKEN $n: $what: $(grep -m1 error "$m/err")"; return; }
  for s in $("$m/out/t" list); do
    if ! why=$(ulimit -v 1000000; timeout 60 "$m/out/t" "$s" "${MSEEDS:-40}" 2>&1); then   # one that never ends may eat it all
      echo "caught $n: ${what:0:130}: $s: $(grep -aoE 'FAILED.*|runtime error.*|Alarm clock' <<< "$why" | head -1 | cut -c1-110)"; return; fi
  done
  echo "MISSED $n: $what"
}
mutant() {
  n=$((n + 1))
  (( (n - ${PART%/*}) % ${PART#*/} == 0 )) || return 0
  ran+=("$O/result.$n")
  while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n || true; done
  one "$n" "$@" > "$O/result.$n" &
}
. "$P/tests/wuji_rate_mutants.sh"
wait
cat "${ran[@]}"
c=$(cat "${ran[@]}" | grep -c ^caught)
echo "${#ran[@]} mutants, $c caught"
[ "$c" = "${#ran[@]}" ]
