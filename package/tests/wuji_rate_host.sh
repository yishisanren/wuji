#!/bin/bash
# Host tests of kern.wuji_panel_hz: the scenarios of wuji_rate_host.cpp, and what the panel, INTF1 and DSI0 see against two older commits: the one before it
# while no rate is asked for, and the one before the link and the clock (WujiMdpClock.c) while neither is asked for. MUTATE=1: each deliberate defect of wuji_rate_mutants.sh must make a scenario fail; MUTATE=only: that alone; PART=k/n: only every nth of them, from the kth.
# usage: [MUTATE=1|only] [MUTANTS=<file>] [PART=1/4] [SEEDS=n] [BASE=<commit>] [LINK=<commit>] package/tests/wuji_rate_host.sh
set -euo pipefail
P=$(cd "$(dirname "$0")/.." && pwd); O=${OUT:-$HOME/.cache/wuji-rate-host}; mkdir -p "$O"    # used again by the next run
BASE=${BASE:-ec5034a}; LINK=${LINK:-4bac6b9}; SEEDS=${SEEDS:-120}; JOBS=${JOBS:-4}; CXX=${CXX:-clang++}
for h in IOKit/{IOLib,IOLocks} kern/{thread,clock,sched_prim} mach/mach_time pexpert/pexpert libkern/libkern; do
  mkdir -p "$O/stub/${h%/*}"; : > "$O/stub/$h.h"; done
FLAGS="-std=gnu++20 -O1 -g -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -Wno-unused-variable -Wno-unused-const-variable -Wno-c99-designator
  -Wno-reorder-init-list -Wno-missing-field-initializers -Wno-tautological-pointer-compare -Wno-c99-extensions -Wno-pointer-bool-conversion -fsanitize=undefined -fno-sanitize-recover=all
  -I$O/stub -DXNU_TARGET_OS_OSX=1 -Dweak_import=weak"
# macOS declares getcontext and the others only then, and before any other header.
if [ "$(uname)" = Darwin ]; then FLAGS+=" -D_XOPEN_SOURCE=600 -D_DARWIN_C_SOURCE -include ucontext.h -Wno-deprecated-declarations"; fi
build() { # <package> <out> [flags]: the sources as they are, but for the barrier
  local d=$1 out=$2; shift 2; mkdir -p "$out"
  python3 -I - "$d" "$out" "$*" "$P/tests/wuji_link_cut.py" <<'PY'
import subprocess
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
    s = (d / 'WujiMdpClock.c').read_text()
    for a, b in (('__asm__ volatile ("dsb ld" ::: "memory");', ''), ('__asm__ volatile ("dsb sy" ::: "memory");', ''), ('m->cc[at / 4u] = v;', 'ccWrite(at, v);'), ('= m->cc[at / 4u];', '= ccRead(at);')):
        assert s.count(a) == 1, a
        s = s.replace(a, b)
    (out / 'mdp.inc').write_text(s)
    subprocess.run([sys.executable, '-I', sys.argv[4], d / 'WujiDsiLink.c', out / 'link.inc'], check=True)
    s = (d / 'WujiDpuPresent.cpp').read_text()
    (out / 'present.inc').write_text(cut(s, '#if defined(XNU_TARGET_OS_OSX)', 'namespace {') + 'namespace {\n' + cut(s, 'void startThread(', '#if !defined(XNU_TARGET_OS_OSX) || !XNU_TARGET_OS_OSX\nextern "C" void wuji_dpu_note_prepare'))
    s = (d / 'BootDiagExport.c').read_text()
    (out / 'sysctl.inc').write_text(cut(s, 'static int wuji_panel_hz SYSCTL', 'SNS_TEXT(d_panel_hz'))
PY
  $CXX $FLAGS "$@" -DREF="\"$P/tests/wuji_link_ref.txt\"" -I"$out" -I"$d" -o "$out/t" "$P/tests/wuji_rate_host.cpp"
}
if [ "${MUTATE:-}" != only ]; then
for c in "$BASE" "$LINK"; do mkdir -p "$O/base-$c"; git -C "$P" archive "$c" . | tar -x -C "$O/base-$c"; done
build "$P" "$O/new" & a=$!; W="-Wno-unknown-warning-option -Wno-unused-but-set-global"
build "$O/base-$BASE" "$O/old" -DOLD=1 $W & b=$!; build "$O/base-$LINK" "$O/link" -DOLD=2 $W & c=$!; wait $a; wait $b; wait $c
"$O/old/t" trace > "$O/old.trace"; "$O/new/t" trace > "$O/new.trace"; cmp "$O/old.trace" "$O/new.trace"
echo "no rate asked for: $(wc -l < "$O/new.trace") reads, writes and commands, the same and at the same time as $BASE"
for r in 0 9 41; do "$O/link/t" trace $r > "$O/link.trace"; "$O/new/t" trace $r > "$O/new.trace"; cmp "$O/link.trace" "$O/new.trace"
  echo "wuji-rates=$r: $(wc -l < "$O/new.trace") reads, writes, commands and answers, the same and at the same time as $LINK"; done
"$O/new/t" list | xargs -P "$JOBS" -I{} timeout 200 "$O/new/t" {} "$SEEDS"
fi
[ -n "${MUTATE:-}" ] || exit 0
n=0 PART=${PART:-1/1} FIRST= ran=()   # FIRST: the scenarios that catch it, as a rule
one() {
  local n=$1 m="$O/m$1" what="${3//$'\n'/ } -> ${4:-nothing}" why
  mkdir -p "$m"; cp -r "$P/Sm8850Platform" "$P"/{WujiMdpClock.c,WujiDsiLink.c,WujiDpu.c,WujiDisplayStandby.cpp,WujiDpuPresent.cpp,WujiBacklight.cpp,BootDiagExport.c} "$P"/*.h "$m"
  python3 -I - "$m/$2" "$3" "$4" <<'PY' || { echo "BROKEN $n: $what"; return; }
import sys
p, a, b = sys.argv[1:]; t = open(p).read(); assert t.count(a) == 1, (t.count(a), a); open(p, 'w').write(t.replace(a, b))
PY
  build "$m" "$m/out" 2> "$m/err" || { echo "BROKEN $n: $what: $(grep -m1 error "$m/err")"; return; }
  for s in $("$m/out/t" list | grep "^$FIRST"; "$m/out/t" list | grep -v "^$FIRST"); do
    local rc=0; why=$(ulimit -v 1000000; timeout 200 "$m/out/t" "$s" "${MSEEDS:-40}" 2>&1) || rc=$?   # one that never ends may eat it all
    [ $rc != 124 ] || { echo "BROKEN $n: $what: $s takes too long"; return; }
    if [ $rc != 0 ]; then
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
. "${MUTANTS:-$P/tests/wuji_rate_mutants.sh}"
wait
cat "${ran[@]}"
c=$(cat "${ran[@]}" | grep -c ^caught)
echo "${#ran[@]} mutants, $c caught"
[ "$c" = "${#ran[@]}" ]
