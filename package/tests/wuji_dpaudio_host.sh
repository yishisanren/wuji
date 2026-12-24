#!/bin/bash
# Host tests of the external display's sound: the scenarios of wuji_dpaudio_host.cpp, the microphones' with it linked, and the speaker with it off
# against the commit before the display's, byte for byte (as wuji_mic_host.sh). MUTATE=1: each deliberate defect must make the scenarios fail.
# usage: [MUTATE=1] [BASE=<commit>] package/tests/wuji_dpaudio_host.sh
set -euo pipefail
P=$(cd "$(dirname "$0")/.." && pwd); O=${OUT:-$HOME/.cache/wuji-dpaudio-host}; mkdir -p "$O"    # used again by the next run
BASE=${BASE:-8b81c77}
export ASAN_OPTIONS=detect_leaks=0
CXX=${CXX:-clang++}; CC=${CC:-clang}
for h in IOKit/{IOLib,IOMemoryDescriptor,IOBufferMemoryDescriptor,IODeviceMemory} libkern/c++/OSMetaClass mach/{kmod,mach_time} \
  kern/{clock,thread,locks,kalloc} sys/{systm,sysctl,kauth} pexpert/pexpert; do mkdir -p "$O/stub/${h%/*}"; : > "$O/stub/$h.h"; done
WARN="-Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -Wno-unused-variable -Wno-unused-const-variable"
FLAGS="-O1 -g $WARN -fsanitize=address,undefined -fno-sanitize-recover=all -include $P/tests/mic_host_kernel.h -I$O/stub -DXNU_TARGET_OS_OSX=1"
build() { # <package> <out> [flags]
  local d=$1 out=$2; shift 2; mkdir -p "$out"
  sed 's/__asm__ volatile("dsb sy" ::: "memory")/(void)0/' "$d/WujiAudio.cpp" > "$out/WujiAudio.cpp"
  $CC -std=gnu11 $FLAGS -I"$d" -c -o "$out/reach.o" "$d/WujiAudioReach.c"
  if [ -f "$d/WujiMic.c" ]; then $CC -std=gnu11 $FLAGS -I"$d" -DWUJI_MIC_HOST_TEST -Dwuji_mic_turn=real_wuji_mic_turn -c -o "$out/mic.o" "$d/WujiMic.c"; fi
  if [ -f "$d/WujiDpAudio.c" ]; then $CC -std=gnu11 $FLAGS -I"$d" -c -o "$out/dpaudio.o" "$P/tests/wuji_dpaudio_unit.c"; fi
  $CXX -std=gnu++17 $FLAGS -Wno-format -Wno-ignored-attributes "$@" -DAUDIO_CPP="\"$out/WujiAudio.cpp\"" -I"$d" -c -o "$out/host.o"
  $CXX -fsanitize=address,undefined -o "$out/t" "$out"/*.o
}
new=$P/tests/wuji_dpaudio_host.cpp
B=$O/base-$BASE; mkdir -p "$B"; git -C "$P" archive "$BASE" . | tar -x -C "$B"
old=; [ -f "$B/WujiMic.c" ] || old=-DOLD_AUDIO        # a commit before the microphones
build "$P" "$O/new" "$new" & build "$B" "$O/old-$BASE" $old -Wno-unknown-warning-option -Wno-unused-but-set-global "$P/tests/wuji_mic_host.cpp" & wait %1; wait %2
"$O/new/t" & t=$!; "$O/new/t" old & u=$!
for f in 0x4 0x1000004 0x5000004; do
  "$O/old-$BASE/t" trace $f > "$O/old.$f" 2> /dev/null; "$O/new/t" trace $f > "$O/new.$f" 2> /dev/null
  cmp "$O/old.$f" "$O/new.$f"
  echo "wuji-f $f, the display's sound off: $(grep -c packet "$O/new.$f") packets, $(wc -l < "$O/new.$f") events, the same as $BASE"
done
wait $t; wait $u
[ -n "${MUTATE:-}" ] || exit 0
JOBS=${JOBS:-4}
n=0
one() {
  local n=$1 m="$O/m$1" what="${3//$'\n'/ } -> ${4:-nothing}" why
  mkdir -p "$m"; cp -r "$P"/*.c "$P"/*.h "$P"/*.cpp "$P"/Sm8850Platform "$m"
  python3 -I - "$m/$2" "$3" "$4" <<'PY' || { echo "BROKEN $n: $what"; return; }
import sys
p, a, b = sys.argv[1:]; t = open(p).read(); assert t.count(a) == 1, (t.count(a), a); open(p, 'w').write(t.replace(a, b))
PY
  mkdir -p "$m/out"
  if [ "$2" = WujiDpAudio.c ]; then      # only that anew
    $CC -std=gnu11 $FLAGS -I"$m" -c -o "$m/out/dpaudio.o" "$P/tests/wuji_dpaudio_unit.c" 2> "$m/err" &&
      $CXX -fsanitize=address,undefined -o "$m/out/t" "$m/out/dpaudio.o" "$O"/new/{reach,mic,host}.o 2>> "$m/err"
  else build "$m" "$m/out" "$new" 2> "$m/err"; fi || { echo "BROKEN $n: $what: $(grep -m1 error "$m/err")"; return; }
  if why=$(ONLY_DP=1 timeout 60 "$m/out/t" 2>&1); then echo "MISSED $n: $what"; return; fi
  why=$(grep -aoE 'FAILED in.*|runtime error.*|ERROR: AddressSanitizer.*' <<< "$why" | head -1 | cut -c1-150) || true
  echo "$([ -n "$why" ] && echo caught || echo "caught (hangs or traps)") $n: ${what:0:140}: $why"
}
mutant() {
  n=$((n + 1))
  while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n || true; done
  one "$n" "$@" > "$O/result.$n" &
}
. "$P/tests/wuji_dpaudio_mutants.sh"
wait
cat $(seq -f "$O/result.%g" "$n")
echo "$n mutants, $(cat "$O"/result.* | grep -c ^caught) caught"
[ "$(cat "$O"/result.* | grep -c ^caught)" = "$n" ]
