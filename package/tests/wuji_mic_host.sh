#!/bin/bash
# Host tests of the microphones: the scenarios of wuji_mic_host.cpp; the speaker without wuji-mic against the commit before them (every
# packet, wait and log line, byte for byte); and MUTATE=1: each deliberate defect must make them fail.
# usage: [MUTATE=1] [BASE=<commit>] package/tests/wuji_mic_host.sh
set -euo pipefail
P=$(cd "$(dirname "$0")/.." && pwd); O=$(mktemp -d); trap 'rm -rf "$O"' EXIT
BASE=${BASE:-50194a8}
export ASAN_OPTIONS=detect_leaks=0      # every scenario is a boot of its own; nothing the driver makes once a boot is freed
CXX=${CXX:-clang++}; CC=${CC:-clang}
for h in IOKit/{IOLib,IOMemoryDescriptor,IOBufferMemoryDescriptor,IODeviceMemory} libkern/c++/OSMetaClass mach/{kmod,mach_time} \
  kern/{clock,thread,locks,kalloc} sys/{systm,sysctl} pexpert/pexpert; do mkdir -p "$O/stub/${h%/*}"; : > "$O/stub/$h.h"; done
WARN="-Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -Wno-unused-variable -Wno-unused-const-variable"
FLAGS="-O1 -g $WARN -fsanitize=address,undefined -fno-sanitize-recover=all -include $P/tests/mic_host_kernel.h -I$O/stub"
# build <tree's package> <out> [flags]: the kernel's one arm64 barrier taken out, nothing else changed
build() {
  local d=$1 out=$2; shift 2; mkdir -p "$out"
  sed 's/__asm__ volatile("dsb sy" ::: "memory")/(void)0/' "$d/WujiAudio.cpp" > "$out/WujiAudio.cpp"
  $CC -std=gnu11 $FLAGS -I"$d" -c -o "$out/reach.o" "$d/WujiAudioReach.c"
  if [ -f "$d/WujiMic.c" ]; then
    $CC -std=gnu11 $FLAGS -I"$d" -DWUJI_MIC_HOST_TEST -Dwuji_mic_turn=real_wuji_mic_turn -c -o "$out/mic.o" "$d/WujiMic.c"
  fi
  $CXX -std=gnu++17 $FLAGS -Wno-format -Wno-ignored-attributes "$@" -DAUDIO_CPP="\"$out/WujiAudio.cpp\"" -I"$d" -o "$out/t" "$P/tests/wuji_mic_host.cpp" "$out"/*.o
}
build "$P" "$O/new"
"$O/new/t"
mkdir -p "$O/base"; git -C "$P" archive "$BASE" . | tar -x -C "$O/base"
build "$O/base" "$O/old" -DOLD_AUDIO -Wno-unknown-warning-option -Wno-unused-but-set-global
for f in 0x4 0x1000004 0x5000004; do       # dry; speakers; speakers with 32-bit slots
  "$O/old/t" trace $f > "$O/old.$f"; "$O/new/t" trace $f > "$O/new.$f"
  cmp "$O/old.$f" "$O/new.$f"
  echo "wuji-f $f without wuji-mic: $(grep -c packet "$O/new.$f") packets, $(wc -l < "$O/new.$f") events, the same as $BASE"
done
[ -n "${MUTATE:-}" ] || exit 0
# mutant <file> <old> <new>: in a copy of its own, JOBS at a time (half the processors)
JOBS=${JOBS:-$(( ($(nproc) + 1) / 2 ))}
n=0
one() {
  local n=$1 m="$O/m$1" what="${3//$'\n'/ } -> ${4:-nothing}" why
  cp -r "$P" "$m"
  python3 -I - "$m/$2" "$3" "$4" <<'PY' || { echo "BROKEN $n: $what"; return; }
import sys
p, a, b = sys.argv[1:]; t = open(p).read(); assert t.count(a) == 1, (t.count(a), a); open(p, 'w').write(t.replace(a, b))
PY
  build "$m" "$m/out" 2> "$m/err" || { echo "BROKEN $n: $what: $(grep -m1 error "$m/err")"; return; }
  if why=$(timeout 60 "$m/out/t" 2>&1); then
    why=$(timeout 60 "$m/out/t" trace 0x4 2> /dev/null) || { echo "caught $n (without wuji-mic): $what"; return; }
    cmp -s - "$O/old.0x4" <<< "$why" && echo "MISSED $n: $what" || echo "caught $n (without wuji-mic): $what"
    return
  fi
  why=$(grep -aoE 'FAILED in.*|runtime error.*|ERROR: AddressSanitizer.*' <<< "$why" | head -1 | cut -c1-140)
  echo "$([ -n "$why" ] && echo caught || echo BROKEN) $n: ${what:0:150}: $why"
}
mutant() {
  n=$((n + 1))
  while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n || true; done
  one "$n" "$@" > "$O/result.$n" &
}
. "$P/tests/wuji_mic_mutants.sh"
wait
cat $(seq -f "$O/result.%g" "$n")
echo "$n mutants, $(cat "$O"/result.* | grep -c ^caught) caught"
[ "$(cat "$O"/result.* | grep -c ^caught)" = "$n" ]
