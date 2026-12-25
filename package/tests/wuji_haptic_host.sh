#!/bin/bash
# Host tests of the key-press haptics: WujiHaptic.c and GeniI2c.c on the model of wuji_haptic_host.c. MUTATE=1: each deliberate defect of
# wuji_haptic_mutants.sh must make them fail (ONLY=part of a name, JOBS at a time). usage: [MUTATE=1] package/tests/wuji_haptic_host.sh [PART]
set -uo pipefail
P=$(cd "$(dirname "$0")/.." && pwd); export P O; O=$(mktemp -d "$HOME/.cache/haptic.XXXX"); trap 'gio trash "$O"' EXIT
build() {        # DRIVER OUT: its accesses and barriers go to the model, its kernel headers are the test's
  mkdir -p "$2"
  sed -E '/^#include (<|"WujiLog.h")/d; s/\*\(volatile uint32_t \*\)\(io\[Engine\] \+ reg\) = value;/mmio_write(io[Engine] + reg, value);/
    s/\*\(volatile uint32_t \*\)\(io\[window\] \+ offset\)/mmio_read(io[window] + offset)/; s/__asm__ volatile\("[a-z ]+" ::: "memory"\);//' "$1" > "$2/haptic.inc"
  clang -std=gnu11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all ${3:-} -I"$2" -I"$P" "$P/tests/wuji_haptic_host.c" "$P/GeniI2c.c" -o "$2/t"
}
export ASAN_OPTIONS=detect_leaks=0:detect_stack_use_after_return=0
build "$P/WujiHaptic.c" "$O/new" && "$O/new/t" "$@" || exit 1
[ -n "${MUTATE:-}" ] || exit 0
export -f build; n=0
one() {          # NUMBER OLD NEW
  local why from=${2//$'\n'/ } to=${3//$'\n'/ }
  python3 -I - "$P/WujiHaptic.c" "$O/$1.c" "$2" "$3" <<'PY' || { echo "BROKEN $1: $from"; return; }
import sys
p, q, a, b = sys.argv[1:]; t = open(p).read(); assert t.count(a) == 1, (t.count(a), a); open(q, 'w').write(t.replace(a, b))
PY
  build "$O/$1.c" "$O/$1" -Wno-error 2> "$O/$1.err" || { echo "BROKEN $1: $from: $(grep -m1 error: "$O/$1.err")"; return; }
  why=$(timeout 60 "$O/$1/t" 2>&1) && { echo "MISSED $1: $from -> $to"; return; }
  echo "caught $1: ${from:0:90} -> ${to:0:60}: $(grep -aoE 'FAIL.*|runtime error.*|ERROR: Addr.*' <<< "$why" | head -1 | cut -c1-110)"
}
mutant() {
  n=$((n + 1)); [[ $1 == *"${ONLY:-}"* ]] || return
  while [ "$(jobs -rp | wc -l)" -ge "${JOBS:-3}" ]; do wait -n || true; done
  one "$n" "$@" > "$O/result.$n" &
}
. "$P/tests/wuji_haptic_mutants.sh"
wait; cat "$O"/result.* | sort -t' ' -k2n
all=$(cat "$O"/result.* | wc -l) ok=$(cat "$O"/result.* | grep -c ^caught); echo "$all mutants, $ok caught"; [ "$all" = "$ok" ]
