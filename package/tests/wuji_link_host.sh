#!/bin/bash
# Host tests of WujiDsiLink.c alone (wuji_link_host.cpp). MUTATE=1: each deliberate defect below must be caught.
# usage: [MUTATE=1] package/tests/wuji_link_host.sh
set -euo pipefail
P=$(cd "$(dirname "$0")/.." && pwd); O=${OUT:-$HOME/.cache/wuji-link-host}; CXX=${CXX:-clang++}
for h in IOKit/IOLib mach/mach_time; do mkdir -p "$O/stub/${h%/*}"; : > "$O/stub/$h.h"; done
build() { # <WujiDsiLink.c> <out>
  mkdir -p "$2"
  python3 -I "$P/tests/wuji_link_cut.py" "$1" "$2/link.inc"
  $CXX -std=gnu++20 -O1 -g -Wall -Wextra -Werror -Wno-unused-function -Wno-c99-extensions -Wno-unused-parameter -fsanitize=undefined -fno-sanitize-recover=all \
    -I"$O/stub" -I"$2" -I"$P" -DXNU_TARGET_OS_OSX=1 -include string -o "$2/t" "$P/tests/wuji_link_host.cpp"
}
build "$P/WujiDsiLink.c" "$O/new"; "$O/new/t" "$P/tests/wuji_link_ref.txt"
[ -n "${MUTATE:-}" ] || exit 0
n=0
one() {
  local d="$O/m$1" why; mkdir -p "$d"
  python3 -I - "$P/WujiDsiLink.c" "$d/WujiDsiLink.c" "$2" "$3" <<'PY' || { echo "BROKEN $1: $2"; return; }
import sys
t = open(sys.argv[1]).read(); assert t.count(sys.argv[3]) == 1, (t.count(sys.argv[3]), sys.argv[3]); open(sys.argv[2], 'w').write(t.replace(sys.argv[3], sys.argv[4]))
PY
  build "$d/WujiDsiLink.c" "$d" 2> "$d/err" || { echo "BROKEN $1: $2: $(grep -m1 error "$d/err")"; return; }
  if why=$("$d/t" "$P/tests/wuji_link_ref.txt" 2>&1); then echo "MISSED $1: $2 -> $3"; else echo "caught $1: ${2:0:90}: $(grep -aoE 'FAILED.*|Alarm clock' <<< "$why" | head -1 | cut -c1-90)"; fi
}
mutant() { n=$((n + 1)); while [ "$(jobs -rp | wc -l)" -ge "${JOBS:-4}" ]; do wait -n || true; done; one "$n" "$1" "$2" > "$O/result.$n" & }
. "$P/tests/wuji_link_mutants.sh"
wait
for ((k = 1; k <= n; k++)); do cat "$O/result.$k"; done | tee "$O/results"
echo "$n mutants, $(grep -c ^caught "$O/results") caught"
[ "$(grep -c ^caught "$O/results")" = "$n" ]
