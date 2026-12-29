#!/bin/bash
# Joint host test: REAL WujiSleep.cpp + REAL WujiDeep.cpp + REAL QcomSmem.c.
# SAN=address,undefined (default) | thread | none; TREE=package directory.
set -euo pipefail
cd "$(dirname "$0")"
T=$(readlink -f "${TREE:-../..}")
python3 -I - "$T/WujiSleep.cpp" "$T/WujiDeepDisplay.c" << 'PY'
import re, sys
s1 = re.search(r'\bkUndoMs\s*=\s*(\d+)', open(sys.argv[1]).read())
s2 = re.search(r'\bUndoMs\s*=\s*(\d+)', open(sys.argv[2]).read())
assert s1 and s2 and s1.group(1) == s2.group(1), (s1 and s1.group(1), s2 and s2.group(1))
PY
mkdir -p "${TMPDIR:-$HOME/.cache/wuji-deep-joint}"
O=$(mktemp -d "${TMPDIR:-$HOME/.cache/wuji-deep-joint}/joint.XXXX")
trap 'if command -v gio >/dev/null 2>&1; then gio trash "${O:?}" 2>/dev/null || true; elif [ -x /usr/bin/trash ]; then /usr/bin/trash "${O:?}" 2>/dev/null || true; fi' EXIT
SAN=${SAN:-address,undefined}
F=()
if [ "$SAN" = thread ]; then
  F=(-fsanitize=thread -mllvm -tsan-distinguish-volatile=1)
  FASTER=${FAST:-20}
elif [ "$SAN" != none ]; then
  F=(-fsanitize=$SAN -fno-sanitize-recover=all)
  FASTER=${FAST:-40}
else
  FASTER=${FAST:-40}
fi
C=(-O1 -g -Wall -Wextra -Wno-unused-parameter -Wno-unused-function -Wno-unknown-attributes -Wno-misleading-indentation "${F[@]}" -I. -I"$T" -I"$T/Sm8850Platform")
clang -std=gnu11 "${C[@]}" -DWUJI_DEEP_HOST_TEST -c "$T/QcomSmem.c" -o "$O/smem.o" &
clang++ -std=gnu++20 "${C[@]}" -DWUJI_DEEP_HOST_TEST -c deep_tu.cpp -o "$O/deep.o" &
clang++ -std=gnu++20 "${C[@]}" -DWUJI_SLEEP_HOST_TEST -DFAST=$FASTER -c test.cpp -o "$O/test.o" &
wait
clang++ "${F[@]}" "$O/test.o" "$O/deep.o" "$O/smem.o" -o "$O/joint" -pthread
ASAN_OPTIONS=detect_leaks=0 TSAN_OPTIONS=halt_on_error=1:exitcode=66:atexit_sleep_ms=0 "$O/joint" "$@"
