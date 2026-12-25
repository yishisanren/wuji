#!/bin/bash
# Host test of what waits longer in the dark (WujiIdle.h) in loops that have no test of their own, cut out as they are: WujiBt.cpp's worker, the end of
# BootLog.c's round and the console log on UFS (bsd/dev/wuji_ufs.c); and the two values of BootDiagExport.c, kern.wuji_orientation and kern.wuji_idle. Lit, or with 32 of kern.wuji_idle off, each does what the code before did, at the same time.
# usage: XNU=<replayed tree> BEFORE=<package before> XNU_BEFORE=<tree before> [SAN=] [SRC=<package>] package/tests/wuji_idle_host.sh
set -euo pipefail
T=$(cd "$(dirname "$0")" && pwd); P=${SRC:-$T/..}; O=${OUT:-$HOME/.cache/wuji-idle-host}; mkdir -p "$O/new" "$O/old"; SAN=${SAN--fsanitize=address,undefined -fno-sanitize-recover=all}
build() { # <package> <xnu> <out> [flags]
  python3 -I - "$@" <<'PY'
import sys
p, x, o = sys.argv[1:4]
def cut(f, a, b, after=0):
    t = open(f).read(); assert t.count(a) == 1, (f, t.count(a), a); i = t.index(a); return t[i:t.index(b, i) + after]
open(o + '/bt.inc', 'w').write(cut(p + '/WujiBt.cpp', 'void worker(void *, wait_result_t) {', '\n}\n', 3))
wait = "assert_wait_timeout((event_t)&log_asked"
a, b = ('    do {\n      ' + wait, '++boot_log_rounds);\n') if 'WujiIdle.h' in open(p + '/BootLog.c').read() else ('    ' + wait, '    thread_block(THREAD_CONTINUE_NULL);\n')
open(o + '/bootlog.inc', 'w').write(cut(p + '/BootLog.c', a, b, len(b)))
if 'WujiIdle.h' in open(p + '/BootLog.c').read():
    d = p + '/BootDiagExport.c'; open(o + '/values.inc', 'w').write(cut(d, 'static int wuji_orientation SYSCTL', '\n}\n', 3) + cut(d, 'static int wuji_idle_switch SYSCTL', '\n}\n', 3))
u = x + '/bsd/dev/wuji_ufs.c'
open(o + '/ufs.inc', 'w').write(cut(u, 'struct wuji_log_header {', '};\n', 3) + 'static struct wuji_log_header wuji_log_hdr;\n' + cut(u, 'wuji_log_flush_body(boolean_t final)\n{', '\n}\n', 3).replace('wuji_log_flush_body', 'static void wuji_log_flush_body', 1))
PY
  ${CXX:-clang++} -std=gnu++20 -O1 -g -Wall -Wno-unused-function -Wno-unused-variable -Wno-unknown-warning-option -Wno-unused-but-set-global $SAN "${@:4}" -I"$3" -o "$3/t" "$T/wuji_idle_host.cpp"
}
build "$P" "$XNU" "$O/new" & a=$!; build "$BEFORE" "$XNU_BEFORE" "$O/old" -DOLD & b=$!; wait $a; wait $b
for mode in "0 54" "1 22"; do "$O/old/t" trace $mode > "$O/old.trace"; "$O/new/t" trace $mode > "$O/new.trace"; cmp "$O/old.trace" "$O/new.trace"
  echo "ok  dark ${mode% *}, kern.wuji_idle ${mode#* }: $(wc -l < "$O/new.trace") looks, bytes and writes at the same time as before"; done
"$O/new/t"
