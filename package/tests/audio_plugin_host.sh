#!/bin/bash
# Host test of hal/ShengAudioPlugIn.c's input (audio_plugin_host.c), with the address and then the thread sanitizer; MUTATE=1: each
# deliberate defect must make it fail. usage: [MUTATE=1] package/tests/audio_plugin_host.sh
set -euo pipefail
R=$(cd "$(dirname "$0")/../.." && pwd); T=$R/package/tests; O=$(mktemp -d); trap 'rm -rf "$O"' EXIT
CC=${CC:-clang}
# build <plug-in> <out dir> <sanitizers>
build() {
  mkdir -p "$2"
  python3 -I - "$1" "$2" <<'PY'
import re, sys
src, out = sys.argv[1:]; t = open(src).read()
def cut(a, b, put=''):
    global t
    assert t.count(a) == 1 and b in t[t.index(a):], a
    i = t.index(a); t = t[:i] + put + t[t.index(b, i):]
cut('#include <CoreAudio/AudioServerPlugIn.h>', '#include "ShengAudioAbi.h"', '#include "audio_plugin_host.h"\n')
cut('#include <mach-o/dyld.h>\n#include <mach-o/loader.h>\n#include <sys/mman.h>\nstatic void keepImageResident', 'static OSStatus Initialize(', 'static void keepImageResident(void) {}\n')
cut("// ---- The audio server's view of the device", '// ---- IO ---')
cut('// Records how the audio server schedules its IO thread', 'static inline int16_t toS16', 'static void noteThread(ShengAudioDiag *diag) {(void)diag;}\n')
open(out + '/plugin.inc', 'w').write(t)
fixed = {'kAudioObjectUnknown': '0', 'kAudioObjectPlugInObject': '1', 'kAudioObjectPropertyScopeInput': "'inpt'",
         'kAudioObjectPropertyScopeOutput': "'outp'", 'kAudioObjectPropertyScopeGlobal': "'glob'"}
names = sorted(n for n in set(re.findall(r'\bkAudio\w+', t)) if not n.endswith('UUID'))
open(out + '/constants.inc', 'w').write('enum {' + ', '.join(f'{n} = {fixed.get(n, 1000 + i)}' for i, n in enumerate(names)) + '};\n')
PY
  $CC -std=gnu11 -O1 -g -Wall -Wextra -Werror -Wno-four-char-constants -Wno-multichar -Wno-unused-function -Wno-unused-variable -Wno-unused-parameter \
    -Wno-nonnull -Wno-unreachable-code -Wno-unknown-warning-option -Wno-unused-but-set-variable -fsanitize="$3" -fno-sanitize-recover=all -I"$2" -I"$T" -I"$R/package" -o "$2/t" "$T/audio_plugin_host.c" -lm -lpthread
}
build "$R/hal/ShengAudioPlugIn.c" "$O/a" address,undefined & build "$R/hal/ShengAudioPlugIn.c" "$O/b" thread & wait -n; wait
"$O/a/t" & a=$!; "$O/b/t" & b=$!; wait $a; wait $b
[ -n "${MUTATE:-}" ] || exit 0
n=0
one() {
  python3 -I - "$R/hal/ShengAudioPlugIn.c" "$O/$1.c" "$2" "$3" <<'PY'
import sys
s, d, a, b = sys.argv[1:]; t = open(s).read(); assert t.count(a) == 1, (t.count(a), a); open(d, 'w').write(t.replace(a, b))
PY
  build "$O/$1.c" "$O/$1" address,undefined 2> "$O/$1.err" || { echo "BROKEN $1: $2: $(grep -m1 error "$O/$1.err")"; return; }
  local why; why=$(timeout 60 "$O/$1/t" 2>&1) && { echo "MISSED $1: $2 -> ${3:-nothing}"; return; }
  echo "caught $1: $2 -> ${3:-nothing}: $(grep -aoE 'FAILED.*|Assertion.*failed' <<< "$why" | head -1 | cut -c1-120)"
}
mutant() { n=$((n + 1)); one "$n" "$@" > "$O/result.$n" & }
mutant '        atomic_store_explicit(&gLastRead, host, memory_order_relaxed);' '        checkInput(NULL);'
mutant '        atomic_store_explicit(&gLastRead, host, memory_order_relaxed);' '        atomic_store_explicit(&gLastRead, host, memory_order_relaxed); call(ShengAudioStartInput);'
mutant 'atomic_store_explicit(&gLastRead, 0, memory_order_relaxed);' ''
mutant 'const int reads = gIoUsers && last' 'const int reads = last'
mutant 'if (reads != gInputOn) {' 'if (reads) {'
mutant '        gInputOn = 0;   // a check that' '        // a check that'
mutant '        call(ShengAudioStopInput);
        gInputOn' '        gInputOn'
mutant 'if (gInputCheck) dispatch_suspend(gInputCheck);' ''
mutant 'kInputIdle = 2.0' 'kInputIdle = 20.0'
mutant 'REPLY(UInt32, a->mScope == kAudioObjectPropertyScopeInput ? kInLatency : latencyFrames());' 'REPLY(UInt32, kInLatency);'
mutant 'REPLY(UInt32, a->mScope == kAudioObjectPropertyScopeInput ? kInSafety :' 'REPLY(UInt32, a->mScope == kAudioObjectPropertyScopeGlobal ? kInSafety :'
wait
cat $(seq -f "$O/result.%g" "$n")
echo "$n mutants, $(cat "$O"/result.* | grep -c ^caught) caught"
[ "$(cat "$O"/result.* | grep -c ^caught)" = "$n" ]
