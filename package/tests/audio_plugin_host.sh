#!/bin/bash
# Host test of hal/ShengAudioPlugIn.c's input and of the external display's device (audio_plugin_host.c), with the address and then the thread sanitizer,
# against services that have the display's sound (1, and 6, of before the ring's gate), some that do not or give less, and beside the plug-in of BASE: the built-in device's every answer is the same, byte
# for byte. MUTATE=1: each deliberate defect must make it fail. usage: [MUTATE=1] [BASE=<commit>] package/tests/audio_plugin_host.sh
set -euo pipefail
R=$(cd "$(dirname "$0")/../.." && pwd); T=$R/package/tests; O=$(mktemp -d); trap 'rm -rf "$O"' EXIT
CC=${CC:-clang}
export ASAN_OPTIONS=detect_leaks=0                    # a monitor's name and UID are never released (checkDisplay)
JOBS=${JOBS:-6}
BASE=${BASE:-8b81c77}
# build <plug-in> <out dir> <sanitizers> [flags]: the constants are the present plug-in's
build() {
  mkdir -p "$2"
  python3 -I - "$1" "$2" "$R/hal/ShengAudioPlugIn.c" <<'PY'
import re, sys
src, out, new = sys.argv[1:]; t = open(src).read()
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
names = sorted(n for n in set(re.findall(r'\bkAudio\w+', open(new).read())) if not n.endswith('UUID'))
open(out + '/constants.inc', 'w').write('enum {' + ', '.join(f'{n} = {fixed.get(n, 1000 + i)}' for i, n in enumerate(names)) + f', kConstants = {len(names)}' + '};\n')
PY
  $CC ${4:-} -std=gnu11 -O1 -g -Wall -Wextra -Werror -Wno-four-char-constants -Wno-multichar -Wno-unused-function -Wno-unused-variable -Wno-unused-parameter \
    -Wno-nonnull -Wno-unreachable-code -Wno-unknown-warning-option -Wno-unused-but-set-variable -fsanitize="$3" -fno-sanitize-recover=all -I"$2" -I"$T" -I"$R/package" -o "$2/t" "$T/audio_plugin_host.c" -lm -lpthread
}
git -C "$R" show "$BASE:hal/ShengAudioPlugIn.c" > "$O/old.c"
build "$R/hal/ShengAudioPlugIn.c" "$O/a" address,undefined & a=$!; build "$R/hal/ShengAudioPlugIn.c" "$O/b" thread & b=$!; build "$O/old.c" "$O/o" address,undefined -DOLD_PLUGIN & o=$!
wait $a; wait $b; wait $o
services() { # <plug-in's directory>: the test against each service, at the same time: they mostly sleep
  local k p=(); for k in 0 1 2 3 4 5 6; do timeout 60 "$1/t" $k & p+=($!); done; for k in "${p[@]}"; do wait "$k" || return; done
}
services "$O/a" & a=$!; "$O/b/t" & b=$!; wait $a; wait $b
same() { # <plug-in's directory>: what the built-in device says and does, as before; 2: with a display on, but for the plug-in's own answers and the trace of what it was asked
  local k; for k in 0 1 2; do "$1/t" dump $k > "$1/dump.$k"; done
  cmp "$O/o/dump.0" "$1/dump.0" && cmp "$O/o/dump.0" "$1/dump.1" && cmp <(grep -v "^1 \|^control" "$O/o/dump.0") <(grep -v "^control" "$1/dump.2")
}
"$O/o/t" dump 0 > "$O/o/dump.0"; "$O/o/t" dump 1 | cmp "$O/o/dump.0"
same "$O/a"; echo "the built-in device: $(wc -l < "$O/o/dump.0") answers and results, the same as $BASE with both services"
[ -n "${MUTATE:-}" ] || exit 0
n=0
one() {
  python3 -I - "$R/hal/ShengAudioPlugIn.c" "$O/$1.c" "$2" "$3" <<'PY'
import sys
s, d, a, b = sys.argv[1:]; t = open(s).read(); assert t.count(a) == 1, (t.count(a), a); open(d, 'w').write(t.replace(a, b))
PY
  build "$O/$1.c" "$O/$1" "${SAN:-address,undefined}" 2> "$O/$1.err" || { echo "BROKEN $1: $2: $(grep -m1 error "$O/$1.err")"; return; }
  local why what="${2:0:110} -> ${3:0:60}"; what=${what//$'\n'/ }
  why=$(services "$O/$1" 2>&1 && same "$O/$1" 2>&1) && { echo "MISSED $1: $what"; return; }
  echo "caught $1: $what: $(grep -aoE 'FAILED.*|Assertion.*failed|runtime error.*|differ.*|不同.*' <<< "$why" | head -1 | cut -c1-120)"
}
mutant() { n=$((n + 1)); [[ " ${SOME:-$n} " = *" $n "* ]] || { echo "not run: $n" > "$O/result.$n"; return; }; while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n || true; done; one "$n" "$@" > "$O/result.$n" & }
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
H='        if (++tries > 100) return;                   // half written for that long: the next time
'
mutant "$H" ''
mutant '(seq & 1) || seq != atomic' 'seq != atomic'
mutant '        gDisplayPlug = was || !gDisplayName' '        gDisplayPlug = !gDisplayName'
mutant '        gDisplayUsers = 0;
' ''
mutant '    if (changed) gHost->PropertiesChanged(gHost, kPlugIn, 2, lists);' '    if (is.plug) gHost->PropertiesChanged(gHost, kPlugIn, 2, lists);'
mutant '    pthread_mutex_unlock(&gLock);
    static const AudioObjectPropertyAddress lists' '    if (changed) gHost->PropertiesChanged(gHost, kVolume, 2, NULL);
    pthread_mutex_unlock(&gLock);
    static const AudioObjectPropertyAddress lists'
mutant '!mapType(ShengAudioMemoryDisplayRing, SHENG_AUDIO_RING_FRAMES * sizeof *gDisplayRing, &ring) &&' 'mapType(ShengAudioMemoryDisplayRing, SHENG_AUDIO_RING_FRAMES * sizeof *gDisplayRing, &ring) < 1 &&'
mutant 'p->magic == SHENG_AUDIO_DISPLAY_MAGIC &&
        p->version == SHENG_AUDIO_DISPLAY_VERSION &&' ''
mutant 'if (size < bytes) {' 'if (!size) {'
mutant 'if (size < bytes) {IOConnectUnmapMemory64(gConnect, type, mach_task_self(), address); return -1;}' 'if (size < bytes) return -1;'
mutant 'SHENG_AUDIO_TRACE_OFFSET + sizeof(ShengAudioTrace), &control' 'sizeof(ShengAudioControl), &control'
mutant 'SHENG_AUDIO_RING_FRAMES * SHENG_AUDIO_OUT_CHANNELS * sizeof *gOut' 'SHENG_AUDIO_RING_FRAMES * sizeof *gOut'
mutant 'SHENG_AUDIO_RING_FRAMES * SHENG_AUDIO_IN_CHANNELS * sizeof *gIn' 'SHENG_AUDIO_RING_FRAMES'
mutant 'ShengAudioMemoryDisplay, sizeof(ShengAudioDisplay), &page' 'ShengAudioMemoryDisplay, 64, &page'
mutant 'SHENG_AUDIO_RING_FRAMES * sizeof *gDisplayRing' 'SHENG_AUDIO_RING_FRAMES'
mutant '        if (ring) IOConnectUnmapMemory64(gConnect, ShengAudioMemoryDisplayRing, mach_task_self(), (uintptr_t)ring);
' ''
mutant '        IOConnectUnmapMemory64(gConnect, ShengAudioMemoryDisplay, mach_task_self(), (uintptr_t)page);
' ''
mutant '== ShengAudioRingShut) return;' '== 9) return;'
mutant '== ShengAudioRingShut) return;' '!= ShengAudioRingOpen) return;'
SAN=thread mutant 'static _Atomic Float32 gDisplayVolume' 'static Float32 gDisplayVolume'
mutant 'kDisplayPlugs = 56' 'kDisplayPlugs = 1'
mutant 'kDisplayPlugs = 56' 'kDisplayPlugs = 64'
mutant 'return ofDisplay(o) ? 6 + o % kDisplayIds : o;' 'return o;'
mutant 'ofDisplay(device) && device == displayDevice()' 'ofDisplay(device)'
mutant 'const Boolean is = isDisplay(device);' 'const Boolean is = true;'
mutant 'if (ofDisplay(asked) && asked / kDisplayIds * kDisplayIds != displayDevice()) return kAudioHardwareBadObjectError;' ''
mutant 'if (ofDisplay(asked)) gDisplayVolume = v;' 'if (0) ;'
mutant '        else gVolume = v;' '        gVolume = v;'
mutant 'if (gControl && !ofDisplay(asked)) {' 'if (gControl) {'
mutant 'gHost->PropertiesChanged(gHost, asked, 2, changed);' 'gHost->PropertiesChanged(gHost, kVolume, 2, changed);'
mutant 'n < 2 && list[n] && (n + 1)' 'n < 2 && (n + 1)'
mutant 'n < 2 && list[n] && (n + 1) * sizeof(AudioObjectID) <= inDataSize' 'n < 2 && list[n]'
for s in 'kAudioObjectPropertyModelName: REPLY(CFStringRef, CFRetain(name));' 'kAudioDevicePropertyModelUID: REPLY_STR("ShengAudioDisplay");'   'kAudioDevicePropertyTransportType: REPLY(UInt32, kAudioDeviceTransportTypeDisplayPort);' 'kAudioDevicePropertyRelatedDevices: REPLY(AudioObjectID, device);'   'kAudioDevicePropertyDeviceIsRunning: REPLY(UInt32, running);' 'kAudioDevicePropertyLatency: REPLY(UInt32, input ? 0 : gDisplay->lead_frames);'   'kAudioDevicePropertySafetyOffset: REPLY(UInt32, input ? 0 : gDisplay->lead_frames + 2 * SHENG_AUDIO_PERIOD_FRAMES);'; do
  mutant "case $s" "case ${s%%:*}: break;"
done
mutant 'kAudioDevicePropertyLatency: REPLY(UInt32, input ? 0 :' 'kAudioDevicePropertyLatency: REPLY(UInt32,'
mutant '!input && i <' 'i <'
mutant 'i < (s == kAudioDevicePropertyStreams ? 1 : 2)' 'i < 2'
mutant 'for (UInt32 i = s == kAudioObjectPropertyControlList;' 'for (UInt32 i = 0;'
mutant 'if (o != device && s == kAudioObjectPropertyOwner) REPLY(AudioObjectID, device);' ''
mutant 'if (o == stream && s == kAudioObjectPropertyName) REPLY(CFStringRef, CFRetain(name));' ''
mutant 'if (o == stream && s == kAudioStreamPropertyTerminalType) REPLY(UInt32, kAudioStreamTerminalTypeDisplayPort);' ''
mutant 'if (o == volume && s == kAudioLevelControlPropertyScalarValue) REPLY(Float32, gDisplayVolume);' ''
mutant 'if (o == volume && s == kAudioLevelControlPropertyDecibelValue) REPLY(Float32, toDb(gDisplayVolume));' ''
mutant '        ((ShengAudioDisplay *)gDisplay)->start = gDisplayPlug;' '        //'
mutant '    if (!isDisplay(o)) r = kAudioHardwareBadObjectError;' '    if (!gDisplay) r = kAudioHardwareBadObjectError;'
mutant 'if (call(ShengAudioStartDisplay) != KERN_SUCCESS) r = kAudioHardwareNotRunningError;' 'if (call(ShengAudioStartDisplay) != KERN_SUCCESS) r = 0;'
mutant '            gDisplayOrigin = originNow();' '            gZeroOrigin = originNow();'
mutant '            gDisplaySeed++;' ''
mutant 'if (isDisplay(o) && gDisplayUsers && --gDisplayUsers == 0)' 'if (gDisplayUsers && --gDisplayUsers == 0)'
mutant 'if (isDisplay(o) && gDisplayUsers && --gDisplayUsers == 0)' 'if (isDisplay(o) && gDisplayUsers--)'
mutant 'kAudioServerPlugInIOOperationReadInput && !ofDisplay(o));' 'kAudioServerPlugInIOOperationReadInput);'
mutant 'if (isDisplay(o) && op == kAudioServerPlugInIOOperationWriteMix) writeDisplay' 'if (op == kAudioServerPlugInIOOperationWriteMix) writeDisplay'
mutant 'toS16((int16_t)(uint16_t)*at / 32767.0f + src[2 * i] * g)' 'toS16(src[2 * i] * g)'
mutant 'src[2 * i + 1] * g);
        *at' 'src[2 * i] * g);
        *at'
mutant '(uint16_t)l | (uint32_t)(uint16_t)r << 16' '(uint16_t)r | (uint32_t)(uint16_t)l << 16'
mutant 'const Float32 g = gain(gDisplayVolume);' 'const Float32 g = gain(gVolume);'
mutant '    if (t > page->written) page->written = t;' '    page->written = t;'
mutant '    page->written_host = mach_absolute_time();' ''
wait
cat $(seq -f "$O/result.%g" "$n")
echo "$n mutants, $(cat "$O"/result.* | grep -c ^caught) caught, $(cat "$O"/result.* | grep -c "^not run") not run"
! grep -q "^MISSED\|^BROKEN" "$O"/result.*
