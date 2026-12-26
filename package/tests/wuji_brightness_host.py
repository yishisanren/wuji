#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""python3 -I wuji_brightness_host.py OUT [WujiBacklight.cpp] [--mutate]. Each case starts with a fresh service."""
import os, subprocess, sys
from pathlib import Path

out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
src = Path(sys.argv[2]) if len(sys.argv) > 2 and sys.argv[2] != '--mutate' else Path(__file__).resolve().parents[1] / 'WujiBacklight.cpp'
def run(s, mutant=False):
    def cut(a, b):
        p = s.index(a)
        return s[p:s.index(b, p)]
    body = r'''
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cassert>
#define XNU_TARGET_OS_OSX 1
#define WUJI_LOG(...) ((void)0)
#define DC(x) x
constexpr uint64_t NSEC_PER_MSEC = 1000000;
uint64_t t;
uint64_t mach_absolute_time() {return t;}
void nanoseconds_to_absolutetime(uint64_t n, uint64_t *out) {*out = n;}
bool held, fail;
struct IOLock {} gate;
void IOLockLock(IOLock *l) {assert(l && !held); held = true;}
void IOLockUnlock(IOLock *l) {assert(l && held); held = false;}
void wuji_display_standby_hint(uint32_t, bool) {assert(!held);}
volatile int32_t native_backlight_stats[16];
uint32_t hw, writes;
bool fifoKick(const uint32_t *w, unsigned, uint32_t, bool) {
    assert(held && (w[1] & 255) == 0x51);
    ++writes;
    if (fail) {fail = false; return false;}
    hw = (w[1] >> 8 & 255) * 256 + (w[1] >> 16 & 255);
    return true;
}
struct OSObject {};
struct IOTimerEventSource {
    uint64_t due;
    void cancelTimeout() {due = 0;}
    void setTimeoutMS(unsigned ms) {due = t + ms * NSEC_PER_MSEC;}
} timer;
''' + cut('constexpr uint32_t kMaxLevel', '// Every string') + cut('volatile uint32_t *gDsi;', 'uint32_t rd(') + \
        cut('bool kickLevel(', '}  // namespace') + cut('extern "C" bool wuji_backlight_panel_sleep(', '// Read-only DSI0') + \
        'struct WujiBacklight: OSObject {\n' + cut('    IOTimerEventSource *fade', '    static OSDictionary *range') + r'''
} dev;
void post(uint32_t goal, uint32_t ms=0) {
    __atomic_store_n(&gRequest, 1ull << 63 | (uint64_t)goal << 16 | ms, __ATOMIC_RELEASE);
}
void fire() {dev.requestFired(&dev, nullptr);}
void ask(uint32_t goal, uint32_t ms=0) {post(goal, ms); fire();}
void wait(unsigned ms) {
    auto end = t + ms * NSEC_PER_MSEC;
    while (timer.due && timer.due <= end) {t = timer.due; timer.due = 0; dev.fadeStep(&dev, &timer);}
    t = end;
}
uint32_t wake() {hw = wuji_backlight_wake_level(); return hw;}
#define CHECK(x) if (!(x)) {printf("FAIL %s (hw %u, wrote %u)\n", #x, hw, writes); return 1;}
int main(int, char **argv) {
    gDsi = &hw; gCmdMode = true; gFifo = &gate; dev.fade = &timer; dev.level = kDefaultLevel;
    ask(900);
    unsigned n = atoi(argv[1]);
    if (n == 0) { // off over 1s, frame returns 700ms in, no new level yet
        ask(0, 1000); wait(500); wuji_backlight_panel_sleep(); wait(200);
        auto shown = wake(); wait(140); wuji_backlight_panel_open(shown); auto opened = hw;
        wait(500); printf("fade: 51=%u open=%u end=%u\n", shown, opened, hw);
        CHECK(shown == 900 && opened == 900 && hw == 900 && !timer.due);
    } else if (n == 1) {
        fail = true; ask(0x55); CHECK(hw == 900); ask(0x55);
        CHECK(hw == 0x55 && !gGate);
    } else if (n == 2) {
        ask(18); wuji_backlight_panel_sleep(); ask(16,5000);
        auto shown = wake(); CHECK(shown == 16); ask(0, 1000); wait(140); wuji_backlight_panel_open(shown); wait(2000);
        CHECK(hw == 16 && !timer.due); ask(0); CHECK(hw == 0);
    } else if (n == 3) {
        ask(0); wuji_backlight_panel_sleep(); auto shown = wake(); ask(2048, 1000); wait(140);
        wuji_backlight_panel_open(shown); CHECK(hw == 2048); wait(32); CHECK(hw == 2048 && !timer.due);
        ask(1024,512); wait(256); CHECK(hw == 1536); wait(256); CHECK(hw == 1024);
    } else if (n == 4) {
        ask(100, 800); wait(160); wuji_backlight_panel_sleep(); wait(160); wuji_backlight_panel_open(~0u);
        CHECK(hw == 580); wait(480); CHECK(hw == 100);
        wuji_backlight_panel_sleep(); ask(0); wuji_backlight_panel_open(~0u); CHECK(hw == 0);
    } else if (n == 5) {
        wuji_backlight_panel_sleep(); auto shown = wake(); ask(17, 5000); wait(140);
        fail = true; CHECK(!wuji_backlight_panel_open(shown) && (gGate & kGateAsleep));
        shown = wake(); CHECK(shown == 17); wuji_backlight_panel_open(shown); wait(200); CHECK(hw == 17 && !timer.due);
    } else if (n == 6) {
        wuji_backlight_panel_sleep(); auto shown = wake(); ask(50, 5000); wait(140);
        wuji_backlight_panel_give_up(); wait(5000); CHECK(hw == shown && !timer.due); ask(50); CHECK(hw == 50);
    } else if (n == 7) {
        wuji_backlight_panel_sleep(); auto shown = wake(); post(0); wuji_backlight_panel_open(shown); fire();
        CHECK(hw == 900); ask(12); CHECK(hw == 12);
    } else if (n == 8) {
        wuji_backlight_panel_sleep(); auto shown = wake(); post(10,1000); wuji_backlight_panel_open(shown); fire();
        CHECK(hw == 10); wait(64); CHECK(hw == 10);
    } else if (n == 9) {
        fail = true; ask(20); ask(900); CHECK(!gGate && writes == 3);
        ask(100,800); fail = true; wait(800); CHECK(hw == 100 && writes == 5);
    } else if (n == 10) {
        wuji_backlight_panel_sleep(); post(27); auto shown = wake(); CHECK(shown == 27);
        fire(); ask(0); wuji_backlight_panel_open(shown); CHECK(hw == 27);
        ask(0); wuji_backlight_panel_sleep(); CHECK(wake() == 27);
    } else if (n == 11) {
        ask(500, 32); wait(16); fail = true; wait(16); CHECK(hw == 700);
        ask(500, 32); CHECK(hw == 700 && timer.due); wait(32); CHECK(hw == 500);
    } else if (n == 12) {
        wuji_backlight_panel_sleep(); post(16); auto shown = wake(); CHECK(shown == 16);
        post(0); wuji_backlight_panel_open(shown); fire(); CHECK(hw == 16 && writes == 1);
        wuji_backlight_panel_sleep(); CHECK(wake() == 16);
    }
    CHECK(!held); return 0;
}
'''
    cpp, exe = out/'fade.cpp', out/'fade'
    cpp.write_text(body)
    subprocess.run([os.getenv('CXX','clang++'), '-std=c++17','-O1','-Wall','-Werror','-fsanitize=undefined',
                    '-fno-sanitize-recover=all',str(cpp),'-o',str(exe)],check=True)
    failures = []
    for n in range(13):
        p = subprocess.run([str(exe),str(n)],capture_output=True,text=True)
        if p.returncode: failures.append(n)
        if not mutant and (p.returncode or p.stdout): print(n, p.stdout.strip(), p.stderr.strip())
    return failures

source = src.read_text()
failed = run(source)
if failed: sys.exit('failed cases: ' + str(failed))
print('13 brightness cases passed')
if '--mutate' in sys.argv:
    for old, new, n in [
        ('if (gRetired) {', 'if (false) {', 0),
        ('if (sendLevel(next, next == self->to))', 'if (((void)sendLevel(next, next == self->to), true))', 11),
        ('noteGoal(goal);', 'noteGoal(0);', 2),
        ('if (gTarget) level = gTarget;', 'if (gTarget) level = shown;', 3),
        ('else if (gGate & kGateKept)', 'else if (false)', 4),
        ('run && !(pending & kCovered)', 'run && true', 7),
        ('(gRetry && next == self->to)', 'false', 9),
        ('noteGoal((uint32_t)(__atomic_load_n', '(void)((uint32_t)(__atomic_load_n', 12),
    ]:
        assert source.count(old) == 1, old
        got = run(source.replace(old, new), True)
        if n not in got: sys.exit(f'missed {old}: {got}')
        print('caught', n, old)
