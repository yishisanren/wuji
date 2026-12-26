#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""python3 -I wuji_power_host.py OUT [--mutate]. Exercise the physical switch, delayed HID release and display callbacks together."""
import os, subprocess, sys
from pathlib import Path

pkg, out = Path(__file__).resolve().parents[1], Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
b, s, t = [(pkg / f).read_text() for f in ('ButtonProbe.cpp','WujiDisplayStandby.cpp','TouchProbe.cpp')]
def cut(src, a, z):
    i = src.index(a)
    return src[i:src.index(z,i)]
def statement(src, a):
    i = src.index(a)
    return src[i:src.index('\n',i)]
hold = statement(b, 'if (!(mask & kReportPower) && (last & kReportPower)')
wake = statement(b, 'if (gAskLock && ') if 'if (gAskLock && !wuji_key_state)' in b else statement(b, 'if (gWakeKey && ')
body = r'''
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#define XNU_TARGET_OS_OSX 1
#include "WujiSleep.h"
#define CHECK(x) do {if(!(x)) {fprintf(stderr,"line %d: %s\n",__LINE__,#x);exit(1);}} while(0)
#define WUJI_LOG(...) ((void)0)
#define KC(x) x
#define DC(x) x
constexpr uint64_t NSEC_PER_MSEC=1000000;
uint64_t ms=1000;
uint64_t mach_absolute_time(){return ms*NSEC_PER_MSEC;}
void absolutetime_to_nanoseconds(uint64_t n, uint64_t *v){*v=n;}
void nanoseconds_to_absolutetime(uint64_t n,uint64_t *v){*v=n;}
unsigned mode, active, keyIO, blanks, pushes, dp, stopped;
bool roundBusy;
struct IOLock {bool held;} ask, display;
IOLock *IOLockAlloc(){return &ask;}
void IOLockLock(IOLock *l){CHECK(l && !l->held);l->held=true;}
void IOLockUnlock(IOLock *l){CHECK(l && l->held);l->held=false;}
bool PE_parse_boot_argn(const char *,unsigned *p,unsigned){*p=mode;return mode!=0;}
struct IOPMrootDomain {void requestUserActive(void*,const char*) {CHECK(!ask.held && !display.held);++active;}} root;
struct IOService {static IOPMrootDomain *getPMRootDomain(){return &root;}};
using event_t=void*;
void thread_wakeup(void*){}
void native_legacy_push(){++pushes;}
void wuji_idle_look(){}
constexpr unsigned kExternalMs=500;
bool wuji_dpout_quiesce(unsigned){CHECK(!display.held);stopped+=dp==1;return dp==2;}
bool wuji_sleep_give_up(){CHECK(mode);return roundBusy;}
int wuji_key_news(bool){++keyIO;return 0;}
void *gSinkContext;
volatile int32_t wuji_power_lit, wuji_key_state;
volatile uint32_t wuji_inputs,wuji_dark_spell,wuji_display_turns,wuji_off_turns;
unsigned blankFrames(){return blanks;}
enum {SHENG_DISP_STATE_AWAKE,SHENG_DISP_STATE_SLEEPING,SHENG_DISP_STATE_ASLEEP,SHENG_DISP_STATE_WAKING,SHENG_DISP_STATE_FAULTED};
struct StandbyState {
    IOLock *lock=&display; bool workerStarted=true,wantOff=false,inSystemSleep=false,held=false,unlit=false,still=false;
    unsigned mode=2,state=0,hints=0,lastBlank=0,workEvent=0; uint64_t offRequestedAt=0;
    struct {unsigned notify_off,notify_on,notify_blank;} audit{};
} st, *gState=&st;
void wuji_display_frame(){}
''' + cut(s,'__attribute__((noinline)) void turnLocked(', '#else') + cut(s,'static bool wantLocked(', '// A frame comes (') + \
    cut(s,'extern "C" void wuji_display_wake(void) {','#if defined(XNU_TARGET_OS_OSX)') + \
    cut(s[s.index('extern "C" void sheng_display_standby_probe('):].split('standby=%u',1)[1], '#if defined(XNU_TARGET_OS_OSX)', '// WujiTorch.c:') + '#endif\n' + \
    cut(b,'constexpr uint32_t kReportPower', '#define KC(') + '#endif\n' + \
    cut(b,'void sendReport(', 'uint32_t pressed()') + cut(b,'extern "C" bool wuji_user_input(', 'extern "C" int wuji_key_news(') + \
    cut(t,'bool dark(uint32_t mask)', '#endif') + r'''
void blank();
void finish(bool off) {
    if (off) blank();
    auto *st=gState;
    bool quiesced=false,said=false;
    IOLockLock(st->lock);
    for(int n=0;off && n<2;n++){
''' + cut(s,'                if (!quiesced) {','                // The panel stays on while') + r'''
        break;
    }
    IOLockUnlock(st->lock);
    CHECK(quiesced==(off && dp!=2) && stopped==unsigned(off && dp==1));
}
void init() {
''' + cut(b,'    unsigned sleeps = 0;', '    if (!(gPonLock') + wake + r'''
        ++keyIO;
    }
    CHECK((keyIO!=0)==(mode!=0));
}
unsigned last, lastDown, reports;
void sink(void *,uint32_t mask){++reports; if (mask) lastDown=ms;}
void poll(bool physical) {
    static bool was;
    if (gAskLock) darkness();
    if (physical!=was) powerMoved(was=physical);
    unsigned mask=physical?kReportPower:0, powerMs=ms-lastDown;
    ''' + hold + r'''
    if (mask!=last) {last=mask;sendReport(sink,mask);}
}
void edge(unsigned after,bool down){ms+=after;poll(down);}
void light(){st.state=0; wuji_display_standby_hint(2,false);wuji_display_standby_hint(1,false);sheng_display_standby_notify(false);}
void blank(){++blanks;sheng_display_standby_notify(true);}
// wuji-rotated shared.h asksDark, sampled after the report.
bool asks(int old){int v=wuji_power_lit;return old>=0 && v!=old && !(v & 1<<30);}
void one(){edge(0,true);edge(60,false);edge(360,false);}
void start(int i) {
    if (i==1) {wuji_display_standby_hint(2,true);wuji_display_standby_hint(2,false);} // S receives the same nonzero signal for level 16
    if (i==2) wuji_display_standby_hint(1,true);
    if (i==3) {edge(0,true);edge(60,false);}
    if (i==4) {one(); CHECK(asks(0));}
    if (i==5) wuji_display_standby_hint(2,true);
    if (i==6) blank();
    if (i==7) sheng_display_standby_notify(true);
    if (i==8) {wuji_display_standby_hint(2,true);wuji_display_standby_hint(1,true);}
    if (i==9 || i==10) {blank();st.state=i==9?1:2;}
    if (i==11) {blank();sheng_display_standby_notify(false);st.state=3;}
}
void test(int i,int event) {
    start(i);
    if(event==2){
        const bool drops=i>=6 && i<=10;
        CHECK(dark(1)==drops);dark(0);ms+=200;CHECK(dark(1)==drops);dark(0);
        CHECK(active==unsigned(drops));edge(500,false);CHECK(!asks(0));finish(asks(0));return;
    }
    edge(85,true);
    if (event==1) blank();
    if (i==5) sheng_display_standby_notify(false); // brightness stays at 0, even across a blank
    else light();
    edge(70,false);edge(372,false);
    CHECK(!last && reports>=2);
    CHECK(asks(0)==((i<3 || i==5) && event==0));finish(asks(0));
}
void special(int n){
    if (n<=4) {
        for (int i=0;i<n;i++){edge(20,true);edge(60,false);}
        edge(420,false);CHECK(reports==2 && asks(0)==(n%2!=0));
    } else if(n==5) { // pmset already took the old request
        one();int seen=wuji_power_lit;edge(20,true);blank();edge(40,false);edge(400,false);
        CHECK(active==1 && !asks(seen));
    } else if(n==6) {edge(0,true);edge(1000,false);CHECK(!asks(0));}
    else if(n==7) { // usb-228, including both hint orders
        wuji_display_standby_hint(2,true);blank();edge(85,true);
        wuji_display_standby_hint(1,true);ms+=75;light();edge(20,false);edge(347,false);CHECK(!asks(0));
    } else if(n==8) {one();blank();edge(20,false);edge(85,true);light();edge(80,false);edge(345,false);
        CHECK(!asks(1));edge(100,true);edge(80,false);edge(340,false);CHECK(asks(1));}
    else if(n==9) {edge(0,true);edge(50,false);ms+=35;wuji_display_standby_hint(2,true);light();edge(400,false);CHECK(asks(0));}
    else if(n==10) {roundBusy=true;one();CHECK(!asks(0));}
    else if(n==11) { // OS went dark while the previous HID down was stretched. A second physical edge sends no new HID.
        edge(0,true);edge(40,false);blank();edge(80,true);CHECK(reports==1 && active==1);
        light();edge(40,false);edge(300,false);CHECK(!asks(0));
    } else if(n==12) { // the same off request has not been read when the second physical edge arrives
        one();edge(20,true);CHECK(!asks(0));edge(60,false);edge(360,false);CHECK(!asks(0));
    } else if(n==13) { // three/four distinct HID releases; tell the daemon about only the two off requests
        for(unsigned p=0;p<4;p++){int v=wuji_power_lit;edge(20,true);if(p&1)light();edge(100,false);edge(320,false);
            CHECK(asks(v)==!(p&1)); if(!(p&1)){blank();edge(20,false);}}
        CHECK(reports==8);
    } else if(n==14) {
        blank();edge(0,true);CHECK(!gPressedAt);edge(60,false);edge(360,false);CHECK(!asks(0));
    } else if(n==15) {
        st.unlit=true;one();CHECK(!asks(0));
    } else if(n==16) { // a finger down while the fade to 0 is in flight
        wuji_display_standby_hint(2,true);ms+=2;
        CHECK(!dark(1));light();CHECK(!dark(0));CHECK(!active && !asks(0));
    } else if(n==17) { // manually set to zero with the compositor still sending pictures
        wuji_display_standby_hint(2,true);edge(500,false);
        CHECK(!st.wantOff && st.hints==2 && (wuji_display_turns&1u));
        CHECK(!wuji_input_dark() && !wuji_dark_spell);
        one();CHECK(asks(0) && !active);
    } else if(n==18 || n==19) { // cancel before the daemon samples, then let the lock screen time out
        one();ms+=20;CHECK(!dark(1));dark(0);CHECK(!asks(0));
        ms+=n==18?15000:20000;blank();poll(false);CHECK(!active);
    } else if(n==20 || n==21) { // expiry at a poll, or just before an input between polls
        one();edge(4999,false);CHECK(asks(0));
        if(n==20) {edge(1,false);CHECK(!gAskedAt && !asks(0));}
        else ms+=2;
        CHECK(!wuji_user_input() && !gAskedAt && !gTakenBackAt && !asks(0));
        ms+=15000;blank();poll(false);CHECK(!active);
    } else if(n==22 || n==23) { // a delayed pmset can still arrive, until the grace period expires
        one();ms+=20;CHECK(wuji_user_input());
        ms+=n==22?9999:10000;blank();poll(false);CHECK(active==unsigned(n==22));
    } else if(n==24) { // a blank can land between the release check and the locked commit
        blank();wuji_power_ask(wuji_inputs);CHECK(!asks(0));
    } else if(n==25) {
        one();ms+=20;CHECK(wuji_user_input());wuji_display_standby_hint(2,true);
        edge(20,false);CHECK(!active && !wuji_dark_spell);
        blank();edge(20,false);CHECK(active==1);
    } else if(n==26 || n==27) {
        IOLockLock(st.lock);st.held=n==26;st.inSystemSleep=n==27;turnLocked(&st);IOLockUnlock(st.lock);
        CHECK(wuji_input_dark() && dark(1));dark(0);ms+=200;CHECK(dark(1) && active==1);dark(0);
        one();CHECK(!asks(0));
    } else if(n>=28 && n<43) { // key down between the zero target and the actual off request, usb-228
        wuji_display_standby_hint(2,true);edge(0,true);ms+=(n-28)%5;
        if(n<33) blank();else if(n<38) sheng_display_standby_notify(true);
        else wuji_display_standby_hint(1,true);
        edge(20,false);light();edge(400,false);
        CHECK(!asks(0) && reports==2);
    } else if(n==43) { // cancel by pressing the key again
        one();edge(20,true);edge(60,false);edge(360,false);CHECK(!asks(0));
        ms+=15000;blank();poll(false);CHECK(!active);
    } else if(n>=44 && n<=49) {
        start(8); // Both macOS display-off hints are still set on wake.
        IOLockLock(st.lock);
        st.inSystemSleep=st.held=st.still=true;
        turnLocked(&st);
        IOLockUnlock(st.lock);
        st.state=n==46?SHENG_DISP_STATE_WAKING:SHENG_DISP_STATE_AWAKE;
        wuji_display_wake();
        CHECK(!st.inSystemSleep && !st.held && !st.wantOff && st.hints==3);
        if(n==44) {
            CHECK(dark(1));dark(0);ms+=200;CHECK(dark(1) && active==1);dark(0);
        } else if(n<=46) {
            edge(0,true);ms+=50;light();edge(10,false);edge(360,false);
            CHECK(!asks(0));
        } else {
            if(n==47) light();
            else wuji_display_standby_hint(n==48?1:2,false);
            CHECK(!wuji_input_dark() && !dark(1));dark(0);
            one();CHECK(asks(0));
        }
    }
}
int main(int,char **argv) {
    dp=atoi(argv[4]);mode=atoi(argv[1]);const int i=atoi(argv[2]), ev=atoi(argv[3]);
    init(); if(i<12) test(i,ev); else special(ev);
    CHECK(!ask.held && !display.held && (mode || !keyIO));
}
'''
cases=[(m,i,e,d) for m in (0,1,2) for i in range(12) for e in range(3) for d in range(3)]
cases += [(m,12,e,0) for m in (0,1,2) for e in range(1,50) if e!=10 or m]
def run(code, tests, tag="power"):
    cpp, exe=out/(tag+'.cpp'),out/tag
    cpp.write_text(code)
    subprocess.run([os.getenv('CXX','clang++'),'-std=c++17','-O1','-Wall','-Werror','-Wno-unused-const-variable',
                    '-Wno-unused-variable','-Wno-unused-but-set-variable','-fsanitize=undefined','-fno-sanitize-recover=all','-I'+str(pkg),str(cpp),'-o',str(exe)],check=True)
    failures=[]
    for case in tests:
        p=subprocess.run([str(exe),*map(str,case)],capture_output=True,text=True,timeout=3)
        if p.returncode:
            assert p.returncode==1 and p.stderr.startswith('line '), (case,p.returncode,p.stderr)
            failures.append((*case,p.stderr.strip()))
    return failures
failed=run(body,cases)
if failed:
    for f in failed: print(f)
    sys.exit(f'{len(failed)} failed of {len(cases)}')
print('passed',len(cases),'power cases')
if '--mutate' in sys.argv:
    mutations = [
        ('wuji_power_turn() != gPressTurn', 'false', (0,0,1,0)),
        ('again || (gPressTurn & 1u)', 'again || wuji_display_dark()', (0,12,14,0)),
        ('|| (st->hints & 2u)', '', (0,12,17,0)),
        ('off = st->wantOff || st->inSystemSleep', 'off = st->inSystemSleep', (0,7,0,0)),
        ('off = st->wantOff || st->inSystemSleep || st->held ||', 'off = st->wantOff || st->inSystemSleep ||', (0,12,26,0)),
        ('st->held || st->hints == 3u;', 'st->held;', (0,12,44,0)),
        ('off = st->wantOff || st->inSystemSleep', 'off = st->wantOff', (0,12,27,0)),
        ('turn = wuji_off_turns |', 'turn = wuji_display_turns |', (0,5,0,0)),
        ('drop = wuji_input_dark()', 'drop = (wuji_display_turns & 1u)', (0,12,16,0)),
        ('wuji_off_turns + 1u', 'unsigned(off)', (0,5,1,0)),
        ('moving || __atomic_load_n', 'false || __atomic_load_n', (0,11,0,0)),
        ('moving || __atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE)', 'moving', (0,12,15,0)),
        ('wuji_user_input() || gBrief', 'wuji_user_input()', (0,12,2,0)),
        ('drop = wuji_input_dark()', 'drop = wuji_display_dark()', (0,6,2,0)),
        ('if (gWakeKey) (void)wuji_key_news(true);', '(void)wuji_key_news(true);', (0,0,0,0)),
        ('gWakeKey && gAskLock && !wuji_key_state','gAskLock && !wuji_key_state',(0,0,0,0)),
        ('gWakeKey && wuji_sleep_give_up()', 'wuji_sleep_give_up()', (0,0,0,0)),
        ('wuji_power_lit | kTakenBack', 'wuji_power_lit', (0,12,12,0)),
        ('if (gHidDown && (gPressTurn & 1u)', 'if (false && (gPressTurn & 1u)', (0,12,11,0)),
        ('(began || wuji_input_dark())', 'began', (2,12,5,0)),
        ('!asking(now)) {takeBack(); gAskedAt = 0;', '!asking(now)) {takeBack();', (0,12,20,0)),
        ('gTakenBackAt = asked ? now : 0;', 'gTakenBackAt = now;', (0,12,21,0)),
        ('kLateNs = 10000000000', 'kLateNs = 50000000000', (0,12,18,0)),
        ('now - gTakenBackAt < kLateNs', 'now - gTakenBackAt <= kLateNs', (0,12,23,0)),
        ('== inputs && !wuji_input_dark()', '== inputs && !wuji_display_dark()', (0,12,24,0)),
        ('quiesced = !wuji_dpout_quiesce(kExternalMs);', 'quiesced = true;', (0,0,0,2)),
        ('gPressedAt < kPowerBriefNs', 'gPressedAt <= kPowerBriefNs', (0,12,6,0)),
    ]
    for i,(was,now,case) in enumerate(mutations):
        assert body.count(was)==1, was
        assert run(body.replace(was,now),[case],'mutant'), was
    print(len(mutations),'power mutants rejected')
