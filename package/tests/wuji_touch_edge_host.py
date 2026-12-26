#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""python3 -I wuji_touch_edge_host.py OUT patched/ArmCpu.cpp [--mutate]. No driver, device or kernel needed at runtime."""
from pathlib import Path
import os, subprocess, sys

out, arm = Path(sys.argv[1]), Path(sys.argv[2]).read_text()
out.mkdir(parents=True, exist_ok=True)
touch = (Path(__file__).resolve().parents[1]/'TouchProbe.cpp').read_text()
def cut(s, a, b):
    start = s.index(a)
    return s[start:s.index(b, start)]
gic = cut(arm, 'static bool spiDispatch (', 'extern "C" {') + cut(arm, '// Readback after configuration:', 'extern "C" uint64_t armcpu_spi_count')
probe = cut(touch, '// One lit trial per boot.', '#else')
assert 'probeTick(0x10000);' in touch and 'probeTick(lastIndex);' in touch
body = r'''
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "failed %d: %s\n", __LINE__, #x); exit(1);}} while (0)
using IOReturn = int;
enum {kIOReturnSuccess, kIOReturnNotReady, kIOReturnBadArgument, kIOReturnExclusiveAccess,
      kIOReturnNoResources, kIOReturnTimeout, kIOReturnNotFound, kIOReturnIOError, ARMCPU_SPI_SLOTS=8};
struct IOLock {bool held;} lock;
IOLock *spiRegistrationLock() {return &lock;}
void IOLockLock(IOLock *p) {CHECK(!p->held); p->held = true;}
void IOLockUnlock(IOLock *p) {CHECK(p->held); p->held = false;}
struct ArmCpuSpi {unsigned id; void (*handler)(void*); void *context; uint64_t count;} gSpi[8];
unsigned gSpiUsed, gSpiRoutes[1024], gDist=1, armcpu_gic_ready=1, gBootAffinity;
constexpr unsigned en=0x150, pend=0x250, act=0x350, bit=128, route=0x6000+8*647;
uint64_t reg[0x8000];
unsigned writes, rwp, active, masks;
bool noEnable, noClear, noMap, noPin, taken;
uint32_t read32(int, unsigned off) {
    if (!off && rwp) {--rwp; return 1u<<31;}
    if (off==act && active) {CHECK(!rwp); --active; return bit;}
    return reg[off];
}
void write32(int, unsigned off, uint32_t v) {
    ++writes;
    if (off>=0x180 && off<0x200) {reg[off-128]&=~v; ++masks;}
    else if (off==en) {CHECK(!(reg[pend]&bit)); if (!noEnable) reg[off]|=v;}
    else if (off==pend+128) {if (!noClear) reg[pend]&=~v;}
    else reg[off]=v;
}
bool waitClear(int d, unsigned off, uint32_t mask) {
    for (unsigned n=0;n<10000;n++) if (!(read32(d,off)&mask)) return true;
    return false;
}
uint8_t read8(int, unsigned off) {return reg[off];}
void write8(int, unsigned off, uint8_t v) {reg[off]=v;}
uint64_t read64(int, unsigned off) {return reg[off];}
void write64(int, unsigned off, uint64_t v) {reg[off]=v;}
''' + gic.replace('__asm__ volatile ("dsb sy" ::: "memory");','') + r'''
unsigned pin=0x2005, version=0x30200, maps, releases, epoch, reads;
struct Map {void release() {++releases;}} mem;
struct Window {Map *map;};
bool mapWindow(Window &w, uint64_t base, uint64_t n) {
    CHECK(base==0xb220000 && n==0x2000); ++maps; if (noMap) return false; w.map=&mem; return true;
}
unsigned rd(Window &, unsigned o) {CHECK(o==0x2b0 || o==0x1000); if (taken && gSpiEdge.intid) {pin=0x200d; taken=false; } return o==0x1000 ? version : pin;}
void wr(Window &, unsigned o, unsigned v) {
    CHECK(o==0x2b0 && !(reg[en]&bit) && !rwp && !active && gSpiEdge.intid==647);
    CHECK(v==0x200a || v==0x2005); if (!noPin) pin=v; reg[pend]|=bit;
}
uint64_t now;
uint64_t mach_absolute_time() {return now;}
void absolutetime_to_nanoseconds(uint64_t t, uint64_t *n) {*n=t;}
bool asleep, dark, lit=true;
int wuji_idle=54;
bool wuji_sleep_holds() {++reads; return asleep;}
bool wuji_display_dark() {return dark;}
bool wuji_display_lit(uint32_t *p) {*p=epoch; return lit;}
unsigned kFrameAddr=0x10474;
uint8_t gInfo[256];
#define WUJI_LOG(...) printf(__VA_ARGS__)
''' + probe + r'''
void put(unsigned off, unsigned n) {memcpy(gInfo+off,&n,4);}
void sum(unsigned len=70) {
    gInfo[0]=len; gInfo[1]=len>>8; unsigned n=0; for (unsigned i=0;i<len-2;i++) n+=gInfo[i];
    gInfo[len-2]=n; gInfo[len-1]=n>>8;
}
void setup() {
    memset(gInfo,0,256); gInfo[3]=2; put(12,0x7800020); put(16,0x10274); put(22,0x10284);
    put(28,0x10318); put(32,92); put(44,0xa000018); put(48,kFrameAddr); put(55,0x10318+92); sum();
}
void parse() {
    CHECK(gestureAddr(gInfo)==0x10318+92);
    for (unsigned i:{3,12,15,16,22,28,32,44,47,48,55}) {setup(); gInfo[i]=0; sum(); CHECK(!gestureAddr(gInfo));}
    setup(); gInfo[69]^=1; CHECK(!gestureAddr(gInfo)); put(0,0x02000101); CHECK(!gestureAddr(gInfo));
    for (unsigned n:{16,43,46,69}) {setup(); sum(n); CHECK(!gestureAddr(gInfo));}
    for (unsigned n:{12,44}) {setup(); memcpy(gInfo+68,gInfo+n,gInfo[n]); sum(70+gInfo[n]); CHECK(!gestureAddr(gInfo));}
    for (unsigned n:{0u,0x10318u+91,kFrameAddr-41,~0u}) {setup(); put(55,n); sum(); CHECK(!gestureAddr(gInfo));}
    put(55,kFrameAddr-42); sum(); CHECK(gestureAddr(gInfo)==kFrameAddr-42);
}
void dummy(void *) {}
void edges(unsigned count) {for (unsigned n=0;n<count;n++) if (reg[en]&bit) CHECK(spiDispatch(647)); else reg[pend]|=bit;}
int main(int argc, char **argv) {
    setup(); reg[4]=31; reg[route]=5; reg[0x400+647]=0x30; reg[0xca0]=0x10; reg[0xd0]=8;
    if (argc==1) {CHECK(fread(gInfo,1,256,stdin)==256 && gestureAddr(gInfo)); return 0;}
    const int n=atoi(argv[1]), phase=n/10, event=n%10;
    probeTick(1); CHECK(!maps && !writes && !reads && !gPhase); wuji_idle=310;
    if (!n) {parse(); return 0;}
    if (n<10) {
        if (n<4) reg[n*256+80]=bit;
        if (n==4) gSpi[gSpiUsed++].id=647;
        if (n==5) pin|=8;
        if (n==6) version--;
        if (n==7) noMap=true;
        if (n==8) gInfo[0]=0;
        if (n==9) dark=true;
        probeTick(1); CHECK(gPhase==4 && !writes && !gSpiEdge.intid && releases==(maps && !noMap)); return 0;
    }
    CHECK(!armcpu_spi_take(778,dummy,nullptr,nullptr,nullptr));
    noEnable=n==41; noPin=n==42; noClear=n==43; gBootAffinity=n==44; taken=n==45;
    unsigned frame=65520; probeTick(frame);
    if (phase!=4) {
        CHECK(gPhase==1 && pin==0x200a && gSpiTaken.intid==778);
        CHECK(armcpu_spi_share(647,dummy,nullptr)==kIOReturnExclusiveAccess);
        CHECK(armcpu_spi_take(647,dummy,nullptr,nullptr,nullptr)==kIOReturnExclusiveAccess);
        for (int i=1;i<=phase;i++) {
            CHECK(gPhase==unsigned(i) && !!(reg[en]&bit)==(i!=2));
            edges(120); now+=999000000; frame=(frame+120)&65535; probeTick(frame);
            CHECK(gPhase==unsigned(i) && gEdges==(i==2 ? 0 : 120));
            if (i==phase && event) {
                if (event==1) wuji_idle=54;
                if (event==2) dark=true;
                if (event==3) ++epoch;
                if (event==4) asleep=true;
                if (event==5) frame=65536;
                if (event==6) {edges(136); CHECK(!(reg[en]&bit));}
                if (event==7) lit=false;
                if (event>=8) {now+=1000000; (event==8?rwp:active)=30000;}
                const unsigned before=masks;
                probeTick(frame);
                if (event>=8) CHECK(masks==before+1);
                break;
            }
            rwp=4500; active=5000; now+=1000000; probeTick(frame);
        }
    }
    CHECK(gPhase==4 && !lock.held && gSpiTaken.intid==778 && releases==1 && !(reg[en]&bit));
    if (event>=8 || noClear) {CHECK(gSpiEdge.intid==647 && gSpiRoutes[647]); return 0;}
    CHECK(!gSpiEdge.intid && !gSpiRoutes[647] && pin==(n==45 ? 0x200d : 0x2005) && !(reg[pend]&bit) && reg[route]==5);
    CHECK(reg[0x400+647]==0x30 && reg[0xca0]==0x10 && reg[0xd0]==8);
    const unsigned prev=reads; probeTick(1); CHECK(maps==1 && releases==1 && reads==prev && gPhase==4); CHECK(!armcpu_spi_give_back(778)); return 0;
}
'''
cases = list(range(10))+[10*p+e for p in [1,2,3] for e in range(1,10) if (p,e)!=(2,6)]+[30,41,42,43,44,45]
def run(s, tests):
    cpp, exe = out/'touch.cpp', out/'touch'
    cpp.write_text('#include <initializer_list>\n'+s)
    subprocess.run([os.getenv('CXX','clang++'),'-std=c++17','-Wall','-Werror','-Wno-pointer-bool-conversion','-O1',
                    '-fsanitize=undefined','-fno-sanitize-recover=all',str(cpp),'-o',str(exe)],check=True)
    for n in tests:
        p = subprocess.run([str(exe),str(n)],capture_output=True,text=True,timeout=3)
        if p.returncode: return n, p.stdout+p.stderr
        if n==30 and len(tests)>1:
            for i,k in [(1,120),(2,0),(3,120)]:
                assert f'edge {i} ms 1000 irq {k} frames 120' in p.stdout
            print(p.stdout.strip())
result=run(body,cases)
if result: sys.exit(str(result))
print(len(cases),'edge cases passed')
if '--mutate' in sys.argv:
    changes = [
        ('addr >= end', 'addr > end', 0),
        ('addr <= kFrameAddr - 42', 'addr <= kFrameAddr', 0),
        ('(sum & 65535) !=', 'false && (sum & 65535) !=', 0),
        ('!gPhase && !asked', 'false', 1),
        ('read32 (gDist, 0x200 + word) |', '0 |', 2),
        ('| read32 (gDist, 0x300 + word)', '| 0', 3),
        ('if (gSpi[slot].id == intid) { return kIOReturnExclusiveAccess; }', '', 4),
        ('(gSaved & ~15u) | 0x0a', '(gSaved & ~15u) | 0x0c', 30),
        ('spiTake (true, id', 'spiTake (false, id', 30),
        ('!edgeClear (word, bit)', 'false', 30),
        ('return waitClear (gDist, 0, 1U << 31) &&', 'return true &&', 30),
        ('waitClear (gDist, 0x300 + word, bit)', 'true', 30),
        ('why != 8 && armcpu_edge_mask(true)', 'armcpu_edge_mask(true)', 18),
        ('gPhase != 2 && !armcpu_edge_mask(false)', '!armcpu_edge_mask(false)', 30),
        ('gPhase && off != epoch', 'false && off != epoch', 33),
        ('|| wuji_sleep_holds()', '', 24),
        ('>= 256) (void)armcpu_spi_mask', '>= 257) (void)armcpu_spi_mask', 16),
        ('wr(gPdc, kPin104, gSaved)', '((void)0)', 30),
        ('why != 5 && rd(gPdc', 'rd(gPdc', 45),
        ('gPhase == 4) return;', 'false) return;', 30),
    ]
    for old, new, n in changes:
        assert body.count(old)==1, old
        result=run(body.replace(old,new),[n])
        if not result: sys.exit(f'missed {old}')
        print('caught',n,old)
    assert run(body,[]) is None  # leave the unmodified parser for local samples on stdin
