#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Pass UniXNU/drivers/RamBlock, a scratch directory and optionally the patched XNU directory (default: ../xnu alongside the board checkout)."""
from pathlib import Path
import subprocess, sys
r,out=map(Path,sys.argv[1:3])
xnu=Path(sys.argv[3]) if len(sys.argv)>3 else Path(__file__).resolve().parents[3]/'xnu'
src=(Path(__file__).resolve().parents[1]/'SourceStorage.cpp').read_text()
rb=(r/'NativeRamBlock.cpp').read_text()
ufs=(xnu/'bsd/dev/wuji_ufs.c').read_text()
def part(s,a,b):
    start=s.index(a)
    return s[start:s.index(b,start)]
vwrite=part(ufs, 'int\nwuji_ufs_vread(', '/*\n * 0108:').split('\n}\n',1)[1]
test=r"""
#include "DirectDisk.h"
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <string>
extern "C" {
volatile uint32_t native_data_persist_state=2;
volatile uint64_t native_data_persist_syncs=11, native_data_flushes=0;
#define WUJI_VUD_BASE 0x40000000ULL
#define WUJI_UFS_BLOCK 4096
#define TRUE 1
static int counted=0;
#define os_atomic_inc(p,o) (++counted,__atomic_add_fetch(p,1,__ATOMIC_ACQ_REL))
#define os_atomic_load(p,o) __atomic_load_n(p,__ATOMIC_ACQUIRE)
struct wuji_fill {uint32_t data_first=100, data_blocks=200;};
static struct wuji_fill layout;
static const struct wuji_fill *wuji_fill(){return &layout;}
struct wuji_vud_segment {uint32_t vblock;};
static const wuji_vud_segment *wuji_vud_run(uint64_t lba,uint32_t n,uint64_t *physical,uint32_t *run){
    static wuji_vud_segment row;
    *physical=lba;
    *run=n>16?16:n;
    row.vblock=lba-WUJI_VUD_BASE;
    return &row;
}
static bool pooled=true;
static int issued=0;
static int wuji_ufs_vready(){return 1;}
static bool ufs_slots_usable(){return pooled;}
static int ufs_slot_rw(uint64_t,uint32_t,uint8_t *,bool,bool){++issued;return 0;}
static int ufs_slot0_write(uint8_t *,const void *,uint32_t){++issued;return 0;}
#define printf(...) ((void)0)
""" + vwrite + r"""
#undef printf
}
using IOReturn=int;
using UInt64=uint64_t;
using IOOptionBits=unsigned;
enum {kIOReturnSuccess=0,kIOReturnNotReady=1,kIOReturnIOError=2,kIOReturnBusy=3};
struct IOBlockStorageDevice {
    virtual int doSynchronize(uint64_t,uint64_t,unsigned)=0;
    virtual int doSynchronizeCache()=0;
};
struct Disk:IOBlockStorageDevice {
    bool online=true,writeBack=true,frozen=false;
    std::string steps;
    int failAt=0, barriers=0, inject=0, chunks=0;
    persist::Overlay overlay;
    uint8_t bits[4096]={}, mark[1]={};
    Disk(){
        overlay.bitmap=bits;overlay.dirty=mark;overlay.pages=100;
        overlay.active=true;overlay.readOnly=false;
    }
    bool sync(){steps+="s";return (int)steps.size()!=failAt;}
    bool read(uint64_t,uint32_t,void *){return false;}
    bool write(uint64_t start,unsigned n,const void *p){
        if(frozen)return false;  // second chunk cannot take a slot, no request completion
        if(start==1){
            assert(n==1 && p==bits); steps+="w";
            if((int)steps.size()==failAt)return false;
        }else ++chunks;
        return !wuji_ufs_vwrite(WUJI_VUD_BASE+150+start,n,p,0);
    }
    bool flushStore(bool timer){
        assert(!timer);
        ++barriers;
        if(inject & (1<<barriers)){ // a writer finishes before flushRw becomes exclusive
            assert(overlay.writeRun(*this,barriers,1,bits));
            ++native_data_persist_syncs;
        }
        if(!overlay.dirtyBlocks)return true;
        ++native_data_flushes;
        return overlay.flush(*this);
    }
""" + part(rb,'  IOReturn doSynchronizeCache()', '  IOReturn getWriteCacheState') + '};\n' + part(src, 'extern "C" volatile uint64_t native_data_persist_syncs;', '#endif') + r"""
int main(){
    assert(wuji_data_disk_sync()!=0);
    Disk d;dataDisk=&d;
    assert(d.overlay.commitRun(d,0,1));
    for(int i=1;i<=3;i++) {
        d.steps.clear();d.failAt=i;
        assert(wuji_data_disk_sync()!=0 && d.overlay.dirtyBlocks==1);
    }
    d.failAt=0;d.steps.clear();
    assert(!wuji_data_disk_sync() && d.steps=="sws" && !d.overlay.dirtyBlocks);
    assert(!wuji_data_disk_changed());native_data_persist_syncs++;assert(wuji_data_disk_changed());
    native_data_persist_state=5;assert(wuji_data_disk_sync()!=0);
    native_data_persist_state=3;assert(!wuji_data_disk_sync() && !wuji_data_disk_changed());
    d.online=false;assert(wuji_data_disk_sync()!=0);
    puts("PASS Data disk unavailable, pages/bitmap/flush failures, order, racing write, resumed/fresh/failed overlay, disk offline");

    native_data_persist_state=2;
    Disk early; dataDisk=&early; early.inject=1<<1;
    assert(!wuji_data_disk_sync() && early.steps=="sws" && !early.overlay.dirtyBlocks);
    int before=wuji_data_disk_changed();
    printf("%s in-flight completed during initial flush: dirty=0 bitmap=1 changed=%d (want 0)\n",before?"FAIL":"PASS",before);

    Disk late; dataDisk=&late;
    assert(!wuji_data_disk_sync());
    const auto commits=native_data_persist_syncs;
    struct Seed {uint64_t bytes=100*4096;const uint8_t *find(uint64_t)const{return nullptr;}} seed;
    struct Buf {
        uint64_t read(uint64_t,void *p,uint64_t n){memset(p,1,n);return n;}
        uint64_t copy(uint64_t,const void *,uint64_t n){return n;}
    } buf;
    struct Freeze {
        Disk &d;
        bool read(uint64_t,uint32_t,void *){return false;}
        bool write(uint64_t b,uint32_t n,const void *p){
            bool ok=d.write(b,n,p);d.frozen=true;return ok;
        }
    } freeze{late};
    bool err=false;
    uint8_t stage[32*4096];
    const auto done=directDiskIO(seed,late.overlay,freeze,stage,32,true,0,64*4096,buf,&err);
    assert(done==sizeof(stage) && err && late.chunks==1 && late.overlay.dirtyBlocks==1);
    assert(commits==native_data_persist_syncs);
    int after=wuji_data_disk_changed();
    printf("%s frozen between chunks: done=%llu chunks=1 dirty=1 commits unchanged changed=%d (want 1)\n",
           after?"PASS":"FAIL",(unsigned long long)done,after);
    if(before || !after)return 1;

    Disk retry; dataDisk=&retry; retry.inject=1<<2;
    assert(!wuji_data_disk_sync() && retry.barriers==3 && !wuji_data_disk_changed());
    Disk busy; dataDisk=&busy; busy.inject=~0;
    assert(wuji_data_disk_sync()==kIOReturnBusy && busy.barriers==3);
    puts("PASS quiet retry and busy cutoff at 3 synchronizations");
    for(bool pool : {true,false}){
        pooled=pool;
        Disk single;dataDisk=&single;assert(!wuji_data_disk_sync());
        for(unsigned offset : {300,400,500})
            assert(!wuji_ufs_vwrite(WUJI_VUD_BASE+offset,1,stage,1));
        assert(!wuji_data_disk_changed());
        assert(!wuji_ufs_vwrite(WUJI_VUD_BASE+299,1,stage,0));
        assert(wuji_data_disk_changed());
        assert(!wuji_data_disk_sync());
        issued=counted=0;
        assert(!wuji_ufs_vwrite(WUJI_VUD_BASE+100,32,stage,1));
        assert(issued==2 && counted==1 && wuji_data_disk_changed());
    }
    puts("PASS both slot paths, Data edges, split runs, export and log excluded");
}
"""
(out/'storage.cpp').write_text(test)
subprocess.run(['c++','-std=c++17','-Wall','-Werror','-isystem',r,out/'storage.cpp','-o',out/'storage'],check=True)
sys.exit(subprocess.run([out/'storage']).returncode)
