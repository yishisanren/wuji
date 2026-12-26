#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""python3 -I wuji_ufs_handoff_host.py OUT [--mutate] [replayed bsd/dev/wuji_ufs.c ...]"""
import os, subprocess, sys
from pathlib import Path

out = Path(sys.argv[1])
out.mkdir(exist_ok=True, parents=True)
patch = Path(__file__).resolve().parents[2] / 'patches/xnu-12377/0006-wuji-sm8850-ufs-root.patch'
hunk = patch.read_text().split('+++ b/bsd/dev/wuji_ufs.c\n',1)[1].split('diff --git',1)[0]
src = '\n'.join(line[1:] for line in hunk.splitlines() if line.startswith('+'))
def section(text):
    start = text.index('wuji_ufs.diag_cmds = 24;')
    return text[start:text.index('wuji_ufs.data = wuji_ufs.ctrl + DATA_OFF;',start)]

code = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <string.h>
#define CHECK(x) do {if(!(x)) {fprintf(stderr,"line %d: %s\n",__LINE__,#x);exit(1);}} while(0)
#define WUJI_UFS_FW_LIST_BYTES 16384
#define KERN_SUCCESS 0
#define wuji_ufs_hex(a,b) ((void)0)
#define wuji_fbcon_mark(msg) ((void)0)
#define kmem_alloc_contig(map,va,...) alloc(va)
struct {unsigned diag_cmds, dma_blocks; uint8_t *ctrl; uint64_t ctrl_pa;} wuji_ufs;
static char logbuf[256];
static uint64_t fw, phys;
static int fail, maps, allocs, length;
static unsigned reads;
static uint32_t ufs_read(unsigned off) {
    CHECK(!maps && !allocs && !length);
    static const unsigned reg[]={0x50,0x54,0x58,0x60,0x70,0x74,0x78,0x80};
    const uint32_t values[]={(uint32_t)fw,fw>>32,0xf01,0x12,0x9abcdef0,0x87654321,0x456,0x78};
    for(unsigned i=0;i<8;i++) if(reg[i]==off) {
        CHECK(!(reads & (1<<i)));
        reads|=1<<i;
        return values[i];
    }
    exit(2);
}
#define printf(...) do {int n=snprintf(logbuf+length,sizeof(logbuf)-length,__VA_ARGS__); CHECK(reads==255); length+=n;} while(0)
static uintptr_t ml_io_map(uint64_t pa, unsigned size) {
    CHECK(length && pa==fw && size==16384);
    maps++;
    return fail ? 0 : 1;
}
static int alloc(uintptr_t *va) {CHECK(length);allocs++;*va=2;return fail==2;}
static uint64_t kvtophys(uintptr_t va) {CHECK(va==2);return phys;}
static int adopt(void) {
    uintptr_t ctrl_va=0;
    uint64_t ctrl_pa=0;
''' + '\n'.join(l for l in src.splitlines() if l.startswith('#define UFS_UT')) + '\n' + section(src) + r'''
    return 0;
}
int main(void) {
    const uint64_t addr=0xfedcba9800100000ULL, bank=0x1234567800001000ULL;
    const uint64_t cases[]={addr,addr+0x400,0,~0ULL,addr,addr,addr,addr};
    for(unsigned i=0;i<8;i++){
        maps=allocs=length=reads=0;
        memset(&wuji_ufs,0,sizeof wuji_ufs);
        fw=cases[i];fail=i==6?2:i>=4;phys=i==5?addr:i==7?0:bank;
        const uint64_t used=i?phys:addr;
        CHECK(adopt()==(i<6?0:ENOMEM));
        CHECK(maps==(fw==addr) && allocs==(i!=0) && reads==255);
        char expected[256];
        int n=snprintf(expected,sizeof expected,"wuji-ufs: utrl=%08x:%08x dbr=%x rsr=%x utmrl=87654321:9abcdef0 dbr=456 rsr=78\n",
                       (unsigned)(fw>>32),(unsigned)fw,0xf01,0x12);
        if(i<6){
            CHECK(wuji_ufs.ctrl_pa==used);
            snprintf(expected+n,sizeof expected-n,"wuji-ufs: ctrl_pa=0x%llx fb=%u\n",(unsigned long long)used,i!=0);
        }
        CHECK(!strcmp(logbuf,expected));
    }
}
'''
def run(text):
    c, exe = out/'ufs.c', out/'ufs'
    c.write_text(text)
    subprocess.run([os.getenv('CC','clang'),'-std=c11','-Wall','-Werror','-O1','-fsanitize=undefined',
                    '-fno-sanitize-recover=all',str(c),'-o',str(exe)],check=True)
    return subprocess.run([str(exe)],capture_output=True,text=True,timeout=3)

p=run(code)
assert p.returncode==0, p.stderr
assert section(src).count('section("__DATA_CONST,__const")')==2
for f in sys.argv[2:]:
    if f!='--mutate': assert section(Path(f).read_text())==section(src), f
print('passed 8 UFS handoffs')
if '--mutate' in sys.argv:
    edits=[('ufs_read(UFS_UTRLBAU)', 'ufs_read(UFS_UTRLBAU) ^ 1u'),
           ('ufs_read(UFS_UTMRLBAU)', 'ufs_read(UFS_UTMRLBAU) ^ 1u'),
           ('ufs_read(UFS_UTMRLBA)', 'ufs_read(UFS_UTMRLBA) ^ 1u'),
           ('ufs_read(UFS_UTRLDBR)', 'ufs_read(UFS_UTRLDBR) ^ 1u'),
           ('ufs_read(UFS_UTRLRSR)', 'ufs_read(UFS_UTRLRSR) ^ 1u'),
           ('ufs_read(UFS_UTMRLDBR)', 'ufs_read(UFS_UTMRLDBR) ^ 1u'),
           ('ufs_read(UFS_UTMRLRSR)', 'ufs_read(UFS_UTMRLRSR) ^ 1u'),
           ('ctrl_pa, fallback);','ctrl_pa, fallback && ctrl_pa!=fw_list);')]
    for old,new in edits:
        assert code.count(old)==1,old
        p=run(code.replace(old,new))
        assert p.returncode==1 and p.stderr.startswith('line '), (old,p)
    print(len(edits),'UFS mutants rejected')
