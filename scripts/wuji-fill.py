#!/usr/bin/env python3
"""Fill the two reserved areas of a prelinked wuji kernel collection, or verify them."""
import argparse, hashlib, json, os, struct, sys, tempfile
from pathlib import Path

A = bytes.fromhex('9d1ed63f7f8dd7675dcb3c51612cca7721588f50344829a819deab982584752d')
B = hashlib.sha256(b'wuji firmware slots v1').digest()
SLOTS = (('gen80200_gmu.bin', 131072), ('gen80200_sqe.fw', 131072), ('gen80200_zap.mbn', 16384))
EMPTY = (A + struct.pack('<III', 1, 0, 98560)).ljust(98560, b'\0'), B.ljust(278560, b'\0')
NAMES = 'OK - USAGE INPUT MARK VERSION TABLE_INVALID FULL FW_INVALID WRITE EMPTY MISMATCH CORRUPT'.split()
NEXT = ('', '', 'See --help.', 'Check the input files.', 'Use the prelinked kernel for this release.',
        'Match the kernel and tools.', 'Recheck the partition and regenerate vud.json.', 'Recreate less fragmented files.',
        'Collect GPU firmware and its manifest again.', 'Check the destination and free space.')

def fail(code, what, expected='valid input', found='invalid'):
    step = 'Refill a clean kernel for this tablet.' if code >= 10 else NEXT[code]
    error = dict(ok=False, code=code, name=NAMES[code], action='refill' if code >= 10 else 'stop',
                 what=str(what), expected=expected, found=found, next=step)
    if '--json' in sys.argv: print(json.dumps(error))
    else: print(f'FAILED {NAMES[code]}\n{what} (expected {expected}, found {found})\nNEXT: {step}', file=sys.stderr)
    raise SystemExit(code)

def sha(data): return hashlib.sha256(data).digest()

def areas(d):
    def commands(base, kind):
        magic, cpu, _, typ, count, length = struct.unpack_from('<6I', d, base)
        at = base + 32
        if (magic,cpu,typ) != (0xfeedfacf,0x100000c,kind) or at + length > len(d): fail(3, 'ARM64 kernel collection')
        for _ in range(count):
            cmd, size = struct.unpack_from('<II', d, at)
            if size < 8 or at + size > base + 32 + length: fail(3, 'Mach-O load command')
            yield cmd, d[at:at+size]
            at += size
        if at != base + 32 + length: fail(3, 'Mach-O command size')
    entries = [struct.unpack_from('<Q', c, 16)[0] for cmd,c in commands(0,12)
               if cmd == 0x80000035 and c[struct.unpack_from('<I',c,24)[0]:].split(b'\0')[0] == b'com.apple.kernel']
    if len(entries) != 1: fail(3, 'com.apple.kernel', 1, len(entries))
    sections = []
    for cmd,c in commands(entries[0],2):
        if cmd != 25: continue
        seg, start, size, n = struct.unpack_from('<16s16xQQ8xI', c, 8)
        if 72 + n*80 != len(c) or start + size > len(d): fail(3, 'Mach-O segment bounds')
        for i in range(72,len(c),80):
            name, parent, length, off = struct.unpack_from('<16s16s8xQI', c, i)
            if parent == seg and start <= off and off + length <= start + size:
                sections.append((seg.rstrip(b'\0'), name.rstrip(b'\0'), off, off+length))
    offsets = []
    for blank, place in zip(EMPTY, [(b'__DATA_CONST',b'__const'), (b'__DATA',b'__data')]):
        mark = blank[:32]; pos = d.find(mark)
        if pos < 0 or d.find(mark,pos+1) >= 0 or not any((s,n)==place and a<=pos and pos+len(blank)<=b for s,n,a,b in sections):
            fail(4, 'marker in ' + place[1].decode())
        offsets.append(pos)
    a,b = offsets
    if max(a,b) < min(a+98560,b+278560): fail(4, 'overlapping areas')
    version,state,size = struct.unpack_from('<III',d,a+32)
    if (version,size) != (1,98560) or state not in (0,1): fail(5,'area version, state, size','1, 0/1, 98560',[version,state,size])
    return a,b

def table(bounds, disk):
    first,last,bs = bounds
    t,s,n,rows = disk
    if len(rows) > 8192: fail(7, 'rows', 8192, len(rows))
    if not all(type(x) is int for x in (*bounds,t,s,n)) or bs != 4096 or not 2 <= first <= last < 0xffffffff:
        fail(6, 'userdata geometry')
    if not (s > 1024 and n > 0 and s+n+262144 == t <= 0xffffffff-8192): fail(6, 'disk geometry')
    spans = iter([(0,s-1024), (s,s+n), (t-73728,t-8192), (t-8192,t), (t,t+8192)])
    at,end = next(spans)
    used = []
    for i,row in enumerate(rows):
        if len(row)!=3 or not all(type(x) is int for x in row): fail(6, f'row {i}')
        v,p,k = row
        if v!=at or k<=0 or v+k>end or p<0 or p+k>last-first+1: fail(6, f'row {i} outside its range')
        used.append((p,p+k))
        at += k
        if at == end: at,end = next(spans,(None,None))
    if at is not None: fail(6, 'incomplete virtual disk')
    used.sort()
    if any(x[1] > y[0] for x,y in zip(used,used[1:])): fail(6, 'physical overlap')

def encode(bounds, disk, blobs):
    table(bounds,disk)
    t,s,n,rows = disk
    grid = b''.join(struct.pack('<3I',*r) for r in rows).ljust(8192*12,b'\0')
    head = A + struct.pack('<4I2Q6I',1,1,98560,len(rows),*bounds[:2],t,s,n,*map(len,blobs))
    head += b''.join(map(sha,blobs)) + sha(grid)
    return head + sha(head) + bytes(8) + grid, B + b''.join(x.ljust(cap,b'\0') for x,(_,cap) in zip(blobs,SLOTS))

def decode(head,fw):
    state,_,count,first,last,t,s,n,*sizes = struct.unpack_from('<3I2Q6I',head,36)
    if not state: fail(10,'empty kernel')
    if head[216:248]!=sha(head[:216]) or any(head[248:256]) or head[184:216]!=sha(head[256:]): fail(12,'header or row hash')
    if count>8192: fail(7,'rows',8192,count)
    if any(head[256+12*count:]): fail(12,'unused rows')
    disk = t,s,n,[list(r) for r in struct.iter_unpack('<3I',head[256:256+12*count])]
    bounds = first,last,4096
    table(bounds,disk)
    blobs,off = [],32
    for i,(name,cap) in enumerate(SLOTS):
        size = sizes[i]; blob = fw[off:off+size]
        if not 0<size<=cap or sha(blob)!=head[88+32*i:120+32*i] or any(fw[off+size:off+cap]): fail(12,name)
        blobs.append(blob); off += cap
    return bounds,disk,blobs

def firmware(path):
    try:
        manifest = json.loads((path/'manifest.json').read_bytes())['files']
        blobs = []
        for name,cap in SLOTS:
            data = (path/name).read_bytes()
            if not 0<len(data)<=cap or manifest[name]['sha256']!=sha(data).hex() or manifest[name]['bytes']!=len(data): fail(8,name)
            blobs.append(data)
        return blobs
    except (OSError,ValueError,KeyError,TypeError) as e: fail(8,e)

def main():
    p = argparse.ArgumentParser(allow_abbrev=False,description=__doc__)
    p.error = lambda msg: fail(2,msg)
    for name in ('kernel','disk','userdata','firmware','out','check'): p.add_argument('--'+name,type=Path)
    p.add_argument('--json', action='store_true')
    o = p.parse_args()
    if (o.check and (o.kernel or o.out)) or (not o.check and not all((o.kernel,o.disk,o.userdata,o.firmware,o.out))):
        fail(2,'use --check FILE or --kernel FILE --disk JSON --userdata JSON --firmware DIR --out FILE')
    d = bytearray((o.check or o.kernel).read_bytes())
    a,b = areas(d)
    def read(): return decode(d[a:a+98560],d[b:b+278560])
    def put(x,y): d[a:a+98560],d[b:b+278560] = x,y
    actual = read() if o.check else (None,None,None)
    bounds,disk,blobs = actual
    if o.userdata:
        u = json.loads(o.userdata.read_bytes())
        bounds = u['first'],u['last'],u['block_size']
    if o.disk:
        v = json.loads(o.disk.read_bytes())
        if v['version'] != 1: fail(5,'disk version',1,v['version'])
        disk = v['blocks'],v['data_first'],v['data_blocks'],v['rows']
    if o.firmware: blobs = firmware(o.firmware)
    filled = encode(bounds,disk,blobs)
    if o.check:
        for label,x,y in zip(('userdata','disk','firmware'),actual,(bounds,disk,blobs)):
            if x!=y: fail(11,label,'same as input','different')
    put(*EMPTY)
    blank = sha(d).hex()
    put(*filled)
    if o.out:
        try:
            if o.out.exists() and any(o.out.samefile(x) for x in (o.kernel,o.disk,o.userdata,o.firmware/'manifest.json',*(o.firmware/n for n,_ in SLOTS))):
                fail(9,'output is an input')
            with tempfile.NamedTemporaryFile(dir=o.out.parent,delete=False) as tmp:
                tmp.write(d); tmp.flush(); os.fsync(tmp.fileno())
            got = Path(tmp.name).read_bytes()
            if got!=d: fail(9,'read-back differs')
            d = got
            if areas(d)!=(a,b) or read()!=(bounds,disk,blobs): fail(9,'read-back validation')
            os.replace(tmp.name,o.out)
        except OSError as e: fail(9,e)
    print(json.dumps(dict(ok=True,code=0,name='OK',action='ok',segments=len(disk[3]),blocks=disk[0],blank_sha256=blank,sha256=sha(d).hex())))

if __name__ == '__main__':
    try: main()
    except (OSError,ValueError,KeyError,TypeError,struct.error) as e: fail(3,e)
