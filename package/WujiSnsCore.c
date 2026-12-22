/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* See WujiSnsCore.h for what comes from where. If-chains, no switch: a jump table would land in the kernel's full __TEXT. */
#include <string.h>
#include "WujiSnsCore.h"

static uint32_t rd32(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;}
static uint64_t rd64(const uint8_t *p) {return (uint64_t)rd32(p) | (uint64_t)rd32(p + 4) << 32;}
static void wr32(uint8_t *p, uint32_t v) {for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(v >> (8 * i));}
static void wr64(uint8_t *p, uint64_t v) {wr32(p, (uint32_t)v); wr32(p + 4, (uint32_t)(v >> 32));}
static uint32_t align(uint32_t v, uint32_t to) {return (v + to - 1) & ~(to - 1);}

/* ---- the ring ---- */
void wsn_ring_init(WsnRing *r, uint8_t *data, uint32_t size)
{
    r->data = data; r->size = size;
    r->head = r->tail = r->dropped = 0;
}
static void ringCopy(const WsnRing *r, uint32_t at, uint8_t *out, const uint8_t *in, uint32_t length)
{
    at &= r->size - 1;
    const uint32_t first = length < r->size - at ? length : r->size - at;
    if (in) {memcpy(r->data + at, in, first); memcpy(r->data, in + first, length - first);}
    else {memcpy(out, r->data + at, first); memcpy(out + first, r->data, length - first);}
}
int wsn_ring_push(WsnRing *r, uint32_t kind, const void *data, uint32_t length)
{
    const uint32_t head = r->head, tail = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
    if (length > r->size || 8 + align(length, 8) > r->size - (head - tail)) {r->dropped = r->dropped + 1; return -1;}
    uint8_t h[8];
    wr32(h, kind); wr32(h + 4, length);
    ringCopy(r, head, 0, h, 8);
    if (length) ringCopy(r, head + 8, 0, data, length);
    __atomic_store_n(&r->head, head + 8 + align(length, 8), __ATOMIC_RELEASE);
    return 0;
}
int wsn_ring_peek(const WsnRing *r, uint32_t *kind, uint8_t *out, uint32_t capacity)
{
    const uint32_t tail = r->tail;
    if (__atomic_load_n(&r->head, __ATOMIC_ACQUIRE) == tail) return -1;
    uint8_t h[8];
    ringCopy(r, tail, h, 0, 8);
    const uint32_t length = rd32(h + 4);
    if (length > capacity) return -1;
    *kind = rd32(h);
    ringCopy(r, tail + 8, out, 0, length);
    return (int)length;
}
void wsn_ring_pop(WsnRing *r)
{
    uint8_t h[8];
    if (__atomic_load_n(&r->head, __ATOMIC_ACQUIRE) == r->tail) return;
    ringCopy(r, r->tail, h, 0, 8);
    __atomic_store_n(&r->tail, r->tail + 8 + align(rd32(h + 4), 8), __ATOMIC_RELEASE);
}

/* ---- FastRPC out ---- */
uint32_t wsn_rpc_layout(uint8_t *b, uint32_t span, uint32_t iova, const WsnRpcArg *args, uint32_t nin, uint32_t nout, uint32_t *offset)
{
    const uint32_t n = nin + nout;
    uint32_t at = WSN_RPC_PAGE;
    if (n > WSN_RPC_MAX_ARGS || span < WSN_RPC_PAGE) return 0;
    for (uint32_t i = 0; i < n; ++i) {
        at = align(at, 128);
        offset[i] = at;
        if (at > span || args[i].length > span - at) return 0;
        at += args[i].length;
    }
    /* remote_arg {pv, len} x n, invoke_buf {num, page index} x n, phy_page {addr, size} x n, then fd list, CRC, poll and performance
     * words, which stay zero. */
    memset(b, 0, WSN_RPC_PAGE);
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t length = args[i].length;
        if (!length) {wr32(b + 16 * n + 8 * i + 4, i); continue;}
        const uint32_t first = (iova + offset[i]) & ~(WSN_RPC_PAGE - 1), end = align(iova + offset[i] + length, WSN_RPC_PAGE);
        wr64(b + 16 * i, iova + offset[i]);          /* the IOVA alone: never a kernel address */
        wr64(b + 16 * i + 8, length);
        wr32(b + 16 * n + 8 * i, 1);
        wr32(b + 16 * n + 8 * i + 4, i);
        wr64(b + 24 * n + 16 * i, WSN_RPC_DSP(first));
        wr64(b + 24 * n + 16 * i + 8, end - first);
        if (i < nin && args[i].data) memcpy(b + offset[i], args[i].data, length);
        else memset(b + offset[i], 0, length);
    }
    return align(at, WSN_RPC_PAGE);
}
uint64_t wsn_rpc_context(uint64_t sequence, uint32_t slot) {return sequence << 16 | (uint64_t)((slot + 1) & 0xff) << 8 | WSN_RPC_PD_SENSORS;}
void wsn_rpc_message(uint8_t m[WSN_RPC_MESSAGE], uint32_t handle, uint32_t method, uint32_t nin, uint32_t nout, uint64_t context,
                     uint32_t iova, uint32_t used)
{
    wr32(m, handle == 1 ? 0 : 1);      /* pid: 0 for the DSP's own process handle, else our client id (1..255) */
    wr32(m + 4, 1);                    /* tid */
    wr64(m + 8, context);
    wr32(m + 16, handle);
    wr32(m + 20, (method & 31) << 24 | nin << 16 | nout << 8);
    wr64(m + 24, WSN_RPC_DSP(iova));
    wr64(m + 32, used);
}
int wsn_rpc_answer(const uint8_t *p, uint32_t length, uint64_t *context, int32_t *result, uint32_t *flags)
{
    if (length < 12) return -1;
    *context = rd64(p) & ~15ull;       /* the low four bits are the domain's */
    *result = (int32_t)rd32(p + 8);
    *flags = length >= 24 && rd32(p + 20) == 2 ? rd32(p + 12) : 0;
    return *flags == 1 ? 0 : 1;
}

/* ---- the archive ---- */
static const uint8_t *entryAt(const WsnArchive *a, uint32_t i) {return a->data + WSN_FS_HEADER + (uint64_t)i * WSN_FS_ENTRY;}
static const char *nameAt(const WsnArchive *a, uint32_t i) {return (const char *)entryAt(a, i);}
static uint32_t offsetAt(const WsnArchive *a, uint32_t i) {return rd32(entryAt(a, i) + WSN_FS_NAME);}
static uint32_t lengthAt(const WsnArchive *a, uint32_t i) {return rd32(entryAt(a, i) + WSN_FS_NAME + 4);}

int wsn_archive_open(WsnArchive *a, const uint8_t *data, uint64_t bytes)
{
    *a = (WsnArchive){0};
    if (!data || bytes < WSN_FS_HEADER || bytes > 32u << 20 || memcmp(data, "OPDSNSR2", 8) || rd32(data + 12) != bytes) return -1;
    const WsnArchive t = {data, (uint32_t)bytes, rd32(data + 8)};
    if (!t.count || t.count > 4096 || WSN_FS_HEADER + t.count * WSN_FS_ENTRY > t.bytes) return -1;
    for (uint32_t i = 0; i < t.count; ++i) {
        const uint8_t *e = entryAt(&t, i);
        const uint32_t offset = offsetAt(&t, i);
        if (!e[0] || e[WSN_FS_NAME - 1] || offset < WSN_FS_HEADER + t.count * WSN_FS_ENTRY || offset > t.bytes ||
            lengthAt(&t, i) > t.bytes - offset || (i && strcmp(nameAt(&t, i - 1), nameAt(&t, i)) >= 0)) return -1;
    }
    *a = t;
    return 0;
}
/* The first entry not below name (byte order). */
static uint32_t lowerBound(const WsnArchive *a, const char *name)
{
    uint32_t lo = 0, hi = a->count;
    while (lo < hi) {
        const uint32_t mid = lo + (hi - lo) / 2;
        if (strcmp(nameAt(a, mid), name) < 0) lo = mid + 1; else hi = mid;
    }
    return lo;
}

/* The DSP's tree -> the archive's, first match; the same table as RULES in pull-registry.sh, plus the /persist spelling. */
static const char *const kTrees[][2] __attribute__((section("__DATA_CONST,__const"))) = {
    {"/mnt/vendor/persist/sensors/registry/registry", "sensors/registry"}, {"/persist/sensors/registry/registry", "sensors/registry"},
    {"/mnt/vendor/persist/sensors/registry", "sensors/regroot"},           {"/persist/sensors/registry", "sensors/regroot"},
    {"/vendor/etc/sensors", "sensors"},                                    {"/odm/etc", "odm"},
    {"/sys/devices/soc0", "socinfo"},
};

int wsn_fs_lookup(const WsnArchive *a, const char *path, uint32_t *index, uint32_t *prefix)
{
    char p[224], v[WSN_FS_NAME + 1];
    uint32_t n = 0;
    if (path[0] != '/') return WSN_FS_REFUSED;
    for (const char *c = path; *c; ++c) {
        if (c[0] == '.' && c[1] == '.') return WSN_FS_REFUSED;
        if (c[0] == '/' && (c[1] == '/' || !c[1])) continue;   /* one slash, none at the end */
        if (n == sizeof p - 1) return WSN_FS_REFUSED;
        p[n++] = *c;
    }
    p[n] = 0;
    /* the registry's parent is on the tablet but has no files of its own */
    if (!strcmp(p, "/mnt/vendor/persist/sensors") || !strcmp(p, "/persist/sensors")) {*index = *prefix = 0; return WSN_FS_DIR;}
    for (unsigned i = 0; i < sizeof kTrees / sizeof kTrees[0]; ++i) {
        const size_t from = strlen(kTrees[i][0]), to = strlen(kTrees[i][1]);
        if (strncmp(p, kTrees[i][0], from) || (p[from] && p[from] != '/')) continue;
        if (to + (n - from) + 1 >= sizeof v) return WSN_FS_MISSING;
        memcpy(v, kTrees[i][1], to);
        memcpy(v + to, p + from, n - from + 1);
        const uint32_t length = (uint32_t)(to + (n - from));
        uint32_t at = lowerBound(a, v);
        if (at < a->count && !strcmp(nameAt(a, at), v)) {*index = at; *prefix = 0; return WSN_FS_FILE;}
        v[length] = '/'; v[length + 1] = 0;
        at = lowerBound(a, v);
        if (at < a->count && !strncmp(nameAt(a, at), v, length + 1)) {*index = at; *prefix = length + 1; return WSN_FS_DIR;}
        return WSN_FS_MISSING;
    }
    return WSN_FS_REFUSED;
}

/* ---- the DSP's calls ---- */
/* next2's packing: each argument is its length, zeros up to 8 bytes, its bytes; after the inputs come the outputs' lengths. */
typedef struct {
    uint32_t nin, nout;
    const uint8_t *in[WSN_RPC_MAX_ARGS];
    uint32_t inLength[WSN_RPC_MAX_ARGS], outLength[4];
    uint8_t *out[4];
} Call;

/* An output's size by the IDL, for a request without the lengths after its inputs: libadsprpc's unpacking expects them, but OPPO's port
 * never looked at them, so a DSP that leaves them out must not cost a boot. */
static uint32_t usualLength(uint32_t handle, uint32_t method, uint32_t i, const Call *c)
{
    const uint32_t second = c->nin && c->inLength[0] >= 8 ? rd32(c->in[0] + 4) : 0;
    if (i) return handle == 0 || method == 4 || method == 20 ? second : 0;
    if (handle == 0) return method ? 4 : 8;
    return method == 22 ? 1 : method == 28 ? 264 : method == 31 ? 96 : method == 2 || method == 4 || method == 10 || method == 26 ? 8 : 4;
}
static int unpack(Call *c, uint32_t handle, uint32_t scalars, const uint8_t *p, uint32_t length)
{
    uint32_t at = 0;
    c->nin = scalars >> 16 & 0xff;
    c->nout = scalars >> 8 & 0xff;
    if (c->nin > WSN_RPC_MAX_ARGS || c->nout > 4) return -1;
    for (uint32_t i = 0; i < c->nin; ++i) {
        if (at > length || length - at < 4) return -1;
        const uint32_t n = rd32(p + at);
        at += 4;
        if (n) at = align(at, 8);
        if (at > length || n > length - at) return -1;
        c->in[i] = p + at;
        c->inLength[i] = n;
        at += n;
    }
    const int given = length - at >= 4 * c->nout;
    for (uint32_t i = 0; i < c->nout; ++i, at += 4)
        c->outLength[i] = given ? rd32(p + at) : usualLength(handle, scalars >> 24 & 31, i, c);
    return 0;
}
/* The outputs, zeroed, at the lengths the DSP gave. */
static int packOut(Call *c, uint8_t *out, uint32_t capacity, uint32_t *used)
{
    uint32_t at = 0;
    for (uint32_t i = 0; i < c->nout; ++i) {
        const uint32_t n = c->outLength[i], body = n ? align(at + 4, 8) : at + 4;
        if (body > capacity || n > capacity - body) return -1;
        memset(out + at, 0, body + n - at);
        wr32(out + at, n);
        c->out[i] = out + body;
        at = body + n;
    }
    *used = at;
    return 0;
}
static int text(const Call *c, uint32_t i, char *out, uint32_t capacity)
{
    if (i >= c->nin) return -1;
    uint32_t n = c->inLength[i];
    while (n && !c->in[i][n - 1]) --n;
    if (n >= capacity) return -1;
    for (uint32_t k = 0; k < n; ++k) out[k] = (char)c->in[i][k];
    out[n] = 0;
    return 0;
}
static void note(WsnFs *fs, unsigned what, const char *s, uint32_t a, uint32_t b)
{
    fs->notes[what]++;
    if (fs->note) fs->note(fs, what, s, a, b);
}
/* A new descriptor for path (dir: a directory); the number the DSP gets, or 0. */
static uint32_t openPath(WsnFs *fs, const char *path, int dir)
{
    uint32_t index = 0, prefix = 0;
    const int kind = wsn_fs_lookup(&fs->archive, path, &index, &prefix);
    if (kind != (dir ? WSN_FS_DIR : WSN_FS_FILE)) {
        note(fs, kind == WSN_FS_REFUSED ? WSN_NOTE_REFUSED_PATH : WSN_NOTE_MISS, path, (uint32_t)dir, 0);
        return 0;
    }
    for (uint32_t i = 0; i < WSN_FS_FDS; ++i) {
        if (fs->fd[i].used) continue;
        fs->fd[i].used = 1; fs->fd[i].dir = (uint8_t)dir; fs->fd[i].entry = index; fs->fd[i].prefix = prefix;
        fs->fd[i].at = dir ? index : 0;
        note(fs, WSN_NOTE_OPEN, path, dir ? 0 : lengthAt(&fs->archive, index), i + 1);
        return i + 1;
    }
    note(fs, WSN_NOTE_MISS, path, 2, 0);   /* no descriptor left */
    return 0;
}

static uint32_t remotectl(WsnFs *fs, uint32_t method, Call *c)
{
    char name[64];
    if (method == 1 && c->nout && c->outLength[0] >= 4) return WSN_AEE_OK;   /* close */
    if (method || c->nout < 1 || c->outLength[0] < 8 || text(c, 1, name, sizeof name)) return WSN_AEE_UNSUPPORTED;
    const uint32_t handle = !strcmp(name, "apps_std") ? 1 : !strcmp(name, "apps_mem") ? 2 : 0;
    note(fs, WSN_NOTE_REMOTECTL, name, handle, 0);
    wr32(c->out[0], handle);
    wr32(c->out[0] + 4, handle ? 0 : UINT32_MAX);
    return handle ? WSN_AEE_OK : WSN_AEE_FAILED;
}

/* apps_std.idl's numbers. OPPO's DSP asks a file's length with 2, which the IDL calls fflush: the shape (an 8-byte output) decides. */
static uint32_t appsStd(WsnFs *fs, uint32_t method, Call *c)
{
    char path[224], mode[16];
    const uint8_t *in = c->nin ? c->in[0] : 0;
    uint32_t inBytes = c->nin ? c->inLength[0] : 0;
    if (method == 31) {   /* the method number no longer fits the scalars: it is the first input word */
        if (inBytes < 4) return WSN_AEE_BAD;
        method = rd32(in);
        in += 4; inBytes -= 4;
    }
    const uint32_t outBytes = c->nout ? c->outLength[0] : 0;
    if (method == 0 || method == 19) {   /* fopen(name, mode), fopen_with_env(env, delimiter, name, mode) */
        const uint32_t first = method ? 3 : 1;
        if (outBytes < 4 || text(c, first, path, sizeof path) || text(c, first + 1, mode, sizeof mode)) return WSN_AEE_BAD;
        for (const char *m = mode; *m; ++m)
            if (*m == 'w' || *m == 'a' || *m == '+') {note(fs, WSN_NOTE_REFUSED_WRITE, path, method, 0); return WSN_AEE_UNSUPPORTED;}
        const uint32_t fd = openPath(fs, path, 0);
        wr32(c->out[0], fd);
        return fd ? WSN_AEE_OK : WSN_AEE_FAILED;
    }
    if (method == 26) {   /* opendir(name) */
        if (outBytes < 8 || text(c, 1, path, sizeof path)) return WSN_AEE_BAD;
        const uint32_t fd = openPath(fs, path, 1);
        wr64(c->out[0], fd);
        return fd ? WSN_AEE_OK : WSN_AEE_FAILED;
    }
    if (method == 22 || method == 31) {   /* fileExists(name), stat(name) */
        uint32_t index = 0, prefix = 0;
        if (outBytes < (method == 22 ? 1 : 96) || text(c, 1, path, sizeof path)) return WSN_AEE_BAD;
        const int kind = wsn_fs_lookup(&fs->archive, path, &index, &prefix);
        fs->stats++;
        if (kind < 0) note(fs, kind == WSN_FS_REFUSED ? WSN_NOTE_REFUSED_PATH : WSN_NOTE_MISS, path, 3, 0);
        if (method == 22) {c->out[0][0] = kind >= 0; return WSN_AEE_OK;}
        if (kind < 0) return WSN_AEE_FAILED;
        wr64(c->out[0] + 16, index + 2);                                  /* inode */
        wr32(c->out[0] + 24, kind == WSN_FS_DIR ? 040555 : 0100444);      /* mode */
        wr32(c->out[0] + 28, 1);                                          /* links */
        wr64(c->out[0] + 40, kind == WSN_FS_DIR ? 0 : lengthAt(&fs->archive, index));
        return WSN_AEE_OK;
    }
    if (method == 5 || method == 24 || method == 29 || method == 30 || method == 32 || method == 33) {
        /* fwrite, fremove, mkdir, rmdir, ftrunc, frename: nothing is ever written */
        if ((method != 24 && method != 29 && method != 30 && method != 33) || text(c, 1, path, sizeof path)) path[0] = 0;
        note(fs, WSN_NOTE_REFUSED_WRITE, path, method, 0);
        return WSN_AEE_UNSUPPORTED;
    }
    if (method == 15 || method == 23) return WSN_AEE_OK;                  /* print_string, fsync */

    /* everything else is about a descriptor, the first input word */
    const int known = method == 3 || method == 4 || (method >= 8 && method <= 14) || method == 20 || method == 27 || method == 28 ||
                      method == 2;
    if (!known) {
        note(fs, WSN_NOTE_UNSUPPORTED, 0, method << 16 | c->nin << 8 | c->nout, inBytes << 16 | (outBytes & 0xffff));
        return WSN_AEE_UNSUPPORTED;
    }
    const uint32_t fd = inBytes >= 4 ? rd32(in) - 1 : WSN_FS_FDS;
    if (fd >= WSN_FS_FDS || !fs->fd[fd].used || fs->fd[fd].dir != (method == 27 || method == 28)) return WSN_AEE_FAILED;
    if (method == 3 || method == 27) {fs->fd[fd].used = 0; return WSN_AEE_OK;}   /* fclose, closedir */
    if (method == 28) {   /* readdir -> {int32 inode, char name[256], int32 end} : each name directly below, once */
        if (outBytes < 264) return WSN_AEE_BAD;
        const uint32_t skip = fs->fd[fd].prefix, at = fs->fd[fd].at;
        const char *dir = nameAt(&fs->archive, fs->fd[fd].entry);
        if (!skip || at >= fs->archive.count || strncmp(nameAt(&fs->archive, at), dir, skip)) {wr32(c->out[0] + 260, 1); return WSN_AEE_OK;}
        const char *name = nameAt(&fs->archive, at);
        uint32_t n = skip, next = at + 1;
        while (name[n] && name[n] != '/') ++n;
        if (name[n]) while (next < fs->archive.count && !strncmp(nameAt(&fs->archive, next), name, n + 1)) ++next;
        wr32(c->out[0], at + 2);
        memcpy(c->out[0] + 4, name + skip, n - skip);
        fs->fd[fd].at = next;
        return WSN_AEE_OK;
    }
    const uint8_t *data = fs->archive.data + offsetAt(&fs->archive, fs->fd[fd].entry);
    const uint32_t size = lengthAt(&fs->archive, fs->fd[fd].entry), at = fs->fd[fd].at, left = at < size ? size - at : 0;
    if (method == 4 || method == 20) {   /* fread(fd, bytes) -> {read, end}, data; fgets(fd, bytes) -> {end}, line */
        if (inBytes < 8 || c->nout < 2 || outBytes < (method == 4 ? 8 : 4)) return WSN_AEE_BAD;
        uint32_t want = rd32(in + 4), n;
        if (want > c->outLength[1]) want = c->outLength[1];
        if (method == 20) {
            for (n = 0; n < left && n + 1 < want;) if (data[at + n++] == '\n') break;
            wr32(c->out[0], !n);
        } else {
            n = left < want ? left : want;
            wr32(c->out[0], n);
            wr32(c->out[0] + 4, n < want);
        }
        memcpy(c->out[1], data + at, n);
        fs->fd[fd].at = at + n;
        fs->reads++;
        fs->read_bytes += n;
        return WSN_AEE_OK;
    }
    if (method == 9) {   /* fseek(fd, offset, whence) */
        if (inBytes < 12 || rd32(in + 8) > 2) return WSN_AEE_BAD;
        const uint32_t whence = rd32(in + 8);
        const int64_t to = (int64_t)(int32_t)rd32(in + 4) + (whence == 1 ? at : whence == 2 ? size : 0);
        if (to < 0 || to > INT32_MAX) return WSN_AEE_FAILED;
        fs->fd[fd].at = (uint32_t)to;
        return WSN_AEE_OK;
    }
    if (method == 11) {fs->fd[fd].at = 0; return WSN_AEE_OK;}             /* rewind */
    if (method == 14 || (method == 2 && !c->nout)) return WSN_AEE_OK;    /* clearerr, fflush */
    if (method == 2 || method == 10) {                                    /* flen */
        if (outBytes >= 8) wr64(c->out[0], size);
        else if (outBytes >= 4) wr32(c->out[0], size);
        else {
            note(fs, WSN_NOTE_UNSUPPORTED, 0, method << 16 | c->nin << 8 | c->nout, inBytes << 16 | (outBytes & 0xffff));
            return WSN_AEE_UNSUPPORTED;
        }
        return WSN_AEE_OK;
    }
    if (outBytes < 4) return WSN_AEE_BAD;
    wr32(c->out[0], method == 8 ? at : method == 12 ? at >= size : 0);     /* ftell, feof, ferror */
    return WSN_AEE_OK;
}

uint32_t wsn_fs_call(WsnFs *fs, uint32_t handle, uint32_t scalars, const uint8_t *in, uint32_t in_length, uint8_t *out,
                     uint32_t capacity, uint32_t *out_length)
{
    Call c;
    memset(&c, 0, sizeof c);
    *out_length = 0;
    fs->calls++;
    const uint32_t method = scalars >> 24 & 31;
    if (unpack(&c, handle, scalars, in, in_length) || packOut(&c, out, capacity, out_length)) {
        note(fs, WSN_NOTE_UNSUPPORTED, 0, method << 16 | (scalars >> 8 & 0xff00) | (scalars >> 8 & 0xff), UINT32_MAX);
        return WSN_AEE_BAD;
    }
    if (handle == 0) return remotectl(fs, method, &c);
    if (handle == 1) return appsStd(fs, method, &c);
    note(fs, WSN_NOTE_UNSUPPORTED, 0, handle << 24 | method << 16 | c.nin << 8 | c.nout, 0);
    return WSN_AEE_UNSUPPORTED;
}

/* ---- the apps SMMU ---- */
int wsn_smmu_overlap(uint32_t smr, uint32_t id, uint32_t mask)
{
    return smr >> 31 && !((smr ^ id) & ~(smr >> 16 | mask) & 0x7fff);
}
int wsn_smmu_plan(const uint32_t *smr, const uint32_t *s2cr, unsigned slots, const uint32_t (*streams)[2], unsigned slot[2],
                  uint64_t used[4])
{
    unsigned found = 0;
    for (unsigned i = 0; i < 4; ++i) used[i] = 0;
    for (unsigned i = 0; i < slots; ++i) {
        if (!(smr[i] >> 31)) {if (found < 2) slot[found++] = i; continue;}
        for (unsigned s = 0; s < 2; ++s) if (wsn_smmu_overlap(smr[i], streams[s][0], streams[s][1])) return -1;
        used[(s2cr[i] & 255) / 64] |= 1ull << ((s2cr[i] & 255) % 64);   /* whatever its type: 3 is shared by bypassing streams */
    }
    return found == 2 ? 0 : -2;
}
int wsn_smmu_check_tables(const uint64_t *t, uint64_t pool, unsigned pages, uint32_t iova, uint64_t physical, uint32_t bytes)
{
    const uint64_t address = 0xfffffffff000ull;
    uint32_t mapped = 0;
    for (unsigned i = 0; i < 4; ++i) {
        const uint64_t l1 = t[i];
        if (!l1) continue;
        const uint64_t second = ((l1 & address) - pool) / 4096;
        if ((l1 & 3) != 3 || (l1 & address) < pool || !second || second >= pages) return -1;
        for (unsigned j = 0; j < 512; ++j) {
            const uint64_t l2 = t[second * 512 + j];
            if (!l2) continue;
            const uint64_t third = ((l2 & address) - pool) / 4096;
            if ((l2 & 3) != 3 || (l2 & address) < pool || !third || third >= pages) return -1;
            for (unsigned k = 0; k < 512; ++k) {
                const uint64_t leaf = t[third * 512 + k], at = (uint64_t)i << 30 | (uint64_t)j << 21 | (uint64_t)k << 12;
                if (!leaf) continue;
                if ((leaf & 3) != 3 || at < iova || at - iova >= bytes || (leaf & address) != physical + (at - iova) ||
                    (leaf & 7u << 2) || (leaf >> 53 & 3) != 3) return -1;   /* memory attribute 0 is non-cacheable */
                mapped += 4096;
            }
        }
    }
    return mapped == bytes ? 0 : -1;
}

/* ---- the router ---- */
int wsn_qrtr_peek(const uint8_t *p, uint32_t length, uint32_t service, uint32_t our_port, uint32_t *node, uint32_t *port,
                  const uint8_t **data, uint32_t *data_length)
{
    if (length < 32 || rd32(p) != 1 || rd32(p + 20) > length - 32) return WSN_QRTR_NONE;
    const uint32_t type = rd32(p + 4), size = rd32(p + 20);
    if (type == 1 && rd32(p + 28) == our_port) {*node = rd32(p + 8); *port = rd32(p + 12); *data = p + 32; *data_length = size; return WSN_QRTR_DATA;}
    if ((type != 4 && type != 5) || size < 20 || rd32(p + 36) != service) return WSN_QRTR_NONE;
    *node = rd32(p + 44); *port = rd32(p + 48);
    return type == 4 ? WSN_QRTR_ADDED : WSN_QRTR_REMOVED;
}
