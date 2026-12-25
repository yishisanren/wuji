// Host test of the sensor link: WujiSnsCore.c (ring, FastRPC, the DSP's file calls, SMMU choices), the orientation path of WujiSensors.c
// with WujiSensorsCore.c, and the router QcomQrtr.c with its service locator. The kernel's headers are stubs in a scratch directory:
//   T=$(mktemp -d); mkdir $T/pexpert
//   echo 'int PE_parse_boot_argn(const char *, void *, int);' > $T/pexpert/pexpert.h
//   clang -std=gnu11 -Wall -Wextra -Werror -fsanitize=address,undefined -I$T -I<UniXNU kits/ArmSmmu4K> -o $T/t \
//     package/tests/wuji_sns_host.c <kits/ArmSmmu4K>/ArmSmmu4K.c && $T/t [sensors_registry.bin]
// With the tablet's own archive (never in git) the names its DSP is known to ask for are looked up in it too.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define WUJI_LOG_H
#define WUJI_LOG(...) ((void)(verbose && printf(__VA_ARGS__)))
static int verbose;
#include "../WujiSensorsCore.c"
#undef CTRL_BYTES
#define le16 q_le16
#define le32 q_le32
#define put16 q_put16
#define put32 q_put32
#include "../QcomQrtr.c"
#undef le16
#undef le32
#undef put16
#undef put32
#include "../WujiSnsCore.c"
#include "../WujiSensors.c"
#include "ArmSmmu4K.h"

int PE_parse_boot_argn(const char *name, void *value, int size)
{
    assert(!strcmp(name, "wuji-f") && size == 4);
    *(uint32_t *)value = WUJI_F_SENSORS | 4;
    return 1;
}
#define PASS(what) printf("ok  %s\n", what)

/* ---- ring ---- */
static void testRing(void)
{
    uint8_t mem[256], out[256];
    WsnRing r;
    uint32_t kind = 0, next = 0, expect = 0;
    wsn_ring_init(&r, mem, sizeof mem);
    r.head = r.tail = 0xffffff80u;                               /* the counters wrap in the middle */
    assert(wsn_ring_peek(&r, &kind, out, sizeof out) == -1);
    wsn_ring_pop(&r);                                            /* nothing: harmless */
    for (unsigned round = 0; round < 200; ++round) {
        uint8_t in[61];
        for (;; ++next) {
            memset(in, (int)next, sizeof in);
            if (wsn_ring_push(&r, next, in, next % sizeof in)) break;
        }
        assert(next - expect >= 3);
        for (unsigned k = 0; k < 2; ++k, ++expect) {
            const int n = wsn_ring_peek(&r, &kind, out, sizeof out);
            assert(n == (int)(expect % sizeof in) && kind == expect);
            for (int i = 0; i < n; ++i) assert(out[i] == (uint8_t)expect);
            wsn_ring_pop(&r);
        }
    }
    /* full: refused and counted, what is queued stays whole, and room comes back */
    const uint32_t dropped = r.dropped;
    while (wsn_ring_peek(&r, &kind, out, sizeof out) >= 0) wsn_ring_pop(&r);
    assert(wsn_ring_push(&r, 1, mem, 249) == -1 && wsn_ring_push(&r, 1, mem, 0xfffffff8u) == -1);
    memset(out, 7, sizeof out);
    assert(!wsn_ring_push(&r, 7, out, 248) && wsn_ring_push(&r, 8, 0, 0) == -1 && r.dropped == dropped + 3);
    memset(out, 0, sizeof out);
    assert(wsn_ring_peek(&r, &kind, out, 100) == -1 && wsn_ring_peek(&r, &kind, out, sizeof out) == 248 && kind == 7 && out[247] == 7);
    wsn_ring_pop(&r);
    assert(!wsn_ring_push(&r, 9, 0, 0) && wsn_ring_peek(&r, &kind, out, 0) == 0 && kind == 9);
    PASS("ring: order, wrap, full queue refused and counted");
}

/* ---- FastRPC ---- */
static void testRpc(void)
{
    static uint8_t b[0x4000], small[0x1100];
    const uint32_t word[2] = {22, 256};
    const char name[] = "adsp_default_listener";
    const WsnRpcArg a[4] = {{(void *)(uintptr_t)word, 8}, {(void *)(uintptr_t)name, sizeof name}, {0, 8}, {0, 5000}};
    uint32_t at[4];
    memset(b, 0xee, sizeof b);
    const uint32_t used = wsn_rpc_layout(b, sizeof b, 0x10002000, a, 2, 2, at);
    assert(used == 0x3000 && at[0] == 4096 && at[1] == 4096 + 128 && at[2] == 4096 + 256 && at[3] == 4096 + 384);
    for (uint32_t i = 0; i < 4; ++i) {
        const uint64_t pv = rd64(b + 16 * i), page = rd64(b + 96 + 16 * i), size = rd64(b + 96 + 16 * i + 8);
        assert(pv == 0x10002000u + at[i] && rd64(b + 16 * i + 8) == a[i].length);   /* a plain 32-bit IOVA, no kernel address */
        assert(rd32(b + 64 + 8 * i) == 1 && rd32(b + 64 + 8 * i + 4) == i);
        assert(page == (5ull << 56 | 0x10003000) && size == (i == 3 ? 0x2000 : 0x1000));
    }
    for (unsigned i = 160; i < 4096; ++i) assert(!b[i]);
    assert(!memcmp(b + at[0], word, 8) && !memcmp(b + at[1], name, sizeof name) && !b[at[2]] && !b[at[3] + 4999]);
    assert(!wsn_rpc_layout(small, sizeof small, 0x10000000, a, 2, 2, at));
    assert(wsn_rpc_layout(b, sizeof b, 0x10000000, 0, 0, 0, at) == 4096);
    uint8_t m[WSN_RPC_MESSAGE];
    const uint64_t ctx = wsn_rpc_context(0x1234, 2);
    wsn_rpc_message(m, 3, 4, 2, 2, ctx, 0x10002000, used);
    assert(ctx == 0x12340302 && rd32(m) == 1 && rd64(m + 8) == ctx && rd32(m + 16) == 3 && rd32(m + 20) == 0x04020200 &&
           rd64(m + 24) == (5ull << 56 | 0x10002000) && rd64(m + 32) == 0x3000);
    wsn_rpc_message(m, 1, 0, 1, 0, ctx, 0x10002000, 0x1000);
    assert(rd32(m) == 0 && rd32(m + 20) == 0x00010000);

    /* answers: {u64 context, s32 result} and, for version 2, {u32 flags, u32 early wake time, u32 version} */
    uint8_t r[24] = {0};
    uint64_t c; int32_t rv; uint32_t f;
    wr64(r, ctx | 1); wr32(r + 8, (uint32_t)-5); wr32(r + 12, 1); wr32(r + 16, 300); wr32(r + 20, 2);
    assert(wsn_rpc_answer(r, 24, &c, &rv, &f) == 0 && c == (ctx & ~15ull) && f == 1);   /* early wake-up: not the answer */
    wr32(r + 12, 0);
    assert(wsn_rpc_answer(r, 24, &c, &rv, &f) == 1 && rv == -5 && !f);
    assert(wsn_rpc_answer(r, 12, &c, &rv, &f) == 1 && wsn_rpc_answer(r, 11, &c, &rv, &f) == -1);
    wr32(r + 12, 1); wr32(r + 20, 1);
    assert(wsn_rpc_answer(r, 24, &c, &rv, &f) == 1);                                    /* no version 2: the words are not flags */
    PASS("fastrpc: layout with IOVAs only, message, early wake-up filtered");
}

/* ---- the archive and the file calls ---- */
static uint8_t gArchive[4096], gOut[WSN_FS_READ_MAX + 4096];
static uint32_t gArchiveBytes, gOutLength;
static WsnFs gFs;
static struct {char text[300]; uint32_t a, b;} gLast;
static void onNote(WsnFs *fs, unsigned what, const char *s, uint32_t a, uint32_t b)
{
    (void)fs; (void)what;
    snprintf(gLast.text, sizeof gLast.text, "%s", s ? s : "");
    gLast.a = a; gLast.b = b;
}
#define LONG_NAME "sensors/registry/qcom_canoe_camera_module_with_a_name_that_is_a_hundred_and_nineteen_bytes_long_in_the_archive.jsonxxxx"
static const char *const kNames[][2] = {   /* in byte order */
    {"sensors/config/json.lst", "a.json\nb.json\n"}, {"sensors/config/lsm6dsv.json", "{}"}, {"sensors/registry/empty", ""},
    {"sensors/registry/lsm6dsv_0_platform.accel.fac_cal.bias", "0123456789"}, {LONG_NAME, "long"},
    {"sensors/registry/sns_x", "x"}, {"sensors/regroot/sns_reg_version", "version=1"}, {"sensors/sns_reg_config", "file=input=json.lst\n"},
    {"socinfo/soc_id", "660\n"},
};
static void pack(void)
{
    enum {N = sizeof kNames / sizeof kNames[0]};
    uint32_t at = 16 + 128 * N;
    memset(gArchive, 0, sizeof gArchive);
    memcpy(gArchive, "OPDSNSR2", 8);
    for (uint32_t i = 0; i < N; ++i) {
        uint8_t *e = gArchive + 16 + 128 * i;
        const uint32_t n = (uint32_t)strlen(kNames[i][1]);
        assert(strlen(kNames[i][0]) < 120);
        memcpy(e, kNames[i][0], strlen(kNames[i][0]));
        wr32(e + 120, at); wr32(e + 124, n);
        memcpy(gArchive + at, kNames[i][1], n);
        at += (n + 3) & ~3u;
    }
    wr32(gArchive + 8, N); wr32(gArchive + 12, at);
    gArchiveBytes = at;
}
static int look(const char *path) {uint32_t i, p; return wsn_fs_lookup(&gFs.archive, path, &i, &p);}

static void testLookup(void)
{
    uint32_t i, p;
    pack();
    assert(strlen(LONG_NAME) == 119);
    assert(!wsn_archive_open(&gFs.archive, gArchive, gArchiveBytes));
    assert(look("/mnt/vendor/persist/sensors/registry/registry/sns_x") == WSN_FS_FILE);
    assert(look("/persist/sensors/registry/registry/sns_x") == WSN_FS_FILE);
    assert(look("/mnt/vendor/persist/sensors//registry/registry///sns_x") == WSN_FS_FILE);
    assert(look("/mnt/vendor/persist/sensors/registry/sns_reg_version") == WSN_FS_FILE);
    assert(look("/vendor/etc/sensors/sns_reg_config") == WSN_FS_FILE && look("/sys/devices/soc0/soc_id") == WSN_FS_FILE);
    assert(wsn_fs_lookup(&gFs.archive, "/persist/sensors/registry/registry/qcom_canoe_camera_module_with_a_name_that_is_a_hundred_and_nineteen_bytes_long_in_the_archive.jsonxxxx"
                        , &i, &p) == WSN_FS_FILE && i == 4);
    /* directories, with and without the slash */
    const char *const dirs[] = {"/mnt/vendor/persist/sensors/registry/registry/", "/mnt/vendor/persist/sensors/registry/registry",
                                "/mnt/vendor/persist/sensors/registry", "/mnt/vendor/persist/sensors", "/persist/sensors/",
                                "/vendor/etc/sensors", "/vendor/etc/sensors/config", "/sys/devices/soc0"};
    for (unsigned k = 0; k < sizeof dirs / sizeof dirs[0]; ++k) assert(look(dirs[k]) == WSN_FS_DIR);
    /* misses, and what is refused */
    assert(look("/mnt/vendor/persist/sensors/registry/registry/sns_") == WSN_FS_MISSING);
    assert(look("/mnt/vendor/persist/sensors/registry/registry/lsm6dsv_0_platform") == WSN_FS_MISSING);
    assert(look("/odm/etc/sensor/config") == WSN_FS_MISSING);
    assert(look("/vendor/etc/sensorsX/a") == WSN_FS_REFUSED && look("/data/x") == WSN_FS_REFUSED && look("a.json") == WSN_FS_REFUSED &&
           look("") == WSN_FS_REFUSED && look("/") == WSN_FS_REFUSED);
    assert(look("/vendor/etc/sensors/../sensors/sns_reg_config") == WSN_FS_REFUSED &&
           look("/mnt/vendor/persist/sensors/registry/registry/../../..") == WSN_FS_REFUSED);
    char big[600];
    memset(big, 'a', sizeof big); memcpy(big, "/vendor/etc/sensors/", 20);
    big[220] = 0; assert(look(big) == WSN_FS_MISSING);
    big[220] = 'a'; big[599] = 0; assert(look(big) == WSN_FS_REFUSED);

    /* damaged archives */
    WsnArchive a;
    static uint8_t t[sizeof gArchive];
    const struct {uint32_t at; uint8_t v;} bad[] = {
        {7, '1'}, {8, 0}, {9, 0x40}, {12, 0x01}, {16, 0}, {16, 't'}, {16 + 4 * 128 + 119, 'x'}, {16 + 120, 0}, {16 + 122, 1}, {16 + 126, 1}};
    for (unsigned k = 0; k < sizeof bad / sizeof bad[0]; ++k) {
        memcpy(t, gArchive, sizeof t);
        t[bad[k].at] = bad[k].v;
        assert(wsn_archive_open(&a, t, gArchiveBytes) == -1 && !a.count);
    }
    assert(wsn_archive_open(&a, gArchive, gArchiveBytes - 1) == -1 && wsn_archive_open(&a, gArchive, 15) == -1);
    PASS("registry lookup: files, both spellings, directories, misses, '..' and foreign paths refused, damaged archives refused");
}

/* One call packed as the DSP's listener packs it; outs < 0: without the output lengths. */
typedef struct {const void *p; uint32_t n;} In;
static uint32_t call(uint32_t handle, uint32_t method, const In *in, uint32_t nin, int nout, uint32_t o0, uint32_t o1)
{
    static uint8_t b[2048];
    uint32_t at = 0;
    const int lengths = nout >= 0;
    const uint32_t outs = (uint32_t)(lengths ? nout : -nout);
    memset(b, 0, sizeof b);
    for (uint32_t i = 0; i < nin; ++i) {
        wr32(b + at, in[i].n); at += 4;
        if (in[i].n) {at = (at + 7) & ~7u; memcpy(b + at, in[i].p, in[i].n); at += in[i].n;}
    }
    if (lengths) for (uint32_t i = 0; i < outs; ++i, at += 4) wr32(b + at, i ? o1 : o0);
    memset(gOut, 0xee, sizeof gOut);
    uint8_t *exact = malloc(at ? at : 1);                        /* so that the sanitizer sees a read past the end */
    memcpy(exact, b, at);
    const uint32_t r = wsn_fs_call(&gFs, handle, method << 24 | nin << 16 | outs << 8, exact, at, gOut, sizeof gOut, &gOutLength);
    free(exact);
    return r;
}
static uint32_t fopenEnv(const char *path, const char *mode)
{
    const uint32_t lens[4] = {18, 2, (uint32_t)strlen(path) + 1, (uint32_t)strlen(mode) + 1};
    const In in[5] = {{lens, 16}, {"ADSP_LIBRARY_PATH", 18}, {";", 2}, {path, lens[2]}, {mode, lens[3]}};
    return call(1, 19, in, 5, 1, 4, 0);
}
static uint32_t words(uint32_t method, uint32_t a, uint32_t b, uint32_t c, uint32_t n, int nout, uint32_t o0, uint32_t o1)
{
    const uint32_t w[3] = {a, b, c};
    const In in = {w, 4 * n};
    return call(1, method, &in, 1, nout, o0, o1);
}
static uint32_t statPath(const char *path)
{
    const uint32_t w[2] = {31, (uint32_t)strlen(path) + 1};
    const In in[2] = {{w, 8}, {path, w[1]}};
    return call(1, 31, in, 2, 1, 96, 0);
}

static void testCalls(void)
{
    const char bias[] = "/mnt/vendor/persist/sensors/registry/registry/lsm6dsv_0_platform.accel.fac_cal.bias";
    gFs.note = onNote;
    /* apps_remotectl: open and close */
    const uint32_t two[2] = {9, 256};
    const In open[2] = {{two, 8}, {"apps_std", 9}}, other[2] = {{two, 8}, {"apps_foo", 9}};
    assert(!call(0, 0, open, 2, 2, 8, 256) && rd32(gOut) == 8 && rd32(gOut + 8) == 1 && !rd32(gOut + 12) && rd32(gOut + 16) == 256 && gOutLength == 24 + 256);
    assert(call(0, 0, other, 2, 2, 8, 256) && !rd32(gOut + 8) && rd32(gOut + 12) == UINT32_MAX);
    assert(!call(0, 1, open, 1, 2, 4, 0) && gOutLength == 16);

    /* open, length by both numbers, read with the end flag and zero padding, seek, close */
    assert(!fopenEnv(bias, "r") && gOutLength == 12 && !strcmp(gLast.text, bias) && gLast.a == 10);
    const uint32_t fd = rd32(gOut + 8);
    assert(fd == 1);
    assert(!words(2, fd, 0, 0, 1, 1, 8, 0) && rd64(gOut + 8) == 10);          /* OPPO's DSP: flen */
    assert(!words(2, fd, 0, 0, 1, 0, 0, 0) && gOutLength == 0);               /* the IDL's: fflush */
    assert(!words(10, fd, 0, 0, 1, 1, 8, 0) && rd64(gOut + 8) == 10);
    assert(words(10, fd, 0, 0, 1, 0, 0, 0) == WSN_AEE_UNSUPPORTED && gLast.a == (10 << 16 | 1 << 8) && gLast.b == 4 << 16);
    assert(!words(4, fd, 4, 0, 2, 2, 8, 4) && rd32(gOut + 8) == 4 && !rd32(gOut + 12) && !memcmp(gOut + 24, "0123", 4));
    assert(!words(8, fd, 0, 0, 1, 1, 4, 0) && rd32(gOut + 8) == 4);
    assert(!words(4, fd, 16, 0, 2, 2, 8, 16) && rd32(gOut + 8) == 6 && rd32(gOut + 12) == 1 && !memcmp(gOut + 24, "456789\0\0\0\0\0\0\0\0\0\0", 16) && gOutLength == 40);
    assert(!words(12, fd, 0, 0, 1, 1, 4, 0) && rd32(gOut + 8) == 1);
    assert(!words(9, fd, (uint32_t)-3, 2, 3, 0, 0, 0) && !words(4, fd, 3, 0, 2, 2, 8, 3) && !memcmp(gOut + 24, "789", 3) && !rd32(gOut + 12));
    assert(words(9, fd, (uint32_t)-11, 2, 3, 0, 0, 0) && words(9, fd, 0, 3, 3, 0, 0, 0));
    assert(!words(9, fd, 1000, 0, 3, 0, 0, 0) && !words(4, fd, 8, 0, 2, 2, 8, 8) && !rd32(gOut + 8) && rd32(gOut + 12) == 1);
    assert(!words(11, fd, 0, 0, 1, 0, 0, 0) && !words(4, fd, 2, 0, 2, -2, 0, 0) && !memcmp(gOut + 24, "01", 2));   /* lengths left out */
    assert(!words(3, fd, 0, 0, 1, 0, 0, 0) && words(3, fd, 0, 0, 1, 0, 0, 0) && words(4, fd, 4, 0, 2, 2, 8, 4));
    assert(words(4, 0, 4, 0, 2, 2, 8, 4) && words(4, 99, 4, 0, 2, 2, 8, 4) && words(4, 0xffffffff, 4, 0, 2, 2, 8, 4));

    /* an answer that does not fit is an error, not an overflow */
    assert(!fopenEnv(bias, "rb"));
    assert(words(4, 1, 0x7fffffff, 0, 2, 2, 8, 0x7fffffff) == WSN_AEE_BAD && gOutLength == 0);
    assert(!words(3, 1, 0, 0, 1, 0, 0, 0));

    /* directories: stat says directory, fopen refuses, opendir lists each name once */
    assert(!statPath("/mnt/vendor/persist/sensors/registry/registry") && rd32(gOut + 8 + 24) == 040555 && !rd64(gOut + 8 + 40));
    assert(!statPath(bias) && rd32(gOut + 8 + 24) == 0100444 && rd64(gOut + 8 + 40) == 10 && gOutLength == 104);
    assert(statPath("/vendor/etc/sensors/none") == WSN_AEE_FAILED && statPath("/vendor/etc/sensors/../x") == WSN_AEE_FAILED);
    const uint32_t misses = gFs.notes[WSN_NOTE_MISS], refused = gFs.notes[WSN_NOTE_REFUSED_PATH];
    assert(fopenEnv("/mnt/vendor/persist/sensors/registry/registry", "r") == WSN_AEE_FAILED && !rd32(gOut + 8) && gLast.a == 0);
    assert(fopenEnv("/vendor/etc/sensors/../../etc/passwd", "r") == WSN_AEE_FAILED && gFs.notes[WSN_NOTE_MISS] == misses + 1 &&
           gFs.notes[WSN_NOTE_REFUSED_PATH] == refused + 1);
    const In dir[2] = {{two, 4}, {"/vendor/etc/sensors", 20}};
    assert(!call(1, 26, dir, 2, 1, 8, 0) && rd64(gOut + 8) == 1);
    assert(!words(28, 1, 0, 0, 2, 1, 264, 0) && !strcmp((char *)gOut + 12, "config") && !rd32(gOut + 8 + 260));
    assert(!words(28, 1, 0, 0, 2, 1, 264, 0) && !strcmp((char *)gOut + 12, "registry"));
    assert(!words(28, 1, 0, 0, 2, 1, 264, 0) && !strcmp((char *)gOut + 12, "regroot"));
    assert(!words(28, 1, 0, 0, 2, 1, 264, 0) && !strcmp((char *)gOut + 12, "sns_reg_config") && !rd32(gOut + 8 + 260));
    assert(!words(28, 1, 0, 0, 2, 1, 264, 0) && rd32(gOut + 8 + 260) == 1);
    assert(words(4, 1, 4, 0, 2, 2, 8, 4) && !words(27, 1, 0, 0, 2, 0, 0, 0));       /* a directory is not readable */

    /* writes are refused and named, whatever the call */
    const uint32_t writes = gFs.notes[WSN_NOTE_REFUSED_WRITE];
    const char *const modes[] = {"w", "wb", "a", "r+", "rb+"};
    for (unsigned k = 0; k < 5; ++k) assert(fopenEnv(bias, modes[k]) == WSN_AEE_UNSUPPORTED && !rd32(gOut + 8) && !strcmp(gLast.text, bias));
    assert(words(5, 1, 0, 0, 1, 1, 8, 0) == WSN_AEE_UNSUPPORTED && words(31, 32, 1, 0, 3, 0, 0, 0) == WSN_AEE_UNSUPPORTED);
    const In rm[2] = {{two, 4}, {bias, sizeof bias}};
    assert(call(1, 24, rm, 2, 0, 0, 0) == WSN_AEE_UNSUPPORTED && !strcmp(gLast.text, bias) && gFs.notes[WSN_NOTE_REFUSED_WRITE] == writes + 8);

    /* unknown methods, handles and malformed requests */
    assert(words(18, 1, 2, 3, 3, 1, 4, 0) == WSN_AEE_UNSUPPORTED && gLast.a == (18 << 16 | 1 << 8 | 1) && gLast.b == (12 << 16 | 4));
    assert(call(2, 1, open, 1, 0, 0, 0) == WSN_AEE_UNSUPPORTED);
    uint8_t junk[8] = {0xff, 0xff, 0xff, 0xff, 1, 2, 3, 4};
    assert(wsn_fs_call(&gFs, 1, 4 << 24 | 1 << 16 | 2 << 8, junk, 8, gOut, sizeof gOut, &gOutLength) == WSN_AEE_BAD);
    assert(wsn_fs_call(&gFs, 1, 4 << 24 | 9 << 16, junk, 8, gOut, sizeof gOut, &gOutLength) == WSN_AEE_BAD);
    srand(1);
    for (unsigned k = 0; k < 200000; ++k) {                                         /* noise never leaves the buffers */
        uint8_t n[64];
        for (unsigned i = 0; i < sizeof n; ++i) n[i] = (uint8_t)(rand() % 3 ? 0 : rand() % 40);
        (void)wsn_fs_call(&gFs, (uint32_t)rand() % 3, (uint32_t)rand() << 8 & 0x1f030300, n, (uint32_t)rand() % 65, gOut, 512, &gOutLength);
        assert(gOutLength <= 512);
    }
    /* descriptors run out without harm */
    memset(gFs.fd, 0, sizeof gFs.fd);
    for (unsigned k = 0; k < WSN_FS_FDS; ++k) assert(!fopenEnv(bias, "r"));
    assert(fopenEnv(bias, "r") == WSN_AEE_FAILED && gLast.a == 2);
    PASS("apps_std: read-only files and directories, writes refused, methods 2/10 by shape, malformed requests");
}

static void testRealArchive(const char *path)
{
    FILE *f = fopen(path, "rb");
    assert(f);
    static uint8_t b[32 << 20];
    const size_t n = fread(b, 1, sizeof b, f);
    fclose(f);
    WsnArchive a;
    assert(!wsn_archive_open(&a, b, n));
    const char *const files[] = {"/vendor/etc/sensors/sns_reg_config", "/vendor/etc/sensors/config/json.lst", "/sys/devices/soc0/soc_id",
                                 "/mnt/vendor/persist/sensors/registry/sns_reg_version", "/mnt/vendor/persist/sensors/registry/parsed_file_list.csv"};
    uint32_t i, p, longest = 0;
    for (unsigned k = 0; k < sizeof files / sizeof files[0]; ++k) assert(wsn_fs_lookup(&a, files[k], &i, &p) == WSN_FS_FILE);
    assert(wsn_fs_lookup(&a, "/mnt/vendor/persist/sensors/registry/registry", &i, &p) == WSN_FS_DIR);
    for (uint32_t k = 0; k < a.count; ++k) {                                        /* every entry is found under its device path */
        char real[256];
        for (unsigned t = 0; t < sizeof kTrees / sizeof kTrees[0]; ++t) {
            const size_t v = strlen(kTrees[t][1]);
            if (strncmp(nameAt(&a, k), kTrees[t][1], v) || nameAt(&a, k)[v] != '/') continue;
            if (!strcmp(kTrees[t][1], "sensors") && (!strncmp(nameAt(&a, k), "sensors/reg", 11))) continue;
            snprintf(real, sizeof real, "%s%s", kTrees[t][0], nameAt(&a, k) + v);
            assert(wsn_fs_lookup(&a, real, &i, &p) == WSN_FS_FILE && i == k);
        }
        if (strlen(nameAt(&a, k)) > longest) longest = (uint32_t)strlen(nameAt(&a, k));
    }
    printf("ok  the tablet's archive: %u files, %zu bytes, longest name %u, every file found by its device path\n", a.count, n, longest);
}

/* ---- SMMU ---- */
static void testSmmu(void)
{
    /* the tablet's table from the logs (docs/2026-12-22-autorotate-plan.md, section 5) */
    static const uint32_t streams[2][2] = {{0x1005, 0x80}, {0x1045, 0x20}};
    uint32_t smr[122] = {0x80000060, 0x80000540, 0x80000800, 0x800000b6, 0x800000a3, 0x80000040, 0x800000c0, 0x80000536, 0x80000523,
                         0x80001401, 0x80801001, 0x80201041};
    uint32_t s2cr[122] = {0, 1, 2, 3, 3, 4, 5, 3, 3, 79, 3, 3};
    unsigned slot[2];
    uint64_t used[4];
    assert(!wsn_smmu_plan(smr, s2cr, 122, streams, slot, used) && slot[0] == 12 && slot[1] == 13);
    assert(used[0] == 0x3f && used[1] == 1ull << 15);
    assert(wsn_smmu_overlap(0x80001005, 0x1005, 0x80) && wsn_smmu_overlap(0x80001085, 0x1005, 0x80) && !wsn_smmu_overlap(0x00001005, 0x1005, 0x80));
    assert(wsn_smmu_overlap(0x807f1000, 0x1045, 0x20) && !wsn_smmu_overlap(0x80801001, 0x1005, 0x80) && !wsn_smmu_overlap(0x80001006, 0x1005, 0x80));
    smr[20] = 0x80001065;                                                          /* somebody has one of ours */
    assert(wsn_smmu_plan(smr, s2cr, 122, streams, slot, used) == -1);
    smr[20] = 0;
    for (unsigned i = 0; i < 122; ++i) if (!smr[i] && i != 50) smr[i] = 0x80002000 + i;
    assert(wsn_smmu_plan(smr, s2cr, 122, streams, slot, used) == -2);

    /* the kit's tables pass the walk; any single wrong entry does not */
    static uint64_t t[3 * 512] __attribute__((aligned(4096)));
    const uint64_t pool = 0x8b0003000ull, pa = 0x8a0020000ull;
    const ArmSmmu4KConfig cfg = {32, 36, pool, 32};
    const ArmSmmu4KRange range = {0x10000000, pa, 0x20000, ArmSmmu4KRead | ArmSmmu4KWrite, 0, 2};
    ArmSmmu4KResult result;
    assert(ArmSmmu4KBuild(&cfg, &range, 1, t, 3, &result) == ArmSmmu4KSuccess && result.table_pages == 3 && result.start_level == 1);
    assert(!wsn_smmu_check_tables(t, pool, 3, 0x10000000, pa, 0x20000));
    assert(wsn_smmu_check_tables(t, pool, 3, 0x10000000, pa + 0x1000, 0x20000) && wsn_smmu_check_tables(t, pool, 3, 0x10000000, pa, 0x1f000) &&
           wsn_smmu_check_tables(t, pool, 3, 0x10000000, pa, 0x21000));
    unsigned caught = 0;
    for (unsigned i = 0; i < 3 * 512; ++i) {
        if (!t[i]) continue;
        const uint64_t keep = t[i];
        t[i] ^= 1ull << 13; caught += wsn_smmu_check_tables(t, pool, 3, 0x10000000, pa, 0x20000) != 0;
        t[i] = 0;           caught += wsn_smmu_check_tables(t, pool, 3, 0x10000000, pa, 0x20000) != 0;
        t[i] = keep;
    }
    assert(caught == 2 * 34);
    t[2 * 512 + 40] = pa | 3;
    assert(wsn_smmu_check_tables(t, pool, 3, 0x10000000, pa, 0x20000));
    const ArmSmmu4KRange cached = {0x10000000, pa, 0x20000, ArmSmmu4KRead | ArmSmmu4KWrite, 1, 2};
    assert(ArmSmmu4KBuild(&cfg, &cached, 1, t, 3, &result) == ArmSmmu4KSuccess && wsn_smmu_check_tables(t, pool, 3, 0x10000000, pa, 0x20000));
    PASS("smmu: free slots, overlap, used banks; page tables walked, every wrong entry caught, write-back refused");
}

/* ---- the router ---- */
static uint8_t gSent[8][512];
static uint32_t gSentLength[8], gSentCount;
static int routerSend(void *c, const uint8_t *p, uint32_t n)
{
    (void)c;
    if (gSentCount == 8) return -1;
    memcpy(gSent[gSentCount], p, n); gSentLength[gSentCount++] = n;
    return 0;
}
static uint32_t gRequests;
static void routerRequest(void *c, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t from, const uint8_t *d, uint32_t n)
{
    static const char *const none[] = {0};
    static const QcomPdDomain domains[] = {{"msm/adsp/root_pd", 74, none}, {"msm/adsp/sensor_pd", 74, none}};
    uint8_t out[400];
    (void)c;
    const uint32_t size = qcom_servloc_answer(domains, 2, d, n, out, sizeof out);
    assert(size && node == 5 && !qcom_qrtr_send_data(q, port, node, from, out, size));
    gRequests++;
}
static uint32_t packet(uint8_t *p, uint32_t type, uint32_t from, uint32_t to, uint32_t confirm, const void *d, uint32_t n)
{
    const uint32_t h[8] = {1, type, 5, from, confirm, n, 1, to};
    memcpy(p, h, 32); memcpy(p + 32, d, n);
    return 32 + ((n + 3) & ~3u);
}
static void testRouter(void)
{
    QcomQrtr q;
    uint8_t p[256] = {0};
    uint32_t node, port, n;
    const uint8_t *d;
    qcom_qrtr_init(&q, 1, routerSend, 0);
    assert(!qcom_qrtr_add_service(&q, QCOM_SERVLOC_SERVICE, QCOM_SERVLOC_INSTANCE, 0x4001, routerRequest, 0));
    qcom_qrtr_start(&q);
    const uint32_t hello[5] = {2}, service[5] = {4, 400, 1, 5, 77}, gone[5] = {5, 400, 1, 5, 77};
    uint32_t size = packet(p, 2, QCOM_QRTR_PORT_CTRL, QCOM_QRTR_PORT_CTRL, 0, hello, 20);
    assert(!wsn_qrtr_peek(p, size, 400, 0x4002, &node, &port, &d, &n) && !qcom_qrtr_receive(&q, p, size));
    assert(gSentCount == 2 && rd32(gSent[1] + 4) == QCOM_QRTR_NEW_SERVER && rd32(gSent[1] + 36) == 64 && rd32(gSent[1] + 48) == 0x4001);
    size = packet(p, 4, QCOM_QRTR_PORT_CTRL, QCOM_QRTR_PORT_CTRL, 0, service, 20);
    assert(wsn_qrtr_peek(p, size, 400, 0x4002, &node, &port, &d, &n) == WSN_QRTR_ADDED && node == 5 && port == 77);
    assert(wsn_qrtr_peek(p, size, 401, 0x4002, &node, &port, &d, &n) == WSN_QRTR_NONE && wsn_qrtr_peek(p, 51, 400, 0x4002, &node, &port, &d, &n) == WSN_QRTR_NONE);
    size = packet(p, 5, QCOM_QRTR_PORT_CTRL, QCOM_QRTR_PORT_CTRL, 0, gone, 20);
    assert(wsn_qrtr_peek(p, size, 400, 0x4002, &node, &port, &d, &n) == WSN_QRTR_REMOVED);
    /* the locator, asked for tms/servreg: two domains */
    uint8_t ask[64] = {0, 9, 0, 0x21, 0, 14, 0, 1, 11, 0};
    memcpy(ask + 10, "tms/servreg", 11);
    size = packet(p, 1, 42, 0x4001, 0, ask, 21);
    gSentCount = 0;
    assert(!qcom_qrtr_receive(&q, p, size) && gRequests == 1 && gSentCount == 1 && rd32(gSent[0] + 28) == 42);
    const char *want = "msm/adsp/sensor_pd";
    unsigned found = 0;
    for (uint32_t i = 0; i + 18 <= gSentLength[0]; ++i) found += !memcmp(gSent[0] + i, want, 18);
    assert(found == 1);
    /* data for our client's port goes to the sensors; the library still answers its flow control */
    size = packet(p, 1, 77, 0x4002, 1, "abcde", 5);
    gSentCount = 0;
    assert(wsn_qrtr_peek(p, size, 400, 0x4002, &node, &port, &d, &n) == WSN_QRTR_DATA && n == 5 && !memcmp(d, "abcde", 5) && port == 77);
    assert(!qcom_qrtr_receive(&q, p, size) && gSentCount == 1 && rd32(gSent[0] + 4) == QCOM_QRTR_RESUME_TX);
    /* what resumes is the sender's count for our end (1:0x4002), told port to port */
    assert(rd32(gSent[0] + 12) == 0x4002 && rd32(gSent[0] + 24) == 5 && rd32(gSent[0] + 28) == 77);
    assert(rd32(gSent[0] + 32) == QCOM_QRTR_RESUME_TX && rd32(gSent[0] + 36) == 1 && rd32(gSent[0] + 40) == 0x4002);
    PASS("router: hello, service 400 announced and withdrawn, locator answers sensor_pd, flow control");
}

/* ---- orientation, through the sensor client as the DSP drives it ---- */
static uint8_t gRequest[256];
static uint32_t gRequestCount;
static int gFull;                                               /* the owner's queue has no room */
static int qmiSend(void *c, const uint8_t *m, uint32_t n) {(void)c; if (gFull) return -1; memcpy(gRequest, m, n); gRequestCount++; return 0;}
static uint32_t field(uint8_t *p, uint32_t at, uint8_t key, const void *d, uint32_t n) {p[at++] = key; if ((key & 7) == 2) p[at++] = (uint8_t)n; memcpy(p + at, d, n); return at + n;}
/* A report from sensor suid with one event. */
static void report(const uint64_t suid[2], uint32_t id, const uint8_t *payload, uint32_t length)
{
    uint8_t s[18], e[128], m[200], q[220];
    const uint64_t time = 1;
    uint32_t n = field(s, field(s, 0, 0x09, &suid[0], 8), 0x11, &suid[1], 8);
    uint32_t k = field(e, 0, 0x0d, &id, 4);
    k = field(e, k, 0x11, &time, 8); k = field(e, k, 0x1a, payload, length);
    n = field(m, field(m, 0, 0x0a, s, n), 0x12, e, k);
    q[0] = 4; q[1] = q[2] = 0; q[3] = 0x21; q[4] = 0; q[5] = (uint8_t)(n + 5); q[6] = 0;
    q[7] = 2; q[8] = (uint8_t)(n + 2); q[9] = 0; q[10] = (uint8_t)n; q[11] = 0;
    memcpy(q + 12, m, n);
    wuji_sensors_receive(q, n + 12);
}
static const uint64_t kLookup[2] = {WSN_SUID_LOOKUP_WORD, WSN_SUID_LOOKUP_WORD}, kImu[2] = {0x1111, 0x2222}, kLux[2] = {0x3333, 0x4444};
static void sample(float x, float y, float z)
{
    const float v[3] = {x, y, z};
    uint8_t p[16] = {0x0a, 12};
    memcpy(p + 2, v, 12);
    report(kImu, WSN_MSGID_STD_SENSOR_EVENT, p, 14);
}
static void samples(unsigned n, float x, float y, float z) {while (n--) sample(x, y, z);}
static void find(const char *type, const uint64_t suid[2])
{
    uint8_t p[48], s[18];
    const uint32_t n = field(s, field(s, 0, 0x09, &suid[0], 8), 0x11, &suid[1], 8);
    report(kLookup, WSN_MSGID_SUID_EVENT, p, field(p, field(p, 0, 0x0a, type, (uint32_t)strlen(type)), 0x12, s, n));
}
static void findAccel(void) {find("accel", kImu);}
static void light(float lux, float raw)
{
    const float v[2] = {lux, raw};   /* the driver adds its raw count behind the level */
    uint8_t p[12] = {0x0a, 8};
    memcpy(p + 2, v, 8);
    report(kLux, WSN_MSGID_STD_SENSOR_EVENT, p, 10);
}
/* The DSP's answer to our request number transaction. */
static void response(uint16_t transaction, uint16_t result)
{
    const uint8_t m[] = {2, (uint8_t)transaction, (uint8_t)(transaction >> 8), 0x20, 0, 7, 0, 2, 4, 0, (uint8_t)(result != 0), 0, (uint8_t)result, 0};
    wuji_sensors_receive(m, sizeof m);
}
/* Before the machine sleeps: off only with the DSP's yes to this very request. */
static void testQuiet(void)
{
    assert(wuji_sensors_streaming() && wuji_sensors_quieted());
    const uint32_t before = gRequestCount;
    assert(!wuji_sensors_quiet() && gRequestCount == before + 1 && !wuji_sensors_quieted());
    const uint16_t asked = (uint16_t)(gRequest[1] | gRequest[2] << 8);
    response((uint16_t)(asked - 1), 0); assert(!wuji_sensors_quieted());       /* the last request's answer, late */
    response(asked, 3); assert(!wuji_sensors_quieted());                       /* refused */
    samples(3, 0, 9.8f, 0); assert(!wuji_sensors_quieted());
    response(asked, 0); assert(wuji_sensors_quieted());
    /* asked again and never answered; the next attach starts over */
    assert(!wuji_sensors_quiet() && !wuji_sensors_quieted());
    wuji_sensors_detach(); assert(!wuji_sensors_quieted());
    assert(!wuji_sensors_attach(qmiSend, 0) && wuji_sensors_quieted());
    /* the light sensor found after it: not started, but known. Asked for with nothing attached, it holds back nothing of the next attach */
    findAccel(); assert(!wuji_sensors_quiet());
    const uint32_t late = gRequestCount;
    find("ambient_light", kLux); light(5, 5); assert(gRequestCount == late && gS.known[kLight] && !gS.streaming[kLight]);
    wuji_sensors_detach(); assert(!wuji_sensors_quiet() && !wuji_sensors_attach(qmiSend, 0));
    find("ambient_light", kLux); assert(gRequestCount == late + 3 && gS.streaming[kLight]);
    wuji_sensors_detach(); assert(!wuji_sensors_attach(qmiSend, 0));
    PASS("quiet: the DSP's yes to the request to stop, not to another one, not a no");
}
/* The dark: the direction is unknown at once, whatever still comes, and the first sample after the next attach says it. */
static void testRest(void)
{
    findAccel(); samples(1, 0, 9.8f, 0); assert(wuji_sensors_degrees() == 0 && !wuji_sensors_resting());
    const uint32_t before = gRequestCount, seen = (uint32_t)wuji_sensors_accel[3];
    assert(!wuji_sensors_rest() && gRequestCount == before + 1 && wuji_sensors_resting() && !wuji_sensors_quieted() && wuji_sensors_degrees() == -1);
    samples(5, 9.8f, 0, 0); assert(wuji_sensors_degrees() == -1 && (uint32_t)wuji_sensors_accel[3] == seen + 5);
    response((uint16_t)(gRequest[1] | gRequest[2] << 8), 0); assert(wuji_sensors_quieted());
    samples(5, 9.8f, 0, 0); assert(wuji_sensors_degrees() == -1);
    wuji_sensors_detach(); assert(!wuji_sensors_resting());
    samples(1, 9.8f, 0, 0); assert(wuji_sensors_degrees() == -1);
    assert(!wuji_sensors_attach(qmiSend, 0)); findAccel(); assert(wuji_sensors_degrees() == -1);
    samples(1, 9.8f, 0, 0); assert(wuji_sensors_degrees() == 270);
    samples(2, 0, 9.8f, 0); assert(wuji_sensors_degrees() == 270);
    /* at rest no answer starts a stream: not the first one, not one that comes again after a start for which there was no room */
    for (int again = 0; again < 2; ++again) {
        wuji_sensors_detach(); assert(!wuji_sensors_attach(qmiSend, 0)); findAccel();
        gFull = 1; if (again) find("ambient_light", kLux);
        gFull = 0; assert(!wuji_sensors_rest());
        const uint32_t asked = gRequestCount;
        find("ambient_light", kLux); find("ambient_light", kLux); findAccel(); assert(gRequestCount == asked && gS.known[kLight] && !gS.streaming[kLight]);
    }
    wuji_sensors_detach(); assert(!wuji_sensors_attach(qmiSend, 0)); findAccel();
    const uint32_t lit = gRequestCount;
    find("ambient_light", kLux); assert(gRequestCount == lit + 1 && gS.streaming[kLight]);
    PASS("rest: unknown at once, late samples say nothing, the first one after the next attach does");
}
static void testOrientation(void)
{
    assert(wuji_sensors_degrees() == -1 && !wuji_sensors_streaming());
    assert(!wuji_sensors_attach(qmiSend, 0) && gRequestCount == 2);        /* accel and light */
    wuji_sensors_lookup();
    assert(gRequestCount == 4);
    findAccel();
    assert(gRequestCount == 5 && wuji_sensors_streaming());
    wuji_sensors_lookup();
    assert(gRequestCount == 6);                                             /* only the light sensor is still asked for */
    light(1, 1); assert(!wuji_sensors_lux[1]);                              /* not ours yet */
    find("ambient_light", kLux); assert(gRequestCount == 7);
    light(123.4f, 9); assert(wuji_sensors_lux[0] == 123400 && wuji_sensors_lux[1] == 1 && !wuji_sensors_accel[3]);
    light(0, 0); assert(!wuji_sensors_lux[0] && wuji_sensors_lux[1] == 2);
    wuji_sensors_lookup();
    assert(gRequestCount == 7);                                             /* found: nothing more to ask */
    /* flat since the start: unknown; then the first upright sample. From one direction to another it takes three in a row, not two */
    samples(10, 0.1f, 0.2f, 9.8f); assert(wuji_sensors_degrees() == -1);
    samples(1, 0, 9.8f, 0.5f); assert(wuji_sensors_degrees() == 0 && wuji_sensors_accel[1] == 9800);
    samples(2, 9.8f, 0, 0); assert(wuji_sensors_degrees() == 0);
    samples(1, 9.8f, 0, 0); assert(wuji_sensors_degrees() == 270);
    /* laid flat, either side up: the last orientation stays */
    samples(20, 0, 0.3f, 9.8f); assert(wuji_sensors_degrees() == 270);
    samples(20, 0, 0.3f, -9.8f); assert(wuji_sensors_degrees() == 270);
    /* flat, a diagonal and shaking break a run of samples */
    samples(2, 0, -9.8f, 0); samples(1, 0, 0, 9.8f); samples(2, 0, -9.8f, 0); assert(wuji_sensors_degrees() == 270);
    samples(1, 30, 0, 0); samples(2, 0, -9.8f, 0); samples(1, 7, -7, 0); samples(2, 0, -9.8f, 0); assert(wuji_sensors_degrees() == 270);
    samples(2, -9.8f, 0, 0); assert(wuji_sensors_degrees() == 270);         /* each direction has its own run */
    samples(3, 0, -9.8f, 0); assert(wuji_sensors_degrees() == 180);
    samples(3, -9.8f, 0, 2); assert(wuji_sensors_degrees() == 90);
    /* other axes: decided anew */
    wuji_sensors_set_axes(WUJI_AXES_SWAP_XY | WUJI_AXES_NEGATE_Y); assert(wuji_sensors_degrees() == -1);
    samples(3, -9.8f, 0, 2); assert(wuji_sensors_degrees() == 0 && wuji_sensors_accel[1] == 9800);
    wuji_sensors_set_axes(0);
    samples(3, 9.8f, 0, 0); assert(wuji_sensors_degrees() == 270);

    /* the samples stop for 5 s: -1, and the way back is a new attach */
    WsnFresh f = {0, 0};
    const uint32_t seen = (uint32_t)wuji_sensors_accel[3];
    assert(!wsn_stream_stale(&f, seen, 1000, 5000) && !wsn_stream_stale(&f, seen, 5999, 5000) && !wsn_stream_stale(&f, seen + 1, 6000, 5000));
    assert(!wsn_stream_stale(&f, seen + 1, 10999, 5000) && wsn_stream_stale(&f, seen + 1, 11000, 5000));
    wuji_sensors_detach(); assert(wuji_sensors_degrees() == -1 && !wuji_sensors_streaming());
    samples(5, 0, 9.8f, 0); assert(wuji_sensors_degrees() == -1);           /* a late message changes nothing */
    assert(!wuji_sensors_attach(qmiSend, 0) && gRequestCount == 9);
    light(5, 5); assert(wuji_sensors_lux[1] == 2);
    findAccel(); samples(3, 0, 9.8f, 0); assert(wuji_sensors_degrees() == 0);
    PASS("orientation: three samples in a row, flat keeps, shaking and diagonals ignored, axes, timeout gives -1, recovery; light level");
}

int main(int argc, char **argv)
{
    verbose = getenv("VERBOSE") != 0;
    testRing(); testRpc(); testLookup(); testCalls(); testSmmu(); testRouter(); testOrientation(); testQuiet(); testRest();
    if (argc > 1) testRealArchive(argv[1]);
    printf("all passed\n");
    return 0;
}
