/* Host harness for macos-0126-wuji-owner-stamp.patch (compiled with real extracted bsd/dev/wuji_ufs.c code). */
#include <errno.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef int boolean_t;
#define TRUE 1
#define FALSE 0
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define bzero(p, n) memset((p), 0, (n))
#define os_atomic_load(p, order) (*(p))
#define relaxed 0
#define __offsetof(t, f) __builtin_offsetof(t, f)

#include "wuji_fill.h"

/* Minimal FIPS 180-4 SHA-256 matching <libkern/crypto/sha2.h> API. */
#define SHA256_DIGEST_LENGTH 32
typedef struct { uint32_t h[8]; uint64_t len; uint8_t buf[64]; unsigned n; } SHA256_CTX;
static const uint32_t K256[64] = {
	0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
	0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
	0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
	0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
	0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
	0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
	0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
	0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2,
};
#define ROR32(x, n) (((x) >> (n)) | ((x) << (32 - (n))))
static void sha_blk(SHA256_CTX *c, const uint8_t *p) {
	uint32_t w[64], a, b, cc, d, e, f, g, h, t1, t2;
	for (int i = 0; i < 16; i++)
		w[i] = (uint32_t)p[4*i]<<24 | (uint32_t)p[4*i+1]<<16 | (uint32_t)p[4*i+2]<<8 | p[4*i+3];
	for (int i = 16; i < 64; i++)
		w[i] = (ROR32(w[i-2],17)^ROR32(w[i-2],19)^(w[i-2]>>10)) + w[i-7] + (ROR32(w[i-15],7)^ROR32(w[i-15],18)^(w[i-15]>>3)) + w[i-16];
	a=c->h[0]; b=c->h[1]; cc=c->h[2]; d=c->h[3]; e=c->h[4]; f=c->h[5]; g=c->h[6]; h=c->h[7];
	for (int i = 0; i < 64; i++) {
		t1 = h + (ROR32(e,6)^ROR32(e,11)^ROR32(e,25)) + ((e&f)^(~e&g)) + K256[i] + w[i];
		t2 = (ROR32(a,2)^ROR32(a,13)^ROR32(a,22)) + ((a&b)^(a&cc)^(b&cc));
		h=g; g=f; f=e; e=d+t1; d=cc; cc=b; b=a; a=t1+t2;
	}
	c->h[0]+=a; c->h[1]+=b; c->h[2]+=cc; c->h[3]+=d; c->h[4]+=e; c->h[5]+=f; c->h[6]+=g; c->h[7]+=h;
}
static void SHA256_Init(SHA256_CTX *c) {
	static const uint32_t iv[8] = {0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
	memcpy(c->h, iv, sizeof iv); c->len = 0; c->n = 0;
}
static void SHA256_Update(SHA256_CTX *c, const void *data, size_t len) {
	const uint8_t *p = (const uint8_t *)data;
	c->len += len;
	while (len) {
		unsigned take = 64 - c->n < len ? 64 - c->n : (unsigned)len;
		memcpy(c->buf + c->n, p, take); c->n += take; p += take; len -= take;
		if (c->n == 64) { sha_blk(c, c->buf); c->n = 0; }
	}
}
static void SHA256_Final(uint8_t out[32], SHA256_CTX *c) {
	uint64_t bits = c->len * 8;
	uint8_t pad = 0x80, zero = 0, lenb[8];
	SHA256_Update(c, &pad, 1);
	while (c->n != 56) SHA256_Update(c, &zero, 1);
	for (int i = 0; i < 8; i++) lenb[i] = (uint8_t)(bits >> (56 - 8 * i));
	SHA256_Update(c, lenb, 8);
	for (int i = 0; i < 8; i++) {
		out[4*i]=(uint8_t)(c->h[i]>>24); out[4*i+1]=(uint8_t)(c->h[i]>>16);
		out[4*i+2]=(uint8_t)(c->h[i]>>8); out[4*i+3]=(uint8_t)c->h[i];
	}
}

#define WUJI_UFS_BLOCK 4096ULL
#define DATA_BYTES (128 * 1024)
#define WUJI_VUD_BLOCKS ((uint64_t)wuji_fill()->total_blocks)
#define LCK_MTX_DECLARE(a, b) int a
#define lck_mtx_lock(x) ((void)0)
#define lck_mtx_unlock(x) ((void)0)

static struct wuji_fill mock_fill;
const struct wuji_fill *wuji_fill(void) { return &mock_fill; }

static struct { uint8_t *bounce; uint32_t dma_blocks; } wuji_ufs;
static uint8_t mock_bounce[DATA_BYTES];
static uint64_t wuji_userdata_first = 1000;
static uint64_t wuji_userdata_blocks = 20000;
static boolean_t mock_disk_ready = FALSE;
static boolean_t wuji_disk_ready(void) { return mock_disk_ready; }

/* Simulated physical userdata disk: 20000 blocks of 4 KiB (block 0 = head, blocks 1000..9191 = wuji-con.img). */
#define CON_PBLOCK 1000ULL
static uint8_t *mock_disk;
static uint64_t ufs_read_cmds, ufs_write_cmds;
static uint64_t fail_read_lba = ~0ULL;

static int ufs_read_blocks(uint64_t lba, uint32_t blocks, void *dst) {
	ufs_read_cmds++;
	if (lba == fail_read_lba) return EIO;
	if (lba < wuji_userdata_first || lba - wuji_userdata_first + blocks > wuji_userdata_blocks) return EIO;
	memcpy(dst, mock_disk + (lba - wuji_userdata_first) * WUJI_UFS_BLOCK, (size_t)blocks * WUJI_UFS_BLOCK);
	return 0;
}
static int ufs_write_blocks_fua(uint64_t lba, uint32_t blocks, const void *src) {
	ufs_write_cmds++;
	if (lba < wuji_userdata_first || lba - wuji_userdata_first + blocks > wuji_userdata_blocks) return EIO;
	memcpy(mock_disk + (lba - wuji_userdata_first) * WUJI_UFS_BLOCK, src, (size_t)blocks * WUJI_UFS_BLOCK);
	return 0;
}

static int wdt_stopped;

static jmp_buf refuse_jb;
static int refuse_count;
static char refuse_code[64], refuse_why[128];
void wuji_refuse(const char *code, const char *why) {
	refuse_count++;
	snprintf(refuse_code, sizeof(refuse_code), "%s", code);
	snprintf(refuse_why, sizeof(refuse_why), "%s", why);
	longjmp(refuse_jb, 1);
}

char *volatile wuji_log_ring;
uint64_t wuji_log_ring_total;
void wuji_log_ring_attach(char *ring) { wuji_log_ring = ring; }
bool wuji_dark(int32_t bit) { (void)bit; return false; }

#include "owner_stamp_kernel.inc"
void boot_reset_watchdog_stop(void) { wdt_stopped++; }

#define CHECK(cond) do { if (!(cond)) { fprintf(stderr, "FAIL line %d: %s (code=%s why=%s writes=%llu)\n", __LINE__, #cond, refuse_code, refuse_why, (unsigned long long)ufs_write_cmds); return 1; } } while (0)

static void setup_env(const uint8_t table_sha[32], const uint8_t head_blk[4096], const uint8_t stamp_blk[4096], bool map_con) {
	memset(&mock_fill, 0, sizeof(mock_fill));
	mock_fill.total_blocks = 100000;
	mock_fill.row_count = map_con ? 1 : 0;
	mock_fill.row[0].vblock = 100000;
	mock_fill.row[0].pblock = (uint32_t)CON_PBLOCK;
	mock_fill.row[0].blocks = 8192;
	memcpy(mock_fill.row_sha256, table_sha, 32);

	wuji_ufs.bounce = mock_bounce;
	wuji_ufs.dma_blocks = DATA_BYTES / WUJI_UFS_BLOCK;
	wuji_userdata_first = 1000;
	wuji_userdata_blocks = 20000;
	mock_disk_ready = FALSE;
	memset(mock_disk, 0, wuji_userdata_blocks * WUJI_UFS_BLOCK);
	memcpy(mock_disk, head_blk, WUJI_UFS_BLOCK);
	memcpy(mock_disk + (CON_PBLOCK + 8191) * WUJI_UFS_BLOCK, stamp_blk, WUJI_UFS_BLOCK);

	ufs_read_cmds = ufs_write_cmds = 0;
	fail_read_lba = ~0ULL;
	wdt_stopped = 0;
	refuse_count = 0;
	refuse_code[0] = refuse_why[0] = 0;
}

static int run_check_expect_refuse(const char *want_why) {
	if (setjmp(refuse_jb) == 0) {
		wuji_stamp_check();
		fprintf(stderr, "FAIL: expected refuse '%s' but stamp was accepted\n", want_why);
		return 1;
	}
	CHECK(refuse_count == 1);
	CHECK(wdt_stopped == 1);
	CHECK(ufs_write_cmds == 0);
	CHECK(strcmp(refuse_code, "OWNER-STAMP") == 0);
	CHECK(strcmp(refuse_why, want_why) == 0);
	return 0;
}

static void load_file(const char *path, uint8_t *buf, size_t n) {
	FILE *f = fopen(path, "rb");
	if (!f || fread(buf, 1, n, f) != n) { fprintf(stderr, "cannot read %s\n", path); exit(2); }
	fclose(f);
}

static void make_self_sha(uint8_t blk[4096]) {
	SHA256_CTX ctx;
	SHA256_Init(&ctx);
	SHA256_Update(&ctx, blk, 80);
	SHA256_Final(blk + 80, &ctx);
}

int main(int argc, char **argv) {
	if (argc < 5) { fprintf(stderr, "usage: test CASE STAMP_BIN HEAD_BIN TABLE_SHA_BIN [LOG_DUMP_OUT]\n"); return 2; }
	const char *tc = argv[1];
	uint8_t stamp[4096], head[4096], tsha[32];
	load_file(argv[2], stamp, 4096);
	load_file(argv[3], head, 4096);
	load_file(argv[4], tsha, 32);
	mock_disk = calloc(wuji_userdata_blocks, WUJI_UFS_BLOCK);
	if (!mock_disk) return 2;

	if (!strcmp(tc, "good")) {
		setup_env(tsha, head, stamp, true);
		if (setjmp(refuse_jb) != 0) { CHECK(0); }
		wuji_stamp_check();
		CHECK(refuse_count == 0 && wdt_stopped == 0 && ufs_write_cmds == 0 && ufs_read_cmds == 2);
		return 0;
	}
	if (!strcmp(tc, "zero")) {
		uint8_t z[4096] = {0};
		setup_env(tsha, head, z, true);
		return run_check_expect_refuse("owner stamp: missing");
	}
	if (!strcmp(tc, "bad_magic")) {
		stamp[0] ^= 1;
		setup_env(tsha, head, stamp, true);
		return run_check_expect_refuse("owner stamp: bad magic");
	}
	if (!strcmp(tc, "old_ver")) {
		stamp[8] = 0; make_self_sha(stamp);
		setup_env(tsha, head, stamp, true);
		return run_check_expect_refuse("owner stamp: unsupported version");
	}
	if (!strcmp(tc, "new_ver")) {
		stamp[8] = 2; make_self_sha(stamp);
		setup_env(tsha, head, stamp, true);
		return run_check_expect_refuse("owner stamp: unsupported version");
	}
	if (!strcmp(tc, "bad_reserved")) {
		stamp[12] = 1; make_self_sha(stamp);
		setup_env(tsha, head, stamp, true);
		return run_check_expect_refuse("owner stamp: unsupported version");
	}
	if (!strcmp(tc, "bad_pad")) {
		stamp[4095] = 0x55;
		setup_env(tsha, head, stamp, true);
		return run_check_expect_refuse("owner stamp: bad padding");
	}
	if (!strcmp(tc, "bad_self")) {
		stamp[80] ^= 0x80;
		setup_env(tsha, head, stamp, true);
		return run_check_expect_refuse("owner stamp: corrupt");
	}
	if (!strcmp(tc, "bad_table")) {
		stamp[16] ^= 1; make_self_sha(stamp);
		setup_env(tsha, head, stamp, true);
		return run_check_expect_refuse("owner stamp: table mismatch");
	}
	if (!strcmp(tc, "head_changed")) {
		head[2048] ^= 1;
		setup_env(tsha, head, stamp, true);
		return run_check_expect_refuse("owner stamp: head changed");
	}
	if (!strcmp(tc, "read_fail")) {
		setup_env(tsha, head, stamp, true);
		fail_read_lba = wuji_userdata_first + CON_PBLOCK + 8191;
		return run_check_expect_refuse("owner stamp: read failed");
	}
	if (!strcmp(tc, "head_read_fail")) {
		setup_env(tsha, head, stamp, true);
		fail_read_lba = wuji_userdata_first;
		return run_check_expect_refuse("owner stamp: head read failed");
	}
	if (!strcmp(tc, "unmapped")) {
		setup_env(tsha, head, stamp, false);
		return run_check_expect_refuse("owner stamp: unmapped");
	}
	if (!strcmp(tc, "log_forbid_8191")) {
		uint8_t blk[8192];
		memset(blk, 0xaa, sizeof(blk));
		setup_env(tsha, head, stamp, true);
		mock_disk_ready = TRUE;
		CHECK(wuji_log_write(8191, 1, blk) == EINVAL);
		CHECK(wuji_log_write(8190, 2, blk) == EINVAL);
		CHECK(ufs_write_cmds == 0);
		CHECK(wuji_log_write(8190, 1, blk) == 0);
		CHECK(ufs_write_cmds == 1);
		CHECK(memcmp(mock_disk + (CON_PBLOCK + 8191) * WUJI_UFS_BLOCK, stamp, 4096) == 0);
		return 0;
	}
	if (!strcmp(tc, "log_wrap")) {
		setup_env(tsha, head, stamp, true);
		mock_disk_ready = TRUE;
		wuji_log_buf = calloc(1, DATA_BYTES);
		char *ring = calloc(1, WUJI_LOG_MEM_BYTES);
		wuji_log_ring = ring;
		memset(&wuji_log_hdr, 0, sizeof(wuji_log_hdr));
		memcpy(wuji_log_hdr.magic, "WUJILOG1", 8);
		wuji_log_hdr.version = 1;
		wuji_log_hdr.ring_bytes = (uint32_t)(WUJI_LOG_RING_BLOCKS * WUJI_UFS_BLOCK);
		wuji_log_flushed = 0;
		wuji_log_ring_total = 0;
		CHECK(wuji_log_hdr.ring_bytes == 8190U * 4096U);
		/* Write 35 MiB (> 33546240 ring) in 64 KiB chunks and flush each time. */
		const uint64_t total_bytes = 35ULL * 1024 * 1024;
		for (uint64_t pos = 0; pos < total_bytes; pos += 65536) {
			for (uint64_t j = 0; j < 65536; j++) {
				ring[(pos + j) % WUJI_LOG_MEM_BYTES] = (char)('A' + ((pos + j) / 4096) % 26);
			}
			wuji_log_ring_total = pos + 65536;
			wuji_log_flush_body(pos + 65536 == total_bytes);
		}
		CHECK(wuji_log_hdr.errors == 0);
		CHECK(wuji_log_hdr.total == total_bytes);
		/* Block 8191 must be completely untouched and still pass wuji_stamp_check(). */
		CHECK(memcmp(mock_disk + (CON_PBLOCK + 8191) * WUJI_UFS_BLOCK, stamp, 4096) == 0);
		uint64_t writes_before = ufs_write_cmds;
		if (setjmp(refuse_jb) != 0) { CHECK(0); }
		wuji_stamp_check();
		CHECK(refuse_count == 0 && ufs_write_cmds == writes_before);
		if (argc >= 6) {
			FILE *f = fopen(argv[5], "wb");
			if (!f || fwrite(mock_disk + CON_PBLOCK * WUJI_UFS_BLOCK, 1, 8192 * 4096, f) != 8192 * 4096) return 2;
			fclose(f);
		}
		return 0;
	}
	fprintf(stderr, "unknown case %s\n", tc);
	return 2;
}
