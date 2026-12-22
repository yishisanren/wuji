/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The parts of the DSP's sensor link (WujiSns.c) that need no kernel, so that a host test can run them (package/tests/wuji_sns_host.c):
 *   - a byte ring between the audio thread (the only one that may touch GLINK) and the sensor thread;
 *   - FastRPC messages: one invocation's metadata page and arguments, and the DSP's answers (the early wake-up is not one);
 *   - the DSP's remote file calls (apps_remotectl, apps_std) served read-only from the registry archive in memory;
 *   - the choice of apps-SMMU slots and banks, and a walk of the finished page tables.
 * The FastRPC layout and the file calls follow OPPO-Pad-Mini-macOS-Release board/opd2515/package/Opd2515Sensors.cpp and
 * Opd2515OrientProto.h (BSD-2-Clause-Patent), with the differences K1ym-UniXNU-wuji scripts/wuji_fastrpc.c (BSD-2-Clause-Patent) read
 * out of this tablet's own libadsprpc.so: arguments named by plain IOVA, a whole zeroed metadata page, the full method table.
 * Nothing here allocates, waits or logs. Little-endian CPUs only. */
#ifndef WUJI_SNS_CORE_H
#define WUJI_SNS_CORE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* ---- one writer, one reader, no lock ---- */
typedef struct {
    uint8_t *data;
    uint32_t size;                    /* a power of two */
    volatile uint32_t head, tail;     /* free running; head is the writer's, tail the reader's */
    volatile uint32_t dropped;        /* records that found no room */
} WsnRing;
void wsn_ring_init(WsnRing *r, uint8_t *data, uint32_t size);
/* 0, or -1 when the record does not fit (counted, nothing written). */
int wsn_ring_push(WsnRing *r, uint32_t kind, const void *data, uint32_t length);
/* Copies the oldest record out without taking it: its length, or -1 when there is none (or it is longer than capacity). */
int wsn_ring_peek(const WsnRing *r, uint32_t *kind, uint8_t *out, uint32_t capacity);
void wsn_ring_pop(WsnRing *r);

/* ---- FastRPC, our calls to the DSP ---- */
#define WSN_RPC_PAGE 0x1000u
#define WSN_RPC_MESSAGE 40u
#define WSN_RPC_MAX_ARGS 8u
/* wuji's DT: qcom,dsp-iova-format = 1 (the stream in bits 63:56), compute-cb@3 reg = 5. */
#define WSN_RPC_DSP(iova) ((uint64_t)5 << 56 | (uint64_t)(iova))
#define WSN_RPC_PD_SENSORS 2u         /* the DSP's number for the sensors domain, not the DT's pd-type 3 */
typedef struct {void *data; uint32_t length;} WsnRpcArg;
/* Lays one call out in span bytes at buffer (IOVA iova): a zeroed metadata page, then the arguments, 128-byte aligned; inputs copied in
 * (data may be null: zeros), outputs zeroed, offset[] says where each argument is. Returns the bytes used, 0 when it does not fit. */
uint32_t wsn_rpc_layout(uint8_t *buffer, uint32_t span, uint32_t iova, const WsnRpcArg *args, uint32_t nin, uint32_t nout,
                        uint32_t *offset);
uint64_t wsn_rpc_context(uint64_t sequence, uint32_t slot);
void wsn_rpc_message(uint8_t out[WSN_RPC_MESSAGE], uint32_t handle, uint32_t method, uint32_t nin, uint32_t nout, uint64_t context,
                     uint32_t iova, uint32_t used);
/* A packet from the DSP on fastrpcglink-apps-dsp: 1 the final answer of *context, 0 an early wake-up (keep waiting), -1 not one. */
int wsn_rpc_answer(const uint8_t *data, uint32_t length, uint64_t *context, int32_t *result, uint32_t *flags);

/* ---- the registry archive (work/t16/out/pull-registry.sh: "OPDSNSR2", count, total; then count entries of 128 bytes in byte order:
 * name[120], offset, length; then the data) ---- */
#define WSN_FS_HEADER 16u
#define WSN_FS_ENTRY 128u
#define WSN_FS_NAME 120u
typedef struct {const uint8_t *data; uint32_t bytes, count;} WsnArchive;
/* Checks everything the lookups rely on. 0, or -1. */
int wsn_archive_open(WsnArchive *a, const uint8_t *data, uint64_t bytes);
enum {WSN_FS_REFUSED = -2, WSN_FS_MISSING = -1, WSN_FS_FILE = 0, WSN_FS_DIR = 1};
/* What the DSP's path is. FILE: *index is its entry; DIR: the first entry below it, and *prefix the length of the archive name with its
 * final '/' (0: a directory whose content the archive does not list). REFUSED: "..", a relative path, or a tree nobody packed. */
int wsn_fs_lookup(const WsnArchive *a, const char *path, uint32_t *index, uint32_t *prefix);

/* ---- the DSP's calls to us ---- */
#define WSN_FS_FDS 32u
#define WSN_FS_READ_MAX 32768u
enum {WSN_AEE_OK = 0, WSN_AEE_FAILED = 1, WSN_AEE_BAD = 14, WSN_AEE_UNSUPPORTED = 20};
enum {WSN_NOTE_OPEN, WSN_NOTE_MISS, WSN_NOTE_REFUSED_PATH, WSN_NOTE_REFUSED_WRITE, WSN_NOTE_UNSUPPORTED, WSN_NOTE_REMOTECTL, WSN_NOTES};
typedef struct WsnFs WsnFs;
/* text: the path (UNSUPPORTED: null, with method << 16 | nin << 8 | nout in a, and the first input's and output's lengths << 16 in b) */
typedef void (*WsnFsNote)(WsnFs *fs, unsigned what, const char *text, uint32_t a, uint32_t b);
struct WsnFs {
    WsnArchive archive;
    WsnFsNote note;
    struct {uint8_t used, dir; uint32_t entry, at, prefix;} fd[WSN_FS_FDS];   /* dir: at is the next entry */
    uint32_t calls, reads, read_bytes, stats, notes[WSN_NOTES];
};
/* One call as adsp_listener_next2 delivered it. The packed outputs go to out; the return value is the method's result. */
uint32_t wsn_fs_call(WsnFs *fs, uint32_t handle, uint32_t scalars, const uint8_t *in, uint32_t in_length, uint8_t *out,
                     uint32_t capacity, uint32_t *out_length);

/* ---- the apps SMMU ---- */
/* Whether a valid stream match register already takes a stream that id/mask (mask bits are ignored bits) would take. */
int wsn_smmu_overlap(uint32_t smr, uint32_t id, uint32_t mask);
/* The first two free slots and the banks that valid slots point at. 0; -1 one of the streams is taken; -2 no two free slots. */
int wsn_smmu_plan(const uint32_t *smr, const uint32_t *s2cr, unsigned slots, const uint32_t (*streams)[2], unsigned slot[2],
                  uint64_t used[4]);
/* Walks 32-bit-input tables (4K, first level 1) as the SMMU would: exactly [iova, iova + bytes) is mapped, linearly to physical,
 * non-cacheable, not executable, and every table lies in the pool of pages at pool. 0, or -1. */
int wsn_smmu_check_tables(const uint64_t *tables, uint64_t pool, unsigned pages, uint32_t iova, uint64_t physical, uint32_t bytes);

/* ---- the IPC router: what QcomQrtr.c, used unchanged, does not offer a client ---- */
#define WSN_QRTR_NONE 0
#define WSN_QRTR_ADDED 1      /* the service was announced at *node:*port */
#define WSN_QRTR_REMOVED 2
#define WSN_QRTR_DATA 3       /* a message for our port: *data, *length */
int wsn_qrtr_peek(const uint8_t *packet, uint32_t length, uint32_t service, uint32_t our_port, uint32_t *node, uint32_t *port,
                  const uint8_t **data, uint32_t *data_length);

#ifdef __cplusplus
}
#endif
#endif
