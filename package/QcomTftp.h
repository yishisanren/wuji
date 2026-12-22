/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The TFTP server (QRTR service 4096) a Qualcomm modem gets its configuration from, on QcomQrtr.c. /readonly/firmware/image/<path> is a
 * file of the owner's, read a block at a time; /readwrite/<path> is kept in memory, written and read back, and gone at the end. Every
 * request is answered from a port of its own. Nothing waits here: the owner passes packets in and calls qcom_tftp_tick, which sends all
 * that is due (at most QCOM_TFTP_TICK_PACKETS). Protocol: RFC 1350, 2347, 7440 and linux-msm/tqftpserv (options timeoutms, rsize, seek;
 * error 9, "that was all I wanted"). now: milliseconds of any clock that does not go back. */
#ifndef QCOM_TFTP_H
#define QCOM_TFTP_H
#include "QcomQrtr.h"

#define QCOM_TFTP_SERVICE 4096u
#define QCOM_TFTP_PATH 160u             /* with the terminating zero */
#define QCOM_TFTP_TRANSFERS 8u
#define QCOM_TFTP_MAX_BLOCK 8000u       /* one packet has to fit half of a 16 KB GLINK FIFO */
#define QCOM_TFTP_MAX_WINDOW 4u
#define QCOM_TFTP_TICK_PACKETS (QCOM_TFTP_TRANSFERS * QCOM_TFTP_MAX_WINDOW)
#define QCOM_TFTP_TRIES 5u              /* unanswered packets are sent again so often */
#define QCOM_TFTP_FILES 32u             /* of /readwrite/ */
#define QCOM_TFTP_FILE_MAX 0x100000u
#define QCOM_TFTP_KEPT_MAX 0x400000u    /* all of them and those being written */
#define QCOM_TFTP_FIRST_PORT 0x4000u

enum {
    QcomTftpOk, QcomTftpNotFound, QcomTftpRefused, QcomTftpNoRoom,
    QcomTftpEnded,      /* by the modem's error packet; code 9: it has what it wanted */
    QcomTftpCut,        /* its port, the link or the server went away */
    QcomTftpNoAnswer, QcomTftpFailed, QcomTftpResults,
};

typedef struct {
    int (*open)(void *context, const char *path, void **file, uint32_t *size);  /* path: what follows image/. 0, or an error */
    int (*read)(void *context, void *file, uint32_t at, uint8_t *to, uint32_t length);  /* all of it: 0 */
    void (*close)(void *context, void *file);
    uint8_t *(*alloc)(void *context, uint32_t size);
    void (*free)(void *context, uint8_t *data, uint32_t size);
    /* A request is over. path: whole, or null when it was not a proper one; code: the TFTP error that went out or came in, or 0. */
    void (*done)(void *context, int writing, const char *path, uint32_t bytes, int result, uint32_t code);
} QcomTftpOwner;

typedef struct {
    uint8_t used, writing, options, started, say, asked, last;  /* last: a write whose file is kept, only its last answer is due */
    uint32_t node, peer, port;
    uint32_t blksize, wsize, rsize, seek, tsize, timeout;
    uint8_t has_tsize, has_seek;
    uint32_t total, blocks;     /* a read: what it gives, in how many blocks */
    uint32_t done, sent;        /* a read: blocks acknowledged, sent; a write: done, blocks here */
    uint32_t fresh;             /* a write: blocks since our last acknowledgement */
    uint32_t heard, tries;
    void *file;
    uint32_t serial;            /* a read of a kept file: that one, not a later one of the same name */
    uint8_t *data;              /* a write */
    uint32_t room, have;
    char path[QCOM_TFTP_PATH];
} QcomTftpTransfer;

typedef struct {
    QcomQrtr *router;
    const QcomTftpOwner *owner;
    void *context;
    uint32_t next_port, serial, kept;
    QcomTftpTransfer transfer[QCOM_TFTP_TRANSFERS];
    struct {uint8_t *data; uint32_t size, room, serial; char path[QCOM_TFTP_PATH];} file[QCOM_TFTP_FILES];
    uint8_t packet[QCOM_QRTR_HEADER + 4 + QCOM_TFTP_MAX_BLOCK + 3];
} QcomTftp;

void qcom_tftp_init(QcomTftp *s, QcomQrtr *router, const QcomTftpOwner *owner, void *context);
/* A packet for the service's port. */
void qcom_tftp_request(QcomTftp *s, uint32_t node, uint32_t peer, const uint8_t *data, uint32_t length, uint32_t now);
/* A packet for one of the ports from QCOM_TFTP_FIRST_PORT on. */
void qcom_tftp_data(QcomTftp *s, uint32_t port, uint32_t node, uint32_t peer, const uint8_t *data, uint32_t length, uint32_t now);
void qcom_tftp_tick(QcomTftp *s, uint32_t now);
/* That client is gone. */
void qcom_tftp_gone(QcomTftp *s, uint32_t node, uint32_t peer);
/* Every transfer is over; the kept files stay. */
void qcom_tftp_stop(QcomTftp *s);
/* That, and the kept files zeroed and freed. */
void qcom_tftp_free(QcomTftp *s);
#endif
