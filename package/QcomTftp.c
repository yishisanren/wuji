/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include <string.h>
#include "QcomTftp.h"

enum {Read = 1, Write = 2, Data = 3, Ack = 4, Error = 5, OptionAck = 6};
enum {NotFound = 1, NoAccess = 2, NoSpace = 3, BadOperation = 4, BadOptions = 8};  /* TFTP error codes */
#define MIN_TIMEOUT 100u  /* ms; a client may ask for 1 */

void qcom_tftp_init(QcomTftp *s, QcomQrtr *router, const QcomTftpOwner *owner, void *context)
{
    memset(s, 0, sizeof *s);
    s->router = router;
    s->owner = owner;
    s->context = context;
    s->next_port = QCOM_TFTP_FIRST_PORT;
}

/* s->packet holds the message behind the room for the router's header. */
static uint8_t *message(QcomTftp *s, uint8_t operation, uint32_t number)
{
    uint8_t *m = s->packet + QCOM_QRTR_HEADER;
    m[0] = 0; m[1] = operation; m[2] = (uint8_t)(number >> 8); m[3] = (uint8_t)number;
    return m;
}

static void send_error(QcomTftp *s, uint32_t port, uint32_t node, uint32_t peer, uint32_t code, const char *text)
{
    const uint32_t n = (uint32_t)strlen(text) + 1;
    memcpy(message(s, Error, code) + 4, text, n);
    (void)qcom_qrtr_send_packet(s->router, port, node, peer, s->packet, 4 + n);
}

static void drop(QcomTftp *s, uint8_t *data, uint32_t room)
{
    if (!data) return;
    memset(data, 0, room);
    s->kept -= room;
    s->owner->free(s->context, data, room);
}

static void end(QcomTftp *s, QcomTftpTransfer *t, int result, uint32_t code)
{
    const uint64_t given = (uint64_t)t->done * t->blksize;
    s->owner->done(s->context, t->writing, t->path, t->writing ? t->have : given < t->total ? (uint32_t)given : t->total, result, code);
    if (t->file) s->owner->close(s->context, t->file);
    drop(s, t->data, t->room);
    memset(t, 0, sizeof *t);
}

static void fail(QcomTftp *s, QcomTftpTransfer *t, uint32_t code, const char *text, int result)
{
    send_error(s, t->port, t->node, t->peer, code, text);
    end(s, t, result, code);
}

/* ---- the request ---- */

/* The zero-terminated string at *at, *at then behind it; null when it does not end. */
static const char *word(const uint8_t *d, uint32_t n, uint32_t *at)
{
    const uint32_t from = *at;
    for (uint32_t i = from; i < n; ++i)
        if (!d[i]) {*at = i + 1; return (const char *)d + from;}
    return 0;
}

static const char *behind(const char *path, const char *prefix)
{
    const size_t n = strlen(prefix);
    return strncmp(path, prefix, n) ? 0 : path + n;
}

/* Absolute, printable, no empty and no ".." component. */
static int proper(const char *path)
{
    uint32_t n = 0, start = 1;
    if (path[0] != '/') return 0;
    for (n = 1;; ++n) {
        if (n == QCOM_TFTP_PATH) return 0;
        if (!path[n] || path[n] == '/') {
            if (n == start || (n == start + 2 && path[start] == '.' && path[start + 1] == '.')) return 0;
            start = n + 1;
            if (!path[n]) return 1;
        } else if (path[n] < 32 || path[n] > 126) return 0;
    }
}

static int is_octet(const char *mode)
{
    static const char name[] = "octet";
    uint32_t i = 0;
    while (i < 5 && (mode[i] | 0x20) == name[i]) ++i;
    return i == 5 && !mode[5];
}

static int number(const char *text, uint32_t least, uint32_t *value)
{
    uint64_t v = 0;
    if (!*text) return -1;
    for (; *text; ++text) {
        if (*text < '0' || *text > '9' || (v = v * 10 + (uint32_t)(*text - '0')) > 0xffffffffu) return -1;
    }
    *value = (uint32_t)v;
    return v < least ? -1 : 0;
}

/* The options as tqftpserv takes them: a value that makes no sense refuses the request, an unknown option is passed over. */
static int options(QcomTftpTransfer *t, const uint8_t *d, uint32_t n, uint32_t at)
{
    while (at < n) {
        const char *name = word(d, n, &at), *value = name ? word(d, n, &at) : 0;
        int bad = 0;
        if (!value) return -1;
        if (!strcmp(name, "blksize")) bad = number(value, 8, &t->blksize);
        else if (!strcmp(name, "wsize")) bad = number(value, 1, &t->wsize);
        else if (!strcmp(name, "timeoutms")) bad = number(value, 1, &t->timeout);
        else if (!strcmp(name, "rsize")) bad = number(value, 0, &t->rsize);
        else if (!strcmp(name, "seek")) {bad = number(value, 0, &t->seek); t->has_seek = 1;}
        else if (!strcmp(name, "tsize")) {bad = number(value, 0, &t->tsize); t->has_tsize = 1;}
        if (bad) return -1;
        t->options = 1;
    }
    if (t->blksize > QCOM_TFTP_MAX_BLOCK) t->blksize = QCOM_TFTP_MAX_BLOCK;
    if (t->wsize > QCOM_TFTP_MAX_WINDOW) t->wsize = QCOM_TFTP_MAX_WINDOW;
    return 0;
}

static int kept(const QcomTftp *s, const char *path)
{
    for (unsigned i = 0; i < QCOM_TFTP_FILES; ++i) if (s->file[i].serial && !strcmp(s->file[i].path, path)) return (int)i;
    return -1;
}

/* What there is to read. Returns nonzero when there is no such file. */
static int find(QcomTftp *s, QcomTftpTransfer *t)
{
    static const char *const places[] = {"/readonly/firmware/image/", "/readonly/vendor/firmware_mnt/image/"};  /* one directory on Android */
    uint32_t size = 0;
    const int i = kept(s, t->path);
    const char *path = 0;
    if (i >= 0) {
        t->serial = s->file[i].serial;
        size = s->file[i].size;
    } else {
        for (unsigned k = 0; k < 2 && !path; ++k) path = behind(t->path, places[k]);
        if (!path || s->owner->open(s->context, path, &t->file, &size)) return -1;
    }
    t->tsize = size;
    t->total = t->seek < size ? size - t->seek : 0;
    if (t->rsize && t->rsize < t->total) t->total = t->rsize;
    /* A short block, perhaps an empty one, ends a read, but not one that gives all of its rsize: the client knows when it has that. */
    t->blocks = t->total / t->blksize + !(t->rsize && t->total == t->rsize && t->total % t->blksize == 0);
    return 0;
}

void qcom_tftp_request(QcomTftp *s, uint32_t node, uint32_t peer, const uint8_t *d, uint32_t n, uint32_t now)
{
    QcomTftpTransfer *t = 0;
    uint32_t at = 2;
    if (n < 4 || d[0] || (d[1] != Read && d[1] != Write)) return;
    const int writing = d[1] == Write;
    const char *path = word(d, n, &at), *mode = path ? word(d, n, &at) : 0;
    if (!mode) return;
    qcom_tftp_gone(s, node, peer);  /* a client that asks again has given up what it asked for before */
    const uint32_t port = s->next_port++;
    if (!proper(path)) {
        send_error(s, port, node, peer, NoAccess, "Access violation");
        s->owner->done(s->context, writing, 0, 0, QcomTftpRefused, NoAccess);
        return;
    }
    for (unsigned i = 0; i < QCOM_TFTP_TRANSFERS && !t; ++i) if (!s->transfer[i].used) t = &s->transfer[i];
    if (!t) {
        send_error(s, port, node, peer, 0, "too many transfers");
        s->owner->done(s->context, writing, path, 0, QcomTftpNoRoom, 0);
        return;
    }
    t->used = 1; t->writing = (uint8_t)writing; t->node = node; t->peer = peer; t->port = port; t->heard = now;
    t->blksize = 512; t->wsize = 1; t->timeout = 1000;
    memcpy(t->path, path, strlen(path) + 1);
    if (!is_octet(mode)) {fail(s, t, BadOperation, "Only octet mode supported", QcomTftpRefused); return;}
    /* shortcut: a write that starts within the file is refused (tqftpserv takes it and writes from 0), until a modem is seen to ask */
    if (options(t, d, n, at) || (writing && t->seek)) {fail(s, t, BadOptions, "Option negotiation failed", QcomTftpRefused); return;}
    if (writing && !behind(path, "/readwrite/")) {fail(s, t, NoAccess, "Access violation", QcomTftpRefused); return;}
    if (!writing && find(s, t)) {fail(s, t, NotFound, "file not found", QcomTftpNotFound); return;}
    t->say = t->options || writing;
    t->started = !t->options;
}

/* ---- the transfer ---- */

static uint8_t *option(uint8_t *p, const char *name, uint32_t value)
{
    char digits[10];
    uint32_t n = (uint32_t)strlen(name) + 1, i = 0;
    memcpy(p, name, n);
    p += n;
    do digits[i++] = (char)('0' + value % 10); while (value /= 10);
    while (i) *p++ = (uint8_t)digits[--i];
    *p++ = 0;
    return p;
}

/* The options as they hold now, or up to where a write has come. */
static int say(QcomTftp *s, const QcomTftpTransfer *t)
{
    uint8_t *m = message(s, Ack, t->done), *p = m + 4;
    if (t->options && !t->done) {
        m[1] = OptionAck;
        p = option(m + 2, "blksize", t->blksize);
        p = option(p, "timeoutms", t->timeout);
        if (t->has_tsize) p = option(p, "tsize", t->tsize);
        p = option(p, "wsize", t->wsize);
        if (t->rsize) p = option(p, "rsize", t->rsize);
        if (t->has_seek) p = option(p, "seek", t->seek);
    }
    return qcom_qrtr_send_packet(s->router, t->port, t->node, t->peer, s->packet, (uint32_t)(p - m));
}

/* Block t->sent + 1. 0 sent, 1 not now, -1 not to be read. */
static int send_block(QcomTftp *s, QcomTftpTransfer *t)
{
    const uint32_t at = t->sent * t->blksize, n = t->total - at < t->blksize ? t->total - at : t->blksize;
    uint8_t *m = message(s, Data, t->sent + 1);
    if (t->file) {
        if (n && s->owner->read(s->context, t->file, t->seek + at, m + 4, n)) return -1;
    } else {
        const int i = kept(s, t->path);
        if (i < 0 || s->file[i].serial != t->serial) return -1;  /* written anew meanwhile */
        if (n) memcpy(m + 4, s->file[i].data + t->seek + at, n);
    }
    if (qcom_qrtr_send_packet(s->router, t->port, t->node, t->peer, s->packet, 4 + n)) return 1;
    t->sent++;
    return 0;
}

void qcom_tftp_tick(QcomTftp *s, uint32_t now)
{
    for (unsigned i = 0; i < QCOM_TFTP_TRANSFERS; ++i) {
        QcomTftpTransfer *t = &s->transfer[i];
        int rc = 0;
        if (!t->used) continue;
        if (now - t->heard >= (t->timeout < MIN_TIMEOUT ? MIN_TIMEOUT : t->timeout)) {
            if (t->tries++ == QCOM_TFTP_TRIES) {fail(s, t, 0, "no answer", QcomTftpNoAnswer); continue;}
            t->heard = now;
            t->sent = t->done;
            t->say = t->writing || !t->started;
        }
        if (t->say && !say(s, t)) {
            t->say = 0;
            if (t->last) {end(s, t, QcomTftpOk, 0); continue;}
        }
        while (!t->writing && t->started && !rc && t->sent < t->blocks && t->sent < t->done + t->wsize) rc = send_block(s, t);
        if (rc < 0) fail(s, t, 0, "Read error", QcomTftpFailed);
    }
}

static int make_room(QcomTftp *s, QcomTftpTransfer *t, uint32_t need)
{
    uint32_t room = t->room ? t->room : 4096;
    if (need <= t->room) return 0;
    if (need > QCOM_TFTP_FILE_MAX) return -1;
    while (room < need) room *= 2;
    if (s->kept - t->room + room > QCOM_TFTP_KEPT_MAX) return -1;
    uint8_t *data = s->owner->alloc(s->context, room);
    if (!data) return -1;
    if (t->have) memcpy(data, t->data, t->have);
    drop(s, t->data, t->room);
    s->kept += room;
    t->data = data;
    t->room = room;
    return 0;
}

/* The file is whole: it takes the place of an older one of its name. */
static int keep(QcomTftp *s, QcomTftpTransfer *t)
{
    int i = kept(s, t->path);
    for (unsigned k = 0; k < QCOM_TFTP_FILES && i < 0; ++k) if (!s->file[k].serial) i = (int)k;
    if (i < 0) return -1;
    drop(s, s->file[i].data, s->file[i].room);
    s->file[i].data = t->data; s->file[i].size = t->have; s->file[i].room = t->room; s->file[i].serial = ++s->serial;
    memcpy(s->file[i].path, t->path, sizeof t->path);
    t->data = 0;
    return 0;
}

static void written(QcomTftp *s, QcomTftpTransfer *t, uint32_t block, const uint8_t *data, uint32_t n, uint32_t now)
{
    if (t->last) return;
    if (n > t->blksize) {fail(s, t, BadOperation, "Block too long", QcomTftpFailed); return;}
    if (block != ((t->done + 1) & 0xffff)) {  /* one is missing, or our answer was: said once, the client goes on from there */
        if (!t->asked) t->asked = t->say = 1;
        t->fresh = 0;
        return;
    }
    if (make_room(s, t, t->have + n)) {fail(s, t, NoSpace, "no room", QcomTftpNoRoom); return;}
    if (n) memcpy(t->data + t->have, data, n);
    t->have += n;
    t->done++;
    t->asked = 0;
    t->tries = 0;
    t->heard = now;
    if (++t->fresh == t->wsize) {t->say = 1; t->fresh = 0;}
    if (n == t->blksize) return;
    if (keep(s, t)) {fail(s, t, NoSpace, "no room", QcomTftpNoRoom); return;}
    /* The router loses nothing it has taken: once the answer is in its queue the write is over, as for tqftpserv. */
    t->last = t->say = 1;
    if (!say(s, t)) end(s, t, QcomTftpOk, 0);
}

void qcom_tftp_data(QcomTftp *s, uint32_t port, uint32_t node, uint32_t peer, const uint8_t *d, uint32_t n, uint32_t now)
{
    unsigned i = 0;
    while (i < QCOM_TFTP_TRANSFERS && !(s->transfer[i].used && s->transfer[i].port == port)) ++i;
    if (i == QCOM_TFTP_TRANSFERS) return;
    QcomTftpTransfer *t = &s->transfer[i];
    if (t->node != node || t->peer != peer || n < 4 || d[0]) return;
    const uint32_t block = (uint32_t)d[2] << 8 | d[3];
    if (d[1] == Error) {end(s, t, QcomTftpEnded, block); return;}
    if (d[1] != (t->writing ? Data : Ack)) {fail(s, t, BadOperation, "Unexpected operation", QcomTftpFailed); return;}
    if (t->writing) {written(s, t, block, d + 4, n - 4, now); return;}
    const uint32_t more = (block - t->done) & 0xffff;
    if (more > t->sent - t->done) return;  /* an old one */
    t->heard = now;
    if (more || !t->started) t->tries = 0;
    t->started = 1;
    t->done += more;
    t->sent = t->done;  /* the next window starts here, whatever was sent past it */
    if (t->done == t->blocks) end(s, t, QcomTftpOk, 0);
}

void qcom_tftp_gone(QcomTftp *s, uint32_t node, uint32_t peer)
{
    for (unsigned i = 0; i < QCOM_TFTP_TRANSFERS; ++i)
        if (s->transfer[i].used && s->transfer[i].node == node && s->transfer[i].peer == peer) end(s, &s->transfer[i], QcomTftpCut, 0);
}

void qcom_tftp_stop(QcomTftp *s)
{
    for (unsigned i = 0; i < QCOM_TFTP_TRANSFERS; ++i) if (s->transfer[i].used) end(s, &s->transfer[i], QcomTftpCut, 0);
}

void qcom_tftp_free(QcomTftp *s)
{
    qcom_tftp_stop(s);
    for (unsigned i = 0; i < QCOM_TFTP_FILES; ++i) {
        drop(s, s->file[i].data, s->file[i].room);
        s->file[i].data = 0;
        s->file[i].serial = 0;
    }
}
