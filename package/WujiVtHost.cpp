// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, UniXNU contributors. All rights reserved.
//
// VideoToolbox's channel to the video core (macOS, or WUJI_VIDEO=1): the decoders behind it. A program's VideoToolbox sends what it would
// send the host of a virtual machine (WujiVtWire.h), WujiVtParavirt.cpp hands it on, and the answers come from here. The messages and
// their answers follow kernel/VtHost.cpp of the OPPO Pad Mini port v0.5.1 (UniXNU/QcomIris, BSD-2-Clause-Patent) and what 26C5035r's own
// framework does; the machine below is written anew: a few decoding sessions at a time (WujiVideoMedia.c), none taken from anybody.
//
// What a decoder of VideoToolbox is told, in order: +dec (is there one), dset, dsta (the format; this is where a program can still fall
// back to software, so everything that can fail is done here), dfrm for each frame, dfin (all of them out), dinv, -dec. What the program is
// asked: Dbuf (a pixel buffer for a frame) and Demt (the frame, back). Every frame taken comes back in one Demt, decoded, dropped or
// failed: VideoToolbox waits for each.
//
// Threads: the program's own, which bring the messages, and one worker for each session, which has the core. The program's thread waits
// for one thing only, a dsta for the firmware, at most StartMs, with no lock held; it never waits for an answer of the program, which
// could not come: VideoToolbox sends under a lock of its own. The worker does everything else and looks after every deadline.
//
// Lives: a client is held by its connection and by each of its sessions, a session by its decoder, its worker and whoever just looks at
// it. A program that dies only has its sessions told to stop; the worker brings the core to rest and the last one frees the memory.
// The connection itself (vt_transport_retain) stays as long as the client.
//
// A frame that is not what it says, or a pixel buffer it does not fit in, ends that frame or that session. Whatever goes wrong with the
// core is WujiVideoMedia.c's to judge.
#include <sys/errno.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include "WujiLog.h"
#include "WujiVideoComponent.h"
#include "WujiVt.h"
#include "WujiVtWire.h"

extern "C" kern_return_t thread_terminate(thread_t);
using namespace vtwire;

#define VTLOG(format, ...) VI_LOG("vt: ", format, ##__VA_ARGS__)

namespace {
enum : int32_t {                                // VTErrors.h
    PropertyNotSupported = -12900, BadParameter = -12902, InvalidSession = -12903, NoMemory = -12904, NoDecoder = -12906,
    BadData = -12909, UnsupportedFormat = -12910, Malfunction = -12911,
};
enum : uint32_t { InfoAsynchronous = 1, InfoDropped = 2 };              // VTDecodeInfoFlags

constexpr uint32_t MaxDecoders = 64;            // of one program
constexpr uint32_t FrameSlots = 64;             // more than MaxWaiting + MaxGiven + MaxShown can fill
constexpr uint32_t MaxWaiting = 32, MaxWaitingBytes = 16u << 20;        // frames not yet given to the firmware
constexpr uint32_t MaxGiven = 12;               // with the firmware: its pipeline takes fewer
constexpr uint32_t MaxShown = 16;               // Demts not answered; no more pictures meanwhile
constexpr uint32_t EasyWaiting = 4, EasyBytes = 8u << 20;               // as many may wait before a dfrm's answer does
constexpr uint32_t MaxSample = 7u << 20;        // as much as an input buffer has
constexpr uint32_t MaxSets = 64u << 10;
// Milliseconds. VideoToolbox gives an answer 1.1 s, counted from the end of its call into the kernel, which is as long as a dsta takes.
// EasyMs leaves most of it: the worker may be at a picture, or at the picture buffers of a new size, when they are over.
constexpr uint32_t OpenMs = 2500, StartMs = 3000, FinishMs = 900, EasyMs = 400, PixelMs = 2000, AnswerMs = 5000, SilenceMs = 3000, QuietMs = 200;

uint64_t now() {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}
constexpr uint64_t ms(uint64_t n) { return n * 1000000; }

struct Client;

struct Frame {
    enum State : uint8_t { Free, Waiting, Given, Shown } state;         // its Demt sent: Shown, until that is answered
    bool sync, owed;                            // the dfrm's answer: after the Demt's; still to be given
    int32_t error;
    int64_t id;                                 // the program's name for it
    uint64_t tag;                               // ours: the how manieth
    uint64_t request, demt, came, shown;
    uint8_t *bytes;                             // the sample, lengths before the NAL units, somewhere in there
    uint32_t capacity, at, size;
};

struct Session {
    uint32_t refs;
    Client *client;
    uint8_t uuid[16];
    // Set before the worker starts, its own from then on.
    wuji_media_format format;
    bool fullRange;
    uint32_t primaries, transfer, matrix;       // CICP numbers, 0 unknown
    uint32_t nalLength, setsSize;
    uint8_t *sets;                              // the parameter sets, Annex B
    uint64_t openBy;
    bool setsGiven, draining;
    uint64_t began, handled;                    // the last time it had to do with a picture
    uint64_t copied, copyNs, copyMax;           // pictures, and the time their copying took
    // The rest under the event lock.
    IOLock *lock;
    bool kick, stopping, opened, dead, left;    // dead: no more frames; left: the core is on its way back
    int openError;
    Frame frames[FrameSlots];                   // frame `tag` in slot tag % FrameSlots
    uint64_t next, feed;                        // tags: of the next frame to come, of the next for the firmware
    uint32_t waiting, waitingBytes, given, shown;
    uint64_t in, out, dropped, failed;
    Frame pieces;                               // of a sample that comes in several messages
    bool tooLong;
    bool finish, end;                           // a dfin, a dinv to be answered
    uint64_t finishRequest, finishBy, endRequest;
    uint64_t requests, asked;                   // our own: the last one's number, the Dbuf's under way
    bool replied, hasSurface;
    VtSurface surface;
    uint8_t pixels[16];
    VtSurfaces *seen;                           // the transport's, under its lock
};

struct Client {
    uint32_t refs;
    void *transport;
    IOLock *lock;
    bool closed;
    struct Decoder { bool used; uint8_t uuid[16]; Session *session; } decoders[MaxDecoders];
};

// ---- Lives ----
void release(Client *c) {
    if (__atomic_sub_fetch(&c->refs, 1, __ATOMIC_ACQ_REL)) return;
    void *transport = c->transport;
    IOLockFree(c->lock);
    IOFree(c, sizeof *c);
    vt_transport_release(transport);
}
void retain(Session *s) { __atomic_fetch_add(&s->refs, 1, __ATOMIC_RELAXED); }
void release(Session *s) {
    if (__atomic_sub_fetch(&s->refs, 1, __ATOMIC_ACQ_REL)) return;
    for (Frame &f : s->frames) if (f.bytes) IOFreeDataShareable(f.bytes, f.capacity);
    if (s->pieces.bytes) IOFreeDataShareable(s->pieces.bytes, s->pieces.capacity);
    if (s->sets) IOFreeData(s->sets, MaxSets);
    if (s->lock) IOLockFree(s->lock);
    if (s->client) {
        vt_transport_forget(s->client->transport, s->seen);     // here: until now an answer to Dbuf could still look one up
        release(s->client);
    }
    IOFree(s, sizeof *s);
}

Client::Decoder *find(Client *c, const uint8_t *uuid) {         // the client lock held
    for (auto &d : c->decoders) if (d.used && !memcmp(d.uuid, uuid, 16)) return &d;
    return nullptr;
}
Session *sessionOf(Client *c, const uint8_t *uuid) {            // retained
    IOLockLock(c->lock);
    Client::Decoder *d = find(c, uuid);
    Session *s = d ? d->session : nullptr;
    if (s) retain(s);
    IOLockUnlock(c->lock);
    return s;
}

void kick(Session *s) {                         // the event lock held
    s->kick = true;
    IOLockWakeup(s->lock, &s->kick, false);
}
void sleepUntil(Session *s, void *event, uint64_t ns) {         // the event lock held
    AbsoluteTime deadline;
    nanoseconds_to_absolutetime(ns, &deadline);
    IOLockSleepDeadline(s->lock, event, deadline, THREAD_UNINT);
}
void stop(Session *s) {
    IOLockLock(s->lock);
    __atomic_store_n(&s->stopping, true, __ATOMIC_RELEASE);      // the core looks, without this lock
    IOLockWakeup(s->lock, &s->replied, false);
    kick(s);
    IOLockUnlock(s->lock);
}
// Something came from the firmware: the listener's thread, with no lock.
void wake(void *context) {
    Session *s = static_cast<Session *>(context);
    IOLockLock(s->lock);
    kick(s);
    IOLockUnlock(s->lock);
}

// ---- Messages to the program ----
bool send(Client *c, const Writer &w, const uint8_t *message) {
    return w.ok() && vt_transport_send(c->transport, message, w.size());
}
void answer(Client *c, uint32_t type, const uint8_t *uuid, uint64_t request, int32_t error) {
    uint8_t m[96];
    Writer w(m, sizeof m);
    w.header(type, FlagReply, uuid, request);
    w.s32(cc(",err"), error);
    send(c, w, m);
}
void answer(Client *c, const Header &h, int32_t error) {
    if (h.flags & FlagRequest) answer(c, h.type, h.uuid, h.request, error);
}
void answerFrame(Client *c, const uint8_t *uuid, uint64_t request, int32_t error, bool sync) {
    uint8_t m[128];
    Writer w(m, sizeof m);
    w.header(cc("dfrm"), FlagReply, uuid, request);
    w.s32(cc(",err"), error);
    w.u32(cc(",inf"), sync ? 0 : InfoAsynchronous);
    send(c, w, m);
}

// Property lists: too large for a stack.
struct Paper {
    Plist list;                                 // zeroed memory is an empty one
    uint8_t message[2048];
};
Paper *paper() { return static_cast<Paper *>(IOMallocZero(sizeof(Paper))); }

// Dpba: what the pixel buffers for this session's frames have to be.
bool pixelBuffers(Session *s) {
    struct Name { uint32_t number; const char *name; };
    static const Name primaries[] = {{1, "ITU_R_709_2"}, {5, "EBU_3213"}, {6, "SMPTE_C"}, {9, "ITU_R_2020"}, {11, "DCI_P3"}, {12, "P3_D65"}, {}},
        transfers[] = {{1, "ITU_R_709_2"}, {6, "ITU_R_709_2"}, {13, "IEC_sRGB"}, {14, "ITU_R_2020"}, {15, "ITU_R_2020"},
                       {16, "SMPTE_ST_2084_PQ"}, {18, "ITU_R_2100_HLG"}, {}},
        matrices[] = {{1, "ITU_R_709_2"}, {5, "ITU_R_601_4"}, {6, "ITU_R_601_4"}, {9, "ITU_R_2020"}, {}};
    const struct { const char *key; const Name *names; uint32_t number; } colors[3] = {
        {"IOSurfaceColorPrimaries", primaries, s->primaries}, {"IOSurfaceTransferFunction", transfers, s->transfer},
        {"IOSurfaceYCbCrMatrix", matrices, s->matrix}};
    Paper *p = paper();
    if (!p) return false;
    Plist &l = p->list;
    const bool ten = s->format.bits > 8;
    int colorKeys[3], colorNames[3];
    uint32_t count = 0;
    for (auto &c : colors)
        for (const Name *n = c.names; n->name; ++n)
            if (n->number == c.number) { colorKeys[count] = l.string(c.key); colorNames[count++] = l.string(n->name); }
    const int format = l.integer(ten ? s->fullRange ? cc("xf20") : cc("x420") : s->fullRange ? cc("420f") : cc("420v"));
    const int keys[6] = {l.string("Width"), l.string("Height"), l.string("PixelFormatType"), l.string("BytesPerRowAlignment"),
                         l.string("PlaneAlignment"), l.string("IOSurfaceProperties")};
    const int values[6] = {l.integer(s->format.width), l.integer(s->format.height), l.array(&format, 1), l.integer(ten ? 64 : 128),
                           l.integer(256), l.dict(colorKeys, colorNames, count)};
    const int top = l.dict(keys, values, 6);
    Writer w(p->message, sizeof p->message);
    w.header(cc("Dpba"), 0, s->uuid, 0);
    w.plist(cc(",pba"), l, top);
    const bool sent = send(s->client, w, p->message);
    IOFree(p, sizeof *p);
    return sent;
}

// ---- The format (a dsta's) ----
bool addSet(Session *s, const uint8_t *&p, const uint8_t *end) {        // 16 bits of length, the NAL unit
    if (end - p < 2) return false;
    const uint32_t n = be16(p);
    if (uint32_t(end - p) - 2 < n || !n || MaxSets - s->setsSize < 4 + n) return false;
    put32(s->sets + s->setsSize, 1);
    memcpy(s->sets + s->setsSize + 4, p + 2, n);
    s->setsSize += 4 + n;
    p += 2 + n;
    return true;
}
// What the core is not given is refused here, and VideoToolbox decodes it itself.
// shortcut: interlaced H.264 is only found out at the first frame (the firmware says so); reading the SPS here would be the way.
int32_t readFormat(Session *s, const uint8_t *m, uint32_t n) {
    Param fds;
    ImageDescription d;
    Atom a;
    if (!param(m, n, cc(",fds"), fds) || fds.type != cc("=fds") || !imageDescription(fds.value, fds.size, d)) return BadParameter;
    const bool hevc = d.codec == cc("hvc1") || d.codec == cc("hev1");
    if (!hevc && d.codec != cc("avc1")) return NoDecoder;
    if (!find(d.extensions, d.extensionsSize, hevc ? cc("hvcC") : cc("avcC"), a)) return BadData;
    s->format = {hevc, d.width, d.height, 8};
    if (d.width < 96 || d.height < 96 || d.width > 4096 || d.height > 4096 || d.width * d.height > 4096 * 2304) return UnsupportedFormat;
    const uint8_t *p = a.body, *const end = a.body + a.size;
    if (!hevc) {
        if (a.size < 7) return BadData;
        if (p[1] != 66 && p[1] != 77 && p[1] != 100) return UnsupportedFormat;          // Baseline, Main, High: 8 bits, 4:2:0
        s->nalLength = (p[4] & 3) + 1;
        const uint32_t sequences = p[5] & 31;
        p += 6;
        for (uint32_t i = 0; i < sequences; ++i) if (!addSet(s, p, end)) return BadData;
        if (p == end) return BadData;
        const uint32_t pictures = *p++;
        for (uint32_t i = 0; i < pictures; ++i) if (!addSet(s, p, end)) return BadData;
    } else {
        if (a.size < 23) return BadData;
        const uint32_t luma = (p[17] & 7) + 8, chroma = (p[18] & 7) + 8;
        if ((p[16] & 3) != 1 || luma != chroma || (luma != 8 && luma != 10)) return UnsupportedFormat;
        s->format.bits = luma;
        s->nalLength = (p[21] & 3) + 1;
        const uint32_t arrays = p[22];
        p += 23;
        for (uint32_t i = 0; i < arrays; ++i) {
            if (end - p < 3) return BadData;
            const uint32_t count = be16(p + 1);
            p += 3;
            for (uint32_t k = 0; k < count; ++k) if (!addSet(s, p, end)) return BadData;
        }
    }
    if (find(d.extensions, d.extensionsSize, cc("colr"), a) && a.size >= 10 && (!memcmp(a.body, "nclx", 4) || !memcmp(a.body, "nclc", 4))) {
        s->primaries = be16(a.body + 4);
        s->transfer = be16(a.body + 6);
        s->matrix = be16(a.body + 8);
        s->fullRange = a.size >= 11 && a.body[3] == 'x' && a.body[10] >> 7;
    }
    return 0;
}

// ---- Frames back to the program ----
// The frame out of the hands of ours, and its Demt. The worker's.
bool show(Session *s, Frame &f, int32_t error, uint32_t info, const uint8_t *pixels) {
    uint8_t m[192];
    Writer w(m, sizeof m);
    IOLockLock(s->lock);
    if (f.state == Frame::Waiting) {
        s->waiting--;
        s->waitingBytes -= f.capacity;
    } else {
        s->given--;
    }
    uint8_t *bytes = f.bytes;
    const uint32_t capacity = f.capacity;
    f.bytes = nullptr;
    f.state = Frame::Shown;
    f.error = error;
    f.demt = ++s->requests;
    f.shown = now();
    s->shown++;
    (error ? s->failed : info & InfoDropped ? s->dropped : s->out)++;
    w.header(cc("Demt"), FlagHostRequest, s->uuid, f.demt);
    w.s64(cc(",frm"), f.id);
    w.s32(cc(",err"), error);
    w.u32(cc(",inf"), info | (f.sync ? 0 : InfoAsynchronous));
    if (pixels) w.uuid(cc(",uui"), pixels);
    IOLockUnlock(s->lock);
    if (bytes) IOFreeDataShareable(bytes, capacity);
    return send(s->client, w, m);
}
// Those that wait or are with the firmware, up to the frame `before`.
void giveBack(Session *s, uint64_t before, int32_t error) {
    IOLockLock(s->lock);
    uint64_t tag = s->next > FrameSlots ? s->next - FrameSlots : 0;
    if (before > s->next) before = s->next;
    IOLockUnlock(s->lock);
    for (; tag < before; ++tag) {
        Frame &f = s->frames[tag % FrameSlots];
        IOLockLock(s->lock);
        const bool ours = f.tag == tag && (f.state == Frame::Waiting || f.state == Frame::Given);
        if (ours && s->feed <= tag) s->feed = tag + 1;
        IOLockUnlock(s->lock);
        if (ours) show(s, f, error, error ? 0 : InfoDropped, nullptr);
    }
}
// The answers of asynchronous dfrms that had to wait: once there is room again, or VideoToolbox would give up waiting. all: every one.
void payAnswers(Session *s, bool all) {
    for (uint32_t i = 0; i < FrameSlots; ++i) {
        IOLockLock(s->lock);
        Frame &f = s->frames[(s->next + i) % FrameSlots];       // the oldest first
        const bool pay = f.state != Frame::Free && f.owed &&
            (all || (!f.sync && (f.state != Frame::Waiting || (s->waiting < EasyWaiting && s->waitingBytes < EasyBytes) || now() - f.came >= ms(EasyMs))));
        if (pay) f.owed = false;
        const uint64_t request = f.request;
        const bool sync = f.sync;
        const int32_t error = f.state == Frame::Shown ? f.error : 0;
        IOLockUnlock(s->lock);
        if (pay) answerFrame(s->client, s->uuid, request, error, sync);
    }
}

// ---- The worker ----
bool broke(Session *s, const char *why, int number) {
    VTLOG("the session ends: %s (%d)", why, number);
    IOLockLock(s->lock);
    s->dead = true;
    s->openError = EIO;
    IOLockUnlock(s->lock);
    return false;
}

// A pixel buffer from the program, the picture copied into it, and back it goes. False: the session is over.
bool deliver(Session *s, Frame &f, const struct wuji_media_picture &p) {
    uint8_t m[128];
    Writer w(m, sizeof m);
    IOLockLock(s->lock);
    const uint64_t request = s->asked = ++s->requests;
    s->replied = s->hasSurface = false;
    w.header(cc("Dbuf"), FlagHostRequest, s->uuid, request);
    w.s64(cc(",frm"), f.id);
    IOLockUnlock(s->lock);
    if (!send(s->client, w, m)) return broke(s, "the program's queue takes nothing more", 0);
    const uint64_t until = now() + ms(PixelMs);
    IOLockLock(s->lock);
    while (!s->replied && !s->stopping && now() < until) {
        sleepUntil(s, &s->replied, now() + ms(50));
        IOLockUnlock(s->lock);
        payAnswers(s, false);                                   // no other thread would, and they have a time limit too
        IOLockLock(s->lock);
    }
    const bool replied = s->replied, stopping = s->stopping, has = s->hasSurface;
    const VtSurface surface = s->surface;
    uint8_t pixels[16];
    memcpy(pixels, s->pixels, 16);
    s->asked = 0;
    IOLockUnlock(s->lock);
    if (!replied) return stopping || broke(s, "the program gives no pixel buffer", 0);
    if (!has) return show(s, f, 0, InfoDropped, nullptr) || broke(s, "the program's queue takes nothing more", 0);

    const bool ten = s->format.bits > 8;
    const VtPicture picture = {{p.luma, p.chroma}, p.stride, s->format.width, s->format.height, ten ? 2u : 1u};
    const uint32_t a = ten ? cc("x420") : cc("420v"), b = ten ? cc("xf20") : cc("420f");
    if ((surface.format != a && surface.format != b) || !vtFits(surface, picture)) {
        VTLOG("pixel buffer %u: %c%c%c%c, %#llx bytes, planes %llux%llu at %#llx stride %llu, %llux%llu at %#llx stride %llu: not for %ux%u of %u bits",
              surface.id, surface.format >> 24, surface.format >> 16 & 255, surface.format >> 8 & 255, surface.format & 255, surface.bytes,
              surface.plane[0].width, surface.plane[0].height, surface.plane[0].offset, surface.plane[0].stride, surface.plane[1].width,
              surface.plane[1].height, surface.plane[1].offset, surface.plane[1].stride, s->format.width, s->format.height, s->format.bits);
        show(s, f, Malfunction, 0, nullptr);
        return broke(s, "a pixel buffer that does not fit", 0);
    }
    const uint64_t from = now();
    if (!vt_transport_copy(s->client->transport, s->seen, surface, picture)) {
        show(s, f, Malfunction, 0, nullptr);
        return broke(s, "a pixel buffer that cannot be written to", 0);
    }
    const uint64_t took = now() - from;
    s->copied++;
    s->copyNs += took;
    if (took > s->copyMax) s->copyMax = took;
    return show(s, f, 0, 0, pixels) || broke(s, "the program's queue takes nothing more", 0);
}

bool pictures(Session *s, wuji_media *m) {
    for (;;) {
        IOLockLock(s->lock);
        const bool room = s->shown < MaxShown && !s->stopping;
        IOLockUnlock(s->lock);
        struct wuji_media_picture p;
        if (!room || !wuji_media_picture(m, &p)) return true;
        Frame &f = s->frames[p.tag % FrameSlots];
        IOLockLock(s->lock);
        const bool known = f.state == Frame::Given && f.tag == p.tag;   // or it was given back when a dfin could wait no longer
        IOLockUnlock(s->lock);
        bool good = true;
        if (known) {
            giveBack(s, p.tag, 0);              // pictures come as decoded: what was before it has none
            good = p.luma ? deliver(s, f, p) : show(s, f, BadData, 0, nullptr) || broke(s, "the program's queue takes nothing more", 0);
        }
        wuji_media_picture_done(m, p.index);
        s->handled = now();
        if (!good) return false;
    }
}

// The sample as the core wants it: start codes for the lengths, the parameter sets before the first. 0: it is not one.
uint32_t annexB(const Session *s, const uint8_t *p, uint32_t n, uint8_t *out, uint32_t room) {
    uint32_t at = 0;
    if (!s->setsGiven) {
        if (s->setsSize > room) return 0;
        memcpy(out, s->sets, s->setsSize);
        at = s->setsSize;
    }
    const uint32_t before = at;
    while (n) {
        if (n < s->nalLength) return 0;
        uint32_t length = 0;
        for (uint32_t i = 0; i < s->nalLength; ++i) length = length << 8 | p[i];
        p += s->nalLength;
        n -= s->nalLength;
        if (length > n || room - at < 4 || room - at - 4 < length) return 0;
        if (!length) continue;
        put32(out + at, 1);
        memcpy(out + at + 4, p, length);
        at += 4 + length;
        p += length;
        n -= length;
    }
    return at > before ? at : 0;
}

bool feed(Session *s, wuji_media *m) {
    for (;;) {
        IOLockLock(s->lock);
        Frame &f = s->frames[s->feed % FrameSlots];
        const bool any = !s->stopping && s->feed < s->next && s->given < MaxGiven;
        IOLockUnlock(s->lock);
        uint8_t *cpu = nullptr;
        uint32_t room = 0;
        const int index = any ? wuji_media_input_space(m, &cpu, &room) : -1;
        if (index < 0) return true;
        // Only this thread takes a frame out of Waiting: it stays as it is.
        const uint32_t n = annexB(s, f.bytes + f.at, f.size, cpu, room);
        IOLockLock(s->lock);
        s->feed++;
        IOLockUnlock(s->lock);
        if (!n) {
            if (!show(s, f, BadData, 0, nullptr)) return broke(s, "the program's queue takes nothing more", 0);
            continue;
        }
        IOLockLock(s->lock);
        f.state = Frame::Given;
        s->waiting--;
        s->waitingBytes -= f.capacity;
        s->given++;
        uint8_t *bytes = f.bytes;
        f.bytes = nullptr;
        IOLockUnlock(s->lock);
        IOFreeDataShareable(bytes, f.capacity);
        const int r = wuji_media_input(m, uint32_t(index), n, f.tag);
        if (r) return broke(s, "the core takes no input", r);
        s->setsGiven = true;
        s->handled = now();
    }
}

// Once around: false when the session is over.
bool turn(Session *s, wuji_media *m) {
    uint32_t news;
    wuji_media_format f;
    int r = wuji_media_step(m, &news, &f);
    if (r) return broke(s, "the core", r);
    if (news & WujiMediaResized && (f.width != s->format.width || f.height != s->format.height)) {
        s->format = f;
        if (!pixelBuffers(s)) return !__atomic_load_n(&s->stopping, __ATOMIC_ACQUIRE) && broke(s, "the program's queue takes nothing more", 0);
    }
    if (news & WujiMediaDrained) {
        s->draining = false;
        IOLockLock(s->lock);
        const uint64_t before = s->feed;
        IOLockUnlock(s->lock);
        giveBack(s, before, 0);
    }
    if (!pictures(s, m) || !feed(s, m)) return false;
    payAnswers(s, false);

    IOLockLock(s->lock);
    const uint64_t t = now();
    const bool late = s->finish && t >= s->finishBy, finished = s->finish && (late || (!s->waiting && !s->given));
    const uint64_t finishRequest = s->finishRequest;
    if (finished) s->finish = false;
    IOLockUnlock(s->lock);
    if (finished) {
        giveBack(s, UINT64_MAX, 0);
        payAnswers(s, false);
        answer(s->client, cc("dfin"), s->uuid, finishRequest, 0);
    }

    IOLockLock(s->lock);
    const uint32_t given = s->given;
    const bool full = s->shown >= MaxShown;
    bool wanted = s->finish || given >= MaxGiven, deaf = false;
    for (Frame &g : s->frames) {
        wanted |= g.state == Frame::Given && g.sync;
        deaf |= g.state == Frame::Shown && t > g.shown && t - g.shown >= ms(AnswerMs);
    }
    IOLockUnlock(s->lock);
    if (deaf) return broke(s, "the program does not answer", 0);
    if ((given || s->draining) && !full) {
        const uint64_t handled = (now() - s->handled) / 1000000, heard = wuji_media_quiet(m), quiet = handled < heard ? handled : heard;
        if (quiet >= SilenceMs) return broke(s, "the firmware is silent", ETIMEDOUT);
        if (quiet >= QuietMs && given && wanted && !s->draining) {
            r = wuji_media_drain(m);            // some of them give no picture; or the firmware keeps the last ones
            if (r && r != EAGAIN) return broke(s, "the core takes no drain", r);
            s->draining = !r;
        }
    }

    IOLockLock(s->lock);
    if (!s->kick && !s->stopping) {
        const bool busy = s->waiting || s->given || s->finish || s->draining;
        sleepUntil(s, &s->kick, now() + ms(busy ? 20 : 1000));
    }
    s->kick = false;
    const bool go = !s->stopping;
    IOLockUnlock(s->lock);
    return go;
}

void worker(void *parameter, wait_result_t) {
    Session *s = static_cast<Session *>(parameter);
    wuji_media *m = nullptr;
    int r = wuji_media_open(&s->format, s->openBy, wake, s, &s->stopping, &m);
    if (!r && !pixelBuffers(s)) r = EPIPE;
    IOLockLock(s->lock);
    s->opened = true;
    s->openError = r;
    const bool go = !r && !s->stopping;
    IOLockWakeup(s->lock, &s->opened, false);
    IOLockUnlock(s->lock);
    if (go) while (turn(s, m)) {}

    // The program first: its frames back, its questions answered. Then the core, which may take its seconds.
    IOLockLock(s->lock);
    s->dead = true;
    const int32_t error = s->openError ? Malfunction : 0;
    IOLockUnlock(s->lock);
    giveBack(s, UINT64_MAX, error);
    payAnswers(s, true);
    if (m) wuji_media_leave(m);
    IOLockLock(s->lock);
    s->left = true;
    const bool finish = s->finish, end = s->end;
    s->finish = s->end = false;
    const uint64_t finishRequest = s->finishRequest, endRequest = s->endRequest;
    const uint64_t in = s->in, out = s->out, dropped = s->dropped, failed = s->failed;
    IOLockWakeup(s->lock, &s->left, false);
    IOLockUnlock(s->lock);
    if (finish) answer(s->client, cc("dfin"), s->uuid, finishRequest, 0);
    if (end) answer(s->client, cc("dinv"), s->uuid, endRequest, 0);
    if (m) {
        wuji_media_close(m);
        VTLOG("END: %llu frames, %llu shown, %llu dropped, %llu failed, %llu ms; a copy %llu us, at most %llu", in, out, dropped, failed,
              (now() - s->began) / 1000000, s->copied ? s->copyNs / s->copied / 1000 : 0, s->copyMax / 1000);
    }
    release(s);
    (void)thread_terminate(current_thread());
}

// ---- Messages from the program ----
int32_t start(Client *c, const Header &h, const uint8_t *m, uint32_t n) {
    const uint64_t began = now(), until = began + ms(StartMs);
    Session *s = static_cast<Session *>(IOMallocZero(sizeof *s));
    if (!s) return NoMemory;
    s->refs = 1;
    memcpy(s->uuid, h.uuid, 16);
    s->began = s->handled = began;
    s->openBy = began + ms(OpenMs);
    s->lock = IOLockAlloc();
    s->sets = static_cast<uint8_t *>(IOMallocData(MaxSets));
    int32_t error = s->lock && s->sets ? readFormat(s, m, n) : NoMemory;
    if (error) {
        VTLOG("a decoder for %ux%u refused: %d", s->format.width, s->format.height, error);
        release(s);
        return error;
    }

    // A format that replaces another: that one's session has to be on its way out first, so that this one waits for its place if there is
    // no other.
    IOLockLock(c->lock);
    Client::Decoder *d = find(c, h.uuid);
    Session *old = d ? d->session : nullptr;
    if (old) d->session = nullptr;
    if (d && !c->closed) {
        d->session = s;
        retain(s);
        s->client = c;
        __atomic_fetch_add(&c->refs, 1, __ATOMIC_RELAXED);
    } else {
        error = InvalidSession;
    }
    IOLockUnlock(c->lock);
    if (old) {
        stop(old);
        IOLockLock(old->lock);
        while (!old->left && now() < until) sleepUntil(old, &old->left, until);
        IOLockUnlock(old->lock);
        release(old);
    }
    thread_t thread;
    if (!error) {
        retain(s);
        if (kernel_thread_start(worker, s, &thread) == KERN_SUCCESS) {
            thread_deallocate(thread);
        } else {
            release(s);
            error = NoMemory;
        }
    }
    if (!error) {
        IOLockLock(s->lock);
        while (!s->opened && now() < until) sleepUntil(s, &s->opened, until);
        if (!s->opened || s->openError || s->stopping) error = Malfunction;
        const int why = s->opened ? s->openError : ETIMEDOUT;
        IOLockUnlock(s->lock);
        VTLOG("%s %ux%u, %u bits: %s (%d) after %llu ms", s->format.hevc ? "HEVC" : "H.264", s->format.width, s->format.height, s->format.bits,
              error ? "REFUSED" : "BEGIN", why, (now() - began) / 1000000);
    }
    if (error && s->client) {
        stop(s);
        IOLockLock(c->lock);
        d = find(c, h.uuid);
        const bool mine = d && d->session == s;
        if (mine) d->session = nullptr;
        IOLockUnlock(c->lock);
        if (mine) release(s);
    }
    release(s);
    return error;
}

// A dfrm: the sample, in one message or in several. True: the message is the frame's now.
bool frame(Client *c, const Header &h, uint8_t *m, uint32_t n) {
    Session *s = sessionOf(c, h.uuid);
    Param sbf;
    Atom sample, data;
    Frame f = {};
    int32_t flags = 0, error = 0;
    bool kept = false, whole = false;
    const bool first = paramS64(m, n, cc(",frm"), f.id), more = h.flags & FlagMore;
    paramS32(m, n, cc(",dfl"), flags);
    f.sync = !(flags & 1);                      // kVTDecodeFrame_EnableAsynchronousDecompression
    if (!s) error = InvalidSession;
    else if (!param(m, n, cc(",sbf"), sbf) || sbf.type != cc("=sbf")) error = BadParameter;
    if (!error && first && !more) {
        whole = true;
        f.bytes = m;
        f.capacity = n;
    } else if (!error) {
        // The pieces are cut from one row of bytes: put together again they are what one message would have had.
        uint8_t *fresh = first ? static_cast<uint8_t *>(IOMallocDataShareable(MaxSample)) : nullptr;
        IOLockLock(s->lock);
        if (first) {
            uint8_t *old = s->pieces.bytes;     // of a sample that never ended
            s->pieces = f;
            s->pieces.bytes = fresh;
            s->pieces.capacity = MaxSample;
            s->tooLong = false;
            fresh = old;
        }
        Frame &all = s->pieces;
        if (!all.bytes || s->tooLong || MaxSample - all.size < sbf.size) {
            s->tooLong = true;
        } else {
            memcpy(all.bytes + all.size, sbf.value, sbf.size);
            all.size += sbf.size;
        }
        if (!more) {
            f = all;
            all = {};
            error = s->tooLong ? BadData : 0;
        }
        IOLockUnlock(s->lock);
        if (fresh) IOFreeDataShareable(fresh, MaxSample);
        if (more) {
            release(s);
            return false;                       // no answer is awaited
        }
        // Only as much memory as it needs, while it waits.
        uint8_t *fit = error ? nullptr : static_cast<uint8_t *>(IOMallocDataShareable(f.size ? f.size : 1));
        if (fit) memcpy(fit, f.bytes, f.size);
        else if (!error) error = NoMemory;
        if (f.bytes) IOFreeDataShareable(f.bytes, f.capacity);
        f.bytes = fit;
        f.capacity = f.size ? f.size : 1;
        sbf.value = fit;
        sbf.size = f.size;
    }
    if (!error && (!find(sbf.value, sbf.size, cc("sbuf"), sample) || !find(sample.body, sample.size, cc("sdat"), data) || !data.size))
        error = BadParameter;
    bool owed = false;
    if (!error) {
        f.at = uint32_t(data.body - f.bytes);
        f.size = data.size;
        f.state = Frame::Waiting;
        f.request = h.request;
        f.came = now();
        IOLockLock(s->lock);
        Frame &slot = s->frames[s->next % FrameSlots];
        if (s->dead || s->stopping || !s->opened) {
            error = InvalidSession;
        } else if (slot.state != Frame::Free || s->waiting >= MaxWaiting || f.capacity > MaxWaitingBytes - s->waitingBytes) {
            error = Malfunction;                // it was told to wait
        } else {
            owed = f.sync || s->waiting >= EasyWaiting || s->waitingBytes + f.capacity >= EasyBytes;
            f.owed = owed && h.flags & FlagRequest;
            f.tag = s->next++;
            slot = f;
            s->waiting++;
            s->waitingBytes += f.capacity;
            s->in++;
            kept = true;
            kick(s);
        }
        IOLockUnlock(s->lock);
    }
    if (!kept && f.bytes && !whole) IOFreeDataShareable(f.bytes, f.capacity);
    if (!owed && h.flags & FlagRequest) answerFrame(c, h.uuid, h.request, error, f.sync);
    if (s) release(s);
    return kept && whole;
}

// An answer of the program's, to a Dbuf or a Demt.
void answered(Client *c, const Header &h, const uint8_t *m, uint32_t n, const uint32_t *surfaces, unsigned count) {
    Session *s = sessionOf(c, h.uuid);
    if (!s) return;
    if (h.type == cc("Dbuf")) {
        int32_t error = 0;
        Param uuid;
        VtSurface surface = {};
        IOLockLock(s->lock);
        const bool asked = s->asked && s->asked == h.request && !s->replied;
        IOLockUnlock(s->lock);
        paramS32(m, n, cc(",err"), error);
        const bool has = asked && !error && count && param(m, n, cc(",uui"), uuid) && uuid.size >= 16 &&
                         vt_transport_surface(c->transport, s->seen, surfaces[0], surface);
        IOLockLock(s->lock);
        if (asked && s->asked == h.request && !s->replied) {
            s->replied = true;
            s->hasSurface = has;
            if (has) {
                s->surface = surface;
                memcpy(s->pixels, uuid.value, 16);
            }
            IOLockWakeup(s->lock, &s->replied, false);
        }
        IOLockUnlock(s->lock);
    } else if (h.type == cc("Demt")) {
        IOLockLock(s->lock);
        for (Frame &f : s->frames) {
            if (f.state != Frame::Shown || f.demt != h.request) continue;
            const Frame was = f;
            f.state = Frame::Free;
            f.owed = false;
            s->shown--;
            kick(s);
            IOLockUnlock(s->lock);
            if (was.owed) answerFrame(c, h.uuid, was.request, was.error, was.sync);
            release(s);
            return;
        }
        IOLockUnlock(s->lock);
    }
    release(s);
}

void finish(Client *c, const Header &h) {
    Session *s = sessionOf(c, h.uuid);
    bool later = false;
    if (s) {
        IOLockLock(s->lock);
        if (!s->dead && !s->finish && h.flags & FlagRequest) {
            later = s->finish = true;
            s->finishRequest = h.request;
            s->finishBy = now() + ms(FinishMs);
            kick(s);
        }
        IOLockUnlock(s->lock);
        release(s);
    }
    if (!later) answer(c, h, 0);
}

// dinv: the session is over; answered once its frames are back. -dec: the decoder too.
void invalidate(Client *c, const Header &h) {
    IOLockLock(c->lock);
    Client::Decoder *d = find(c, h.uuid);
    Session *s = d ? d->session : nullptr;
    if (s) d->session = nullptr;
    // The Demts it still sends are answered to nobody: their frames are its own to forget.
    if (d && h.type == cc("-dec")) d->used = false;
    IOLockUnlock(c->lock);
    bool later = false;
    if (s) {
        IOLockLock(s->lock);
        if (!s->left && !s->end && h.type == cc("dinv") && h.flags & FlagRequest) {
            later = s->end = true;
            s->endRequest = h.request;
        }
        IOLockUnlock(s->lock);
        stop(s);
        release(s);
    }
    if (!later) answer(c, h, 0);
}

void create(Client *c, const Header &h, const uint8_t *m, uint32_t n) {
    int32_t codec = 0;
    paramS32(m, n, cc(",cod"), codec);
    const uint32_t k = uint32_t(codec);
    if ((k != cc("avc1") && k != cc("hvc1") && k != cc("hev1")) || !wuji_video_ready()) { answer(c, h, NoDecoder); return; }
    Paper *p = paper();
    int32_t error = p ? 0 : NoMemory;
    if (!error) {
        IOLockLock(c->lock);
        Client::Decoder *d = find(c, h.uuid);
        for (uint32_t i = 0; !d && i < MaxDecoders; ++i) if (!c->decoders[i].used) d = &c->decoders[i];
        if (!d || c->closed) {
            error = NoMemory;
        } else {
            d->used = true;
            memcpy(d->uuid, h.uuid, 16);
        }
        IOLockUnlock(c->lock);
    }
    if (error) {
        answer(c, h, error);
    } else {
        const int key = p->list.string("VTHostBuildVersion"), value = p->list.string("wuji iris");
        const int top = p->list.dict(&key, &value, 1);
        Writer w(p->message, sizeof p->message);
        w.header(h.type, FlagReply, h.uuid, h.request);
        w.s32(cc(",err"), 0);
        w.u32(cc(",ver"), 6);
        w.plist(cc(",hin"), p->list, top);
        send(c, w, p->message);
    }
    if (p) IOFree(p, sizeof *p);
}

// decs: the codecs there are, none unless the firmware runs. dcap: how much of one. dsup, dcop: the one property there is; VideoToolbox
// answers for all the others itself.
void describe(Client *c, const Header &h, const uint8_t *m, uint32_t n) {
    Paper *p = paper();
    if (!p) { answer(c, h, NoMemory); return; }
    Plist &l = p->list;
    Writer w(p->message, sizeof p->message);
    w.header(h.type, FlagReply, h.uuid, h.request);
    int32_t error = 0;
    if (h.type == cc("decs")) {
        static const char *const codecs[2][3] = {
            {"avc1", "com.wuji.videodecoder.iris.avc", "wuji Video Decoder - AVC (iris)"},
            {"hvc1", "com.wuji.videodecoder.iris.hevc", "wuji Video Decoder - HEVC (iris)"}};
        int entries[2];
        const uint32_t count = wuji_video_ready() ? 2 : 0;
        for (uint32_t i = 0; i < count; ++i) {
            const int type = l.string(codecs[i][0]);
            const int keys[5] = {l.string("VTCodecType"), l.string("CMClassImplementationName"), l.string("IsPreferredInternalPlugin"),
                                 l.string("VTRating"), l.string("CMClassImplementationID")};
            const int values[5] = {l.array(&type, 1), l.string(codecs[i][2]), l.boolean(false), l.integer(400), l.string(codecs[i][1])};
            entries[i] = l.dict(keys, values, 5);
        }
        w.plist(cc(",dec"), l, l.array(entries, count));
        w.u32(cc(",ver"), 6);
    } else if (h.type == cc("dcap")) {
        int32_t codec = 0;
        paramS32(m, n, cc(",cod"), codec);
        int top;
        if ((uint32_t(codec) == cc("hvc1") || uint32_t(codec) == cc("hev1")) && wuji_video_ready()) {
            const int yes = l.boolean(true), level = l.integer(153);    // 5.1: 3840x2160 at 60
            const int keys[3] = {l.string("VTIsHardwareAccelerated"), l.string("VTMaxDecodeLevel"), l.string("VTMaxPlaybackLevel")};
            const int values[3] = {yes, level, level}, each = l.dict(keys, values, 3);
            const int names[3] = {l.string("1"), l.string("2"), l.string("3")}, all[3] = {each, each, each};    // Main, Main 10, Still
            const int profiles[3] = {l.integer(1), l.integer(2), l.integer(3)};
            const int topKeys[3] = {l.string("VTSupportedProfiles"), l.string("VTPerProfileSupport"), l.string("VTIsHDRAllowedOnDevice")};
            const int topValues[3] = {l.array(profiles, 3), l.dict(names, all, 3), yes};
            top = l.dict(topKeys, topValues, 3);
        } else {
            top = l.dict(nullptr, nullptr, 0);
        }
        w.plist(cc(",dca"), l, top);
        w.u32(cc(",ver"), 6);
    } else if (h.type == cc("dsup")) {
        const int keys[2] = {l.string("PropertyType"), l.string("ReadWriteStatus")}, values[2] = {l.string("Boolean"), l.string("ReadOnly")};
        const int name = l.string("UsingHardwareAcceleratedVideoDecoder"), what = l.dict(keys, values, 2);
        w.s32(cc(",err"), 0);
        w.plist(cc(",sup"), l, l.dict(&name, &what, 1));
    } else {
        Param key;
        char name[64];
        if (param(m, n, cc(",key"), key) && key.type == cc("=pls") && plistString(key.value, key.size, name, sizeof name) &&
            !strcmp(name, "UsingHardwareAcceleratedVideoDecoder")) {
            w.s32(cc(",err"), 0);
            w.plist(cc(",val"), l, l.boolean(true));
        } else {
            error = PropertyNotSupported;
        }
    }
    if (error) answer(c, h, error);
    else if (h.flags & FlagRequest) send(c, w, p->message);
    IOFree(p, sizeof *p);
}
}  // namespace

void *vt_client_open(void *transport) {
    Client *c = static_cast<Client *>(IOMallocZero(sizeof *c));
    if (!c) return nullptr;
    if (!(c->lock = IOLockAlloc())) {
        IOFree(c, sizeof *c);
        return nullptr;
    }
    c->refs = 1;
    c->transport = transport;
    vt_transport_retain(transport);
    return c;
}
void vt_client_retain(void *client) { __atomic_fetch_add(&static_cast<Client *>(client)->refs, 1, __ATOMIC_RELAXED); }
void vt_client_done(void *client) { release(static_cast<Client *>(client)); }

void vt_client_close(void *client) {
    Client *c = static_cast<Client *>(client);
    IOLockLock(c->lock);
    c->closed = true;
    IOLockUnlock(c->lock);
    for (auto &d : c->decoders) {               // closed: nobody puts a session there any more
        IOLockLock(c->lock);
        Session *s = d.session;
        d.session = nullptr;
        d.used = false;
        IOLockUnlock(c->lock);
        if (!s) continue;
        stop(s);
        release(s);
    }
    release(c);
}

bool vt_client_message(void *client, uint8_t *m, uint32_t n, const uint32_t *surfaces, unsigned count) {
    Client *c = static_cast<Client *>(client);
    Header h;
    if (!header(m, n, h)) return false;
    if (h.flags & FlagGuestReply) {
        answered(c, h, m, n, surfaces, count);
        return false;
    }
    switch (h.type) {
    case cc("dfrm"): return frame(c, h, m, n);
    case cc("decs"): case cc("dcap"): case cc("dsup"): case cc("dcop"): describe(c, h, m, n); break;
    case cc("+dec"): create(c, h, m, n); break;
    case cc("dset"): case cc("dmul"): answer(c, h, 0); break;           // properties: none that would change anything
    case cc("dsta"): answer(c, h, start(c, h, m, n)); break;
    case cc("dfin"): finish(c, h); break;
    case cc("dinv"): case cc("-dec"): invalidate(c, h); break;
    default: answer(c, h, PropertyNotSupported); break;                 // the encoder's, and what is newer than this
    }
    return false;
}
