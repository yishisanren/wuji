// SPDX-License-Identifier: BSD-2-Clause-Patent
// VideoToolbox's channel to the video core (macOS, or WUJI_VIDEO=1), between its two halves: WujiVtParavirt.cpp, the IOKit service, its
// buffers and IOSurface, and WujiVtHost.cpp, the decoders behind it. Which locks and in what order: WujiVideo.h.
#pragma once
#include <stdint.h>

// What a program may send at once: VideoToolbox cuts a sample at 2 MiB; the rest is for what goes with it.
constexpr uint32_t VtMessageBytes = 3u << 20;

// A pixel buffer of the program's: two planes in one piece of its memory, as IOSurface describes it.
struct VtSurface {
    uint32_t id, format;
    uint64_t address, bytes;            // in the program's address space
    struct { uint64_t offset, stride, width, height; } plane[2];        // chroma: pairs of samples
};
// A picture in the core's memory, 4:2:0, chroma interleaved.
struct VtPicture {
    const uint8_t *plane[2];
    uint32_t stride, width, height, sampleBytes;
};

inline uint32_t vtRowBytes(const VtPicture &p, int plane) { return (plane ? (p.width + 1) / 2 * 2 : p.width) * p.sampleBytes; }
inline uint32_t vtRows(const VtPicture &p, int plane) { return plane ? (p.height + 1) / 2 : p.height; }

// Whether the picture fits: every byte that will be written lies in the surface, no row reaches the next, no plane the other. The
// surface's numbers are IOSurface's, not the program's, but nothing here relies on their being sane. (iOS and macOS surfaces: chroma
// after luma or not, both are taken.)
inline bool vtFits(const VtSurface &s, const VtPicture &p) {
    uint64_t end[2];
    if (!s.address || !s.bytes || s.address + s.bytes < s.address || !p.width || !p.height) return false;
    for (int i = 0; i < 2; ++i) {
        const auto &q = s.plane[i];
        const uint32_t row = vtRowBytes(p, i), rows = vtRows(p, i);
        uint64_t rest;
        if (q.stride < row || q.height < rows || q.width < (i ? (p.width + 1) / 2 : p.width) || q.offset > s.bytes) return false;
        if (__builtin_mul_overflow(q.stride, uint64_t(rows - 1), &rest) || __builtin_add_overflow(rest, uint64_t(row), &rest) ||
            rest > s.bytes - q.offset) return false;
        end[i] = q.offset + rest;
    }
    return end[0] <= s.plane[1].offset || end[1] <= s.plane[0].offset;
}

// --- WujiVtParavirt.cpp: a program's connection (`transport`) ---
void vt_transport_retain(void *transport);
void vt_transport_release(void *transport);
// A message into the program's queue. False: it is closed, or the queue is full; never waits.
bool vt_transport_send(void *transport, const uint8_t *message, uint32_t bytes);
// The surfaces one session has seen: null at first, made by vt_transport_surface(), gone with vt_transport_forget(). Its own, so that
// another session of the same program that ends, or that changes its pool, takes none away.
struct VtSurfaces;
// The surface of that ID, as the program may use it. In the program's own thread.
bool vt_transport_surface(void *transport, VtSurfaces *&seen, uint32_t id, VtSurface &surface);
// The picture into the surface, which vtFits() it, and the surface marked as changed. In any thread.
bool vt_transport_copy(void *transport, VtSurfaces *&seen, const VtSurface &surface, const VtPicture &picture);
// The session needs the surfaces no more: they are the program's alone again.
void vt_transport_forget(void *transport, VtSurfaces *&seen);

// --- WujiVtHost.cpp: its decoders (`client`) ---
void *vt_client_open(void *transport);  // retains the transport until its last session is gone
void vt_client_close(void *client);     // waits for nothing; the client is not to be used any more
// Between this and vt_client_done() the client outlives its close.
void vt_client_retain(void *client);
void vt_client_done(void *client);
// A message, in the program's thread. True: the bytes are kept and freed here with IOFreeDataShareable(message, bytes).
bool vt_client_message(void *client, uint8_t *message, uint32_t bytes, const uint32_t *surfaces, unsigned count);
