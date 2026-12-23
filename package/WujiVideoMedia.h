/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Decoding sessions on wuji's video core (WujiVideoMedia.c, WUJI_VIDEO=1 only) for VideoToolbox's channel (WujiVtHost.cpp): H.264 and
 * HEVC, 8 or 10 bits, 4:2:0, access units in, pictures out in the order they went in.
 *
 * Up to four at once (WUJI_VIDEO_SESSIONS). One thread has a session, from open to close, and makes every call; a call may wait for the
 * core lock, and open and close for the firmware, so with no other lock held. Errors are errnos. After any of them but EAGAIN only
 * wuji_media_close() is left to call; the other sessions do not notice, unless the core itself is lost: then all have the error. */
#ifndef WUJI_VIDEO_MEDIA_H
#define WUJI_VIDEO_MEDIA_H
#include <stdint.h>
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
struct wuji_media;
struct wuji_media_format {
	bool hevc;
	uint32_t width, height, bits;   /* what is seen, and 8 or 10 bits a sample */
};
struct wuji_media_picture {
	uint64_t tag;                   /* of the access unit it was decoded from */
	const uint8_t *luma, *chroma;   /* the first sample seen; NULL: the firmware gave no picture. 10 bits: the upper ones of 16 */
	uint32_t stride, index;
	bool damaged;                   /* the firmware says so; there is a picture all the same */
};

/* deadline: of mach_absolute_time() in nanoseconds. EBUSY: there are as many sessions as there may be, or the self test has the core;
 * ENOMEM, ENOSPC: no memory, or none of the decoder's time, for it beside the others. While one is being closed it is asked again until the
 * deadline.
 * wake(context): something to look at with the calls below; called by a thread that holds no lock, until close returns.
 * *cancel: set (atomically) by any thread, once: no more pictures are wanted, and no more memory is asked for. The calls are the same. */
int wuji_media_open(const struct wuji_media_format *, uint64_t deadline, void (*wake)(void *), void *context, const bool *cancel, struct wuji_media **);
/* No more pictures are wanted. Whoever finds no room from now on waits for this session's close instead of being refused. */
void wuji_media_leave(struct wuji_media *);
/* Also after a failed open, by itself. Tells the log what became of the session's memory. */
void wuji_media_close(struct wuji_media *);

/* What is due: buffers for the pictures once the firmware has read the stream's headers, others when they change. Call it first, with no
 * picture in hand. news: */
enum {
	WujiMediaResized = 1,           /* the format may have changed */
	WujiMediaDrained = 2,           /* the drain is over: no picture comes of what was given before it */
};
int wuji_media_step(struct wuji_media *, uint32_t *news, struct wuji_media_format *);
/* The next picture, and its buffer back. */
bool wuji_media_picture(struct wuji_media *, struct wuji_media_picture *);
void wuji_media_picture_done(struct wuji_media *, uint32_t index);
/* A buffer for the next access unit, Annex B: its number, or -1, none is free. Then that unit in it. */
int wuji_media_input_space(struct wuji_media *, uint8_t **cpu, uint32_t *capacity);
int wuji_media_input(struct wuji_media *, uint32_t index, uint32_t bytes, uint64_t tag);
/* Every picture there will be of what was given, now. EAGAIN: not before the stream's headers are read. */
int wuji_media_drain(struct wuji_media *);
/* Milliseconds since something was given to the firmware or came from it. */
uint64_t wuji_media_quiet(struct wuji_media *);
#ifdef __cplusplus
}
#endif
#endif
