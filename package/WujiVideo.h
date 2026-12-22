/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* What the video core's platform (WujiVideo.c) gives the decoder on top of it (WujiVideoDecode.c), built with WUJI_VIDEO=1 only.
 *
 * The shapes follow QcomIrisDevice.h of the OPPO port, so that its IrisMedia can come here later: allocate / release are
 * QcomIrisDeviceAllocate / Release (wired, zeroed, mapped for the core and the kernel), send is QcomIrisDeviceSend. There is no wait and
 * no signal: one caller, polling, so the decoder's own loop does both. */
#ifndef WUJI_VIDEO_H
#define WUJI_VIDEO_H
#include <stdint.h>
#include <stdbool.h>
#include "WujiLog.h"

#define VI_LINES        3000u           /* log lines a boot, 600 of them for "next:" */
#define VI_SLOW_RUNS    3u              /* starts whose every step waits for the log to get out */
extern uint32_t wuji_video_lines, wuji_video_runs;
#define VLOG(format, ...) do { \
	if (wuji_video_lines < VI_LINES) { \
		wuji_video_lines++; \
		WUJI_LOG("video: " format "\n", ##__VA_ARGS__); \
	} \
} while (0)
#define NEXT(format, ...) do { \
	if (wuji_video_lines < 600) { \
		VLOG("next: " format, ##__VA_ARGS__); \
	} \
	if (wuji_video_runs <= VI_SLOW_RUNS) { \
		IOSleep(50); \
	} \
} while (0)

/* Memory the core can address. Its pages are scattered; the kernel's mapping is cached, the core reads and writes the memory itself. */
struct wuji_video_buffer {
	uint8_t *cpu;
	uint32_t iova, bytes;
	uint32_t kind;                  /* the caller's: what the log calls it */
};
/* 0, ENOMEM (memory or addresses), EIO. */
int wuji_video_allocate(uint32_t bytes, uint32_t kind, struct wuji_video_buffer **);
/* Out of the core's reach first, then back to the system. After wuji_video_lost() it does neither: the core may still write there. */
void wuji_video_release(struct wuji_video_buffer *);
/* Between the kernel's and the core's turn with it, either way: the lines written back and dropped. */
void wuji_video_flush(const struct wuji_video_buffer *, uint32_t offset, uint32_t bytes);
/* The core cannot be trusted to have let go of its memory: whatever is allocated stays, nothing runs again until the reboot. */
void wuji_video_lost(void);
bool wuji_video_is_lost(void);

/* A message to the firmware (whole words), and the doorbell. */
int wuji_video_send(const void *message, uint32_t bytes);
/* The next message, or line of the firmware's log: its words, 0 none, -1 the queue makes no sense. Both share one buffer. */
int wuji_video_receive(bool log, const uint32_t **words);
/* A translation fault since the streams were attached, with the buffer next to it; logged once. */
bool wuji_video_faulted(void);
/* What tells why nothing came. */
void wuji_video_autopsy(void);

/* WujiVideoDecode.c: clip 1..3 of the self test, decoded and compared. 0 or an errno. */
int wuji_video_decode(unsigned clip);
#endif
