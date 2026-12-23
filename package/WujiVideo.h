/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* What the video core's platform (WujiVideo.c) gives the two that decode on top of it, built with WUJI_VIDEO=1 only: the self test
 * (WujiVideoDecode.c) and the sessions of VideoToolbox's channel (WujiVideoMedia.c).
 *
 * The shapes follow QcomIrisDevice.h of the OPPO port: allocate / release are QcomIrisDeviceAllocate / Release (wired, zeroed, mapped for
 * the core and the kernel), send is QcomIrisDeviceSend. There is no wait and no signal: whoever has the core polls.
 *
 * WujiVideo.c is the core's one owner: its power, its queues, its SMMU context, its memory and the word "lost". It lends the core to
 * kern.wuji_video alone or to the channel's sessions, up to WUJI_VIDEO_SESSIONS, and nothing below may be called without that:
 *   kern.wuji_video     the loan lasts for the write; its thread is the only one there is, it needs no lock
 *   the channel         wuji_video_claim() to wuji_video_unclaim(), once for each session; every call is made with the core lock held
 *
 * The locks, outermost first. No thread takes one with a later one held:
 *   1  the transport's buffer lock (WujiVtParavirt.cpp)     while a message is copied out of the memory shared with the program
 *   2  the surface lock (WujiVtParavirt.cpp)                around the calls into IOSurface
 *   3  the client lock (WujiVtHost.cpp)                     a program's decoders and sessions; only 4 is ever taken under it
 *   4  the transport's queue lock, a session's event lock   leaves: nothing is called with one held
 *   5  the core lock (here)                                 registers, queues, sessions, the core's memory; taken with none of the above
 *   6  the system SMMU's lock (sm8850_apps_smmu_lock)       only on the way up and down, never by a session
 *      the arbiter's (wuji_rpmh_vote)                       on the way up; with WUJI_VIDEO_FAST also in wuji_video_load()
 * The thread that listens to the firmware takes 5, lets go of it, and then at most the event lock. Nobody waits with 5 held, for the
 * firmware, a thread or memory: it is dropped for each millisecond of it, or one session would hold up the others. */
#ifndef WUJI_VIDEO_H
#define WUJI_VIDEO_H
#include <stdint.h>
#include <stdbool.h>
#include "WujiLog.h"
#ifdef __cplusplus
extern "C" {
#endif

/* 1: with more to do than fits 240 MHz the decoder's clock goes to 480 MHz while it works, and SH0 and MC0 are voted for (wuji_video_load).
 * 0, the default: none of that is compiled, nobody writes to the clock controller between the way up and the way down, and who does not
 * fit at 240 MHz is refused. WUJI_VIDEO_FAST=1 on the build command line, for a trial of its own. */
#ifndef WUJI_VIDEO_FAST
#define WUJI_VIDEO_FAST 0
#endif

#define VI_LINES        3000u           /* log lines a boot, 600 of them for "next:" */
#define VI_SLOW_RUNS    3u              /* starts whose every step waits for the log to get out */
extern uint32_t wuji_video_lines, wuji_video_runs;
#define VI_LOG(prefix, format, ...) do { \
	if (__atomic_load_n(&wuji_video_lines, __ATOMIC_RELAXED) < VI_LINES) { \
		__atomic_fetch_add(&wuji_video_lines, 1, __ATOMIC_RELAXED); \
		WUJI_LOG(prefix format "\n", ##__VA_ARGS__); \
	} \
} while (0)
#define VLOG(format, ...) VI_LOG("video: ", format, ##__VA_ARGS__)
#define NEXT_LINE(format, ...) do { \
	if (__atomic_load_n(&wuji_video_lines, __ATOMIC_RELAXED) < 600) { \
		VLOG("next: " format, ##__VA_ARGS__); \
	} \
} while (0)
#define NEXT(format, ...) do { \
	NEXT_LINE(format, ##__VA_ARGS__); \
	if (wuji_video_runs <= VI_SLOW_RUNS) { \
		IOSleep(50); \
	} \
} while (0)

#define WUJI_VIDEO_SESSIONS 4u  /* at once */
/* What a session may still ask wuji_video_allocate() for: whole pages. */
struct wuji_video_need {
	uint64_t bytes;
	uint32_t buffers;
};
/* The loan: 0 and a number below WUJI_VIDEO_SESSIONS, EBUSY (kern.wuji_video has the core, or as many sessions as there may be), EPERM
 * (lost, or about to be), ENXIO (off). With the lock held, as all that follows but wuji_video_ready(). */
int wuji_video_claim(unsigned *slot);
/* What it has not given back then stays. */
void wuji_video_unclaim(unsigned slot);
/* Room for that much is kept for it, instead of what was. 0, or ENOMEM and nothing changes: it does not fit beside the others (addresses,
 * buffers, or 2 GB for the rest of the system). */
int wuji_video_promise(unsigned slot, struct wuji_video_need);
/* The decoder's time for pictures of so many macroblocks, WUJI_VIDEO_RATE a second, kept from then on. 0, or ENOSPC and nothing changes:
 * beside the others it cannot do that much. A session alone always may. */
#define WUJI_VIDEO_RATE 60u     /* nobody says how many it will be: a film's 24 count as 60, so what is let in is not late */
int wuji_video_admit(unsigned slot, uint32_t macroblocks);
/* A line for the log: what there is, what may come, what is free. */
void wuji_video_account(const char *when);
#if WUJI_VIDEO_FAST
/* The clock and the way to memory for so many macroblocks and at most so many bytes a second; 0 of both for one session or none.
 * due: is anything not as it should be for that? load: one step towards it, a vote or the clock, so that the lock is free in between; what
 * is not confirmed counts as not done. 0; EIO: no more of it is to be had; EAGAIN: it did not come down, and may the next time. */
bool wuji_video_load_due(uint64_t macroblocks, uint64_t traffic);
int wuji_video_load(uint64_t macroblocks, uint64_t traffic);
#endif
/* On, and not lost: a claim may work. No lock, no register. */
bool wuji_video_ready(void);
void wuji_video_lock(void);
void wuji_video_unlock(void);
/* Would wuji_video_allocate() find so much in all? A first look: it asks again itself. */
bool wuji_video_room(uint64_t bytes);
/* Never 0, and never the same twice before 2^32: the firmware knows a session by it. */
uint32_t wuji_video_session_id(void);

/* Memory the core can address. Its pages are scattered; the kernel's mapping is cached, the core reads and writes the memory itself. */
struct wuji_video_buffer {
	uint8_t *cpu;
	uint32_t iova, bytes;
	uint32_t kind;                  /* the caller's: what the log calls it */
};
/* 0, ENOMEM (memory or addresses), EIO (the core was lost meanwhile). slot: the claim's; WUJI_VIDEO_SESSIONS is the self test. Lets go of
 * the lock while the system looks for the memory: whatever a message of the firmware may change has to be looked at again afterwards. */
int wuji_video_allocate(unsigned slot, uint32_t bytes, uint32_t kind, struct wuji_video_buffer **);
/* Out of the core's reach first, then back to the system. After wuji_video_lost() it does neither: the core may still write there. */
void wuji_video_release(struct wuji_video_buffer *);
/* Between the kernel's and the core's turn with it, either way: the lines written back and dropped. */
void wuji_video_flush(const struct wuji_video_buffer *, uint32_t offset, uint32_t bytes);
/* The core cannot be trusted to have let go of its memory: whatever is allocated stays, nothing runs again until the reboot. */
void wuji_video_lost(void);
bool wuji_video_is_lost(void);
/* The firmware has not let go of one session's memory, which its owner leaves where it is. The others go on; no new one is let in, and
 * with the last one's unclaim the core is lost. With no other there it is lost now. */
void wuji_video_seal(void);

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
/* Of its log, for WujiVideoMedia.c: what a number of the firmware's is called, and a line of the firmware's own log as text. */
const char *wuji_video_name(uint32_t id);
void wuji_video_fw_text(const uint32_t *words, int n, char *text, uint32_t size);

/* WujiVtParavirt.cpp: the service VideoToolbox looks for, once a boot. 0 or an errno. */
int wuji_vt_publish(void);
#ifdef __cplusplus
}
#endif
#endif
