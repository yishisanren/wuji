/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Between WujiCamera.c (kern.wuji_cam, the sensor and its power), WujiCameraIsp.c (clocks, receiver, write master, SMMU),
 * WujiCameraStream.c (the stream) and WujiCameraService.cpp (its service). Errors are positive errnos. */
#ifndef WUJI_CAMERA_ISP_H
#define WUJI_CAMERA_ISP_H
#include <stdint.h>
#include <stdbool.h>
#include <kern/locks.h>

#ifdef __cplusplus
extern "C" {
#endif

/* WujiCamera.c; with cam_lock held but for wuji_cam_stream_begin() and wuji_cam_off_asked() */
extern lck_mtx_t cam_lock;
bool wuji_cam_all_off(void);                            /* no run is on, nothing of the camera was left on; takes no lock along */
int wuji_cam_stream_begin(void);                        /* takes cam_lock if it returns 0, for the stream's whole life */
int wuji_cam_stream_up(void *memory);                   /* the checks of a boot's first stream, then all of the camera */
int wuji_cam_stream_end(bool *left);                    /* the way back, and lets go of cam_lock; left: something would not go back */
bool wuji_cam_off_asked(void);                          /* =0 is waiting */
int wuji_cam_go_on(void);                               /* 0, or why the run has to end: =0, or the sensor's time is over */
void wuji_cam_first_access(void);
int wuji_cam_sensor_up(void);                           /* =3 without its way back: powered, identity right */
int wuji_cam_sensor_write(uint16_t reg, uint8_t value); /* EPERM unless this run's sensor has given its identity */
int wuji_cam_sensor_write16(uint16_t reg, uint16_t value);
int wuji_cam_sensor_read(uint16_t reg, uint8_t *value);

/* WujiCameraIsp.c; with cam_lock held */
#define WUJI_CAM_RING 14                                /* wuji_cam_isp_up() for the stream, not a level of kern.wuji_cam */
int wuji_cam_isp_up(bool rear, int value);              /* 10 to 13 */
/* What L3I's subtype register reads as in this tablet's Android, whose word its enable bit follows (work/t239/tool/android-l3i-pairs.sh). 0: not
 * known, and =112 and =113, which may have to vote for that supply, the storage's and USB's too, are refused. */
#ifndef WUJI_CAM_L3I_SUBTYPE
#define WUJI_CAM_L3I_SUBTYPE 0xba
#endif
int wuji_cam_isp_supplies(bool *l3i);                   /* CSIPHY3's, read only: 0 if they are known; is L3I on? */
int wuji_cam_isp_ring_up(void *memory);
int wuji_cam_isp_stop(void);                            /* sensor stream, write master, receiver, PHY; before the sensor's power goes */
int wuji_cam_isp_down(void);                            /* SMMU, memory, clocks */
bool wuji_cam_isp_back(void);                           /* nothing left to take back */
void wuji_cam_frame_drop(void);
void wuji_cam_isp_init(void);
int wuji_cam_isp_uneven(void);

#define WUJI_CAM_MARK      64u                          /* bytes at a buffer's end that say whether it was written */
#define WUJI_CAM_LINES_MIN 2u
#define WUJI_CAM_LINES_MAX 2496u
#define WUJI_CAM_GAIN_MIN  1024u
#define WUJI_CAM_GAIN_MAX  16384u
struct wuji_cam_look {
	bool start, written;                            /* seen since the last look: a frame's start, a buffer finished */
	uint32_t bad;                                   /* the receiver's errors */
};
void wuji_cam_ring_mark(unsigned b);
bool wuji_cam_ring_written(unsigned b);
void wuji_cam_ring_fresh(unsigned b);
void wuji_cam_ring_queue(unsigned b);
uint32_t wuji_cam_ring_left(void);
void wuji_cam_ring_poll(struct wuji_cam_look *look);
bool wuji_cam_ring_fault(void);
void wuji_cam_ring_tell(void);
void wuji_cam_exposure_clamp(uint32_t *lines, uint32_t *gain);
int wuji_cam_exposure_write(uint32_t lines, uint32_t gain);

/* WujiCameraStream.c. "who" is any address that is the client's own; closed says that it is gone. */
struct wuji_cam_client {
	bool closed;
};
int wuji_cam_stream_go_on(void);                        /* 0, or ECANCELED: the stream has to end */
void wuji_cam_stream_unstuck(void);                     /* =0 has taken back what the stream could not */
void wuji_cam_stream_dark(bool dark);                   /* WujiDisplayStandby.cpp: the panel is off, or about to come on. Never waits */
int wuji_cam_stream_start(struct wuji_cam_client *who, void **memory);     /* memory: with a reference for the caller */
int wuji_cam_stream_stop(struct wuji_cam_client *who);
void wuji_cam_stream_close(struct wuji_cam_client *who);
int wuji_cam_stream_wait(struct wuji_cam_client *who, uint64_t last, uint32_t ms, uint64_t out[4]);
int wuji_cam_stream_expose(struct wuji_cam_client *who, uint32_t *lines, uint32_t *gain);
bool wuji_cam_stream_busy(void);
void wuji_cam_stream_stats(uint64_t out[6]);

/* WujiCameraService.cpp */
void wuji_cam_service_publish(void);
void *wuji_cam_memory_new(void);                        /* WUJI_CAM_BYTES, zero, in the kernel's shared data range */
vm_offset_t wuji_cam_memory_at(void *memory);
void wuji_cam_memory_get(void *memory);
void wuji_cam_memory_put(void *memory);

#ifdef __cplusplus
}
#endif
#endif
