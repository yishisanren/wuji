/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Between WujiCamera.c (kern.wuji_cam, the sensor and its power) and WujiCameraIsp.c (clocks, receiver, write master, SMMU). All of it
 * runs with cam_lock held. Errors are positive errnos. */
#ifndef WUJI_CAMERA_ISP_H
#define WUJI_CAMERA_ISP_H
#include <stdint.h>
#include <stdbool.h>
#include <kern/locks.h>

/* WujiCamera.c */
extern lck_mtx_t cam_lock;
int wuji_cam_go_on(void);                               /* 0, or why the run has to end: =0, or the sensor's time is over */
void wuji_cam_first_access(void);
int wuji_cam_sensor_up(void);                           /* =3 without its way back: powered, identity right */
int wuji_cam_sensor_write(uint16_t reg, uint8_t value);
int wuji_cam_sensor_read(uint16_t reg, uint8_t *value);

/* WujiCameraIsp.c */
int wuji_cam_isp_up(int value);                         /* 10 to 13 */
int wuji_cam_isp_stop(void);                            /* write master, receiver, PHY, sensor stream; before the sensor's power goes */
int wuji_cam_isp_down(void);                            /* SMMU, memory, clocks */
bool wuji_cam_isp_back(void);                           /* nothing left to take back */
void wuji_cam_frame_drop(void);
void wuji_cam_isp_init(void);
#endif
