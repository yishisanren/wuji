/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* i2c@a94000 (wrapper 1, engine 5, GPIO 52/53): the bus of the USB-C redriver 0x1c (WujiRedriver.c), of the eUSB2 repeater 0x4f, which carries
 * the serial port, and of an LED driver 0x6a. One transfer a call, for whoever needs one: the lock is in here, and every register of the engine,
 * both pins and the clock vote are as they were when it returns. The engine is never reset, the 1.8 V of both chips never switched. */
#ifndef WUJI_SE5_H
#define WUJI_SE5_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Writes 1 to 8 bytes; with reads (1 to 4) those are at most 4, and no stop comes between them. A thread that may sleep. 0, or
 *   EINVAL; ENOMEM; EIO no clock; ENODEV the engine does not run I2C, or only by DMA; EBUSY a command of somebody else's is on;
 *   ENXIO the lines are low: the chips have no power, or one holds the bus; ENOENT not answered (NACK); ETIMEDOUT given up. */
int wuji_se5_i2c(uint8_t address, const uint8_t *write, unsigned writes, uint8_t *read, unsigned reads);
#ifdef __cplusplus
}
#endif
#endif
