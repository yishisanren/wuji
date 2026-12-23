/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* i2c@a94000 (wrapper 1, engine 5, GPIO 52/53): the bus of the USB-C redriver 0x1c (WujiRedriver.c), of the eUSB2 repeater 0x4f, which carries
 * the serial port, and of an LED driver 0x6a. The engine is shared with another processor (qcom,shared in the device tree) and refuses its FIFO on
 * this tablet (boot 90): so the two lines are moved by hand, and the engine and its clocks are left alone. One transfer a call, for whoever needs
 * one: the lock is in here, and both pins are as they were when it returns. The 1.8 V of the chips is never switched. */
#ifndef WUJI_SE5_H
#define WUJI_SE5_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Writes 1 to 8 bytes; with reads (1 to 4) those are at most 4, and no stop comes between them. A thread that may sleep; about 0.15 ms a byte. 0, or
 *   EINVAL; ENOMEM; EBUSY somebody else is on the bus; ENXIO the lines are low: the chips have no power, or one holds the bus;
 *   ENOENT not answered (NACK); ETIMEDOUT a chip holds the clock. */
int wuji_se5_i2c(uint8_t address, const uint8_t *write, unsigned writes, uint8_t *read, unsigned reads);
#ifdef __cplusplus
}
#endif
#endif
