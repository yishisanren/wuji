/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The redriver between the middle USB-C port and the combo PHY (NB7VPQ904M, 0x1c on i2c@a94000): the four fast lanes pass through it, and it
 * turns AUX to the side the plug is on. Not used by anything else here: USB 2.0 has lines of its own. */
#ifndef WUJI_REDRIVER_H
#define WUJI_REDRIVER_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum { REDRIVER_REGS = 0x20 };
enum { REDRIVER_UNKNOWN, REDRIVER_ANDROID, REDRIVER_ACCEPTED };
/* Its 32 registers, only read. 0 or an errno of WujiSe5.h. */
int wuji_redriver_read(uint8_t r[REDRIVER_REGS]);
/* Whether these are registers it may be written over: with the device tree's tuning in all four channels, as Android leaves them, or the same
 * as `accepted`, a reading somebody has looked at (NULL: none). What it has after power-on is in no document at hand. */
int wuji_redriver_known(const uint8_t r[REDRIVER_REGS], const uint8_t *accepted);
/* What goes where for a display: pairs of register and value, in their order. Returns how many. fourLanes: pins C and E, else D and F. */
unsigned wuji_redriver_plan(bool four_lanes, bool reversed, uint8_t out[][2]);
enum { REDRIVER_PLAN = 18 };
/* Reads, asks wuji_redriver_known (EPERM: no, nothing is written), writes the plan and reads it back; was: the registers as they were. On an error
 * they are back. wuji_redriver_back() writes them back: 0, or the first error. */
int wuji_redriver_display(bool four_lanes, bool reversed, const uint8_t *accepted, uint8_t was[REDRIVER_REGS]);
int wuji_redriver_back(const uint8_t was[REDRIVER_REGS]);
#ifdef __cplusplus
}
#endif
#endif
