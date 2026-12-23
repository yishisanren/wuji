/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The whole machine's timed sleep (WujiSleep.cpp); nothing at all without the boot-arg wuji-sleep=1. */
#ifndef WUJI_SLEEP_H
#define WUJI_SLEEP_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void wuji_sleep_probe(void);                        /* LegacyDisplayProbe.cpp, once */
/* kern.wuji_sleep (BootDiagExport.c). */
int wuji_sleep_command(const char *text);           /* "N", "ok ROUND NUMBER" or "hang"; only asks, never waits for the sleep */
int wuji_sleep_text(char *text, size_t size, size_t *length);
#define WUJI_SLEEP_TEXT 3072u
/* Not 0 from the moment a round is asked for until it is over: nothing that the sleep does not stop may begin meanwhile. A driver looks with
 * its own lock held and answers EBUSY; WujiSleep.cpp sets it first and then asks each driver, under that lock, whether it is busy. */
extern volatile uint32_t wuji_sleep_hold;           /* BootDiagExport.c */
static inline int wuji_sleep_holds(void) {return __atomic_load_n(&wuji_sleep_hold, __ATOMIC_SEQ_CST) != 0;}
#ifdef __cplusplus
}
#endif
#endif
