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
int wuji_sleep_command(const char *text);           /* "N", "ok ROUND NUMBER", "hang" or "key N"; only asks, never waits for the sleep */
int wuji_sleep_text(char *text, size_t size, size_t *length);
#define WUJI_SLEEP_TEXT 3072u
/* Not 0 from the moment a round is asked for until it is over: nothing that the sleep does not stop may begin meanwhile. A driver looks with
 * its own lock held and answers EBUSY; WujiSleep.cpp sets it first and then asks each driver, under that lock, whether it is busy. */
extern volatile uint32_t wuji_sleep_hold;           /* BootDiagExport.c */
#ifdef __cplusplus
/* The power key, macOS only. ButtonProbe.cpp's thread asks the first three; WujiSleep.cpp the others, of the key's interrupt. */
bool wuji_sleep_key_on(void);                       /* a short press sleeps the machine */
int wuji_sleep_key(void);
int wuji_sleep_key_down(void);                      /* 1: a round is on its way, 2: one waits for the computer's "ok", 0: neither */
#define WUJI_KEY_INTID 778u                         /* PDC pin 1: the SPMI arbiter's interrupt (SPI 746) */
extern volatile int32_t wuji_key_state;             /* 1: ready; 0: not yet, or not asked for; below: the step that failed */
int wuji_key_news(bool clear);                      /* 0: up, and not pressed since it was last cleared; 1: down, or pressed; -errno. Any thread */
void wuji_key_drop(void);                           /* the computer was first: what a press has asked for is off */
bool wuji_key_wakes(void);                          /* the boot core, interrupts off: the key is the one that raised the line */
#endif
static inline int wuji_sleep_holds(void) {return __atomic_load_n(&wuji_sleep_hold, __ATOMIC_SEQ_CST) != 0;}
#ifdef __cplusplus
}
#endif
#endif
