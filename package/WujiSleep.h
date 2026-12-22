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
int wuji_sleep_command(const char *text);           /* "N" or "ok ROUND"; only asks, never waits for the sleep */
int wuji_sleep_text(char *text, size_t size, size_t *length);
#define WUJI_SLEEP_TEXT 2048u
#ifdef __cplusplus
}
#endif
#endif
