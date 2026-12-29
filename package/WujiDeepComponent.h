/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* What WujiSleep.cpp and BootDiagExport.c use of the deep sleep, the component wuji.component.sleep (WujiDeep.cpp and the files beside it). The timed
 * sleep of WujiSleep.cpp stays the owner of a round: it asks here at fixed places, and without the component every question says ENOTSUP. */
#ifndef WUJI_DEEP_COMPONENT_H
#define WUJI_DEEP_COMPONENT_H
#include <stddef.h>
#include "WujiComponent.h"
#include "WujiDeepGpuPort.h"
/* kern.wuji_deep="DEPTH SECONDS [timer|rtc] [DEVICE]". backup: seconds more until the timer ends a wait that the clock alarm should have ended. device:
 * only this one (from 1) loses its power as well, to try its way back before depth 4 takes them all; 0: what the depth says. */
struct wuji_deep_ask {uint32_t depth, seconds, by_alarm, backup, device;};
/* How a round ended. Awake: everything is back. Confirmed: the computer has said ok as well. */
enum wuji_deep_end {WujiDeepCancelled, WujiDeepAwake, WujiDeepFailed, WujiDeepConfirmed};
/* reason and intid: ArmCpu's; key: the power key was pressed. */
struct wuji_deep_wake {uint32_t reason, intid, key;};
#define WUJI_DEEP_STRUCTURES(S) S(struct wuji_deep_ask) S(struct wuji_deep_wake) S(struct wuji_gpu_view_v2) S(struct wuji_gpu_resume_v2)
/* In the order of a round. Threads: parse, begin, rest, last, back, end, text. The boot core alone, interrupts off, no lock, no log, nothing without a
 * bound: enter, wait, alarm, leave.
 *   begin  refused: an errno of admission's, only to be told; else what can be read beforehand. Its errno refuses the round
 *   rest   after all of WujiSleep's parts have stopped: the devices lose their power (depth 4, or the one that was asked for)
 *   last   after the disk is quiet: the clock alarm, the votes
 *   enter  0, or an errno and all is as it was before
 *   wait   one PSCI entry: its answer
 *   leave  0: it slept and the storage is back; else the entry was refused, and all is as it was. A lost storage never returns: the tablet resets
 *   back   on the thread of last, before the disk goes on, and before the drivers start. Also for a round that got no further than begin, on the
 *          worker's. Not 0: the caller resets the tablet, without the disk */
#define WUJI_DEEP_FUNCTIONS(F) \
    F(int, wuji_deep_parse, (const char *text, struct wuji_deep_ask *ask), (text, ask), ENOTSUP) \
    F(int, wuji_deep_begin, (const struct wuji_deep_ask *ask, uint32_t round, int refused, const char **why), (ask, round, refused, why), ENOTSUP) \
    F(int, wuji_deep_rest, (uint32_t limit_ms, const char **why), (limit_ms, why), ENOTSUP) \
    F(int, wuji_deep_last, (const char **why), (why), ENOTSUP) \
    F(int, wuji_deep_enter, (void), (), ENOTSUP) \
    F(int32_t, wuji_deep_wait, (void), (), -1) \
    F(bool, wuji_deep_alarm, (void), (), false) \
    F(int, wuji_deep_leave, (void), (), ENOTSUP) \
    F(int, wuji_deep_back, (uint32_t limit_ms, const char **why), (limit_ms, why), ENOTSUP) \
    F(void, wuji_deep_end, (enum wuji_deep_end how, int error, const char *why, const struct wuji_deep_wake *wake), (how, error, why, wake), ) \
    F(size_t, wuji_deep_text, (char *text, size_t size, bool ready), (text, size, ready), 0)
WUJI_DEEP_FUNCTIONS(WUJI_DECLARE)
WUJI_TABLE(deep, WUJI_DEEP_FUNCTIONS, WUJI_DEEP_STRUCTURES);
#endif
