/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Inside wuji.component.sleep: what a device has to be able to do before the votes that keep it alive may go, and what WujiDeep.cpp has for its
 * drivers. Nobody outside the component includes this. */
#ifndef WUJI_DEEP_H
#define WUJI_DEEP_H
#ifdef WUJI_DEEP_HOST_TEST
#include "fake-deep.h"
#else
#ifdef __cplusplus
extern "C" {
#endif
#include "WujiKernel.h"
#ifdef __cplusplus
}
#endif
#endif
#ifndef ENXIO
enum {ENOENT = 2, ENXIO = 6};              /* WujiKernel.h has only those that somebody needed */
#endif
#ifdef __cplusplus
extern "C" {
#endif
/* Where it stopped and what it read there; step 0: not begun. rc is what the function answered. */
struct wuji_deep_look {int32_t rc; uint32_t step; uint32_t value[4];};
/* rest  the sleep's thread, after WujiSleep.cpp has stopped the driver: 0 it has no power any more, and the hardware says so; ENXIO nobody has started it
 *       this boot, and the hardware says that it is off; ENOTSUP it is on and cannot be put to rest, or nobody can tell. Anything but the first two
 *       refuses depth 4, and what rest had done is undone again;
 *       EIO: it could not be, and then nothing goes on any more: a reset, without the disk
 * off   the last core, interrupts off, right before the votes: 0 it still is. No lock, no log, no wait, only what surely has power, 50 us at most
 * back  the power manager's thread, only if rest said 0, before the disk goes on and before any driver does: no file, no program, no thread that waits for
 *       its driver's wake can be waited for. 0 the driver can use it; in limit_ms it has an answer. Anything else: the same reset */
struct wuji_deep_device {
    const char *name;                       /* 8 characters at most */
    int (*rest)(uint32_t limit_ms, struct wuji_deep_look *look);
    int (*off)(void);
    int (*back)(uint32_t limit_ms, struct wuji_deep_look *look);
};
extern const struct wuji_deep_device wuji_deep_gpu, wuji_deep_radio, wuji_deep_sound, wuji_deep_display, wuji_deep_usb, wuji_deep_media, wuji_deep_soccp;

/* A register of the global clock controller (0x100000), which always answers; ~0 if it could not be mapped. A clock's branch says in bit 31 that it is
 * off, a power domain's control register that it is on. */
uint32_t wuji_deep_gcc(uint32_t at);
enum {WUJI_DEEP_BRANCH_OFF = 1u << 31, WUJI_DEEP_DOMAIN_ON = 1u << 31};
/* What a remote processor's firmware counts of its own sleep, in shared memory (Linux qcom_stats.c). */
enum wuji_deep_firmware {WujiDeepNever, WujiDeepAsleep, WujiDeepRuns, WujiDeepUnknown};
enum wuji_deep_firmware wuji_deep_firmware(uint16_t host, uint16_t item, uint32_t *count);
#ifdef __cplusplus
}
#endif
#endif
