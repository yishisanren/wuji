/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The video core, the cameras and the vision engine in the deep sleep. They share the display's rail, and forget everything with it. That costs nothing:
 * the drivers of the first two switch them off after each use, clocks, PLLs and domains, and begin each time with the first of them (WujiVideoCore.h,
 * WujiCameraIsp.c); the engine has none.
 * So there is only one thing to see to: that nobody uses one now. Their ways to the memory are the global clock controller's, on first and off last; whether
 * they run their own status bits do not say (gcc-kaanapali.c: BRANCH_HALT_SKIP), but whether somebody wants them to is in bit 0. */
#include "WujiDeep.h"
static uint32_t used(void) {                 /* bits 0 and 1: the video core's, 2 and 3: the cameras', 4 and 5: the engine's; without the map: all */
    static const uint32_t ways[] = {0x32018, 0x3202c, 0x26014, 0x26028, 0x9f008, 0x9f01c};
    uint32_t bits = 0;
    for (unsigned i = 0; i < sizeof ways / sizeof *ways; ++i) bits |= (wuji_deep_gcc(ways[i]) & 1u) << i;
    return bits;
}
static int off(void) {return used() ? EBUSY : 0;}
static int rest(uint32_t limit_ms, struct wuji_deep_look *look) {
    (void)limit_ms;
    look->step = 1;
    look->value[0] = used();
    return off();
}
static int back(uint32_t limit_ms, struct wuji_deep_look *look) {(void)limit_ms; (void)look; return 0;}
const struct wuji_deep_device wuji_deep_media = {"media", rest, off, back};
