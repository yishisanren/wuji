/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The audio processor (sound, microphone, sensors) and the touch controller in the deep sleep. So far only: are they off because nobody has started
 * them this boot? */
#include "WujiDeep.h"

static int
sound_rest(uint32_t limit_ms, struct wuji_deep_look *look)
{
	(void)limit_ms;
	look->step = 1;                                 /* touch: its serial engine's clock (gcc-kaanapali.c gcc_qupv3_wrap4_s0_clk) */
	look->value[0] = wuji_deep_gcc(0xa9004);
	if (look->value[0] == ~0u || !(look->value[0] & WUJI_DEEP_BRANCH_OFF)) return ENOTSUP;
	look->step = 2;                                 /* the audio processor's counters (qcom_stats.c). That it sleeps just now is not enough: it has run */
	look->value[1] = wuji_deep_firmware(2, 606, &look->value[2]);
	return look->value[1] == WujiDeepNever ? ENXIO : ENOTSUP;
}
/* Neither is reached before rest can say 0. */
static int sound_off(void) {return ENOTSUP;}
static int sound_back(uint32_t limit_ms, struct wuji_deep_look *look) {(void)limit_ms; (void)look; return ENOTSUP;}
const struct wuji_deep_device wuji_deep_sound = {"sound", sound_rest, sound_off, sound_back};
