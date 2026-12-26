/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* wuji.component.video: this file and the decoder's six (WujiVideoComponent.h). */
#include "WujiVideoComponent.h"
#include "WujiKext.h"
WUJI_COMPONENT_SIDE(video, WUJI_VIDEO_INTERFACE, WUJI_VIDEO_FUNCTIONS, WUJI_VIDEO_STRUCTURES);
WUJI_KEXT("wuji.component.video", "1.0", wuji_video_register(&table));
