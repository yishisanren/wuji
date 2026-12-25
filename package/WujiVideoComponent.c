/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* macOS: the decoder's functions in the kernel, through the component's table. */
#include <string.h>
#include <sys/errno.h>
#include "WujiLog.h"
#include "WujiVideoComponent.h"
WUJI_KERNEL_SIDE(video, WUJI_VIDEO_INTERFACE, WUJI_VIDEO_FUNCTIONS, WUJI_VIDEO_STRUCTURES)
