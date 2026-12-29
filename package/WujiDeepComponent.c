/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* macOS: the deep sleep's functions in the kernel, through the component's table. */
#include <string.h>
#include <sys/errno.h>
#include "WujiLog.h"
#include "WujiDeepComponent.h"
WUJI_KERNEL_SIDE(deep, WUJI_DEEP_INTERFACE, WUJI_DEEP_FUNCTIONS, WUJI_DEEP_STRUCTURES)
