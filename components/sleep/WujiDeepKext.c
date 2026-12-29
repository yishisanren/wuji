/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* wuji.component.sleep: this file, WujiDeep.cpp and the devices' WujiDeep*.c and .cpp (WujiDeepComponent.h). */
#include "WujiKernel.h"
#include "WujiDeepComponent.h"
#include "WujiKext.h"
extern const uint64_t wuji_deep_tag;
const uint64_t wuji_deep_tag = WUJI_DEEP_INTERFACE;             /* what kern.wuji_deep shows */
WUJI_COMPONENT_SIDE(deep, WUJI_DEEP_INTERFACE, WUJI_DEEP_FUNCTIONS, WUJI_DEEP_STRUCTURES);
WUJI_KEXT("wuji.component.sleep", "1.0", wuji_deep_register(&table));
