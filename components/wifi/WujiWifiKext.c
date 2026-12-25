/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* wuji.component.wifi: this file, package/WujiWifi.c and the module Ath12kWifi (package/WujiWifiComponent.h). */
#include "WujiWifiComponent.h"
#include "WujiKext.h"
WUJI_COMPONENT_SIDE(wifi, WUJI_WIFI_INTERFACE, WUJI_WIFI_FUNCTIONS, WUJI_WIFI_STRUCTURES);
WUJI_KEXT("wuji.component.wifi", "1.0", wuji_wifi_register(&table));
