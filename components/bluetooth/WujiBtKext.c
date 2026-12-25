// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji.component.bluetooth: this file and QcaBluetooth's qbt_core.c, qbt_linux.c and btqca.c, unchanged (WujiBtComponent.h).
#include "WujiBtComponent.h"
#include "WujiKext.h"
WUJI_COMPONENT_SIDE(bt, WUJI_BT_INTERFACE, WUJI_BT_FUNCTIONS, WUJI_BT_STRUCTURES);
WUJI_KEXT("wuji.component.bluetooth", "1.0", wuji_bt_register(&table));
