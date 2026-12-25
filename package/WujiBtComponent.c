// SPDX-License-Identifier: BSD-2-Clause-Patent
// macOS: the Bluetooth core's functions in the kernel, through the component's table.
#include <string.h>
#include <sys/errno.h>
#include "WujiLog.h"
#include "WujiBtComponent.h"
WUJI_KERNEL_SIDE(bt, WUJI_BT_INTERFACE, WUJI_BT_FUNCTIONS, WUJI_BT_STRUCTURES)
