// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji USB host mode, the class only (WujiXhciHost.cpp, macOS): for kern.wuji_usbhost "load" (WujiUsb.cpp).
#ifndef WUJI_XHCI_HOST_H
#define WUJI_XHCI_HOST_H
#include <stdint.h>
// kext: OSKextLoadKextWithIdentifier's result. existed, exists: whether the kernel knew the class AppleUSBXHCI before and after the load,
// whatever kext says.
// registered: 1 our subclass is there, 0 not tried, negative: -1 no preModLoad, -2 postModLoad refused (postmod), -3 not found afterwards.
struct WujiXhciLoad {bool existed, exists; int32_t kext, registered, postmod;};
// Loads the kext and registers the subclass, once a boot. No provider, no power management, no register. True: the load returned success
// and both classes are there.
bool wuji_xhci_load(WujiXhciLoad &result);
#endif
