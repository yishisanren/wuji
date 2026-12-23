// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji USB host mode, the part that is Apple's driver (WujiXhciHost.cpp, macOS): for kern.wuji_usbhost (WujiUsb.cpp), whose one thread
// makes every call below.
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

// After a load that was good, with the controller in the host role and its stream translated: AppleUSBXHCI started on it. 0, or the step that
// failed, negative; then nothing of it comes to the controller any more, and wuji_xhci_leave has nothing to do.
int wuji_xhci_enter(void);
// The driver stopped, and cut off from the controller and its interrupt, which may be reset and lose its translation then. Always so, after 25 s
// at most; what somebody still keeps of the driver is only memory. 15 of the 25 s are terminate's own patience.
void wuji_xhci_leave(void);
// How many drivers somebody still keeps; one that is let go later goes by itself. ready: whether there may be another one, that is not too many
// are left and none that never stopped. Any thread.
uint32_t wuji_xhci_left(void);
bool wuji_xhci_ready(void);
// A device that has come since the last call gets its power state; from time to time while it runs.
void wuji_xhci_power(void);
// devices, hid: with those behind hubs. ports: made, of how many.
struct WujiXhciState {uint32_t interrupts, polls, power, made, ports, devices, hid, disks;};
void wuji_xhci_state(WujiXhciState &state);
#endif
