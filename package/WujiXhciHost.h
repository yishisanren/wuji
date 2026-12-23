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
// failed, negative; then nothing of it is left and wuji_xhci_leave has nothing to do. 1: failed, and something of it is left: as a false below.
int wuji_xhci_enter(void);
// The driver stopped and its last reference gone: only then may the controller be reset or its translation go. False: not in time (4 s, then
// 10), it may still come to the registers, and wuji_xhci_enter refuses from then on.
bool wuji_xhci_leave(void);
// A device that has come since the last call gets its power state; from time to time while it runs.
void wuji_xhci_power(void);
// devices: with those behind hubs. ports: made, of how many.
struct WujiXhciState {uint32_t interrupts, polls, power, made, ports, devices, hid, disks;};
void wuji_xhci_state(WujiXhciState &state);
#endif
