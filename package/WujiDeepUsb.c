/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The console's USB port in the deep sleep (WujiUsb.cpp, WujiUsbCold.h): its thread switches the controller off and brings it up from cold. The computer
 * sees it go and come again. */
#include "WujiDeep.h"
int wuji_usb_rest(uint32_t limit_ms), wuji_usb_restart(uint32_t limit_ms);     /* WujiUsb.cpp. restart: from both, running and off */
enum {Domain = 0x39004, Master = 0x39018, PhyDomain = 0x50018, Phy3 = 0x39070};
static int isOff(void) {return !(wuji_deep_gcc(Domain) & WUJI_DEEP_DOMAIN_ON) && (wuji_deep_gcc(Master) & WUJI_DEEP_BRANCH_OFF);}
static int rest(uint32_t limit_ms, struct wuji_deep_look *look) {
    const int rc = wuji_usb_rest(limit_ms);
    look->step = 1;
    look->value[0] = wuji_deep_gcc(Domain);
    look->value[1] = wuji_deep_gcc(Master);
    look->value[2] = wuji_deep_gcc(PhyDomain);          /* the USB 3 PHY's and its clock are the display's, and only shown here */
    look->value[3] = wuji_deep_gcc(Phy3);
    return rc == ENXIO ? isOff() ? ENXIO : ENOTSUP : rc ? rc : isOff() ? 0 : EIO;
}
static int off(void) {return isOff() ? 0 : EBUSY;}
static int back(uint32_t limit_ms, struct wuji_deep_look *look) {
    look->step = 10;
    return wuji_usb_restart(limit_ms);
}
const struct wuji_deep_device wuji_deep_usb = {"usb", rest, off, back};
