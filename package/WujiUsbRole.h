// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji USB: which of the two Type-C ports asks for the host role, from what WujiPmicGlink.h knows of them. No register, no time of its own:
// WujiUsb.cpp asks, the host tests too. After hostGateStep of the OPPO Pad Mini port's Opd2515UsbProto.h, for two ports.
// Port 0 is the middle one, port 1 the tail one. A device in either wins over a computer in the other: who plugs a stick in wants to use it.
#ifndef WUJI_USB_ROLE_H
#define WUJI_USB_ROLE_H
#include <stdint.h>

constexpr uint64_t kUsbRoleSettle = 300;    // ms a port has to stay the same

struct UsbRolePort {
    bool seen, device;      // the last reading, and the settled one
    bool failed;            // its device was tried and is not tried again before it is unplugged
    uint64_t since;         // of the last reading's first
};
struct UsbRole {UsbRolePort port[2];};

// UCSI's partner type: 2 a device, 4 a device behind a powered cable. Which side feeds the other does not matter: a dock with its own supply
// is a device like a stick. 1 is a computer or a charger.
constexpr bool usbRoleDevice(bool connected, uint8_t partner) {return connected && (partner == 2 || partner == 4);}

// seen: 1 a device, 0 none, -1 not known at the moment: what was settled stays.
inline void usbRoleSee(UsbRole &r, unsigned port, int seen, uint64_t now) {
    UsbRolePort &p = r.port[port];
    if (seen < 0) return;
    if (p.seen != (seen != 0)) {p.seen = seen != 0; p.since = now;}
    if (p.device == p.seen || now - p.since < kUsbRoleSettle) return;
    p.device = p.seen;
    if (!p.device) p.failed = false;
}
// The port to be host on, or -1: serial. Two devices: the middle port.
inline int usbRoleWants(const UsbRole &r) {
    for (int port = 0; port < 2; port++) if (r.port[port].device && !r.port[port].failed) return port;
    return -1;
}
inline void usbRoleFailed(UsbRole &r, unsigned port) {r.port[port].failed = true;}
#endif
