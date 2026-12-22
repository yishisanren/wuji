// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji USB (WujiUsbBank.cpp): the apps-SMMU context bank the boot loader's stream match for the USB controller (0x40) selects, from
// pass-through to the identity map and back.
#ifndef WUJI_USB_BANK_H
#define WUJI_USB_BANK_H
#include <stdint.h>

struct UsbBankRoute {uint32_t slot, bank, smr, s2cr;};
struct UsbBank {
    UsbBankRoute route;
    uint32_t pages, cb, asid;
    uint32_t saved[11];             // bankAt's registers as they were found
    uint32_t oldFsr, fsr, far[2];   // the fault status before we came and after our turn, the address of the latter
    uint32_t at, seen, wanted;      // the register that did not read back right
};
// Clean: the bank is as it was found (or was never written), the controller may have it back. Held: it is not known to be; the page table
// has to stay and nobody may use the bank or the controller again.
enum UsbBankResult {UsbBankOk = 0, UsbBankClean = 1, UsbBankHeld = -1};

// smmu: the APPS SMMU's registers, 1 MiB, mapped for good. expected: the route it has to be, or null. idle: asked under the SMMU lock,
// before each first write: whether the controller is clocked and halted. dry: reads and checks only. May block, does not sleep long.
UsbBankResult wuji_usb_bank_on(volatile uint32_t *smmu, const UsbBankRoute *expected, bool (*idle)(void), bool dry);
UsbBankResult wuji_usb_bank_off(bool (*idle)(void));
const UsbBank &wuji_usb_bank(void);     // for the log, and for who reads the bank's status while it is on
#endif
