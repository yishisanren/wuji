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
    uint32_t saved[11], on[11];     // bankAt's registers as they were found, and as they read under the identity map
    uint32_t oldFsr, oldFar[2], fsr, far[2];    // fault status and address before our first write, and after our turn
    uint32_t at, seen, wanted;      // the register that was not as it has to be
};
// FSR bits that say that something went wrong. The rest is the table format: 0x400 on the tablet with nothing wrong.
#define USB_BANK_FAULT 0xc00001feu
// Clean: the bank is as it was found (or was never written), the controller may have it back. Held: it is not known to be; the page table
// has to stay and nobody may use the bank or the controller again: no register of the bank is written from then on.
enum UsbBankResult {UsbBankOk = 0, UsbBankClean = 1, UsbBankHeld = -1};

// smmu: the APPS SMMU's registers, 1 MiB, mapped for good. expected: the route it has to be, or null. idle: asked under the SMMU lock,
// before each first write: whether the controller is clocked and halted. dry: reads and checks only. May block, does not sleep long.
// Ok only with the stream, its bank and that bank's registers as the first call that was Ok found them, and no fault waiting in it.
// off looks at all of that again before its first write; anything changed: Held.
UsbBankResult wuji_usb_bank_on(volatile uint32_t *smmu, const UsbBankRoute *expected, bool (*idle)(void), bool dry);
UsbBankResult wuji_usb_bank_off(bool (*idle)(void));
const UsbBank &wuji_usb_bank(void);     // for the log, and for who reads the bank's status while it is on
#endif
