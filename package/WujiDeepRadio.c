/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Wi-Fi, Bluetooth and the modem in the deep sleep. So far only: are they off because nobody has started them this boot? */
#include "WujiDeep.h"

static int
radio_rest(uint32_t limit_ms, struct wuji_deep_look *look)
{
	(void)limit_ms;
	look->step = 1;                                 /* Wi-Fi: the domain of PCIe 0 (gcc-kaanapali.c gcc_pcie_0_gdsc) */
	look->value[0] = wuji_deep_gcc(0x6b004) | wuji_deep_gcc(0x6c000);       /* and its PHY's, gcc_pcie_0_phy_gdsc */
	if (look->value[0] & WUJI_DEEP_DOMAIN_ON) return ENOTSUP;
	look->step = 2;                                 /* Bluetooth: its serial engine's clock (WujiBt.cpp kSe5Cbcr) */
	look->value[1] = wuji_deep_gcc(0xa8630);
	if (look->value[1] == ~0u || !(look->value[1] & WUJI_DEEP_BRANCH_OFF)) return ENOTSUP;
	look->step = 3;                                 /* MPSS never ran (qcom_stats.c); wuji Wi-Fi is PCIe0 WCN7860 (step 1), no WPSS host 13 */
	look->value[2] = wuji_deep_firmware(1, 605, &look->value[3]);
	return look->value[2] == WujiDeepNever ? ENXIO : ENOTSUP;
}
/* Neither is reached before rest can say 0. */
static int radio_off(void) {return ENOTSUP;}
static int radio_back(uint32_t limit_ms, struct wuji_deep_look *look) {(void)limit_ms; (void)look; return ENOTSUP;}
const struct wuji_deep_device wuji_deep_radio = {"radio", radio_rest, radio_off, radio_back};
