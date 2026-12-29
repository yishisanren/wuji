/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The rate of the panel's DSI link (WujiDsiLink.c), in Mbit/s per lane: 1160, as the boot loader leaves it, or 1489, the vendor's own. */
#ifndef WUJI_DSI_LINK_H
#define WUJI_DSI_LINK_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* All of it from the standby's thread, with the panel on. rate: every register of the PHY and its PLL is as it is at that rate, the PLL has locked and the
 * link's clocks run from it. 0: neither, and what differs is in the log. Reads only; the first one waits 1.2 s until the log has it on the disk. */
uint32_t wuji_link_rate(void);
/* Whether DSI0 and INTF1 have the link's clocks at all, at whatever rate: the PLL has locked, both roots and the three branches run. false: nobody may
 * touch the two. Once wuji_link_rate has had its first look. */
bool wuji_link_runs(void);
/* With the transfers stopped: DSI0 has nothing on its way and the lanes stand still. */
bool wuji_link_quiet(void);
/* DSI0's error bits that were not there in seen; first: they are, now. */
bool wuji_link_errors(uint32_t seen[5], bool first);
/* To the other rate, a few ms: only when it is quiet, nobody sends the panel a command or reads DSI0 or INTF1, and with a guard set. 0: done.
 * EIO: it did not go and the one from before is back. EFAULT: neither works, the link's clocks may stand still and nothing may touch it until the next
 * boot. ENXIO: it is at neither, nothing was written; but the one from before the last change is always tried, once. */
int wuji_link_switch(uint32_t mbps);
/* For the deep sleep (WujiDeepDisplay.c), once wuji_link_rate has said one of the two and it is quiet. rest: the link's clocks and its PLL off. start: all of
 * it anew at that rate, whatever has become of the PHY and of DISP_CC meanwhile, but for the hardware's own gates, which stay off; DISP_CC's crystal and
 * the bus clock run. false: once more, or it is lost. */
bool wuji_link_rest(void);
bool wuji_link_start(uint32_t mbps);
#ifdef __cplusplus
}
#endif
#endif
