/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* For the deep sleep (WujiDeep.cpp): the apps RSC to itself for a while, and what this kernel has last voted for. Not in Sm8850Rpmh.h, which the Wi-Fi
 * component is built with. */
#ifndef SM8850_RPMH_SLEEP_H
#define SM8850_RPMH_SLEEP_H
#include <stdint.h>
#include "../QcomRpmh.h"
#ifdef __cplusplus
extern "C" {
#endif
#define WUJI_RPMH_SEEN 64u
struct wuji_rpmh_seen {uint32_t address, value;};
struct wuji_rpmh_sleep {
	volatile uint32_t *rsc;                 /* DRV 2's registers, mapped for good */
	uint32_t tcs_block, sets, commands;     /* from rsc on, bytes; command sets, and commands in each, as the RSC says */
	QcomRscLayout layout;
	uint32_t count;
	struct wuji_rpmh_seen seen[WUJI_RPMH_SEEN];     /* the value of each address' last request that is known to be done */
};
/* 0: no other request goes out until the release (they answer EBUSY); thread context. EBUSY: somebody else has it, or a request of this boot never came to
 * its end; ENOSPC: more addresses than there is room for, so what is seen is not all; ENODEV, ENOMEM as in Sm8850Rpmh.h. */
int wuji_rpmh_sleep_claim(struct wuji_rpmh_sleep *out);
void wuji_rpmh_sleep_release(void);
#ifdef __cplusplus
}
#endif
#endif
