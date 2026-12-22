/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Between WujiIpa.c and WujiMpss.c. The IPA is set up by a machine that never waits: whoever drives it calls wuji_ipa_advance() again
 * while it says EINPROGRESS. Today that is kern.wuji_ipa, without a modem; the modem's watch() is to be next. */
#ifndef WUJI_IPA_H
#define WUJI_IPA_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

enum ipa_stage {
	IpaRead,                /* the votes; its registers and the GSI's status read */
	IpaMapped,              /* the firmware's files looked at; its streams in the SMMU */
	IpaStarted,             /* the GSI runs its firmware */
	IpaReady,               /* tables, channels, endpoints: "ipa" may be answered */
};
/* One look, and at most one group of accesses: a few ms; 150 ms for the firmware's copy (WujiMpss.c's own pauses), 200 ms when the
 * hardware does not answer. pause_ms is how long each
 * group's "next:" line has to get to the disk before the group. 0 the stage is reached, EINPROGRESS, or the error it stopped at for
 * good. One caller at a time. */
int wuji_ipa_advance(enum ipa_stage to, uint32_t pause_ms);
/* 0, or EIO: a refused access of the IPA's, or something that was right is no more. Reads only; for every 100 ms or so. */
int wuji_ipa_watch(void);

/* WujiMpss.c. No modem on this boot, for the IPA's own experiments: 0, EBUSY its checks are running, EPERM it has been started. */
int wuji_mpss_keep_off(void);
/* WujiMpss.c. <base>.mdt and .bNN of the modem's directory checked for [pa, pa + size); with load then init_image, mem_setup and the
 * copy. Not started. */
int wuji_mpss_image(const char *base, uint32_t pas, uint64_t pa, uint64_t size, bool load);
#endif
