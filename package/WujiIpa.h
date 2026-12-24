/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Between WujiIpa.c and WujiMpss.c. The IPA is set up by a machine that never waits: whoever drives it calls wuji_ipa_advance() again
 * while it says EINPROGRESS: kern.wuji_ipa, without a modem, or the modem's watch() (kern.wuji_mpss=4 and up). */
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
/* From here on the caller has a modem running: a group waits only until its "next:" line is on the disk, pause_ms at most. */
void wuji_ipa_with_modem(void);
/* The modem is about to be told that it may use the IPA: the microcontroller, once it has started it, may do with the marker what it
 * likes. Not before: "loaded" may be a word from before this start, and a marker gone is a fault. */
void wuji_ipa_let_go(void);
/* 0, or EIO: a refused access of the IPA's, or something that was right is no more. Reads only; for every 100 ms or so. */
int wuji_ipa_watch(void);
/* Where the IPA's own memory begins, as its registers count (once IpaRead is reached). */
uint32_t wuji_ipa_offset(void);
/* What the microcontroller says of itself: 1 once it runs. Only after IpaReady. */
uint32_t wuji_ipa_loaded(void);
/* A data session is there (true: before its first packet; the filter tables are told of our endpoints again) or not any more (false: what
 * has been sent may still be read by the IPA, its memory stays). By the caller of wuji_ipa_poll(). */
void wuji_ipa_data(bool on);
/* One bare IP packet to the modem, copied. From any thread, several at once; it neither waits for room nor allocates. 0, ENOBUFS: the
 * ring is full, ENETDOWN, EMSGSIZE. */
int wuji_ipa_transmit(const uint8_t *packet, size_t length);
/* The same, but ENETDOWN when *turns is not `turn` any more once the ring is ours. */
int wuji_ipa_transmit_in(const uint8_t *packet, size_t length, const uint32_t *turns, uint32_t turn);
/* What has come in since, packet by packet, to `packet`: no lock is held, it may transmit; the bytes are the IPA's and only there until
 * it returns. By one caller, every millisecond or so. true: there is room again after an ENOBUFS. */
typedef void wuji_ipa_packet(void *ctx, const uint8_t *packet, uint32_t length);
bool wuji_ipa_poll(wuji_ipa_packet *packet, void *ctx);
/* Reads only: the IPA has taken all that was sent, all that has come in is read, and no command among it is without its answer. By the same caller. */
bool wuji_ipa_idle(void);
/* Reads only: another number once something has come in. */
uint32_t wuji_ipa_came(void);
/* The modem is off: its channels of the GSI, 0 to 8, stopped, all within limit_ms. 0, or the error of the first that did not. */
int wuji_ipa_stop_modem(uint32_t limit_ms);

/* BootLog.c. The log up to here to the disk at once (a round takes under 10 ms), and has it got there? Not linked: plain pauses. */
extern uint32_t boot_log_ask(void) __attribute__((weak_import));
extern int boot_log_landed(uint32_t ticket) __attribute__((weak_import));
static inline uint32_t wuji_log_ask(void) {return &boot_log_ask ? boot_log_ask() : 0;}
static inline bool wuji_log_landed(uint32_t ticket) {return &boot_log_landed && boot_log_landed(ticket);}

/* WujiMpss.c. No modem on this boot, for the IPA's own experiments: 0, EBUSY its checks are running, EPERM it has been started. */
int wuji_mpss_keep_off(void);
/* WujiMpss.c. <base>.mdt and .bNN of the modem's directory checked for [pa, pa + size); with load then init_image, mem_setup and the
 * copy. Not started. */
int wuji_mpss_image(const char *base, uint32_t pas, uint64_t pa, uint64_t size, bool load);
#endif
