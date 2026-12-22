/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The two USB-C ports as the SOCCP tells of them (WujiPmicGlink.cpp, macOS builds): what is in each, and the display's plug. Port 0 is the
 * middle port on the long side (UCSI connector 1, the only one whose lanes reach the DisplayPort controller), port 1 the tail port. */
#ifndef WUJI_PMIC_GLINK_H
#define WUJI_PMIC_GLINK_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "ShengAdsp.h"
#ifdef __cplusplus
extern "C" {
#endif

struct wuji_typec {
    uint32_t generation;    /* another one: read again since, or changed */
    uint32_t status, rdo;   /* UCSI GET_CONNECTOR_STATUS, words 0 and 1 */
    bool connected;
    uint8_t partner;        /* UCSI: 1 DFP (a computer, a charger), 2 UFP (a device), 3 powered cable, 4 that with a UFP, 5 debug, 6 audio */
    uint8_t mode;           /* UCSI: 1 default current, 2 BC 1.2, 3 PD, 4 1.5 A, 5 3 A */
    bool pd, power_source;  /* we feed the port */
    bool role_known, host;  /* the partner is a UFP: we are the host */
};
/* 0, EINVAL no such port, ENODATA: not read (kern.wuji_typec=2), failed, or changed since. Any thread, not an interrupt. */
int wuji_typec_state(unsigned port, struct wuji_typec *out);

struct wuji_dp_link {
    uint32_t generation;    /* another one: something of the below has changed, or an HPD interrupt came */
    uint32_t interrupts;    /* HPD interrupts seen */
    uint8_t orientation;    /* 0 normal, 1 reversed */
    uint8_t pins;           /* 0 nothing plugged, 1 to 6: pin assignment A to F */
    uint8_t lanes;          /* 4 for C and E, 2 for the others, 0 */
    uint8_t mux;
    bool hpd;
};
/* 0, ENODATA: no notice about a display since listening began (kern.wuji_dp=1), or the port has gone to something else since. */
int wuji_dp_link(struct wuji_dp_link *out);

/* WujiBattery.cpp, which owns the channel. Values as the battery manager has them; valid: bit n for the nth value. */
struct wuji_power {uint32_t asked, cycle, valid; int32_t mv, ma, online, status, usb_type, usb_mv, usb_ma;};
void wuji_battery_ask(uint32_t number);             /* a whole new cycle; the reading after it has asked >= number */
void wuji_pmic_power(const struct wuji_power *);
void wuji_pmic_start(void);                         /* before the channel is asked for */
void wuji_pmic_channel(ShengAdspChannel *);
void wuji_pmic_state(int up);                       /* these three on the SOCCP's thread */
bool wuji_pmic_receive(const uint8_t *data, uint32_t length);   /* true: not the battery's */
void wuji_pmic_sent(void *context, uint32_t ticket, int result);

/* BootDiagExport.c: kern.wuji_typec, kern.wuji_dp. The commands wait for what they started; errno. */
int wuji_typec_command(int value);
int wuji_dp_command(int value);
size_t wuji_typec_text(char *text, size_t room);    /* bytes with the final 0 */
size_t wuji_dp_text(char *text, size_t room);

/* WujiDisplayStandby.cpp: true: the panel is on and is not turned off for the next second. false as argument: it may be again. */
bool wuji_display_hold(bool hold);
#ifdef __cplusplus
}
#endif
#endif
