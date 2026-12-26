/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Kernel entry points for macOS software AWDL (awdl0). */
#ifndef SHENG_WIFI_AWDL_H
#define SHENG_WIFI_AWDL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void sheng_wifi_awdl_start(const uint8_t primary_mac[6]);
void sheng_wifi_awdl_sleep_quiesce(void);
void sheng_wifi_awdl_radio_power(int on);
enum AwdlPark { AwdlCheck, AwdlFreeze, AwdlThaw, AwdlIsolate };
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
bool wuji_awdl_pair(void);
bool sheng_wifi_awdl_park(enum AwdlPark step);
void sheng_wifi_awdl_prepare(void);
bool sheng_wifi_awdl_switch(bool *power, bool on, void (*drop)(void));
#else
static inline bool wuji_awdl_pair(void) {return false;}
static inline bool sheng_wifi_awdl_park(enum AwdlPark step) {(void)step; return false;}
#endif

#ifdef __cplusplus
}
#endif

#endif /* SHENG_WIFI_AWDL_H */
