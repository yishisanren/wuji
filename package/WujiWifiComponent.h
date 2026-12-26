/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* What the kernel uses of the Wi-Fi: the module Ath12kWifi (nw_*, GPL-2.0-only and others) and the board's side of it, WujiWifi.c (wuji_wifi_*,
 * GPL-2.0-only). On macOS both are the component wuji.component.wifi (WujiComponent.h), on iPadOS part of the kernel. What they use of ours is
 * wuji_wifi_board_flags, the SMMU's and the RPMh's functions and WujiMemory.h.
 * nw_abi.h, nw_control_endpoint.h and nw_control.h are the module's own (github.com/UniXNU/Ath12kWifi, with our patches/Ath12kWifi), used as they are;
 * they name no licence. */
#ifndef WUJI_WIFI_COMPONENT_H
#define WUJI_WIFI_COMPONENT_H
#include "nw_abi.h"
#include "nw_control_endpoint.h"
#include "ArmSmmu4KStreams.h"
#include "Sm8850Platform/Sm8850GeniUart.h"
#include "Sm8850Platform/Sm8850Rpmh.h"
#include "WujiMemory.h"
#include "WujiWcnPower.h"
#include "WujiWifi.h"
#include "WujiComponent.h"
#define WUJI_WIFI_STRUCTURES(S) S(struct lx_platform) S(struct nw_board) S(struct nw_wifi_stats) S(struct nw_buffer_stats) S(struct nw_bss_info) \
    S(struct nw_wifi_status) S(struct nw_wifi_events) S(struct nw_wifi_awdl_status) S(struct nw_wifi_awdl_action_meta) S(struct nw_wifi_awdl_events) \
    S(struct nw_control_transport) S(struct nw_control_stats) S(struct wuji_wifi_ep) S(struct wuji_wifi_arena) S(ArmSmmu4KIo) S(ArmSmmu4KRange) \
    S(ArmSmmu4KConfig) S(ArmSmmu4KResult) S(ArmSmmu4KContextConfig) S(ArmSmmu4KProgramResult) S(ArmSmmu4KStream) S(ArmSmmu4KStreamState) \
    S(ArmSmmu4KStreamResult) S(QcomRpmhResource)
#define WUJI_WIFI_FUNCTIONS(F) \
    F(void, nw_wifi_buffer_stats_get, (struct nw_buffer_stats *out), (out), ) \
    F(void, nw_wifi_buffer_pool_trim, (void), (), ) \
    F(void, nw_wifi_set_events, (const struct nw_wifi_events *ev), (ev), ) \
    F(unsigned, nw_wifi_tx_room, (void), (), 0) \
    F(void, nw_wifi_set_tx_room, (void (*cb)(void)), (cb), ) \
    F(int, nw_wifi_scan, (const uint8_t *ssid, size_t len), (ssid, len), -1) \
    F(int, nw_wifi_scan_frequencies, (const uint8_t *ssid, size_t len, const uint32_t *mhz, size_t count), (ssid, len, mhz, count), -1) \
    F(int, nw_wifi_bss_count, (void), (), 0) \
    F(int, nw_wifi_bss_get, (int i, struct nw_bss_info *out), (i, out), -1) \
    F(int, nw_wifi_connect, (const uint8_t *ssid, size_t len, const uint8_t *bssid, const char *pass, size_t plen), \
        (ssid, len, bssid, pass, plen), -1) \
    F(void, nw_wifi_disconnect, (void), (), ) \
    F(int, nw_wifi_teardown_pending, (void), (), 0) \
    F(void, nw_wifi_power, (int enabled), (enabled), ) \
    F(int, nw_wifi_tx_packet_ex, (void *context, size_t length, nw_packet_reader reader, void (*release)(void *), uint32_t csum_flags, \
        int *wake_needed), \
        (context, length, reader, release, csum_flags, wake_needed), -1) \
    F(void, nw_wifi_status_get, (struct nw_wifi_status *st), (st), ) \
    F(void, nw_wifi_tx_reasons, (char *text, int size), (text, size), ) \
    F(void, nw_wifi_link_state, (char *text, int size), (text, size), ) \
    F(int, nw_wifi_start, (const struct lx_platform *p, const struct nw_board *b), (p, b), -1) \
    F(void, nw_wifi_set_platform, (const struct lx_platform *p), (p), ) \
    F(int, nw_wifi_step, (void), (), 0) \
    F(void, nw_wifi_irq_mode, (int delivered), (delivered), ) \
    F(void, nw_wifi_irq_pending, (uint32_t vectors), (vectors), ) \
    F(void, nw_wifi_poll, (void), (), ) \
    F(unsigned, nw_wifi_wait_ms, (unsigned maximum), (maximum), maximum) \
    F(void, nw_wifi_awdl_set_events, (const struct nw_wifi_awdl_events *ev), (ev), ) \
    F(int, nw_wifi_awdl_configure, (int enable, uint32_t oper_mode, const uint8_t *mac_override), (enable, oper_mode, mac_override), -1) \
    F(int, nw_wifi_awdl_tx, (const uint8_t *eth, size_t len), (eth, len), -1) \
    F(void, nw_wifi_awdl_status_get, (struct nw_wifi_awdl_status *out), (out), ) \
    F(int, nw_wifi_awdl_set_chanseq, (const uint16_t *freqs_mhz, size_t count), (freqs_mhz, count), -1) \
    F(void, nw_wifi_awdl_sleep_quiesce, (void), (), ) \
    F(int, nw_wifi_awdl_tx_action, (const uint8_t *dst_mac, uint32_t freq_mhz, const uint8_t *action_body, size_t len), \
        (dst_mac, freq_mhz, action_body, len), -1) \
    F(int, nw_wifi_awdl_set_service_tlvs, (const uint8_t *tlvs, size_t len), (tlvs, len), -1) \
    F(int, nw_wifi_control_transport_set, (const struct nw_control_transport *transport), (transport), NW_CONTROL_NOT_READY) \
    F(int, nw_wifi_control_attach, (uint64_t *session), (session), NW_CONTROL_NOT_READY) \
    F(void, nw_wifi_control_detach, (uint64_t session), (session), ) \
    F(int, nw_wifi_control_receive, (uint64_t session, size_t length, int (*reader)(void *, void *, size_t), void *context), \
        (session, length, reader, context), NW_CONTROL_NOT_READY) \
    F(void, nw_wifi_control_writable, (uint64_t session), (session), ) \
    F(void, nw_wifi_control_stats_get, (struct nw_control_stats *stats), (stats), ) \
    F(int, nw_wifi_park_mgmt, (void), (), 0) \
    F(int, nw_wifi_park_busy, (char *b, int n), (b, n), -1) \
    F(int, nw_wifi_awdl_busy, (void), (), -1) \
    F(int, nw_wifi_park, (char *b, int n, int awdl), (b, n, awdl), -1) \
    F(int, nw_wifi_park_still, (char *b, int n), (b, n), -1) \
    F(int, nw_wifi_unpark, (char *b, int n), (b, n), -1) \
    F(size_t, nw_wifi_awdl_diag_text, (char *out, size_t cap), (out, cap), 0) \
    F(void, nw_wifi_awdl_admin, (int up), (up), ) \
    F(int, nw_awdl_diag_try, (int set, int value), (set, value), -1) \
    F(void, nw_wifi_awdl_country_get, (char cc[2]), (cc), ) \
    F(int, nw_ath12k_power_save, (uint32_t how), (how), 0) \
    F(uint32_t, wuji_wifi_held, (void), (), 0) \
    F(int, nw_awdl_diag_rxcfg, (int set, int value), (set, value), -1) \
    F(void, wuji_wifi_reserve_early, (void), (), ) \
    F(int, wuji_wifi_board_link, (void), (), ENOTSUP) \
    F(int, wuji_wifi_board_endpoint, (struct wuji_wifi_ep *ep), (ep), ENOTSUP) \
    F(int, wuji_wifi_board_dma, (unsigned mib, struct wuji_wifi_arena *arena), (mib, arena), ENOTSUP) \
    F(int, wuji_wifi_board_master, (int on), (on), ENOTSUP) \
    F(int, wuji_wifi_board_cfg_read, (int off, int size, uint32_t *v), (off, size, v), ENOTSUP) \
    F(int, wuji_wifi_board_cfg_write, (int off, int size, uint32_t v), (off, size, v), ENOTSUP) \
    F(int, wuji_wifi_board_msi_lines, (uint32_t pending[31], uint32_t *enabled, uint32_t parf[2]), (pending, enabled, parf), ENOTSUP) \
    F(int, wuji_wifi_board_health, (void), (), ENOTSUP) \
    F(int, wuji_wifi_board_recheck, (int again), (again), ENOTSUP) \
    F(uint32_t, wuji_wifi_board_command, (void), (), ~0u) \
    F(int, wuji_wifi_board_decodes, (void), (), 0) \
    F(int, wuji_wifi_board_isolate, (void), (), ENOTSUP) \
    F(int, wuji_wifi_board_l1, (int on), (on), ENOTSUP) \
    F(int, wuji_wifi_board_fault, (uint32_t out[10]), (out), 0) \
    F(void, wuji_wifi_board_done, (int err), (err), ) \
    F(void, wuji_wifi_counts, (struct nw_wifi_stats *stats, uint64_t where[4]), (stats, where), )
WUJI_WIFI_FUNCTIONS(WUJI_DECLARE)   /* the headers have most of these too: the compiler compares */
WUJI_TABLE(wifi, WUJI_WIFI_FUNCTIONS, WUJI_WIFI_STRUCTURES);
#endif
