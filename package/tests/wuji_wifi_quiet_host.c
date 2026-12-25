// SPDX-License-Identifier: BSD-2-Clause-Patent
/* Host test of patches/Ath12kWifi 0009, 0017 and src-0006, run by wuji_wifi_quiet_host.sh: what the firmware is told when the screen goes dark, what
 * the "wifi: rx" row says of the group frames, and the supplicant's end while a work item waits (work/t465/tables.md, tables 3 to 5 and 7).
 * Real: the component's own objects, ath12k's descriptor parsing, receive path, key install and channel-list and country work, cfg80211 and
 * mac80211, the control session, the shim's work queues, nw_wifi_step(). Played: the firmware (WMI commands are wrapped), the radio's operations. */
#include DP_RX      /* wifi7/dp_rx.c, for its static functions */
#include "lx_plat.h"
#include "cfg80211/core.h"
#include "ieee80211_i.h"
#include "sta_info.h"
#include "key.h"
#include "wifi7/hal_qcc2072.h"
#include "mac.h"
#include "reg.h"
#include "nw_mainline.h"
#include "nw_wifi.h"
#include "nw_cfg80211_control.h"
#include "nw_control_endpoint.h"
#undef assert
#include <assert.h>
#include <stdio.h>
#include <setjmp.h>
extern int lx_init_cfg80211_init(void), lx_init_ieee80211_init(void);
static u64 ticks; static unsigned delivered, eapol_events; static jmp_buf bug; static bool catch_bug; static char last_bug[160];
static u64 now(void) { return ticks; }
static void sleep_ms(unsigned ms) { ticks += ms; }
static void (*on_poll)(void);
static unsigned polls; static bool as_board;
static void poll(void) { polls++; if (on_poll) on_poll(); if (as_board) nw_wifi_poll(); }   /* WujiWifiProbe.cpp pPoll */
static void halt(void) { if (catch_bug) longjmp(bug, 1); abort(); }
static char rows[2000];
static void log_line(int level, const char *s) { if (!strncmp(s, "wifi: rx", 8)) { size_t n = strlen(rows); snprintf(rows + n, sizeof(rows) - n, "%s\n", s); } if (strstr(s, "bug at")) snprintf(last_bug, sizeof(last_bug), "%s", s); if (level <= 4) fprintf(stderr, "  [%d] %s\n", level, s); }
static void *d_alloc(size_t n, u64 *bus) { void *p = calloc(1, n); *bus = (uintptr_t)p; return p; }
static void d_free(size_t n, void *p, u64 bus) { free(p); }
static int firmware(const char *n, const u8 **b, size_t *l) { return -ENOENT; }
static const struct lx_platform platform = { .now_ms = now, .sleep_ms = sleep_ms, .poll = poll, .halt = halt, .log = log_line, .alloc = malloc, .free = free,
  .dma_alloc = d_alloc, .dma_free = d_free, .fw_get = firmware };
static char seen[400]; static void saw(const char *f, ...) { va_list a; va_start(a, f); size_t n = strlen(seen); vsnprintf(seen + n, sizeof(seen) - n, f, a); va_end(a); }
static int transport_send(void *c, uint64_t o, const void *bytes, size_t n) {
  struct nw_control_view v; assert(!nw_control_decode(bytes, n, &v));
  if (v.header.kind == NW_CONTROL_EVENT && v.header.operation == NW_CONTROL_RX_EAPOL) eapol_events++;
  if (v.header.kind == NW_CONTROL_REPLY) saw("reply %llu; ", (unsigned long long)o);
  return NW_CONTROL_SEND_OK; }
static void wake(void *c) {}

/* one radio, one associated access point */
static struct ath12k_base *ab; static struct ath12k_hw *ah; static struct ath12k *ar; static struct ath12k_dp dp; static struct ath12k_dp_hw dph;
static struct ath12k_hal hal; static struct ath12k_dp_peer dpeer; static struct ath12k_dp_link_peer lpeer; static struct ath12k_vif *ahvif;
static struct ieee80211_hw *hw; static struct net_device *dev; static struct ieee80211_sub_if_data *sdata; static struct sta_info *sta;
static const u8 bssid[6] = {2, 9, 9, 9, 9, 1}, other[6] = {2, 7, 7, 7, 7, 1}, all[6] = {255, 255, 255, 255, 255, 255};
#define PEER 5

/* firmware key slots */
static struct { bool valid; u8 key[16]; } slot[4], pair; static int fail_install; static unsigned installs;
int __wrap_ath12k_wmi_vdev_install_key(struct ath12k *r, struct wmi_vdev_install_key_arg *a) {
  installs++; r->install_key_status = 0;
  if (fail_install) { fail_install--; r->install_key_status = 1; }
  else if (a->key_flags == WMI_KEY_PAIRWISE) { pair.valid = a->key_len != 0; }
  else { slot[a->key_idx].valid = a->key_len != 0; if (a->key_len) memcpy(slot[a->key_idx].key, a->key_data, 16); }
  complete(&r->install_key_done); return 0; }

/* what the router does: its current group key, its index and its packet number */
static struct { u8 key[16]; int idx; u64 pn; } router; static u8 gen; static bool raw_octet, status_as_data_err, eth_when_undecrypted;
/* how the chip hands a frame over: the peer's number in the descriptor and in the ring, the sender and whether that is valid, the decap (-1: Ethernet if decrypted, else raw),
 * a decrypt status and error bits of its own, really encrypted; by the ring, the monitor ring (awdl0) or the ring of the errors, as a frame without a reorder queue or with a bad Michael MIC */
enum { BY_RING, BY_MONITOR, BY_ERROR, BY_MIC }; static const struct chip { u16 desc, ring; const u8 *from; bool no_addr2; int decap, status; u32 err; bool sealed, bent, open; int by; } awake = { PEER, PEER, bssid, .decap = -1, .status = -1 }; static struct chip chip = awake;
int aes_ccm_ae(const u8 *key, size_t key_len, const u8 *nonce, size_t M, const u8 *plain, size_t plain_len, const u8 *aad, size_t aad_len, u8 *crypt, u8 *auth);
/* rx_mpdu_start as the chip writes it, by the numbers of the words in its own header (fw-api/hw/qcc2072/v1/rx_mpdu_info.h), not by the driver's struct */
static void mpdu_start(struct hal_rx_desc_qcc2072 *d, u16 peer, u64 pn, u8 key_octet, u8 tid, u16 seq, u32 valid, u16 length, bool group) {
  __le32 *w = (__le32 *)&d->mpdu_start; assert(sizeof(d->mpdu_start) == 30 * 4);
  w[0] = cpu_to_le32(0x01234567); w[1] = cpu_to_le32(HAL_ENCRYPT_TYPE_CCMP_128 << 2 | 1 << 10 | tid << 15);   /* the rest of w[0], w[2], w[3]: where it would go in the REO */
  w[2] = cpu_to_le32(group ? 0 : 0x89abcd00); w[3] = cpu_to_le32(group ? 0 : 0x4321 << 8); w[4] = cpu_to_le32((u32)pn); w[5] = cpu_to_le32((u32)(pn >> 32) | 0xdead0000u);   /* 48 bits of the 64 */
  w[6] = w[7] = 0; w[8] = cpu_to_le32(valid | 1 << 16 | 1 << 18 | (u32)seq << 20); w[9] = cpu_to_le32(0x00c0ffee); w[10] = cpu_to_le32((u32)peer << 16 | 0x0bad);
  w[11] = cpu_to_le32((group ? 1 : 2) << 2 | 1 << 13 | 0x7e57u << 16); w[12] = cpu_to_le32(key_octet); w[13] = cpu_to_le32(length | group << 15);
}
enum { FC_VALID = 1, ADDR2_VALID = 1 << 3, SEQ_VALID = 1 << 6, ENC_VALID = 1 << 9 };      /* of w[8] */
static void receive(const u8 *da, u16 proto, bool group, u64 pn) {
  const size_t dsz = sizeof(struct hal_rx_desc_qcc2072); size_t n = 14 + 46;
  struct sk_buff *skb = alloc_skb(DP_RX_BUFFER_SIZE + 512, GFP_ATOMIC); skb_reserve(skb, 256);
  struct hal_rx_desc_qcc2072 *d = (void *)skb->data; memset(d, 0, dsz + n);
  u32 status = RX_DESC_DECRYPT_STATUS_CODE_OK, err = 0;
  if (group) {
    if (!slot[router.idx].valid) status = RX_DESC_DECRYPT_STATUS_CODE_KEY_INVALID;           /* no such key in the hardware */
    else if (memcmp(slot[router.idx].key, router.key, 16)) { status = RX_DESC_DECRYPT_STATUS_CODE_DATA_ERR; if (status_as_data_err) err = RX_MSDU_END_INFO13_DECRYPT_ERR; }
  }
  if (chip.status >= 0) status = chip.status; err |= chip.err;
  const int decap = chip.decap >= 0 ? chip.decap : status && !eth_when_undecrypted ? DP_RX_DECAP_TYPE_RAW : DP_RX_DECAP_TYPE_ETHERNET2_DIX; const size_t mpdu = 24 + 8 + 8 + 46 + 8 + 4;
  if (decap == DP_RX_DECAP_TYPE_RAW) n = mpdu; else if (decap == DP_RX_DECAP_TYPE_NATIVE_WIFI) n = 24 + 8 + 46;
  d->msdu_end.info5 = cpu_to_le16(RX_MSDU_END_INFO5_FIRST_MSDU | RX_MSDU_END_INFO5_LAST_MSDU);
  d->msdu_end.info10 = le32_encode_bits(n, RX_MSDU_END_INFO10_MSDU_LENGTH);
  d->msdu_end.info11 = le32_encode_bits(decap, RX_MSDU_END_INFO11_DECAP_FORMAT);
  d->msdu_end.info13 = cpu_to_le32((group ? RX_MSDU_END_INFO13_MCAST_BCAST : 0) | err);
  d->msdu_end.info14 = le32_encode_bits(status, RX_MSDU_END_INFO14_DECRYPT_STATUS_CODE) | cpu_to_le32(RX_MSDU_END_INFO14_MSDU_DONE);
  d->msdu_end.phy_meta_data = cpu_to_le32(36);
  typeof(d->mpdu_start) *m = &d->mpdu_start; const int id = group ? router.idx : 0;
  mpdu_start(d, chip.desc, pn, raw_octet ? 0x20 | id << 6 : id, 0, pn & 0xfff, FC_VALID | SEQ_VALID | ENC_VALID | (chip.no_addr2 ? 0 : ADDR2_VALID), mpdu, group);
  m->frame_ctrl = cpu_to_le16(IEEE80211_FTYPE_DATA | IEEE80211_FCTL_FROMDS | (chip.open ? 0 : IEEE80211_FCTL_PROTECTED));
  memcpy(m->addr1, da, 6); memcpy(m->addr2, chip.from, 6); memcpy(m->addr3, group ? other : bssid, 6);
  struct ethhdr *e = (void *)d->msdu_payload; memcpy(e->h_dest, da, 6); memcpy(e->h_source, group ? other : bssid, 6); e->h_proto = cpu_to_be16(proto);
  if (decap != DP_RX_DECAP_TYPE_ETHERNET2_DIX) {   /* raw: as it came over the air, header, IV, ciphertext, MIC, FCS; native: the header and what was inside */
    struct ieee80211_hdr_3addr *h = (void *)d->msdu_payload; memset(h, 0x5a, n); memset(h, 0, 24); h->frame_control = m->frame_ctrl; memcpy(h->addr1, da, 6); memcpy(h->addr2, chip.from, 6); memcpy(h->addr3, m->addr3, 6);
    u8 *in = (u8 *)(h + 1), llc[8] = {0xaa, 0xaa, 3, 0, 0, 0, proto >> 8, proto};
    if (decap == DP_RX_DECAP_TYPE_RAW && !chip.open) { in[0] = pn; in[1] = pn >> 8; in[2] = 0; in[3] = 0x20 | id << 6; in[4] = pn >> 16; in[5] = pn >> 24; in[6] = pn >> 32; in[7] = pn >> 40; in += 8; }
    if (!status || chip.open) memcpy(in, llc, 8);
    if (proto == ETH_P_PAE) memcpy(in + 8, (u8[]){2, 3, 0, 42}, 4);
    if (chip.sealed) {   /* IEEE 802.11 12.5.3: a data frame without QoS */
      u8 plain[54] = {0}, aad[22], nonce[13] = {0}; memcpy(plain, llc, 8); memcpy(aad, h, 2); memcpy(aad + 2, h->addr1, 18); memset(aad + 20, 0, 2); memcpy(nonce + 1, h->addr2, 6); for (int i = 0; i < 6; i++) nonce[7 + i] = pn >> (40 - 8 * i);
      assert(!aes_ccm_ae(router.key, 16, nonce, 8, plain, 54, aad, 22, in, in + 54)); if (chip.bent) in[20] ^= 1; } }
  else if (proto == ETH_P_PAE) { u8 *p = (u8 *)(e + 1); p[0] = 2; p[1] = 3; p[3] = 42; }
  struct ath12k_skb_rxcb *cb = ATH12K_SKB_RXCB(skb); memset(cb, 0, sizeof(*cb)); cb->is_first_msdu = cb->is_last_msdu = true; cb->peer_id = chip.ring; cb->err_rel_src = chip.by == BY_MIC ? HAL_WBM_REL_SRC_MODULE_RXDMA : HAL_WBM_REL_SRC_MODULE_REO; cb->err_code = chip.by == BY_MIC ? HAL_REO_ENTR_RING_RXDMA_ECODE_TKIP_MIC_ERR : HAL_REO_DEST_RING_ERROR_CODE_DESC_ADDR_ZERO; cb->rx_desc = (void *)d;
  struct ieee80211_rx_status st = {}; struct hal_rx_desc_data info = { .rx_status = &st }; struct sk_buff_head list; __skb_queue_head_init(&list);
  rcu_read_lock();
  if (chip.by == BY_MONITOR) ath12k_wifi7_dp_rx_awdl_reinject(&ar->dp, NULL, skb); else if (chip.by >= BY_ERROR) ath12k_wifi7_dp_rx_wbm_err(&ar->dp, NULL, skb, &list);
  else { assert(!ath12k_wifi7_dp_rx_process_msdu(&ar->dp, skb, &list, &info)); ath12k_dp_rx_deliver_msdu(&ar->dp, NULL, skb, &info); }
  rcu_read_unlock(); lx_pump(); ticks++;
}
static unsigned group_frames(unsigned n) { unsigned was = delivered; while (n--) receive(all, ETH_P_ARP, true, ++router.pn); return delivered - was; }
static unsigned unicast(void) { static u64 pn; unsigned was = delivered; receive(dev->dev_addr, ETH_P_IP, false, ++pn); return delivered - was; }
static unsigned group_key_notice(void) { unsigned was = eapol_events; static u64 pn = 1000; receive(dev->dev_addr, ETH_P_PAE, false, ++pn); for (int i = 0; i < 4; i++) nw_wifi_step(); return eapol_events - was; }
static void rekey_router(int idx) { router.idx = idx; memset(router.key, ++gen, 16); router.pn = 0; }
static u32 cipher = WLAN_CIPHER_SUITE_CCMP;
static int install(bool pairwise, int idx, const u8 *key, u64 rsc) {   /* what NW_CONTROL_SET_KEY ends in */
  u8 seq[6]; for (int i = 0; i < 6; i++) seq[i] = (u8)(rsc >> (8 * i));
  struct key_params p = { .key = key, .key_len = cipher == WLAN_CIPHER_SUITE_TKIP ? 32 : 16, .seq = seq, .seq_len = 6, .cipher = cipher };
  struct cfg80211_registered_device *rdev = wiphy_to_rdev(hw->wiphy); wiphy_lock(hw->wiphy);
  int r = rdev->ops->add_key(hw->wiphy, dev, -1, idx, pairwise, pairwise ? bssid : NULL, &p); wiphy_unlock(hw->wiphy); return r; }
static void removed(int idx) { struct cfg80211_registered_device *rdev = wiphy_to_rdev(hw->wiphy); wiphy_lock(hw->wiphy); assert(!rdev->ops->del_key(hw->wiphy, dev, -1, idx, false, NULL)); wiphy_unlock(hw->wiphy); }
static u32 replays(int idx) { struct ieee80211_key *k = rcu_dereference(sdata->deflink.gtk[idx]); return k ? k->u.ccmp.replays : 0; }

static int count_input(struct net_device *d, struct sk_buff *skb) { delivered++; kfree_skb(skb); return 0; }
static int op_start(struct ieee80211_hw *h) { return 0; }
static void op_stop(struct ieee80211_hw *h, bool s) { /* the four lines of ath12k_mac_stop() that matter here, in their order */
  saw("stop; "); cancel_work_sync(&ar->regd_channel_update_work); cancel_work_sync(&ar->regd_update_work); cancel_work_sync(&ab->rfkill_work); cancel_work_sync(&ab->update_11d_work); }
static int op_add(struct ieee80211_hw *h, struct ieee80211_vif *v) { return 0; }
static void op_remove(struct ieee80211_hw *h, struct ieee80211_vif *v) {}
static void op_tx(struct ieee80211_hw *h, struct ieee80211_tx_control *c, struct sk_buff *skb) { ieee80211_free_txskb(h, skb); }
static int op_rts(struct ieee80211_hw *h, u32 v) { return 0; }
static int op_config(struct ieee80211_hw *h, u32 c) { return 0; }
static void op_filter(struct ieee80211_hw *h, unsigned c, unsigned *t, u64 m) { *t = 0; }
static void op_wake(struct ieee80211_hw *h, struct ieee80211_txq *q) {}
static int op_key(struct ieee80211_hw *h, enum set_key_cmd cmd, struct ieee80211_vif *v, struct ieee80211_sta *s, struct ieee80211_key_conf *k) {
  if (s) { pair.valid = cmd == SET_KEY; dpeer.sec_type = HAL_ENCRYPT_TYPE_CCMP_128; ahvif->deflink.pairwise_key_done = cmd == SET_KEY; return 0; }  /* reorder queues are not modelled */
  return ath12k_mac_op_set_key(h, cmd, v, s, k); }
static const struct ieee80211_ops ops = { .start = op_start, .stop = op_stop, .add_interface = op_add, .remove_interface = op_remove, .tx = op_tx, .config = op_config,
  .configure_filter = op_filter, .wake_tx_queue = op_wake, .set_key = op_key, .set_rts_threshold = op_rts, .add_chanctx = ieee80211_emulate_add_chanctx, .remove_chanctx = ieee80211_emulate_remove_chanctx,
  .change_chanctx = ieee80211_emulate_change_chanctx, .switch_vif_chanctx = ieee80211_emulate_switch_vif_chanctx };

static void bring_up(void) {
  lx_plat = &platform; lx_root_init(); assert(!nw_mainline_init());
  static const struct nw_control_transport t = { .send = transport_send, .wake = wake }; assert(!nw_wifi_control_transport_set(&t));
  assert(!lx_init_cfg80211_init()); assert(!lx_init_ieee80211_init());
  hw = ieee80211_alloc_hw(sizeof(struct ath12k_hw) + sizeof(struct ath12k), &ops); assert(hw);
  hw->queues = 4; ieee80211_hw_set(hw, HAS_RATE_CONTROL); ieee80211_hw_set(hw, SW_CRYPTO_CONTROL); hw->vif_data_size = sizeof(struct ath12k_vif); hw->sta_data_size = sizeof(struct ath12k_sta);
  hw->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
  static struct ieee80211_channel ch[] = {{ .band = NL80211_BAND_5GHZ, .center_freq = 5180, .hw_value = 36, .max_power = 20 }};
  static struct ieee80211_rate rates[] = {{ .bitrate = 60 }, { .bitrate = 90 }, { .bitrate = 120 }, { .bitrate = 180 }, { .bitrate = 240 }, { .bitrate = 360 }, { .bitrate = 480 }, { .bitrate = 540 }};
  static struct ieee80211_supported_band band = { .band = NL80211_BAND_5GHZ, .channels = ch, .n_channels = 1, .bitrates = rates, .n_bitrates = 8 };
  hw->wiphy->bands[NL80211_BAND_5GHZ] = &band;
  static const u32 suites[] = { WLAN_CIPHER_SUITE_CCMP }; hw->wiphy->cipher_suites = suites; hw->wiphy->n_cipher_suites = 1;
  u8 mac[] = {2, 1, 2, 3, 4, 5}; SET_IEEE80211_PERM_ADDR(hw, mac); assert(!ieee80211_register_hw(hw));
  ab = calloc(1, sizeof(*ab) + 65536); ah = hw->priv; ar = &ah->radio[0]; ah->hw = hw; ah->num_radio = 1; ar->ah = ah; ar->ab = ab; ab->dp = &dp; dp.ab = ab; dp.hal = &hal;
  hal.ops = &hal_qcc2072_ops; hal.hal_desc_sz = ab->hal.hal_desc_sz = sizeof(struct hal_rx_desc_qcc2072); static struct ath12k_hw_params params; dp.hw_params = &params; ab->hw_params = &params;
  init_completion(&ar->install_key_done); init_completion(&ar->scan.completed); init_completion(&ar->completed_11d_scan); init_completion(&ar->regd_update_completed);
  spin_lock_init(&ar->data_lock); INIT_LIST_HEAD(&ar->regd_channel_update_queue); spin_lock_init(&dp.dp_lock); INIT_LIST_HEAD(&dp.peers);
  INIT_WORK(&ar->regd_channel_update_work, ath12k_regd_update_chan_list_work); INIT_WORK(&ar->regd_update_work, ath12k_regd_update_work);
  ab->workqueue = alloc_ordered_workqueue("ath12k_wq", 0);
  static struct ath12k_pdev pdev; ar->pdev = &pdev; INIT_LIST_HEAD(&ar->arvifs); spin_lock_init(&ab->base_lock); ar->dp.dp = &dp; ar->dp.hw = hw; ar->dp.dp_hw = &dph;
  for (int i = 0; i < 10; i++) { lx_pump(); ticks++; }
  dev = nw_cfg80211_primary(); assert(dev); sdata = IEEE80211_DEV_TO_SUB_IF(dev);
}
static void associate(void) {
  rtnl_lock(); assert(!dev_open(dev, NULL)); rtnl_unlock(); dev->input = count_input; netif_carrier_on(dev);
  ahvif = ath12k_vif_to_ahvif(&sdata->vif); ahvif->vdev_type = WMI_VDEV_TYPE_STA; struct ath12k_link_vif *l = &ahvif->deflink; l->ar = ar; l->ahvif = ahvif; l->is_created = true; rcu_assign_pointer(ahvif->link[0], l); memcpy(l->bssid, bssid, 6);
  wiphy_lock(hw->wiphy); memcpy(sdata->deflink.u.mgd.bssid, bssid, 6); memcpy(sdata->vif.cfg.ap_addr, bssid, 6); sdata->deflink.conf->bssid = sdata->deflink.u.mgd.bssid;
  sta = sta_info_alloc(sdata, bssid, GFP_KERNEL); assert(sta);
  sta_info_pre_move_state(sta, IEEE80211_STA_AUTH); sta_info_pre_move_state(sta, IEEE80211_STA_ASSOC); assert(!sta_info_insert(sta)); wiphy_unlock(hw->wiphy);
  memcpy(dpeer.addr, bssid, 6); dpeer.peer_id = PEER; dpeer.sta = &sta->sta; dpeer.ucast_ra_only = false; dph.dp_peers[PEER] = &dpeer;
  memcpy(lpeer.addr, bssid, 6); lpeer.dp_peer = &dpeer; lpeer.peer_id = PEER; list_add(&lpeer.list, &dp.peers);
  static const struct ath12k_mem_profile_based_param sizes = { .max_client_single = 8 }; ab->profile_param = &sizes; mutex_init(&dp.link_peer_rhash_tbl_lock); assert(!ath12k_dp_link_peer_rhash_tbl_init(&dp)); spin_lock_bh(&dp.dp_lock); assert(!ath12k_dp_link_peer_rhash_add(&dp, &lpeer)); spin_unlock_bh(&dp.dp_lock);
  static const u8 ptk[16] = {1}; assert(!install(true, 0, ptk, 0));
  rekey_router(1); assert(!install(false, 1, router.key, 0)); sdata->control_port_over_nl80211 = true; sdata->control_port_protocol = cpu_to_be16(ETH_P_PAE);
  wiphy_lock(hw->wiphy); assert(!sta_info_move_state(sta, IEEE80211_STA_AUTHORIZED)); wiphy_unlock(hw->wiphy);
}
static u64 session;
static void open_session(void) {   /* the supplicant connects and asks INFO */
  assert(!nw_wifi_control_attach(&session)); u8 b[64]; struct nw_control_builder q; assert(!nw_control_begin(&q, b, sizeof(b), NW_CONTROL_REQUEST, NW_CONTROL_INFO, 1, session, 0, 0));
  extern int copy_in(void *, void *, size_t); assert(!nw_wifi_control_receive(session, q.length, copy_in, b)); if (!as_board) for (int i = 0; i < 4; i++) nw_wifi_step(); }
int copy_in(void *source, void *target, size_t n) { memcpy(target, source, n); return 0; }
#define SHOW(text, got, want) do { unsigned g_ = (got); printf("%s %-92s %u (want %u)\n", g_ == (unsigned)(want) ? "ok  " : "FAIL", text, g_, (unsigned)(want)); if (g_ != (unsigned)(want)) failed = 1; } while (0)
static int failed;

static void part_one(void) {
  puts("== group key changes");
  SHOW("first group key, index 1: broadcasts delivered of 20", group_frames(20), 20); SHOW("  unicast", unicast(), 1);
  for (int round = 0; round < 3; round++) for (int idx = 2; idx >= 1; idx--) {   /* 1 -> 2 -> 1 -> 2 ... */
    rekey_router(idx); assert(!install(false, idx, router.key, 0)); char t[96]; snprintf(t, sizeof(t), "key change %d to index %d, installed, PN restarts at 1", round * 2 + 3 - idx, idx); SHOW(t, group_frames(20), 20); }
  rekey_router(2); router.pn = 500; assert(!install(false, 2, router.key, 500)); SHOW("key change with RSC 500", group_frames(20), 20);
  puts("== A: the router changes the key and we never install it");
  SHOW("notice reaches the supplicant's socket when the session is healthy", group_key_notice(), 1);
  rekey_router(1); u32 r = replays(1); SHOW("  old key still sits at the new index (1): broadcasts of 20", group_frames(20), 0); SHOW("  unicast still works", unicast(), 1);
  SHOW("  replay counter moved by (the old key's number is higher, so this too looks like a replay)", replays(1) - r, 20);
  slot[1].valid = false; SHOW("  no key at the new index: broadcasts of 20", group_frames(20), 0); SHOW("  unicast still works", unicast(), 1);
  eth_when_undecrypted = true; SHOW("  the same if the hardware makes Ethernet frames of what it did not decrypt", group_frames(20), 0); eth_when_undecrypted = false;
  assert(!install(false, 1, router.key, router.pn)); SHOW("  the key is installed after all: broadcasts of 20", group_frames(20), 20);
  puts("== B: the packet number");
  r = replays(1); u64 keep = router.pn; receive(all, ETH_P_ARP, true, keep + (1ULL << 40)); SHOW("  one frame with a PN 2^40 ahead, then normal ones: delivered of 20", group_frames(20), 0); SHOW("  replay counter moved by", replays(1) - r, 20);
  SHOW("  unicast still works", unicast(), 1); rekey_router(2); assert(!install(false, 2, router.key, 0)); SHOW("  the next key change heals it", group_frames(20), 20);
  router.pn = 0; r = replays(2); SHOW("  router restarts the PN under the same key: delivered of 20", group_frames(20), 0); SHOW("  replay counter moved by", replays(2) - r, 20);
  router.pn = 100; SHOW("  and heals once past the old number", group_frames(20), 20);
  for (int b = 8; b <= 40; b += 8) { char t[96]; rekey_router(b & 8 ? 1 : 2); router.pn = (1ULL << b) - 10; assert(!install(false, router.idx, router.key, router.pn)); snprintf(t, sizeof(t), "  PN crossing 2^%d", b); SHOW(t, group_frames(20), 20); }
  puts("== C: the frame names a peer we do not know");
  chip.desc = chip.ring = PEER + 1; chip.no_addr2 = true; SHOW("  delivered of 20", group_frames(20), 0); chip = awake; SHOW("  peer known again", group_frames(20), 20);
  puts("== KEY_ID as the whole IV octet instead of the index"); raw_octet = true; SHOW("  delivered of 20", group_frames(20), 0); raw_octet = false; SHOW("  as the index", group_frames(20), 20);
  puts("== a failed install poisons the next one");
  rekey_router(1); fail_install = 1; int e = install(false, 1, router.key, 0); printf("     install that the firmware refuses returns %d\n", e);
  rekey_router(2); unsigned was = installs; e = install(false, 2, router.key, 0); SHOW("  the next install reports success", e == 0, 1); SHOW("  commands sent to the firmware: only the removal of the old key", installs - was, 1); SHOW("  broadcasts of 20", group_frames(20), 0);
}
static u64 scan_ends; static void scan_poll(void) { if (scan_ends && ticks >= scan_ends) { scan_ends = 0; ar->scan.state = ATH12K_SCAN_IDLE; complete_all(&ar->scan.completed); } }
static unsigned lists; int __wrap_ath12k_wmi_send_scan_chan_list_cmd(struct ath12k *r, struct ath12k_wmi_scan_chan_list_arg *a) { lists++; return 0; }
extern uint32_t nw_control_held;

/* ---- the supplicant's end (table 4) ---- */
static u64 leaves, next_comes, next_leaves; static uint64_t first; static unsigned dozes; unsigned nw_wifi_wait_ms(unsigned maximum);
static void during(void) {
  scan_poll(); dozes += nw_control_held && !strstr(seen, "stop; ") && nw_wifi_wait_ms(1000);   /* the thread would sleep over a close that is left */
  if (leaves && ticks >= leaves) { leaves = 0; nw_wifi_control_detach(first); }
  if (next_comes && ticks >= next_comes) { next_comes = 0; open_session(); }
  if (next_leaves && ticks >= next_leaves) { next_leaves = 0; nw_wifi_control_detach(session); }
}
/* what waits, when the close comes (ms after the wait began, 0: queued with it), when a new session comes and goes */
static void close_case(const char *what, int waits, unsigned at, unsigned next, unsigned gone, const char *want, unsigned held) {
  const u64 from = ticks; printf("== %s\n", what); first = session; seen[0] = 0; as_board = true; on_poll = during; reinit_completion(&ar->scan.completed); reinit_completion(&ar->regd_update_completed);
  if (waits == 1) { struct ath12k_wmi_scan_chan_list_arg *arg = kzalloc(sizeof(*arg), GFP_KERNEL); list_add_tail(&arg->list, &ar->regd_channel_update_queue);
    ar->scan.state = ATH12K_SCAN_RUNNING; scan_ends = ticks + 500; queue_work(ab->workqueue, &ar->regd_channel_update_work); }
  if (waits == 2) queue_work(ab->workqueue, &ar->regd_update_work);
  leaves = at ? ticks + at : 0; next_comes = next ? ticks + next : 0; next_leaves = gone ? ticks + gone : 0; if (!at) nw_wifi_control_detach(session);
  last_bug[0] = 0; catch_bug = true; unsigned steps = 0, before = polls;
  if (!setjmp(bug)) for (; steps < 2000 && (steps < 8 || leaves || next_comes || next_leaves || !strstr(seen, "stop; ")); steps++) { nw_wifi_step(); ticks++; }
  catch_bug = false; if (last_bug[0]) { printf("FAIL %s\n", strstr(last_bug, "lx_rt.c") ? strstr(last_bug, "lx_rt.c") : last_bug); failed = 1; return; }
  const unsigned waited = (unsigned)(ticks - from), looks = polls - before;
  if (!next || gone) SHOW("interface closed", !netif_running(dev), 1); SHOW("closes that came while a work item waited", nw_control_held, held);
  const bool same = !strcmp(seen, want); if (!same) failed = 1; printf("%s in this order: %s%s%s\n", same ? "ok  " : "FAIL", seen, same ? "" : "  want ", same ? "" : want);
  if (held) SHOW("times it would have slept over it", dozes, 0);
  SHOW("no more looks than milliseconds and steps while it waited", looks <= waited + 2 * steps + 20, 1);
  printf("     %u ms, %u looks\n", waited, looks);
  struct nw_control_stats st; nw_wifi_control_stats_get(&st); SHOW("nothing left in the queue", st.rx_items + st.rx_bytes, 0);
  as_board = false; on_poll = NULL; if (!next || gone) open_session();
  SHOW("a session is served", nw_wifi_control_attach(&(u64){0}) == NW_CONTROL_BUSY, 1);
  rtnl_lock(); SHOW("and the interface opens again", dev_open(dev, NULL), 0); rtnl_unlock();
}
static void part_close(int which) {
  switch (which) {
  case 0: close_case("nothing waits", 0, 0, 0, 0, "stop; ", 0); break;
  case 1: close_case("the channel list waits for a scan, the close with it", 1, 0, 0, 0, "stop; ", 1); break;
  case 2: close_case("the channel list waits for a scan, the close 100 ms later", 1, 100, 0, 0, "stop; ", 1); break;
  case 3: close_case("the country waits for the firmware, the close with it", 2, 0, 0, 0, "stop; ", 1); break;
  case 4: close_case("the country waits for the firmware, the close 100 ms later", 2, 100, 0, 0, "stop; ", 1); break;
  case 5: close_case("a new session comes in the same wait", 1, 100, 200, 0, "stop; reply 2; ", 1); break;
  case 6: close_case("a new session comes and goes in the same wait", 1, 100, 200, 300, "stop; ", 1); break;
  case 7: { u8 b[64]; struct nw_control_builder q; extern int copy_in(void *, void *, size_t);   /* asked and gone before it was looked at */
    for (int i = 0; i < 3; i++) { assert(!nw_control_begin(&q, b, sizeof(b), NW_CONTROL_REQUEST, NW_CONTROL_INFO, 2 + i, session, 0, 0)); assert(!nw_wifi_control_receive(session, q.length, copy_in, b)); }
    close_case("requests that nobody has looked at yet, the channel list waits", 1, 0, 0, 0, "stop; ", 1); break; }
  case 8: { puts("== the close and a new session in one step"); seen[0] = 0; as_board = true; nw_wifi_control_detach(session); open_session(); nw_wifi_step(); SHOW("the first step only closes", !netif_running(dev) && !strcmp(seen, "stop; "), 1);
    ticks++; nw_wifi_step(); SHOW("the next one serves the new session", !strcmp(seen, "stop; reply 2; "), 1); SHOW("not counted", nw_control_held, 0); break; }
  case 9: { puts("== the module stops"); u8 b[64]; struct nw_control_builder q; extern int copy_in(void *, void *, size_t); assert(!nw_control_begin(&q, b, sizeof(b), NW_CONTROL_REQUEST, NW_CONTROL_INFO, 2, session, 0, 0));
    assert(!nw_wifi_control_receive(session, q.length, copy_in, b)); seen[0] = 0; nw_wifi_control_shutdown(); struct nw_control_stats st; nw_wifi_control_stats_get(&st);
    SHOW("interface closed", !netif_running(dev), 1); SHOW("nothing left", st.rx_items + st.tx_items + st.rx_bytes + st.tx_bytes, 0); SHOW("no session any more", nw_wifi_control_attach(&(u64){0}), NW_CONTROL_NOT_READY); break; }
  }
}

/* ---- what the firmware is told (table 3) ---- */
static char sent[600]; static void note(const char *f, ...) { va_list a; va_start(a, f); size_t n = strlen(sent); vsnprintf(sent + n, sizeof(sent) - n, f, a); va_end(a); }
int __wrap_ath12k_wmi_vdev_set_param_cmd(struct ath12k *r, u32 v, u32 id, u32 value) { if (v != 3) note("vdev %u? ", v); note("vdev %u=%u; ", id, value); return 0; }
int __wrap_ath12k_wmi_set_sta_ps_param(struct ath12k *r, u32 v, u32 id, u32 value) { if (v != 3) note("vdev %u? ", v); note("ps %u=%u; ", id, value); return 0; }
int __wrap_ath12k_wmi_pdev_set_ps_mode(struct ath12k *r, int v, u32 on) { if (v != 3) note("vdev %d? ", v); note("mode %u; ", on); return 0; }
int nw_ath12k_power_save(u32 how); extern struct ieee80211_hw *nw_ps_hw;
void ath12k_peer_assoc_h_basic(struct ath12k *, struct ath12k_link_vif *, struct ath12k_link_sta *, struct ath12k_wmi_peer_assoc_arg *);
static void ps(const char *what, u32 how, const char *want) { sent[0] = 0; int n = nw_ath12k_power_save(how); bool same = n == 1 && !strcmp(sent, want); if (!same) failed = 1; printf("%s %-60s %s%s%s\n", same ? "ok  " : "FAIL", what, sent, same ? "" : "  want ", same ? "" : want); }
static void part_commands(void) {
  static struct ath12k_wmi_peer_assoc_arg arg; static struct ath12k_link_sta ls; static struct ath12k_sta as; ls.ahsta = &as; struct ath12k_link_vif *l = &ahvif->deflink;
  ahvif->vif = &sdata->vif; ahvif->vdev_subtype = WMI_VDEV_SUBTYPE_NONE; l->vdev_id = 3; struct ath12k_hw_params *can = (struct ath12k_hw_params *)ab->hw_params;
  sdata->deflink.conf->beacon_int = 100;
  wiphy_lock(hw->wiphy); ath12k_peer_assoc_h_basic(ar, l, &ls, &arg); wiphy_unlock(hw->wiphy); SHOW("listen interval told to the firmware at a join", arg.peer_listen_intval, 1); SHOW("  the one in the association request, for the router", hw->conf.listen_interval, 5);
#define NONE(text, want) do { sent[0] = 0; const int n_ = nw_ath12k_power_save(2 | 2u << 28); SHOW(text, n_ == (want) && !sent[0], 1); } while (0)
  can->supports_sta_ps = true; l->is_up = true; NONE("no driver yet: an error, no command", -ENODEV); nw_ps_hw = hw; NONE("no interface", 0); list_add(&l->list, &ar->arvifs);
  l->is_up = false; NONE("an interface that is not up", 0); l->is_up = true; can->supports_sta_ps = false; NONE("a radio without power save", 0); can->supports_sta_ps = true;
  ahvif->vdev_subtype = WMI_VDEV_SUBTYPE_P2P_DEVICE; NONE("awdl0's P2P device", 0); ahvif->vdev_subtype = WMI_VDEV_SUBTYPE_NONE; ahvif->vdev_type = WMI_VDEV_TYPE_MONITOR; NONE("a monitor", 0); ahvif->vdev_type = WMI_VDEV_TYPE_STA;
  /* a second interface next to the station is not touched (vdev 9 would say so) */
  static struct ath12k_vif other; static struct ath12k_link_vif lo; other.vdev_type = WMI_VDEV_TYPE_STA; other.vdev_subtype = WMI_VDEV_SUBTYPE_P2P_DEVICE; other.vif = &sdata->vif; lo.ahvif = &other; lo.ar = ar; lo.vdev_id = 9; lo.is_up = true; list_add(&lo.list, &ar->arvifs);
#define ON "ps 3=102; mode 1; vdev 4=1; "
  ps("on; nothing is remembered of the ones nobody got", 2, ON); ps("off", 0, "mode 0; "); ps("8 alone is off", 8, "mode 0; "); ps("the high bits alone are off", 0x22050000, "mode 0; "); ps("on, with 8", 10, ON);
  ps("interval 5, as it was", 5 << 16 | 2, "ps 3=102; mode 1; vdev 4=5; "); ps("interval 255", 255 << 16 | 2, "ps 3=102; mode 1; vdev 4=255; ");
  ps("DTIM policy 2", 1 << 16 | 2 << 24 | 2, ON "vdev 71=2; "); ps("  back to none: the policy stays until the next join", 2, ON);
  ps("optimized power management off", 1 << 16 | 1 << 28 | 2, "ps 6=0; " ON); ps("  the same with DTIM policy 3", 3 << 24 | 1 << 28 | 2, "ps 6=0; " ON "vdev 71=3; "); ps("  back to none: the default is sent", 2, "ps 6=1; " ON); ps("  and not once more", 2, ON);
  ps("optimized power management 2", 3 << 28 | 2, "ps 6=2; " ON); ps("  screen on", 0, "mode 0; "); ps("  dark again, no trial: the default", 2, "ps 6=1; " ON); ps("  once", 2, ON);
  /* every order of three out of these, against the table */
  static const u32 how[] = {0, 8, 2, 10, 5 << 16 | 2, 2 << 24 | 2, 3 << 24 | 1 << 16 | 2, 1 << 28 | 2, 2u << 28 | 2, 4u << 28 | 3 << 24 | 9 << 16 | 2, 7 << 24 | 7u << 28 | 0xff << 16 | 2, 7u << 28}; enum { N = ARRAY_SIZE(how) }; unsigned bad = 0, runs = 0; u32 was = 0;
  for (unsigned i = 0; i < N * N * N; i++) for (unsigned k = 0, x = i; k < 3; k++, x /= N) { const u32 h = how[x % N]; char want[200] = "mode 0; "; if (h & 2) { int n = 0; want[0] = 0;
      if (h >> 28 || was) n += sprintf(want + n, "ps 6=%u; ", h >> 28 ? (h >> 28) - 1 : 1); n += sprintf(want + n, "ps 3=102; mode 1; vdev 4=%u; ", h >> 16 & 255 ? h >> 16 & 255 : 1); if (h >> 24 & 7) sprintf(want + n, "vdev 71=%u; ", h >> 24 & 7); was = h >> 28; }
    sent[0] = 0; runs++; if (nw_ath12k_power_save(h) != 1 || strcmp(sent, want)) { if (!bad++) printf("     %x: %s want %s\n", h, sent, want); } }
  printf("     %u commands in every order of three\n", runs); SHOW("  not as in the table", bad, 0);
}

/* ---- the row (table 5) ---- */
int nw_rx_group_text(char *, int); void nw_wifi_hw_ready(struct ieee80211_hw *); static bool joined; void __real_nw_wifi_status_get(struct nw_wifi_status *); void __wrap_nw_wifi_status_get(struct nw_wifi_status *s) { __real_nw_wifi_status_get(s); if (joined) s->state = NW_STA_UP; }
void __wrap_ath12k_dp_link_peer_get_sta_rate_info_stats(struct ath12k_dp *d, const u8 *addr, struct ath12k_dp_link_peer_rate_info *info) {}   /* the row for the signal, not this one */
static void row(const char *what, const char *want) { char b[200]; memset(b, 0x55, sizeof(b)); int n = nw_rx_group_text(b, sizeof(b)); bool ok = n == (int)strlen(b) && !strncmp(b, want, strlen(want)); if (!ok) failed = 1; printf("%s %-46s%s%s%s\n", ok ? "ok  " : "FAIL", what, b, ok ? "" : "  want ", ok ? "" : want); }
static void part_row(void) {
#define N(a, b, c, rest) " group " #a " " #b " " #c " via " rest
#define N0 N(20, 0, 0, "0 0 0 ids 0 0 how 1262000 0 uni 0 0 pn")   /* key 1, 38 bytes off (header, IV, LLC, MIC and FCS for 14 of Ethernet), Ethernet, decrypted, no error */
  memset(nw_rx_group, 0, sizeof(nw_rx_group)); group_frames(20); row("20 decrypted", N0 " 14 drop 0 k1 0 14"); unicast(); row("a unicast frame changes nothing", N0 " 14 drop 0 k1 0 14");
  receive(all, ETH_P_ARP, true, 0x123456789abcULL); group_frames(20); row("one number far ahead, 20 replays, all 48 bits", N(41, 0, 0, "0 0 0 ids 0 0 how 1262000 0 uni 0 0 pn 28 drop 20 k1 20 123456789abc")); 
  router.pn = 0xfffffffffffeULL; group_frames(1); row("the highest number", N(42, 0, 0, "0 0 0 ids 0 0 how 1262000 0 uni 0 0 pn ffffffffffff drop 20 k1 20 ffffffffffff"));
  rekey_router(1); assert(!install(false, 1, router.key, 0)); group_frames(5); row("a new key starts at 0", N(47, 0, 0, "0 0 0 ids 0 0 how 1262000 0 uni 0 0 pn 5 drop 20 k1 0 5"));
  slot[1].valid = false; group_frames(20); row("no key in the hardware: 20 not decrypted", N(47, 20, 0, "0 0 0 ids 0 0 how 1262000 1000300 uni 0 0 pn 19 drop 40 ")); slot[1].valid = true;
  chip.desc = 0; chip.ring = 0xabc; chip.no_addr2 = true; group_frames(20); row("20 of a peer we do not know", N(47, 20, 20, "0 0 0 ids 0 abc how 1262000 1262000 uni 0 0 pn 2d drop 40 "));
  chip = awake; chip.desc = 0; group_frames(20); row("20 found by the ring's number", N(67, 20, 20, "20 0 0 ids 0 5 how 1262000 1262000 uni 0 0 pn 41 drop 40 "));
  chip.ring = 7; group_frames(20); row("20 found by the address", N(87, 20, 20, "20 20 0 ids 0 7 how 1262000 1262000 uni 0 0 pn 55 drop 40 "));
  chip.status = RX_DESC_DECRYPT_STATUS_CODE_PEER_ENTRY_INVALID; chip.decap = DP_RX_DECAP_TYPE_NATIVE_WIFI; chip.err = RX_MSDU_END_INFO13_DECRYPT_ERR; group_frames(20); row("  and not decrypted, native, with an error", N(87, 40, 20, "20 40 20 ids 0 7 how 1262000 1141402 uni 0 0 pn 69 drop 60 "));
  chip = awake; group_frames(1); row("awake again: the odd one stays to be seen", N(88, 40, 20, "20 40 20 ids 0 7 how 1262000 1141402 uni 0 0 pn 6a drop 60 "));
  chip.desc = 3; chip.decap = DP_RX_DECAP_TYPE_NATIVE_WIFI; group_frames(1); row("a wrong number, found and decrypted: the usual one stays, both numbers told apart", N(89, 40, 20, "21 40 20 ids 3 5 how 1262000 1141000 uni 0 0 pn 6b drop 60 "));
  { const u32 r = replays(1); struct ieee80211_key *k = rcu_dereference(sdata->deflink.gtk[1]); const u32 d = sta->deflink.rx_stats.dropped; k->flags |= KEY_FLAG_TAINTED; group_frames(20); k->flags &= ~KEY_FLAG_TAINTED;
    SHOW("mac80211 drops for another reason: drop moves", sta->deflink.rx_stats.dropped - d, 20); SHOW("  and the replays do not", replays(1) - r, 0); }
  rekey_router(2); assert(!install(false, 2, router.key, 0)); rekey_router(3); assert(!install(false, 3, router.key, 0)); memset(nw_rx_group, 0, sizeof(nw_rx_group)); group_frames(3);
  { char b[200]; nw_rx_group_text(b, sizeof(b)); SHOW("three keys are three", !!strstr(b, " k1 ") + !!strstr(b, " k2 0 0") + !!strstr(b, " k3 0 3"), 3); }
  { char b[200]; sdata->vif.cfg.ap_addr[5] ^= 1; nw_rx_group_text(b, sizeof(b)); sdata->vif.cfg.ap_addr[5] ^= 1; SHOW("no station (any more) behind the access point's address", !!strstr(b, " drop 0 k1 "), 1); }
  /* what is not counters is not printed: the same three keys, one named as every other kind and filled with a pattern */
  struct ieee80211_key *k = rcu_dereference(sdata->deflink.gtk[2]); static const u32 counters[] = {WLAN_CIPHER_SUITE_CCMP, WLAN_CIPHER_SUITE_CCMP_256, WLAN_CIPHER_SUITE_GCMP, WLAN_CIPHER_SUITE_GCMP_256},
    not[] = {WLAN_CIPHER_SUITE_WEP40, WLAN_CIPHER_SUITE_WEP104, WLAN_CIPHER_SUITE_TKIP, WLAN_CIPHER_SUITE_AES_CMAC, WLAN_CIPHER_SUITE_BIP_CMAC_256, WLAN_CIPHER_SUITE_BIP_GMAC_128, WLAN_CIPHER_SUITE_BIP_GMAC_256, WLAN_CIPHER_SUITE_SMS4, 0, 0xffffffff};
  static u8 keep[sizeof(k->u)]; memcpy(keep, &k->u, sizeof(keep)); memset(&k->u, 0xa5, sizeof(k->u)); unsigned leaks = 0, shown = 0; char b[200], want[40];
  for (unsigned i = 0; i < ARRAY_SIZE(counters); i++) { k->conf.cipher = counters[i]; nw_rx_group_text(b, sizeof(b)); shown += !!strstr(b, " k2 2779096485 a5a5a5a5a5a5 k3 "); }
  for (unsigned i = 0; i < ARRAY_SIZE(not); i++) { k->conf.cipher = not[i]; nw_rx_group_text(b, sizeof(b)); snprintf(want, sizeof(want), " k2 c%x k3 ", not[i]); shown += !!strstr(b, want); leaks += strstr(b, "a5a5") || strstr(b, "2779096485"); }
  SHOW("each of 14 kinds as it should be", shown, 14); SHOW("  bytes of a key of another kind in the row", leaks, 0); k->conf.cipher = WLAN_CIPHER_SUITE_CCMP; memcpy(&k->u, keep, sizeof(keep));
  { static const u8 tk[32] = {0xa5, 0xa5, 0xa5, 0xa5}; removed(2); cipher = WLAN_CIPHER_SUITE_TKIP; assert(!install(false, 2, tk, 0));   /* mac80211 changes no key's kind */
     cipher = WLAN_CIPHER_SUITE_CCMP; k = rcu_dereference(sdata->deflink.gtk[2]); memset(k->u.tkip.rx, 0xa5, sizeof(k->u.tkip.rx)); memset(&k->u.tkip.tx, 0xa5, sizeof(k->u.tkip.tx));
    nw_rx_group_text(b, sizeof(b)); SHOW("a TKIP group key: its kind only", strstr(b, " k2 cfac02 k3 ") && !strstr(b, "a5a5") && !strstr(b, "2779096485"), 1); }
  for (int n = 0; n < 160; n++) { u8 s[170]; memset(s, 0x55, sizeof(s)); int o = nw_rx_group_text((char *)s, n); int past = 0; for (int i = n; i < 170; i++) past |= s[i] != 0x55; if (o > n || past || (n && strlen((char *)s) >= (size_t)n)) { printf("FAIL a buffer of %d\n", n); failed = 1; } }
  /* the whole line with three keys, the driver's error codes and counts of a long day: nothing of its second half is lost */
  removed(2); assert(!install(false, 2, router.key, 0)); struct ath12k_device_dp_stats *st = &dp.device_stats;
  for (int i = 0; i < 4; i++) { st->reo_rx[i][0] = 12345678; st->hal_reo_error[i] = 1234; } st->err_ring_pkts = 123456; st->rxdma_error[3] = 1234; st->reo_error[0] = 12345; st->reo_error[2] = 1234;
  for (int i = 0; i < 3; i++) nw_rx_group[i] = nw_rx_group[3 + i] = 1234567; nw_rx_group[11] = 1234567; nw_rx_group[6] = nw_rx_group[7] = nw_rx_group[9] = nw_rx_group[10] = nw_rx_group[12] = ~0u; nw_rx_group[8] = 0xffff; for (int i = 1; i < 4; i++) { k = rcu_dereference(sdata->deflink.gtk[i]); k->u.ccmp.replays = 123456; memset(k->u.ccmp.rx_pn[0], 0xff, 6); } sta->deflink.rx_stats.dropped = 1234567;
  nw_wifi_hw_ready(hw); joined = true; ticks += 60000; nw_wifi_stats.frames += 100; rows[0] = 0; nw_wifi_step(); { char line[600]; nw_wifi_rx_state(line, sizeof(line)); printf("     %zu characters\n", strlen(line)); } joined = false; nw_wifi_hw_ready(NULL); fputs(rows, stdout);
  for (char *s; (s = strstr(rows, "\nwifi: rx ")) && s[10] != 'r'; ) memmove(s, s + 9, strlen(s + 9) + 1);   /* it is wrapped at 80 */
  SHOW("the row has the three keys", !!strstr(rows, "k1 123456 ffffffffffff") + !!strstr(rows, "k2 123456") + !!strstr(rows, "k3 123456"), 3); SHOW("  and the rings to the end", strstr(rows, "wifi: rx rings refill free") && strstr(rows, "dropped "), 1);
}

/* ---- whose frame it is (table 7) ---- */
static bool fragment(u16 desc, u16 ring) {   /* the first piece of a unicast frame, from the ring of the exceptions: kept for its peer? */
  const size_t dsz = sizeof(struct hal_rx_desc_qcc2072); struct sk_buff *skb = alloc_skb(2048, GFP_ATOMIC); memset(skb->data, 0, dsz + 64); skb_put(skb, dsz + 64);
  struct ieee80211_hdr *h = (void *)(skb->data + dsz); h->frame_control = cpu_to_le16(IEEE80211_FTYPE_DATA | IEEE80211_FCTL_FROMDS | IEEE80211_FCTL_MOREFRAGS);
  struct hal_reo_dest_ring entry = { .rx_mpdu_info.peer_meta_data = le32_encode_bits(ring, RX_MPDU_DESC_META_DATA_V1B_PEER_ID) }; struct ieee80211_rx_status st = {}; struct hal_rx_desc_data info = { .rx_status = &st }; struct hal_rx_desc *rd = (void *)skb->data;
  mpdu_start((void *)rd, desc, 1, 0, 0, 0xabc, FC_VALID | SEQ_VALID | ENC_VALID | ADDR2_VALID, 64, false); ath12k_dp_extract_rx_desc_data(&hal, &info, rd, rd);
  struct ath12k_dp_rx_tid *q = &dpeer.rx_tid[0]; static bool ready; if (!ready) { __skb_queue_head_init(&q->rx_frags); timer_setup(&q->frag_timer, NULL, 0); dpeer.dp_setup_done = ready = true; }
  rcu_read_lock(); const int r = ath12k_wifi7_dp_rx_frag_h_mpdu(&ar->dp, skb, &entry, &info); rcu_read_unlock(); const bool kept = !r && skb_queue_len(&q->rx_frags) == 1;
  timer_delete_sync(&q->frag_timer); if (kept) ath12k_wifi7_dp_rx_frags_cleanup(q, false); else kfree_skb(skb); return kept; }
static void part_descriptor(void) {   /* each field has a value of its own, and the driver finds every one where the chip put it */
  static u8 room[2048]; struct hal_rx_desc_qcc2072 *d = (void *)room; struct hal_rx_desc *rd = (void *)room; struct ieee80211_rx_status st = {}; struct hal_rx_desc_data i = { .rx_status = &st }; struct ieee80211_hdr h = {}; u8 iv[8] = {0};
  mpdu_start(d, 0x5a5, 0x665544332211ULL, 2, 6, 0xabc, FC_VALID | SEQ_VALID | ENC_VALID | ADDR2_VALID, 1500, true); memcpy(d->mpdu_start.addr2, bssid, 6);
  ath12k_dp_extract_rx_desc_data(&hal, &i, rd, rd); hal.ops->rx_desc_get_crypto_header(rd, iv, HAL_ENCRYPT_TYPE_CCMP_128); hal.ops->rx_desc_get_dot11_hdr(rd, &h);
  puts("== the descriptor as the chip lays it out"); SHOW("peer", i.peer_id, 0x5a5); SHOW("TID", i.tid, 6); SHOW("encrypt type", i.enctype, HAL_ENCRYPT_TYPE_CCMP_128); SHOW("sequence number", i.seq_no, 0xabc);
  SHOW("frame control, sequence, sender valid", i.fc_valid << 2 | i.seq_ctl_valid << 1 | i.addr2_present, 7); SHOW("  the sender", !memcmp(i.addr2, bssid, 6), 1); SHOW("PPDU", hal.ops->rx_desc_get_mpdu_ppdu_id(rd), 0x7e57);
  SHOW("IV: packet number, key", !memcmp(iv, (u8[]){0x11, 0x22, 0, 0x20 | 2 << 6, 0x33, 0x44, 0x55, 0x66}, 8), 1);
  mpdu_start(d, 0x5a5, 1, 2, 6, 0xabc, 0, 1500, true); ath12k_dp_extract_rx_desc_data(&hal, &i, rd, rd); SHOW("nothing valid: none of the three", i.fc_valid << 2 | i.seq_ctl_valid << 1 | i.addr2_present, 0); SHOW("  and no encryption", i.enctype, HAL_ENCRYPT_TYPE_OPEN);
  puts("== the packet number goes past 16 bits, and past 32"); chip = awake; router.pn = 0xfff5; SHOW("20 group frames around number 65536", group_frames(20), 20);
  router.pn = 0xfffffff5; SHOW("20 around 2^32", group_frames(20), 20); chip.decap = DP_RX_DECAP_TYPE_NATIVE_WIFI; SHOW("20 more, native", group_frames(20), 20); chip = awake;
}
static void part_peers(void) {
  static const u16 ids[] = {PEER, 0, 9}; static const char *const by[] = {"the ring", "the monitor ring", "the ring of the errors"}; static const u8 old[6] = {2, 8, 8, 8, 8, 1};   /* 9: of the router before, gone; so is its address */
  puts("== every number and address, group and unicast, by every way");
  for (int w = 0; w < 3; w++) { unsigned runs = 0, bad = 0;
    for (int i = 0; i < 3 * 3 * 3 * 2; i++) { const int d = i % 3, r = i / 3 % 3, a = i / 9 % 3; const bool group = i / 27; if (w == BY_MONITOR && r != d) continue;   /* that one has no ring's number */
      chip = awake; chip.by = w; chip.desc = ids[d]; chip.ring = ids[r]; chip.from = a == 1 ? old : bssid; chip.no_addr2 = a == 2; memset(nw_rx_group, 0, sizeof(nw_rx_group));
      const bool found = group ? !d || !r || !a : !r; const unsigned way = !group || !found || !d ? 0 : !r ? 3 : 4, got = group ? group_frames(1) : unicast();
      const bool ok = got == found &&
        nw_rx_group[0] == (group && found) && nw_rx_group[2] == (group && !found) && nw_rx_group[3] == (way == 3) && nw_rx_group[4] == (way == 4) && !nw_rx_group[5] && nw_rx_group[6] == (group && d ? (u32)ids[d] << 16 | ids[r] : 0);
      runs++; if (!ok && !bad++) printf("     first: %s descriptor %u ring %u address %d: delivered %u, counts %u %u %u via %u %u\n", group ? "group" : "unicast", ids[d], ids[r], a, got, nw_rx_group[0], nw_rx_group[1], nw_rx_group[2], nw_rx_group[3], nw_rx_group[4]); }
    char t[90]; snprintf(t, sizeof(t), "%u by %s: not as in the table", runs, by[w]); SHOW(t, bad, 0); }
  puts("== found, by either way: decrypted or not is still the chip's word");
  for (int way = 0; way < 2; way++) { const char *const what = way ? "by the address" : "by the ring's number"; char t[100]; struct chip asleep = awake; asleep.desc = 0; if (way) asleep.ring = 0;
#define ROUND(text, want) do { snprintf(t, sizeof(t), "%s: %s, of 20", what, text); SHOW(t, group_frames(20), want); } while (0)
    for (int c = 0; c < 3; c++) { chip = asleep; chip.decap = c; ROUND(((const char *[]){"decrypted, raw", "decrypted, native", "decrypted, Ethernet"})[c], 20); }
    for (int c = 1; c < 6; c++) for (int k = 0; k < 3; k++) { chip = asleep; chip.status = c; chip.decap = k; snprintf(t, sizeof(t), "%s: status %d, decap %d, of 20", what, c, k); SHOW(t, group_frames(20), 0); }
    chip = asleep; chip.err = RX_MSDU_END_INFO13_DECRYPT_ERR; ROUND("status good, but an error bit", 0);
    chip = asleep; chip.status = RX_DESC_DECRYPT_STATUS_CODE_UNPROTECTED_FRAME; chip.open = true; for (int k = 0; k < 3; k++) { chip.decap = k; ROUND("sent in the clear", 0); }
    chip = asleep; chip.status = RX_DESC_DECRYPT_STATUS_CODE_PEER_ENTRY_INVALID; chip.decap = DP_RX_DECAP_TYPE_RAW; chip.sealed = true; ROUND("not decrypted, raw and whole: mac80211 does it", 20);
    { const u32 r = replays(router.idx); router.pn -= 20; ROUND("  the same numbers again", 0); SHOW("    counted as replays", replays(router.idx) - r, 20); }
    chip.bent = true; ROUND("  one bit bent", 0); chip.bent = false; router.key[0] ^= 1; ROUND("  another key", 0); router.key[0] ^= 1;
    chip = asleep; ROUND("decrypted ones after that", 20);
    chip = asleep; { const u32 r = replays(router.idx); router.pn -= 20; ROUND("decrypted, the same numbers again", 0); SHOW("  counted as replays", replays(router.idx) - r, 20); }
    ROUND("then newer ones", 20); }
  puts("== an open network: nothing is decrypted, everything arrives"); { const u16 g = dpeer.sec_type_grp; dpeer.sec_type_grp = HAL_ENCRYPT_TYPE_OPEN; struct ieee80211_key *k = rcu_dereference(sdata->deflink.gtk[router.idx]); rcu_assign_pointer(sdata->deflink.gtk[router.idx], NULL);
    for (int d = 0; d < 2; d++) { chip = awake; chip.status = RX_DESC_DECRYPT_STATUS_CODE_UNPROTECTED_FRAME; chip.decap = DP_RX_DECAP_TYPE_ETHERNET2_DIX; chip.open = true; if (d) chip.desc = 0; SHOW(d ? "  asleep, of 20" : "  awake, of 20", group_frames(20), 20); } rcu_assign_pointer(sdata->deflink.gtk[router.idx], k); dpeer.sec_type_grp = g; }
  puts("== the router is gone, its peer with it"); chip = awake; dph.dp_peers[PEER] = NULL; spin_lock_bh(&dp.dp_lock); ath12k_dp_link_peer_rhash_delete(&dp, &lpeer); spin_unlock_bh(&dp.dp_lock);
  SHOW("  group frames of 20", group_frames(20), 0); SHOW("  unicast", unicast(), 0); dph.dp_peers[PEER] = &dpeer; SHOW("  back, not yet found by address: awake", group_frames(20), 20); chip.desc = chip.ring = 0; SHOW("  asleep", group_frames(20), 0); chip = awake;
  puts("== a piece of a unicast frame goes by the ring's number"); dp.peer_metadata_ver = ATH12K_PEER_METADATA_V1B;
  SHOW("  both known", fragment(PEER, PEER), 1); SHOW("  the descriptor's is 0", fragment(0, PEER), 1); SHOW("  the ring's is not known", fragment(PEER, 9), 0); SHOW("  neither", fragment(0, 0), 0);
}
/* ---- unicast: what is not decrypted, or has an error, goes no further, by whatever way it came (table 7b) ---- */
static unsigned a_frame(u16 proto) { static u64 pn = 9000; const unsigned was = delivered, told = eapol_events; receive(dev->dev_addr, proto, false, ++pn); for (int i = 0; proto == ETH_P_PAE && i < 4; i++) nw_wifi_step(); return proto == ETH_P_PAE ? eapol_events - told : delivered - was; }
static void part_unicast(void) {
  static const char *const by[] = {"the ring", "the monitor ring", "the ring of the errors"}, *const as[] = {"raw", "native", "Ethernet"};
  static const u32 bits[] = {0, RX_MSDU_END_INFO13_FCS_ERR, RX_MSDU_END_INFO13_DECRYPT_ERR, RX_MSDU_END_INFO13_TKIP_MIC_ERR, RX_MSDU_END_INFO13_A_MSDU_ERROR, RX_MSDU_END_INFO13_OVERFLOW_ERR, RX_MSDU_END_INFO13_MSDU_LEN_ERR, RX_MSDU_END_INFO13_MPDU_LEN_ERR};
  char want[120]; puts("== every decrypt status, every error, by every way");
  for (int w = 0; w < 3; w++) for (int k = 0; k < 3; k++) { unsigned runs = 0, bad = 0; char t[100];
    for (int c = 0; c < 6; c++) for (int e = 0; e < 8; e++) { chip = awake; chip.by = w; chip.decap = k; chip.status = c; chip.err = bits[e]; memset(nw_rx_group, 0, sizeof(nw_rx_group)); const bool good = !c && !e; const unsigned got = a_frame(ETH_P_IP);
      runs++; if ((got != good || nw_rx_group[11] != !good || (nw_rx_group[12] & 0xffff) != (good ? 0 : (e ? 1u << (e - 1) : 0) | c << 8 | k << 12) || nw_rx_group[0] + nw_rx_group[1] + nw_rx_group[2]) && !bad++) printf("     first: status %d error %d: delivered %u, counted %u as %x\n", c, e, got, nw_rx_group[11], nw_rx_group[12]); }
    snprintf(t, sizeof(t), "%u %s by %s: not as in the table", runs, as[k], by[w]); SHOW(t, bad, 0); }
  chip = awake; memset(nw_rx_group, 0, sizeof(nw_rx_group)); group_frames(3); for (int i = 0; i < 1000; i++) a_frame(ETH_P_IP); snprintf(want, sizeof(want), N(3, 0, 0, "0 0 0 ids 0 0 how 1262000 0 uni 0 0 pn 3 drop %u k1 0 3"), (u32)sta->deflink.rx_stats.dropped); row("1000 good ones: none counted", want);
  chip.status = RX_DESC_DECRYPT_STATUS_CODE_KEY_INVALID; chip.decap = DP_RX_DECAP_TYPE_ETHERNET2_DIX; chip.err = RX_MSDU_END_INFO13_DECRYPT_ERR; for (int i = 0; i < 7; i++) a_frame(ETH_P_IP); row("7 of no key: how the last one came", N(3, 0, 0, "0 0 0 ids 0 0 how 1262000 0 uni 7 262302 pn 3 drop "));
  chip = awake; chip.status = RX_DESC_DECRYPT_STATUS_CODE_PEER_ENTRY_INVALID; group_frames(20); row("  group frames are not among them", N(3, 20, 0, "0 0 0 ids 0 0 how 1262000 1000400 uni 7 262302 pn 17 drop "));
  puts("== a bad Michael MIC"); memset(nw_rx_group, 0, sizeof(nw_rx_group)); for (int k = 0; k < 3; k++) { chip = awake; chip.by = BY_MIC; chip.decap = k; chip.err = RX_MSDU_END_INFO13_TKIP_MIC_ERR; char t[60]; snprintf(t, sizeof(t), "%s: delivered", as[k]); SHOW(t, a_frame(ETH_P_IP) + group_frames(1), 0); } SHOW("  counted elsewhere (dma4), not here", nw_rx_group[11], 0);
  puts("== the router's messages about keys (EAPOL)");
  for (int w = 0; w < 3; w++) for (int k = 0; k < 3; k++) { char t[100];
#define EAPOL(text, want) do { snprintf(t, sizeof(t), "%s, %s, by %s", text, as[k], by[w]); chip.by = w; chip.decap = k; SHOW(t, a_frame(ETH_P_PAE), want); } while (0)
    chip = awake; EAPOL("encrypted: a new group key", 1); chip.status = RX_DESC_DECRYPT_STATUS_CODE_KEY_INVALID; EAPOL("  not decrypted", 0);
    chip = awake; chip.open = true; chip.status = RX_DESC_DECRYPT_STATUS_CODE_UNPROTECTED_FRAME; EAPOL("in the clear, keys installed: message 3 again", 1); }
  SHOW("counted: those not decrypted and those in the clear", nw_rx_group[11], 18);
  puts("== a new join: no keys yet"); { struct ieee80211_key *k0 = rcu_dereference(sta->ptk[0]); const u16 pairwise = dpeer.sec_type, group = dpeer.sec_type_grp; wiphy_lock(hw->wiphy); assert(!sta_info_move_state(sta, IEEE80211_STA_ASSOC)); wiphy_unlock(hw->wiphy);
    rcu_assign_pointer(sta->ptk[0], NULL); dpeer.sec_type = dpeer.sec_type_grp = HAL_ENCRYPT_TYPE_OPEN; memset(nw_rx_group, 0, sizeof(nw_rx_group));
    for (int w = 0; w < 3; w++) for (int k = 0; k < 3; k++) { char t[100]; chip = awake; chip.open = true; chip.status = RX_DESC_DECRYPT_STATUS_CODE_UNPROTECTED_FRAME; EAPOL("in the clear: messages 1 and 3", 1); chip.err = RX_MSDU_END_INFO13_FCS_ERR; EAPOL("  damaged", 0); }
    SHOW("the damaged ones are counted, no other", nw_rx_group[11], 9); chip = awake; chip.open = true; chip.status = RX_DESC_DECRYPT_STATUS_CODE_UNPROTECTED_FRAME; chip.decap = DP_RX_DECAP_TYPE_ETHERNET2_DIX; SHOW("anything else before the keys", a_frame(ETH_P_IP), 0);
    rcu_assign_pointer(sta->ptk[0], k0); wiphy_lock(hw->wiphy); assert(!sta_info_move_state(sta, IEEE80211_STA_AUTHORIZED)); wiphy_unlock(hw->wiphy);
    puts("== an open network: a sound frame arrives, a damaged one does not"); memset(nw_rx_group, 0, sizeof(nw_rx_group)); SHOW("  sound", a_frame(ETH_P_IP), 1); unsigned got = 0; for (int e = 1; e < 8; e++) { chip.err = bits[e]; got += a_frame(ETH_P_IP); } SHOW("  damaged, 7 ways", got, 0); SHOW("  counted", nw_rx_group[11], 7);
    dpeer.sec_type = pairwise; dpeer.sec_type_grp = group; chip = awake; SHOW("  and back: encrypted", a_frame(ETH_P_IP), 1); }
}
int main(int argc, char **argv) {
  setvbuf(stdout, 0, _IOLBF, 0); bring_up(); open_session(); associate(); const char *part = argc > 1 ? argv[1] : "keys";
  if (!strcmp(part, "close")) part_close(atoi(argv[2])); else if (!strcmp(part, "commands")) part_commands(); else if (!strcmp(part, "row")) part_row(); else if (!strcmp(part, "peers")) part_peers(); else if (!strcmp(part, "descriptor")) part_descriptor(); else if (!strcmp(part, "unicast")) part_unicast(); else part_one();
  return failed; }
