/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* ath12k's own scans, from the request to the last event (mac.c and wmi.c, with patches/Ath12kWifi applied), and what it tells the AWDL
 * code. scripts/check-awdl-bridge-host.py cuts the functions out of a prepared component into mac_scan.inc and wmi_scan.inc. */
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint32_t __le32; typedef uint64_t u64;
#define le32_to_cpu(x) (x)
#define BIT(n) (1u << (n))
enum wmi_scan_event_type { WMI_SCAN_EVENT_STARTED = 1, WMI_SCAN_EVENT_COMPLETED = 2, WMI_SCAN_EVENT_BSS_CHANNEL = 4, WMI_SCAN_EVENT_FOREIGN_CHAN = 8,
  WMI_SCAN_EVENT_DEQUEUED = 16, WMI_SCAN_EVENT_PREEMPTED = 32, WMI_SCAN_EVENT_START_FAILED = 64, WMI_SCAN_EVENT_RESTARTED = 128,
  WMI_SCAN_EVENT_FOREIGN_CHAN_EXIT = 256 };
enum wmi_scan_completion_reason { WMI_SCAN_REASON_COMPLETED, WMI_SCAN_REASON_CANCELLED };
enum ath12k_scan_state { ATH12K_SCAN_IDLE, ATH12K_SCAN_STARTING, ATH12K_SCAN_RUNNING, ATH12K_SCAN_ABORTING };
struct completion { int done; };
struct delayed_work { int queued; }; struct wiphy_work { int queued; };
struct wiphy { u32 max_remain_on_channel_duration; };
struct ieee80211_channel { u32 center_freq; };
struct ieee80211_hw { struct wiphy *wiphy; };
struct ieee80211_vif { int type; };
struct ath12k; struct ath12k_base;
struct ath12k_link_vif { u32 vdev_id; struct ath12k *ar; bool is_created, is_started; u8 link_id; };
struct ath12k_vif { struct ath12k_link_vif deflink; int vdev_type, vdev_subtype; };
struct ath12k_hw { struct ieee80211_hw *hw; };
struct ath12k_pdev { struct ath12k *ar; u32 pdev_id; };
struct ath12k { struct ath12k_base *ab; struct ath12k_hw *ah; struct ath12k_pdev *pdev; int data_lock, state_11d; uint64_t allocated_vdev_map; struct ieee80211_channel *scan_channel;
  struct { enum ath12k_scan_state state; bool is_roc, roc_notify, awdl; u16 id; int roc_freq; struct ath12k_link_vif *arvif; struct completion started, completed, on_channel;
    struct delayed_work timeout; struct wiphy_work vdev_clean_wk; } scan; };
struct ath12k_base { int num_radios; struct ath12k_pdev *pdevs_active[1]; };
struct wmi_scan_event { u32 event_type, reason, channel_freq, scan_req_id, scan_id, vdev_id; };
struct sk_buff { struct wmi_scan_event ev; };
#define rcu_dereference(p) (p)
#define rcu_read_lock() ((void)0)
#define rcu_read_unlock() ((void)0)
#define spin_lock_bh(l) do { if (*(l)) { puts("FAIL: the lock is taken twice"); exit(1); } *(l) = 1; } while (0)
#define spin_unlock_bh(l) (*(l) = 0)
#define lockdep_assert_held(l) do { if (!*(l)) { puts("FAIL: the lock is not held"); exit(1); } } while (0)
#define ath12k_warn(ab, ...) ((void)(ab))
#define ath12k_dbg(ab, m, ...) ((void)(ab))
static struct wiphy g_wiphy = { 5000 }; static struct ieee80211_hw g_hw = { &g_wiphy }; static struct ieee80211_channel g_chan;
static struct ieee80211_hw *ath12k_ar_to_hw(struct ath12k *ar) { (void)ar; return &g_hw; }
static struct ieee80211_channel *ieee80211_get_channel(void *w, u32 freq) { (void)w; g_chan.center_freq = freq; return &g_chan; }
static void ieee80211_ready_on_channel(struct ieee80211_hw *hw) { (void)hw; }
static void complete(struct completion *c) { c->done++; }
static int ath12k_pull_scan_ev(struct ath12k_base *ab, struct sk_buff *skb, struct wmi_scan_event *ev) { (void)ab; *ev = skb->ev; return 0; }
static struct ath12k *ath12k_mac_get_ar_by_vdev_id(struct ath12k_base *ab, u32 vdev) {
  struct ath12k *ar = ab->pdevs_active[0]->ar; return ar->allocated_vdev_map & (1ull << vdev) ? ar : NULL; }

/* ---- mac.c's side ---- */
#define ATH12K_SCAN_ID 0xA000
#define HZ 1000
#define GFP_KERNEL 0
#define NL80211_IFTYPE_STATION 2
#define NL80211_IFTYPE_P2P_DEVICE 10
#define ATH12K_NUM_MAX_LINKS 17
#define ATH12K_MAC_SCAN_TIMEOUT_MSECS 200
#define ATH12K_11D_PREPARING 1
#define WMI_VDEV_TYPE_STA 2
#define WMI_VDEV_SUBTYPE_NONE 0
enum { WLAN_SCAN_CANCEL_SINGLE = 1 };
enum ieee80211_roc_type { IEEE80211_ROC_TYPE_NORMAL };
struct ath12k_wmi_scan_cancel_arg { u32 requester, scan_id, req_type, vdev_id, pdev_id; };
struct ssid { int len; };
struct ath12k_wmi_scan_req_arg { u32 scan_id, vdev_id, num_chan, *chan_list, dwell_time_active, dwell_time_active_2g, dwell_time_passive, max_scan_time, burst_duration,
  num_ssids; int scan_f_passive, scan_f_promisc_mode, scan_f_offchan_mgmt_tx, scan_f_offchan_data_tx; struct { void *ptr; u32 len; } extraie; struct ssid ssid[4]; };
struct cfg80211_scan_request { u8 *ie; u32 ie_len, n_ssids; struct ssid *ssids; };
struct ieee80211_scan_request { struct cfg80211_scan_request req; };
static void kfree(const void *p) { free((void *)p); }
static inline void free_it(void *p) { free(*(void **)p); }
#define __free(f) __attribute__((cleanup(free_it)))
#define kzalloc_obj(o) calloc(1, sizeof(o))
#define kcalloc(n, z, f) calloc(n, z)
#define kmemdup(p, n, f) memcpy(malloc(n), p, n)
#define lockdep_assert_wiphy(w) ((void)(w))
#define WARN_ON(c) (c)
#define msecs_to_jiffies(ms) (ms)
#define reinit_completion(c) ((c)->done = 0)
#define complete_all(c) ((c)->done = 1000)
#define cancel_delayed_work(w) ((w)->queued = 0)
#define cancel_delayed_work_sync(w) ((w)->queued = 0)
#define ieee80211_queue_delayed_work(hw, w, ms) ((void)(ms), (w)->queued = 1)
#define ath12k_vif_to_ahvif(v) ((void)(v), &g_ahvif)
#define ath12k_hw_to_ah(h) ((void)(h), &g_ah)
#define ath12k_ah_to_ar(a, i) ((void)(a), &g_ar)
#define ath12k_mac_select_scan_device(hw, v, f) (&g_ar)
#define ath12k_mac_find_link_id_by_ar(a, r) ((void)(a), 0)
#define ath12k_mac_assign_link_vif(ah, v, l) ((void)(ah), &g_vif[(v)->type == NL80211_IFTYPE_P2P_DEVICE])
#define ath12k_mac_remove_link_interface(hw, a) ((void)0)
#define ath12k_mac_unassign_link_vif(a) ((void)0)
#define ath12k_mac_11d_scan_start(ar, id) ((void)0)
#define ath12k_wmi_start_scan_init(ar, a) ((void)0)
static struct ath12k_vif g_ahvif; static struct ath12k_hw g_ah = { &g_hw }; static struct ath12k g_ar; static struct ath12k_link_vif g_vif[2];
static int g_finished, g_expired, g_vdevs;
static FILE *g_out;                        /* the plain case: what goes to the firmware, byte for byte, and what mac80211 hears */
static void ieee80211_remain_on_channel_expired(struct ieee80211_hw *hw) { (void)hw; g_expired++; }
/* mac.c ath12k_scan_vdev_clean_work() */
static void wiphy_work_queue(struct wiphy *w, struct wiphy_work *k) { (void)w; (void)k; g_finished++; if (g_out) fprintf(g_out, "finished roc %d state %d\n", g_ar.scan.is_roc, g_ar.scan.state); g_ar.scan.state = ATH12K_SCAN_IDLE; g_ar.scan.arvif = NULL; g_ar.scan.roc_freq = 0; }
static void wiphy_work_flush(struct wiphy *w, struct wiphy_work *k) { (void)w; (void)k; }
static int g_awdl_on = 1, g_told_to_stop; static u32 g_next_id, g_asked_ms, g_asked_vdev;
static int ath12k_mac_vdev_create(struct ath12k *ar, struct ath12k_link_vif *v) { (void)ar; g_vdevs++; v->is_created = true; v->ar = ar; if (g_told_to_stop > 1) g_told_to_stop = 1; return 0; }
int nw_awdl_bridge_is_active(void) { return g_awdl_on; }
int nw_awdl_rxcfg_roc_flags(void) { return 0; }
void nw_awdl_mon_dbg(u32 i, u32 v) { (void)i; (void)v; }
u32 nw_awdl_roc_submit(u32 vdev, u32 ms) { g_asked_ms = ms; g_asked_vdev = vdev; return g_told_to_stop == 1 ? 0 : ++g_next_id; }
/* the firmware: what it was told last, and what it says while ath12k waits */
static struct { unsigned starts, stops; u32 start_id, stop_id, vdev; void (*waited)(struct completion *); } g_fw;
static void bytes(const char *what, const void *p, size_t n) { if (!g_out) return; fprintf(g_out, "%s ", what); for (size_t i = 0; i < n; i++) fprintf(g_out, "%02x", ((const u8 *)p)[i]); fputc('\n', g_out); }
static int ath12k_wmi_send_scan_start_cmd(struct ath12k *ar, struct ath12k_wmi_scan_req_arg *a) {
  struct ath12k_wmi_scan_req_arg c = *a; c.chan_list = NULL; c.extraie.ptr = NULL; bytes("start", &c, sizeof(c)); bytes("channels", a->chan_list, a->num_chan * sizeof(u32)); if (a->extraie.len) bytes("ie", a->extraie.ptr, a->extraie.len);
  (void)ar; g_fw.starts++; g_fw.start_id = a->scan_id; g_fw.vdev = a->vdev_id; return 0; }
static int ath12k_wmi_send_scan_stop_cmd(struct ath12k *ar, struct ath12k_wmi_scan_cancel_arg *a) { bytes("stop", a, sizeof(*a)); (void)ar; g_fw.stops++; g_fw.stop_id = a->scan_id; return 0; }
static long wait_for_completion_timeout(struct completion *c, unsigned long ms) { (void)ms; if (!c->done && g_fw.waited) g_fw.waited(c); return c->done ? 1 : 0; }
void __ath12k_mac_scan_finish(struct ath12k *ar);
#pragma clang diagnostic ignored "-Wsign-compare"
#pragma clang diagnostic ignored "-Wunused-but-set-variable"
#include "mac_scan.inc"

/* what the AWDL code hears */
static struct { unsigned n; u32 a, b, c, d; } g_diag, g_hook, g_roc;
void nw_awdl_roc_event(u32 type, u32 id, u32 vdev) { g_roc.n++; g_roc.a = type; g_roc.b = id; g_roc.c = vdev; }
void nw_awdl_scan_fw_event(u32 type, u32 reason, u32 freq, u32 id) { g_diag.n++; g_diag.a = type; g_diag.b = reason; g_diag.c = freq; g_diag.d = id; }
void nw_awdl_scan_event_hook(u32 freq, int foreign, int completed, int error) { g_hook.n++; g_hook.a = freq; g_hook.b = (u32)foreign; g_hook.c = (u32)completed; g_hook.d = (u32)error; }
#include "wmi_scan.inc"

static unsigned g_checks;
#define EQ(a, b) do { long long a_ = (long long)(a), b_ = (long long)(b); g_checks++; \
  if (a_ != b_) { fprintf(stderr, "FAIL line %d: %s is %lld, not %s = %lld\n", __LINE__, #a, a_, #b, b_); exit(1); } } while (0)
#define CHECK(c) do { g_checks++; if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)
enum { STA = 0, P2P = 1 };
enum { ROC = 0xA005 };                     /* the id of the stay in the cases below; en0's scans have ATH12K_SCAN_ID */
static struct ath12k_link_vif g_vif[2] = { { .vdev_id = STA }, { .vdev_id = P2P } };
static struct ath12k_pdev g_pdev = { &g_ar, 0 }; static struct ath12k_base g_ab = { 1, { &g_pdev } };
static void scan(int vdev, bool roc, enum ath12k_scan_state state) {
  g_ar = (struct ath12k){ .ab = &g_ab, .ah = &g_ah, .pdev = &g_pdev, .allocated_vdev_map = 3 };
  g_ar.scan.state = state; g_ar.scan.is_roc = roc; g_ar.scan.id = roc ? ROC : ATH12K_SCAN_ID; g_ar.scan.awdl = true;
  if (state != ATH12K_SCAN_IDLE) { g_ar.scan.arvif = &g_vif[vdev]; g_ar.scan.roc_freq = roc ? 5745 : 0; }
  memset(&g_diag, 0, sizeof(g_diag)); memset(&g_hook, 0, sizeof(g_hook)); memset(&g_roc, 0, sizeof(g_roc)); g_finished = 0;
}
static void event_of(u32 id, u32 type, u32 reason, u32 vdev) {
  struct sk_buff skb = { { type, reason, 5745, 1, id, vdev } }; const unsigned n = g_roc.n; const bool numbered = id > ATH12K_SCAN_ID && id <= ATH12K_SCAN_ID + 0xfff, roc = g_ar.scan.is_roc;
  const struct ath12k_link_vif *of = g_ar.scan.arvif; const unsigned said = g_diag.n;
  ath12k_scan_event(&g_ab, &skb); EQ(g_ar.data_lock, 0); if (g_diag.n != said) EQ(g_diag.d, numbered ? id : 0);
  /* the AWDL code hears of every stay, by its id, and of the running one also when the firmware left the id out */
  if (g_roc.n != n) EQ(g_roc.c, vdev);
  if (numbered) { EQ(g_roc.n, n + 1); EQ(g_roc.a, type); EQ(g_roc.b, id); }
  else if (g_roc.n != n) { EQ(g_roc.n, n + 1); EQ(g_roc.b, 0); CHECK(roc && of && of->vdev_id == vdev); }
}
static void event(u32 type, u32 reason, u32 vdev) { event_of(vdev == STA ? ATH12K_SCAN_ID : ROC, type, reason, vdev); }

/* the firmware's answers while ath12k waits for one */
static void says_started(struct completion *c) { if (c == &g_ar.scan.started) event_of(g_fw.start_id, WMI_SCAN_EVENT_STARTED, 0, g_fw.vdev); }
static void says_all(struct completion *c) { says_started(c); if (c == &g_ar.scan.completed) event_of(g_fw.stop_id, WMI_SCAN_EVENT_COMPLETED, WMI_SCAN_REASON_CANCELLED, g_fw.vdev); }
static void says_old(struct completion *c) { says_started(c); if (c == &g_ar.scan.completed) event_of(g_fw.start_id - 1, WMI_SCAN_EVENT_COMPLETED, WMI_SCAN_REASON_CANCELLED, g_fw.vdev); }
static struct ieee80211_vif g_p2p = { NL80211_IFTYPE_P2P_DEVICE }, g_sta = { NL80211_IFTYPE_STATION };
static struct ieee80211_channel g_ch149 = { 5745 };
static int stay(void) { return ath12k_mac_op_remain_on_channel(&g_hw, &g_p2p, &g_ch149, 64, IEEE80211_ROC_TYPE_NORMAL); }
static void requests(void) {
  scan(P2P, true, ATH12K_SCAN_IDLE); g_next_id = 0xA0FF; g_fw.waited = says_all;
  /* every stay goes out, and is stopped, under the id the AWDL code gave it */
  for (u32 i = 0xA100; i < 0xA103; i++) {
    EQ(stay(), 0); EQ(g_fw.start_id, i); EQ(g_asked_ms, 64); EQ(g_asked_vdev, P2P); EQ(g_ar.scan.state, ATH12K_SCAN_RUNNING); EQ(g_ar.scan.timeout.queued, 1);
    EQ(ath12k_mac_op_cancel_remain_on_channel(&g_hw, &g_p2p), 0); EQ(g_fw.stop_id, i); EQ(g_ar.scan.state, ATH12K_SCAN_IDLE); EQ(g_roc.b, i); EQ(g_roc.a, WMI_SCAN_EVENT_COMPLETED);
  }
  EQ(g_fw.starts, 3); EQ(g_fw.stops, 3); EQ(g_vdevs, 1);
  /* told to stop: nothing goes to the firmware, and ath12k takes the next one; also when told while the vdev is made */
  for (int i = 1; i < 3; i++) {
    g_told_to_stop = i; g_vif[P2P].is_created = i == 1; EQ(stay(), -ENETDOWN); EQ(g_fw.starts, 3); EQ(g_fw.stops, 3); EQ(g_ar.scan.state, ATH12K_SCAN_IDLE); }
  g_told_to_stop = 0; EQ(g_expired, 0); EQ(stay(), 0); event_of(0xA103, WMI_SCAN_EVENT_COMPLETED, 0, P2P); EQ(g_expired, 1);       /* over by itself: mac80211 is told */
  EQ(stay(), 0); EQ(g_fw.start_id, 0xA104);
  /* the end of an older one comes while this one is being stopped: ath12k waits on, and gives up */
  g_fw.waited = says_old; const unsigned hooks = g_hook.n;
  EQ(ath12k_mac_op_cancel_remain_on_channel(&g_hw, &g_p2p), 0); EQ(g_fw.stop_id, 0xA104); EQ(g_roc.b, 0xA103); EQ(g_hook.n, hooks); EQ(g_ar.scan.state, ATH12K_SCAN_IDLE);
  /* no answer to a request: stopped under its id, and an error */
  g_fw.waited = NULL; EQ(stay(), -ETIMEDOUT); EQ(g_fw.start_id, 0xA105); EQ(g_fw.stop_id, 0xA105); EQ(g_ar.scan.state, ATH12K_SCAN_IDLE);
  /* a stay of somebody else's right after, stopped before it has started: ath12k's own id again, for both */
  g_awdl_on = 0; g_told_to_stop = 1; EQ(stay(), -ETIMEDOUT); EQ(g_fw.start_id, ATH12K_SCAN_ID); EQ(g_fw.stop_id, ATH12K_SCAN_ID); g_awdl_on = 1; g_told_to_stop = 0;
  EQ(stay(), -ETIMEDOUT); EQ(g_fw.stop_id, 0xA106);
  /* en0's scan right after: ath12k's own id again, for the start and the stop */
  struct ieee80211_scan_request req = { { NULL, 0, 0, NULL } }; struct ieee80211_channel *chans[] = { &g_ch149 }; g_fw.waited = says_all;
  EQ(ath12k_mac_initiate_hw_scan(&g_hw, &g_sta, &req, 1, chans, &g_ar), 0); EQ(g_fw.start_id, ATH12K_SCAN_ID); EQ(g_ar.scan.state, ATH12K_SCAN_RUNNING);
  event_of(0xA105, WMI_SCAN_EVENT_COMPLETED, 0, P2P); EQ(g_ar.scan.state, ATH12K_SCAN_RUNNING);          /* and no late end of a stay ends it */
  ath12k_scan_abort(&g_ar); EQ(g_fw.stop_id, ATH12K_SCAN_ID); EQ(g_ar.scan.state, ATH12K_SCAN_IDLE);
}

/* a firmware that returns no ids: a stay still starts and ends, without 150 ms of waiting for an answer that was there, and leaves en0's scan alone */
static void says_noid(struct completion *c) { event_of(0, c == &g_ar.scan.started ? WMI_SCAN_EVENT_STARTED : WMI_SCAN_EVENT_COMPLETED, c == &g_ar.scan.started ? 0 : WMI_SCAN_REASON_CANCELLED, g_fw.vdev); }
static void noid(void) {
  scan(P2P, true, ATH12K_SCAN_IDLE); g_ar.scan.awdl = false; g_next_id = 0xA200; g_fw.waited = says_noid;
  for (int i = 0; i < 2; i++) { memset(&g_roc, 0, sizeof(g_roc)); EQ(stay(), 0); EQ(g_ar.scan.state, ATH12K_SCAN_RUNNING); EQ(g_roc.n, 1); EQ(ath12k_mac_op_cancel_remain_on_channel(&g_hw, &g_p2p), 0); EQ(g_ar.scan.state, ATH12K_SCAN_IDLE); }
  g_fw.waited = says_started; EQ(stay(), 0); g_fw.waited = NULL; EQ(ath12k_mac_op_cancel_remain_on_channel(&g_hw, &g_p2p), 0); EQ(g_ar.scan.state, ATH12K_SCAN_IDLE);     /* the end does not come */
  struct ieee80211_scan_request req = { { NULL, 0, 0, NULL } }; struct ieee80211_channel *chans[] = { &g_ch149 }; g_fw.waited = says_started;
  EQ(ath12k_mac_initiate_hw_scan(&g_hw, &g_sta, &req, 1, chans, &g_ar), 0); g_finished = 0;
  for (u32 why = 0; why < 2; why++) { event_of(0, WMI_SCAN_EVENT_COMPLETED, why, P2P); EQ(g_finished, 0); EQ(g_ar.scan.state, ATH12K_SCAN_RUNNING); }
  const unsigned told = g_roc.n; event_of(0, WMI_SCAN_EVENT_COMPLETED, 0, STA); EQ(g_finished, 1); EQ(g_roc.n, told);                       /* and its own end ends it, id or no id */
}

/* a start without awdl=1: en0's scans, and stays of somebody else's, with everything a firmware may say in any order. The same to the letter
 * as without the patches for AWDL; this file is built with both */
static u32 g_seed = 1;
static u32 pick(u32 n) { g_seed = g_seed * 1103515245u + 12345u; return (g_seed >> 16) % n; }
static void any_event(void) {
  static const u32 types[] = { WMI_SCAN_EVENT_STARTED, WMI_SCAN_EVENT_STARTED, WMI_SCAN_EVENT_COMPLETED, WMI_SCAN_EVENT_COMPLETED, WMI_SCAN_EVENT_BSS_CHANNEL, WMI_SCAN_EVENT_FOREIGN_CHAN, WMI_SCAN_EVENT_DEQUEUED,
    WMI_SCAN_EVENT_START_FAILED, WMI_SCAN_EVENT_PREEMPTED, WMI_SCAN_EVENT_RESTARTED, WMI_SCAN_EVENT_FOREIGN_CHAN_EXIT }, ids[] = { ATH12K_SCAN_ID, ATH12K_SCAN_ID, 0, 0x8001 };
  struct sk_buff skb = { { types[pick(11)], pick(2), 5745, 1, ids[pick(4)], pick(8) ? STA : P2P } };
  ath12k_scan_event(&g_ab, &skb);
  if (g_out) fprintf(g_out, "event %u %u of %u: state %d roc %d freq %d hooks %u started %d over %d expired %d\n", skb.ev.event_type, skb.ev.reason, skb.ev.vdev_id, g_ar.scan.state, g_ar.scan.is_roc, g_ar.scan.roc_freq,
                     g_hook.n, g_ar.scan.started.done, g_ar.scan.completed.done, g_expired);
}
static void waited_any(struct completion *c) { (void)c; for (u32 n = pick(4); n; n--) any_event(); }
static void plain(const char *path) {
  g_out = fopen(path, "w"); CHECK(g_out); scan(STA, false, ATH12K_SCAN_IDLE); g_ar.scan.awdl = false; g_ar.scan.id = 0; g_awdl_on = 0; g_fw.waited = waited_any;
  u8 ie[] = { 1, 2, 3 }; struct ssid names[2] = { { 4 }, { 5 } }; struct ieee80211_channel chan[3] = { { 2412 }, { 5180 }, { 5745 } }, *chans[] = { &chan[0], &chan[1], &chan[2] };
  for (unsigned i = 0; i < 60000; i++) switch (pick(6)) {
    case 0: { struct ieee80211_scan_request req = { { ie, pick(4), pick(3), names } }; fprintf(g_out, "scan %d\n", ath12k_mac_initiate_hw_scan(&g_hw, &g_sta, &req, (int)pick(4), chans, &g_ar)); break; }
    case 1: if (pick(4) == 0) fprintf(g_out, "stay %d\n", stay()); break;
    case 2: if (pick(3) == 0) { ath12k_scan_abort(&g_ar); fprintf(g_out, "abort: state %d\n", g_ar.scan.state); } break;
    case 3: if (pick(3) == 0) fprintf(g_out, "cancel %d\n", ath12k_mac_op_cancel_remain_on_channel(&g_hw, &g_p2p)); break;
    default: any_event(); }
  fprintf(g_out, "starts %u stops %u; to the AWDL code %u\n", g_fw.starts, g_fw.stops, g_roc.n); CHECK(g_fw.starts > 1000 && g_fw.stops > 500 && g_finished > 1000);
  fclose(g_out);
}

int main(int argc, char **argv) {
  if (argc > 1) { plain(argv[1]); return 0; }
  /* a stay on a channel, from its start to its own end */
  scan(P2P, true, ATH12K_SCAN_STARTING);
  event(WMI_SCAN_EVENT_STARTED, 0, P2P); EQ(g_diag.n, 1); EQ(g_hook.n, 0); EQ(g_ar.scan.state, ATH12K_SCAN_RUNNING);
  event(WMI_SCAN_EVENT_FOREIGN_CHAN, 0, P2P); EQ(g_diag.n, 2); EQ(g_diag.a, 8); EQ(g_diag.c, 5745); EQ(g_hook.n, 1); EQ(g_hook.a, 5745); EQ(g_hook.b, 1);
  event(WMI_SCAN_EVENT_COMPLETED, 0, P2P); EQ(g_diag.n, 3); EQ(g_diag.a, 2); EQ(g_diag.b, 0); EQ(g_hook.n, 2); EQ(g_hook.b, 0); EQ(g_hook.c, 1); EQ(g_hook.d, 0); EQ(g_finished, 1);
  /* stopped, and the firmware's word is in time */
  scan(P2P, true, ATH12K_SCAN_ABORTING);
  event(WMI_SCAN_EVENT_COMPLETED, 1, P2P); EQ(g_diag.n, 1); EQ(g_diag.b, 1); EQ(g_hook.n, 1); EQ(g_hook.c, 1); EQ(g_finished, 1);
  /* it comes after ath12k has given up: recorded, and no end of a request for the engine; also with the vdev gone */
  scan(P2P, true, ATH12K_SCAN_IDLE);
  event(WMI_SCAN_EVENT_COMPLETED, 1, P2P); EQ(g_diag.n, 1); EQ(g_diag.a, 2); EQ(g_hook.n, 0); EQ(g_finished, 0);
  event(WMI_SCAN_EVENT_COMPLETED, 0, P2P); EQ(g_diag.n, 2); EQ(g_hook.n, 0);
  g_ar.allocated_vdev_map = 1; event(WMI_SCAN_EVENT_COMPLETED, 1, P2P); EQ(g_diag.n, 3); EQ(g_hook.n, 0);
  /* not started */
  scan(P2P, true, ATH12K_SCAN_STARTING);
  event(WMI_SCAN_EVENT_START_FAILED, 0, P2P); EQ(g_diag.n, 1); EQ(g_hook.n, 1); EQ(g_hook.d, 1); EQ(g_finished, 1);
  /* thrown out of the firmware's queue */
  scan(P2P, true, ATH12K_SCAN_RUNNING);
  event(WMI_SCAN_EVENT_DEQUEUED, 0, P2P); EQ(g_diag.n, 1); EQ(g_diag.a, 16); EQ(g_finished, 1); EQ(g_hook.n, 0);
  /* en0's own scan is none of its business */
  scan(STA, false, ATH12K_SCAN_STARTING);
  event(WMI_SCAN_EVENT_STARTED, 0, STA); event(WMI_SCAN_EVENT_FOREIGN_CHAN, 0, STA); event(WMI_SCAN_EVENT_BSS_CHANNEL, 0, STA); event(WMI_SCAN_EVENT_COMPLETED, 0, STA);
  EQ(g_diag.n, 0); EQ(g_hook.n, 0); EQ(g_finished, 1);
  scan(STA, false, ATH12K_SCAN_ABORTING); event(WMI_SCAN_EVENT_COMPLETED, 1, STA); EQ(g_diag.n, 0); EQ(g_hook.n, 0); EQ(g_finished, 1);
  /* not the scan that runs now: whatever it says, that one goes on */
  const u32 types[] = { WMI_SCAN_EVENT_STARTED, WMI_SCAN_EVENT_COMPLETED, WMI_SCAN_EVENT_FOREIGN_CHAN, WMI_SCAN_EVENT_START_FAILED, WMI_SCAN_EVENT_DEQUEUED };
  const enum ath12k_scan_state states[] = { ATH12K_SCAN_STARTING, ATH12K_SCAN_RUNNING, ATH12K_SCAN_ABORTING };
  for (unsigned t = 0; t < 5; t++) for (unsigned st = 0; st < 3; st++) for (u32 why = 0; why < 2; why++) {
    const u32 not_ours[] = { ROC - 1, ROC + 1, ATH12K_SCAN_ID, 0x8001, 0 };
    for (unsigned i = 0; i < 5; i++) for (u32 vdev = 0; vdev < 2; vdev++) { if (vdev == P2P && i > 1) continue; scan(P2P, true, states[st]); event_of(not_ours[i], types[t], why, vdev); EQ(g_ar.scan.state, states[st]); EQ(g_hook.n, 0); EQ(g_finished, 0); }
    for (u32 vdev = 0; vdev < 2; vdev++) { scan(STA, false, states[st]); event_of(ROC, types[t], why, vdev); EQ(g_ar.scan.state, states[st]); EQ(g_finished, 0); }
    /* a stay's word without its id, while en0 scans: the interface tells it */
    for (unsigned i = 2; i < 5; i++) { scan(STA, false, states[st]); event_of(not_ours[i], types[t], why, P2P); EQ(g_ar.scan.state, states[st]); EQ(g_finished, 0); }
    /* nor while the interface of the scan is being taken away */
    scan(STA, false, states[st]); g_ar.scan.arvif = NULL; event_of(0, types[t], why, P2P); EQ(g_ar.scan.state, states[st]); EQ(g_finished, 0);
  }
  /* en0's scan ends by whatever id it did before: what the firmware puts there is not relied on */
  scan(STA, false, ATH12K_SCAN_RUNNING); event_of(0, WMI_SCAN_EVENT_COMPLETED, 0, STA); EQ(g_finished, 1);
  requests(); noid();
  printf("PASS: scan events (%u checks)\n", g_checks);
}
