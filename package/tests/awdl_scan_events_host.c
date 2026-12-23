/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* ath12k's own handling of firmware scan events (wmi.c, with patches/Ath12kWifi applied) and what it tells the AWDL code.
 * scripts/check-awdl-bridge-host.py cuts the functions out of a prepared component into wmi_scan.inc. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8; typedef uint32_t u32; typedef uint32_t __le32;
#define le32_to_cpu(x) (x)
#define BIT(n) (1u << (n))
enum wmi_scan_event_type { WMI_SCAN_EVENT_STARTED = 1, WMI_SCAN_EVENT_COMPLETED = 2, WMI_SCAN_EVENT_BSS_CHANNEL = 4, WMI_SCAN_EVENT_FOREIGN_CHAN = 8,
  WMI_SCAN_EVENT_DEQUEUED = 16, WMI_SCAN_EVENT_PREEMPTED = 32, WMI_SCAN_EVENT_START_FAILED = 64, WMI_SCAN_EVENT_RESTARTED = 128,
  WMI_SCAN_EVENT_FOREIGN_CHAN_EXIT = 256 };
enum wmi_scan_completion_reason { WMI_SCAN_REASON_COMPLETED, WMI_SCAN_REASON_CANCELLED };
enum ath12k_scan_state { ATH12K_SCAN_IDLE, ATH12K_SCAN_STARTING, ATH12K_SCAN_RUNNING, ATH12K_SCAN_ABORTING };
struct completion { int done; };
struct ieee80211_channel { u32 freq; };
struct ieee80211_hw { void *wiphy; };
struct ath12k_link_vif { u32 vdev_id; };
struct ath12k_base;
struct ath12k { struct ath12k_base *ab; int data_lock; uint64_t allocated_vdev_map; struct ieee80211_channel *scan_channel;
  struct { enum ath12k_scan_state state; bool is_roc; u32 roc_freq; struct ath12k_link_vif *arvif; struct completion started, on_channel; } scan; };
struct ath12k_pdev { struct ath12k *ar; };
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
static struct ieee80211_hw g_hw; static struct ieee80211_channel g_chan;
static struct ieee80211_hw *ath12k_ar_to_hw(struct ath12k *ar) { (void)ar; return &g_hw; }
static struct ieee80211_channel *ieee80211_get_channel(void *w, u32 freq) { (void)w; g_chan.freq = freq; return &g_chan; }
static void ieee80211_ready_on_channel(struct ieee80211_hw *hw) { (void)hw; }
static void complete(struct completion *c) { c->done++; }
static int ath12k_pull_scan_ev(struct ath12k_base *ab, struct sk_buff *skb, struct wmi_scan_event *ev) { (void)ab; *ev = skb->ev; return 0; }
static struct ath12k *ath12k_mac_get_ar_by_vdev_id(struct ath12k_base *ab, u32 vdev) {
  struct ath12k *ar = ab->pdevs_active[0]->ar; return ar->allocated_vdev_map & (1ull << vdev) ? ar : NULL; }
static int g_finished;
/* mac.c __ath12k_mac_scan_finish() and the vdev_clean_wk it queues */
static void __ath12k_mac_scan_finish(struct ath12k *ar) {
  if (ar->scan.state == ATH12K_SCAN_IDLE) return;
  g_finished++; ar->scan.state = ATH12K_SCAN_IDLE; ar->scan.arvif = NULL; ar->scan.roc_freq = 0; }

/* what the AWDL code hears */
static struct { unsigned n; u32 a, b, c, d; } g_diag, g_hook;
void nw_awdl_scan_fw_event(u32 type, u32 reason, u32 freq) { g_diag.n++; g_diag.a = type; g_diag.b = reason; g_diag.c = freq; }
void nw_awdl_scan_event_hook(u32 freq, int foreign, int completed, int error) { g_hook.n++; g_hook.a = freq; g_hook.b = (u32)foreign; g_hook.c = (u32)completed; g_hook.d = (u32)error; }
#include "wmi_scan.inc"

static unsigned g_checks;
#define EQ(a, b) do { long long a_ = (long long)(a), b_ = (long long)(b); g_checks++; \
  if (a_ != b_) { fprintf(stderr, "FAIL line %d: %s is %lld, not %s = %lld\n", __LINE__, #a, a_, #b, b_); exit(1); } } while (0)
enum { STA = 0, P2P = 1 };
static struct ath12k_link_vif g_vif[2] = { { STA }, { P2P } };
static struct ath12k g_ar; static struct ath12k_pdev g_pdev = { &g_ar }; static struct ath12k_base g_ab = { 1, { &g_pdev } };
static void scan(int vdev, bool roc, enum ath12k_scan_state state) {
  g_ar = (struct ath12k){ .ab = &g_ab, .allocated_vdev_map = 3 };
  g_ar.scan.state = state; g_ar.scan.is_roc = roc;
  if (state != ATH12K_SCAN_IDLE) { g_ar.scan.arvif = &g_vif[vdev]; g_ar.scan.roc_freq = roc ? 5745 : 0; }
  memset(&g_diag, 0, sizeof(g_diag)); memset(&g_hook, 0, sizeof(g_hook)); g_finished = 0;
}
static void event(u32 type, u32 reason, u32 vdev) { struct sk_buff skb = { { type, reason, 5745, 1, 1, vdev } }; ath12k_scan_event(&g_ab, &skb); EQ(g_ar.data_lock, 0); }

int main(void) {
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
  printf("PASS: scan events (%u checks)\n", g_checks);
}
