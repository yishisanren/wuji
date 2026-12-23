/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* As much of the kernel, cfg80211 and the ath12k firmware as Ath12kWifi's src/nw_awdl_bridge.c uses, for awdl_bridge_host.c.
 * The driver part keeps ath12k's own rules for a remain-on-channel scan (wmi.c ath12k_wmi_event_scan_*, mac.c ath12k_scan_stop): a
 * stop waits 150 ms at most for the firmware's word, then the driver goes on without it, and a word that comes later finds it idle, or,
 * with patches/Ath12kWifi/0011, is known by its scan id. */
#ifndef AWDL_BRIDGE_WORLD_H
#define AWDL_BRIDGE_WORLD_H
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nw_abi.h"
#include "nw_control.h"
#include "nw_p2p_awdl.h"
#include "nw_awdl_bridge.h"

typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64;
#define BIT(n) (1u << (n))
#define ETH_ALEN 6
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define GFP_KERNEL 0
#define GFP_ATOMIC 1
#define IS_ERR_OR_NULL(p) (!(p))
#define PTR_ERR(p) ((long)(intptr_t)(p))

int g_line;                              /* the test's line, for a failure in here */
#define FAIL(...) do { fprintf(stderr, "FAIL line %d: ", g_line); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); exit(1); } while (0)

/* ---- memory, lock, clock, log ---- */
unsigned g_allocs; int g_live;
static inline void turn(void (**who)(void)) { void (*f)(void) = *who; *who = NULL; if (f) f(); }     /* another thread's, once */
void (*g_allocating)(void); bool g_no_memory;
static inline void *kzalloc(size_t n, int f) { (void)f; turn(&g_allocating); if (g_no_memory) return NULL; g_allocs++; g_live++; return calloc(1, n); }
static inline void *kmalloc(size_t n, int f) { (void)f; g_allocs++; g_live++; return malloc(n); }
static inline void kfree(const void *p) { if (p) { g_live--; free((void *)p); } }
typedef struct { int held; } spinlock_t;
static inline void spin_lock_init(spinlock_t *l) { l->held = 0; }
static inline void lx_shared_spin_lock(spinlock_t *l) { if (l->held) FAIL("the lock is taken twice"); l->held = 1; }
static inline void lx_shared_spin_unlock(spinlock_t *l) { if (!l->held) FAIL("the lock was not held"); l->held = 0; }
uint64_t g_now = 100000;
static inline uint64_t lx_now_ms(void) { return g_now; }
static inline uint64_t lx_now_ns(void) { return g_now * 1000000u; }

struct line { uint64_t ms; char text[256]; } g_log[20000];
unsigned g_lines;
__attribute__((format(printf, 2, 3))) static inline void lx_log(int level, const char *fmt, ...) {
  va_list ap; (void)level;
  if (g_lines == sizeof(g_log) / sizeof(g_log[0])) FAIL("the log overflows");
  g_log[g_lines].ms = g_now;
  va_start(ap, fmt); vsnprintf(g_log[g_lines].text, sizeof(g_log[0].text), fmt, ap); va_end(ap);
  if (getenv("SHOW")) fprintf(stderr, "%8llu %s\n", (unsigned long long)g_now, g_log[g_lines].text);
  g_lines++;
}

/* ---- what the hardware is told, one after the other ---- */
char g_trace[8 << 20]; size_t g_trace_len;
__attribute__((format(printf, 1, 2))) static inline void trace(const char *fmt, ...) {
  va_list ap;
  g_trace_len += (size_t)snprintf(g_trace + g_trace_len, sizeof(g_trace) - g_trace_len, "%llu ", (unsigned long long)g_now);
  va_start(ap, fmt); g_trace_len += (size_t)vsnprintf(g_trace + g_trace_len, sizeof(g_trace) - g_trace_len, fmt, ap); va_end(ap);
  g_trace[g_trace_len++] = '\n';
  if (g_trace_len > sizeof(g_trace) - 4096) FAIL("the trace overflows");
}

/* ---- the firmware and ath12k ---- */
enum { EV_STARTED = 1, EV_COMPLETED = 2, EV_BSS = 4, EV_FOREIGN = 8, EV_DEQUEUED = 16, EV_START_FAILED = 64, EV_EXIT = 256 };
enum { DRV_IDLE, DRV_STARTING, DRV_RUNNING, DRV_ABORTING };
struct {
  /* how it answers */
  unsigned ready_ms, stop_ms;            /* request to foreign channel; stop to completed */
  bool mute_stop, no_ready, dequeues;    /* never says the end of a stopped scan; never gets there; ends one with DEQUEUED */
  bool no_id;                            /* does not return the id of a scan */
  unsigned tail_ms;                      /* says first that it leaves the channel, and so much later that it is over; 0: only that */
  uint32_t on_vdev;                      /* the interface its events name */
  bool no_start;                         /* the next request gets no answer in ath12k's 150 ms, nor does stopping it */
  int refuse, filter_rc;                 /* error of the next request / of filter changes, 0 = fine */
  /* ath12k */
  int state; uint32_t freq, id; uint64_t cookie; bool is_roc;
  /* the firmware: up to 8 scans in its hands, the oldest first */
  struct scan { uint32_t freq, id; uint64_t ready_at, end_at; unsigned reason; bool away; } scan[8]; unsigned scans;
  int filter, asked_filter;              /* as set now / as it was when the last request came */
  unsigned requests, cancels, filters, tx, late;
  struct stay { uint64_t at; uint32_t freq, ms; int flags; unsigned filters; } stay[4096];     /* the last requests, and the filter changes before each */
  uint64_t last_request, last_ready, last_back;
  /* another thread's turn on the way to a request: when the bridge picks the channel; when it has the locks and the wiphy's works run;
   * when ath12k makes its vdev; when it has its scan id but is not sent yet; and when it has just gone out */
  void (*preparing)(void), (*flushing)(void), (*vdev)(void), (*submitted)(void), (*sent)(void);
} hw = { .ready_ms = 5, .stop_ms = 3, .on_vdev = 1 };
static inline bool radio_away(void) { for (unsigned i = 0; i < hw.scans; i++) if (hw.scan[i].away) return true; return false; }

static inline void drv_event(unsigned type, unsigned reason, uint32_t freq, uint32_t id) {   /* wmi.c ath12k_scan_event() */
#ifdef WUJI_DIAG
  if (hw.is_roc) nw_awdl_scan_fw_event(type, reason, freq, hw.no_id || id <= 0xa000u || id > 0xafffu ? 0u : id);
#endif
#ifdef WUJI_STOP
  const bool numbered = id > 0xa000u && id <= 0xafffu;          /* without a number: another interface's, unless the firmware returns none */
  if (hw.no_id) id = 0u;
  if (numbered || hw.no_id) nw_awdl_roc_event(type, id, hw.on_vdev);
  if (hw.on_vdev != 1u || (!hw.no_id && id != hw.id)) { hw.late++; return; }
#endif
  if (type == EV_COMPLETED) {
    if (hw.state == DRV_RUNNING || hw.state == DRV_ABORTING) { hw.state = DRV_IDLE; nw_awdl_scan_event_hook(hw.freq, 0, 1, 0); }
    else hw.late++;
  } else if (type == EV_FOREIGN) {
    if ((hw.state == DRV_RUNNING || hw.state == DRV_ABORTING) && hw.freq == freq) nw_awdl_scan_event_hook(freq, 1, 0, 0);
  } else if (type == EV_DEQUEUED) {
    hw.state = DRV_IDLE;
  }
}
static inline void fw_tick(void) {       /* what is due now */
  for (unsigned i = 0; i < hw.scans;) {
    struct scan *s = &hw.scan[i];
    if (s->ready_at && g_now >= s->ready_at) { s->ready_at = 0; s->away = true; hw.last_ready = g_now; drv_event(EV_FOREIGN, 0, s->freq, s->id); }
    if (s->end_at && g_now >= s->end_at && s->away && hw.tail_ms) { s->away = false; s->end_at = g_now + hw.tail_ms; drv_event(EV_EXIT, 0, s->freq, s->id); }
    if (s->end_at && g_now >= s->end_at) {
      unsigned reason = s->reason; uint32_t freq = s->freq, id = s->id;
      memmove(s, s + 1, (size_t)(--hw.scans - i) * sizeof(*s));
      hw.last_back = g_now; trace("back %u", freq);
      drv_event(hw.dequeues ? EV_DEQUEUED : EV_COMPLETED, reason, freq, id);
      continue;
    }
    i++;
  }
}
static inline uint64_t fw_next(void) {   /* when it speaks next */
  uint64_t at = UINT64_MAX;
  for (unsigned i = 0; i < hw.scans; i++) {
    if (hw.scan[i].ready_at && hw.scan[i].ready_at < at) at = hw.scan[i].ready_at;
    if (hw.scan[i].end_at && hw.scan[i].end_at < at) at = hw.scan[i].end_at;
  }
  return at;
}

static inline bool en0_runs(void);
static inline int hw_filter(void *ctx, int mode) {       /* what nw_awdl_bridge_register_rx_filter() gets from the driver */
  if (!en0_runs()) FAIL("a command to a radio that is off");
  (void)ctx; hw.filters++; trace("filter %d rc %d", mode, hw.filter_rc);
  if (!hw.filter_rc) hw.filter = mode;
  return hw.filter_rc;
}

/* ---- cfg80211 ---- */
#define NL80211_IFTYPE_P2P_DEVICE 10
#define IEEE80211_CHAN_DISABLED 1u
struct mutex_like { int unused; };
struct wiphy { u32 interface_modes; };
struct wireless_dev { struct wiphy *wiphy; u8 address[6]; bool is_running; };
struct net_device { struct wireless_dev *ieee80211_ptr; bool running; };
struct ieee80211_channel { u32 center_freq, flags; };
struct vif_params { u8 macaddr[6]; };
struct cfg80211_mgmt_tx_params { struct ieee80211_channel *chan; bool offchan, no_cck, dont_wait_for_ack; unsigned wait; const u8 *buf; size_t len; int link_id; };
struct cfg80211_ops { int add_virtual_intf, start_p2p_device, remain_on_channel, cancel_remain_on_channel, mgmt_tx, del_virtual_intf; };
struct cfg80211_registered_device { struct wiphy wiphy; const struct cfg80211_ops *ops; int opencount; void *scan_req; };
static const struct cfg80211_ops g_ops = { 1, 1, 1, 1, 1, 1 };
struct cfg80211_registered_device g_rdev = { .wiphy = { BIT(NL80211_IFTYPE_P2P_DEVICE) }, .ops = &g_ops };
struct wireless_dev g_sta = { .wiphy = &g_rdev.wiphy }, g_p2p;
struct net_device g_dev = { &g_sta, true };
static inline bool netif_running(const struct net_device *d) { return d->running; }
static inline bool en0_runs(void) { return g_dev.running; }
bool g_no_dev;
#define wiphy_to_rdev(w) (&g_rdev)
struct net_device *nw_cfg80211_primary(void) { return g_no_dev ? NULL : &g_dev; }
static inline void rtnl_lock(void) {} static inline void rtnl_unlock(void) {}
static inline void wiphy_lock(struct wiphy *w) { (void)w; } static inline void wiphy_unlock(struct wiphy *w) { (void)w; }
static inline void wiphy_work_flush(struct wiphy *w, void *work) { (void)w; (void)work; turn(&hw.flushing); }
static inline struct wireless_dev *rdev_add_virtual_intf(struct cfg80211_registered_device *r, const char *n, unsigned char t, int type, struct vif_params *p) {
  (void)n; (void)t; (void)type; memset(&g_p2p, 0, sizeof(g_p2p)); g_p2p.wiphy = &r->wiphy; memcpy(g_p2p.address, p->macaddr, 6); trace("vif add"); return &g_p2p; }
static inline void cfg80211_init_wdev(struct wireless_dev *w) { (void)w; }
static inline void cfg80211_register_wdev(struct cfg80211_registered_device *r, struct wireless_dev *w) { (void)r; (void)w; }
static inline int rdev_start_p2p_device(struct cfg80211_registered_device *r, struct wireless_dev *w) { (void)r; (void)w; return 0; }
static inline void cfg80211_stop_p2p_device(struct cfg80211_registered_device *r, struct wireless_dev *w) { r->opencount--; w->is_running = false; }
static inline int rdev_del_virtual_intf(struct cfg80211_registered_device *r, struct wireless_dev *w) { (void)r; (void)w; trace("vif del"); return 0; }
static inline struct ieee80211_channel *ieee80211_get_channel(struct wiphy *w, u32 freq) {
  static struct ieee80211_channel c; (void)w; c.center_freq = freq; turn(&hw.preparing); return &c; }
static inline int rdev_remain_on_channel(struct cfg80211_registered_device *r, struct wireless_dev *w, struct ieee80211_channel *c, unsigned ms, u64 *cookie) {
  (void)r; (void)w;
  if (hw.refuse) { int rc = hw.refuse; hw.refuse = 0; trace("roc %u %u refused", c->center_freq, ms); return rc; }
  if (hw.state != DRV_IDLE) FAIL("a request while ath12k is busy");
  if (hw.scans == 8) FAIL("the firmware holds too many scans");
  turn(&hw.vdev);
#ifdef WUJI_STOP
  { const uint32_t id = nw_awdl_roc_submit(1u, ms); if (!id) return -ENETDOWN; hw.id = id; }
  turn(&hw.submitted);
#else
  hw.id++;
#endif
  const int flags = nw_awdl_rxcfg_roc_flags();         /* mac.c: 1, not promiscuous */
  hw.stay[hw.requests % 4096u] = (struct stay){ g_now, c->center_freq, ms, flags, hw.filters };
  hw.requests++; hw.last_request = g_now; hw.asked_filter = hw.filter;
  hw.state = DRV_RUNNING; hw.is_roc = true; hw.freq = c->center_freq; *cookie = ++hw.cookie;
  hw.scan[hw.scans++] = (struct scan){ .freq = c->center_freq, .id = hw.id, .ready_at = hw.no_ready ? 0 : g_now + hw.ready_ms, .end_at = hw.no_ready ? 0 : g_now + hw.ready_ms + ms };
  trace("roc %u %u flags %d", c->center_freq, ms, flags);
  turn(&hw.sent);
  if (hw.no_start) {                     /* ath12k_start_scan(), then ath12k_scan_stop(): 150 ms each. The firmware gets to it afterwards */
    struct scan *s = &hw.scan[hw.scans - 1u];
    s->ready_at = g_now + 320u; s->end_at = g_now + 500u;
    hw.no_start = false; g_now += 300u; hw.state = DRV_IDLE;
    return -ETIMEDOUT;
  }
  return 0;
}
static inline int rdev_cancel_remain_on_channel(struct cfg80211_registered_device *r, struct wireless_dev *w, u64 cookie) {
  (void)r; (void)w;
  if (hw.state == DRV_IDLE || cookie != hw.cookie) return -ENOENT;
  hw.cancels++; trace("cancel");
  hw.state = DRV_ABORTING;
  struct scan *s = &hw.scan[hw.scans - 1u];
  s->ready_at = 0; s->reason = 1; s->end_at = hw.mute_stop ? 0 : g_now + hw.stop_ms;
  for (unsigned i = 0; i < 150u && hw.state == DRV_ABORTING; i++) { g_now++; fw_tick(); }
  hw.state = DRV_IDLE;                  /* __ath12k_mac_scan_finish(), with or without the firmware's word */
  return 0;
}
static inline int rdev_mgmt_tx(struct cfg80211_registered_device *r, struct wireless_dev *w, struct cfg80211_mgmt_tx_params *p, u64 *cookie) {
  uint32_t sum = 0; (void)r; (void)w; (void)cookie;
  for (size_t i = 0; i < p->len; i++) sum = sum * 31u + p->buf[i];
  hw.tx++; trace("tx %u len %zu sum %08x", p->chan->center_freq, p->len, sum);
  return 0;
}

/* ---- the rest of the module ---- */
struct nw_vdev_table g_vdevs; struct nw_roc_engine g_roc;
struct nw_wifi_stats nw_wifi_stats;
unsigned g_samples; uint32_t g_tx_enqueued;
struct nw_vdev_table *nw_mainline_p2p_vdevs(void) { return &g_vdevs; }
struct nw_roc_engine *nw_mainline_p2p_roc(void) { return &g_roc; }
/* en0, and how busy it is: the code that decides that is nw_mainline.c's own, cut out of it by scripts/check-awdl-bridge-host.py. Each
 * question moves its 250 ms window, so a question more or less can change the next answers. */
struct nw_wifi_status status = { .state = NW_STA_UP, .freq_mhz = 5180, .mac = { 2, 0, 0, 0, 0, 1 } };
static struct { bool pending, enabled; unsigned revision; } radio = { .enabled = true };
static struct { unsigned operation; } ui;
static bool scan_waiting, join_waiting, teardown_active, stopping;
static spinlock_t boundary_lock;
static struct nw_sta_coex_state p2p_coex;
#define p2p_vdevs g_vdevs
#define nw_mainline_p2p_coex_get coex_get
#include "coex_window.inc"
#undef nw_mainline_p2p_coex_get
#ifdef WUJI_STOP                         /* which join en0 is on, and the end of one that hears nothing: nw_mainline.c's own as well */
#define WLAN_REASON_DISASSOC_DUE_TO_INACTIVITY 4
#define memzero_explicit(p, n) memset(p, 0, n)
#define p2p_roc g_roc
static struct { unsigned operation; } queued_scan;
static struct { void (*link_lost)(int reason); } nw_events;
static unsigned links, assocs = 1, epoch; static enum nw_roc_end_reason p2p_preempt_reason;
#include "link.inc"
#undef p2p_roc
#endif
unsigned g_coex_asked; FILE *g_coex_out;
void nw_mainline_p2p_coex_get(struct nw_sta_coex_state *out) {
  coex_get(out); g_coex_asked++;
  if (g_coex_out) fprintf(g_coex_out, "%llu up %d %u busy %d %d %d window %llu %llu\n", (unsigned long long)g_now, out->connected, out->home_freq_mhz,
                          out->sta_active, out->high_throughput, out->bulk_throughput, (unsigned long long)sta_activity_window_ms, (unsigned long long)sta_activity_sample_frames);
}
void nw_wifi_status_get(struct nw_wifi_status *s) { lx_shared_spin_lock(&boundary_lock); *s = status; lx_shared_spin_unlock(&boundary_lock); }
uint32_t nw_wifi_tx_enqueued(void) { g_samples++; return g_tx_enqueued; }
unsigned g_reo, g_aid = 1; int g_waiting;      /* the driver's rings: frames taken from REO, what waits in the monitor's */
#ifndef WUJI_RIG                         /* with it they are the driver's own (awdl_rig.h) */
void nw_wifi_rx_split(uint32_t *reo, int *waiting, int *owed) { *reo = g_reo; *waiting = g_waiting; *owed = 0; }
void nw_wifi_ring_ends(char *b, int n) { snprintf(b, (size_t)n, "monitor 1023/1023 buffers 4095/4095 links 63/63"); }
int nw_wifi_mon_drain(void) { return 0; }
int nw_wifi_rx_refill(int *want) { *want = 0; return 0; }
#endif
unsigned nw_wifi_aid(void) { return g_aid; }
#define BIG "4294967295 "
void nw_wifi_rx_state(char *b, int n) { g_samples++; snprintf(b, (size_t)n, "reo " BIG BIG BIG BIG "err " BIG "push " BIG BIG BIG BIG "dma3=1; refill free 4095; waiting 0 0 0 0; queued 0, dropped 0"); }
void nw_wifi_ring_state(char *b, int n) { g_samples++; snprintf(b, (size_t)n, "exc 0 rel 0 st 0 dmaerr 0/-1 txc 0/0/0; free mon 0 mac 0/0 idle 0; relsrc 0 0 0 0"); }
void nw_wifi_rx_brief(char *b, int n) { g_samples++; snprintf(b, (size_t)n, "reo 4294967295 err 99999 free 4095 wait 9999 irq 99999"); }
void nw_wifi_rx_groups(char *b, int n) { g_samples++; snprintf(b, (size_t)n, "irq 0=99999e 1=99999e 2=99999e 3=99999es 4=99999ep 5=99999e 6=99999e"); }
#endif
