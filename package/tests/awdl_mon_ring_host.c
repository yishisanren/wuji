/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* ath12k's monitor destination ring (wifi7/dp_mon.c with patches/Ath12kWifi applied): whatever an entry holds, the ring is walked to its end,
 * each buffer and link descriptor is given back once at most, and an MPDU that is not whole goes nowhere. scripts/check-awdl-bridge-host.py cuts the functions out into mon_ring.inc.
 * With a file name: what the driver does with a good ring, one line a step, the same as before the patch; this file is built with both. */
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
typedef uint8_t u8; typedef int8_t s8; typedef int32_t s32; typedef uint16_t u16; typedef uint32_t u32, __le32; typedef uint64_t u64, dma_addr_t;
#define le32_get_bits(v, m) (((v) & (m)) / ((m) & -(m)))
#define u32_get_bits le32_get_bits
#define lengthof(a) (sizeof(a) / sizeof(*(a)))
static unsigned g_checks; static int g_line; static FILE *g_out;
#define FAIL(...) do { fprintf(stderr, "FAIL line %d: ", g_line); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); exit(1); } while (0)
#define CHECK(c) do { g_line = __LINE__; g_checks++; if (!(c)) FAIL("%s", #c); } while (0)
#define EQ(a, b) do { long long a_ = (long long)(a), b_ = (long long)(b); g_line = __LINE__; g_checks++; if (a_ != b_) FAIL("%s is %lld, not %s = %lld", #a, a_, #b, b_); } while (0)
#define say(...) do { if (g_out) fprintf(g_out, __VA_ARGS__); } while (0)

typedef int spinlock_t;
static void spin_lock_bh(int *l) { if (*l) FAIL("the lock is taken twice"); *l = 1; }
static void spin_unlock_bh(int *l) { if (!*l) FAIL("the lock is not held"); *l = 0; }
struct list_head { struct list_head *next, *prev; };
#define LIST_HEAD(n) struct list_head n = { &n, &n }
static void list_add_tail(struct list_head *e, struct list_head *h) { if (e->next) FAIL("a buffer goes back to the free list twice"); e->prev = h->prev; e->next = h; h->prev->next = e; h->prev = e; }

struct sk_buff { struct sk_buff *next; u8 *data; u32 len; struct { u64 paddr; bool unmapped; } cb; bool freed; };
struct ath12k_skb_rxcb { u64 paddr; bool unmapped; };
#define ATH12K_SKB_RXCB(s) ((struct ath12k_skb_rxcb *)&(s)->cb)
#define skb_tailroom(s) 0
#define DMA_FROM_DEVICE 0
#define GFP_ATOMIC 0
#define dma_unmap_single(dev, addr, len, dir) say("unmap %llx\n", (unsigned long long)(addr))
static unsigned g_freed;
static void dev_kfree_skb_any(struct sk_buff *s) { if (s->freed) FAIL("a buffer is freed twice"); s->freed = true; g_freed++; say("free %llx\n", (unsigned long long)s->cb.paddr); }

enum { HAL_REO_ENTR_RING_INFO1_RXDMA_PUSH_REASON = 3, HAL_REO_ENTR_RING_INFO1_RXDMA_ERROR_CODE = 0x7c, HAL_REO_DEST_RING_PUSH_REASON_ERR_DETECTED = 0,
  HAL_REO_ENTR_RING_RXDMA_ECODE_OVERFLOW_ERR = 0, HAL_REO_ENTR_RING_RXDMA_ECODE_MPDU_LEN_ERR = 1, HAL_REO_ENTR_RING_RXDMA_ECODE_FLUSH_REQUEST_ERR = 13,
  DP_LINK_DESC_BANK_MASK = 7, HAL_WBM_REL_BM_ACT_PUT_IN_IDLE = 1, HAL_RX_NUM_MSDU_DESC = 6, RX_MSDU_DESC_INFO0_MSDU_CONTINUATION = 8, RX_MON_STATUS_BASE_BUF_SIZE = 2048,
  RXDMA_DATA_DMA_BLOCK_SIZE = 128, DP_PPDU_STATUS_START = 0, BANK_AT = 0x10000, LINKS = 2048, ATH12K_FLAG_EXT_IRQ_ENABLED = 3 };
struct ath12k_buffer_addr { u64 paddr; u32 cookie, rbm; };
struct hal_reo_entrance_ring { struct ath12k_buffer_addr link; u32 msdus, info1; };
struct hal_rx_msdu_desc_info { u32 msdu_flags, msdu_len; };
struct hal_rx_msdu_list { struct hal_rx_msdu_desc_info msdu_info[6]; u64 paddr[6]; u32 sw_cookie[6]; u8 rbm[6]; };
struct hal_rx_msdu_link { struct ath12k_buffer_addr buf_addr_info; struct { u64 paddr; u32 cookie, flags, len; } msdu[3]; };      /* half as many as there are really */
struct hal_rx_desc { u32 valid, ppdu; };
struct ath12k_rx_desc_info { struct list_head list; struct sk_buff *skb; };
struct dp_mon_mpdu { struct list_head list; struct sk_buff *head, *tail; u32 err_bitmap; u8 decap_format; };
struct ath12k_pdev_mon_stats { u32 dest_mpdu_drop, dup_mon_linkdesc_cnt, dup_mon_buf_cnt, dest_mon_not_reaped, dest_mon_stuck, dest_mpdu_done, dest_ppdu_done; };
struct ppdu { u32 ppdu_id, freq; u8 rssi_comb; };
#define hal_rx_mon_ppdu_info ppdu
struct ieee80211_rx_status { int unused; }; struct ieee80211_channel { u32 center_freq; }; struct ieee80211_hdr { u16 seq_ctrl; };
struct ath12k_mon_data { int mon_lock; u64 mon_last_linkdesc_paddr; u32 mon_last_buf_cookie, mon_ppdu_status, err_bitmap; u8 decap_format; struct ppdu mon_ppdu_info; struct ath12k_pdev_mon_stats rx_mon_stats; };
struct ath12k_pdev_dp { struct ath12k_mon_data mon_data; struct ieee80211_rx_status rx_status; struct ath12k_dp *dp; };
struct dp_link_desc_bank { void *vaddr; dma_addr_t paddr; u32 size; };
struct hal_srng { int lock; struct { struct { u32 tp, cached_hp; } dst_ring; } u; u32 hp, size; struct hal_reo_entrance_ring *ring; };
struct dp_srng { void *vaddr; u32 ring_id; };
struct ath12k_dp { struct dp_link_desc_bank link_desc_banks[8]; struct dp_srng rxdma_err_dst_ring[2]; u32 mon_dest_ring_stuck_cnt; int rx_refill_buf_ring; void *hal; };
struct params { int num_rxdma_dst_ring; bool rxdma1_enable; };
struct ath12k_base { struct ath12k_dp *dp; void *dev; unsigned long dev_flags; const struct params *hw_params; struct { u32 hal_desc_sz; struct hal_srng srng_list[1]; } hal; struct { int svc_map; } wmi_ab; };
struct ath12k { struct ath12k_base *ab; struct ath12k_pdev_dp dp; bool monitor_started; struct { u32 roc_freq; } scan; int data_lock; struct ieee80211_channel *rx_channel; };
struct napi_struct { int unused; };
#define ath12k_ab_to_dp(ab) ((ab)->dp)
enum { ATH12K_DBG_DATA };
#define ath12k_dbg(ab, m, ...) ((void)(ab))
void nw_awdl_mon_dbg(u32 idx, u32 val) { (void)idx; (void)val; }
static unsigned g_fate[3], g_fates, g_fate_bufs;                 /* what became of each entry: dropped, AWDL's own, given back; and the buffers of them all */
void nw_awdl_diag_mpdu(int fate, unsigned bufs) { g_fates++; g_fate[fate == 1 || fate == 2 ? fate : 0]++; g_fate_bufs += bufs; }

/* the hardware's memory: 1024 entries, a bank of link descriptors, and buffers with a descriptor each. It fills them in the order it got them;
 * one that comes back goes out again with a new buffer at a new address, under the same cookie. */
static struct hal_reo_entrance_ring g_ring[1024]; static struct hal_rx_msdu_link g_link[LINKS]; static u8 g_back[LINKS];
static struct sk_buff g_skb[4096]; static struct hal_rx_desc g_desc[4096]; static struct ath12k_rx_desc_info g_info[4096]; static unsigned g_bufs, g_links;
static u32 g_posted[4096]; static unsigned g_posts;
static int g_no_memory, g_rcu, g_heard; static unsigned g_delivered, g_msdus, g_replenished;
static struct ath12k_rx_desc_info *ath12k_dp_get_rx_desc(struct ath12k_dp *dp, u32 cookie) { (void)dp; return cookie < lengthof(g_info) ? &g_info[cookie] : NULL; }
static void ath12k_wifi7_hal_rx_reo_ent_buf_paddr_get(void *e, dma_addr_t *paddr, u32 *cookie, struct ath12k_buffer_addr **a, u8 *rbm, u32 *n) {
  struct hal_reo_entrance_ring *r = e; *paddr = r->link.paddr; *cookie = r->link.cookie; *a = &r->link; *rbm = (u8)r->link.rbm; *n = r->msdus; }
static void ath12k_wifi7_hal_rx_buf_addr_info_get(struct ath12k_buffer_addr *a, dma_addr_t *paddr, u32 *cookie, u8 *rbm) { *paddr = a->paddr; *cookie = a->cookie; *rbm = (u8)a->rbm; }
static void ath12k_wifi7_hal_rx_buf_addr_info_set(struct ath12k_buffer_addr *a, dma_addr_t paddr, u32 cookie, u8 rbm) { *a = (struct ath12k_buffer_addr){ paddr, cookie, rbm }; }
static void ath12k_wifi7_hal_rx_msdu_list_get(struct ath12k *ar, void *link, void *list, u16 *n) {
  const struct hal_rx_msdu_link *l = link; struct hal_rx_msdu_list *o = list; (void)ar;
  if ((u8 *)link < (u8 *)g_link || (u8 *)link >= (u8 *)(g_link + LINKS)) FAIL("a link descriptor outside its bank is read");
  for (*n = 0; *n < 3 && l->msdu[*n].paddr; ++*n) { o->paddr[*n] = l->msdu[*n].paddr; o->sw_cookie[*n] = l->msdu[*n].cookie; o->msdu_info[*n] = (struct hal_rx_msdu_desc_info){ l->msdu[*n].flags, l->msdu[*n].len }; } }
static void ath12k_dp_arch_rx_link_desc_return(struct ath12k_dp *dp, struct ath12k_buffer_addr *a, int act) {
  const u64 n = (a->paddr - BANK_AT) / sizeof(g_link[0]); (void)dp; (void)act; if (n >= LINKS) FAIL("a link descriptor of nobody goes back");
  if (g_back[n]++) FAIL("a link descriptor goes back twice"); say("link %llx %u %u\n", (unsigned long long)a->paddr, a->cookie, a->rbm); }
static u32 ath12k_dp_rx_h_l3pad(struct ath12k_base *ab, struct hal_rx_desc *d) { (void)ab; return d->valid ? 2 : 0; }
static bool ath12k_wifi7_dp_rxdesc_mpdu_valid(struct ath12k_base *ab, struct hal_rx_desc *d) { (void)ab; return d->valid; }
static u32 ath12k_dp_rxdesc_get_ppduid(struct ath12k_base *ab, struct hal_rx_desc *d) { (void)ab; return d->ppdu; }
static int ath12k_dp_pkt_set_pktlen(struct sk_buff *s, u32 len) { if (len > 2500) return -12; s->len = len; return 0; }
static void ath12k_hal_srng_access_begin(struct ath12k_base *ab, struct hal_srng *s) { (void)ab; s->u.dst_ring.cached_hp = s->hp; }
static void ath12k_hal_srng_access_end(struct ath12k_base *ab, struct hal_srng *s) { (void)ab; say("tail %u\n", s->u.dst_ring.tp); }
static void *ath12k_hal_srng_dst_peek(struct ath12k_base *ab, struct hal_srng *s) { (void)ab; return s->u.dst_ring.tp == s->u.dst_ring.cached_hp ? NULL : &s->ring[s->u.dst_ring.tp]; }
static void *ath12k_hal_srng_dst_get_next_entry(struct ath12k_base *ab, struct hal_srng *s) { void *e = ath12k_hal_srng_dst_peek(ab, s); if (e) s->u.dst_ring.tp = (s->u.dst_ring.tp + 1) % s->size; return e; }
static void post(u32 cookie) {
  static u64 fresh = 0x900000; if (g_posts == 0) fresh = 0x900000;
  g_skb[cookie] = (struct sk_buff){ .data = (u8 *)&g_desc[cookie], .len = 2048, .cb = { fresh += 4096, false } }; g_info[cookie].skb = &g_skb[cookie]; g_posted[g_posts++ % lengthof(g_posted)] = cookie; }
static int ath12k_dp_rx_bufs_replenish(struct ath12k_dp *dp, int *ring, struct list_head *used, int n) {
  int have = 0; (void)dp; (void)ring; for (struct list_head *e = used->next, *next; e != used; e = next) { next = e->next; e->next = e->prev = NULL; have++; if (((struct ath12k_rx_desc_info *)e)->skb) FAIL("a buffer in use goes to the free list"); post((u32)((struct ath12k_rx_desc_info *)e - g_info)); }
  EQ(have, n); g_replenished += (unsigned)n; say("replenish %d\n", n); return n; }
#define kzalloc_obj(o, f) (g_no_memory ? NULL : calloc(1, sizeof(o)))
#define kfree free
static int ath12k_wifi7_dp_mon_rx_deliver(struct ath12k_pdev_dp *dp, struct dp_mon_mpdu *m, struct ppdu *p, struct napi_struct *napi) {
  struct sk_buff *last = NULL; (void)dp; if (!napi && !g_rcu) FAIL("mac80211 gets a frame outside of RCU"); g_heard = (int)p->freq + p->rssi_comb; say("mpdu ppdu %u err %u decap %u:", p->ppdu_id, m->err_bitmap, m->decap_format); g_delivered++;
  for (struct sk_buff *s = m->head, *next; s; s = next) { next = s->next; if (s->freed) FAIL("a buffer that was freed is delivered"); say(" %llx/%u", (unsigned long long)s->cb.paddr, s->len); s->freed = true; g_msdus++; last = s; }
  if (last != m->tail) FAIL("the tail is not the last buffer"); say("\n"); return 2; }
#define test_bit(n, m) (*(m) >> (n) & 1)
#define rcu_read_lock() (g_rcu++)
#define rcu_read_unlock() (g_rcu--)
#include "mon_ring.inc"
#undef test_bit
#ifndef HAVE_DRAIN                         /* the driver as it was: nothing looks at the ring but the end of a PPDU in the status ring */
static int ath12k_wifi7_dp_mon_drain(struct ath12k *ar) { (void)ar; return 0; }
#endif

static struct params g_params = { 1, false }; static struct ath12k_dp g_dp; static struct ath12k_base g_ab; static struct ath12k g_ar; static struct napi_struct g_napi;
#define srng g_ab.hal.srng_list[0]
static void reset(void) {
  memset(g_back, 0, sizeof(g_back)); memset(g_link, 0, sizeof(g_link)); memset(g_skb, 0, sizeof(g_skb)); memset(g_info, 0, sizeof(g_info)); memset(g_desc, 0, sizeof(g_desc)); memset(g_ring, 0, sizeof(g_ring)); g_bufs = g_links = g_posts = g_delivered = g_msdus = g_replenished = g_freed = g_fates = g_fate_bufs = 0; memset(g_fate, 0, sizeof(g_fate)); for (u32 i = 0; i < lengthof(g_skb); i++) post(i);
  g_dp = (struct ath12k_dp){ .link_desc_banks = { { g_link, BANK_AT, sizeof(g_link) } }, .rxdma_err_dst_ring = { { g_ring, 0 } } }; g_no_memory = 0;
  g_ab = (struct ath12k_base){ .dp = &g_dp, .hw_params = &g_params, .dev_flags = 1ul << ATH12K_FLAG_EXT_IRQ_ENABLED, .hal = { .hal_desc_sz = 300 } }; g_ar = (struct ath12k){ .ab = &g_ab }; srng.size = lengthof(g_ring); srng.ring = g_ring;
}
static u64 at(unsigned link) { return BANK_AT + link * sizeof(g_link[0]); }
static unsigned g_per = 3;                 /* MSDUs in each link descriptor */
/* an entry with an MPDU of so many MSDUs; its first link descriptor. bad: in its buffer descriptor */
static unsigned mpdu(unsigned msdus, unsigned ppdu, bool bad, u32 info1) {
  const unsigned first = g_links % LINKS; unsigned l = first;
  for (unsigned i = 0; i < msdus; i++) {
    if (i && i % g_per == 0) { g_links++; g_link[l].buf_addr_info = (struct ath12k_buffer_addr){ at(g_links % LINKS), 0, 3 }; l = g_links % LINKS; }
    if (i % g_per == 0) { memset(&g_link[l], 0, sizeof(g_link[l])); g_back[l] = 0; }
    if (g_bufs == g_posts) FAIL("no buffers left"); const unsigned b = g_posted[g_bufs++ % lengthof(g_posted)]; g_desc[b] = (struct hal_rx_desc){ !bad, ppdu };
    g_link[l].msdu[i % g_per].paddr = g_skb[b].cb.paddr; g_link[l].msdu[i % g_per].cookie = b; g_link[l].msdu[i % g_per].len = 100 + i; }
  g_links++;
  g_ring[srng.hp] = (struct hal_reo_entrance_ring){ { at(first), 0, 3 }, msdus, info1 }; srng.hp = (srng.hp + 1) % srng.size;
  return first;
}
static void again(unsigned entry) { g_ring[srng.hp] = g_ring[entry]; srng.hp = (srng.hp + 1) % srng.size; }       /* the hardware tells it once more */
static bool kept(unsigned link, unsigned i) { const u32 c = g_link[link].msdu[i].cookie; return g_info[c].skb && !g_info[c].list.next && !g_skb[c].freed && !g_skb[c].cb.unmapped; }      /* still the hardware's */
static u32 process(u32 quota) { const u32 n = ath12k_wifi7_dp_rx_mon_dest_process(&g_ar, 0, quota, &g_napi); EQ(srng.lock + g_ar.dp.mon_data.mon_lock, 0); return n; }
static unsigned waiting(void) { return (srng.hp + srng.size - srng.u.dst_ring.tp) % srng.size; }
static unsigned free_bufs(void) { return g_posts - g_bufs; }     /* the hardware's own, to receive into */
static bool empty(void) { return srng.u.dst_ring.tp == srng.hp; }
/* A long upload while AWDL stays on en0's channel for 36 ms in every 1048, and stops after `awdl` ms. All that comes back are the access point's
 * TCP acknowledgements, nine to an A-MSDU, one of those a millisecond. During a stay they go to the monitor ring, otherwise to REO, which hands its
 * buffers back at once. Nobody else is on the air, so the status ring tells of no PPDU. The worker comes by every 8 ms. The second in which
 * en0 received nothing, 0: there was none. */
static unsigned flood(unsigned awdl, unsigned ms, unsigned *most) {
  unsigned heard = 0; *most = 0; reset();
  for (unsigned t = 0; t < ms; t++) {
    const bool room = free_bufs() >= 9 && waiting() < srng.size - 1;
    if (t < awdl && t % 1048 < 36) { if (room) mpdu(9, 0, false, 1); } else heard += free_bufs() >= 9;
    if (waiting() > *most) *most = waiting();
    if (t % 8 == 7) { const unsigned had = g_msdus; if (ath12k_wifi7_dp_mon_drain(&g_ar) < 0) FAIL("less than nothing was taken"); heard += (g_msdus - had) / 9; }
    if (t % 1000 == 999) { if (!heard) return t / 1000 + 1; heard = 0; } }
  return 0; }
static void hung(int s) { static const char m[] = "FAIL: the ring is never walked to its end\n"; (void)s; if (write(2, m, sizeof(m) - 1) < 0) {} _exit(1); }

/* what becomes of a taken MPDU, by the driver's own function up to where mac80211's monitor interfaces would get it: one word for each */
enum { DP_RX_DECAP_TYPE_RAW, DP_RX_DECAP_TYPE_NATIVE_WIFI, DP_RX_DECAP_TYPE_ETHERNET2_DIX, HAL_RX_MPDU_ERR_FCS = 1, FCS_LEN = 4, WMI_TLV_SERVICE_HW_DB2DBM_CONVERSION_SUPPORT = 0 };
struct hal_rx_desc_data { struct ieee80211_rx_status *rx_status; u8 l3_pad_bytes, decap_type, tid; u32 err_bitmap; bool is_mcbc, seq_ctl_valid; u16 seq_no, peer_id; };
static struct { u8 decap; bool bad_fcs, awdl, data, off, dup; unsigned lost; } g_way; static unsigned g_given, g_hooks;       /* lost: bits, those the normal path does not take */
#define ath12k_pdev_dp_to_ar(d) (&g_ar)
#define test_bit(n, m) ((void)(m), 1)
#define ath12k_pdev_get_noise_floor(ar) (-95)
#define le16_to_cpu(v) (v)
#define kmalloc(n, f) malloc(n)
#define ktime_get_ns() 5ull
static void ath12k_dp_extract_rx_desc_data(void *hal, struct hal_rx_desc_data *i, struct hal_rx_desc *a, struct hal_rx_desc *b) { (void)hal; (void)a; (void)b; i->decap_type = g_way.decap; i->err_bitmap = g_way.bad_fcs; i->seq_ctl_valid = true; i->seq_no = 7; }
static void ath12k_dp_rx_desc_get_dot11_hdr(void *hal, struct hal_rx_desc *d, struct ieee80211_hdr *h) { (void)hal; (void)d; h->seq_ctrl = 7 << 4; }
static bool ath12k_wifi7_awdl_reinject_is_dup(u16 peer, u8 tid, u16 seq, u64 now) { (void)peer; (void)tid; (void)seq; (void)now; return g_way.dup; }
int ath12k_wifi7_dp_rx_awdl_reinject(struct ath12k_pdev_dp *d, struct napi_struct *n, struct sk_buff *s) { (void)d; (void)n; dev_kfree_skb_any(s); return g_way.lost >> g_given++ & 1u ? -22 : 0; }
static int g_active = 1; int nw_awdl_bridge_is_active(void) { return g_active; }
void nw_awdl_mon_stat_hook(u32 ppdu, u32 mpdu) { (void)ppdu; (void)mpdu; }
int nw_awdl_is_action_frame(const u8 *f, size_t n) { (void)f; (void)n; return g_way.awdl; }
int nw_awdl_diag_gate(unsigned int src, const u8 *f, size_t n, u32 freq) { (void)src; (void)freq; return nw_awdl_is_action_frame(f, n); }
void nw_awdl_diag_early(unsigned int src, int fcs, int shape) { (void)src; (void)fcs; (void)shape; }
int nw_awdl_mgmt_rx_hook(const u8 *f, size_t n, u32 freq, s8 rssi, u64 us) { (void)f; (void)n; (void)freq; (void)rssi; (void)us; g_hooks++; return 0; }
int nw_awdl_is_data_frame(const u8 *f, size_t n) { (void)f; (void)n; return g_way.data; }
int nw_awdl_data_rx_hook(const u8 *f, size_t n, u32 freq, s8 rssi) { (void)f; (void)n; (void)freq; (void)rssi; g_hooks++; return 0; }
int nw_awdl_rxcfg_reinject(void) { return !g_way.off; }
#pragma clang diagnostic ignored "-Wunused-variable"
#pragma clang diagnostic ignored "-Wunused-but-set-variable"
#include "mon_deliver.inc"
static void fates(void) {
  enum { RAW = DP_RX_DECAP_TYPE_RAW, WIFI = DP_RX_DECAP_TYPE_NATIVE_WIFI, ETH = DP_RX_DECAP_TYPE_ETHERNET2_DIX, OURS = 1, BACK = 2, GONE = 0 };
  static const struct { u8 decap; bool bad_fcs, awdl, data, off, dup; unsigned lost, bufs, len; int fate; unsigned hooks, given; } way[] = {
    { RAW, 0, 1, 0, 0, 0, 0, 1, 400, OURS, 1, 0 }, { RAW, 0, 0, 1, 0, 0, 0, 1, 400, OURS, 1, 0 }, { RAW, 0, 0, 0, 0, 0, 0, 1, 400, GONE, 0, 0 }, { WIFI, 0, 0, 0, 0, 0, 0, 1, 400, BACK, 0, 1 },
    { RAW, 0, 1, 0, 0, 0, 0, 2, 400, OURS, 1, 0 }, { RAW, 0, 0, 1, 0, 0, 0, 2, 400, OURS, 1, 0 }, { WIFI, 0, 0, 0, 0, 0, 0, 2, 400, BACK, 0, 2 }, { RAW, 0, 0, 0, 0, 0, 0, 2, 400, GONE, 0, 0 }, { RAW, 0, 1, 0, 0, 0, 0, 2, 1700, GONE, 0, 0 },
    /* en0's own, unpacked already: counted as odd, given back, and that is all that became of it */
    { ETH, 0, 0, 0, 0, 0, 0, 1, 400, BACK, 0, 1 }, { ETH, 1, 0, 0, 0, 0, 0, 1, 400, GONE, 0, 0 }, { ETH, 0, 0, 0, 1, 0, 0, 1, 400, GONE, 0, 0 }, { ETH, 0, 0, 0, 0, 1, 0, 1, 400, GONE, 0, 0 },
    { ETH, 0, 0, 0, 0, 0, 1, 1, 400, GONE, 0, 1 }, { ETH, 0, 0, 0, 0, 0, 1, 3, 400, BACK, 0, 3 }, { ETH, 0, 0, 0, 0, 0, 4, 3, 400, BACK, 0, 3 }, { ETH, 0, 0, 0, 0, 0, 7, 3, 400, GONE, 0, 3 } };
  static u8 data[3][2048]; g_ab.hal.hal_desc_sz = 300; g_ar.dp.dp = &g_dp;
  for (unsigned w = 0; w < lengthof(way); w++) {
    struct sk_buff s[3] = { 0 }; for (unsigned i = 0; i < way[w].bufs; i++) { s[i].data = data[i]; s[i].len = way[w].len; if (i) s[i - 1].next = &s[i]; }
    struct dp_mon_mpdu m = { .head = s, .tail = &s[way[w].bufs - 1] }; struct ppdu p = { 1, 5220, 0 }; g_way.decap = way[w].decap; g_way.bad_fcs = way[w].bad_fcs; g_way.awdl = way[w].awdl; g_way.data = way[w].data; g_way.off = way[w].off; g_way.dup = way[w].dup; g_way.lost = way[w].lost; g_given = g_hooks = g_freed = 0;
    const int fate = deliver_for_real(&g_ar.dp, &m, &p, &g_napi); if (fate != way[w].fate) FAIL("way %u: %d, not %d", w, fate, way[w].fate); EQ(g_hooks, way[w].hooks); EQ(g_given, way[w].given); EQ(g_freed, way[w].bufs); EQ(g_ar.data_lock, 0); }
}

int main(int argc, char **argv) {
  signal(SIGALRM, hung); alarm(5);
  if (argc > 1 && !strcmp(argv[1], "flood")) { unsigned most; const unsigned dead = flood(30000, 60000, &most);
    if (dead) printf("nothing received from second %u on, %u entries wait with %u buffers, the hardware has %u left\n", dead, waiting(), 9 * waiting(), free_bufs()); else printf("received in each of 60 seconds, at most %u entries waited, the hardware has %u buffers\n", most, free_bufs());
    return 0; }
  if (argc > 1) {                          /* what comes in a day: MPDUs of any size, with bad ones among them, taken in any portions */
    g_out = fopen(argv[1], "w"); reset(); u32 seed = 7;
    for (int i = 0; i < 6000; i++) {
      seed = seed * 1103515245u + 12345u; const unsigned r = seed >> 16; static const u32 why[] = { 1, 1, 1, 0 << 2, 1 << 2, 13 << 2, 3 << 2 };
      if (((srng.hp + 1) % srng.size) != srng.u.dst_ring.tp && ((srng.hp + srng.size - srng.u.dst_ring.tp) % srng.size) < 20) { const unsigned l = mpdu(1 + (r & 7 ? 0 : r >> 3 & 7), i / 3, r % 41 == 0, why[r % 7]); if (r % 13 == 0 && g_link[l].msdu[1].paddr && !g_link[l].msdu[2].paddr) { g_link[l].msdu[0].flags = RX_MSDU_DESC_INFO0_MSDU_CONTINUATION; g_link[l].msdu[1].len = 2000; g_ring[(srng.hp + srng.size - 1) % srng.size].msdus--; } }
      if (r % 3 == 0) say("reaped %u\n", process(r >> 5 & 15)); }
    const struct ath12k_pdev_mon_stats *s = &g_ar.dp.mon_data.rx_mon_stats; fprintf(g_out, "%u %u %u %u %u %u\n", s->dest_mpdu_drop, s->dup_mon_linkdesc_cnt, s->dest_mon_not_reaped, s->dest_mon_stuck, s->dest_mpdu_done, s->dest_ppdu_done);
    return fclose(g_out);
  }
  /* a full ring, in one go and in portions */
  for (u32 quota = 0; quota <= 64; quota += 64) { reset(); for (int i = 0; i < 1023; i++) { mpdu(1, 5, false, 1); if (g_links > 120) { while (!empty()) process(quota); } } while (!empty()) CHECK(process(quota) > 0); EQ(g_delivered, 1023); EQ(g_replenished, 1023); EQ(g_freed, 0); }
  reset(); srng.hp = 1000; srng.u.dst_ring.tp = 1000; mpdu(1, 1, false, 1); for (int i = 1; i < 1023; i++) { g_ring[srng.hp] = g_ring[1000]; srng.hp = (srng.hp + 1) % 1024; } EQ(process(0), 1023); CHECK(empty()); EQ(g_delivered, 1); EQ(g_replenished, 1);      /* 1022 times the same */
  EQ(g_fates, 1023); EQ(g_fate[2], 1); EQ(g_fate[0], 1022);
  /* entries that give nothing, more than sixteen of them, and good ones after them: without a link descriptor, with an empty one, with one outside its bank or in a bank that is not there, with buffers that are not there */
  for (int kind = 0; kind < 7; kind++) for (int started = 0; started < 2; started++) for (unsigned n = 1; n <= 60; n += 59) {
    reset(); g_ar.monitor_started = started; g_ar.dp.mon_data.mon_ppdu_info.ppdu_id = 9; g_ar.dp.mon_data.mon_last_buf_cookie = ~0u;
    for (unsigned i = 0; i < n; i++) {
      const unsigned e = srng.hp, l = mpdu(1, 9, false, 1);
      if (kind == 0) g_ring[e].link.paddr = 0; else if (kind == 1) g_link[l].msdu[0].paddr = 0; else if (kind == 2) g_ring[e].link.paddr = BANK_AT + sizeof(g_link); else if (kind == 3) g_ring[e].link.cookie = 5;
      else if (kind == 4) g_link[l].msdu[0].cookie = 1u << 20; else if (kind == 5) g_info[g_link[l].msdu[0].cookie].skb = NULL; else g_ring[e] = (struct hal_reo_entrance_ring){ 0 }; }
    for (int i = 0; i < 3; i++) mpdu(2, 9, false, 1);
    EQ(process(0), n + 3); CHECK(empty()); EQ(g_delivered, 3); EQ(g_msdus, 6); EQ(g_replenished, 6); EQ(g_freed, 0); EQ(g_fate[2], started ? 0 : 3); EQ(g_fate[0], started ? 0 : n); }
  /* one buffer in the middle of an MPDU is missing, nobody's, another one's or too long, the last one too; or the second link descriptor is empty, or leads back to the first: none of it goes on */
  for (int kind = 0; kind < 9; kind++) for (int again = 0; again < 2; again++) {
    reset(); const unsigned l = mpdu(7, 3, false, 1);
    if (kind == 0) g_info[g_link[l].msdu[1].cookie].skb = NULL; else if (kind == 1) g_link[l].msdu[1].cookie = 1u << 20; else if (kind == 2) g_link[l].msdu[1].paddr ^= 64; else if (kind == 3) g_link[l].msdu[1].len = 9000;
    else if (kind == 4) memset(g_link[l + 1].msdu, 0, sizeof(g_link[0].msdu)); else if (kind == 5) g_link[l + 1].buf_addr_info.paddr = at(l); else if (kind == 6) g_info[g_link[l + 1].msdu[2].cookie].skb = NULL; else if (kind == 7) g_link[l].buf_addr_info.paddr = 1; else g_link[l + 2].msdu[0].len = 9000;
    mpdu(1, 3, false, 1); process(0); CHECK(empty()); EQ(g_delivered, 1); EQ(g_msdus, 1); EQ(g_freed + g_msdus, g_replenished); EQ(g_fate[2], 1); EQ(g_fate[0], 1); if (kind < 3) CHECK(!g_back[l] && kept(l, 0) && kept(l, 2));
    if (again) { g_ar.dp.mon_data.mon_last_linkdesc_paddr = 0; srng.u.dst_ring.tp = 0; process(0); CHECK(empty()); } }              /* the hardware tells it twice: nothing goes back twice */
  /* no memory: the entry is used up all the same */
  reset(); mpdu(3, 3, false, 1); mpdu(1, 3, false, 1); g_no_memory = 1; process(0); CHECK(empty()); EQ(g_freed + g_msdus, 4); EQ(g_replenished, 4);
  /* the same entry again, one at a time: by then its buffers are out again, at other addresses. Nothing goes back twice, and what is out stays there */
  for (unsigned n = 1; n <= 7; n += 2) { reset(); const unsigned l = mpdu(n, 3, false, 1); EQ(process(1), 1); EQ(g_msdus, n); for (int i = 0; i < 20; i++) again(0); while (!empty()) process(1);
    EQ(g_delivered, 1); EQ(g_replenished, n); EQ(g_freed, 0); for (unsigned i = 0; i < n; i++) CHECK(kept(l + i / 3, i % 3)); EQ(g_fate[0], 20); mpdu(1, 3, false, 1); process(1); EQ(g_delivered, 2); }
  /* a link descriptor that leads to itself, with a buffer that is not its own, or its own and a count that wants more; one that has a buffer twice */
  reset(); { const unsigned l = mpdu(1, 3, false, 1); g_link[l].msdu[0].paddr ^= 64; g_link[l].buf_addr_info = g_ring[0].link; process(0); CHECK(empty() && !g_back[l] && kept(l, 0)); EQ(g_delivered + g_replenished + g_freed, 0); }
  for (u32 why = 0; why < 2; why++) { reset(); const unsigned l = mpdu(1, 3, false, why); g_ring[0].msdus = 2; g_link[l].buf_addr_info = g_ring[0].link; process(0); CHECK(empty()); EQ(g_back[l], 1); EQ(g_delivered, 0); EQ(g_freed, 1); EQ(g_replenished, 1); }
  reset(); { const unsigned l = mpdu(3, 3, false, 1); g_link[l].msdu[1] = g_link[l].msdu[0]; process(0); CHECK(empty() && !g_back[l] && kept(l, 0) && kept(l, 2)); EQ(g_delivered + g_replenished + g_freed, 0); }
  /* two that lead to each other */
  for (u32 why = 0; why < 2; why++) { reset(); const unsigned l = mpdu(6, 3, false, why); g_ring[0].msdus = 60; g_link[l + 1].buf_addr_info = g_ring[0].link; process(0); CHECK(empty()); EQ(g_back[l], 1); EQ(g_back[l + 1], 1); EQ(g_delivered, 0); EQ(g_freed, 6); EQ(g_replenished, 6); }
  /* 64 link descriptors are followed, not one more: a part is not passed on as an MPDU */
  g_per = 1; reset(); mpdu(64, 3, false, 1); process(0); EQ(g_delivered, 1); EQ(g_msdus, 64);
  reset(); { const unsigned l = mpdu(65, 3, false, 1); process(0); CHECK(empty() && !g_back[l + 64] && kept(l + 64, 0)); EQ(g_delivered, 0); EQ(g_freed, 64); EQ(g_replenished, 64); } g_per = 3;
  /* nor one whose count says that something is missing, or was wrong all along; nor one that ends within an MSDU */
  for (unsigned n = 1; n <= 7; n++) { reset(); mpdu(n, 3, false, 1); g_ring[0].msdus = n + 1; process(0); CHECK(empty()); EQ(g_delivered, 0); EQ(g_freed, n); EQ(g_replenished, n); }
  reset(); mpdu(3, 3, false, 1); g_ring[0].msdus = 2; process(0); EQ(g_delivered, 0); EQ(g_freed, 3);
  reset(); { const unsigned l = mpdu(2, 3, false, 1); g_link[l].msdu[1].flags = RX_MSDU_DESC_INFO0_MSDU_CONTINUATION; g_ring[0].msdus = 1; process(0); EQ(g_delivered, 0); EQ(g_freed, 2); }
  /* two MSDUs in two buffers each, and another one after them: each has its own length */
  reset(); { const unsigned l = mpdu(5, 3, false, 1); g_link[l].msdu[0].flags = g_link[l].msdu[2].flags = RX_MSDU_DESC_INFO0_MSDU_CONTINUATION; g_link[l].msdu[1].len = g_link[l + 1].msdu[0].len = 2000; g_ring[0].msdus = 3; char *text = NULL; size_t n = 0; g_out = open_memstream(&text, &n);
    process(0); fclose(g_out); g_out = NULL; EQ(g_delivered, 1); EQ(g_msdus, 5); const char *at = text; static const char *const len[] = { "/2222 ", "/382 ", "/2222 ", "/382 ", "/406\n" }; for (unsigned i = 0; i < lengthof(len); i++) { at = strstr(at, len[i]); CHECK(at); at++; } free(text); }
  /* the power is gone: the ring reads as zeros, wherever its head seems to be; and no ring at all */
  reset(); for (int i = 0; i < 40; i++) mpdu(1, 1, false, 1); memset(g_ring, 0, sizeof(g_ring)); memset(g_link, 0, sizeof(g_link)); srng.hp = 1023; for (int i = 0; i < 20; i++) process(64); CHECK(empty()); EQ(g_delivered + g_replenished, 0);
  g_dp.rxdma_err_dst_ring[0].vaddr = NULL; srng.hp = 5; EQ(process(64), 0); CHECK(!empty());
  /* a monitor interface: an entry waits for its PPDU's status, and is passed after sixteen others */
  reset(); g_ar.monitor_started = true; g_ar.dp.mon_data.mon_last_buf_cookie = ~0u; g_ar.dp.mon_data.mon_ppdu_info.ppdu_id = 1; mpdu(1, 1, false, 1); mpdu(1, 2, false, 1); EQ(process(0), 1); CHECK(!empty());
  for (int i = 0; i < 40 && !empty(); i++) { g_ar.dp.mon_data.mon_ppdu_info.ppdu_id = 700 + (u32)i; process(0); } CHECK(empty()); EQ(g_delivered, 2);
  reset(); fates(); g_active = 0; fates(); g_active = 1;       /* AWDL is off by the time they are taken: what is en0's is still given back */
  /* a long upload with nobody else on the air, and AWDL goes off in the middle of it */
  { unsigned most; EQ(flood(30000, 60000, &most), 0); CHECK(most <= 8 && empty()); EQ(free_bufs(), lengthof(g_skb)); EQ(g_fate_bufs, g_replenished); }
  /* the hardware has no buffer left, all of them wait in the ring, and AWDL is off: one look is enough, and it goes on from there */
  reset(); g_ar.dp.mon_data.mon_ppdu_info = (struct ppdu){ .ppdu_id = 77, .freq = 2437, .rssi_comb = 40 }; while (free_bufs() >= 9) mpdu(9, 5, false, 1); mpdu(1, 5, false, 1); EQ(free_bufs(), 0); EQ(waiting(), 456);
  g_heard = -1; EQ(ath12k_wifi7_dp_mon_drain(&g_ar), 456); CHECK(empty()); EQ(g_msdus, 4096); EQ(g_freed, 0); EQ(free_bufs(), 4096); EQ(g_heard, 0); EQ(g_rcu, 0);        /* and not on the channel of the last PPDU */
  mpdu(9, 5, false, 1); EQ(ath12k_wifi7_dp_mon_drain(&g_ar), 1); EQ(ath12k_wifi7_dp_mon_drain(&g_ar), 0); EQ(g_msdus, 4105);
  /* not while a monitor interface reads the ring, on hardware with other monitor rings, or while there are none */
  for (int kind = 0; kind < 4; kind++) { reset(); mpdu(1, 0, false, 1); g_ar.monitor_started = kind == 0; g_params.rxdma1_enable = kind == 1; if (kind == 2) g_ab.dev_flags = 0;
    EQ(ath12k_wifi7_dp_mon_drain(&g_ar), kind == 3); EQ(waiting(), kind != 3); g_params.rxdma1_enable = false; }
  printf("PASS: monitor ring (%u checks)\n", g_checks);
}
