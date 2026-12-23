/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* ath12k's monitor destination ring (wifi7/dp_mon.c with patches/Ath12kWifi applied): whatever an entry holds, the ring is walked to its end,
 * each buffer and link descriptor is given back once at most, and an MPDU that is not whole goes nowhere. The rings, the way back of link descriptors, the receive buffers and what
 * src/nw_wifi.c does with them are the driver's and the component's own as well: scripts/check-awdl-bridge-host.py cuts the functions out into the .inc files. The hardware is in here.
 * With a file name: what the driver does with a good ring, one line a step, the same as before the patch; this file is built with both.
 * With WUJI_RIG it has no main(): awdl_bridge_host.c runs the bridge over it, through awdl_rig.h. */
#include <errno.h>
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
#define INIT_LIST_HEAD(l) ((l)->next = (l)->prev = (l))
#define list_empty(l) ((l)->next == (l))
#define list_entry(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define list_first_entry_or_null(l, t, m) (list_empty(l) ? NULL : list_entry((l)->next, t, m))
#define list_for_each(p, l) for (p = (l)->next; p != (l); p = p->next)
#define list_for_each_entry_safe(p, n, l, m) for (p = list_entry((l)->next, typeof(*p), m), n = list_entry(p->m.next, typeof(*p), m); &p->m != (l); p = n, n = list_entry(n->m.next, typeof(*p), m))
static void list_add_tail(struct list_head *e, struct list_head *h) { if (e->next) FAIL("a buffer goes back to the free list twice"); e->prev = h->prev; e->next = h; h->prev->next = e; h->prev = e; }
static void list_del(struct list_head *e) { e->prev->next = e->next; e->next->prev = e->prev; e->next = e->prev = NULL; }
static void list_splice_tail(struct list_head *l, struct list_head *h) { if (list_empty(l)) return; l->next->prev = h->prev; h->prev->next = l->next; l->prev->next = h; h->prev = l->prev; }
static void list_cut_before(struct list_head *l, struct list_head *h, struct list_head *e) {      /* l: what stood before e */
  if (h->next == e) { INIT_LIST_HEAD(l); return; } l->next = h->next; l->prev = e->prev; l->next->prev = l; l->prev->next = l; h->next = e; e->prev = h; }

struct sk_buff { struct sk_buff *next; u8 *data; u32 len; struct { u64 paddr; bool unmapped; } cb; };       /* from malloc(): the sanitizer sees one freed twice or used afterwards */
struct ath12k_skb_rxcb { u64 paddr; bool unmapped; };
#define ATH12K_SKB_RXCB(s) ((struct ath12k_skb_rxcb *)&(s)->cb)
#define skb_tailroom(s) 0
#define DMA_FROM_DEVICE 0
#define GFP_ATOMIC 0
#define dma_unmap_single(dev, addr, len, dir) say("unmap %llx\n", (unsigned long long)(addr))
static unsigned g_freed;
static void dev_kfree_skb_any(struct sk_buff *s) { g_freed++; say("free %llx\n", (unsigned long long)s->cb.paddr); free(s); }

enum { HAL_REO_ENTR_RING_INFO1_RXDMA_PUSH_REASON = 3, HAL_REO_ENTR_RING_INFO1_RXDMA_ERROR_CODE = 0x7c, HAL_REO_DEST_RING_PUSH_REASON_ERR_DETECTED = 0,
  HAL_REO_ENTR_RING_RXDMA_ECODE_OVERFLOW_ERR = 0, HAL_REO_ENTR_RING_RXDMA_ECODE_MPDU_LEN_ERR = 1, HAL_REO_ENTR_RING_RXDMA_ECODE_FLUSH_REQUEST_ERR = 13,
  DP_LINK_DESC_BANK_MASK = 7, HAL_WBM_REL_BM_ACT_PUT_IN_IDLE = 1, HAL_RX_NUM_MSDU_DESC = 6, RX_MSDU_DESC_INFO0_MSDU_CONTINUATION = 8, RX_MON_STATUS_BASE_BUF_SIZE = 2048,
  RXDMA_DATA_DMA_BLOCK_SIZE = 128, DP_PPDU_STATUS_START = 0, BANK_AT = 0x10000, LINKS = 2048, BUFS = 12288, ATH12K_FLAG_EXT_IRQ_ENABLED = 3 };
struct ath12k_buffer_addr { u64 paddr; u32 cookie, rbm; };
struct hal_reo_entrance_ring { struct ath12k_buffer_addr link; u32 msdus, info1; };
struct hal_rx_msdu_desc_info { u32 msdu_flags, msdu_len; };
struct hal_rx_msdu_list { struct hal_rx_msdu_desc_info msdu_info[6]; u64 paddr[6]; u32 sw_cookie[6]; u8 rbm[6]; };
struct hal_rx_msdu_link { struct ath12k_buffer_addr buf_addr_info; struct { u64 paddr; u32 cookie, flags, len; } msdu[6]; };
struct hal_rx_desc { u32 valid, ppdu; u8 decap; u16 seq; };      /* decap: one more than its number, 0: g_way.decap */
struct ath12k_rx_desc_info { struct list_head list; struct sk_buff *skb; u32 cookie; bool in_use; };
struct dp_mon_mpdu { struct list_head list; struct sk_buff *head, *tail; u32 err_bitmap; u8 decap_format; };
struct ath12k_pdev_mon_stats { u32 dest_mpdu_drop, dup_mon_linkdesc_cnt, dup_mon_buf_cnt, dest_mon_not_reaped, dest_mon_stuck, dest_mpdu_done, dest_ppdu_done; };
struct ppdu { u32 ppdu_id, freq; u8 rssi_comb; };
#define hal_rx_mon_ppdu_info ppdu
struct ieee80211_rx_status { int unused; }; struct ieee80211_channel { u32 center_freq; }; struct ieee80211_hdr { u16 seq_ctrl; };
struct ath12k_mon_data { int mon_lock; u64 mon_last_linkdesc_paddr; u32 mon_last_buf_cookie, mon_ppdu_status, err_bitmap; u8 decap_format; struct ppdu mon_ppdu_info; struct ath12k_pdev_mon_stats rx_mon_stats; };
struct ath12k_pdev_dp { struct ath12k_mon_data mon_data; struct ieee80211_rx_status rx_status; struct ath12k_dp *dp; };
struct dp_link_desc_bank { void *vaddr; dma_addr_t paddr; u32 size; };
enum { HAL_SRNG_DIR_SRC, HAL_SRNG_DIR_DST, HAL_SRNG_FLAGS_LMAC_RING = 1 }; enum hal_wbm_rel_bm_act { ACT }; enum hal_rx_buf_return_buf_manager { MGR };
struct hal_srng { int lock; u32 ring_dir, flags, entry_size, ring_size, *ring_base_vaddr; unsigned long timestamp;       /* sizes and ends in words, as the hardware has them */
  struct { struct { u32 tp, cached_hp, last_hp, *hp_addr, *tp_addr; } dst_ring; struct { u32 hp, reap_hp, cached_tp, last_tp, *tp_addr, *hp_addr; } src_ring; } u; };
struct dp_srng { void *vaddr; u32 ring_id; }; struct dp_rxdma_ring { struct dp_srng refill_buf_ring; int bufs_max; };
struct hal_params { enum hal_rx_buf_return_buf_manager rx_buf_rbm; }; struct ath12k_hal { u32 hal_desc_sz; struct hal_srng srng_list[3]; const struct hal_params *hal_params; };
struct ath12k_dp { struct ath12k_base *ab; void *dev; struct ath12k_hal *hal; struct dp_link_desc_bank link_desc_banks[8]; struct dp_srng rxdma_err_dst_ring[2], wbm_desc_rel_ring; u32 mon_dest_ring_stuck_cnt;
  struct dp_rxdma_ring rx_refill_buf_ring; int rx_desc_lock; struct list_head rx_desc_free_list; struct { u32 reo_rx[4][1]; } device_stats; };
struct params { int num_rxdma_dst_ring; bool rxdma1_enable; };
struct ath12k_base { struct ath12k_dp *dp; void *dev; unsigned long dev_flags; const struct params *hw_params; struct ath12k_hal hal; char *mem; struct { int svc_map; } wmi_ab; };
struct ath12k { struct ath12k_base *ab; struct ath12k_pdev_dp dp; bool monitor_started; struct { u32 roc_freq; } scan; int data_lock; struct ieee80211_channel *rx_channel; };
struct napi_struct { int unused; };
#define ath12k_ab_to_dp(ab) ((ab)->dp)
enum { ATH12K_DBG_DATA };
#define ath12k_dbg(ab, m, ...) ((void)(ab))
#ifndef WUJI_RIG
void nw_awdl_mon_dbg(u32 idx, u32 val) { (void)idx; (void)val; }
static unsigned g_fate[4], g_fates, g_fate_bufs;                 /* what became of each entry: dropped, AWDL's own, given back, or dropped as it was an earlier association's; and the buffers of them all */
void nw_awdl_diag_mpdu(int fate, unsigned bufs) { g_fates++; g_fate[fate >= 1 && fate <= 3 ? fate : 0]++; g_fate_bufs += bufs; }
static unsigned g_lost, g_linked, g_looks, g_assoc = 1; static bool g_old; static struct { int left; unsigned taken, bufs, put; } g_end;
void nw_awdl_diag_link(int lost) { ++*(lost ? &g_lost : &g_linked); }
unsigned nw_awdl_ring_assoc(void) { return g_assoc; }
void nw_awdl_ring_begin(void) { g_looks++; }
int nw_awdl_ring_old(void) { return g_old; }
void nw_awdl_ring_end(int left, unsigned taken, unsigned bufs, unsigned put) { if (!g_looks--) FAIL("a look ends that did not begin"); g_end.left = left; g_end.taken = taken; g_end.bufs = bufs; g_end.put = put; }
#endif

/* the hardware's memory: 1024 entries; a bank of link descriptors, and a ring of 64 they come back through; and a ring of 4096 for buffers, 12288 descriptors for them all together. It takes
 * what it is given at once, unless it is held up, and uses link descriptors and buffers in that order. A buffer descriptor that comes back goes out again with a new buffer at a new address. */
enum { MON, FILL, BACK };                  /* the rings */
struct hal_wbm_release_ring { struct ath12k_buffer_addr link; };
static struct hal_reo_entrance_ring g_ring[1024]; static struct hal_rx_msdu_link g_link[LINKS]; static u8 g_back[LINKS], g_hws[BUFS]; static struct hal_wbm_release_ring g_way_back[64]; static struct ath12k_buffer_addr g_fill[4096];
static struct ath12k_rx_desc_info g_info[BUFS]; static u32 g_idle[LINKS], g_posted[BUFS]; static unsigned g_idles, g_links, g_posts, g_bufs, g_put;       /* two queues: how many went in, how many came out */
static u32 g_end_of[6]; static unsigned g_links_go = ~0u, g_memory = ~0u; static bool g_fill_held;       /* so many link descriptors it still takes, so many buffers there still are */
static int g_no_memory, g_rcu, g_heard; static unsigned g_delivered, g_msdus;
static struct ath12k_rx_desc_info *ath12k_dp_get_rx_desc(struct ath12k_dp *dp, u32 cookie) { (void)dp; return cookie < lengthof(g_info) ? &g_info[cookie] : NULL; }
static void ath12k_wifi7_hal_rx_reo_ent_buf_paddr_get(void *e, dma_addr_t *paddr, u32 *cookie, struct ath12k_buffer_addr **a, u8 *rbm, u32 *n) {
  struct hal_reo_entrance_ring *r = e; *paddr = r->link.paddr; *cookie = r->link.cookie; *a = &r->link; *rbm = (u8)r->link.rbm; *n = r->msdus; }
static void ath12k_wifi7_hal_rx_buf_addr_info_get(struct ath12k_buffer_addr *a, dma_addr_t *paddr, u32 *cookie, u8 *rbm) { *paddr = a->paddr; *cookie = a->cookie; *rbm = (u8)a->rbm; }
static void ath12k_wifi7_hal_rx_buf_addr_info_set(struct ath12k_buffer_addr *a, dma_addr_t paddr, u32 cookie, u8 rbm) { *a = (struct ath12k_buffer_addr){ paddr, cookie, rbm }; }
static void ath12k_wifi7_hal_rx_msdu_list_get(struct ath12k *ar, void *link, void *list, u16 *n) {
  const struct hal_rx_msdu_link *l = link; struct hal_rx_msdu_list *o = list; (void)ar;
  if ((u8 *)link < (u8 *)g_link || (u8 *)link >= (u8 *)(g_link + LINKS)) FAIL("a link descriptor outside its bank is read");
  for (*n = 0; *n < 6 && l->msdu[*n].paddr; ++*n) { o->paddr[*n] = l->msdu[*n].paddr; o->sw_cookie[*n] = l->msdu[*n].cookie; o->msdu_info[*n] = (struct hal_rx_msdu_desc_info){ l->msdu[*n].flags, l->msdu[*n].len }; } }
static void ath12k_wifi7_hal_rx_msdu_link_desc_set(struct ath12k_base *ab, struct hal_wbm_release_ring *d, struct ath12k_buffer_addr *a, enum hal_wbm_rel_bm_act act) {
  const u64 n = (a->paddr - BANK_AT) / sizeof(g_link[0]); (void)ab; (void)act; if (n >= LINKS) FAIL("a link descriptor of nobody goes back");
  if (g_back[n]++) FAIL("a link descriptor goes back twice"); d->link = *a; say("link %llx %u %u\n", (unsigned long long)a->paddr, a->cookie, a->rbm); }
static u32 ath12k_dp_rx_h_l3pad(struct ath12k_base *ab, struct hal_rx_desc *d) { (void)ab; return d->valid ? 2 : 0; }
static bool ath12k_wifi7_dp_rxdesc_mpdu_valid(struct ath12k_base *ab, struct hal_rx_desc *d) { (void)ab; return d->valid; }
static u32 ath12k_dp_rxdesc_get_ppduid(struct ath12k_base *ab, struct hal_rx_desc *d) { (void)ab; return d->ppdu; }
static int ath12k_dp_pkt_set_pktlen(struct sk_buff *s, u32 len) { if (len > 2500) return -12; s->len = len; return 0; }
#define lockdep_assert_held(l) do { if (!*(l)) FAIL("a ring is touched without its lock"); } while (0)
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define EXPORT_SYMBOL(f) struct unused
#define dma_rmb() ((void)0)
#define dma_wmb() ((void)0)
#define dma_mb() ((void)0)
#define mb() ((void)0)
#define jiffies 0ul
#define min(a, b) ((a) < (b) ? (a) : (b))
#define DIV_ROUND_UP(a, b) (((a) + (b) - 1) / (b))
static void takes(void);
static void ath12k_hif_write32(struct ath12k_base *ab, unsigned long at, u32 v) { *(u32 *)(ab->mem + at) = v; takes(); }
#include "hal_ring.inc"                    /* hal.c */
static void ath12k_hal_rx_buf_addr_info_set(struct ath12k_hal *hal, struct ath12k_buffer_addr *a, dma_addr_t paddr, u32 cookie, u8 rbm) {
  (void)hal; if (cookie >= BUFS || g_info[cookie].skb->cb.paddr != paddr) FAIL("a buffer goes out under another one's number"); if (g_hws[cookie]++) FAIL("a buffer goes out twice");
  g_put++; say("put %llx %u\n", (unsigned long long)paddr, cookie); *a = (struct ath12k_buffer_addr){ paddr, cookie, rbm }; }
static u64 g_fresh;
#define DP_RX_BUFFER_SIZE 1024
#define DP_RX_BUFFER_ALIGN_SIZE 0
#define IS_ALIGNED(a, b) true
#define PTR_ALIGN(p, n) (p)
#define skb_pull(s, n) ((void)(n))
#define dma_map_single(dev, data, len, dir) ((void)(data), g_fresh += 4096)
#define dma_mapping_error(dev, a) false
static struct sk_buff *dev_alloc_skb(unsigned n) { if (!g_memory) return NULL; if (g_memory != ~0u) g_memory--; struct sk_buff *s = calloc(1, sizeof(*s) + n); s->data = (u8 *)(s + 1); s->len = 2048; return s; }
#include "refill.inc"                      /* dp_rx.c */
#include "link_back.inc"                   /* wifi7/dp_rx.c */
static int ath12k_dp_arch_rx_link_desc_return(struct ath12k_dp *dp, struct ath12k_buffer_addr *a, enum hal_wbm_rel_bm_act act) { return ath12k_wifi7_dp_rx_link_desc_return(dp, a, act); }
#define kzalloc_obj(o, f) (g_no_memory ? NULL : calloc(1, sizeof(o)))
#define kfree free
#ifdef WUJI_RIG
static int deliver_for_real(struct ath12k_pdev_dp *dp, struct dp_mon_mpdu *m, struct ppdu *p, struct napi_struct *napi);
#define ath12k_wifi7_dp_mon_rx_deliver deliver_for_real
#else
static int ath12k_wifi7_dp_mon_rx_deliver(struct ath12k_pdev_dp *dp, struct dp_mon_mpdu *m, struct ppdu *p, struct napi_struct *napi) {
  struct sk_buff *last = NULL; (void)dp; if (!napi && !g_rcu) FAIL("mac80211 gets a frame outside of RCU"); g_heard = (int)p->freq + p->rssi_comb; say("mpdu ppdu %u err %u decap %u:", p->ppdu_id, m->err_bitmap, m->decap_format); g_delivered++;
  for (struct sk_buff *s = m->head, *next; s; s = next) { next = s->next; say(" %llx/%u", (unsigned long long)s->cb.paddr, s->len); g_msdus++; if (!next) last = s; if (last && last != m->tail) FAIL("the tail is not the last buffer"); free(s); }
  say("\n"); return 2; }
#endif
#define test_bit(n, m) (*(m) >> (n) & 1)
#define rcu_read_lock() (g_rcu++)
#define rcu_read_unlock() (g_rcu--)
#include "mon_ring.inc"
static struct ath12k g_ar;
#ifndef HAVE_DRAIN                         /* the driver as it was: nothing looks at the ring but the end of a PPDU in the status ring */
static int nw_wifi_mon_drain(void) { return 0; }
#else
struct ieee80211_hw { struct ath12k *priv; }; static struct ieee80211_hw g_the_hw = { &g_ar }, *g_hw = &g_the_hw;
#define ath12k_ah_to_ar(p, i) (p)
#include "nw_rings.inc"                    /* the component's src/nw_wifi.c */
#endif
#undef test_bit

static struct params g_params = { 1, false }; static struct ath12k_dp g_dp; static struct ath12k_base g_ab; static struct napi_struct g_napi; static const struct hal_params g_hal_params = { MGR };
#define ring_of(r) (&g_ab.hal.srng_list[r])
#define head_of(r) g_end_of[2 * (r)]       /* the ends each side tells the other: of the monitor ring the hardware's head, of the others its tail; the driver's own copies are in hal_srng */
#define tail_of(r) g_end_of[2 * (r) + 1]
static void takes(void) {                  /* the hardware's look at the two rings that are filled for it */
  for (; tail_of(BACK) != head_of(BACK) && g_links_go; g_links_go -= g_links_go != ~0u) {
    const struct hal_wbm_release_ring *d = (void *)(ring_of(BACK)->ring_base_vaddr + tail_of(BACK)); g_idle[g_idles++ % LINKS] = (u32)((d->link.paddr - BANK_AT) / sizeof(g_link[0])); tail_of(BACK) = (tail_of(BACK) + ring_of(BACK)->entry_size) % ring_of(BACK)->ring_size; }
  for (; tail_of(FILL) != head_of(FILL) && !g_fill_held; tail_of(FILL) = (tail_of(FILL) + ring_of(FILL)->entry_size) % ring_of(FILL)->ring_size) g_posted[g_posts++ % BUFS] = ((struct ath12k_buffer_addr *)(ring_of(FILL)->ring_base_vaddr + tail_of(FILL)))->cookie; }
static void clear(void) { for (u32 i = 0; i < BUFS; i++) free(g_info[i].skb); memset(g_info, 0, sizeof(g_info)); }
static void wind(unsigned entries) { head_of(MON) = tail_of(MON) = ring_of(MON)->u.dst_ring.tp = ring_of(MON)->u.dst_ring.cached_hp = entries * ring_of(MON)->entry_size; }      /* as after so many entries more */
static void reset(void) {
  clear(); memset(g_back, 0, sizeof(g_back)); memset(g_hws, 0, sizeof(g_hws)); memset(g_link, 0, sizeof(g_link)); memset(g_ring, 0, sizeof(g_ring)); memset(g_end_of, 0, sizeof(g_end_of)); g_links = g_bufs = g_posts = g_delivered = g_msdus = g_freed = 0; g_fresh = 0x900000;
  g_links_go = g_memory = ~0u; g_fill_held = false; g_no_memory = 0; for (g_idles = 0; g_idles < LINKS; g_idles++) g_idle[g_idles] = g_idles;
#ifndef WUJI_RIG
  g_fates = g_fate_bufs = g_lost = g_linked = g_looks = 0; g_old = false; memset(g_fate, 0, sizeof(g_fate));
#endif
  g_dp = (struct ath12k_dp){ .ab = &g_ab, .hal = &g_ab.hal, .link_desc_banks = { { g_link, BANK_AT, sizeof(g_link) } }, .rxdma_err_dst_ring = { { g_ring, MON } }, .wbm_desc_rel_ring = { g_way_back, BACK }, .rx_refill_buf_ring = { { g_fill, FILL }, lengthof(g_fill) } };
#define RING(m, dir, lmac) { .ring_dir = HAL_SRNG_DIR_##dir, .flags = lmac, .entry_size = sizeof(m[0]) / 4, .ring_size = sizeof(m) / 4, .ring_base_vaddr = (u32 *)m }
  g_ab = (struct ath12k_base){ .dp = &g_dp, .mem = (char *)g_end_of, .hw_params = &g_params, .dev_flags = 1ul << ATH12K_FLAG_EXT_IRQ_ENABLED, .hal = { .hal_desc_sz = 300, .hal_params = &g_hal_params, .srng_list = { [MON] = RING(g_ring, DST, 1), [FILL] = RING(g_fill, SRC, 1), [BACK] = RING(g_way_back, SRC, 0) } } };
  ring_of(MON)->u.dst_ring.hp_addr = &head_of(MON); ring_of(MON)->u.dst_ring.tp_addr = &tail_of(MON); for (int r = FILL; r <= BACK; r++) { ring_of(r)->u.src_ring.hp_addr = &head_of(r); ring_of(r)->u.src_ring.tp_addr = &tail_of(r); }
  g_ar = (struct ath12k){ .ab = &g_ab }; INIT_LIST_HEAD(&g_dp.rx_desc_free_list); for (u32 i = 0; i < BUFS; i++) { g_info[i].cookie = i; list_add_tail(&g_info[i].list, &g_dp.rx_desc_free_list); }
  LIST_HEAD(none); FILE *const out = g_out; g_out = NULL; if (ath12k_dp_rx_bufs_replenish(&g_dp, &g_dp.rx_refill_buf_ring, &none, 4095) != 4095) FAIL("the ring is not filled"); g_out = out; g_put = 0; takes();
}
static u64 at(unsigned link) { return BANK_AT + link * sizeof(g_link[0]); }
static unsigned g_per = 3, g_len = 100, g_seq; static u8 g_decap;     /* MSDUs in each link descriptor: the hardware puts six */
static unsigned waiting(void) { return (head_of(MON) + ring_of(MON)->ring_size - ring_of(MON)->u.dst_ring.tp) % ring_of(MON)->ring_size / ring_of(MON)->entry_size; }
static unsigned entry(int back) { return (head_of(MON) / ring_of(MON)->entry_size + lengthof(g_ring) - (unsigned)back) % lengthof(g_ring); }      /* 0: where the next one goes; 1: the last one */
static void told(struct hal_reo_entrance_ring e) { if (waiting() == lengthof(g_ring) - 1) FAIL("no room in the monitor ring"); g_ring[entry(0)] = e; head_of(MON) = (head_of(MON) + ring_of(MON)->entry_size) % ring_of(MON)->ring_size; }
static unsigned idle(void) { takes(); return g_idles - g_links; }
static unsigned free_bufs(void) { takes(); return g_posts - g_bufs + (head_of(FILL) + ring_of(FILL)->ring_size - tail_of(FILL)) % ring_of(FILL)->ring_size / ring_of(FILL)->entry_size; }     /* the hardware's own, to receive into */
static struct hal_rx_desc *desc_of(u32 cookie) { return (struct hal_rx_desc *)g_info[cookie].skb->data; }
/* an entry with an MPDU of so many MSDUs; its first link descriptor. bad: in its buffer descriptor */
static unsigned mpdu(unsigned msdus, unsigned ppdu, bool bad, u32 info1) {
  unsigned first = 0, l = 0;
  for (unsigned i = 0; i < msdus; i++) {
    if (i % g_per == 0) { if (!idle()) FAIL("no link descriptors left"); const unsigned n = g_idle[g_links++ % LINKS]; if (i) g_link[l].buf_addr_info = (struct ath12k_buffer_addr){ at(n), 0, 3 }; else first = n; l = n; memset(&g_link[l], 0, sizeof(g_link[l])); g_back[l] = 0; }
    if (!free_bufs() || g_bufs == g_posts) FAIL("no buffers left"); const unsigned b = g_posted[g_bufs++ % BUFS]; g_hws[b] = 0; *desc_of(b) = (struct hal_rx_desc){ !bad, ppdu, g_decap, (u16)(g_seq & 0xfffu) };
    g_link[l].msdu[i % g_per].paddr = g_info[b].skb->cb.paddr; g_link[l].msdu[i % g_per].cookie = b; g_link[l].msdu[i % g_per].len = g_len + (g_len == 100 ? i : 0); }
  told((struct hal_reo_entrance_ring){ { at(first), 0, 3 }, msdus, info1 }); g_seq++;
  return first;
}
/* REO's errors and the leftovers of fragments return link descriptors by the same function, and do not look whether there is room */
static int give_back(void) { if (!idle()) FAIL("no link descriptors left"); const unsigned n = g_idle[g_links++ % LINKS]; struct ath12k_buffer_addr a = { at(n), 0, 3 }; g_back[n] = 0; return ath12k_wifi7_dp_rx_link_desc_return(&g_dp, &a, ACT); }
static void again(unsigned entry) { told(g_ring[entry]); }       /* the hardware tells it once more */
static bool kept(unsigned link, unsigned i) { const u32 c = g_link[link].msdu[i].cookie; return g_info[c].skb && !g_info[c].list.next && !g_info[c].skb->cb.unmapped; }      /* still the hardware's */
static void unlocked(void) { EQ(ring_of(MON)->lock + ring_of(FILL)->lock + ring_of(BACK)->lock + g_ar.dp.mon_data.mon_lock + g_dp.rx_desc_lock, 0); }
static u32 process(u32 quota) { const u32 n = ath12k_wifi7_dp_rx_mon_dest_process(&g_ar, 0, quota, &g_napi); unlocked(); return n; }
static bool empty(void) { return waiting() == 0; }
/* Nothing is lost: each link descriptor is idle, on its way back or in the ring, and so is each buffer, or free. Of the entries that wait each has so many. */
static void all_there(unsigned links, unsigned bufs) {
  unsigned n = 0; for (struct list_head *e = g_dp.rx_desc_free_list.next; e != &g_dp.rx_desc_free_list; e = e->next, n++) if (list_entry(e, struct ath12k_rx_desc_info, list)->skb) FAIL("a free buffer descriptor has a buffer");
  EQ(n + free_bufs() + waiting() * bufs, BUFS); EQ(idle() + (head_of(BACK) + ring_of(BACK)->ring_size - tail_of(BACK)) % ring_of(BACK)->ring_size / ring_of(BACK)->entry_size + waiting() * links, LINKS); }
/* A long upload while AWDL stays on en0's channel for 36 ms in every 1048, and stops after `awdl` ms. All that comes back are the access point's
 * TCP acknowledgements, nine to an A-MSDU, one of those a millisecond. During a stay they go to the monitor ring, otherwise to REO, which hands its
 * buffers back at once. Nobody else is on the air, so the status ring tells of no PPDU. The worker comes by every 8 ms. The second in which
 * en0 received nothing, 0: there was none. */
#ifndef WUJI_RIG
static unsigned flood(unsigned awdl, unsigned ms, unsigned *most) {
  unsigned heard = 0; *most = 0; reset(); g_per = 6;
  for (unsigned t = 0; t < ms; t++) {
    const bool room = free_bufs() >= 9 && waiting() < lengthof(g_ring) - 1;
    if (t < awdl && t % 1048 < 36) { if (room) mpdu(9, 0, false, 1); } else heard += free_bufs() >= 9;
    if (waiting() > *most) *most = waiting();
    if (t % 8 == 7) { const unsigned had = g_msdus; if (nw_wifi_mon_drain() < 0) FAIL("less than nothing was taken"); heard += (g_msdus - had) / 9; }
    if (t % 1000 == 999) { if (!heard) return t / 1000 + 1; heard = 0; } }
  return 0; }
static void hung(int s) { static const char m[] = "FAIL: the ring is never walked to its end\n"; (void)s; if (write(2, m, sizeof(m) - 1) < 0) {} _exit(1); }
#endif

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
static void ath12k_dp_extract_rx_desc_data(void *hal, struct hal_rx_desc_data *i, struct hal_rx_desc *a, struct hal_rx_desc *b) { (void)hal; i->l3_pad_bytes = (u8)ath12k_dp_rx_h_l3pad(NULL, b); i->decap_type = a->decap ? a->decap - 1 : g_way.decap; i->err_bitmap = g_way.bad_fcs; i->seq_ctl_valid = true; i->seq_no = a->seq; }
static void ath12k_dp_rx_desc_get_dot11_hdr(void *hal, struct hal_rx_desc *d, struct ieee80211_hdr *h) { (void)hal; h->seq_ctrl = (u16)(d->seq << 4); }
#include "dedup.inc"
#ifdef WUJI_RIG
#include "awdl_rig.h"
int ath12k_wifi7_dp_rx_awdl_reinject(struct ath12k_pdev_dp *d, struct napi_struct *n, struct sk_buff *s) { (void)d; (void)n; dev_kfree_skb_any(s); rig_en0(); return 0; }
extern void nw_awdl_mon_stat_hook(u32 ppdu, u32 mpdu); extern int nw_awdl_diag_gate(unsigned int src, const u8 *f, size_t n, u32 freq); extern void nw_awdl_diag_early(unsigned int src, int fcs, int shape);
#else
int ath12k_wifi7_dp_rx_awdl_reinject(struct ath12k_pdev_dp *d, struct napi_struct *n, struct sk_buff *s) { (void)d; (void)n; dev_kfree_skb_any(s); return g_way.lost >> g_given++ & 1u ? -22 : 0; }
static int g_active = 1, g_signal; int nw_awdl_bridge_is_active(void) { return g_active; }
void nw_awdl_mon_stat_hook(u32 ppdu, u32 mpdu) { (void)ppdu; (void)mpdu; }
int nw_awdl_is_action_frame(const u8 *f, size_t n) { (void)f; (void)n; return g_way.awdl; }
int nw_awdl_diag_gate(unsigned int src, const u8 *f, size_t n, u32 freq) { (void)src; (void)freq; return nw_awdl_is_action_frame(f, n); }
void nw_awdl_diag_early(unsigned int src, int fcs, int shape) { (void)src; (void)fcs; (void)shape; }
int nw_awdl_mgmt_rx_hook(const u8 *f, size_t n, u32 freq, s8 rssi, u64 us) { (void)f; (void)n; (void)freq; (void)us; g_hooks++; g_signal = rssi; return 0; }
int nw_awdl_is_data_frame(const u8 *f, size_t n) { (void)f; (void)n; return g_way.data; }
int nw_awdl_data_rx_hook(const u8 *f, size_t n, u32 freq, s8 rssi) { (void)f; (void)n; (void)freq; g_hooks++; g_signal = rssi; return 0; }
int nw_awdl_rxcfg_reinject(void) { return !g_way.off; }
#endif
#ifndef WUJI_RIG
#define ath12k_wifi7_awdl_reinject_is_dup(peer, tid, seq, now) g_way.dup
#endif
#pragma clang diagnostic ignored "-Wunused-variable"
#pragma clang diagnostic ignored "-Wunused-but-set-variable"
#include "mon_deliver.inc"
#ifdef WUJI_RIG
/* ---- for the bridge: the hardware's side of the ring, and the ring's side of the hardware ---- */
void rig_reset(void) { (void)g_heard; (void)g_given; (void)g_hooks; reset(); g_per = 6; g_ar.monitor_started = false; g_ar.dp.dp = &g_dp; }
void rig_free(void) { clear(); }
unsigned rig_waiting(void) { return waiting(); }
unsigned rig_buffers(void) { return free_bufs(); }
unsigned rig_links(void) { return idle(); }
bool rig_put(unsigned msdus) {             /* an A-MSDU for en0, unpacked and checked */
  if (free_bufs() < msdus || !idle() || waiting() >= lengthof(g_ring) - 1u) return false; g_decap = DP_RX_DECAP_TYPE_ETHERNET2_DIX + 1; mpdu(msdus, 1, false, 1); return true; }
void rig_put_frame(const void *f, size_t n, bool raw) {       /* a frame of somebody else's, as it was on the air */
  g_decap = (raw ? DP_RX_DECAP_TYPE_RAW : DP_RX_DECAP_TYPE_NATIVE_WIFI) + 1; g_len = (unsigned)n; const unsigned l = mpdu(1, 1, false, 1); g_len = 100; if (302 + n > DP_RX_BUFFER_SIZE) FAIL("too long"); memcpy(g_info[g_link[l].msdu[0].cookie].skb->data + 302, f, n); }
void rig_lose(unsigned n) { takes(); while (n-- && g_bufs != g_posts) { const u32 c = g_posted[g_bufs++ % BUFS]; free(g_info[c].skb); g_info[c].skb = NULL; } }      /* the hardware forgets so many buffers: their descriptors never come back */
void rig_links_go(unsigned n) { g_links_go = n; takes(); }
void rig_memory(unsigned n) { g_memory = n; }
void rig_seq(unsigned n) { g_seq = n; }
int rig_give_back(void) { return give_back(); }
void rig_all_there(void) { all_there(2, 9); }
#else
#undef ath12k_wifi7_awdl_reinject_is_dup
/* the same number twice is the same frame, by REO and by this ring: for 250 ms, and in one association */
static void twice(void) {
#define dup(peer, tid, seq, ms) ath12k_wifi7_awdl_reinject_is_dup(peer, tid, seq, (ms) * 1000000ull)
  CHECK(!dup(1, 0, 16, 1000)); CHECK(dup(1, 0, 16, 1249)); CHECK(!dup(1, 0, 16, 1250)); CHECK(!dup(2, 0, 16, 1250) && !dup(1, 1, 16, 1250) && !dup(1, 0, 32, 1250)); CHECK(dup(1, 0, 16, 1260));
  g_assoc++; CHECK(!dup(1, 0, 16, 1270)); CHECK(dup(1, 0, 16, 1280)); g_assoc--; CHECK(dup(1, 0, 16, 1290)); }
static void fates(void) {
  enum { RAW = DP_RX_DECAP_TYPE_RAW, WIFI = DP_RX_DECAP_TYPE_NATIVE_WIFI, ETH = DP_RX_DECAP_TYPE_ETHERNET2_DIX, OURS = 1, BACK = 2, GONE = 0 };
  static const struct { u8 decap; bool bad_fcs, awdl, data, off, dup; unsigned lost, bufs, len; int fate; unsigned hooks, given; } way[] = {
    { RAW, 0, 1, 0, 0, 0, 0, 1, 400, OURS, 1, 0 }, { RAW, 0, 0, 1, 0, 0, 0, 1, 400, OURS, 1, 0 }, { RAW, 0, 0, 0, 0, 0, 0, 1, 400, GONE, 0, 0 }, { WIFI, 0, 0, 0, 0, 0, 0, 1, 400, BACK, 0, 1 },
    { RAW, 0, 1, 0, 0, 0, 0, 2, 400, OURS, 1, 0 }, { RAW, 0, 0, 1, 0, 0, 0, 2, 400, OURS, 1, 0 }, { WIFI, 0, 0, 0, 0, 0, 0, 2, 400, BACK, 0, 2 }, { RAW, 0, 0, 0, 0, 0, 0, 2, 400, GONE, 0, 0 }, { RAW, 0, 1, 0, 0, 0, 0, 2, 1700, GONE, 0, 0 },
    /* en0's own, unpacked already: counted as odd, given back, and that is all that became of it */
    { ETH, 0, 0, 0, 0, 0, 0, 1, 400, BACK, 0, 1 }, { ETH, 1, 0, 0, 0, 0, 0, 1, 400, GONE, 0, 0 }, { ETH, 0, 0, 0, 1, 0, 0, 1, 400, GONE, 0, 0 }, { ETH, 0, 0, 0, 0, 1, 0, 1, 400, GONE, 0, 0 },
    { ETH, 0, 0, 0, 0, 0, 1, 1, 400, GONE, 0, 1 }, { ETH, 0, 0, 0, 0, 0, 1, 3, 400, BACK, 0, 3 }, { ETH, 0, 0, 0, 0, 0, 4, 3, 400, BACK, 0, 3 }, { ETH, 0, 0, 0, 0, 0, 7, 3, 400, GONE, 0, 3 } };
  static const struct { u8 comb; int dbm; } heard[] = { { 0, 0 }, { 0x80, 0 }, { 183, -73 }, { 5, 0 }, { 60, 0 }, { 246, -10 }, { 250, 0 }, { 161, -95 }, { 150, 0 } };       /* what the hardware tells, 183 is -73 dBm; without a value, or with one that cannot be: not known */
  static u8 data[3][2048]; g_ab.hal.hal_desc_sz = 300; g_ar.dp.dp = &g_dp;
  for (unsigned w = 0; w < lengthof(way); w++) {
    struct sk_buff *s[3]; for (unsigned i = 0; i < way[w].bufs; i++) { s[i] = dev_alloc_skb(0); s[i]->data = data[i]; s[i]->len = way[w].len; if (i) s[i - 1]->next = s[i]; }
    struct dp_mon_mpdu m = { .head = s[0], .tail = s[way[w].bufs - 1] }; const unsigned h = w % lengthof(heard); struct ppdu p = { 1, 5220, heard[h].comb }; g_way.decap = way[w].decap; g_way.bad_fcs = way[w].bad_fcs; g_way.awdl = way[w].awdl; g_way.data = way[w].data; g_way.off = way[w].off; g_way.dup = way[w].dup; g_way.lost = way[w].lost; g_given = g_hooks = g_freed = 0;
    const int fate = deliver_for_real(&g_ar.dp, &m, &p, &g_napi); if (fate != way[w].fate) FAIL("way %u: %d, not %d", w, fate, way[w].fate); EQ(g_hooks, way[w].hooks); EQ(g_given, way[w].given); EQ(g_freed, way[w].bufs); EQ(g_ar.data_lock, 0); }
  /* what was received for an earlier association of en0's: its own is given back to nobody, AWDL's is AWDL's all the same */
  g_old = true; memset(&g_way, 0, sizeof(g_way));
  for (int kind = 0; kind < 3; kind++) { struct sk_buff *s = dev_alloc_skb(0); s->data = data[0]; s->len = 400; struct dp_mon_mpdu m = { .head = s, .tail = s }; struct ppdu p = { 1, 5220, 0 }; g_way.decap = kind ? WIFI : ETH; g_way.awdl = kind == 1; g_way.data = kind == 2; g_given = g_hooks = g_freed = 0;
    EQ(deliver_for_real(&g_ar.dp, &m, &p, &g_napi), kind ? OURS : 3); EQ(g_given, 0); EQ(g_hooks, kind > 0); EQ(g_freed, 1); }
  g_old = false;
  /* the signal goes with the frame as the hardware told it, or as not known: nothing is made up */
  g_way.decap = RAW; g_way.awdl = true;
  for (unsigned h = 0; h < lengthof(heard); h++) { struct sk_buff *s = dev_alloc_skb(0); s->data = data[0]; s->len = 400; struct dp_mon_mpdu m = { .head = s, .tail = s }; struct ppdu p = { 1, 5220, heard[h].comb }; g_signal = 99; EQ(deliver_for_real(&g_ar.dp, &m, &p, &g_napi), OURS); EQ(g_signal, heard[h].dbm); }
}

#ifdef HAVE_DRAIN
/* the ring the link descriptors go back to has room for 63, and the hardware takes them when it likes: what has no room to go back to is left where it is, and goes back later, once */
static void ways_back(void) {
  static const unsigned waits[] = { 448, 1, 44, 45, 46, 47, 63, 64, 1023 }; const unsigned most = 45;        /* one of one MSDU may have three, and sixteen are left to others */
  g_per = 6;
  for (unsigned i = 0; i < lengthof(waits); i++) for (unsigned at = 0; at < 1024; at += 1000) {
    reset(); wind(at); const unsigned n = waits[i], first = n < most ? n : most; g_links_go = 0; for (unsigned k = 0; k < n; k++) mpdu(1, 5, false, 1);
    const int got = nw_wifi_mon_drain(); unlocked(); all_there(1, 1); EQ(got, first); EQ(waiting(), n - first); EQ(g_end.left, n > most ? 2 : 0); EQ(g_end.taken, first); EQ(g_put, first);
    if (n > most) { EQ(nw_wifi_mon_drain(), 0); EQ(g_end.left, 2); EQ(g_end.taken, 0); EQ(waiting(), n - most); all_there(1, 1); }       /* held up for longer: nothing changes */
    if (n > most + 1) { g_links_go = 1; takes(); EQ(nw_wifi_mon_drain(), 1); EQ(g_end.left, 2); EQ(waiting(), n - most - 1); }                   /* one place free: one more */
    g_links_go = ~0u; takes(); EQ(nw_wifi_mon_drain(), n - first - (n > most + 1)); EQ(g_linked, n); CHECK(empty()); EQ(g_end.left, 0); EQ(g_lost, 0); EQ(g_delivered, n); EQ(g_freed, 0); all_there(0, 0); EQ(idle(), LINKS); }
  /* others return some as well, after this ring has taken what it may: there is room for eighteen. One more is lost, and that is told, whoever it was */
  for (unsigned more = 3; more <= 19; more += 8) {
    reset(); g_links_go = 0; for (unsigned k = 0; k < 448; k++) mpdu(1, 5, false, 1); EQ(nw_wifi_mon_drain(), most); for (unsigned k = 0; k < more; k++) EQ(give_back(), k < 18 ? 0 : -ENOBUFS); EQ(g_lost, more > 18); EQ(g_linked, most + (more > 18 ? 18 : more)); EQ(nw_wifi_mon_drain(), 0);
    g_links_go = ~0u; takes(); EQ(nw_wifi_mon_drain(), 448 - most); CHECK(empty()); EQ(g_delivered, 448); EQ(idle(), LINKS - (more > 18)); EQ(g_lost, more > 18); }
  /* chains of any length, with a hardware that takes a few now and then, by both ways into the ring */
  reset(); u32 seed = 5; unsigned in = 0;
  for (int i = 0; i < 9000 || !empty(); i++) {
    seed = seed * 1103515245u + 12345u; const unsigned r = seed >> 16, n = r % 5 ? 1 + r % 9 : 1 + r % 255;
    if (i < 9000 && waiting() < 200 && idle() > 50 && free_bufs() > 260) { mpdu(n, 5, false, 1); in++; }
    g_links_go = i < 9000 ? r % 7 : ~0u; takes(); if (r % 3) { if (r & 8) process(1 + r % 11); else nw_wifi_mon_drain(); for (unsigned k = r % 5; i < 9000 && k-- && idle();) EQ(give_back(), 0); unlocked(); if (g_end.left == 0 && !empty()) FAIL("some are left and nothing is said"); } }
  EQ(g_lost, 0); EQ(g_delivered, in); EQ(g_freed, 0); CHECK(in > 1000); all_there(0, 0); EQ(idle(), LINKS);
  /* the longest there is: 255 MSDUs, the first in more buffers than one. It waits until 46 places are free and those for others, and none of it is lost */
  reset(); g_links_go = 0; for (int i = 0; i < 2; i++) mpdu(1, 5, false, 1); EQ(nw_wifi_mon_drain(), 2); { const unsigned l = mpdu(255 + 5, 5, false, 1); g_ring[entry(1)].msdus = 255; for (int i = 0; i < 5; i++) g_link[l].msdu[i].flags = RX_MSDU_DESC_INFO0_MSDU_CONTINUATION; g_link[l].msdu[5].len = 11000; }
  EQ(nw_wifi_mon_drain(), 0); EQ(g_end.left, 2); g_links_go = 1; takes(); EQ(nw_wifi_mon_drain(), 1); EQ(g_msdus, 2 + 255 + 5); EQ(g_lost, 0); g_links_go = ~0u; all_there(0, 0);
  g_per = 3;
}
/* new receive buffers: for those that were taken, and by the component's own way for a hardware that has none left */
static void refills(void) {
  int want = -1; char b[128];
  reset(); g_per = 6; for (int i = 0; i < 40; i++) mpdu(9, 5, false, 1); g_memory = 100; EQ(nw_wifi_mon_drain(), 40); EQ(g_end.bufs, 360); EQ(g_end.put, 100); EQ(free_bufs(), 4095 - 260); g_memory = ~0u; all_there(0, 0);
  EQ(nw_wifi_rx_refill(&want), 4095); EQ(want, 4095); EQ(free_bufs(), 2 * 4095 - 260); all_there(0, 0);          /* it has taken them all from its ring: there is room for as many again */
  /* memory runs out on the way: what is missing is known, and can be had later. Any room counts, not the last quarter alone */
  reset(); g_memory = 23; EQ(nw_wifi_rx_refill(&want), 23); EQ(want, 4095); g_memory = 0; EQ(nw_wifi_rx_refill(&want), 0); EQ(want, 4072); g_memory = ~0u; EQ(nw_wifi_rx_refill(&want), 4072); EQ(want, 4072); EQ(nw_wifi_rx_refill(&want), 0); EQ(want, 0);
  takes(); g_memory = 4000; EQ(nw_wifi_rx_refill(&want), 4000); g_memory = ~0u; EQ(nw_wifi_rx_refill(&want), 95); EQ(want, 95); EQ(nw_wifi_rx_refill(&want), 0); EQ(want, 0); all_there(0, 0);
  /* all descriptors are out: there are no more */
  EQ(nw_wifi_rx_refill(&want), BUFS - 3 * 4095); takes(); EQ(nw_wifi_rx_refill(&want), 0); EQ(want, 4095); EQ(free_bufs(), BUFS);
  /* the radio is off, or there is none */
  reset(); g_ab.dev_flags = 0; EQ(nw_wifi_rx_refill(&want), 0); EQ(want, 0); g_ab.dev_flags = 1ul << ATH12K_FLAG_EXT_IRQ_ENABLED; g_hw = NULL; want = 5; EQ(nw_wifi_rx_refill(&want), 0); EQ(want, 0); EQ(nw_wifi_mon_drain(), 0); u32 reo; int wait, owed; nw_wifi_rx_split(&reo, &wait, &owed); EQ(reo, 0); EQ(wait, -1); EQ(owed, -1); nw_wifi_ring_ends(b, sizeof(b)); EQ(b[0], 0); g_hw = &g_the_hw;
  /* where the rings stand, and looking changes nothing */
  reset(); wind(1020); g_dp.device_stats.reo_rx[0][0] = 7; g_dp.device_stats.reo_rx[3][0] = 4; g_links_go = 2; for (int i = 0; i < 5; i++) mpdu(1, 5, false, 1); EQ(nw_wifi_mon_drain(), 5); for (int i = 0; i < 3; i++) mpdu(1, 5, false, 1);
  const u32 seen = ring_of(MON)->u.dst_ring.cached_hp; nw_wifi_rx_split(&reo, &wait, &owed); EQ(reo, 11); EQ(wait, 3); EQ(owed, 3); g_fill_held = true; EQ(nw_wifi_rx_refill(&want), 4095); nw_wifi_ring_ends(b, sizeof(b)); if (strcmp(b, "monitor 4/1 buffers 3/4 links 5/2")) FAIL("%s", b); EQ(ring_of(MON)->u.dst_ring.cached_hp, seen); unlocked();
  g_dp.rxdma_err_dst_ring[0].vaddr = NULL; nw_wifi_rx_split(&reo, &wait, &owed); EQ(wait, -1); EQ(owed, 3); g_per = 3;
}
#endif

static void gone(u32 cookie) { free(g_info[cookie].skb); g_info[cookie].skb = NULL; }
int main(int argc, char **argv) {
  signal(SIGALRM, hung); alarm(5);
  if (argc > 1 && !strcmp(argv[1], "flood")) { unsigned most; const unsigned dead = flood(30000, 60000, &most);
    if (dead) printf("nothing received from second %u on, %u entries wait with %u buffers, the hardware has %u left\n", dead, waiting(), 9 * waiting(), free_bufs()); else printf("received in each of 60 seconds, at most %u entries waited, the hardware has %u buffers\n", most, free_bufs());
    return 0; }
  if (argc > 1) {                          /* what comes in a day: MPDUs of any size, with bad ones among them, taken in any portions */
    g_out = fopen(argv[1], "w"); reset(); u32 seed = 7;
    for (int i = 0; i < 6000; i++) {
      seed = seed * 1103515245u + 12345u; const unsigned r = seed >> 16; static const u32 why[] = { 1, 1, 1, 0 << 2, 1 << 2, 13 << 2, 3 << 2 };
      if (waiting() < 20) { const unsigned l = mpdu(1 + (r & 7 ? 0 : r >> 3 & 7), i / 3, r % 41 == 0, why[r % 7]); if (r % 13 == 0 && g_link[l].msdu[1].paddr && !g_link[l].msdu[2].paddr) { g_link[l].msdu[0].flags = RX_MSDU_DESC_INFO0_MSDU_CONTINUATION; g_link[l].msdu[1].len = 2000; g_ring[entry(1)].msdus--; } }
      if (r % 3 == 0) { const u32 n = process(r >> 5 & 15); say("reaped %u, tail %u\n", n, tail_of(MON)); } }
    const struct ath12k_pdev_mon_stats *s = &g_ar.dp.mon_data.rx_mon_stats; fprintf(g_out, "%u %u %u %u %u %u\n", s->dest_mpdu_drop, s->dup_mon_linkdesc_cnt, s->dest_mon_not_reaped, s->dest_mon_stuck, s->dest_mpdu_done, s->dest_ppdu_done);
    clear(); return fclose(g_out);
  }
#ifdef HAVE_DRAIN
  ways_back(); refills();
#endif
  /* a full ring, in one go and in portions */
  for (u32 quota = 0; quota <= 64; quota += 64) { reset(); for (int i = 0; i < 1023; i++) mpdu(1, 5, false, 1); EQ(waiting(), 1023); while (!empty()) CHECK(process(quota) > 0); EQ(g_delivered, 1023); EQ(g_put, 1023); EQ(g_freed, 0); EQ(g_lost, 0); all_there(0, 0); }
  reset(); wind(1000); mpdu(1, 1, false, 1); for (int i = 1; i < 1023; i++) again(1000); EQ(process(0), 1023); CHECK(empty()); EQ(g_delivered, 1); EQ(g_put, 1);      /* 1022 times the same */
  EQ(g_fates, 1023); EQ(g_fate[2], 1); EQ(g_fate[0], 1022);
  /* entries that give nothing, more than sixteen of them, and good ones after them: without a link descriptor, with an empty one, with one outside its bank or in a bank that is not there, with buffers that are not there */
  for (int kind = 0; kind < 7; kind++) for (int started = 0; started < 2; started++) for (unsigned n = 1; n <= 60; n += 59) {
    reset(); g_ar.monitor_started = started; g_ar.dp.mon_data.mon_ppdu_info.ppdu_id = 9; g_ar.dp.mon_data.mon_last_buf_cookie = ~0u;
    for (unsigned i = 0; i < n; i++) {
      const unsigned e = entry(0), l = mpdu(1, 9, false, 1);
      if (kind == 0) g_ring[e].link.paddr = 0; else if (kind == 1) g_link[l].msdu[0].paddr = 0; else if (kind == 2) g_ring[e].link.paddr = BANK_AT + sizeof(g_link); else if (kind == 3) g_ring[e].link.cookie = 5;
      else if (kind == 4) g_link[l].msdu[0].cookie = 1u << 20; else if (kind == 5) gone(g_link[l].msdu[0].cookie); else g_ring[e] = (struct hal_reo_entrance_ring){ 0 }; }
    for (int i = 0; i < 3; i++) mpdu(2, 9, false, 1);
    EQ(process(0), n + 3); CHECK(empty()); EQ(g_delivered, 3); EQ(g_msdus, 6); EQ(g_put, 6); EQ(g_freed, 0); EQ(g_fate[2], started ? 0 : 3); EQ(g_fate[0], started ? 0 : n); }
  /* one buffer in the middle of an MPDU is missing, nobody's, another one's or too long, the last one too; or the second link descriptor is empty, or leads back to the first: none of it goes on */
  for (int kind = 0; kind < 9; kind++) for (int again = 0; again < 2; again++) {
    reset(); const unsigned l = mpdu(7, 3, false, 1);
    if (kind == 0) gone(g_link[l].msdu[1].cookie); else if (kind == 1) g_link[l].msdu[1].cookie = 1u << 20; else if (kind == 2) g_link[l].msdu[1].paddr ^= 64; else if (kind == 3) g_link[l].msdu[1].len = 9000;
    else if (kind == 4) memset(g_link[l + 1].msdu, 0, sizeof(g_link[0].msdu)); else if (kind == 5) g_link[l + 1].buf_addr_info.paddr = at(l); else if (kind == 6) gone(g_link[l + 1].msdu[2].cookie); else if (kind == 7) g_link[l].buf_addr_info.paddr = 1; else g_link[l + 2].msdu[0].len = 9000;
    mpdu(1, 3, false, 1); process(0); CHECK(empty()); EQ(g_delivered, 1); EQ(g_msdus, 1); EQ(g_freed + g_msdus, g_put); EQ(g_fate[2], 1); EQ(g_fate[0], 1); if (kind < 3) CHECK(!g_back[l] && kept(l, 0) && kept(l, 2));
    if (again) { g_ar.dp.mon_data.mon_last_linkdesc_paddr = 0; ring_of(MON)->u.dst_ring.tp = 0; process(0); CHECK(empty()); } }              /* the hardware tells it twice: nothing goes back twice */
  /* no memory: the entry is used up all the same */
  reset(); mpdu(3, 3, false, 1); mpdu(1, 3, false, 1); g_no_memory = 1; process(0); CHECK(empty()); EQ(g_freed + g_msdus, 4); EQ(g_put, 4);
  /* the same entry again, one at a time: by then its buffers are out again, at other addresses. Nothing goes back twice, and what is out stays there */
  for (unsigned n = 1; n <= 7; n += 2) { reset(); const unsigned l = mpdu(n, 3, false, 1); EQ(process(1), 1); EQ(g_msdus, n); for (int i = 0; i < 20; i++) again(0); while (!empty()) process(1);
    EQ(g_delivered, 1); EQ(g_put, n); EQ(g_freed, 0); for (unsigned i = 0; i < n; i++) CHECK(kept(l + i / 3, i % 3)); EQ(g_fate[0], 20); mpdu(1, 3, false, 1); process(1); EQ(g_delivered, 2); }
  /* a link descriptor that leads to itself, with a buffer that is not its own, or its own and a count that wants more; one that has a buffer twice */
  reset(); { const unsigned l = mpdu(1, 3, false, 1); g_link[l].msdu[0].paddr ^= 64; g_link[l].buf_addr_info = g_ring[0].link; process(0); CHECK(empty() && !g_back[l] && kept(l, 0)); EQ(g_delivered + g_put + g_freed, 0); }
  for (u32 why = 0; why < 2; why++) { reset(); const unsigned l = mpdu(1, 3, false, why); g_ring[0].msdus = 2; g_link[l].buf_addr_info = g_ring[0].link; process(0); CHECK(empty()); EQ(g_back[l], 1); EQ(g_delivered, 0); EQ(g_freed, 1); EQ(g_put, 1); }
  reset(); { const unsigned l = mpdu(3, 3, false, 1); g_link[l].msdu[1] = g_link[l].msdu[0]; process(0); CHECK(empty() && !g_back[l] && kept(l, 0) && kept(l, 2)); EQ(g_delivered + g_put + g_freed, 0); }
  /* two that lead to each other */
  for (u32 why = 0; why < 2; why++) { reset(); const unsigned l = mpdu(6, 3, false, why); g_ring[0].msdus = 60; g_link[l + 1].buf_addr_info = g_ring[0].link; process(0); CHECK(empty()); EQ(g_back[l], 1); EQ(g_back[l + 1], 1); EQ(g_delivered, 0); EQ(g_freed, 6); EQ(g_put, 6); }
  /* as many link descriptors are followed as an MPDU of so many MSDUs can have, not one more: a part is not passed on as an MPDU */
  g_per = 1; reset(); mpdu(4, 3, false, 1); process(0); EQ(g_delivered, 1); EQ(g_msdus, 4);
  reset(); { const unsigned l = mpdu(5, 3, false, 1); process(0); CHECK(empty() && !g_back[l + 4] && kept(l + 4, 0)); EQ(g_delivered, 0); EQ(g_freed, 4); EQ(g_put, 4); } g_per = 3;
  /* nor one whose count says that something is missing, or was wrong all along; nor one that ends within an MSDU */
  for (unsigned n = 1; n <= 7; n++) { reset(); mpdu(n, 3, false, 1); g_ring[0].msdus = n + 1; process(0); CHECK(empty()); EQ(g_delivered, 0); EQ(g_freed, n); EQ(g_put, n); }
  reset(); mpdu(3, 3, false, 1); g_ring[0].msdus = 2; process(0); EQ(g_delivered, 0); EQ(g_freed, 3);
  reset(); { const unsigned l = mpdu(2, 3, false, 1); g_link[l].msdu[1].flags = RX_MSDU_DESC_INFO0_MSDU_CONTINUATION; g_ring[0].msdus = 1; process(0); EQ(g_delivered, 0); EQ(g_freed, 2); }
  /* two MSDUs in two buffers each, and another one after them: each has its own length */
  reset(); { const unsigned l = mpdu(5, 3, false, 1); g_link[l].msdu[0].flags = g_link[l].msdu[2].flags = RX_MSDU_DESC_INFO0_MSDU_CONTINUATION; g_link[l].msdu[1].len = g_link[l + 1].msdu[0].len = 2000; g_ring[0].msdus = 3; char *text = NULL; size_t n = 0; g_out = open_memstream(&text, &n);
    process(0); fclose(g_out); g_out = NULL; EQ(g_delivered, 1); EQ(g_msdus, 5); const char *at = text; static const char *const len[] = { "/2222 ", "/382 ", "/2222 ", "/382 ", "/406\n" }; for (unsigned i = 0; i < lengthof(len); i++) { at = strstr(at, len[i]); CHECK(at); at++; } free(text); }
  /* the power is gone: the ring reads as zeros, wherever its head seems to be; and no ring at all */
  reset(); for (int i = 0; i < 40; i++) mpdu(1, 1, false, 1); memset(g_ring, 0, sizeof(g_ring)); memset(g_link, 0, sizeof(g_link)); head_of(MON) = 1023 * ring_of(MON)->entry_size; for (int i = 0; i < 20; i++) process(64); CHECK(empty()); EQ(g_delivered + g_put, 0);
  g_dp.rxdma_err_dst_ring[0].vaddr = NULL; head_of(MON) = 5 * ring_of(MON)->entry_size; EQ(process(64), 0); CHECK(!empty());
  /* a monitor interface: an entry waits for its PPDU's status, and is passed after sixteen others */
  reset(); g_ar.monitor_started = true; g_ar.dp.mon_data.mon_last_buf_cookie = ~0u; g_ar.dp.mon_data.mon_ppdu_info.ppdu_id = 1; mpdu(1, 1, false, 1); mpdu(1, 2, false, 1); EQ(process(0), 1); CHECK(!empty());
  for (int i = 0; i < 40 && !empty(); i++) { g_ar.dp.mon_data.mon_ppdu_info.ppdu_id = 700 + (u32)i; process(0); } CHECK(empty()); EQ(g_delivered, 2);
  twice(); reset(); fates(); g_active = 0; fates(); g_active = 1;       /* AWDL is off by the time they are taken: what is en0's is still given back */
  /* a long upload with nobody else on the air, and AWDL goes off in the middle of it */
  { unsigned most; EQ(flood(30000, 60000, &most), 0); CHECK(most <= 8 && empty()); EQ(free_bufs(), 4095); EQ(g_fate_bufs, g_put); EQ(g_lost, 0); all_there(0, 0); }
  /* the hardware has no buffer left, all of them wait in the ring, and AWDL is off: one look is enough, and it goes on from there */
  reset(); g_ar.dp.mon_data.mon_ppdu_info = (struct ppdu){ .ppdu_id = 77, .freq = 2437, .rssi_comb = 40 }; while (free_bufs() >= 9) mpdu(9, 5, false, 1); EQ(free_bufs(), 0); EQ(waiting(), 455);
  g_heard = -1; EQ(nw_wifi_mon_drain(), 455); CHECK(empty()); EQ(g_msdus, 4095); EQ(g_freed, 0); EQ(free_bufs(), 4095); EQ(g_heard, 0); EQ(g_rcu, 0);        /* and not on the channel of the last PPDU */
  mpdu(9, 5, false, 1); EQ(nw_wifi_mon_drain(), 1); EQ(nw_wifi_mon_drain(), 0); EQ(g_msdus, 4104);
  /* not while a monitor interface reads the ring, on hardware with other monitor rings, or while there are none */
  for (int kind = 0; kind < 4; kind++) { reset(); mpdu(1, 0, false, 1); g_ar.monitor_started = kind == 0; g_params.rxdma1_enable = kind == 1; if (kind == 2) g_ab.dev_flags = 0;
    EQ(nw_wifi_mon_drain(), kind == 3); EQ(waiting(), kind != 3); g_params.rxdma1_enable = false; }
  clear(); printf("PASS: monitor ring (%u checks)\n", g_checks);
}
#endif
