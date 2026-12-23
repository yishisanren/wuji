/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* ath12k's receive filter for AWDL and back (wifi7/dp_rx.c with patches/Ath12kWifi applied): every ring is written, and on the way back one
 * that fails is told, whichever it is. The chip's own configuration, which ath12k starts by, tells what it told before. scripts/check-awdl-bridge-host.py cuts the functions out into rx_filter.inc; rx_filter_names.inc has the constants
 * they use, all 1, and the fields of the filter. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
typedef uint32_t u32;
enum { HAL_RXDMA_BUF = 1, HAL_RXDMA_MONITOR_STATUS, DP_RXDMA_REFILL_RING_SIZE, RX_MON_STATUS_BUF_SIZE };
#include "rx_filter_names.inc"
struct ath12k_base;
struct hal_rx_desc_wcn7850 { u32 pkt_hdr_tlv; }; struct hal_rx_desc_qcc2072 { u32 pkt_hdr_tlv; };
struct ring { u32 ring_id; void *vaddr; }; struct refill { struct ring refill_buf_ring; };
struct ath12k_dp { struct refill rx_refill_buf_ring, rx_mon_status_refill_ring[2]; struct ring rx_mac_buf_ring[2]; };
struct ops { int (*rxdma_ring_sel_config)(struct ath12k_base *); }; struct params { const struct ops *hw_ops; int num_rxdma_per_pdev; };
struct ath12k_base { const struct params *hw_params; struct { u32 hal_desc_sz; } hal; struct ath12k_dp *dp; };
#define ath12k_ab_to_dp(ab) ((ab)->dp)
#define ath12k_hal_rx_desc_get_mpdu_start_offset_wcn7850() 0
#define ath12k_hal_rx_desc_get_msdu_end_offset_wcn7850() 0
#define ath12k_hal_rx_desc_get_mpdu_start_offset_qcc2072() 0
#define ath12k_hal_rx_desc_get_msdu_end_offset_qcc2072() 0
int nw_awdl_rxcfg_variant(void) { return 0; }
int nw_awdl_rxcfg_md_data(void) { return 0; }
static u32 g_wrote, g_fails;               /* bit: ring_id */
static FILE *g_out;                        /* the plain case: what goes to the firmware, byte for byte */
static int ath12k_dp_tx_htt_rx_filter_setup(struct ath12k_base *ab, u32 ring, int mac, int type, int size, struct htt_rx_ring_tlv_filter *f) {
  (void)ab; g_wrote |= 1u << ring;
  if (g_out) { fprintf(g_out, "ring %u %d %d %d ", ring, mac, type, size); for (size_t i = 0; i < sizeof(*f); i++) fprintf(g_out, "%02x", ((const uint8_t *)f)[i]); fputc('\n', g_out); } return g_fails >> ring & 1u ? -5 : 0; }
int ath12k_dp_rxdma_ring_sel_config_qcc2072(struct ath12k_base *ab);
#include "rx_filter.inc"

static unsigned g_checks;
#define EQ(a, b) do { long long a_ = (long long)(a), b_ = (long long)(b); g_checks++; \
  if (a_ != b_) { fprintf(stderr, "FAIL line %d: %s is %lld, not %s = %lld\n", __LINE__, #a, a_, #b, b_); exit(1); } } while (0)
int main(int argc, char **argv) {
  static const struct ops ops[2] = { { ath12k_dp_rxdma_ring_sel_config_wcn7850 }, { ath12k_dp_rxdma_ring_sel_config_qcc2072 } };
  int here;
  struct ath12k_dp dp = { .rx_mac_buf_ring = { { 0, NULL }, { 1, NULL } }, .rx_mon_status_refill_ring = { { { 2, &here } }, { { 3, &here } } } };
  if (argc > 1) {                          /* the start of Wi-Fi, the same to the letter as without the patches for AWDL; this file is built with both */
    g_out = fopen(argv[1], "w");
    for (int chip = 0; chip < 2; chip++) for (g_fails = 0; g_fails < 4; g_fails++) {
      const struct params params = { &ops[chip], 2 }; struct ath12k_base ab = { .hw_params = &params, .hal = { 384 }, .dp = &dp };
      fprintf(g_out, "chip %d fails %x: %d\n", chip, g_fails, ops[chip].rxdma_ring_sel_config(&ab)); }
    return fclose(g_out);
  }
  for (int chip = 0; chip < 2; chip++) for (int rings = 0; rings < 3; rings++) for (g_fails = 0; g_fails < 16; g_fails++) {
    const struct params params = { &ops[chip], 2 }; struct ath12k_base ab = { .hw_params = &params, .dp = &dp };
    for (int i = 0; i < 2; i++) dp.rx_mon_status_refill_ring[i].refill_buf_ring.vaddr = i < rings ? &here : NULL;     /* rings that are not there are left out */
    const u32 all = 3u | (rings > 0) << 2 | (u32)(rings > 1) << 3;
    g_wrote = 0; EQ(ath12k_dp_rxdma_ring_sel_config_wcn7850_awdl(&ab, 0), g_fails & all ? -5 : 0); EQ(g_wrote, all);
    g_wrote = 0; EQ(ops[chip].rxdma_ring_sel_config(&ab), g_fails & 2u ? -5 : 0); EQ(g_wrote, 3);             /* the start: goes by the last ring, as ever */
    EQ(ath12k_dp_rxdma_ring_sel_config_wcn7850_awdl(&ab, 1), g_fails & all ? -5 : 0);
  }
  printf("PASS: receive filter (%u checks)\n", g_checks);
}
