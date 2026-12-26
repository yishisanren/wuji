/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Ath12kWifi's src/nw_awdl_bridge.c itself, over a firmware and a cfg80211 that keep ath12k's rules (awdl_bridge_world.h).
 * scripts/check-awdl-bridge-host.py builds it from the patched copy of the component and runs one case per process.
 * "trace" also builds with the component as it is: what the hardware is told must be the same with the diagnostics and without. */
#include "awdl_bridge_world.h"
#include "nw_awdl_bridge.c"

static unsigned g_checks;
#define CHECK(c) do { g_line = __LINE__; g_checks++; if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)
#define EQ(a, b) do { long long a_ = (long long)(a), b_ = (long long)(b); g_line = __LINE__; g_checks++; \
  if (a_ != b_) { fprintf(stderr, "FAIL line %d: %s is %lld, not %s = %lld\n", __LINE__, #a, a_, #b, b_); exit(1); } } while (0)

#ifdef WUJI_DIAG
#define GATE nw_awdl_diag_gate
#else
#define GATE(src, f, n, freq) nw_awdl_is_action_frame(f, n)
#endif

/* ---- the worker, the way nw_mainline_run() and the board's loop drive it ---- */
static bool g_beacons, g_data, g_deaf;             /* deaf: the radio hands nothing over any more */
static void (*g_system)(void);                     /* what else happens in a round of the worker */
static uint64_t g_beacon_at, g_data_at;
static unsigned g_data_ms = 20, g_data_n = 1;      /* so many frames for en0, each so many ms */
static const uint8_t kMac[6] = { 2, 0x10, 0x20, 0x30, 0x40, 0x50 }, kPeer[6] = { 2, 0xaa, 0xbb, 0xcc, 0xdd, 0x01 };

static int8_t g_rssi = -50;
static void deliver(unsigned src, const uint8_t *f, size_t n, uint32_t freq) {   /* the driver's entry points (0010) */
  if (src == 0) { (void)GATE(0, f, n, freq); (void)nw_awdl_mgmt_rx_hook(f, n, freq, g_rssi, g_now * 1000u); }
  else if (GATE(src, f, n, freq)) (void)nw_awdl_mgmt_rx_hook(f, n, freq, g_rssi, g_now * 1000u);
}
#ifdef WUJI_RIG
#include "awdl_rig.h"
/* The driver's own rings and a hardware that receives with the buffers it is given, once g_rings is set: each ms brings en0 an A-MSDU of nine.
 * During a stay on en0's channel, with AWDL's receive filter, it goes to the monitor ring, which keeps its buffers until somebody takes it,
 * otherwise to en0 by REO, which hands them back at once. Without buffers nothing is received, beacons neither. None of it wakes the worker. */
enum { POOL = 4095, EACH = 9 };
static bool g_rings; static uint64_t g_ring_at; static unsigned g_waited;
static void received(void) {
  for (; g_ring_at < g_now; g_ring_at++) {
    const bool own = hw.scans && hw.stay[(hw.requests - 1u) % 4096u].freq == status.freq_mhz;
    if (radio_away() && !own) continue;
    if (own && hw.filter) (void)rig_put(EACH); else if (rig_buffers() >= EACH) nw_wifi_stats.frames += EACH;
    if (rig_waiting() > g_waited) g_waited = rig_waiting(); }
}
void rig_en0(void) { nw_wifi_stats.frames++; }
static bool has_buffers(void) { if (!g_rings) return true; received(); return rig_buffers(); }
#else
#define has_buffers() true
#endif
static void traffic(void) {
  if (g_beacons && g_now >= g_beacon_at) {
    uint8_t b[64] = { 0x80 };
    g_beacon_at = g_now + 100u;
    memcpy(b + 16, status.bssid, 6);
    if (!radio_away() && !g_deaf && has_buffers()) deliver(0, b, sizeof(b), status.freq_mhz);
  }
  if (g_data && g_now >= g_data_at) { g_data_at = g_now + g_data_ms; if (!radio_away() && !g_deaf) nw_wifi_stats.frames += g_data_n; }
}
static void worker(void) {
#ifdef WUJI_RIG
  if (g_rings) received();
#endif
  if (g_system) g_system();
  nw_awdl_bridge_drain_scan_events();
  if (g_roc.state != NW_ROC_IDLE) (void)nw_roc_tick(&g_roc, g_now);
  nw_awdl_bridge_step();
}
#ifdef WUJI_STOP
static void unwatched(void) { g_awdl_rescue.seen = 0u; }     /* for the cases that take the traffic away for a reason of their own */
#endif
static void run(unsigned ms) {
  const uint64_t end = g_now + ms;
  unsigned spin = 0;
  while (g_now < end) {
    fw_tick(); traffic(); worker();
    uint32_t roc = g_roc.state != NW_ROC_IDLE ? nw_roc_next_wait_ms(&g_roc, g_now) : UINT32_MAX;
    unsigned wait = nw_awdl_bridge_next_wait_ms(roc < 1000u ? roc : 1000u);
    uint64_t next = g_now + wait;
    if (nw_awdl_bridge_pending()) next = g_now;
    if (fw_next() < next) next = fw_next();
    if (g_beacons && g_beacon_at < next) next = g_beacon_at;
    if (g_data && g_data_at < next) next = g_data_at;
    if (next > end) next = end;
    if (next <= g_now) { if (++spin > 200u) FAIL("the worker spins"); continue; }
    spin = 0; g_now = next;
  }
}
static bool until(bool (*what)(void), unsigned ms) {
  for (unsigned i = 0; i < ms; i++) { if (what()) return true; run(1); }
  return what();
}
static bool away(void) { return radio_away(); }

static unsigned g_actions;
static void on_action(const struct nw_wifi_awdl_action_meta *m, const uint8_t *b, size_t n) { (void)m; (void)b; (void)n; g_actions++; }
static const struct nw_wifi_awdl_events kEvents = { .action_rx = on_action };
static void boot(void) {                 /* what the module's start and WifiAwdl.cpp's start do */
  CHECK(nw_vdev_table_init(&g_vdevs, (uint8_t[]){ 2, 0, 0, 0, 0, 1 }, 0) == 0);
  nw_roc_init(&g_roc, NULL, NULL);
  nw_awdl_bridge_init();
  nw_awdl_bridge_register_rx_filter(hw_filter, &hw);
}
static struct nw_awdl_proto g_peer;
static size_t peer_frame(uint8_t *f, bool mif) {   /* a frame a real peer would send now */
  size_t n = 0;
  if (!g_peer.enabled) { CHECK(nw_awdl_proto_init(&g_peer, kPeer, g_now) == 0); nw_awdl_proto_set_enabled(&g_peer, true, 1, g_now); }
  CHECK((mif ? nw_awdl_proto_build_mif : nw_awdl_proto_build_psf)(&g_peer, g_now * 1000u, f, NW_AWDL_MAX_FRAME_LEN, &n) == 0 && n > 45u);
  return n;
}
static unsigned logged(const char *what) { unsigned n = 0; for (unsigned i = 0; i < g_lines; i++) n += strstr(g_log[i].text, what) != NULL; return n; }

/* ---- the same calls to the hardware, with and without the diagnostics ---- */
static void case_trace(const char *path) {
  char asked[512];
  snprintf(asked, sizeof(asked), "%s.coex", path); g_coex_out = fopen(asked, "w"); CHECK(g_coex_out);
  boot();
  nw_wifi_awdl_set_events(&kEvents);
  uint8_t f[NW_AWDL_MAX_FRAME_LEN], eth[200] = { 0x33, 0x33, 0, 0, 0, 1, 2, 0x10, 0x20, 0x30, 0x40, 0x50, 0x86, 0xdd };
  g_beacons = g_data = true;
  run(500);
  nw_wifi_awdl_configure(1, 1, kMac);
  run(4000);
  for (int i = 0; i < 300; i++) {        /* a peer appears */
    size_t n = peer_frame(f, i & 1);
    deliver((unsigned)i % 6u, f, n, i % 3 ? 5745 : 2437);
    if (i % 7 == 0) (void)nw_wifi_awdl_tx(eth, sizeof(eth));
    if (i % 50 == 0) { hw.refuse = -EBUSY; }
    run(17);                             /* the driver takes every filter here: what follows a refusal is ours (case restore) */
  }
  static const unsigned every[] = { 500, 100, 17, 16, 15, 14, 5, 1, 20 };   /* not busy, a little, about the 16 frames per window that count, busy */
  for (unsigned i = 0; i < sizeof(every) / sizeof(every[0]); i++) { g_data_ms = every[i]; g_data_n = every[i] == 1u ? 3u : 1u; run(3000); }
  hw.stop_ms = 200; for (int i = 0; i < 5; i++) { if (until(away, 3000)) nw_awdl_bridge_preempt_roc(NW_ROC_END_PREEMPT_SCAN); run(400); } hw.stop_ms = 3;
  nw_wifi_awdl_configure(0, 0, kMac); run(300); nw_wifi_awdl_configure(1, 1, kMac); run(1000);
  status.freq_mhz = 5220; run(3000);
  nw_wifi_awdl_sleep_quiesce(); run(100); nw_wifi_awdl_configure(1, 1, kMac); run(1500);
  status.state = NW_STA_AUTH; run(500); status.state = NW_STA_UP; run(1500);
  nw_wifi_awdl_configure(0, 0, kMac); run(500);
  fprintf(stderr, "trace: %u requests, %u cancelled, %u filter changes, %u frames out\n", hw.requests, hw.cancels, hw.filters, hw.tx);
  CHECK(hw.requests > 50 && hw.tx > 100 && hw.cancels > 10 && hw.filters > 100);
  fclose(g_coex_out);
  FILE *o = fopen(path, "w"); CHECK(o); fwrite(g_trace, 1, g_trace_len, o); fclose(o);
}

/* ---- a start without awdl=1: en0 only ---- */
static void case_plain(const char *path) {   /* every answer the worker gets, and everything that is written, allocated or logged */
  boot(); g_beacons = g_data = true;
  for (unsigned i = 0; i < 4000; i++) {
    g_deaf = i % 23u > 11u; g_data_ms = 1u + i % 50u; run(1u + i * 37u % 400u);                /* now and then en0 hears nothing, for 2 s on the average */
    if (i % 5u == 0u) nw_awdl_bridge_preempt_roc(NW_ROC_END_PREEMPT_SCAN);                        /* en0 scans */
    if (i % 17u == 0u) { nw_awdl_bridge_quiesce_p2p_device(NW_ROC_END_PREEMPT_ROAM); status.freq_mhz = i & 1u ? 5180u : 2437u; }     /* joins, roams */
    if (i % 41u == 0u || i % 41u == 7u) {                                                      /* Wi-Fi off, and on again */
      const bool on = i % 41u == 7u;
      if (!on) nw_awdl_bridge_quiesce_p2p_device(NW_ROC_END_PREEMPT_SLEEP);
      g_dev.running = on; status.state = on ? NW_STA_UP : NW_STA_OFF;
    }
    if (i % 97u == 0u) nw_awdl_scan_event_hook(5745u, i & 1u, i & 2u, 0);
    trace("wait %u %u pending %d active %d; asked %u allocated %u logged %u", nw_awdl_bridge_next_wait_ms(1000), nw_awdl_bridge_next_wait_ms(20), nw_awdl_bridge_pending(),
          nw_awdl_bridge_is_active(), g_coex_asked, g_allocs, g_lines);
  }
  EQ(hw.requests + hw.filters + hw.cancels + hw.tx, 0);
  FILE *o = fopen(path, "w"); CHECK(o); fwrite(g_trace, 1, g_trace_len, o); fclose(o);
}

#ifdef WUJI_DIAG
/* ---- the record ---- */
static struct { const char *name; unsigned why; uint8_t f[1600]; size_t n; } g_bad[16];
static unsigned g_bads;
static void bad(const char *name, unsigned why, const uint8_t *f, size_t n) {
  g_bad[g_bads].name = name; g_bad[g_bads].why = why; memcpy(g_bad[g_bads].f, f, n); g_bad[g_bads++].n = n;
}
static void frames(void) {
  uint8_t f[1600] = { 0 }, g[1600];
  size_t n = peer_frame(f, true);
#define WITH(name, why, len, ...) do { memcpy(g, f, sizeof(g)); __VA_ARGS__; bad(name, why, g, len); } while (0)
  WITH("good", AWDL_WHY_OK, n, (void)0);
  WITH("no ack", AWDL_WHY_OK, n, g[0] = 0xe0);
  WITH("auxiliary", AWDL_WHY_OK, n, g[30] = 1);
  WITH("beacon", AWDL_WHY_NOTACT, n, g[0] = 0x80);
  WITH("header cut", AWDL_WHY_SHORT, 20, (void)0);
  WITH("body cut", AWDL_WHY_SHORT, NW_AWDL_MIN_ACTION_FRAME_LEN - 1, (void)0);
  WITH("too long", AWDL_WHY_LONG, NW_AWDL_MAX_FRAME_LEN + 1, (void)0);
  WITH("encrypted", AWDL_WHY_PROT, n, g[1] |= 0x40);
  WITH("block ack", AWDL_WHY_OTHER, 33, g[24] = 3);
  WITH("other vendor", AWDL_WHY_OTHER, n, g[26] ^= 1);
  WITH("other type", AWDL_WHY_OTHER, n, g[28] = 9);
  WITH("no version", AWDL_WHY_VERS, n, g[29] = 0);
  WITH("group source", AWDL_WHY_ADDR, n, g[10] |= 1);
  WITH("no destination", AWDL_WHY_ADDR, n, memset(g + 4, 0, 6));
  WITH("record past the end", AWDL_WHY_TLV, n, g[42] = 0x7f);
}
static unsigned long total(const struct awdl_diag_gen *g, unsigned why) {
  unsigned long t = 0;
  for (unsigned s = 0; s < AWDL_SRC_N; s++) for (unsigned w = 0; w < AWDL_WHY_N; w++) if (why == AWDL_WHY_N || w == why) t += g->in[s][w];
  return t;
}

/* Without awdl=1 the board never calls nw_wifi_awdl_set_events(): nothing is allocated, sampled, logged or counted. */
static void case_off(void) {
  boot(); frames();
  nw_wifi_stats.frames = 1; g_beacons = g_data = true;
  for (unsigned i = 0; i < g_bads; i++)
    for (unsigned s = 0; s < AWDL_SRC_N; s++) EQ(nw_awdl_diag_gate(s, g_bad[i].f, g_bad[i].n, 5180), nw_awdl_is_action_frame(g_bad[i].f, g_bad[i].n));
  nw_awdl_diag_early(2, 1, 0); nw_awdl_scan_fw_event(EV_FOREIGN, 0, 5745, 0xa001); nw_awdl_scan_fw_event(EV_COMPLETED, 0, 5745, 0); nw_awdl_diag_mpdu(2, 1);
  run(60000); g_deaf = true; run(60000); g_deaf = false; run(5000);
  char t[64]; EQ(g_awdl_rescue.tick_ms, 0);
  CHECK(!g_awdl_diag); EQ(nw_wifi_awdl_diag_text(t, sizeof(t)), 0); EQ(g_allocs, 0); EQ(g_samples, 0); EQ(g_lines, 0); EQ(hw.requests, 0);
  nw_wifi_awdl_set_events(NULL); CHECK(!g_awdl_diag); EQ(g_allocs, 0);
}

static void case_gates(void) {
  boot(); frames();
  nw_wifi_awdl_set_events(&kEvents);
  CHECK(g_awdl_diag); EQ(g_allocs, 1);
  const struct awdl_diag_gen *g = &g_awdl_diag->gen[AWDL_DIAG_GENS];
  for (unsigned i = 0; i < g_bads; i++) {
    enum nw_mgmt_rx_class c = nw_awdl_classify_rx_frame(g_bad[i].f, g_bad[i].n, 5745, -50, 1, NULL);
    const bool awdl = c == NW_MGMT_RX_AWDL_PSF || c == NW_MGMT_RX_AWDL_MIF || c == NW_MGMT_RX_AWDL_ACTION;
    EQ(awdl, g_bad[i].why == AWDL_WHY_OK);
    for (unsigned s = 0; s < AWDL_SRC_N; s++) {
      const uint32_t before = g->in[s][g_bad[i].why]; const unsigned long all = total(g, AWDL_WHY_N);
      EQ(nw_awdl_diag_gate(s, g_bad[i].f, g_bad[i].n, 5745), nw_awdl_is_action_frame(g_bad[i].f, g_bad[i].n));
      if (g->in[s][g_bad[i].why] != before + 1u) { fprintf(stderr, "FAIL %s, entry %u: not counted as %u\n", g_bad[i].name, s, g_bad[i].why); exit(1); }
      EQ(total(g, AWDL_WHY_N), all + 1);
    }
  }
  nw_awdl_diag_early(3, 1, 1); nw_awdl_diag_early(2, 0, 1); nw_awdl_diag_early(4, 0, 0);
  EQ(g->in[3][AWDL_WHY_FCS], 1); EQ(g->in[3][AWDL_WHY_DECAP], 0); EQ(g->in[2][AWDL_WHY_DECAP], 1); EQ(total(g, AWDL_WHY_FCS) + total(g, AWDL_WHY_DECAP), 2);
  /* TLV failure breakdown: only "record past the end" (MIF, c=0 overflow) tripped AWDL_WHY_TLV above. */
  EQ(g->tlv[0] + g->tlv[1] + g->tlv[2] + g->tlv[3] + g->tlv[5], 0); EQ(g->tlv[4], AWDL_SRC_N); EQ(g->tlv[6], 0); EQ(g->tlv[7], AWDL_SRC_N); EQ(g->tlv[8], 0);
  uint8_t base[NW_AWDL_MAX_FRAME_LEN], tf[NW_AWDL_MAX_FRAME_LEN]; const size_t bn = peer_frame(base, false);
#define TLV_CASE(st, len, ...) do { memset(tf, 0, sizeof(tf)); memcpy(tf, base, bn); tf[30] = (st); __VA_ARGS__; \
  EQ(nw_awdl_classify_rx_frame(tf, (len), 5745, -50, 1, NULL), NW_MGMT_RX_MALFORMED); \
  EQ(nw_awdl_diag_gate(AWDL_SRC_MON, tf, (len), 5745), nw_awdl_is_action_frame(tf, (len))); } while (0)
  TLV_CASE(NW_AWDL_SUBTYPE_PSF, bn + 1u, tf[bn] = 0u);                                                                /* p0: 1B zero pad */
  TLV_CASE(NW_AWDL_SUBTYPE_MIF, bn + 2u, tf[bn] = 0u; tf[bn + 1u] = 0u);                                              /* p0: 2B zero pad */
  TLV_CASE(NW_AWDL_SUBTYPE_PSF, bn + 4u, memset(tf + bn, 0, 4u));                                                     /* p0: 4B zero pad */
  TLV_CASE(1u, NW_AWDL_MIN_ACTION_FRAME_LEN + 1u, tf[NW_AWDL_MIN_ACTION_FRAME_LEN] = 0u);                             /* p0: 1B zero body at c=0 */
  TLV_CASE(NW_AWDL_SUBTYPE_PSF, bn + 1u, tf[bn] = 0x15u);                                                             /* p1: 1B non-zero tail */
  TLV_CASE(1u, bn + 2u, tf[bn] = 0u; tf[bn + 1u] = 1u);                                                               /* p1: 2nd byte non-zero */
  TLV_CASE(NW_AWDL_SUBTYPE_PSF, bn + 4u, tf[bn] = 0xde; tf[bn + 1u] = 0xad; tf[bn + 2u] = 0xbe; tf[bn + 3u] = 0xef);  /* f4: 4B FCS tail after valid TLVs */
  TLV_CASE(NW_AWDL_SUBTYPE_MIF, bn + 7u, tf[bn] = 0x12; tf[bn + 1u] = 8u; tf[bn + 2u] = 0u);                          /* m4: last TLV short by 4B */
  TLV_CASE(NW_AWDL_SUBTYPE_PSF, bn + 4u, tf[bn] = 0x12; tf[bn + 1u] = 5u; tf[bn + 2u] = 0u; tf[bn + 3u] = 0xaa);      /* m4 beats f4 when r=1 and tl=5 */
  TLV_CASE(2u, NW_AWDL_MIN_ACTION_FRAME_LEN + 4u, tf[40] = 0xde; tf[41] = 0u; tf[42] = 0x20; tf[43] = 0xef);          /* o0 beats f4 when c=0 */
  TLV_CASE(5u, bn + 10u, tf[bn] = 0x12; tf[bn + 1u] = 20u; tf[bn + 2u] = 0u);                                         /* ov: mid-stream overflow != 4B */
#undef TLV_CASE
  EQ(g->tlv[0], 4); EQ(g->tlv[1], 2); EQ(g->tlv[2], 1); EQ(g->tlv[3], 2); EQ(g->tlv[4], AWDL_SRC_N + 1u); EQ(g->tlv[5], 1);
  EQ(g->tlv[6], 5); EQ(g->tlv[7], AWDL_SRC_N + 2u); EQ(g->tlv[8], 4);
  EQ(g->tlv[0] + g->tlv[1] + g->tlv[2] + g->tlv[3] + g->tlv[4] + g->tlv[5], total(g, AWDL_WHY_TLV));
  EQ(g->tlv[6] + g->tlv[7] + g->tlv[8], total(g, AWDL_WHY_TLV));
}

static bool home(void) { return !radio_away() && hw.state == DRV_IDLE; }
static const struct awdl_diag_roc *last(void) { return &g_awdl_diag->roc[(g_awdl_diag->rocs - 1u) % AWDL_DIAG_ROCS]; }
static void case_rocs(void) {
  boot(); nw_wifi_awdl_set_events(&kEvents);
  hw.ready_ms = 7; g_beacons = g_data = true;
  nw_wifi_awdl_configure(1, 1, kMac);
  run(5000);
  const struct awdl_diag *d = g_awdl_diag;
  CHECK(hw.requests > 5); EQ(d->rocs, hw.requests); EQ(d->all.home, 0); EQ(d->all.off + !d->folded, hw.requests);
  CHECK(until(home, 200)); run(1);
  const uint64_t back = hw.last_back;
  const struct awdl_diag_roc *r = last();
  EQ(r->seq, hw.requests); EQ(r->gen, 1); EQ(r->ready, 7); EQ(r->dwell, r->ask); EQ(r->end, NW_ROC_END_EXPIRED); EQ(r->fw, 1); EQ(r->reason, 0);
  EQ(r->on, 1); EQ(r->on_rc, 0); EQ(r->off, 0); EQ(r->off_rc, 0); EQ(r->switches, 2); EQ(r->home, 0);
  run(110);                              /* the first beacon and frame after it, not a later one */
  CHECK(r->beacon != AWDL_DIAG_NEVER && r->beacon <= 101 && r->data != AWDL_DIAG_NEVER && r->data <= 21);
  const uint16_t beacon = r->beacon, data = r->data;
  const uint32_t seq = r->seq;
  if (hw.requests == seq) { run(60); if (hw.requests == seq) { EQ(r->beacon, beacon); EQ(r->data, data); } }
  CHECK(back + data <= g_now);

  /* stopped by us; the firmware's word comes 200 ms later, when ath12k has given up (150 ms) */
  hw.stop_ms = 200; CHECK(until(away, 3000)); run(3);
  r = last();
  nw_awdl_bridge_preempt_roc(NW_ROC_END_PREEMPT_SCAN);
  EQ(r->end, NW_ROC_END_PREEMPT_SCAN); EQ(r->fw, 0); EQ(d->late, 0); EQ(r->dwell, g_now - hw.last_ready); CHECK(r->dwell >= 150);
  scan_waiting = true; run(100); scan_waiting = false;
  EQ(r->fw, 2); EQ(r->reason, 1); EQ(d->late, 1);
  hw.stop_ms = 3;

  /* refused: counted, and no record of a stay that never was */
  const uint32_t rocs = d->rocs, off = d->all.off;
  hw.refuse = -EBUSY; while (hw.refuse) run(1);
  EQ(d->all.refused, 1); EQ(d->refused_rc, -EBUSY); EQ(d->rocs, rocs); EQ(d->all.off, off + 1);
  run(3000);
  EQ(d->rocs, hw.requests);

  /* en0's own channel counts apart; the driver refuses the filter */
  status.freq_mhz = 5745; run(3000); CHECK(d->all.home > 0);
  EQ(d->all.off + d->all.home + !d->folded, hw.requests);
  hw.filter_rc = -5; const uint32_t bads = d->filter_bad; run(1000); CHECK(d->filter_bad > bads); EQ(d->filter_rc, -5); EQ(last()->on_rc | last()->off_rc, -5);
}

static uint16_t g_seq;
static void send(unsigned src, unsigned kind, const uint8_t *sa) {   /* kind: 0 PSF, 3 MIF, else auxiliary */
  uint8_t f[NW_AWDL_MAX_FRAME_LEN]; size_t n = peer_frame(f, kind == 3u);
  f[30] = (uint8_t)kind; if (sa) memcpy(f + 10, sa, 6);
  g_seq++; f[22] = (uint8_t)(g_seq << 4); f[23] = (uint8_t)(g_seq >> 4);
  deliver(src, f, n, 5745);
}
static void case_runtimes(void) {
  boot(); nw_wifi_awdl_set_events(&kEvents);
  const struct awdl_diag *d = g_awdl_diag;
  nw_wifi_awdl_configure(1, 1, kMac); worker();
  CHECK(nw_awdl_bridge_is_active()); EQ(d->gens, 1);
  const struct awdl_diag_gen *g1 = d->cur;
  EQ(g1->gen, 1);
  for (int i = 0; i < 40; i++) send(1, 0, NULL);          /* 32 places */
  { uint8_t f[NW_AWDL_MAX_FRAME_LEN]; size_t n = peer_frame(f, false); f[23] = 0x77; deliver(1, f, n, 5745); deliver(2, f, n, 5745); }   /* one frame, two entries */
  worker();                                              /* takes 16 */
  EQ(g1->popped, 16); EQ(g1->psf, 16); EQ(g_actions, 16); EQ(g1->board, 16);
  nw_wifi_awdl_configure(0, 0, kMac); worker();
  CHECK(!nw_awdl_bridge_is_active());
  EQ(g1->in[1][0], 41); EQ(g1->in[2][0], 1); EQ(g1->ring.rx_psf, 41); EQ(g1->ring.rx_dedup_dropped, 1); EQ(g1->ring.rx_dropped_full, 9);
  EQ(g1->ring.rx_enqueued, 32); EQ(g1->left, 16); EQ(g1->popped + g1->left, g1->ring.rx_enqueued);
  EQ(total(g1, AWDL_WHY_OK), g1->ring.rx_enqueued + g1->ring.rx_dropped_full + g1->ring.rx_dedup_dropped);
  for (int i = 0; i < 5; i++) send(0, 0, NULL);           /* nobody is there */
  EQ(d->gen[AWDL_DIAG_GENS].in[0][0], 5); EQ(g1->in[0][0], 0);

  nw_wifi_awdl_configure(1, 1, kMac); worker();
  const struct awdl_diag_gen *g2 = d->cur;
  EQ(g2->gen, 2); CHECK(g2 != g1);
  for (int i = 0; i < 3; i++) send(0, 3, NULL);
  send(4, 1, NULL); send(5, 0x10, NULL); send(1, 0, kMac);   /* two auxiliary ones, our own back */
  worker();
  EQ(g2->popped, 6); EQ(g2->mif, 3); EQ(g2->aux, 2); EQ(g2->self, 1); EQ(g2->psf, 0); EQ(g2->board, 5); EQ(g2->off + g2->bad, 0);
  CHECK(g2->sync >= 3 && g2->sync <= 5); EQ(g1->popped, 16); EQ(g1->mif, 0);
  for (int i = 0; i < 7; i++) { nw_wifi_awdl_configure(0, 0, kMac); worker(); nw_wifi_awdl_configure(1, 1, kMac); worker(); }
  EQ(d->cur->gen, 9); EQ(d->cur->popped, 0); EQ(total(d->cur, AWDL_WHY_N), 0);      /* the place of g1 */
  for (int i = 0; i < 100; i++) { nw_wifi_awdl_configure(0, 0, kMac); worker(); nw_wifi_awdl_configure(1, 1, kMac); worker(); }
  CHECK(d->unsaid > 100); CHECK(logged(" starts") <= AWDL_DIAG_EVENTS);
}

static unsigned timed(void) { return logged(" rx +") + logged(" roc off ") + logged(" ret bcn ") + logged(" in g") + logged(" act g") + logged(" pro g"); }
static void case_stall(void) {
  boot(); nw_wifi_awdl_set_events(&kEvents); g_system = unwatched;
  g_beacons = g_data = true;
  run(60000); EQ(logged(" stall "), 0); CHECK(timed() >= 5 && timed() <= 6); EQ(g_coex_asked, 0);      /* it only looks */
  nw_wifi_awdl_configure(1, 1, kMac); run(120000); EQ(logged(" stall "), 0);
  nw_wifi_awdl_configure(0, 0, kMac); run(100);
  g_data = false; run(20000); EQ(logged(" stall "), 0);          /* idle: the access point is still heard */
  g_tx_enqueued += 9; run(3000); EQ(logged(" stall "), 0);
  g_tx_enqueued += 30; run(300); EQ(logged(" stall unanswered"), 1);  /* we send, nobody answers */
  g_data = true; run(1000); EQ(logged("stall over"), 1);
  g_data = g_beacons = false; const uint64_t t = g_now; run(3500); EQ(logged(" stall silent"), 1);
  for (unsigned i = 0; i < g_lines; i++) if (strstr(g_log[i].text, " stall silent")) CHECK(g_log[i].ms - t <= 3300);
  run(120000); EQ(logged(" stall silent"), 2);                    /* two of one stall, 20 s apart */
  CHECK(logged(" s1 reo") == 3 && logged(" s2 exc") == 3 && logged(" s3 irq") == 3);
  g_data = g_beacons = true; run(5000); EQ(logged("stall over"), 2);
  for (int i = 0; i < 20; i++) { g_data = g_beacons = false; run(4000); g_data = g_beacons = true; run(4000); }
  CHECK(logged(" stall silent") + logged(" stall unanswered") <= AWDL_DIAG_SHOTS + 2u);
  status.state = NW_STA_IDLE; g_data = g_beacons = false; const unsigned n = logged(" stall "); run(600000); EQ(logged(" stall "), n);   /* not joined */
}

#ifdef WUJI_TRY
/* where en0's frames went while the radio was away */
static size_t beacon(uint8_t *f, unsigned first, unsigned bits, uint8_t mask, unsigned cut) {      /* TIM: `bits` bytes from `first` on, with `mask` in the last */
  memset(f, 0, 128); f[0] = 0x80; memcpy(f + 16, status.bssid, 6); size_t n = NW_IEEE80211_HDR_LEN + 12u; f[n + 1u] = 6; n += 8u;       /* an SSID before it */
  if (bits) { f[n] = 5; f[n + 1u] = (uint8_t)(3u + bits); f[n + 4u] = (uint8_t)first | 1u; f[n + 4u + bits] = mask; n += 5u + bits; } return n - cut;
}
static void mpdus(unsigned n, int fate) { while (n--) nw_awdl_diag_mpdu(fate, 1); }
static void case_timeout(void) {
  boot(); nw_wifi_awdl_set_events(&kEvents); hw.ready_ms = 7; g_beacons = g_data = true; nw_wifi_awdl_configure(1, 1, kMac); run(5000);
  const struct awdl_diag *d = g_awdl_diag; const struct awdl_diag_roc *r;
  /* it went out, and ath12k gave up on it after 300 ms without an answer: the firmware gets to it all the same, from 320 to 500 ms */
  { const uint32_t refused = d->all.refused, late = d->late; hw.no_start = true; while (hw.no_start) run(1);
    r = last(); EQ(d->rocs, hw.requests); EQ(d->all.refused, refused); EQ(r->end, NW_ROC_END_START_TIMEOUT); EQ(r->ready, AWDL_DIAG_NEVER); EQ(nw_awdl_diag_tx_when(), 1);
    CHECK(until(away, 100)); EQ(nw_awdl_diag_tx_when(), 2); run(150); EQ(r->seq, hw.requests); EQ(r->fw, 0); run(100); EQ(r->ready, 320); EQ(r->dwell, 180); EQ(r->fw, 2); EQ(r->told, 0); EQ(d->late, late + 1); run(3000); EQ(d->rocs, hw.requests); }
  /* the word about an earlier one, or one without a number from a firmware that has them: this one goes on */
  CHECK(until(home, 300)); CHECK(until(away, 3000)); run(3); r = last();
  { const uint32_t late = d->late; nw_awdl_scan_fw_event(EV_EXIT, 0, 5745, hw.id - 1u); nw_awdl_scan_fw_event(EV_COMPLETED, 0, 5745, hw.id - 1u); nw_awdl_scan_fw_event(EV_COMPLETED, 0, 5745, 0);
    EQ(d->late, late + 2); EQ(r->fw, 0); EQ(d->left_ms, 0); CHECK(until(home, 300)); EQ(r->dwell, r->ask); EQ(r->fw, 1); EQ(r->told, 0); }
}
static void case_ways(void) {
  uint8_t f[128];
  EQ(awdl_diag_tim(f, beacon(f, 0, 1, 1u << 5, 0), 5), AWDL_TIM_SET); EQ(awdl_diag_tim(f, beacon(f, 0, 1, 1u << 5, 0), 4), AWDL_TIM_CLEAR); EQ(awdl_diag_tim(f, beacon(f, 0, 0, 0, 0), 5), AWDL_TIM_NONE);
  EQ(awdl_diag_tim(f, beacon(f, 0, 1, 1u << 5, 1), 5), AWDL_TIM_CUT); EQ(awdl_diag_tim(f, beacon(f, 0, 1, 1u << 5, 0), 0), AWDL_TIM_CUT); EQ(awdl_diag_tim(f, 24, 5), AWDL_TIM_NONE);
  EQ(awdl_diag_tim(f, beacon(f, 4, 3, 1u << 1, 0), 49), AWDL_TIM_SET); EQ(awdl_diag_tim(f, beacon(f, 4, 3, 1u << 1, 0), 41), AWDL_TIM_CLEAR); EQ(awdl_diag_tim(f, beacon(f, 4, 3, 0xff, 0), 57), AWDL_TIM_CLEAR); EQ(awdl_diag_tim(f, beacon(f, 4, 3, 0xff, 0), 9), AWDL_TIM_CLEAR);
  { const size_t n = beacon(f, 4, 3, 0, 0); f[n] = 0xff; EQ(awdl_diag_tim(f, n, 57), AWDL_TIM_CLEAR); }              /* what follows the bitmap is not of it */
  boot(); EQ(nw_awdl_diag_tx_when(), 0); nw_wifi_awdl_set_events(&kEvents); status.freq_mhz = 5220; nw_wifi_awdl_configure(1, 1, kMac); g_reo = 1000; run(3000); const struct awdl_diag *d = g_awdl_diag; EQ(d->win.idle_ms, 0);
  for (unsigned own = 0; own < 2u; own++) {
    const struct awdl_diag_sum was = d->all; CHECK(until(home, 200));
    do { CHECK(until(home, 300)); CHECK(until(away, 3000)); run(1); } while (last()->home != own); const struct awdl_diag_roc *r = last();
    EQ(nw_awdl_diag_tx_when(), 2u + own); nw_awdl_diag_tx_done(2u + own, 1); nw_awdl_diag_tx_done(2u + own, 0); nw_awdl_diag_tx_done(2u + own, 1); nw_awdl_diag_tx_done(0, 1); nw_awdl_diag_tx_done(9, 1);
    g_reo += 5; mpdus(24, 1); mpdus(40, 2); mpdus(5, 0); mpdus(1, -22); nw_awdl_mon_stat_hook(6, 0); nw_wifi_stats.frames += 11; g_waiting = 9;
    CHECK(until(home, 300)); EQ(nw_awdl_diag_tx_when(), 1); g_reo += 2; mpdus(8, 1); g_waiting = 3; CHECK(r->data == AWDL_DIAG_NEVER); nw_wifi_stats.frames += 1; worker();
    EQ(r->wait[0], 0); EQ(r->wait[1], 9); EQ(r->wait[2], 3); EQ(r->tim, -1); static const uint16_t in[] = { 5, 6, 70, 40, 6, 11 }, to[] = { 2, 0, 8, 0, 0, 1 }; EQ(memcmp(r->rx[0], in, sizeof(in)) | memcmp(r->rx[1], to, sizeof(to)), 0);
    status.state = NW_STA_UP; run(300); memset(f, 0, sizeof(f)); deliver(0, f, beacon(f, 0, 1, 2, 0), 5220);                      /* its first beacon: g_aid is 1 */
    if (last() == r) EQ(r->tim, AWDL_TIM_SET);
    g_waiting = 0; const unsigned n = d->rocs; while (d->rocs == n) run(1);             /* counted with the next request */
    CHECK(!d->ready_ms); EQ(nw_awdl_diag_tx_when(), 1);      /* asked for, and not there yet */
    EQ(d->all.rx[own][AWDL_RX_REO] - was.rx[own][AWDL_RX_REO], 5); EQ(d->all.rx[own][AWDL_RX_EN0] - was.rx[own][AWDL_RX_EN0], 11); EQ(d->all.rx[own][AWDL_RX_DROP] - was.rx[own][AWDL_RX_DROP], 6);
    EQ(d->all.up[1u + own][1] - was.up[1u + own][1], 2); EQ(d->all.up[1u + own][0] - was.up[1u + own][0], 1); EQ(d->all.up[2u - own][1], was.up[2u - own][1]);
    CHECK(d->all.miss[own] > was.miss[own] || d->all.miss[!own] > was.miss[!own]);      /* those before it, with no frame at all */
  }
  /* it says that it leaves the channel, and 19 ms later that it is over: what comes 12 ms after the first is no part of the stay */
  hw.tail_ms = 19; run(1000);
  { do { CHECK(until(home, 300)); CHECK(until(away, 3000)); run(1); } while (last()->home); const struct awdl_diag_roc *r = last(); const uint64_t there = hw.last_ready; while (radio_away()) run(1);
    EQ(r->dwell, g_now - 1u - there); EQ(r->dwell, r->ask); EQ(nw_awdl_diag_tx_when(), 1); EQ(r->fw, 0); EQ(r->told, AWDL_DIAG_NEVER); run(11); g_reo += 2; mpdus(3, 2); nw_wifi_stats.frames++; worker(); EQ(r->fw, 0); run(8);
    EQ(r->fw, 1); EQ(r->told, 19); EQ(r->data, 12); EQ(r->dwell, r->ask); static const uint16_t none[AWDL_RX_N], after[] = { 2, 0, 3, 3, 0, 1 }; EQ(memcmp(r->rx[0], none, sizeof(none)) | memcmp(r->rx[1], after, sizeof(after)), 0); }
  hw.tail_ms = 0; run(1000);
  /* something waits, and nothing is taken; beacons that say so, one after the other */
  const uint32_t idle = d->all.idle_ms, tim = d->all.tim_ms; deliver(0, f, beacon(f, 0, 1, 0, 0), 5220); g_waiting = 4; for (unsigned i = 0; i < 400u; i++) { if (i < 250u) nw_awdl_diag_mpdu(1, 1); run(10); if (i % 10u == 0u) deliver(0, f, beacon(f, 0, 1, i < 300u ? 2 : 0, 0), 5220); }
  CHECK(idle < 1400 && d->all.idle_ms >= 1450 && d->all.idle_ms <= 1550); CHECK(tim < 2500 && d->all.tim_ms >= 2800 && d->all.tim_ms <= 3000); CHECK(d->all.tim[AWDL_TIM_SET] >= 20 && d->all.tim[AWDL_TIM_CLEAR] == 11u);
  g_aid = 0; run(300); deliver(0, f, beacon(f, 0, 1, 2, 0), 5220); EQ(d->all.tim[AWDL_TIM_CUT], 1);
  run(110000); CHECK(logged(" dl own r") >= 1 && logged(" ul home ") >= 1);                                                /* one of ten lines each */
  char b[160]; struct awdl_diag_sum s; memset(&s, 0, sizeof(s)); for (unsigned i = 0; i < 6u; i++) s.rx[1][i] = i % 5u ? 99999 : 2400000;      /* the most 100 s can hold */
  s.miss[1] = s.home = 120; s.idle_ms = 99999; for (unsigned i = 0; i < 4u; i++) s.tim[i] = 999; s.tim_ms = 99999;
  s.up[0][1] = 20000000; s.up[0][0] = 99999; s.up[1][1] = 99999; s.up[1][0] = 9999; s.up[2][1] = 2400000; s.up[2][0] = 99999;
  if (awdl_diag_text_down(b, sizeof(b), &s, 1023) > 87) FAIL("%zu: %s", strlen(b), b); if (awdl_diag_text_up(b, sizeof(b), &s) > 87) FAIL("%zu: %s", strlen(b), b);
  static char t[32 * 1024]; nw_awdl_diag_link(-105); nw_awdl_diag_link(0); nw_awdl_diag_link(0); run(300); CHECK(nw_wifi_awdl_diag_text(t, sizeof(t)) && strstr(t, " links 2 lost 1 owed 0 ") && strstr(t, "\nframes in all reo ") && strstr(t, "\nframes in own stays reo ") && strstr(t, "\nsent acked/not: outside 0/0 own stays 2/1 other stays 2/1;") && strstr(t, " tim ") && strstr(t, "\ntry 0\n") && strstr(t, " told 19\n"));
}
#endif

static void case_text(void) {
  static char t[32 * 1024], small[100];
  boot(); nw_wifi_awdl_set_events(&kEvents); EQ(logged("diag on, wuji-src "), 1); g_system = unwatched;
  g_beacons = g_data = true; hw.ready_ms = 40;
  for (int i = 0; i < 6; i++) { nw_wifi_awdl_configure(1, 1, kMac); for (int j = 0; j < 40; j++) send((unsigned)j % 6u, j & 1 ? 3 : 0, NULL); run(15000); nw_wifi_awdl_configure(0, 0, kMac); run(200); }
  EQ(logged(" tlv g"), 0);
  g_data = g_beacons = false; run(30000);
  struct awdl_diag *d = g_awdl_diag;                              /* the longest numbers a day can make */
  g_now += 80000000u; d->line = 99000;
  for (unsigned g = 0; g <= AWDL_DIAG_GENS; g++) {
    for (unsigned s = 0; s < AWDL_SRC_N; s++) for (unsigned w = 0; w < AWDL_WHY_N; w++) d->gen[g].in[s][w] = 90000;
    for (unsigned k = 0; k < 9u; k++) d->gen[g].tlv[k] = 540000;
  }
  nw_wifi_awdl_configure(1, 1, kMac); worker();
  { uint8_t tf[NW_AWDL_MAX_FRAME_LEN] = { 0 }; const size_t bn = peer_frame(tf, false); tf[bn] = 0u; deliver(AWDL_SRC_MON, tf, bn + 1u, 5745); }
  run(200); nw_wifi_awdl_configure(0, 0, kMac); run(200);
  EQ(logged(" tlv g"), 1); CHECK(logged(" tlv g7 p1/0 f0 m0 o0/0 st 1/0/0") == 1);
  { char b[160]; if (awdl_diag_text_tlv(b, sizeof(b), &d->gen[AWDL_DIAG_GENS]) > 87) FAIL("%zu: %s", strlen(b), b); }
  nw_wifi_awdl_configure(1, 1, kMac); run(120000);
#ifdef WUJI_TRY
  for (unsigned i = 0; i < AWDL_DIAG_ROCS; i++) for (unsigned k = 0; k < 2u * AWDL_RX_N; k++) d->roc[i].rx[k / AWDL_RX_N][k % AWDL_RX_N] = 65535;
#endif
  const size_t n = nw_wifi_awdl_diag_text(t, sizeof(t));
  CHECK(n > 4000 && n < sizeof(t) - 1024 && strlen(t) == n && t[n - 1] == '\n');
  CHECK(strstr(t, "wuji-src ") == t && strstr(t, "runtime on") && strstr(t, " (now)") && strstr(t, "g0 from "));
  CHECK(strstr(t, "\ntlv g0 p540000/540000 f540000 m540000 o540000/540000 st 540000/540000/540000\n"));
  CHECK(strstr(t, "\ntlv g7 p1/0 f0 m0 o0/0 st 1/0/0\n"));
  unsigned rocs = 0; for (char *p = t; (p = strstr(p, "\n#")); p++) rocs++;
  EQ(rocs, AWDL_DIAG_ROCS);
  EQ(nw_wifi_awdl_diag_text(small, sizeof(small)), sizeof(small) - 1); EQ(strlen(small), sizeof(small) - 1);
  for (unsigned i = 0; i < g_lines; i++) {                        /* the module's log keeps 100 characters of a line */
    const char *l = g_log[i].text;
    if (strncmp(l, "awdl: d", 7) || l[7] < '0' || l[7] > '9') continue;
    if (strlen(l) > 100) { fprintf(stderr, "FAIL %zu characters: %s\n", strlen(l), l); exit(1); }
    for (const char *p = l; *p; p++) CHECK(!(p[0] == ':' && p[1] && p[2] && p[3] == ':'));     /* no address */
  }
  CHECK(!strstr(t, "02:") && !strstr(t, "aabb"));
}

#ifdef WUJI_STOP
/* ---- awdl0 down, Wi-Fi off, sleep, suspended: the radio goes home and stays there ---- */
static unsigned g_stop_how;
static void stop_it(unsigned how) {
  if (how == 0) nw_wifi_awdl_admin(0);
  else if (how == 1) nw_wifi_awdl_configure(0, 0, kMac);
  else nw_wifi_awdl_sleep_quiesce();
}
static void start_it(unsigned how) { if (how == 0) nw_wifi_awdl_admin(1); else nw_wifi_awdl_configure(1, 1, kMac); }
static uint64_t when(const char *what) { for (unsigned i = g_lines; i > 0; i--) if (strstr(g_log[i - 1u].text, what)) return g_log[i - 1u].ms; return 0; }
static void running(void) {                /* a runtime with a peer, and the radio away with the filter open */
  boot(); nw_wifi_awdl_set_events(&kEvents); g_beacons = g_data = true; g_system = unwatched;
  nw_wifi_awdl_configure(1, 1, kMac); run(3000); send(1, 0, NULL); run(50);
  CHECK(until(away, 3000)); run(2); CHECK(hw.filter > 0 && radio_away() && g_awdl_rt->hw_roc_ready);
}
static const uint8_t kEth[200] = { 0x33, 0x33, 0, 0, 0, 1, 2, 0x10, 0x20, 0x30, 0x40, 0x50, 0x86, 0xdd };

static void case_stop(void) {              /* the firmware answers in time */
  running();
  for (unsigned how = 0; how < 3; how++) {
    for (int i = 0; i < 5; i++) EQ(nw_wifi_awdl_tx(kEth, sizeof(kEth)), 0);
    const unsigned cancels = hw.cancels, stops = g_awdl_radio.stops;
    const uint64_t t = g_now;
    stop_it(how);
    struct nw_wifi_awdl_status said; nw_wifi_awdl_status_get(&said); EQ(said.enabled, 0);
    EQ(g_awdl_rt->tx_count, 0); EQ(nw_wifi_awdl_tx(kEth, sizeof(kEth)), -ENETDOWN);      /* at once, before the worker looks */
    worker();
    CHECK(!nw_awdl_bridge_is_active() && !radio_away()); EQ(hw.cancels, cancels + 1); EQ(hw.filter, 0); EQ(hw.scans, 0);
    EQ(g_awdl_radio.stops, stops + 1); EQ(g_awdl_radio.unsure, 0);
    CHECK(when(" confirmed after ") >= hw.last_back && hw.last_back > t); EQ(when(" confirmed after ") - t, hw.stop_ms);
    const unsigned requests = hw.requests, filters = hw.filters, tx = hw.tx;
    EQ(nw_wifi_awdl_tx(kEth, sizeof(kEth)), -ENETDOWN); CHECK(!g_awdl_cfg.early_tx);
    run(20000);
    EQ(hw.requests, requests); EQ(hw.filters, filters); EQ(hw.tx, tx); EQ(hw.filter, 0);
    start_it(how); run(1000);
    CHECK(nw_awdl_bridge_is_active() && hw.requests > requests);
    CHECK(until(away, 3000)); run(8);
  }
  /* a request that cfg80211 turns down leaves nothing to wait for */
  CHECK(until(home, 300)); hw.refuse = -EBUSY; while (hw.refuse) run(1);
  { const unsigned n = hw.requests; run(500); CHECK(hw.requests > n); }
  /* told twice, or for two reasons: one start does not undo the other */
  nw_wifi_awdl_admin(0); nw_wifi_awdl_admin(0); nw_wifi_awdl_configure(0, 0, kMac); run(500); const unsigned requests = hw.requests, stops = g_awdl_radio.stops;
  nw_wifi_awdl_configure(1, 1, kMac); run(3000); CHECK(!nw_awdl_bridge_is_active()); EQ(hw.requests, requests);
  nw_wifi_awdl_configure(0, 0, kMac); nw_wifi_awdl_admin(1); run(3000); CHECK(!nw_awdl_bridge_is_active()); EQ(hw.requests, requests);
  nw_wifi_awdl_configure(1, 1, kMac); nw_wifi_awdl_admin(1); run(3000); CHECK(nw_awdl_bridge_is_active()); CHECK(hw.requests > requests); EQ(g_awdl_radio.stops, stops);
}

static void case_down_first(void) {        /* down before anything is asked for: as after boot */
  boot(); nw_wifi_awdl_set_events(&kEvents); g_beacons = g_data = true;
  nw_wifi_awdl_admin(0); run(100); const unsigned allocs = g_allocs;
  nw_wifi_awdl_configure(1, 1, kMac); EQ(nw_wifi_awdl_tx(kEth, sizeof(kEth)), -ENETDOWN); run(5000);
  CHECK(!nw_awdl_bridge_is_active() && !g_awdl_cfg.early_tx); EQ(hw.requests, 0); EQ(hw.filters, 0); EQ(logged(" stop "), 0); CHECK(g_allocs <= allocs + 1);
  nw_wifi_awdl_admin(1); run(1000); CHECK(nw_awdl_bridge_is_active() && hw.requests > 0);
}

static void case_quick(void) {             /* down and up again before the worker looks */
  running();
  for (unsigned how = 0; how < 3; how++) {
    for (int i = 0; i < 5; i++) EQ(nw_wifi_awdl_tx(kEth, sizeof(kEth)), 0);
    const uint32_t gens = g_awdl_diag->gens; const unsigned cancels = hw.cancels;
    CHECK(radio_away());
    stop_it(how); start_it(how); worker();
    EQ(g_awdl_diag->gens, gens + 1); EQ(hw.cancels, cancels + 1); CHECK(nw_awdl_bridge_is_active()); EQ(g_awdl_rt->tx_count, 0); CHECK(!g_awdl_rt->proto.peers[0].in_use);
    run(1000); EQ(g_awdl_radio.unsure, 0); EQ(g_awdl_radio.stops, how + 1);
    send(1, 0, NULL); CHECK(until(away, 3000)); run(8);
  }
  /* again and again, at any moment of a stay */
  hw.ready_ms = 9;
  for (unsigned i = 0; i < 300; i++) { stop_it(i % 3u); if (i & 1u) run(i % 5u); start_it(i % 3u); run(i % 37u); }
  run(3000); EQ(g_awdl_radio.unsure, 0); CHECK(nw_awdl_bridge_is_active()); const unsigned requests = hw.requests; run(3000); CHECK(hw.requests > requests);
  stop_it(0); run(300); EQ(hw.filter, 0); EQ(hw.scans, 0);
}

static unsigned g_early; static void watch_requests(void) { if (hw.scans > 1u) g_early++; }
static void case_late(void) {              /* the firmware's word comes after ath12k has given up */
  static char text[32 * 1024];
  running(); hw.stop_ms = 600;
  uint64_t t = g_now;
  stop_it(0); worker();
  CHECK(!nw_awdl_bridge_is_active() && radio_away()); EQ(g_awdl_radio.stops, 0); EQ(logged(" stop "), 0);       /* not stopped yet */
  CHECK(nw_wifi_awdl_diag_text(text, sizeof(text)) && strstr(text, "runtime stopping"));
  start_it(0); const unsigned requests = hw.requests;
  while (radio_away()) { run(1); watch_requests(); EQ(hw.requests, requests); }                                  /* nothing new meanwhile */
  EQ(hw.last_back - t, 600); run(2); EQ(g_awdl_radio.stops, 1); EQ(g_awdl_radio.unsure, 0); CHECK(when(" confirmed after ") - hw.last_back <= 1);
  hw.stop_ms = 3; run(1500); CHECK(hw.requests > requests); EQ(g_early, 0);
  CHECK(nw_wifi_awdl_diag_text(text, sizeof(text)) && strstr(text, "runtime on") && strstr(text, "stops 1 unconfirmed 0"));

  /* never: said so after a while, and not taken for stopped; then the engine may try again */
  send(1, 0, NULL); CHECK(until(away, 3000)); run(8);
  hw.mute_stop = true; t = g_now;
  stop_it(1); run(4000);
  EQ(g_awdl_radio.stops, 2); EQ(g_awdl_radio.unsure, 1); EQ(logged(" stop 2 not confirmed after "), 1); EQ(logged(" stop 2 confirmed"), 0);
  CHECK(when(" not confirmed ") - t <= 1500); hw.mute_stop = false; hw.scans = 0;
  start_it(1); run(1000); CHECK(hw.requests > requests + 1);
  /* the same with the next start at once */
  send(1, 0, NULL); CHECK(until(away, 3000)); run(8); hw.mute_stop = true; const unsigned before = hw.requests; t = g_now;
  stop_it(1); start_it(1); run(900); EQ(hw.requests, before); hw.mute_stop = false; hw.scans = 0;
  run(1500); CHECK(hw.requests > before); EQ(g_awdl_radio.unsure, 2);

  /* thrown out of its queue: the end of the stay, for the engine too */
  hw.dequeues = true; const unsigned n = hw.requests; const uint32_t at = g_awdl_diag->all.end[NW_ROC_END_FW_ERROR]; run(6000); CHECK(hw.requests > n + 3); CHECK(g_awdl_diag->all.end[NW_ROC_END_FW_ERROR] > at + 2);
  hw.dequeues = false;

  /* ath12k gets no answer to a request and gives up on it: the firmware may have it all the same */
  hw.no_start = true; while (hw.no_start) run(1);
  const unsigned sent = hw.requests; CHECK(hw.scans == 1 && !g_awdl_rt->hw_roc_active);
  while (hw.scans) { run(1); if (hw.scans) EQ(hw.requests, sent); }
  run(2000); CHECK(hw.requests > sent);
}

/* which stay an end belongs to. Nothing but the last one's own end is a confirmation */
static unsigned confirmed(void) { return logged(" confirmed after ") - logged(" not confirmed after "); }
static void next_stay(void) { const unsigned n = hw.requests; while (hw.requests == n) run(1); }
static void case_whose(void) {
  running(); hw.stop_ms = 1240; stop_it(0); start_it(0); next_stay();                          /* the first one's end is given up */
  EQ(hw.scans, 2); EQ(g_awdl_radio.unsure, 1); run(7);
  hw.mute_stop = true; const uint64_t t = g_now;
  stop_it(0); worker(); CHECK(hw.last_back > t && g_now - t <= 150); EQ(hw.scans, 1); CHECK(radio_away());      /* it comes now, while */
  EQ(g_awdl_radio.stops, 1); run(50); EQ(confirmed(), 0); run(3000); EQ(g_awdl_radio.stops, 2); EQ(g_awdl_radio.unsure, 2); EQ(confirmed(), 0);
  /* the second one's own end, at last: nothing is reported twice, and the next stop has nothing to wait for */
  hw.scan[0].end_at = g_now + 5; run(20); EQ(hw.scans, 0); EQ(g_awdl_radio.stops, 2); hw.mute_stop = false; hw.stop_ms = 3;
  hw.no_ready = true; start_it(0); next_stay(); hw.no_ready = false; stop_it(0); worker(); EQ(confirmed(), 1);

  /* ends of en0's scan, of a roaming scan, of no scan, and of an older stay, while a stop waits */
  start_it(0); run(500); send(1, 0, NULL); CHECK(until(away, 3000)); run(8); hw.mute_stop = true; stop_it(0); worker();
  const uint32_t id = g_awdl_radio.roc_id, others[] = { 0xa000u, 0x8001u, 0u, id - 1u, id + 1u }; const unsigned stops = g_awdl_radio.stops;
  for (int roc = 0; roc < 2; roc++) for (unsigned i = 0; i < 5; i++) for (unsigned e = 0; e < 3; e++) {
    hw.is_roc = roc; drv_event((const unsigned[]){ EV_COMPLETED, EV_DEQUEUED, EV_START_FAILED }[e], 0, 0, others[i]); worker();
    EQ(g_awdl_radio.roc_id, id); EQ(g_awdl_radio.stops, stops);
  }
  /* nor does its own id on another interface */
  const uint32_t ended = g_awdl_radio.ended, there = g_awdl_radio.there; hw.on_vdev = 0;
  drv_event(EV_FOREIGN, 0, 0, id); drv_event(EV_COMPLETED, 1, 0, id); drv_event(EV_START_FAILED, 0, 0, id); worker(); hw.on_vdev = 1;
  EQ(g_awdl_radio.roc_id, id); EQ(g_awdl_radio.stops, stops); EQ(g_awdl_radio.ended, ended); EQ(g_awdl_radio.there, there);
  drv_event(EV_COMPLETED, 1, 0, id); worker(); EQ(g_awdl_radio.stops, stops + 1); EQ(confirmed(), 2); hw.scans = 0;

  /* a stay whose end never comes, and a next one that never gets to its channel: its end says nothing about the first */
  start_it(0); run(500); send(1, 0, NULL); CHECK(until(away, 3000)); run(8); stop_it(0); start_it(0);
  hw.no_ready = true; next_stay(); hw.mute_stop = false; stop_it(0); run(3000); EQ(confirmed(), 2); CHECK(radio_away());
  hw.no_ready = false; hw.scans = 0;
  /* but one that does get there and back: the firmware does one after the other */
  start_it(0); next_stay(); run(2000); CHECK(until(home, 300)); stop_it(0); run(200); EQ(confirmed(), 3);
  /* the report comes in time, also when nothing else wakes the worker; and what was not told is remembered after it */
  start_it(0); run(500); send(1, 0, NULL); CHECK(until(away, 3000)); run(8); g_beacons = g_data = false; hw.mute_stop = true; const uint32_t unsure = g_awdl_radio.unsure;
  stop_it(0); run(1650); EQ(g_awdl_radio.unsure, unsure + 1); hw.mute_stop = false;
  start_it(0); worker(); stop_it(0); run(1650); EQ(g_awdl_radio.unsure, unsure + 2); EQ(confirmed(), 3);
}
/* request, on its channel, over: each stay counts once, and as a whole only when it had the last two in this order */
static void case_match(void) {
  static char text[32 * 1024];
  running(); uint32_t id = g_awdl_radio.roc_id; const uint32_t sent = g_awdl_radio.roc_n, there = g_awdl_radio.there, ended = g_awdl_radio.ended, both = g_awdl_radio.both;
  CHECK(id && there == sent && ended == sent - 1u && both == ended);
  for (int i = 0; i < 3; i++) drv_event(EV_FOREIGN, 0, hw.freq, id);                              /* told four times */
  EQ(g_awdl_radio.there, there); CHECK(nw_wifi_awdl_diag_text(text, sizeof(text)) && strstr(text, "open 1 without id 0"));
  CHECK(until(home, 300)); EQ(g_awdl_radio.ended, ended + 1u); EQ(g_awdl_radio.both, both + 1u);
  drv_event(EV_COMPLETED, 0, 0, id); drv_event(EV_FOREIGN, 0, hw.freq, id); EQ(g_awdl_radio.ended, ended + 1u); EQ(g_awdl_radio.there, there);
  hw.no_ready = true; next_stay(); id = g_awdl_radio.roc_id; drv_event(EV_START_FAILED, 0, 0, id); hw.no_ready = false;      /* over, and never there */
  EQ(g_awdl_radio.ended, ended + 2u); EQ(g_awdl_radio.both, both + 1u); EQ(g_awdl_radio.there, there); EQ(g_awdl_radio.early, 0);
  /* called back: before it was there, after it, and the next one is not */
  hw.no_ready = true; next_stay(); nw_awdl_bridge_preempt_roc(NW_ROC_END_CANCELLED); EQ(g_awdl_radio.ended, ended + 3u); EQ(g_awdl_radio.early, 1);
  next_stay(); drv_event(EV_START_FAILED, 0, 0, g_awdl_radio.roc_id); hw.no_ready = false; EQ(g_awdl_radio.ended, ended + 4u); EQ(g_awdl_radio.early, 1);
  CHECK(until(away, 3000)); nw_awdl_bridge_preempt_roc(NW_ROC_END_CANCELLED); EQ(g_awdl_radio.ended, ended + 5u); EQ(g_awdl_radio.both, both + 2u); EQ(g_awdl_radio.early, 1);
  CHECK(nw_wifi_awdl_diag_text(text, sizeof(text)) && strstr(text, " early 1 open 0 without id 0 expired "));
}
/* the radio goes off: an end of the waiting, and no confirmation unless the radio had been seen home */
static void power(bool on) {               /* nw_cfg80211_set_power() */
  if (!on) nw_awdl_bridge_quiesce_p2p_device(NW_ROC_END_PREEMPT_SLEEP);
  g_dev.running = on; status.state = on ? NW_STA_UP : NW_STA_OFF; radio.enabled = on; if (!on) hw.scans = 0;
}
static void case_lost(void) {              /* ends that never come, one after the other: none is forgotten because of the next */
  running();
  for (unsigned n = 2; n < 6; n++) {
    CHECK(until(away, 3000)); hw.mute_stop = hw.no_ready = true; const unsigned ok = confirmed();
    for (unsigned i = 1; i < n; i++) { stop_it(0); start_it(0); next_stay(); }     /* the first got to its channel, the later ones did not */
    EQ(hw.scans, n); for (unsigned i = 1; i + 1 < n; i++) hw.scan[i].end_at = g_now + 5;
    hw.mute_stop = false; stop_it(0); worker(); run(2000); EQ(hw.scans, 1); CHECK(radio_away()); EQ(confirmed(), ok);
    /* still so after more stays of that kind; a stay that gets there settles it */
    start_it(0); next_stay(); stop_it(0); run(2000); EQ(confirmed(), ok);
    hw.no_ready = false; start_it(0); hw.scans = 0; next_stay(); CHECK(until(away, 300)); stop_it(0); run(200); EQ(confirmed(), ok + 1);
    start_it(0); run(500); send(1, 0, NULL);
  }
  /* so does the radio going off */
  CHECK(until(away, 3000)); hw.mute_stop = hw.no_ready = true; stop_it(0); start_it(0); next_stay(); stop_it(0); start_it(0); next_stay();
  const unsigned ok = confirmed(); const uint32_t cut = g_awdl_radio.cut; power(false); stop_it(0); worker(); EQ(g_awdl_radio.cut, cut + 1); EQ(confirmed(), ok);
}
static void case_noid(void) {              /* a firmware that does not return the id: the schedule goes on, slowly, and no stop is ever confirmed */
  hw.no_id = true; running(); EQ(logged("does not return the id"), 1); CHECK(g_awdl_radio.noid > 2); EQ(g_awdl_radio.there + g_awdl_radio.ended, 0);
  const unsigned requests = hw.requests; run(10000); CHECK(hw.requests > requests + 3); CHECK(until(home, 1000)); EQ(last()->fw, 1); CHECK(last()->ready != AWDL_DIAG_NEVER);      /* the record goes by the order then */
  for (int i = 0; i < 5; i++) { stop_it(i % 3); run(3000); CHECK(!radio_away()); EQ(g_awdl_radio.stops, i + 1); EQ(g_awdl_radio.unsure, i + 1); start_it(i % 3); run(2000); }
  EQ(confirmed(), 0); EQ(logged("does not return the id"), 1);
}

static void stop_0(void) { stop_it(0); }
static void no_stay(void) {                /* started and stopped before the first stay went out */
  const unsigned requests = hw.requests; const uint32_t stops = g_awdl_radio.stops;
  start_it(0); g_allocating = stop_0; worker(); worker(); EQ(hw.requests, requests); EQ(g_awdl_radio.stops, stops + 1);
}
static void case_power(void) {
  running();
  for (int after = 0; after < 2; after++) for (int owes = 0; owes < 4; owes++) {       /* the stop before the radio goes, or after; the stay, the filter, both */
    const uint32_t stops = g_awdl_radio.stops, unsure = g_awdl_radio.unsure, cut = g_awdl_radio.cut; const unsigned ok = confirmed();
    hw.mute_stop = owes & 1; hw.filter_rc = owes & 2 ? -5 : 0;
    if (!after) { stop_it(2); worker(); }
    EQ(g_awdl_radio.stops, stops + (!after && !owes));
    power(false); if (after) stop_it(2);
    worker(); EQ(g_awdl_radio.stops, stops + 1); EQ(g_awdl_radio.unsure, unsure); EQ(g_awdl_radio.cut, cut + (owes != 0)); EQ(confirmed(), ok + !owes);
    /* nothing is written to a radio that is off; back on, en0 gets its filter */
    const unsigned filters = hw.filters; run(30000); EQ(hw.filters, filters); EQ(hw.filter != 0, owes >= 2);
    hw.mute_stop = false; hw.filter_rc = 0; power(true); run(10); EQ(hw.filter, 0); EQ(g_awdl_radio.stops, stops + 1);
    /* and all is as before */
    start_it(2); run(500); send(1, 0, NULL); CHECK(until(away, 3000)); run(8); stop_it(1); worker(); EQ(confirmed(), ok + !owes + 1);
    start_it(1); run(500); send(1, 0, NULL); CHECK(until(away, 3000)); run(8);
  }
  /* the radio has been off: a stop before the first stay is a stop like any other, and so is one after that, of a runtime that lived through it */
  hw.mute_stop = true; stop_it(0); worker(); power(false); worker(); hw.mute_stop = false; power(true);
  const unsigned good = confirmed(); uint32_t cut = g_awdl_radio.cut; no_stay(); EQ(confirmed(), good + 1); EQ(g_awdl_radio.cut, cut);
  start_it(0); run(500); send(1, 0, NULL); CHECK(until(away, 3000)); run(8); hw.mute_stop = true; power(false); hw.mute_stop = false; power(true);
  next_stay(); run(8); stop_it(0); worker(); EQ(confirmed(), good + 2); EQ(g_awdl_radio.cut, cut);
  /* en0 was down already when the radio went off: nothing could be written, so nothing is confirmed, and en0 gets its filter with the radio */
  start_it(0); run(500); send(1, 0, NULL); CHECK(until(away, 3000)); run(8); CHECK(hw.filter > 0); g_dev.running = false; power(false); stop_it(0); worker();
  EQ(confirmed(), good + 2); EQ(g_awdl_radio.cut, ++cut); power(true); run(10); EQ(hw.filter, 0);
  /* only the filter is owed, and that has been reported: nothing to say about the next stop */
  start_it(0); run(500); send(1, 0, NULL); CHECK(until(away, 3000)); run(8); hw.filter_rc = -5; stop_it(0); run(2000); EQ(g_awdl_radio.stops, g_awdl_radio.cut + g_awdl_radio.unsure + confirmed());
  power(false); run(100); hw.filter_rc = 0; power(true); run(11000); EQ(hw.filter, 0); no_stay(); EQ(confirmed(), good + 3); EQ(g_awdl_radio.cut, cut);
  start_it(0); run(500); send(1, 0, NULL); CHECK(until(away, 3000)); run(8);
  hw.filter_rc = -5; stop_it(0); worker(); CHECK(g_awdl_radio.filter_owed); const unsigned ok = confirmed();          /* the device goes for good */
  nw_awdl_bridge_register_rx_filter(NULL, NULL); run(200); CHECK(!g_awdl_radio.filter_owed && !g_awdl_radio.stop_ms); EQ(confirmed(), ok);
}
static void case_gone(void) {              /* before awdl0 goes down: nothing was written, so nothing is confirmed */
  running(); const uint32_t gone = g_awdl_radio.cut; nw_awdl_bridge_register_rx_filter(NULL, NULL); stop_it(0); run(3000);
  CHECK(hw.filter > 0); EQ(confirmed(), 0); EQ(g_awdl_radio.cut, gone + 1);
}
/* awdl0 goes down and up at once, and the driver takes every filter but en0's own */
static unsigned g_zeros, g_others, g_wrong;
static int no_zero(void *ctx, int mode) {
  if (!g_awdl_radio.filter_owed && g_wrong) g_wrong++;
  if (!mode) { g_zeros++; return -5; }
  g_others++; return hw_filter(ctx, mode);
}
static void case_owed(void) {
  running();
  for (unsigned n = 0; n < 2; n++) {       /* the second time with one more down and up while it is still owed */
    const unsigned requests = hw.requests, ok = confirmed(); const uint32_t unsure = g_awdl_radio.unsure; g_zeros = g_others = 0;
    CHECK(hw.filter > 0); nw_awdl_bridge_register_rx_filter(no_zero, &hw);
    const uint64_t t = g_now; stop_it(0); start_it(0); worker(); CHECK(nw_awdl_bridge_is_active() && g_awdl_radio.filter_owed);
    if (n) for (int i = 0; i < 6; i++) { run(110); stop_it(0); start_it(0); worker(); }
    run(2200 + 660 * n); EQ(confirmed(), ok); EQ(g_awdl_radio.unsure, unsure + 1); EQ(g_others, 0); EQ(hw.requests, requests); CHECK(g_awdl_radio.filter_owed && hw.filter > 0);
    CHECK(when(" not confirmed after ") - t >= 1500); CHECK(g_zeros >= 5 && g_zeros <= 8);      /* further and further apart, whoever starts meanwhile */
    run(10000); EQ(hw.requests, requests); CHECK(g_zeros <= 11);
    nw_awdl_bridge_register_rx_filter(hw_filter, &hw); hw.asked_filter = 9; run(10000); EQ(confirmed(), ok); CHECK(!g_awdl_radio.filter_owed && hw.requests > requests);
    send(1, 0, NULL); CHECK(until(away, 3000)); run(8);
  }
  stop_it(0); worker(); EQ(hw.filter, 0); EQ(confirmed(), 1);
}

/* a stay ends as it should, and the driver does not take en0's filter back: owed at once, tried further and further apart, and no new stay */
static int counts(void *ctx, int mode) { g_zeros += !mode; return hw_filter(ctx, mode); }
static void case_restore(void) {
  running(); g_zeros = 0; nw_awdl_bridge_register_rx_filter(no_zero, &hw); const unsigned requests = hw.requests;
  CHECK(until(home, 300)); worker(); CHECK(g_awdl_radio.filter_owed); EQ(g_awdl_radio.stops, 0);
  run(5000); EQ(hw.requests, requests); CHECK(g_awdl_radio.filter_owed && hw.filter > 0 && nw_awdl_bridge_is_active()); CHECK(g_zeros >= 5 && g_zeros <= 8);
  nw_awdl_bridge_register_rx_filter(counts, &hw); g_zeros = 0; while (g_awdl_radio.filter_owed) run(1);
  EQ(logged("receive filter is back"), 1); CHECK(until(away, 3000)); EQ(hw.asked_filter, 0); EQ(g_zeros, 1);       /* written once, and known to the runtime */
  run(8); CHECK(hw.filter > 0); run(3000); CHECK(hw.requests > requests + 1);
  /* en0 is down when the stay ends: nothing is written, until it is up */
  nw_awdl_bridge_register_rx_filter(hw_filter, &hw); CHECK(until(away, 3000)); run(8); CHECK(hw.filter > 0); g_dev.running = false; CHECK(until(home, 300)); worker(); CHECK(hw.filter > 0);
  g_dev.running = true; worker(); EQ(hw.filter, 0); stop_it(0); worker(); EQ(confirmed(), 1);
}
static void case_filter(void) {            /* the driver does not take en0's receive filter back at once */
  running(); hw.filter_rc = -5; g_beacons = g_data = false;                       /* nothing else wakes the worker */
  const uint64_t t = g_now;
  stop_it(0); run(650); EQ(g_awdl_radio.stops, 0); CHECK(hw.filter > 0);
  hw.filter_rc = 0; run(100); EQ(hw.filter, 0); EQ(g_awdl_radio.stops, 1); EQ(g_awdl_radio.unsure, 0); CHECK(when(" confirmed after ") - t >= 700);
  EQ(logged("receive filter is back"), 1);
  /* for a long time: one report, and the tries go on, further and further apart, with awdl0 down all the while */
  for (int both = 0; both < 2; both++) {                                          /* then with the stay's end missing as well */
    g_beacons = g_data = true; start_it(0); run(500); send(1, 0, NULL); CHECK(until(away, 3000)); run(8); CHECK(hw.filter > 0);
    g_beacons = g_data = false; hw.filter_rc = -5; hw.mute_stop = both; const uint32_t unsure = g_awdl_radio.unsure, stops = g_awdl_radio.stops; unsigned filters = hw.filters;
    stop_it(0); run(2200); EQ(g_awdl_radio.unsure, unsure + 1); EQ(logged("ms: the receive filter"), 1); EQ(logged("ms: the stay"), both);
    CHECK(hw.filters - filters >= 6 && hw.filters - filters <= 8); filters = hw.filters;
    run(60000); CHECK(hw.filters - filters >= 6 && hw.filters - filters <= 10); CHECK(hw.filter > 0);
    hw.filter_rc = 0; run(10000); EQ(hw.filter, 0); EQ(g_awdl_radio.stops, stops + 1); EQ(g_awdl_radio.unsure, unsure + 1); EQ(logged("receive filter is back"), 2 + both);
    filters = hw.filters; run(60000); EQ(hw.filters, filters); hw.mute_stop = false; hw.scans = 0;
  }
  g_beacons = g_data = true; start_it(0); run(1500); send(1, 0, NULL); CHECK(until(away, 3000)); run(8); hw.filter_rc = -5; stop_it(0); run(5000); CHECK(hw.filter > 0);
  hw.filter_rc = 0; hw.asked_filter = 9; const unsigned requests = hw.requests; start_it(0);     /* set right before the first stay */
  while (hw.requests == requests) run(1);
  EQ(hw.asked_filter, 0);
  /* a start at once: the late retry does not leave the next runtime with a wrong idea of the filter */
  for (int i = 0; i < 40; i++) {                                                 /* en0 busy, then idle */
    g_data_ms = i < 20 ? 20u : 1000u; hw.ready_ms = 5u + 2u * (unsigned)(i % 20); run(300 + 7u * (unsigned)i); send(1, 0, NULL); CHECK(until(away, 3000)); run(2); hw.filter_rc = -5; stop_it(0); start_it(0); worker(); hw.filter_rc = 0;
    for (int j = 0; j < 400; j++) { run(1); if (!g_awdl_radio.filter_owed && g_awdl_rt->rx_filter_mode >= 0) EQ(hw.filter, g_awdl_rt->rx_filter_mode); }
  }
}

/* told to stop while the worker is on its way to the next stay: at every point where another thread can get in, up to the last look */
static unsigned g_stopped_at, g_stopped_gen; static bool g_and_start, g_under_way;
static void stop_now(void) { stop_it(g_stop_how); g_stopped_at = hw.requests + g_under_way; g_stopped_gen = g_awdl_diag->gens; if (g_and_start) start_it(g_stop_how); }
static void case_midway(void) {
  void (**at[])(void) = { &hw.preparing, &hw.flushing, &hw.vdev, &hw.sent, &hw.submitted };     /* the last one: under way, and cancelled */
  running();
  for (g_stop_how = 0; g_stop_how < 3; g_stop_how++) for (unsigned where = 0; where < 5; where++) for (int i = 0; i < 20; i++) {
    g_and_start = i & 1; run(200 + (unsigned)i); *at[where] = stop_now; g_under_way = where == 4; const uint32_t stops = g_awdl_radio.stops;
    while (*at[where]) run(1);
    if (g_and_start) { while (g_awdl_diag->gens == g_stopped_gen) { run(1); if (g_awdl_diag->gens == g_stopped_gen) EQ(hw.requests, g_stopped_at); } run(400); CHECK(nw_awdl_bridge_is_active()); continue; }
    run(400); EQ(hw.requests, g_stopped_at); CHECK(!nw_awdl_bridge_is_active()); EQ(hw.scans, 0); EQ(hw.filter, 0); EQ(g_awdl_radio.stops, stops + 1); EQ(g_awdl_radio.unsure, 0);
    start_it(g_stop_how);
  }
  g_under_way = false;
  /* and while it makes the runtime, which nobody can see yet */
  for (g_stop_how = 0; g_stop_how < 3; g_stop_how++) {
    stop_it(g_stop_how); run(500); g_and_start = false; start_it(g_stop_how); g_allocating = stop_now; worker(); CHECK(!g_allocating);
    /* what comes now is not taken: it could only be thrown away */
    uint8_t f[NW_AWDL_MAX_FRAME_LEN]; const size_t n = peer_frame(f, true); CHECK(g_awdl_rt && !g_awdl_rt->proto.enabled && !g_awdl_rt->p2p_wdev);
    EQ(nw_wifi_awdl_tx(kEth, sizeof(kEth)), -ENETDOWN); EQ(nw_wifi_awdl_tx_action(NULL, 5745, f + NW_IEEE80211_HDR_LEN, n - NW_IEEE80211_HDR_LEN), -ENETDOWN);
    EQ(g_awdl_rt->tx_count + g_awdl_rt->af_tx_count, 0);
    run(500); EQ(hw.requests, g_stopped_at); CHECK(!nw_awdl_bridge_is_active()); start_it(g_stop_how); run(500); CHECK(hw.requests > g_stopped_at);
  }
}

/* a stop between the runtime's birth and its first settings, and one that nothing but the mark tells of */
static void case_marked(void) {
  running(); uint8_t f[NW_AWDL_MAX_FRAME_LEN]; const size_t n = peer_frame(f, true); g_awdl_rt->stopping = true; CHECK(g_awdl_rt->proto.enabled);
  EQ(nw_wifi_awdl_tx(kEth, sizeof(kEth)), -ENETDOWN); EQ(nw_wifi_awdl_tx_action(NULL, 5745, f + NW_IEEE80211_HDR_LEN, n - NW_IEEE80211_HDR_LEN), -ENETDOWN);
  EQ(g_awdl_rt->tx_count + g_awdl_rt->af_tx_count, 0); g_awdl_rt->stopping = false; EQ(nw_wifi_awdl_tx(kEth, sizeof(kEth)), 0);
}

/* ---- en0 hears nothing any more, and still sends ---- */
static unsigned g_lost, g_heal; static int g_why; static uint64_t g_join_at, g_lost_at;
static void lost(int reason) { g_lost++; g_why = reason; g_lost_at = g_now; g_join_at = g_now + 1500u; }      /* the system joins again */
static void look(void) { lx_shared_spin_lock(&boundary_lock); sync_p2p_coex_locked(); lx_shared_spin_unlock(&boundary_lock); }
static bool g_no_keys; static uint64_t g_keys_at;
static void joined(void) {                 /* first the access point says yes, then the keys come */
  status.state = NW_STA_KEYS; assocs++;
#ifdef WUJI_TRY
  nw_awdl_ring_joined();
#endif
  look(); if (g_no_keys) { g_keys_at = g_now; return; }
  status.state = NW_STA_UP; links++; look(); }
static void around(void) {                 /* the rest of nw_mainline_run() */
  if (ui.operation == NW_CONTROL_DISCONNECT_REQUEST) { nw_awdl_bridge_quiesce_p2p_device(NW_ROC_END_PREEMPT_ROAM); ui.operation = 0; }
  if (status.state == NW_STA_KEYS && g_now >= g_keys_at + 7000u) { status.state = NW_STA_IDLE; g_join_at = g_now + 500u; }       /* the system gives up, and tries again */
  if (g_join_at && g_now >= g_join_at && radio.enabled) { g_join_at = 0; joined(); if (g_heal) g_deaf = false; }
  look();
}
static void switched(bool on) { radio.revision++; power(on); if (on) status.state = NW_STA_IDLE; look(); }
static bool stays(unsigned ms) { const unsigned n = hw.requests; run(ms); return hw.requests != n; }
static void listening(void) {              /* joined for a while, a peer, stays going out */
  static const uint8_t ap[6] = { 0x40, 1, 2, 3, 4, 5 };
  boot(); nw_events.link_lost = lost; g_system = around; memcpy(status.bssid, ap, 6); status.state = NW_STA_IDLE; joined(); g_heal = 1;
  nw_wifi_awdl_set_events(&kEvents); g_beacons = g_data = true; nw_wifi_awdl_configure(1, 1, kMac); run(10000); send(1, 0, NULL); CHECK(stays(3000)); EQ(g_awdl_rescue.holds, 0);
}
static void again(void) { g_lost = 0; run(15000); CHECK(!g_awdl_rescue.held && nw_awdl_bridge_is_active() && stays(3000)); }
static void deaf_for_9_s(bool window) {    /* what was seen on the tablet: only joining again helps */
  const uint32_t holds = g_awdl_rescue.holds, n = g_awdl_rescue.rejoins, silences = g_awdl_rescue.silences, join = links; const unsigned shots = logged(" stall silent");
  send(1, 0, NULL); CHECK(until(away, 3000)); g_deaf = true; g_lost = 0; const uint64_t t = g_now;
  run(2500); CHECK(!g_awdl_rescue.held); if (!window) { stop_it(1); worker(); CHECK(!nw_awdl_bridge_is_active()); } else CHECK(stays(400));
  const unsigned filters = hw.filters; run(window ? 1100 : 1600); CHECK(g_awdl_rescue.held); if (!window) EQ(hw.filters, filters + 1); EQ(g_awdl_rescue.holds, holds + 1); EQ(hw.scans, 0); EQ(hw.filter, 0); EQ(logged(" stall silent"), shots + 1);
  if (window) CHECK(when(" stall silent") <= when("no more stays"));
  EQ(g_lost, 0); CHECK(!stays(1500)); EQ(g_lost, 0); run((unsigned)(t + (window ? 9000u : 11000u) - g_now)); EQ(g_lost, 1); EQ(g_why, 4); CHECK(g_lost_at - t >= 7900);
  EQ(g_awdl_rescue.rejoins, n + 1); EQ(links, join + (g_join_at == 0)); run(1600); EQ(links, join + 1); CHECK(!g_deaf && g_awdl_rescue.held); CHECK(!stays(1000));     /* joined, and not yet for long */
  EQ(g_awdl_rescue.silences, silences + 1);
}
static void case_rescue(void) {
  listening(); deaf_for_9_s(true); again(); EQ(g_lost, 0); EQ(logged("stays go on"), 1);
  static char text[32 * 1024]; CHECK(nw_wifi_awdl_diag_text(text, sizeof(text)) && strstr(text, "en0 join 2 up power 0 silent 1 held 1 rejoined 1\n"));
  deaf_for_9_s(false); start_it(1); g_lost = 0;     /* the window is closed meanwhile: it goes on without a runtime */
  run(5000); EQ(g_lost, 0);
}
static void case_heals(void) {             /* it comes back by itself, early or late: nobody has to join again, and stays wait for it */
  listening();
  for (unsigned ms = 1000; ms <= 7500; ms += 500) {
    const uint32_t holds = g_awdl_rescue.holds; CHECK(until(away, 3000)); g_deaf = true; run(ms); g_deaf = false; const bool held = g_awdl_rescue.held; CHECK(ms < 3000 ? !held : ms > 3500 ? held : true);
    if (holds < 8) EQ(logged(" stall silent"), g_awdl_rescue.holds);             /* a picture of each, whatever the frames that came back first looked like */
    if (held) { CHECK(!stays(1700)); run(1500); } CHECK(!g_awdl_rescue.held); CHECK(stays(3000)); EQ(g_awdl_rescue.holds, holds + held); run(6000);
  }
  EQ(g_lost, 0); EQ(g_awdl_rescue.rejoins, 0);
  /* back for a moment only: neither stays nor a second join */
  g_deaf = true; run(5000); g_deaf = false; run(1000); g_deaf = true; CHECK(!stays(6000)); EQ(g_lost, 0); run(3000); EQ(g_lost, 1); run(1000); again();
  /* en0's filter is written again, also when the driver does not take it at once; that holds nothing else up */
  run(600000); CHECK(until(away, 3000)); g_deaf = true; hw.filter_rc = -5; run(3500); CHECK(g_awdl_rescue.held); const unsigned filters = hw.filters; run(5500); CHECK(hw.filters - filters <= 6); EQ(g_lost, 1); CHECK(g_awdl_radio.filter_owed); run(5000); CHECK(!g_awdl_rescue.held && !stays(2000)); hw.filter_rc = 0; run(10000); EQ(hw.scans ? 0 : hw.filter, 0); CHECK(stays(3000));
  /* a stay that is under way then is called back */
  run(600000); CHECK(until(away, 3000)); g_deaf = true; run(2700); hw.no_ready = true; next_stay(); CHECK(!g_awdl_rescue.held); unsigned cancels, out;
  do { cancels = hw.cancels; out = hw.scans; run(1); } while (!g_awdl_rescue.held); EQ(out, 1); EQ(hw.cancels, cancels + 1); EQ(hw.scans, 0); hw.no_ready = false; g_deaf = false; run(5000); CHECK(stays(3000));
}
/* while no stay goes out no frame is taken, which could only wait here until it is too old; what was taken before goes when it is */
static int data(bool one) { uint8_t e[sizeof(kEth)]; memcpy(e, kEth, sizeof(e)); if (one) memcpy(e, kPeer, 6); return nw_wifi_awdl_tx(e, sizeof(e)); }
static int action(void) { uint8_t f[NW_AWDL_MAX_FRAME_LEN]; const size_t n = peer_frame(f, true); return nw_wifi_awdl_tx_action(NULL, 5745, f + NW_IEEE80211_HDR_LEN, n - NW_IEEE80211_HDR_LEN); }
static unsigned waiting(void) { return g_awdl_rt ? g_awdl_rt->tx_count + g_awdl_rt->af_tx_count : 0u; }
static void offered(int want) { const unsigned n = waiting(); EQ(data(true), want); EQ(data(false), want); EQ(action(), want); EQ(waiting(), n + (want ? 0u : 3u)); CHECK(!g_awdl_cfg.early_tx); }
static void taken(void) {                  /* and sent */
  send(1, 0, NULL); run(30); const unsigned tx = g_awdl_rt->proto.stats.tx_data; const uint32_t expired = g_awdl_radio.expired;
  offered(0); run(4000); EQ(waiting(), 0); CHECK(g_awdl_rt->proto.stats.tx_data > tx); CHECK(g_awdl_radio.expired <= expired + 1u);
}
static void case_held(void) {
  listening(); taken();
  CHECK(until(away, 3000)); g_deaf = true; while (g_awdl_rescue.quiet_ms < 2500u) run(1); hw.no_ready = true; CHECK(until(home, 300));      /* from here on nothing gets out */
  const uint64_t t = g_now; offered(0); const uint32_t expired = g_awdl_radio.expired; const unsigned left = waiting(), tx = hw.tx; while (!g_awdl_rescue.held) run(1); hw.no_ready = false; CHECK(g_now - t < 600u);
  offered(-EAGAIN); run((unsigned)(t + 650u - g_now)); EQ(waiting(), left); EQ(g_awdl_radio.expired, expired); 
  /* also the one to a peer that is on this very channel: it would go now, if anything did */
  static const uint32_t freqs[] = { 2437, 5220, 5745 }; unsigned on = 3; g_now = t + 700u;
  for (; on == 3u; g_now += on == 3u) for (unsigned i = 0; i < 3u; i++) if (nw_awdl_proto_peer_ready_on_chan(&g_awdl_rt->proto, kPeer, freqs[i], g_now * 1000u)) on = i;
  CHECK(g_now - t < 1200u); lx_shared_spin_lock(&g_awdl_lock); awdl_drop_stale_tx_locked(g_awdl_rt, freqs[on], g_now, g_now * 1000u); lx_shared_spin_unlock(&g_awdl_lock);
  EQ(waiting(), 0); EQ(g_awdl_radio.expired, expired + left);
  g_deaf = false; run(1500); CHECK(g_awdl_rescue.held); offered(-EAGAIN);                      /* it hears again, and that is not sure yet */
  for (int i = 0; i < 2; i++) {            /* nor for a runtime that is still to come, or that makes way for it; and none at all while nobody asks for one */
    stop_it(1); if (i) worker(); EQ(data(true), -ENETDOWN); EQ(action(), -ENETDOWN); start_it(1); offered(-EAGAIN);
  }
  worker(); offered(-EAGAIN); EQ(hw.tx, tx); run(2000); CHECK(!g_awdl_rescue.held); run(3000); taken();
  /* the same for the filter */
  CHECK(until(away, 3000)); run(8); nw_awdl_bridge_register_rx_filter(no_zero, &hw); stop_it(0); start_it(0); worker(); CHECK(g_awdl_radio.filter_owed && nw_awdl_bridge_is_active());
  offered(-EAGAIN); run(3500); offered(-EAGAIN); nw_awdl_bridge_register_rx_filter(hw_filter, &hw); run(10000); CHECK(!g_awdl_radio.filter_owed); taken();
}
/* the one gate: while no stay may go out one is neither sent nor numbered nor counted, however far on its way it is; and ath12k is not
 * asked for one again and again meanwhile, as it warns of each that comes to nothing */
static bool g_hold, g_owe; static unsigned g_known[4];
static void known(void) { g_known[0] = g_awdl_radio.roc_n; g_known[1] = g_awdl_radio.roc_id; g_known[2] = g_awdl_diag->rocs; g_known[3] = hw.requests; }
static void hold_now(void) { awdl_hold(g_hold, g_owe); g_awdl_rescue.back_ms = 0u; g_awdl_radio.retry_ms = g_now + 5000u; known(); }      /* for 2 s at least */
static void bothered(void) { FAIL("ath12k is asked for a stay"); }
static void tune(uint16_t freq) { uint16_t f[NW_AWDL_CHANSEQ_LEN]; for (unsigned i = 0; i < NW_AWDL_CHANSEQ_LEN; i++) f[i] = freq; EQ(nw_wifi_awdl_set_chanseq(f, NW_AWDL_CHANSEQ_LEN), 0); }
static void case_gate(void) {
  /* the filter is lost when a stay on en0's channel is taken back for one on another: that one does not go out */
  unsigned looked = 0; status.freq_mhz = 5220; boot(); nw_wifi_awdl_set_events(&kEvents); g_beacons = g_data = true; g_system = unwatched; nw_wifi_awdl_configure(1, 1, kMac);
  for (int i = 0; i < 6; i++) {
    tune(5220); do run(1); while (!(hw.scans && hw.freq == 5220 && hw.filter > 0 && g_awdl_rt->hw_roc_ready));
    nw_awdl_bridge_register_rx_filter(no_zero, &hw); tune(5745); known(); worker(); CHECK(g_awdl_radio.filter_owed); EQ(hw.requests, g_known[3]);
    run(3000); CHECK(g_awdl_radio.filter_owed); EQ(hw.requests, g_known[3]); EQ(g_awdl_radio.roc_n, g_known[0]);
    nw_awdl_bridge_register_rx_filter(hw_filter, &hw); run(10000); CHECK(!g_awdl_radio.filter_owed); CHECK(stays(3000));
  }
  send(1, 0, NULL);
  for (int i = 0; i < 40; i++) {
    void (**at)(void) = i & 1 ? &hw.vdev : &hw.flushing; g_hold = i & 2; g_owe = !g_hold;       /* on the way through ath12k */
    CHECK(until(home, 300)); run((unsigned)i); *at = hold_now; while (*at) run(1);
    if (!home()) { awdl_hold(false, false); continue; }                                         /* it was another one's works */
    EQ(nw_awdl_roc_submit(1u, 30u), 0); EQ(g_awdl_radio.roc_n, g_known[0]); EQ(g_awdl_radio.roc_id, g_known[1]); EQ(hw.requests, g_known[3]); CHECK(g_awdl_diag->rocs <= g_known[2]);
    hw.vdev = bothered; run(1500); EQ(hw.requests, g_known[3]); EQ(g_awdl_radio.roc_n, g_known[0]); hw.vdev = NULL;
    awdl_hold(false, false); CHECK(stays(3000)); CHECK(g_awdl_radio.roc_n > g_known[0]); looked++;
  }
  CHECK(looked >= 25);
}
#ifdef WUJI_BOARD
/* the five requests of the system that carry a frame, through the board's own code (awdl_board_host.cpp): 0 when the frame was taken, else
 * why it was not, in Darwin's numbers, and the worker is not woken for it */
int board_asks(int type, unsigned *woken);
static void asks(int want) {
  static const int types[] = { 120, 149, 162, 225, 342 };
  for (unsigned i = 0; i < 5; i++) { const unsigned n = waiting(); unsigned woken = 9; EQ(board_asks(types[i], &woken), want); EQ(waiting(), n + !want); EQ(woken, !want); }
}
static void case_asked(void) {
  enum { AGAIN = 35, NETDOWN = 50, NOBUFS = 55 };
  listening(); run(3000); EQ(waiting(), 0); unsigned tx = hw.tx; asks(0); run(4000); EQ(waiting(), 0); CHECK(hw.tx >= tx + 5u);
  stop_it(0); asks(NETDOWN); worker(); asks(NETDOWN); start_it(0); asks(NETDOWN); worker(); send(1, 0, NULL); asks(0); while (!action()) {} asks(NOBUFS); run(4000); EQ(waiting(), 0);
  for (int i = 0; i < 2; i++) {            /* held for en0, then for its filter */
    if (i) { nw_awdl_bridge_register_rx_filter(no_zero, &hw); while (!g_awdl_radio.filter_owed) run(1); } else { g_deaf = true; while (!g_awdl_rescue.held) run(1); }
    run(800); tx = hw.tx; asks(AGAIN); stop_it(0); asks(NETDOWN); start_it(0); asks(AGAIN); stop_it(0); worker(); asks(NETDOWN); start_it(0); asks(AGAIN); worker(); asks(AGAIN); EQ(hw.tx, tx);
    if (i) nw_awdl_bridge_register_rx_filter(hw_filter, &hw);
    g_deaf = false; run(12000); CHECK(!awdl_holds()); send(1, 0, NULL); tx = hw.tx; asks(0); run(4000); EQ(waiting(), 0); CHECK(hw.tx >= tx + 5u);
  }
}
#endif
static void case_user(void) {              /* Wi-Fi is switched off meanwhile, before the stays are held and after */
  listening();
  for (unsigned ms = 1000; ms <= 7500; ms += 1300) {
    CHECK(until(away, 3000)); g_deaf = true; run(ms); switched(false); g_deaf = false; const uint32_t rejoins = g_awdl_rescue.rejoins; const unsigned requests = hw.requests, filters = hw.filters;
    run(60000); EQ(g_lost, 0); EQ(hw.requests, requests); EQ(hw.filters, filters); switched(true); run(3000); EQ(g_lost, 0); EQ(hw.requests, requests); joined(); run(10000); CHECK(stays(3000)); EQ(g_awdl_rescue.rejoins, rejoins); EQ(g_awdl_radio.unsure, 0);
  }
  /* he leaves the network, and joins another one that hears */
  g_deaf = true; run(5000); CHECK(g_awdl_rescue.held); status.state = NW_STA_IDLE; run(30000); EQ(g_lost, 0); g_deaf = false; joined(); again();
}
static void case_roams(void) {             /* a roam, a join, a scan: silence is part of them */
  listening(); scan_waiting = g_deaf = true; run(4000); scan_waiting = false; run(2700); EQ(logged(" stall "), 0);
  run(800); EQ(logged(" stall silent"), 1); EQ(logged(", scan"), 1); g_deaf = false; run(12000); CHECK(stays(3000));       /* a silence that goes on after it is a stall, and says so */
  for (unsigned at = 0; at <= 7000; at += 1000) {
    if (at) { g_deaf = true; run(at); } status.state = NW_STA_AUTH; g_deaf = true; run(4000); status.state = NW_STA_KEYS; run(6000); EQ(g_lost, 0); EQ(g_awdl_rescue.rejoins, 0);
    status.bssid[5]++; g_deaf = false; joined(); run(200); g_deaf = true; run(7000); EQ(g_lost, 0); CHECK(!g_awdl_rescue.silent); g_deaf = false; run(12000); CHECK(stays(3000));    /* just joined: not yet known how it sounds */
  }
  const uint32_t holds = g_awdl_rescue.holds;
  run(500); status.bssid[5]++; links++; g_deaf = true; run(7000); EQ(g_awdl_rescue.holds, holds); g_deaf = false; run(12000);     /* so quick that no look falls into it */
  const unsigned shots = logged(" stall silent");
  for (int i = 0; i < 5; i++) {            /* a scan of all bands: 16 s; its own channel comes last */
    scan_waiting = true; g_deaf = true; run(16000); EQ(g_awdl_rescue.holds, holds); EQ(g_lost, 0); scan_waiting = false; g_deaf = false; run(3000); g_rdev.scan_req = &g_rdev; g_deaf = true; run(16000); g_rdev.scan_req = NULL; run(1500); g_deaf = false;
    run(8000); EQ(g_awdl_rescue.holds, holds); EQ(g_lost, 0); CHECK(stays(3000));
  }
  EQ(logged(" stall silent"), shots);      /* nor is it one in the log */
  /* held, heard for a moment, then a scan: that moment says nothing about after the scan */
  CHECK(until(away, 3000)); g_deaf = true; run(4300); CHECK(g_awdl_rescue.held); g_deaf = false; run(110); g_deaf = true; scan_waiting = true; run(4500); CHECK(g_awdl_rescue.held); scan_waiting = false;
  { const unsigned requests = hw.requests; run(2500); EQ(hw.requests, requests); CHECK(g_awdl_rescue.held); } g_deaf = false; run(1500); CHECK(g_awdl_rescue.held); run(1500); CHECK(!g_awdl_rescue.held); CHECK(stays(3000)); EQ(g_lost, 0);
  run(12000);
  /* a scan while it is deaf only puts it off, and the join is not ended under it, or under anything else */
  g_deaf = true; run(5000); CHECK(g_awdl_rescue.held); scan_waiting = true; run(16000); EQ(g_lost, 0); scan_waiting = false; ui.operation = NW_CONTROL_SCAN_REQUEST; run(5000); EQ(g_lost, 0); ui.operation = 0; join_waiting = true; run(5000); EQ(g_lost, 0); join_waiting = false; run(4500); EQ(g_lost, 1);
  unsigned link, switches; EQ(nw_mainline_link(&link, &switches), 0); EQ(nw_mainline_link_dead(link), 0); run(5000); EQ(nw_mainline_link(&link, &switches), 1); EQ(nw_mainline_link_dead(link - 1u), 0); scan_waiting = true; EQ(nw_mainline_link(&link, &switches), 1); look(); EQ(nw_mainline_link(&link, &switches), -1); EQ(nw_mainline_link_dead(link), 0); scan_waiting = false;
  g_lost = 0; again();
}
static void case_often(void) {             /* again and again, 20 s after the stays go on */
  listening(); uint64_t at[64]; unsigned n = 0, rounds = 0; const uint64_t end = g_now + 3600000u;
  while (g_now < end) {
    if (stays(1000) && !g_deaf) { run(20000); g_deaf = true; rounds++; }
    if (g_lost) { CHECK(n < 64); at[n++] = g_now; g_lost = 0; }
    if (g_awdl_rescue.resting && !g_deaf) { run(20000); if (!g_awdl_rescue.resting) continue; g_deaf = true; run(20000); EQ(g_lost, 0); g_deaf = false; run(5000); }      /* without stays it is somebody else's matter */
    CHECK(!(g_awdl_rescue.held && radio_away()));
  }
  fprintf(stderr, "often: %u silences, joined again %u times in an hour\n", rounds, n);
  EQ(n, rounds); CHECK(n >= 6 && n <= 12); CHECK(g_awdl_rescue.silences > rounds); for (unsigned i = 2; i < n; i++) CHECK(at[i] - at[i - 2] >= 600000u);
  CHECK(logged("rejoined too often") >= 3); g_heal = 1; run(700000); CHECK(!g_awdl_rescue.held || g_deaf == false);
}
static void case_not_ours(void) {          /* nothing is held and nobody joins again */
  listening();
  stop_it(1); run(70000); const uint32_t silences = g_awdl_rescue.silences; g_deaf = true; run(60000); EQ(g_awdl_rescue.silences, silences + 1); EQ(g_awdl_rescue.holds, 0); EQ(g_lost, 0); g_deaf = false; run(5000);   /* no stays for more than a minute */
  start_it(1); CHECK(stays(5000));
  static char text[32 * 1024]; CHECK(nw_wifi_awdl_diag_text(text, sizeof(text)) && !strstr(text, "no rescue"));
  g_beacons = false; run(8000); CHECK(nw_wifi_awdl_diag_text(text, sizeof(text)) && strstr(text, " rejoined 0, no rescue\n")); g_data = false; run(30000); EQ(g_awdl_rescue.holds, 0); EQ(g_lost, 0); g_beacons = g_data = true; run(15000);              /* frames came without beacons: a firmware that keeps those back */
  for (int i = 0; i < 20; i++) { run(1000); g_deaf = i & 1; run(900); g_now += 60000u; run(300); g_deaf = false; }  EQ(g_awdl_rescue.holds, 0); EQ(g_lost, 0);                                                    /* the worker was away, or asleep */
  g_data = false; run(60000); EQ(g_awdl_rescue.holds, 0); g_beacons = false; g_data = true; g_data_ms = 1500; run(1400); g_beacons = true; g_data_ms = 20;
  /* beacons of another access point on the channel are not en0's; its own count on any channel */
  run(8000); g_deaf = true; uint8_t b[64] = { 0x80 }; memset(b + 16, 0x44, 6);
  for (int i = 0; i < 50; i++) { deliver(0, b, sizeof(b), status.freq_mhz); run(100); } CHECK(g_awdl_rescue.held); EQ(g_lost, 0);
  memcpy(b + 16, status.bssid, 6); for (int i = 0; i < 60; i++) { deliver(0, b, sizeof(b), 2412); run(100); } CHECK(!g_awdl_rescue.held); EQ(g_lost, 0);
}

#ifdef WUJI_TRY
/* ---- kern.unixnu_awdl_try: what is tried against the frames en0 loses ---- */
struct own { unsigned n, others, writes; uint64_t least, most; uint32_t ms; int flags, other_flags; };
static struct own own_stays(unsigned from) {      /* those since request `from`: how many on en0's channel, the times between them, the filter changes of one */
  struct own o = { .least = UINT64_MAX, .flags = 0 }; uint64_t before = 0;
  CHECK(hw.requests - from < 4096u);
  for (unsigned i = from; i < hw.requests; i++) {
    const struct stay *s = &hw.stay[i % 4096u];
    if (s->freq != status.freq_mhz) { o.others++; o.other_flags |= s->flags; continue; }
    if (before) { if (s->at - before < o.least) o.least = s->at - before; if (s->at - before > o.most) o.most = s->at - before; }
    before = s->at; o.n++; o.flags |= s->flags; if (s->ms > o.ms) o.ms = s->ms;
    if (i + 1u < hw.requests) o.writes += hw.stay[(i + 1u) % 4096u].filters - s->filters;
  }
  return o;
}
static void tried(int bits) {              /* joined for a while, awdl0 up and nobody there, with the schedule seen on the tablet: en0's channel twice a second */
  static const uint16_t seq[NW_AWDL_CHANSEQ_LEN] = { 5220, 0, 5220, 0, 0, 0, 0, 0, 2437, 0, 5745 };
  status.freq_mhz = 5220; listening(); stop_it(1); worker(); start_it(1); EQ(nw_wifi_awdl_set_chanseq(seq, NW_AWDL_CHANSEQ_LEN), 0); run(20000);
  EQ(nw_awdl_diag_try(1, bits), bits); run(3000);
}
static void next_own_(int line) {
  const uint64_t end = g_now + 10000u; unsigned n;
  do { n = hw.requests; run(1); g_line = line; if (g_now > end) FAIL("no stay on en0's channel"); } while (hw.requests == n || hw.stay[(hw.requests - 1u) % 4096u].freq != status.freq_mhz);
}
#define next_own() next_own_(__LINE__)
static void case_rate(void) {
  EQ(nw_awdl_diag_try(0, 0), -ENOENT); tried(0); EQ(g_awdl_rt->proto.peer_count, 0);
  unsigned from = hw.requests; run(60000); struct own o = own_stays(from); const unsigned others = o.others;
  fprintf(stderr, "rate 0: %u own stays, %llu to %llu ms apart, up to %u ms; %u others\n", o.n, (unsigned long long)o.least, (unsigned long long)o.most, o.ms, o.others);
  CHECK(o.n > 100 && o.least < 200 && o.ms > 50);
  static const int none[] = { -1, 2, 3, 8, 9, 16, 1 << 30 }; for (unsigned i = 0; i < sizeof(none) / sizeof(none[0]); i++) EQ(nw_awdl_diag_try(1, none[i]), -EINVAL);
  const unsigned lines = g_lines; EQ(nw_awdl_diag_try(1, 5), 5); EQ(nw_awdl_diag_try(0, 9), 5); EQ(g_lines, lines);      /* any thread: the log is the worker's */
  EQ(nw_awdl_diag_try(1, NW_AWDL_TRY_RATE), 1); run(1000); from = hw.requests; run(60000); o = own_stays(from);
  fprintf(stderr, "rate 1: %u own stays, %llu to %llu ms apart, up to %u ms; %u others\n", o.n, (unsigned long long)o.least, (unsigned long long)o.most, o.ms, o.others);
  CHECK(o.n > 50 && o.least >= 1000 && o.most < 1100 && o.ms <= 36); CHECK(o.others + 2u >= others);
  /* not once somebody is there, is looked for, or something waits to be sent, also a frame for any channel */
  uint8_t f[NW_AWDL_MAX_FRAME_LEN]; const size_t n = peer_frame(f, true) - NW_IEEE80211_HDR_LEN;
  for (unsigned what = 0; what < 5u; what++) {
    EQ(nw_awdl_diag_try(1, 0), 0); do { next_own(); from = hw.requests - 1u; } while (hw.stay[from % 4096u].at - hw.stay[(from - 1u) % 4096u].at < 300u);     /* the first of the two */
    EQ(nw_awdl_diag_try(1, NW_AWDL_TRY_RATE), 1); run(100);
    if (what == 1) EQ(nw_wifi_awdl_tx_action(NULL, 0, f + NW_IEEE80211_HDR_LEN, n), 0);
    if (what == 2) EQ(data(false), 0);
    if (what == 4) send(1, 0, NULL);
    g_awdl_rt->discovery_boost_until_ms = what == 3 ? g_now + 300u : 0u;             /* which a frame for sending asks for as well */
    run(300); o = own_stays(from); if (o.n != 1u + (what > 0)) FAIL("%u: %u stays", what, o.n); if (what) CHECK(o.least < 200);
    run(what == 4 ? 60000 : 3000);
  }
  /* one that went out counts from then, also if ath12k gave up on it: 300 ms without an answer, and its end after 500. One that did not go out does not */
  for (unsigned way = 0; way < 2u; way++) {
    if (way) tune(5220); run(8000);
    for (unsigned i = 0; i < 5u; i++) { from = hw.requests; hw.no_start = true; run(4000); CHECK(!hw.no_start); o = own_stays(from); if (o.n < 3 || o.least < 1000 || o.most >= 1200) FAIL("way %u: %u stays, %llu to %llu ms apart", way, o.n, (unsigned long long)o.least, (unsigned long long)o.most); }
    next_own(); from = hw.requests; run(900); EQ(own_stays(from).n, 0); hw.refuse = -EBUSY; while (hw.refuse) run(1); const uint64_t t = g_now; next_own(); if (g_now - t > 700) FAIL("way %u: %u ms after one refused", way, (unsigned)(g_now - t));
  }
}
static bool follows(void) { return !memcmp(g_awdl_rt->proto.election.sync_addr, kPeer, 6); }
static void tells(int dbm, const uint8_t *who) { g_rssi = (int8_t)dbm; send(1, 0, who); worker(); }
static void case_signal(void) {            /* a frame of AWDL's tells how strong it was, or does not, and nobody makes a number up: who is followed then */
  static const uint8_t other[6] = { 2, 0xaa, 0xbb, 0xcc, 0xdd, 2 }; static char t[32 * 1024]; uint8_t f[NW_AWDL_MAX_FRAME_LEN];
  (void)peer_frame(f, false); g_peer.election.self_metric = g_peer.election.master_metric = 200; g_rssi = 0; listening();
  EQ(g_awdl_rt->proto.peer_count, 1); EQ(g_awdl_rt->proto.peers[0].rssi_dbm, 0); CHECK(follows()); struct nw_wifi_awdl_status st; nw_wifi_awdl_status_get(&st); EQ(st.peers[0].rssi_dbm, -50); CHECK(nw_wifi_awdl_diag_text(t, sizeof(t)) && strstr(t, "; signal known 0 unknown 1\n"));
  tells(-40, kMac); EQ(g_awdl_diag->signal[1], 0);           /* its own echo tells nothing of the others */
  /* a signal of anybody says nothing about the ones without. Too weak is too weak, for five seconds */
  tells(-80, other); EQ(g_awdl_rt->proto.peer_count, 2); tells(0, NULL); CHECK(follows());
  tells(-66, NULL); CHECK(!follows()); for (unsigned i = 0; i < 4u; i++) { run(1200); tells(0, NULL); CHECK(!follows()); } run(300); tells(-80, other); CHECK(follows()); EQ(g_awdl_rt->proto.peers[0].rssi_dbm, 0);
  tells(-65, NULL); CHECK(follows()); EQ(g_awdl_rt->proto.peers[0].rssi_dbm, -65); CHECK(nw_wifi_awdl_diag_text(t, sizeof(t)) && strstr(t, "; signal known 4 unknown 6\n"));
}
/* ---- work/t426: every cell of its tables ---- */
static struct nw_awdl_peer *stands(struct nw_awdl_proto *p, unsigned at, uint32_t metric, int dbm, uint64_t seen) {      /* a peer in the table, its own master */
  struct nw_awdl_peer *q = &p->peers[at]; if (!q->in_use) p->peer_count++; memset(q, 0, sizeof(*q)); memcpy(q->mac, kPeer, 6); q->mac[5] = (uint8_t)(0x10u + at); q->in_use = q->has_election = true; q->rssi_dbm = (int8_t)dbm; q->rssi_ms = q->last_seen_ms = seen;
  memcpy(q->election.master_addr, q->mac, 6); q->election.master_metric = metric; return q;
}
static void case_aim(void) {               /* what we know of the peer's schedule x the channel, in four countries, in every slot, at its begin and 5 ms before its end */
  static const char *const cc[] = { "CN", "DE", "US", "XX" }; static const uint8_t chan[] = { 6, 44, 149, 165, 40 }, share[16] = { 149, 149, 149, 0, 0, 0, 0, 0, 6, 149, 149 }, none[16] = { 165, 165, 165, 165, 149, 149, 44, 44, 165, 165, 165, 165, 6, 6, 40, 40 };
  static struct nw_awdl_proto p; unsigned hit[5][2][2] = { 0 };
  for (unsigned c = 0; c < 4u; c++) for (unsigned s = 0; s < 5u; s++) for (unsigned i = 0; i < 5u * 32u; i++) {      /* s: not there, no schedule, an old one, one with a slot in common, one without */
    const unsigned ch = chan[i / 32u], slot = i / 2u % 16u; const uint64_t us = 100000000u + (160u + slot) * NW_AWDL_SLOT_US + (i & 1u) * (NW_AWDL_SLOT_US - 5000u); const uint8_t *seq = s == 4u ? none : share;
    CHECK(nw_awdl_proto_init(&p, kMac, 100000u) == 0); nw_awdl_proto_set_country(&p, cc[c]); EQ(nw_awdl_proto_slot_at(&p, us), slot);
    struct nw_awdl_peer *q = stands(&p, 2, 500, 0, us / 1000u); bool common = false; for (unsigned k = 0; k < 16u; k++) common |= seq[k] && (seq[k] == p.active_chanseq[k] || seq[k] == p.idle_chanseq[k]);
    CHECK(common == (s != 4u)); q->in_use = s != 0u; q->has_chanseq = s != 1u; memcpy(q->chanseq, seq, 16); q->last_chanseq_ms = us / 1000u - (s == 2u ? 5000u : 4999u);
    const bool social = ch == 6u || (ch == 149u && c != 1u) || (ch == 44u && c != 0u), want = s < 3u ? social : seq[slot] == ch && seq[(slot + (i & 1u)) % 16u] == ch;
    if (nw_awdl_proto_peer_ready_on_chan(&p, q->mac, nw_awdl_chan_to_freq((uint8_t)ch), us) != want) FAIL("%s, peer %u, channel %u, slot %u+%u: not %d", cc[c], s, ch, slot, i & 1u, want);
    EQ(nw_awdl_proto_peer_chan_at(&p, q->mac, us), s < 3u ? 0u : seq[slot]); CHECK(nw_awdl_proto_peer_ready_on_chan(&p, kEth, nw_awdl_chan_to_freq((uint8_t)ch), us)); CHECK(!nw_awdl_proto_peer_ready_on_chan(&p, q->mac, 0, us)); hit[s][social][want]++;
  }
  for (unsigned s = 0; s < 5u; s++) printf("table 2: %s: social channel held %u sent %u, another held %u sent %u\n", ((const char *[]){ "not there", "no schedule", "old", "in common", "nothing in common" })[s], hit[s][1][0], hit[s][1][1], hit[s][0][0], hit[s][0][1]);
  nw_awdl_bridge_notify_country("CN"); g_rssi = 0; listening(); const struct nw_awdl_ua_stats *is = &g_awdl_rt->ua;      /* through the bridge: how many went out blind */
  EQ(data(true), 0); run(1500); EQ(is->txd_uc, 1); EQ(is->txd_uc_peer_on, 1); uint8_t e[sizeof(kEth)]; memcpy(e, kEth, sizeof(e)); memcpy(e, kPeer, 6); e[5] = 0x99; EQ(nw_wifi_awdl_tx(e, sizeof(e)), 0); run(1500); EQ(is->txd_uc, 2); EQ(is->txd_uc_peer_on, 1);
}
static void heard(const uint8_t *who, uint32_t metric, const char *cc, int dbm) {      /* one frame of a device that is its own master */
  uint8_t f[NW_AWDL_MAX_FRAME_LEN]; if (!g_peer.enabled) (void)peer_frame(f, false);
  g_peer.election.self_metric = g_peer.election.master_metric = metric; memcpy(g_peer.election.master_addr, who, 6); g_peer.country_code[0] = cc[0]; g_peer.country_code[1] = cc[1]; tells(dbm, who);
}
static uint8_t *talk(uint8_t *e, const uint8_t *to, const uint8_t *from) { memcpy(e, kEth, sizeof(kEth)); e[14] = 0x60; memcpy(e, to, 6); memcpy(e + 6, from, 6); return e; }
static void case_follow(void) {            /* P beats A and us. Its signal x whom we follow (nobody, A, P, P with A there) x silent for 5 s x data with it 30 s ago */
  static struct nw_awdl_proto p; static const int dbm[] = { 0, -65, -66 }; enum { P = 3, A = 7 }; const uint64_t now = g_now;
  for (unsigned c = 0; c < 48u; c++) {
    const unsigned s = c % 3u, m = c / 3u % 4u, a = m & 1u ? 0x10u + A : kMac[5]; const bool silent = c / 12u & 1u, had = c >= 24u;
    CHECK(nw_awdl_proto_init(&p, kMac, now) == 0); nw_awdl_proto_set_enabled(&p, true, 1, now); if (m & 1u) stands(&p, A, 300, 0, now); if (m & 2u) stands(&p, P, 500, 0, now);
    nw_awdl_proto_recompute_election(&p, now); EQ(p.election.sync_addr[5], m & 2u ? 0x10u + P : a);
    struct nw_awdl_peer *q = stands(&p, P, 500, dbm[s], silent ? now - 5000u : now - 4999u); q->last_data_ms = had ? now - 29999u : now - 30000u;
    const unsigned gone = nw_awdl_proto_expire_peers(&p, now); if (!silent) nw_awdl_proto_recompute_election(&p, now);      /* as its frame does */
    if (p.election.sync_addr[5] != (!silent && s < 2u ? 0x10u + P : a) || q->in_use != (!silent || had) || gone != !q->in_use) FAIL("table 1, cell %u: signal %d, following %u, silent %d, data %d", c, dbm[s], m, silent, had);
  }
  /* who stays in a full table, and who stays though silent */
  uint8_t who[6], f[NW_AWDL_MAX_DOT11_DATA_FRAME], e[sizeof(kEth)]; size_t n = 0; memcpy(who, kPeer, 6); g_rssi = 0; listening(); run(6000); const struct nw_awdl_proto *is = &g_awdl_rt->proto; EQ(is->peer_count, 0);
  heard(kPeer, 500, "CN", 0); run(20); for (unsigned i = 2; i <= 16u; i++) { who[5] = (uint8_t)i; heard(who, 100, "CN", 0); run(20); } EQ(is->peer_count, 16);
  who[5] = 2; EQ(nw_wifi_awdl_tx(talk(e, kPeer, kMac), sizeof(e)), 0); EQ(nw_wifi_awdl_tx(talk(e, who, kMac), sizeof(e)), 0);         /* 1, the oldest, is followed and has data; 2 has data */
  #define HAS(x) ({ bool y = false; for (unsigned i_ = 0; i_ < 16u; i_++) y |= is->peers[i_].in_use && is->peers[i_].mac[5] == (x); y; })
  for (unsigned i = 17; i < 45u; i++) { who[5] = (uint8_t)i; heard(who, 100, "CN", 0); run(20); CHECK(HAS(1) && HAS(2) && !HAS(i - 14u) && HAS(i - 13u)); }        /* of the rest the oldest */
  for (unsigned i = 0; i < 16u; i++) g_awdl_rt->proto.peers[i].last_data_ms = g_now - (is->peers[i].mac[5] == 1 ? 30000u : 0u); who[5] = 45; heard(who, 100, "CN", 0); CHECK(HAS(1) && !HAS(2) && HAS(31));     /* all others have: not the one we follow */
  run(6000); EQ(is->peer_count, 14); CHECK(!HAS(1) && !HAS(45)); CHECK(nw_awdl_proto_is_master(is)); run(25000); EQ(is->peer_count, 0);
  for (unsigned way = 0; way < 3u; way++) {        /* one frame each: to it, from it, and from it to all */
    heard(kPeer, 500, "CN", 0); run(20); const uint64_t t = g_now; talk(e, way == 2u ? kEth : way ? kMac : kPeer, way ? kPeer : kMac);
    if (!way) EQ(nw_wifi_awdl_tx(e, sizeof(e)), 0); else { CHECK(nw_awdl_data_encap(&g_peer, e, sizeof(e), f, sizeof(f), &n) == 0); f[22] = (uint8_t)(way << 4); EQ(nw_awdl_data_rx_hook(f, n, 5745, 0), 1); }
    run(5100); EQ(HAS(1), way < 2u); CHECK(!follows()); if (way < 2u) { run((unsigned)(t + 29900u - g_now)); CHECK(HAS(1)); run(200); CHECK(!HAS(1)); }
  }
}
static void in(const char *cc, int line) {        /* what the system is told, and what goes on air */
  char is[3] = { 0 }; uint8_t f[NW_AWDL_MAX_FRAME_LEN]; size_t n = 0; struct nw_awdl_rx_meta m; nw_wifi_awdl_country_get(is); if (strcmp(is, cc)) FAIL("asked in line %d: the country is %s, not %s", line, is, cc); if (!g_awdl_rt) return;
  CHECK(nw_awdl_proto_build_psf(&g_awdl_rt->proto, g_now * 1000u, f, sizeof(f), &n) == 0); (void)nw_awdl_classify_rx_frame(f, n, 5745, 0, 0, &m); size_t at = m.tlv_offset; while (at + 5u < n && f[at] != 0x0cu) at += 3u + f[at + 1u];
  if (at + 7u > n || memcmp(f + at + 5u, cc, 2)) FAIL("asked in line %d: another country on air than %s", line, cc);
}
#define IN(cc) in(cc, __LINE__)
static bool g_us; static void says(const char *cc, unsigned ms) { for (unsigned i = 0; i < ms; i += 100u) { if (g_us) nw_awdl_bridge_notify_country("US"); if (cc) heard(kPeer, 500, cc, 0); run(100); } }
static unsigned g_asked; static void asked_kr(void) { IN("KR"); g_asked++; }      /* another thread, while ath12k makes the interface of the next runtime */
static void waits_cn(void) { heard(kPeer, 500, "CN", 0); send(1, 0, NULL); }      /* it has told CN, and its next frame is not looked at yet */
static void case_country(void) {
  static char t[32 * 1024];
  IN("XX"); listening(); IN("XX"); says("CN", 100); IN("CN"); CHECK(!g_awdl_rt->proto.idle_chanseq[3]); power(false); IN("XX"); run(1000); IN("XX"); const struct nw_awdl_proto *p = &g_awdl_rt->proto;      /* nobody else knows one: none, and its schedule */
  static struct nw_awdl_proto x; CHECK(nw_awdl_proto_init(&x, kMac, g_now) == 0); EQ(memcmp(p->active_chanseq, x.active_chanseq, 16), 0); EQ(memcmp(p->idle_chanseq, x.idle_chanseq, 16), 0); power(true); joined(); run(6000); IN("XX");
  g_us = true; says(NULL, 1000); IN("US"); says("XX", 3000); IN("US"); says("CN", 200); IN("CN"); says(NULL, 20000); IN("CN"); CHECK(!g_awdl_rt->proto.active_chanseq[3] && g_awdl_rt->proto.active_chanseq[2] == 149);
  says("JP", 29800); IN("CN"); says("CN", 200); says("JP", 29800); IN("CN"); says("KR", 25100); IN("CN"); says(NULL, 6000); IN("CN"); says("KR", 29800); IN("CN"); says("XX", 200); says("KR", 29800); IN("CN"); says("KR", 400); IN("KR");
  /* the next runtime has it from its first moment on, and has nothing to say about it */
  unsigned synced = logged("country synced to"); stop_it(1); worker(); CHECK(!g_awdl_rt); IN("KR"); hw.vdev = asked_kr; start_it(1); worker(); hw.vdev = NULL; EQ(g_asked, 1); says(NULL, 1000); IN("KR"); EQ(logged("country synced to"), synced);
  /* the radio is told to go off: nothing is learned any more, though it has told another one for long enough by then */
  says("CN", 29800); IN("KR"); radio.enabled = false; run(500); IN("KR"); radio.enabled = true;
  /* it goes off: a frame that waits, and one that comes on the way off, tell nothing. So when only the interface goes, as the control session ends */
  for (unsigned how = 0; how < 3u; how++) {
    says("CN", 30200); IN("CN"); synced = logged("country synced to"); waits_cn(); if (how) power(false); else nw_awdl_bridge_quiesce_p2p_device(NW_ROC_END_PREEMPT_SLEEP); IN("US"); if (how == 2u) send(1, 0, NULL);
    run(100); IN("US"); CHECK(!g_awdl_radio.cc[0]); EQ(logged("country synced to"), synced); CHECK(nw_wifi_awdl_diag_text(t, sizeof(t)) && strstr(t, "\ncountry US, driver US\n")); if (how) { power(true); joined(); } says(NULL, 1000); IN("US");
  }
  says("CN", 200); IN("CN"); CHECK(nw_wifi_awdl_diag_text(t, sizeof(t)) && strstr(t, "\ncountry CN, driver US\n"));
}
static void case_seen(void) {              /* the order of things in usb-203.txt: from 180 s on three frames had a signal, and the tablet followed nobody any more */
  static const uint8_t by[6] = { 2, 0xaa, 0xbb, 0xcc, 0xdd, 7 }; static const uint16_t mac[16] = { 5745, 5745, 5745, 0, 0, 0, 0, 0, 2437, 5745, 5745 }; uint8_t f[NW_AWDL_MAX_FRAME_LEN]; unsigned with = 0, without = 0, own = 0; uint64_t seq = 0;
  (void)peer_frame(f, false); EQ(nw_awdl_proto_set_chanseq_mhz(&g_peer, mac, 16), 0); g_rssi = 0; nw_awdl_bridge_notify_country("US"); status.freq_mhz = 5220; listening(); g_us = true;
  for (unsigned s = 66; s < 336u; s++) {
    const bool there = s < 119u || s > 126u; for (unsigned i = 0; i < 4u && there; i++) heard(kPeer, 500, "CN", 0);      /* at 126 s the table was empty */
    if (there) heard(by, 100, "CN", s == 180u || s == 250u || s == 300u ? -60 : 0); says(NULL, 1000);
    const struct nw_awdl_proto *p = &g_awdl_rt->proto; IN("CN"); for (unsigned k = 0; k < 16u; k++) CHECK(p->active_chanseq[k] != 44 && p->idle_chanseq[k] != 44);
    if (there) { CHECK(follows()); CHECK(p->last_diff_sync_seq > seq); seq = p->last_diff_sync_seq; with++; } else if (s > 123u) { CHECK(nw_awdl_proto_is_master(p)); own++; } else without++;
  }
  printf("seen: %u s with the master, %u s until it was gone, %u s alone, all in CN\n", with, without, own); EQ(g_awdl_diag->signal[1], 3);
}
static void case_nomem(void) {             /* no memory for the diagnostics, without which nobody would notice what goes wrong: no AWDL at all */
  boot(); g_no_memory = true; nw_wifi_awdl_set_events(&kEvents); g_no_memory = false; CHECK(!g_awdl_diag); EQ(logged("AWDL stays off"), 1); g_beacons = g_data = true;
  for (unsigned how = 0; how < 2u; how++) { nw_wifi_awdl_configure(1, 1, kMac); start_it(how); run(10000); CHECK(!nw_awdl_bridge_is_active()); EQ(hw.requests, 0); EQ(hw.filters, 0); for (unsigned i = 0; i < 9u; i++) EQ(nw_wifi_awdl_tx(kEth, sizeof(kEth)), -ENETDOWN); run(1000); stop_it(how); run(1000); }
  EQ(hw.tx, 0); EQ(g_live, 0); EQ(logged("AWDL stays off"), 1);
}
#ifdef WUJI_RIG
/* ---- the bridge over the driver's own rings ---- */
static void rings(unsigned waiting) { rig_reset(); g_rings = true; g_data = false; g_ring_at = g_now; g_waited = 0; while (waiting--) CHECK(rig_put(EACH)); }
static void hears(unsigned seconds) { for (unsigned i = 0; i < seconds; i++) { const uint32_t n = nw_wifi_stats.frames; run(1000); if (nw_wifi_stats.frames == n) FAIL("en0 received nothing in second %u of %u", i + 1u, seconds); } }
static void all_lost(void) { worker(); EQ(rig_waiting(), 0); rig_lose(~0u); EQ(rig_buffers(), 0); }       /* the hardware is out of buffers, and they are nowhere */
static void case_flood(void) {             /* a long upload while AWDL is on, and its end in the middle: what waits is taken, always */
  static char text[32 * 1024]; tried(0); rings(0); const unsigned from = hw.requests; hears(120);
  const struct own o = own_stays(from); CHECK(o.n > 20); if (g_waited > 17u) FAIL("%u waited", g_waited);
  CHECK(nw_wifi_awdl_diag_text(text, sizeof(text))); unsigned n = 0, bufs = 0, most = 0, back[7]; unsigned long long last = 0; const char *at = strstr(text, "mon ring by status 0 with 0 buffers, last at 0; by worker "); CHECK(at);
  EQ(sscanf(at, "mon ring by status 0 with 0 buffers, last at 0; by worker %u with %u buffers, last at %llu, most %u\n", &n, &bufs, &last, &most), 4); if (n <= 100 || last + 5000u <= g_now || last > g_now) FAIL("%s", at); EQ(bufs, n * EACH); CHECK(most > 0 && most <= 17u);
  at = strstr(text, "\nmon back "); CHECK(at); EQ(sscanf(at, "\nmon back buffers %u of %u links %u lost %u owed %u no room %u old %u\n", &back[0], &back[1], &back[6], &back[2], &back[3], &back[4], &back[5]), 7); EQ(back[0], bufs); EQ(back[1], bufs); EQ(back[2] + back[3] + back[4] + back[5], 0); CHECK(back[6] > n && back[6] <= 2u * n); CHECK(strstr(text, "\nrefill tries 0 put 0 of 0; signal known "));
  rig_all_there();
  /* with stays at most once a second, and with none that opens the filter */
  for (int bits = 1; bits <= 4; bits += 3) { EQ(nw_awdl_diag_try(1, bits), bits); run(3000); g_waited = 0; hears(30); CHECK(bits == 4 ? g_waited == 0 : g_waited > 0 && g_waited <= 17u); }
  /* awdl0 goes down while some wait */
  EQ(nw_awdl_diag_try(1, 0), 0); run(3000); { const unsigned had = g_awdl_diag->reap[1].n; while (g_awdl_diag->reap[1].n == had) run(1); } g_now += 5; received(); CHECK(rig_waiting() >= 5); stop_it(1); worker(); CHECK(!nw_awdl_bridge_is_active()); run(1100); EQ(rig_waiting(), 0); EQ(rig_buffers(), POOL); hears(30); EQ(rig_waiting(), 0);
  /* and what comes in after that, by a filter the firmware is late to close: en0's own is en0's */
  g_rings = false; for (unsigned i = 0; i < 5u; i++) CHECK(rig_put(EACH)); const uint32_t had = nw_wifi_stats.frames; run(1100); EQ(rig_waiting(), 0); EQ(nw_wifi_stats.frames - had, 5 * EACH);
  EQ(g_awdl_rescue.holds, 0); EQ(g_awdl_rescue.refills, 0); EQ(g_lost, 0); rig_all_there();
}
static void case_dry(void) {               /* the hardware has no buffer left */
  /* they all wait in the ring, with AWDL on and off: the next round has them, and nothing else is needed */
  tried(0); for (int on = 1; on >= 0; on--) { if (!on) { stop_it(1); worker(); } rings(455); EQ(rig_buffers(), 0); run(1100); CHECK(rig_waiting() < 17 && rig_buffers() + EACH * rig_waiting() == POOL); hears(20); }
  EQ(g_awdl_rescue.holds, 0); EQ(g_awdl_rescue.refills, 0); start_it(1); run(20000);
  /* they are lost for good. After three seconds en0 gets its filter and the hardware new ones, and with those it hears again: no new join, and stays go on */
  all_lost(); run(2500); EQ(g_awdl_rescue.refills, 0); run(1100); EQ(g_awdl_rescue.refills, 1); CHECK(g_awdl_rescue.held && hw.scans == 0 && hw.filter == 0); EQ(logged("new receive buffers"), 1); EQ(logged("awdl: 4095 of 4095 new receive buffers after 3"), 1);
  EQ(logged("awdl: rings in the silence: monitor "), 1); EQ(logged("awdl: mon back buffers "), 1); EQ(logged("awdl: rings before: monitor "), 1); EQ(logged("awdl: rings after: monitor "), 1); CHECK(when("rings in the silence") <= when("no more stays"));
  run(15000); CHECK(!g_awdl_rescue.held); CHECK(stays(3000)); EQ(g_awdl_rescue.refills, 1); EQ(g_lost, 0); EQ(g_awdl_rescue.holds, 1); EQ(rig_buffers() + EACH * rig_waiting(), POOL);
  /* there are none to be had: tried four times, and the system joins again. That join hears nothing from the start, so it is not known to have beacons; it gets some all the same */
  run(20000); const unsigned join = links; all_lost(); rig_memory(0); run(3600); EQ(g_awdl_rescue.refills, 2); run(1000); EQ(g_awdl_rescue.refills, 3); run(2400); EQ(g_awdl_rescue.refills, 5); EQ(g_lost, 0); run(1900); EQ(g_lost, 1); while (g_join_at) run(1); EQ(links, join + 1); EQ(g_awdl_rescue.refills, 5); EQ(g_awdl_rescue.put, POOL); EQ(logged("awdl: 0 of 4095 new receive buffers"), 4);
  rig_memory(~0u); run(2500); EQ(g_awdl_rescue.refills, 5); EQ(g_awdl_rescue.seen, 0); run(1100); EQ(g_awdl_rescue.refills, 6); CHECK(g_awdl_rescue.held); static char text[32 * 1024]; nw_awdl_diag_mpdu(1, 3); CHECK(nw_wifi_awdl_diag_text(text, sizeof(text)) && strstr(text, "mon ring by status 1 with 3 buffers, ") && strstr(text, "\nrefill tries 6 put 8190 of 24570; ") && !strstr(text, "no rescue"));
  run(15000); CHECK(!g_awdl_rescue.held && stays(3000)); hears(20); EQ(g_lost, 1); EQ(g_awdl_rescue.refills, 6);
  /* a silence that is none of AWDL's: a join that never had a beacon, and nothing is held */
  run(20000); joined(); all_lost(); run(10000); CHECK(!g_awdl_rescue.held); EQ(g_awdl_rescue.refills, 6); EQ(g_lost, 1);
  for (unsigned i = 0; i < g_lines; i++) if (strlen(g_log[i].text) > 100) FAIL("%zu characters: %s", strlen(g_log[i].text), g_log[i].text);
}
static void blip(void) { static uint64_t at; around(); if (g_now >= at + 3800u) { at = g_now; nw_wifi_stats.frames++; } }
static void case_thin(void) {              /* the hardware gets a few, not all it is short of */
  /* with those en0 hears again, and the stays go on; it gets the rest as well */
  tried(0); rings(0); run(20000); all_lost(); rig_memory(20); run(3600); EQ(g_awdl_rescue.refills, 1); EQ(g_awdl_rescue.put, 20); EQ(g_awdl_rescue.wanted, POOL); rig_memory(~0u); run(500); EQ(g_awdl_rescue.quiet_ms, 0); EQ(g_awdl_rescue.refills, 1); run(600); EQ(g_awdl_rescue.refills, 2); EQ(rig_buffers(), 20 + POOL); EQ(logged("awdl: 20 of 4095 new receive buffers"), 1);
  run(15000); EQ(g_awdl_rescue.refills, 2); CHECK(!g_awdl_rescue.held && stays(3000)); hears(10); EQ(g_lost, 0);
  /* or it does not hear again with them: no matter */
  run(20000); const unsigned some = g_awdl_rescue.refills; g_deaf = true; rig_memory(5); all_lost(); run(3600); EQ(g_awdl_rescue.refills, some + 1); rig_memory(~0u); run(1000); EQ(g_awdl_rescue.refills, some + 2); EQ(rig_buffers(), 4078); g_deaf = false; run(15000); rings(0);
  /* there are no more: it stops after four, and the next silence has four of its own */
  for (unsigned i = 0; i < 2u; i++) { rig_memory(~0u); run(20000); const unsigned n = g_awdl_rescue.refills; all_lost(); rig_memory(20); run(60000); EQ(g_awdl_rescue.refills, n + 4); CHECK(!g_awdl_rescue.held && rig_buffers() > 0); EQ(g_lost, 0); }
  /* a single frame now and then ends each silence, and helps nobody: eight at most, until the stays go on again */
  const unsigned n = g_awdl_rescue.refills; rig_memory(0); all_lost(); g_system = blip; run(60000); CHECK(g_awdl_rescue.held); EQ(g_awdl_rescue.refills, n + 8); EQ(g_lost, 0);
}
static void case_busy(void) {              /* the first try gave nothing, and by the next second something else is under way, or another access point is there */
  tried(0);
  for (unsigned heard = 0; heard < 2u; heard++) {
    rig_memory(~0u); rings(0); run(30000); CHECK(!g_awdl_rescue.held); g_lost = 0; const unsigned n = g_awdl_rescue.refills, put = g_awdl_rescue.put;
    all_lost(); rig_memory(0); run(3600); EQ(g_awdl_rescue.refills, n + 1u); CHECK(g_awdl_rescue.missing && g_awdl_rescue.held); rig_memory(~0u);
    /* a scan, during which en0 hears something, or nothing */
    scan_waiting = true; if (heard) g_system = blip; run(5000); EQ(g_awdl_rescue.refills, n + 1u); EQ(g_awdl_rescue.quiet_ms == 0u, heard);
    scan_waiting = false; g_system = around; run(1100); EQ(g_awdl_rescue.refills, n + 2u); EQ(g_awdl_rescue.put, put + POOL); run(15000); hears(5); CHECK(!g_awdl_rescue.held); EQ(g_awdl_rescue.refills, n + 2u); EQ(g_lost, 0);
    /* the next association hears well: what the last one was short of is none of its business. When it falls silent it has its own four */
    all_lost(); rig_memory(0); run(3600); EQ(g_awdl_rescue.refills, n + 3u); CHECK(g_awdl_rescue.missing); rig_memory(~0u); joined(); rings(0); run(20000); EQ(g_awdl_rescue.refills, n + 3u); hears(5); CHECK(!g_awdl_rescue.held);
    all_lost(); rig_memory(0); run(7800); EQ(g_awdl_rescue.refills, n + 7u); }
}
static void case_keys(void) {              /* the access point says yes, and no keys ever come */
  /* nothing was silent before: any join can take its time */
  tried(0); rings(0); run(20000); g_no_keys = true; joined(); run(40000); CHECK(!g_awdl_rescue.held); EQ(g_awdl_rescue.refills, 0); g_no_keys = false; run(30000); CHECK(status.state == NW_STA_UP && stays(3000));
  /* en0 fell silent, there was no memory, the system joins again, and the hardware has nothing to receive the keys with */
  const unsigned join = links, first = assocs; all_lost(); rig_memory(0); g_no_keys = true; run(9000); CHECK(g_awdl_rescue.held); EQ(g_awdl_rescue.refills, 4); EQ(g_lost, 1); while (status.state != NW_STA_KEYS || assocs == first) run(1);
  run(1400); EQ(g_awdl_rescue.refills, 4); run(500); EQ(g_awdl_rescue.refills, 5); EQ(g_awdl_rescue.put, 0); rig_memory(~0u); run(1000); EQ(g_awdl_rescue.refills, 6); EQ(g_awdl_rescue.put, POOL); run(3000); EQ(g_awdl_rescue.refills, 6); EQ(status.state, NW_STA_KEYS); EQ(assocs, first + 1);
  /* each association once more, as long as the radio is ours to use; eight in all, and none of these joins is reported lost */
  while (assocs == first + 1u) run(1); radio.pending = true; run(3000); EQ(g_awdl_rescue.refills, 6); radio.pending = false; run(300); EQ(g_awdl_rescue.refills, 7); run(60000); EQ(g_awdl_rescue.refills, 8); CHECK(assocs > first + 8u); EQ(links, join); EQ(g_lost, 1); CHECK(g_awdl_rescue.held && !stays(3000));
  /* they come after all */
  g_no_keys = false; run(9000); EQ(links, join + 1); run(20000); CHECK(!g_awdl_rescue.held && stays(3000)); hears(10); EQ(g_awdl_rescue.refills, 8);
}
/* Frames wait in the ring while en0 joins: those from before are nobody's, those from after are its own, however many looks it takes. Each letter does
 * something: a digit so many entries for en0, a one of AWDL's, x one for nobody; U en0 joins, K the same without keys yet, I it is gone, C its access
 * point goes to another channel; w a look; h the hardware takes no link descriptors back, l eight, g all; s sequence numbers begin again */
static void does(char c) {
  if (c >= '1' && c <= '9') for (; c > '0'; c--) CHECK(rig_put(EACH));
  if (c == 'a') { static unsigned n; uint8_t f[NW_AWDL_MAX_FRAME_LEN]; size_t len; CHECK(nw_awdl_proto_build_psf(&g_peer, g_now * 1000u + n++ % 1000u, f, sizeof(f), &len) == 0); rig_put_frame(f, len, false); }      /* each at its own time, or it is the same one */
  if (c == 'x') { static const uint8_t none[60]; rig_put_frame(none, sizeof(none), true); }
  if (c == 'U' || c == 'K') { g_no_keys = c == 'K'; joined(); g_no_keys = false; } if (c == 'I') { status.state = NW_STA_IDLE; look(); } if (c == 'C') { status.freq_mhz ^= 5220 ^ 5745; look(); }
  if (c == 'w') worker(); if (c == 'h') rig_links_go(0); if (c == 'l') rig_links_go(8); if (c == 'g') rig_links_go(~0u); if (c == 's') rig_seq(1); }
static void case_old(void) {
  static const struct { const char *does; unsigned given, old; } way[] = {
    { "9a", 9, 0 }, { "9aC9", 18, 0 }, { "9aU", 0, 9 }, { "9aI", 0, 9 }, { "Iw9a", 0, 9 }, { "IwK9a", 9, 0 },
    /* what a review tried: straight from one association to the next, with an empty ring and with one that is not; and the ring seen empty while there is none */
    { "wK1", 1, 0 }, { "wK1w1", 2, 0 }, { "wU1", 1, 0 }, { "2U2", 2, 2 }, { "Iw1K", 0, 1 }, { "Iw1U2", 2, 1 },
    /* it takes many looks, and new ones come all the while; and those of AWDL's and nobody's count as well */
    { "h99994U4wwl4wl4w", 12, 40 }, { "h9999Uwl4wl4wl4w", 12, 36 }, { "h9a9x9xa9U1a1x1wl4wl4wl4w", 15, 36 }, { "2U2U2", 2, 4 }, { "ax2axU2ax", 2, 2 }, { "xxxU3", 3, 0 }, { "aaU1wU1", 2, 0 },
    /* the same sequence number is the same frame, unless there was a join in between */
    { "s1ws1", 1, 0 }, { "s1wUs1", 2, 0 }, { "s1Us1ws1", 1, 1 } };
  tried(0); rings(0); run(20000); const struct awdl_diag *d = g_awdl_diag; g_rings = false; rig_seq(100);
  for (unsigned w = 0; w < sizeof(way) / sizeof(way[0]); w++) {
    status.freq_mhz = 5220; joined(); run(300); EQ(rig_waiting(), 0); const uint32_t had = nw_wifi_stats.frames, old = d->old, told = d->signal[0] + d->signal[1]; unsigned ours = 0;
    for (const char *c = way[w].does; *c; c++) { does(*c); ours += *c == 'a'; }
    does('g'); run(50); g_line = __LINE__; if (rig_waiting() || nw_wifi_stats.frames - had != way[w].given * EACH || d->old - old != way[w].old) FAIL("%s: %u waiting, %u for en0, %u old", way[w].does, rig_waiting(), nw_wifi_stats.frames - had, d->old - old);
    if (d->signal[0] + d->signal[1] != told + ours) FAIL("%s: %u of AWDL, not %u", way[w].does, d->signal[0] + d->signal[1] - told, ours); rig_seq(200 + 50 * w); }        /* AWDL knows no association: its frames are its own all the same */
  /* anything in any order, many times round the ring: each is en0's if the association it came in is the one it is taken in */
  static struct { char kind; unsigned assoc; } in[1024]; unsigned head = 0, tail = 0, given = 0, late = 0; int waits; uint32_t seed = 11; const uint32_t had = nw_wifi_stats.frames, old = d->old;
  for (unsigned i = 0; i < 9000u || rig_waiting(); i++) {
    seed = seed * 1103515245u + 12345u; const unsigned r = seed >> 16; const char c = i >= 9000u ? i % 2u ? 'g' : 'w' : "1234ax1234wwwwwwwwlll1212gwwwUKI"[r % 32u]; if (rig_waiting() > 300u && c < '9') continue; if (r % 97u == 0) does('h');
    const unsigned before = rig_waiting(), now = nw_mainline_assoc(&waits); does(c); for (unsigned n = c != 'w' ? rig_waiting() - before : 0; n--; head++) { in[head % 1024u].kind = c; in[head % 1024u].assoc = now; }
    if (c == 'w') for (unsigned n = before - rig_waiting(); n--; tail++) if (in[tail % 1024u].kind < '9') { if (now && in[tail % 1024u].assoc == now) given++; else late++; }
    if (nw_wifi_stats.frames - had != given * EACH || d->old - old != late) FAIL("step %u: %u for en0, not %u; %u old, not %u", i, nw_wifi_stats.frames - had, given * EACH, d->old - old, late); }
  if (head != tail || head < 5000u || given < 500u || late < 500u) FAIL("%u in, %u out: %u for en0, %u old", head, tail, given, late); rig_links_go(~0u); EQ(d->lost, 0); rig_all_there(); EQ(d->signal[1], 1);                /* the driver has no signal for these, and says so. The one is listening()'s */
}
static void case_full(void) {              /* the hardware does not take the link descriptors back: 63 can be on their way, more would be lost */
  boot(); rings(5); g_beacons = true; run(5000); EQ(rig_waiting(), 5);        /* not without awdl=1 */
  tried(0); rings(0); run(20000); const struct awdl_diag *d = g_awdl_diag; g_rings = false; run(200);
  for (int on = 1; on >= 0; on--) {
    if (!on) { stop_it(1); worker(); run(1100); }
    const uint32_t had = nw_wifi_stats.frames, full = d->no_room; rig_links_go(0); for (unsigned i = 0; i < 100u; i++) CHECK(rig_put(EACH));
    worker(); EQ(rig_waiting(), 78); EQ(d->no_room, full + 1); CHECK(nw_awdl_bridge_next_wait_ms(1000) <= 1u); for (unsigned i = 1; i < 12u; i++) { worker(); EQ(rig_waiting(), 78); if (!on) EQ(nw_awdl_bridge_next_wait_ms(5000), i < 10u ? 1u << i : 1024u); }
    run(1500); EQ(rig_waiting(), 78); EQ(d->seen.owed, 44); const uint32_t links_then = d->seen.links; for (unsigned i = 0; i < 3u; i++) EQ(rig_give_back(), 0); run(300); EQ(d->seen.owed, 47); EQ(d->seen.links, links_then + 3u); rig_links_go(4); run(1500); EQ(rig_waiting(), 78); rig_links_go(3); run(1500); EQ(rig_waiting(), 76); rig_links_go(~0u); run(1100); EQ(rig_waiting(), 0); EQ(nw_wifi_stats.frames - had, 100 * EACH); EQ(d->lost, 0); rig_all_there(); }
  /* it takes a few now and then, in a long upload */
  start_it(1); g_rings = true; g_ring_at = g_now; run(5000); const uint32_t full = d->no_room; uint32_t seed = 3; for (unsigned i = 0; i < 60000u; i++) { seed = seed * 1103515245u + 12345u; if (i % 8u == 0) rig_links_go((seed >> 16) % 8u); run(1); } CHECK(d->no_room > full); rig_links_go(~0u); hears(10); EQ(d->lost, 0); EQ(d->old, 0); EQ(d->put, d->used); CHECK(rig_waiting() < 17); rig_all_there();
  EQ(g_awdl_rescue.holds, 0); EQ(g_lost, 0);
  /* others return more than there is room for: whoever loses one, it is told */
  g_rings = false; run(300); rig_links_go(0); for (unsigned i = 0; i < 64u; i++) EQ(rig_give_back(), i < 63u ? 0 : -ENOBUFS); EQ(d->lost, 1); rig_links_go(~0u);
  /* some left for the next look, as the status ring may take but so many: there is room */
  stop_it(1); worker(); run(1100); const uint32_t before = d->no_room; nw_awdl_ring_begin(); nw_awdl_ring_end(1, 64, 64, 64); EQ(d->no_room, before); EQ(nw_awdl_bridge_next_wait_ms(5000), 5000);
}
#endif
static void thrown(void) { EQ(nw_awdl_diag_try(1, 5), 5); }

static void at_once(void) { around(); hw.sent = fw_tick; }       /* the firmware is there before the request returns */
static void case_filters(void) {           /* what a stay on en0's channel does to the receive filter, whichever way it is seen to begin */
  tried(0);
  for (unsigned way = 0; way < 4u; way++) {
    g_system = way & 1u ? at_once : around; hw.ready_ms = way & 1u ? 0u : 5u; hw.sent = NULL; if (way == 2u) send(1, 0, NULL);
    for (unsigned i = 0; i < 2u; i++) {
      const int bits = i ? NW_AWDL_TRY_NO_FILTER : 0; EQ(nw_awdl_diag_try(1, bits), bits); run(1500); const unsigned from = hw.requests, filters = hw.filters; run(15000); const struct own o = own_stays(from);
      CHECK(o.n > 20 && o.others > 5); EQ(o.flags | o.other_flags, 0); CHECK(o.least < 200 && o.ms > 50);
      if (i) { EQ(o.writes, 0); CHECK(hw.filters - filters >= 2u * (o.others - 1u)); } else CHECK(o.writes >= 2u * (o.n - 1u));
      EQ(hw.scans ? 0 : hw.filter, 0);
    }
  }
  /* the switch is looked at before the request: thrown during a stay it is for the next one */
  g_system = around; hw.ready_ms = 20; hw.sent = NULL;
  for (int on = 0; on < 2; on++) {
    const int then = on ? NW_AWDL_TRY_NO_FILTER : 0; EQ(nw_awdl_diag_try(1, then), then); run(3000); next_own(); const unsigned filters = hw.filters, n = hw.requests;
    run(10); EQ(nw_awdl_diag_try(1, NW_AWDL_TRY_NO_FILTER - then), NW_AWDL_TRY_NO_FILTER - then); run(85); EQ(hw.requests, n); EQ(hw.scans, 0); EQ(hw.filters - filters, on ? 0 : 2);
  }
  /* and once for each: thrown on the way to one, all of that one goes by what it was */
  EQ(nw_awdl_diag_try(1, 0), 0); run(3000); hw.preparing = thrown; next_own(); EQ(last()->tried, 0); EQ(g_awdl_rt->roc_try, 0); EQ(nw_awdl_diag_try(0, 0), 5); next_own(); EQ(last()->tried, 5); EQ(g_awdl_rt->roc_try, 4);
}
#endif

/* any order of everything: a runtime exactly when it is asked for and awdl0 is up, the radio home whenever there is none */
static void case_orders(void) {
  boot(); nw_wifi_awdl_set_events(&kEvents); g_beacons = g_data = true;
  uint32_t seed = 12345; bool want = false, up = true; unsigned stops = 0;
  for (unsigned i = 0; i < 4000; i++) {
    seed = seed * 1103515245u + 12345u; const unsigned r = seed >> 16;
    switch (r % 8u) {
    case 0: case 1: nw_wifi_awdl_configure(1, 1, kMac); want = true; break;
    case 2: nw_wifi_awdl_configure(0, 0, kMac); want = false; break;
    case 3: nw_wifi_awdl_sleep_quiesce(); want = false; break;
    case 4: nw_wifi_awdl_admin(0); up = false; break;
    case 5: case 6: nw_wifi_awdl_admin(1); up = true; break;
    default: (void)nw_wifi_awdl_tx(kEth, sizeof(kEth)); if (nw_awdl_bridge_is_active()) send(1, 0, NULL); break;
    }
    hw.stop_ms = r % 11u ? 3 : 200; hw.ready_ms = 3u + r % 13u;
    if (r & 256u) { run((r >> 9) % 97u); if (g_awdl_cfg.dirty) worker(); EQ(nw_awdl_bridge_is_active(), want && up); }
    if (!(r & 0xe00u)) { worker(); if (!(want && up)) { run(260); EQ(hw.scans, 0); EQ(hw.filter, 0); CHECK(!g_awdl_radio.stop_ms); const unsigned n = hw.requests; run(200); EQ(hw.requests, n); stops++; } }
  }
  EQ(g_awdl_radio.unsure, 0); CHECK(stops > 50 && hw.requests > 300);
}
static void case_park_busy(void) {         /* M2: roc_lost/filter_owed/stop_ms + M6: park drain respects g_awdl_started */
  running(); CHECK(nw_wifi_awdl_busy());
  CHECK(until(away, 3000)); hw.mute_stop = hw.no_ready = true;
  stop_it(1); start_it(1); next_stay(); /* old stay moves to roc_lost */
  hw.mute_stop = false; stop_it(1); worker(); run(2000);
  CHECK(!g_awdl_rt && !g_awdl_cfg.enable && !g_awdl_radio.roc_id && !g_awdl_radio.roc_until_ms && !g_awdl_radio.stop_ms && !g_awdl_radio.filter_owed);
  CHECK(g_awdl_radio.roc_lost && nw_wifi_awdl_busy());
  hw.no_ready = false; start_it(1); hw.scans = 0; next_stay(); CHECK(until(away, 300)); stop_it(1); run(200);
  CHECK(!g_awdl_radio.roc_lost && !nw_wifi_awdl_busy());
  hw.filter_rc = -5; power(false); awdl_owe_filter(); CHECK(nw_wifi_awdl_busy()); /* Wi-Fi off with filter debt */
  hw.filter_rc = 0; power(true); run(500); CHECK(!nw_wifi_awdl_busy());
  g_awdl_ring.full = true; nw_awdl_park_drain(); CHECK(!g_awdl_ring.full); /* awdl=1: drains */
  g_awdl_started = 0; g_awdl_ring.full = true; nw_awdl_park_drain(); CHECK(g_awdl_ring.full); /* awdl=0: zero-op */
}
#endif
#endif

int main(int argc, char **argv) {
  if (argc < 2) return 2;
#ifdef WUJI_RIG
  rig_reset();
#endif
  if (!strcmp(argv[1], "trace")) case_trace(argv[2]);
  else if (!strcmp(argv[1], "plain")) case_plain(argv[2]);
#ifdef WUJI_DIAG
  else if (!strcmp(argv[1], "off")) case_off();
  else if (!strcmp(argv[1], "gates")) case_gates();
  else if (!strcmp(argv[1], "rocs")) case_rocs();
  else if (!strcmp(argv[1], "runtimes")) case_runtimes();
  else if (!strcmp(argv[1], "stall")) case_stall();
  else if (!strcmp(argv[1], "text")) case_text();
#endif
#ifdef WUJI_STOP
  else if (!strcmp(argv[1], "stop")) case_stop();
  else if (!strcmp(argv[1], "down-first")) case_down_first();
  else if (!strcmp(argv[1], "quick")) case_quick();
  else if (!strcmp(argv[1], "late")) case_late();
  else if (!strcmp(argv[1], "whose")) case_whose();
  else if (!strcmp(argv[1], "lost")) case_lost();
  else if (!strcmp(argv[1], "noid")) case_noid();
  else if (!strcmp(argv[1], "power")) case_power();
  else if (!strcmp(argv[1], "filter")) case_filter();
  else if (!strcmp(argv[1], "restore")) case_restore();
  else if (!strcmp(argv[1], "held")) case_held();
  else if (!strcmp(argv[1], "midway")) case_midway();
  else if (!strcmp(argv[1], "gate")) case_gate();
  else if (!strcmp(argv[1], "orders")) case_orders();
  else if (!strcmp(argv[1], "match")) case_match();
  else if (!strcmp(argv[1], "gone")) case_gone();
  else if (!strcmp(argv[1], "owed")) case_owed();
  else if (!strcmp(argv[1], "marked")) case_marked();
  else if (!strcmp(argv[1], "rescue")) case_rescue();
  else if (!strcmp(argv[1], "heals")) case_heals();
  else if (!strcmp(argv[1], "user")) case_user();
  else if (!strcmp(argv[1], "roams")) case_roams();
  else if (!strcmp(argv[1], "often")) case_often();
  else if (!strcmp(argv[1], "not-ours")) case_not_ours();
#ifdef WUJI_TRY
  else if (!strcmp(argv[1], "timeout")) case_timeout();
  else if (!strcmp(argv[1], "ways")) case_ways();
  else if (!strcmp(argv[1], "rate")) case_rate();
  else if (!strcmp(argv[1], "filters")) case_filters();
  else if (!strcmp(argv[1], "signal")) case_signal();
  else if (!strcmp(argv[1], "follow")) case_follow();
  else if (!strcmp(argv[1], "aim")) case_aim();
  else if (!strcmp(argv[1], "country")) case_country();
  else if (!strcmp(argv[1], "seen")) case_seen();
  else if (!strcmp(argv[1], "nomem")) case_nomem();
  else if (!strcmp(argv[1], "park-busy")) case_park_busy();
#ifdef WUJI_RIG
  else if (!strcmp(argv[1], "flood")) case_flood();
  else if (!strcmp(argv[1], "dry")) case_dry();
  else if (!strcmp(argv[1], "thin")) case_thin();
  else if (!strcmp(argv[1], "busy")) case_busy();
  else if (!strcmp(argv[1], "keys")) case_keys();
  else if (!strcmp(argv[1], "old")) case_old();
  else if (!strcmp(argv[1], "full")) case_full();
#endif
#endif
#endif
#ifdef WUJI_BOARD
  else if (!strcmp(argv[1], "asked")) case_asked();
#endif
  else return 2;
  nw_awdl_bridge_shutdown();
#ifdef WUJI_RIG
  rig_free();
#endif
  if (getenv("TRACE_OUT")) { FILE *o = fopen(getenv("TRACE_OUT"), "w"); CHECK(o); fwrite(g_trace, 1, g_trace_len, o); fclose(o); }      /* to compare two versions */
#ifdef WUJI_DIAG
  if (g_awdl_diag) { kfree(g_awdl_diag); g_awdl_diag = NULL; }
#endif
  if (g_live) FAIL("%d allocations left", g_live);
  printf("PASS: awdl bridge %s (%u checks)\n", argv[1], g_checks);
  return 0;
}
