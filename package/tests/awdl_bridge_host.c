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

static void deliver(unsigned src, const uint8_t *f, size_t n, uint32_t freq) {   /* the driver's entry points (0010) */
  if (src == 0) { (void)GATE(0, f, n, freq); (void)nw_awdl_mgmt_rx_hook(f, n, freq, -50, g_now * 1000u); }
  else if (GATE(src, f, n, freq)) (void)nw_awdl_mgmt_rx_hook(f, n, freq, -50, g_now * 1000u);
}
static void traffic(void) {
  if (g_beacons && g_now >= g_beacon_at) {
    uint8_t b[64] = { 0x80 };
    g_beacon_at = g_now + 100u;
    memcpy(b + 16, status.bssid, 6);
    if (!radio_away() && !g_deaf) deliver(0, b, sizeof(b), status.freq_mhz);
  }
  if (g_data && g_now >= g_data_at) { g_data_at = g_now + g_data_ms; if (!radio_away() && !g_deaf) nw_wifi_stats.frames += g_data_n; }
}
static void worker(void) {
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
  nw_awdl_diag_early(2, 1, 0); nw_awdl_scan_fw_event(EV_FOREIGN, 0, 5745); nw_awdl_scan_fw_event(EV_COMPLETED, 0, 5745);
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
    g_reo += 5; nw_awdl_mon_dbg(0, 70); nw_awdl_mon_dbg(32, 40); nw_awdl_mon_dbg(33, 1); nw_awdl_mon_dbg(34, 2); nw_awdl_mon_dbg(15, 3); nw_awdl_mon_dbg(35, 9); nw_awdl_mon_stat_hook(6, 0); nw_wifi_stats.frames += 11; g_waiting = 9;
    CHECK(until(home, 300)); EQ(nw_awdl_diag_tx_when(), 1); g_reo += 2; nw_awdl_mon_dbg(0, 8); g_waiting = 3; CHECK(r->data == AWDL_DIAG_NEVER); nw_wifi_stats.frames += 1; worker();
    EQ(r->wait[0], 0); EQ(r->wait[1], 9); EQ(r->wait[2], 3); EQ(r->tim, -1); static const uint16_t in[] = { 5, 6, 70, 40, 6, 11 }, to[] = { 2, 0, 8, 0, 0, 1 }; EQ(memcmp(r->rx[0], in, sizeof(in)) | memcmp(r->rx[1], to, sizeof(to)), 0);
    status.state = NW_STA_UP; run(300); memset(f, 0, sizeof(f)); deliver(0, f, beacon(f, 0, 1, 2, 0), 5220);                      /* its first beacon: g_aid is 1 */
    if (last() == r) EQ(r->tim, AWDL_TIM_SET);
    g_waiting = 0; const unsigned n = d->rocs; while (d->rocs == n) run(1);             /* counted with the next request */
    CHECK(!d->ready_ms); EQ(nw_awdl_diag_tx_when(), 1);      /* asked for, and not there yet */
    EQ(d->all.rx[own][AWDL_RX_REO] - was.rx[own][AWDL_RX_REO], 5); EQ(d->all.rx[own][AWDL_RX_EN0] - was.rx[own][AWDL_RX_EN0], 11); EQ(d->all.rx[own][AWDL_RX_DROP] - was.rx[own][AWDL_RX_DROP], 6);
    EQ(d->all.up[1u + own][1] - was.up[1u + own][1], 2); EQ(d->all.up[1u + own][0] - was.up[1u + own][0], 1); EQ(d->all.up[2u - own][1], was.up[2u - own][1]);
    CHECK(d->all.miss[own] > was.miss[own] || d->all.miss[!own] > was.miss[!own]);      /* those before it, with no frame at all */
  }
  /* not given back: what the driver says of those that would have been counts as dropped */
  const uint32_t drop = d->mon[AWDL_RX_DROP]; EQ(nw_awdl_diag_rxcfg(1, NW_AWDL_RXCFG_NO_REINJECT), NW_AWDL_RXCFG_NO_REINJECT); nw_awdl_mon_dbg(35, 9); EQ(d->mon[AWDL_RX_DROP], drop + 9u); EQ(nw_awdl_diag_rxcfg(1, 0), 0);
  /* something waits, and nothing is taken; beacons that say so, one after the other */
  const uint32_t idle = d->all.idle_ms, tim = d->all.tim_ms; deliver(0, f, beacon(f, 0, 1, 0, 0), 5220); g_waiting = 4; for (unsigned i = 0; i < 400u; i++) { if (i < 250u) nw_awdl_mon_dbg(0, 1); run(10); if (i % 10u == 0u) deliver(0, f, beacon(f, 0, 1, i < 300u ? 2 : 0, 0), 5220); }
  CHECK(idle < 1400 && d->all.idle_ms >= 1450 && d->all.idle_ms <= 1550); CHECK(tim < 2500 && d->all.tim_ms >= 2800 && d->all.tim_ms <= 3000); CHECK(d->all.tim[AWDL_TIM_SET] >= 20 && d->all.tim[AWDL_TIM_CLEAR] == 11u);
  g_aid = 0; run(300); deliver(0, f, beacon(f, 0, 1, 2, 0), 5220); EQ(d->all.tim[AWDL_TIM_CUT], 1);
  run(110000); CHECK(logged(" dl own r") >= 1 && logged(" ul home ") >= 1);                                                /* one of ten lines each */
  char b[160]; struct awdl_diag_sum s; memset(&s, 0, sizeof(s)); for (unsigned i = 0; i < 6u; i++) s.rx[1][i] = i % 5u ? 99999 : 2400000;      /* the most 100 s can hold */
  s.miss[1] = s.home = 120; s.idle_ms = 99999; for (unsigned i = 0; i < 4u; i++) s.tim[i] = 999; s.tim_ms = 99999;
  s.up[0][1] = 20000000; s.up[0][0] = 99999; s.up[1][1] = 99999; s.up[1][0] = 9999; s.up[2][1] = 2400000; s.up[2][0] = 99999;
  if (awdl_diag_text_down(b, sizeof(b), &s, 1023) > 87) FAIL("%zu: %s", strlen(b), b); if (awdl_diag_text_up(b, sizeof(b), &s) > 87) FAIL("%zu: %s", strlen(b), b);
  static char t[32 * 1024]; CHECK(nw_wifi_awdl_diag_text(t, sizeof(t)) && strstr(t, "\nframes in all reo ") && strstr(t, "\nframes in own stays reo ") && strstr(t, "\nsent acked/not: outside 0/0 own stays 2/1 other stays 2/1;") && strstr(t, " tim ") && strstr(t, "\ntry 0 unanswered 0 "));
}
#endif

static void case_text(void) {
  static char t[32 * 1024], small[100];
  boot(); nw_wifi_awdl_set_events(&kEvents); EQ(logged("diag on, wuji-src "), 1); g_system = unwatched;
  g_beacons = g_data = true; hw.ready_ms = 40;
  for (int i = 0; i < 6; i++) { nw_wifi_awdl_configure(1, 1, kMac); for (int j = 0; j < 40; j++) send((unsigned)j % 6u, j & 1 ? 3 : 0, NULL); run(15000); nw_wifi_awdl_configure(0, 0, kMac); run(200); }
  g_data = g_beacons = false; run(30000);
  struct awdl_diag *d = g_awdl_diag;                              /* the longest numbers a day can make */
  g_now += 80000000u; d->line = 99000;
  for (unsigned g = 0; g <= AWDL_DIAG_GENS; g++) for (unsigned s = 0; s < AWDL_SRC_N; s++) for (unsigned w = 0; w < AWDL_WHY_N; w++) d->gen[g].in[s][w] = 90000;
  nw_wifi_awdl_configure(1, 1, kMac); run(120000);
#ifdef WUJI_TRY
  for (unsigned i = 0; i < AWDL_DIAG_ROCS; i++) for (unsigned k = 0; k < 2u * AWDL_RX_N; k++) d->roc[i].rx[k / AWDL_RX_N][k % AWDL_RX_N] = 65535;
#endif
  const size_t n = nw_wifi_awdl_diag_text(t, sizeof(t));
  CHECK(n > 4000 && n < sizeof(t) - 1024 && strlen(t) == n && t[n - 1] == '\n');
  CHECK(strstr(t, "wuji-src ") == t && strstr(t, "runtime on") && strstr(t, " (now)") && strstr(t, "g0 from "));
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
  const unsigned requests = hw.requests; run(10000); CHECK(hw.requests > requests + 3);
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
static void joined(void) { status.state = NW_STA_UP; links++; look(); }
static void around(void) {                 /* the rest of nw_mainline_run() */
  if (ui.operation == NW_CONTROL_DISCONNECT_REQUEST) { nw_awdl_bridge_quiesce_p2p_device(NW_ROC_END_PREEMPT_ROAM); ui.operation = 0; }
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
  EQ(nw_awdl_diag_try(1, -1), -EINVAL); EQ(nw_awdl_diag_try(1, 16), -EINVAL); EQ(nw_awdl_diag_try(0, 9), 0);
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
}

static void at_once(void) { around(); hw.sent = fw_tick; }       /* the firmware is there before the request returns */
static void case_filters(void) {           /* what a stay on en0's channel does to the receive filter, whichever way it is seen to begin */
  tried(0);
  for (unsigned way = 0; way < 4u; way++) {
    g_system = way & 1u ? at_once : around; hw.ready_ms = way & 1u ? 0u : 5u; hw.sent = NULL; if (way == 2u) send(1, 0, NULL);
    static const int bits[] = { 0, NW_AWDL_TRY_NO_PROMISC, NW_AWDL_TRY_NO_FILTER, NW_AWDL_TRY_NO_PROMISC | NW_AWDL_TRY_NO_FILTER };
    for (unsigned i = 0; i < 4u; i++) {
      EQ(nw_awdl_diag_try(1, bits[i]), bits[i]); run(1500); const unsigned from = hw.requests, filters = hw.filters; run(15000); const struct own o = own_stays(from);
      CHECK(o.n > 20 && o.others > 5); EQ(o.flags, i & 1u); EQ(o.other_flags, 0); CHECK(o.least < 200 && o.ms > 50);
      if (i & 2u) { EQ(o.writes, 0); CHECK(hw.filters - filters >= 2u * (o.others - 1u)); } else CHECK(o.writes >= 2u * (o.n - 1u));
      EQ(hw.scans ? 0 : hw.filter, 0);
    }
  }
  /* the switch is looked at before the request: thrown during a stay it is for the next one */
  g_system = around; hw.ready_ms = 20; hw.sent = NULL;
  for (int on = 0; on < 2; on++) {
    const int then = on ? NW_AWDL_TRY_NO_FILTER : 0; EQ(nw_awdl_diag_try(1, then), then); run(3000); next_own(); const unsigned filters = hw.filters, n = hw.requests;
    run(10); EQ(nw_awdl_diag_try(1, NW_AWDL_TRY_NO_FILTER - then), NW_AWDL_TRY_NO_FILTER - then); run(85); EQ(hw.requests, n); EQ(hw.scans, 0); EQ(hw.filters - filters, on ? 0 : 2);
  }
}
/* en0 asks and is not answered, though its access point is heard (NW_AWDL_TRY_RESCUE) */
enum { TCP, PING, ARP, SIX_TCP, SOLICIT, UDP, REPLY };
static unsigned g_ask, g_ask_ms = 200, g_who; static uint64_t g_ask_at; static bool g_no_answer;
static size_t en0_frame(uint8_t f[80], unsigned kind, unsigned who, int sent) {
  static const uint8_t proto[] = { 6, 1, 0, 6, 58, 17, 1 }; const bool six = kind == SIX_TCP || kind == SOLICIT; const uint8_t ip[4] = { 10, 0, 0, (uint8_t)(1u + who) };
  memset(f, 0, 80); f[0] = f[6] = 2; f[12] = six ? 0x86 : 8; f[13] = six ? 0xdd : kind == ARP ? 6 : 0;
  if (kind == ARP) { f[21] = sent ? 1 : 2; memcpy(f + (sent ? 38 : 28), ip, 4); return 42; }
  if (six) { f[20] = proto[kind]; f[sent ? 38 : 22] = 0xfe; memcpy(f + (sent ? 50 : 34), ip, 4); f[54] = sent ? 135 : 136; return 78; }
  f[14] = 0x45; f[23] = proto[kind]; memcpy(f + (sent ? 30 : 26), ip, 4); f[34] = kind == PING && sent ? 8 : 0; return 60;
}
static void answer(unsigned kind, unsigned who) { uint8_t f[80]; nw_awdl_en0_frame(f, en0_frame(f, kind, who, 0), 0); nw_wifi_stats.frames++; }
static void talking(void) {                /* one question after the other, each answered at once, but for the time the radio is elsewhere */
  around(); if (status.state == NW_STA_UP && !status.freq_mhz) { status.freq_mhz = 5220; look(); }      /* nw_mainline_link_dead() cleared it */
  if (g_trace_len > sizeof(g_trace) / 2u) g_trace_len = 0;      /* nobody reads it */
  if (!g_ask_ms || g_now < g_ask_at || status.state != NW_STA_UP) return;
  uint8_t f[80]; g_ask_at = g_now + g_ask_ms; nw_awdl_en0_frame(f, en0_frame(f, g_ask, g_who, 1), 1); if (!g_no_answer && !radio_away()) answer(g_ask, g_who);
}
static void asking(int bits) { tried(bits); g_system = talking; answer(TCP, 0); run(5000); }
static void later(unsigned ms) { const unsigned lines = g_lines; for (; ms > 10000u; ms -= 10000u) { run(10000); g_trace_len = 0; g_lines = lines; } run(ms); }      /* nobody looks at what is said meanwhile */
static bool rests(void) { return g_awdl_deaf.stage != AWDL_DEAF_NO; }
static unsigned sixes(unsigned from) { unsigned n = 0; for (; from < hw.requests; from++) if (hw.stay[from % 4096u].freq == NW_AWDL_SOCIAL_CH_6_MHZ) { EQ(hw.stay[from % 4096u].ms, 36); n++; } return n; }
static void case_deaf(void) {
  asking(0); g_no_answer = true; run(30000); CHECK(!rests() && stays(1000)); EQ(g_awdl_deaf.stalls, 0); EQ(g_lost, 0); EQ(g_awdl_deaf.who[0] | g_awdl_deaf.asked_ms | g_awdl_deaf.answer_ms, 0); g_no_answer = false; run(1000);      /* only when it is asked for */
  EQ(nw_awdl_diag_try(1, 8), 8); unsigned from = hw.requests; later(300000); EQ(g_awdl_deaf.stalls, 0); CHECK(own_stays(from).n > 500);                          /* and only then */
  for (unsigned kind = TCP; kind <= SOLICIT; kind++) {
    /* 3 s: the schedule rests, en0 has its filter; one stay on channel 6, no other; no join given up before 8 s */
    g_ask = kind; g_who = kind; answer(kind, kind); run(3000); next_own(); run(20); CHECK(radio_away()); g_no_answer = true; const uint64_t t = g_now; const uint32_t stalls = g_awdl_deaf.stalls, six = g_awdl_deaf.sixes, healed = g_awdl_deaf.healed, holds = g_awdl_rescue.holds;
    unsigned before; do { before = hw.filters; run(1); } while (!rests() && g_now - t < 5000u); CHECK(rests() && hw.filters > before); if (g_now - t < 2750 || g_now - t > 3600) FAIL("kind %u: after %u ms", kind, (unsigned)(g_now - t)); EQ(g_awdl_deaf.stalls, stalls + 1); EQ(hw.scans, 0); EQ(hw.filter, 0); from = hw.requests; const unsigned filters = hw.filters;
    EQ(data(false), -EAGAIN); EQ(action(), -EAGAIN); run(1500); EQ(sixes(from), 1); EQ(hw.requests, from + 1); EQ(g_awdl_deaf.sixes, six + 1); EQ(g_awdl_deaf.stage, AWDL_DEAF_HELD); CHECK(hw.filters > filters); EQ(hw.filter, 0);
    run(1000); EQ(hw.requests, from + 1); EQ(g_lost, 0); EQ(data(false), -EAGAIN); CHECK(g_awdl_rescue.held);
    answer(kind, kind); run(2200); answer(kind, kind); run(1300); CHECK(rests() && g_awdl_rescue.held);       /* two answers, with nothing between them */
    /* answered again: not before that has gone on for 2 s */
    g_no_answer = false; const uint64_t back = g_now; run(1800); CHECK(rests()); EQ(hw.requests, from + 1); run(800); CHECK(!rests() && g_now - back < 2700u); EQ(g_awdl_deaf.healed, healed + 1); CHECK(stays(3000)); EQ(data(false), 0); EQ(g_awdl_rescue.holds, holds); run(3000);
  }
  EQ(g_lost, 0); EQ(g_awdl_rescue.rejoins, 0); CHECK(logged("stall") >= 5);
}
static void case_deaf_joins(void) {        /* 8 s: the system joins again, at most twice in ten minutes, together with those for a silence */
  asking(8);
  for (unsigned round = 0; round < 3u; round++) {
    const unsigned join = links; next_own(); g_no_answer = true; g_lost = 0; const uint64_t t = g_now; run(7700); EQ(g_lost, 0); const unsigned from = hw.requests; run(1200);
    EQ(g_lost, 1); EQ(g_why, 4); CHECK(g_lost_at - t >= 7750 && g_lost_at - t <= 8800); EQ(g_awdl_rescue.rejoins, round + 1u); run(1600); EQ(links, join + 1);
    EQ(g_awdl_deaf.asked, 0); EQ(hw.requests, from); run(4000); EQ(hw.requests, from); CHECK(rests()); EQ(g_lost, 1);      /* a new join in which nobody has answered yet: none is given up, and no stays */
    g_no_answer = false; answer(TCP, 0); run(3000); CHECK(!rests());
    if (round == 1u) {                     /* twice: no stays for the rest of the ten minutes, so no third either */
      CHECK(g_awdl_rescue.held && !stays(5000)); EQ(logged("rejoined too often"), 1); g_no_answer = true; run(40000); EQ(g_lost, 1); g_no_answer = false; later(600000);
    }
    CHECK(!g_awdl_rescue.held && stays(3000)); run(5000);
  }
  /* a silence uses up the same two */
  later(700000); g_lost = 0; g_deaf = g_no_answer = true; run(9000); EQ(g_lost, 1); run(2000); g_no_answer = false; answer(TCP, 0); run(9000); CHECK(stays(3000));
  g_no_answer = true; run(9500); EQ(g_lost, 2); run(2000); g_no_answer = false; answer(TCP, 0); run(9000); CHECK(!stays(5000));
}
static void nothing_(int line, unsigned ms) { const uint32_t stalls = g_awdl_deaf.stalls; later(ms); g_line = line; if (g_awdl_deaf.stalls != stalls) FAIL("a stall"); EQ(g_lost, 0); g_no_answer = false; g_ask = TCP; g_who = 0; g_ask_ms = 200; g_ask_at = 0; answer(TCP, 0); run(6000); CHECK(!rests() && stays(3000)); }
#define nothing(ms) nothing_(__LINE__, ms)
static void case_deaf_not(void) {          /* what is none */
  asking(8);
  g_ask_ms = 0; g_no_answer = true; nothing(30000);                                         /* nobody asks */
  g_no_answer = true; g_ask = UDP; nothing(30000);                                          /* one that need not be answered */
  g_no_answer = true; g_ask = REPLY; nothing(30000);                                        /* an answer of ours */
  g_no_answer = true; g_who = 77; nothing(30000);                                           /* somebody who has never answered */
  g_no_answer = true; g_ask_ms = 100; run(400); g_ask_ms = 0; nothing(30000);                               /* some questions at once, then nothing */
  g_no_answer = true; g_ask_ms = 1900; g_ask_at = 0; run(2000); g_ask_ms = 0; nothing(30000);       /* two of them, and long enough */
  g_no_answer = true; g_ask_ms = 11000; nothing(60000);                                     /* one now and then */
  scan_waiting = g_no_answer = true; run(20000); scan_waiting = false; nothing(2000);       /* a scan: its time does not count */
  g_no_answer = true; run(2500); status.state = NW_STA_AUTH; run(5000); joined(); nothing(2500);         /* nor what was asked in another join */
  g_no_answer = true; run(2000); links++; nothing(2500);
  g_no_answer = true; run(2500); switched(false); run(20000); switched(true); run(1000); joined(); nothing(2500);
  stop_it(1); later(70000); g_no_answer = true; run(20000); EQ(g_awdl_deaf.stalls, 0); EQ(g_lost, 0); g_no_answer = false; run(3000); start_it(1); CHECK(stays(5000));      /* no stays for a minute: not our doing */
  /* thrown off meanwhile: the schedule goes on */
  g_no_answer = true; run(5000); CHECK(rests()); EQ(nw_awdl_diag_try(1, 0), 0); run(500); CHECK(!rests()); CHECK(stays(3000)); EQ(g_lost, 0);
}
static void case_deaf_away(void) {         /* the way home is not confirmed: no stay on channel 6, and the join still ends */
  for (unsigned how = 0; how < 2u; how++) {
    if (how == 0) asking(8);
    next_own(); g_lost = 0; g_no_answer = true; const uint32_t six = g_awdl_deaf.sixes, unsure = g_awdl_deaf.unsure; run(1800); next_own(); CHECK(until(away, 100));
    if (how == 0) hw.mute_stop = true; else hw.filter_rc = -5;
    CHECK(until(rests, 2000)); const unsigned from = hw.requests; run(3000); EQ(hw.requests, from); EQ(g_awdl_deaf.sixes, six); EQ(g_awdl_deaf.unsure, unsure + 1); EQ(g_awdl_deaf.stage, AWDL_DEAF_HELD);
    run(3500); EQ(g_lost, 1); hw.mute_stop = false; hw.filter_rc = 0; hw.scans = 0; hw.state = DRV_IDLE; g_no_answer = false; answer(TCP, 0); run(20000); CHECK(!rests()); later(700000); CHECK(stays(3000));
  }
  /* nothing of a stall lives on in the next join */
  g_no_answer = true; CHECK(until(rests, 5000)); const uint32_t six = g_awdl_deaf.sixes; status.state = NW_STA_AUTH; run(1000); g_no_answer = false; joined(); run(300); CHECK(!rests()); CHECK(stays(3000)); EQ(g_awdl_deaf.sixes, six);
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
#endif
#endif

int main(int argc, char **argv) {
  if (argc < 2) return 2;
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
  else if (!strcmp(argv[1], "ways")) case_ways();
  else if (!strcmp(argv[1], "rate")) case_rate();
  else if (!strcmp(argv[1], "filters")) case_filters();
  else if (!strcmp(argv[1], "deaf")) case_deaf();
  else if (!strcmp(argv[1], "deaf-joins")) case_deaf_joins();
  else if (!strcmp(argv[1], "deaf-not")) case_deaf_not();
  else if (!strcmp(argv[1], "deaf-away")) case_deaf_away();
#endif
#endif
#ifdef WUJI_BOARD
  else if (!strcmp(argv[1], "asked")) case_asked();
#endif
  else return 2;
  nw_awdl_bridge_shutdown();
  if (getenv("TRACE_OUT")) { FILE *o = fopen(getenv("TRACE_OUT"), "w"); CHECK(o); fwrite(g_trace, 1, g_trace_len, o); fclose(o); }      /* to compare two versions */
#ifdef WUJI_DIAG
  if (g_awdl_diag) { kfree(g_awdl_diag); g_awdl_diag = NULL; }
#endif
  if (g_live) FAIL("%d allocations left", g_live);
  printf("PASS: awdl bridge %s (%u checks)\n", argv[1], g_checks);
  return 0;
}
