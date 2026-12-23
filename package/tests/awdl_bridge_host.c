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
static bool g_beacons, g_data;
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
    if (!radio_away()) deliver(0, b, sizeof(b), status.freq_mhz);
  }
  if (g_data && g_now >= g_data_at) { g_data_at = g_now + g_data_ms; if (!radio_away()) nw_wifi_stats.frames += g_data_n; }
}
static void worker(void) {
  nw_awdl_bridge_drain_scan_events();
  if (g_roc.state != NW_ROC_IDLE) (void)nw_roc_tick(&g_roc, g_now);
  nw_awdl_bridge_step();
}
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
    if (i % 60 == 0) hw.filter_rc = -5; else hw.filter_rc = 0;
    run(17);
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
  run(60000);
  char t[64];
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
  boot(); nw_wifi_awdl_set_events(&kEvents);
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

static void case_text(void) {
  static char t[24 * 1024], small[100];
  boot(); nw_wifi_awdl_set_events(&kEvents); EQ(logged("diag on, wuji-src "), 1);
  g_beacons = g_data = true; hw.ready_ms = 40;
  for (int i = 0; i < 6; i++) { nw_wifi_awdl_configure(1, 1, kMac); for (int j = 0; j < 40; j++) send((unsigned)j % 6u, j & 1 ? 3 : 0, NULL); run(15000); nw_wifi_awdl_configure(0, 0, kMac); run(200); }
  g_data = g_beacons = false; run(30000);
  struct awdl_diag *d = g_awdl_diag;                              /* the longest numbers a day can make */
  g_now += 80000000u; d->line = 99000;
  for (unsigned g = 0; g <= AWDL_DIAG_GENS; g++) for (unsigned s = 0; s < AWDL_SRC_N; s++) for (unsigned w = 0; w < AWDL_WHY_N; w++) d->gen[g].in[s][w] = 90000;
  nw_wifi_awdl_configure(1, 1, kMac); run(120000);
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
#endif

int main(int argc, char **argv) {
  if (argc < 2) return 2;
  if (!strcmp(argv[1], "trace")) case_trace(argv[2]);
#ifdef WUJI_DIAG
  else if (!strcmp(argv[1], "off")) case_off();
  else if (!strcmp(argv[1], "gates")) case_gates();
  else if (!strcmp(argv[1], "rocs")) case_rocs();
  else if (!strcmp(argv[1], "runtimes")) case_runtimes();
  else if (!strcmp(argv[1], "stall")) case_stall();
  else if (!strcmp(argv[1], "text")) case_text();
#endif
  else return 2;
  nw_awdl_bridge_shutdown();
#ifdef WUJI_DIAG
  if (g_awdl_diag) { kfree(g_awdl_diag); g_awdl_diag = NULL; }
#endif
  if (g_live) FAIL("%d allocations left", g_live);
  printf("PASS: awdl bridge %s (%u checks)\n", argv[1], g_checks);
  return 0;
}
