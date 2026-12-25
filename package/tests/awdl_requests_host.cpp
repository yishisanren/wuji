// SPDX-License-Identifier: BSD-2-Clause-Patent
// The board's side of awdl0's schedule: WifiAwdlCore.h's request handler with WifiAwdlDiag.h's record around it, the way
// WifiAwdl.cpp dispatchAwdlRequest() joins them. scripts/check-awdl-bridge-host.py builds and runs it.
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include "WifiAwdlCore.h"
#include "WifiAwdlDiag.h"

static unsigned g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)
#define EQ(a, b) do { long long a_ = (long long)(a), b_ = (long long)(b); g_checks++; \
  if (a_ != b_) { fprintf(stderr, "FAIL line %d: %s is %lld, not %s = %lld\n", __LINE__, #a, a_, #b, b_); exit(1); } } while (0)

static int g_configured = -1;       // what the radio's side was last told; -1: nothing yet
static int configure(void *, int on, uint32_t, const uint8_t *) { g_configured = on; return 0; }
static void quiesce(void *) { if (g_configured == 1) g_configured = 0; }
static sheng_awdl_ops make() { sheng_awdl_ops o{}; o.configure = configure; o.sleep_quiesce = quiesce; return o; }
static const sheng_awdl_ops kOps = make();
static const sheng_awdl_errnos kErr = [] { sheng_awdl_errnos e{}; e.err_inval = EINVAL; e.err_opnotsupp = EOPNOTSUPP; return e; }();
static sheng_awdl_ioctl_state g_st;
static sheng_awdl_notes g_notes;
static uint64_t g_now = 1000;
static char g_line[128];
static int g_logged, g_did, g_rc;
static uint32_t g_unsure;

static void request(int type, const uint8_t *buf, uint32_t len, const char *who = "wifip2pd", int client = 1) {
  uint8_t copy[512] = {}; int32_t val = 0; uint32_t out = len;
  if (len) memcpy(copy, buf, len);
  const int row = sheng_awdl_note_row(type);
  CHECK(row >= 0);
  const sheng_awdl_counts before = sheng_awdl_counts_of(&g_st);
  g_did = sheng_awdl_note_did(row, val, len ? copy : nullptr, len);
  g_rc = sheng_awdl_handle_ioctl(&g_st, &kOps, &kErr, 1, type, &val, &out, len ? copy : nullptr, len);
  const sheng_awdl_counts after = sheng_awdl_counts_of(&g_st);
  g_logged = sheng_awdl_note_request(&g_notes, row, g_did, g_rc, client, sheng_awdl_who(who), &before, &after, g_now, g_line, sizeof g_line);
  if (g_logged) CHECK(strlen(g_line) <= 100);
  g_unsure = sheng_awdl_newly_unsure(&g_st);
}
static void word(int type, uint32_t len, uint32_t at, uint32_t v) { uint8_t b[64] = {}; memcpy(b + at, &v, 4); request(type, b, len); }
// a local service record, or one for a peer
static void service(char name, bool del, bool peer, bool flush = false) {
  uint8_t b[64] = {};
  const uint8_t tlv[] = {0x02, 14, 0, 6, 0, 's', 'e', 'c', (uint8_t)name, 12, 1, 2, 0, 0, 0, 'x', 0};
  if (peer) memcpy(b + 4, "\x02\xaa\xbb\xcc\xdd\x01", 6);
  b[10] = del; b[16] = flush ? 0 : sizeof tlv;
  if (!flush) memcpy(b + 20, tlv, sizeof tlv);
  request(120, b, 20 + (flush ? 0 : sizeof tlv));
}
// a record that looks for _airdrop._tcp or offers it, as wifip2pd writes them (scripts/check-wifi-awdl-host.py has the format);
// `last`: the last letter of the name, one that never goes on air when it is not 'p'
static void airdrop(bool look, bool del, char last = 'p') {
  const uint8_t name[] = {8, '_', 'a', 'i', 'r', 'd', 'r', 'o', (uint8_t)last, 0xc0, 0x0c, 0, 0x0c, 1};
  const uint8_t offer[] = {0x02, 23, 0, sizeof name, 0}, find[] = {0x01, 18, 0, 0, 0, 0, 0}, value[] = {3, 0, 0, 0, 1, 'x', 0};
  uint8_t b[64] = {}; uint32_t n = 20;
  auto put = [&](const uint8_t *p, size_t l) { memcpy(b + n, p, l); n += (uint32_t)l; };
  b[10] = del;
  if (look) { put(find, sizeof find); put(name, sizeof name); }
  else { put(offer, sizeof offer); put(name, sizeof name); put(value, sizeof value); }
  b[16] = (uint8_t)(n - 20); request(120, b, n);
}
// what the system has out from boot on, and nobody uses AWDL for: reverse, A, AAAA, the two of rapportd as PTR, SRV, TXT, and one without a value
static const struct { const char *name; uint8_t rr; bool passive; } kRecords[] = {
  {"\1b\3ip6\4arpa", 0x0c, true}, {"\4host\xc0\x11", 0x01, true}, {"\4host\xc0\x11", 0x1c, true}, {"\16_appsvcprepair\xc0\x0c", 0x0c, true}, {"\1i\16_AppSvcPrepair\xc0\x0c", 0x21, true},
  {"\1i\16_appsvcprepair\xc0\x0c", 0x10, true}, {"\32_applicationServicePairing\xc0\x0c", 0x0c, true}, {"\1i\32_applicationservicepairing\xc0\x0c", 0x21, true}, {"\1i\32_applicationservicepairing\xc0\x0c", 0x10, true},
  {"\10_airdrop\xc0\x0c", 0, true}, {"\10_airdrop\xc0\x0c", 0x0c, false}, {"\1i\10_airdrop\xc0\x0c", 0x21, false}, {"\1i\10_airplay\xc0\x0c", 0x10, false}, {"\7_rdlink\xc0\x0c", 0x0c, false}, {"\1i\7_rdlink\xc0\x0c", 0x21, false} };
static void record(unsigned i, bool del) {
  uint8_t b[96] = {}; const size_t n = strlen(kRecords[i].name), v = kRecords[i].rr ? 9 : 0; b[10] = del; b[16] = (uint8_t)(3 + 2 + n + 2 + 4 + 9);
  uint8_t *t = b + 20; t[0] = 2; t[1] = (uint8_t)(b[16] - 3); t[3] = (uint8_t)(n + 2); memcpy(t + 5, kRecords[i].name, n); t[5 + n] = kRecords[i].rr; t[6 + n] = 1; t[7 + n] = (uint8_t)v; memset(t + 11 + n, 'x', 8); request(120, b, 20u + b[16]);
}
static void traffic(const char *uid, bool on) {
  uint8_t b[184] = {}; const uint32_t n = (uint32_t)strlen(uid), v = on;
  memcpy(b + 12, &n, 4); memcpy(b + 16, uid, n); memcpy(b + 0xa8, &v, 4); request(164, b, sizeof b);
}
static void advert(bool clear) { uint8_t b[44] = {}; if (!clear) memcpy(b + 38, "\x02\xaa\xbb\xcc\xdd\x02", 6); request(229, b, sizeof b); }
static void fresh() {
  const uint8_t mac[6] = {2, 0, 0, 0, 0, 1};
  sheng_awdl_state_init(&g_st, mac); g_notes = {}; g_now = 1000; g_configured = -1;
}

static void notes() {
  fresh();
  EQ(sheng_awdl_who("wifip2pd"), 1); EQ(sheng_awdl_who("sharingd"), 3); EQ(sheng_awdl_who("Safari"), 0); EQ(sheng_awdl_who(""), 0);
  EQ(sheng_awdl_note_row(162), -1); EQ(sheng_awdl_note_row(1), -1);

  service('a', false, false); EQ(g_rc, 0); EQ(g_did, SHENG_AWDL_DID_ADD); EQ(g_st.active_service_count, 1); CHECK(g_logged);
  CHECK(!strcmp(g_line, "wifi-awdl: q1 120 add uc wifip2pd want 0>1 s0/0/0>0/0/1 t0/0>0/0 a0>0 u0>0 y0>0 m0>0"));
  EQ(g_configured, 1);
  service('b', false, true); EQ(g_did, SHENG_AWDL_DID_PEER); EQ(g_st.active_service_count, 1);
  service('a', true, false); EQ(g_did, SHENG_AWDL_DID_DEL); EQ(g_st.active_service_count, 0); CHECK(strstr(g_line, " 120 del ") && strstr(g_line, "want 1>0"));
  service('a', false, false); service('b', false, false); EQ(g_st.active_service_count, 2);
  airdrop(true, false); CHECK(strstr(g_line, " s0/0/2>1/0/2 ")); airdrop(false, false); CHECK(strstr(g_line, " s1/0/2>1/1/2 "));
  EQ(g_st.active_service_count, 4); airdrop(true, true); CHECK(strstr(g_line, " s1/1/2>0/1/2 "));
  airdrop(false, false, 'q'); CHECK(strstr(g_line, " s0/1/2>0/1/3 "));
  service('a', true, false, true); EQ(g_did, SHENG_AWDL_DID_CLEAR); EQ(g_st.active_service_count, 0);
  { uint8_t b[20] = {}; b[16] = 9; request(120, b, sizeof b); CHECK(g_rc && strstr(g_line, " 120 fail ")); }
  request(120, nullptr, 0); CHECK(g_rc);
  EQ(g_notes.n[SHENG_AWDL_Q_SVC][SHENG_AWDL_DID_ADD], 6); EQ(g_notes.n[SHENG_AWDL_Q_SVC][SHENG_AWDL_DID_PEER], 1);
  EQ(g_notes.n[SHENG_AWDL_Q_SVC][SHENG_AWDL_DID_DEL], 2); EQ(g_notes.n[SHENG_AWDL_Q_SVC][SHENG_AWDL_DID_CLEAR], 1); EQ(g_notes.n[SHENG_AWDL_Q_SVC][SHENG_AWDL_DID_FAIL], 2);

  traffic("com.apple.airdrop", true); EQ(g_did, SHENG_AWDL_DID_ADD); CHECK(strstr(g_line, " 164 add uc wifip2pd want 0>1 s0/0/0>0/0/0 t0/0>1/"));
  traffic("com.apple.airdrop", false); EQ(g_did, SHENG_AWDL_DID_DEL); CHECK(strstr(g_line, "want 1>0"));
  traffic("Fast AWDL Discovery", true); CHECK(strstr(g_line, "want 0>1 s0/0/0>0/0/0 t0/0>0/1 ")); traffic("Fast AWDL Discovery", false); CHECK(strstr(g_line, " t0/1>0/0 "));
  word(117, 12, 8, 1); EQ(g_did, SHENG_AWDL_DID_ADD); EQ(g_st.sync_requested, 1); CHECK(strstr(g_line, " y0>1 "));
  word(117, 12, 8, 0); EQ(g_did, SHENG_AWDL_DID_CLEAR); EQ(g_st.sync_requested, 0);
  word(217, 8, 4, 2); EQ(g_did, SHENG_AWDL_DID_DEL); EQ(g_st.oper_mode, 2); CHECK(strstr(g_line, " m0>2"));
  word(217, 8, 4, 0); EQ(g_did, SHENG_AWDL_DID_ADD); EQ(g_st.oper_mode, 0);
  word(395, 8, 4, 3); EQ(g_did, SHENG_AWDL_DID_ADD); EQ(g_st.userspace_service_count, 3); CHECK(strstr(g_line, " u0>3 "));
  word(395, 8, 4, 0); EQ(g_did, SHENG_AWDL_DID_CLEAR); EQ(g_st.userspace_service_count, 0);
  advert(false); EQ(g_did, SHENG_AWDL_DID_ADD); EQ(g_st.active_advertiser_count, 1); CHECK(strstr(g_line, " a0>1 "));
  advert(true); EQ(g_did, SHENG_AWDL_DID_CLEAR); EQ(g_st.active_advertiser_count, 0);
  word(19, 12, 8, 0); EQ(g_did, SHENG_AWDL_DID_DEL); EQ(g_st.power_on, 0); word(19, 12, 8, 1); EQ(g_did, SHENG_AWDL_DID_ADD); EQ(g_st.power_on, 1);

  // the longest line, the budget and what it holds back
  g_notes.seq = 99998; g_st.userspace_service_count = 99;
  for (char c = 'a'; c < 'k'; c++) service(c, false, false);
  g_notes.seq = 99998;
  uint8_t mode[8] = {}; request(217, mode, 8, "bluetoothd", 0); CHECK(g_logged && strstr(g_line, " io bluetoothd "));
  fresh();
  unsigned lines = 0;
  for (int i = 0; i < 500; i++) { word(217, 8, 4, i & 1 ? 2 : 0); lines += (unsigned)g_logged; }
  EQ(lines, SHENG_AWDL_NOTE_BURST); EQ(g_notes.req_budget.held, 500 - SHENG_AWDL_NOTE_BURST); EQ(g_notes.seq, 500);
  g_now += 3 * SHENG_AWDL_NOTE_MS; lines = 0;
  for (int i = 0; i < 10; i++) { word(217, 8, 4, 0); lines += (unsigned)g_logged; }
  EQ(lines, 3);

  char l[96];
  CHECK(sheng_awdl_note_interface(&g_notes, 1, sheng_awdl_who("configd"), g_now, l, sizeof l)); CHECK(!strcmp(l, "wifi-awdl: awdl0 up 1 by configd"));
  CHECK(sheng_awdl_note_interface(&g_notes, 0, sheng_awdl_who("ifconfig"), g_now, l, sizeof l)); CHECK(!strcmp(l, "wifi-awdl: awdl0 down 1 by ifconfig"));
  service('q', false, false);
  g_now += 250;
  char t[2048], small[40];
  const size_t n = sheng_awdl_notes_text(&g_notes, &g_st, g_now, t, sizeof t);
  EQ(strlen(t), n); CHECK(n < sizeof t / 2);
  CHECK(strstr(t, "awdl0 down up 1 down 1 by ifconfig 250 ms ago"));
  CHECK(strstr(t, "want 1 active 1 power 1 sleeping 0 airplay 0 services 0/0/1 traffic 0/0 adverts 0 user 0 sync 0 mode 0\n"));
  CHECK(strstr(t, "\n120 1/0/0/0/0 last by wifip2pd 250 ms ago\n") && strstr(t, "\n229 0/0/0/0/0 last by nobody 0 ms ago\n"));
  CHECK(!strstr(t, "sec") && !strstr(t, "02:") && !strstr(t, "aabb"));
  EQ(sheng_awdl_notes_text(&g_notes, &g_st, g_now, small, sizeof small), sizeof small - 1); EQ(strlen(small), sizeof small - 1);
}

// Whether the schedule ran before there was a table (WifiAwdlCore.h until then), with what is left out counted as absent.
static int ran_before(const sheng_awdl_ioctl_state &s, uint32_t out = 0) {
  auto on = [&](int row, uint32_t n) { return (out >> row & 1) ? 0u : n; };
  uint32_t kinds[SHENG_AWDL_KIND_N];
  if (!s.power_on || s.sleeping || s.oper_mode == SHENG_AWDL_OPER_MODE_SUSPENDED) return 0;
  sheng_awdl_svc_kinds(&g_st, kinds);
  if (!out) EQ(kinds[0] + kinds[1] + kinds[2] + kinds[3], s.active_service_count);
  const uint32_t services = on(2, kinds[0]) + on(3, kinds[1]) + on(4, kinds[2]);
  if (on(0, s.sync_requested) || on(1, s.explicit_awdl_active) || services || on(5, s.userspace_service_count)) return 1;
  if (s.infra_airplay_active) return 0;
  return on(6, s.peer_traffic_active - s.explicit_awdl_active) || on(7, s.active_advertiser_count);
}
// One request that turns row `row` of the table on or off.
static void source(int row, bool on) {
  switch (row) {
  case SHENG_AWDL_BY_SYNC: word(117, 12, 8, on); break;
  case SHENG_AWDL_BY_TRANSFER: traffic("com.apple.airdrop", on); break;
  case SHENG_AWDL_BY_LOOK: airdrop(true, !on); break;
  case SHENG_AWDL_BY_OFFER: airdrop(false, !on); break;
  case SHENG_AWDL_BY_OTHER: airdrop(false, !on, 'q'); break;
  case SHENG_AWDL_BY_COUNT: word(395, 8, 4, on); break;
  case SHENG_AWDL_BY_HINT: traffic("Fast AWDL Discovery", on); break;
  case SHENG_AWDL_BY_ADVERT: advert(!on); break;
  }
}

static void demand() {
  // every combination of power, sleep, mode, AirPlay and the eight sources: what ran before runs now, and nothing else does
  for (unsigned kinds = 0; kinds < 16; kinds++) {
    fresh(); if (kinds & 8) record(0, false);
    for (int k = 0; k < 3; k++) if (kinds >> k & 1) source(SHENG_AWDL_BY_LOOK + k, true);
    for (unsigned c = 0; c < 768; c++) {
      g_st.power_on = c & 1; g_st.sleeping = c >> 1 & 1; g_st.sync_requested = c >> 2 & 1; g_st.explicit_awdl_active = c >> 3 & 1;
      g_st.peer_traffic_active = (c >> 3 & 1) + (c >> 4 & 1); g_st.userspace_service_count = c >> 5 & 1;
      g_st.infra_airplay_active = c >> 6 & 1; g_st.active_advertiser_count = c >> 7 & 1; g_st.oper_mode = c >> 8;
      EQ(sheng_awdl_want_active(&g_st), ran_before(g_st));
    }
  }

  // each source by itself: starts it, is named once if unsure, and once left out neither keeps it on nor starts it again
  char l[128];
  uint32_t surely = 0;
  for (int i = 0; i < SHENG_AWDL_BY_N; i++) {
    fresh(); EQ(kShengAwdlUse[i].type, kShengAwdlNoteType[sheng_awdl_note_row(kShengAwdlUse[i].type)]);
    const bool sure = i == SHENG_AWDL_BY_SYNC || i == SHENG_AWDL_BY_TRANSFER;
    if (sure) surely |= 1u << i;
    source(i, true); EQ(g_rc, 0); EQ(sheng_awdl_in_use(&g_st), 1u << i); EQ(g_configured, 1); EQ(g_unsure, sure ? 0u : 1u << i);
    source(i, true); EQ(g_unsure, 0); source(i, false); EQ(g_configured, 0); EQ(sheng_awdl_in_use(&g_st), 0);
    source(i, true); EQ(g_configured, 1); EQ(g_unsure, 0);
    EQ(sheng_awdl_leave_out(&g_st, &kOps, 0xff & ~(1 << i)), 0); EQ(g_configured, 1);
    EQ(sheng_awdl_leave_out(&g_st, &kOps, 1 << i), 0); EQ(g_configured, 0);
    EQ(sheng_awdl_leave_out(&g_st, &kOps, 0x100), -1); EQ(sheng_awdl_leave_out(&g_st, &kOps, -1), -1); EQ(g_st.use_left_out, 1u << i);
    source(i, false); source(i, true); EQ(g_configured, 0);
    EQ(sheng_awdl_leave_out(&g_st, &kOps, 0), 0); EQ(g_configured, 1);
  }
  // while something sure keeps it on, an unsure one is not named; afterwards it is
  fresh(); source(SHENG_AWDL_BY_TRANSFER, true); source(SHENG_AWDL_BY_LOOK, true); EQ(g_unsure, 0);
  source(SHENG_AWDL_BY_TRANSFER, false); EQ(g_unsure, 1u << SHENG_AWDL_BY_LOOK);
  sheng_awdl_note_unsure(g_unsure, l, sizeof l); CHECK(!strcmp(l, "wifi-awdl: runs, maybe unused: 120 look"));
  sheng_awdl_note_unsure(0xffu & ~surely, l, sizeof l); CHECK(strlen(l) <= 100 && strstr(l, " 120 other 395 count 164 hint 229 advert"));
  char t[2048]; sheng_awdl_notes_text(&g_notes, &g_st, g_now, t, sizeof t);
  CHECK(strstr(t, "\nruns for 0x4 left out 0x0 of sync transfer look offer other count hint advert\n"));

  // each kind of record by itself, then with the others: only some start it, and those start it whatever else is out
  unsigned hit[2] = {}; const unsigned all = sizeof kRecords / sizeof *kRecords;
  for (unsigned i = 0; i < all; i++) {
    fresh(); record(i, false); EQ(g_rc, 0); EQ(g_st.active_service_count, 1); EQ(sheng_awdl_counts_of(&g_st).svc[3], kRecords[i].passive); EQ(!sheng_awdl_in_use(&g_st), kRecords[i].passive); EQ(g_configured, kRecords[i].passive ? -1 : 1);
    hit[kRecords[i].passive]++; record(i, true); EQ(g_st.active_service_count, 0); EQ(g_configured == 1, false);
  }
  fresh(); for (unsigned i = 0; i < all; i++) if (kRecords[i].passive) record(i, false);
  EQ(g_configured, -1); sheng_awdl_notes_text(&g_notes, &g_st, g_now, t, sizeof t); CHECK(strstr(t, "runs for 0x0 ") && strstr(t, "\nservices look/offer/other, passive 10; "));
  airdrop(true, false); EQ(g_configured, 1); EQ(sheng_awdl_in_use(&g_st), 1 << SHENG_AWDL_BY_LOOK); airdrop(true, true); EQ(g_configured, 0); printf("table 4: %u kinds of records run it, %u do not\n", hit[0], hit[1]);
  static sheng_awdl_nodes n; static sheng_awdl_node_event e[SHENG_AWDL_MAX_NODE_EVENTS];      // 27 devices around us stay in the table; when AWDL ends, none of them with the system
  for (uint8_t i = 0; i < 27; i++) { const uint8_t mac[6] = {2, 1, 2, 3, 4, i}; sheng_awdl_nodes_ppp_done(&n, mac); }
  sheng_awdl_nodes_clear(&n); EQ(sheng_awdl_nodes_take_events(&n, e, SHENG_AWDL_MAX_NODE_EVENTS), 54); for (unsigned i = 0; i < 54; i++) { EQ(e[i].mac[5], i % 27); EQ(e[i].kind, i < 27 ? SHENG_AWDL_NODE_PRESENT : SHENG_AWDL_NODE_ABSENT); }

  // nobody asks: the radio's side hears nothing at all, whatever else comes in
  fresh();
  word(217, 8, 4, 2); word(217, 8, 4, 0); word(19, 12, 8, 0); word(19, 12, 8, 1); word(117, 12, 8, 0); word(395, 8, 4, 0);
  service('a', false, true); service('a', true, false); service('a', true, false, true); advert(true);
  traffic("com.apple.airdrop", false); traffic("Media Playing", true);
  sheng_awdl_system_sleep(&g_st, &kOps); sheng_awdl_handle_wake(&g_st, &kOps); EQ(g_configured, -1);

  // any order: a removal before its addition, two additions and one removal, a clear in between, sleep and power at any time
  srand(128);
  for (int run = 0; run < 40; run++) {
    fresh();
    const uint32_t out = run & 1 ? (uint32_t)rand() & 0xffu : 0u;
    sheng_awdl_leave_out(&g_st, &kOps, (int)out);
    for (int step = 0; step < 250; step++) {
      const int r = rand() % 24;
      if (r < 18) source(r % SHENG_AWDL_BY_N, rand() % 5 > 1);
      else if (r == 18) service('a', true, false, true);
      else if (r == 19) traffic("Media Playing", rand() & 1);
      else if (r == 20) word(217, 8, 4, rand() & 1 ? 2 : 0);
      else if (r == 21) word(19, 12, 8, rand() & 1);
      else if (r == 22) sheng_awdl_system_sleep(&g_st, &kOps);
      else sheng_awdl_handle_wake(&g_st, &kOps);
      EQ(g_configured == 1, ran_before(g_st, out));
    }
  }
}

int main(int argc, char **argv) {
  const std::string which = argc > 1 ? argv[1] : "";
  if (which == "notes") notes();
  else if (which == "demand") demand();
  else return 2;
  printf("PASS: awdl requests %s (%u checks)\n", which.c_str(), g_checks);
}
