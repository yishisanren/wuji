// SPDX-License-Identifier: BSD-2-Clause-Patent
// Who asks awdl0 for what (boot-arg awdl=1): classes and counts for the log and kern.unixnu_awdl_diag, never an address, a service
// name or a payload. The part of WifiAwdl.cpp that scripts/check-awdl-bridge-host.py runs on the host.
#ifndef WIFI_AWDL_DIAG_H
#define WIFI_AWDL_DIAG_H

#include "WifiAwdlCore.h"

#define SHENG_AWDL_NOTE_BURST 60u       /* lines at once, then one more every SHENG_AWDL_NOTE_MS */
#define SHENG_AWDL_NOTE_MS    5000u

/* The sets that decide whether awdl0's schedule runs, and what each one did. */
enum { SHENG_AWDL_Q_POWER, SHENG_AWDL_Q_SYNC, SHENG_AWDL_Q_SVC, SHENG_AWDL_Q_TRAFFIC, SHENG_AWDL_Q_MODE, SHENG_AWDL_Q_ADVERT,
       SHENG_AWDL_Q_COUNT, SHENG_AWDL_Q_N };
enum { SHENG_AWDL_DID_ADD, SHENG_AWDL_DID_DEL, SHENG_AWDL_DID_CLEAR, SHENG_AWDL_DID_PEER, SHENG_AWDL_DID_FAIL, SHENG_AWDL_DID_N };

struct sheng_awdl_budget { uint32_t left, held; uint64_t refill_ms; };

/* svc: looked for, offered, other, passive (sheng_awdl_svc_kinds) */
struct sheng_awdl_counts { uint32_t svc[SHENG_AWDL_KIND_N], expl, opp, adv, user, sync, mode, want; };

struct sheng_awdl_notes {
  /* requests: under gAwdlLock */
  struct sheng_awdl_budget req_budget;
  uint32_t seq, n[SHENG_AWDL_Q_N][SHENG_AWDL_DID_N];
  uint64_t last_ms[SHENG_AWDL_Q_N];
  uint8_t last_who[SHENG_AWDL_Q_N];
  /* awdl0 up and down: the network family calls these one at a time */
  struct sheng_awdl_budget if_budget;
  uint32_t ups, downs;
  uint64_t if_ms;
  uint8_t if_who, if_up;
};

static const uint16_t kShengAwdlNoteType[SHENG_AWDL_Q_N] SHENG_AWDL_DC = {
  SHENG_A80211_POWER, SHENG_A80211_AWDL_SYNC_ENABLED, SHENG_A80211_AWDL_PEER_SVC_REQ, SHENG_A80211_AWDL_PEER_TRAFFIC,
  SHENG_A80211_AWDL_OPER_MODE, SHENG_A80211_AWDL_ADVERTISERS, SHENG_A80211_AWDL_UPDATE_SVC_COUNT };
static const char kShengAwdlWho[][12] SHENG_AWDL_DC = {
  "other", "wifip2pd", "airportd", "sharingd", "rapportd", "bluetoothd", "configd", "ifconfig", "kernel_task" };
static const char kShengAwdlDid[SHENG_AWDL_DID_N][6] SHENG_AWDL_DC = { "add", "del", "clear", "peer", "fail" };

static inline uint8_t sheng_awdl_who(const char *name) {
  for (uint8_t i = 1u; i < sizeof(kShengAwdlWho) / sizeof(kShengAwdlWho[0]); i++)
    if (strcmp(name, kShengAwdlWho[i]) == 0) return i;
  return 0u;
}

/* The row of a request type, or -1: it does not touch the schedule. */
static inline int sheng_awdl_note_row(int32_t type) {
  for (int i = 0; i < SHENG_AWDL_Q_N; i++) if (type == (int32_t)kShengAwdlNoteType[i]) return i;
  return -1;
}

/* What a set is about to do, read the way sheng_awdl_handle_ioctl() reads it. */
static inline SHENG_AWDL_NOINLINE int sheng_awdl_note_did(int row, int32_t val, const uint8_t *buf, uint32_t len) {
  uint32_t v = (uint32_t)val;
  switch (row) {
  case SHENG_AWDL_Q_POWER:
    if (buf && len >= 12u) memcpy(&v, buf + 8, 4);
    return v ? SHENG_AWDL_DID_ADD : SHENG_AWDL_DID_DEL;
  case SHENG_AWDL_Q_SYNC:
    if (buf && len >= 12u) memcpy(&v, buf + 8, 4);
    else if (buf && len >= 8u) memcpy(&v, buf + 4, 4);
    else if (buf && len >= 4u) memcpy(&v, buf, 4);
    return v ? SHENG_AWDL_DID_ADD : SHENG_AWDL_DID_CLEAR;      /* off also drops every traffic record and service */
  case SHENG_AWDL_Q_SVC:
    if (!buf || len < SHENG_AWDL_PEER_SVC_REQ_HDR_BYTES) return SHENG_AWDL_DID_FAIL;
    if (buf[10]) return buf[16] | buf[17] ? SHENG_AWDL_DID_DEL : SHENG_AWDL_DID_CLEAR;
    return sheng_awdl_is_zero_mac(buf + 4) ? SHENG_AWDL_DID_ADD : SHENG_AWDL_DID_PEER;
  case SHENG_AWDL_Q_TRAFFIC:
    if (!buf || len < SHENG_AWDL_PEER_TRAFFIC_ACTIVE_OFF + 4u) return SHENG_AWDL_DID_FAIL;
    memcpy(&v, buf + SHENG_AWDL_PEER_TRAFFIC_ACTIVE_OFF, 4);
    return v ? SHENG_AWDL_DID_ADD : SHENG_AWDL_DID_DEL;
  case SHENG_AWDL_Q_ADVERT:
    if (!buf || len != SHENG_AWDL_ADVERTISER_BYTES) return SHENG_AWDL_DID_FAIL;
    return sheng_awdl_is_zero_mac(buf + 38) ? SHENG_AWDL_DID_CLEAR : SHENG_AWDL_DID_ADD;
  default:                                                      /* a mode or a count: the counts tell */
    if (buf && len >= 8u) memcpy(&v, buf + 4, 4);
    else if (buf && len >= 4u) memcpy(&v, buf, 4);
    if (row == SHENG_AWDL_Q_MODE) return v == SHENG_AWDL_OPER_MODE_SUSPENDED ? SHENG_AWDL_DID_DEL : SHENG_AWDL_DID_ADD;
    return v ? SHENG_AWDL_DID_ADD : SHENG_AWDL_DID_CLEAR;
  }
}

static inline struct sheng_awdl_counts sheng_awdl_counts_of(struct sheng_awdl_ioctl_state *st) {
  struct sheng_awdl_counts c = { {}, st->explicit_awdl_active, st->peer_traffic_active,
                                 st->active_advertiser_count, st->userspace_service_count, st->sync_requested, st->oper_mode,
                                 (uint32_t)sheng_awdl_want_active(st) };
  sheng_awdl_svc_kinds(st, c.svc);
  return c;
}

/* A burst, then one now and then; the ones held back are counted. */
static inline int sheng_awdl_may_note(struct sheng_awdl_budget *b, uint64_t now_ms) {
  if (b->refill_ms == 0u) { b->refill_ms = now_ms ? now_ms : 1u; b->left = SHENG_AWDL_NOTE_BURST; }
  const uint64_t more = now_ms > b->refill_ms ? (now_ms - b->refill_ms) / SHENG_AWDL_NOTE_MS : 0u;
  if (more) {
    b->left = more >= SHENG_AWDL_NOTE_BURST - b->left ? SHENG_AWDL_NOTE_BURST : b->left + (uint32_t)more;
    b->refill_ms += more * SHENG_AWDL_NOTE_MS;
  }
  if (b->left == 0u) { b->held++; return 0; }
  b->left--;
  return 1;
}

/* Counts one request; the line for it (up to 100 characters, what the module's log keeps) in `line`, or 0. */
static inline SHENG_AWDL_NOINLINE int sheng_awdl_note_request(struct sheng_awdl_notes *t, int row, int did, int rc, int by_client,
                                                              uint8_t who, const struct sheng_awdl_counts *a,
                                                              const struct sheng_awdl_counts *b, uint64_t now_ms,
                                                              char *line, size_t cap) {
  if (rc) did = SHENG_AWDL_DID_FAIL;
  t->n[row][did]++;
  t->last_ms[row] = now_ms;
  t->last_who[row] = who;
  t->seq++;
  if (!sheng_awdl_may_note(&t->req_budget, now_ms)) return 0;
  snprintf(line, cap, "wifi-awdl: q%u %u %s %s %s want %u>%u s%u/%u/%u>%u/%u/%u t%u/%u>%u/%u a%u>%u u%u>%u y%u>%u m%u>%u",
           t->seq, (unsigned)kShengAwdlNoteType[row], kShengAwdlDid[did], by_client ? "uc" : "io", kShengAwdlWho[who],
           a->want, b->want, a->svc[0], a->svc[1], a->svc[2], b->svc[0], b->svc[1], b->svc[2], a->expl, a->opp, b->expl, b->opp,
           a->adv, b->adv, a->user, b->user, a->sync, b->sync, a->mode, b->mode);
  return 1;
}

/* The line for rows sheng_awdl_newly_unsure() gave: at most one per row and boot. */
static inline SHENG_AWDL_NOINLINE void sheng_awdl_note_unsure(uint32_t rows, char *line, size_t cap) {
  int o = snprintf(line, cap, "wifi-awdl: runs, maybe unused:");
  for (int i = 0; i < SHENG_AWDL_BY_N; i++) {
    if ((rows & (1u << i)) && o > 0 && (size_t)o < cap)
      o += snprintf(line + o, cap - (size_t)o, " %u %s", (unsigned)kShengAwdlUse[i].type, kShengAwdlUse[i].name);
  }
}

static inline SHENG_AWDL_NOINLINE int sheng_awdl_note_interface(struct sheng_awdl_notes *t, int up, uint8_t who, uint64_t now_ms,
                                                                char *line, size_t cap) {
  if (up) t->ups++; else t->downs++;
  t->if_up = up != 0;
  t->if_who = who;
  t->if_ms = now_ms;
  if (!sheng_awdl_may_note(&t->if_budget, now_ms)) return 0;
  snprintf(line, cap, "wifi-awdl: awdl0 %s %u by %s", up ? "up" : "down", up ? t->ups : t->downs, kShengAwdlWho[who]);
  return 1;
}

/* The board's half of kern.unixnu_awdl_diag. */
static inline SHENG_AWDL_NOINLINE size_t sheng_awdl_notes_text(const struct sheng_awdl_notes *t, struct sheng_awdl_ioctl_state *st,
                                                               uint64_t now_ms, char *out, size_t cap) {
  const struct sheng_awdl_counts c = sheng_awdl_counts_of(st);
  size_t o = 0u;
#define SHENG_AWDL_OUT(...) do { if (o < cap) { int w_ = snprintf(out + o, cap - o, __VA_ARGS__); if (w_ > 0) o += (size_t)w_; } } while (0)
  SHENG_AWDL_OUT("awdl0 %s up %u down %u by %s %llu ms ago, held %u\n", t->if_up ? "up" : "down", t->ups, t->downs,
                 kShengAwdlWho[t->if_who], (unsigned long long)(t->if_ms ? now_ms - t->if_ms : 0u), t->if_budget.held);
  SHENG_AWDL_OUT("want %u active %u power %u sleeping %u airplay %u services %u/%u/%u traffic %u/%u adverts %u user %u sync %u mode %u\n",
                 c.want, st->sync_enabled, st->power_on, st->sleeping, (unsigned)st->infra_airplay_active, c.svc[0], c.svc[1],
                 c.svc[2], c.expl, c.opp, c.adv, c.user, c.sync, c.mode);
  SHENG_AWDL_OUT("runs for 0x%x left out 0x%x of", sheng_awdl_in_use(st), st->use_left_out);
  for (int i = 0; i < SHENG_AWDL_BY_N; i++) SHENG_AWDL_OUT(" %s", kShengAwdlUse[i].name);
  SHENG_AWDL_OUT("\nservices look/offer/other, passive %u; requests %u, lines held %u; type add/del/clear/peer/fail\n", c.svc[3], t->seq, t->req_budget.held);
  for (int i = 0; i < SHENG_AWDL_Q_N; i++)
    SHENG_AWDL_OUT("%u %u/%u/%u/%u/%u last by %s %llu ms ago\n", (unsigned)kShengAwdlNoteType[i], t->n[i][0], t->n[i][1], t->n[i][2],
                   t->n[i][3], t->n[i][4], t->last_ms[i] ? kShengAwdlWho[t->last_who[i]] : "nobody",
                   (unsigned long long)(t->last_ms[i] ? now_ms - t->last_ms[i] : 0u));
#undef SHENG_AWDL_OUT
  return o < cap ? o : cap - 1u;
}

#endif /* WIFI_AWDL_DIAG_H */
