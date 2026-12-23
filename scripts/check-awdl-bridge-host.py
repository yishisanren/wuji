#!/usr/bin/env python3
"""Host ASan/UBSan tests of the AWDL scheduler as patches/Ath12kWifi leaves it, and of the record of who asked for it.

The bridge (the component's src/nw_awdl_bridge.c) runs over a small firmware and cfg80211 (package/tests/awdl_bridge_world.h). Besides
the cases: the calls to the hardware of one long scenario, and what the bridge was told each time it asked how busy en0 is, are the same,
byte for byte, with the diagnostics and without them; without awdl=1 all of it is as without our patches, down to the bytes of a command; and each change of the sources in BROKEN must make its case fail.

    ATH12K_WIFI_DIR=<Ath12kWifi checkout, its deps present> python3 scripts/check-awdl-bridge-host.py [--quick]

--quick leaves the changed sources out. The driver's own part (scan requests and events, the receive filter) is tested when the checkout has
been prepared and patched (out/ath12k-src); ATH12K_SRC_DIR names another place for it. Everything goes to out/awdl-bridge-host."""
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WIFI = Path(os.environ.get('ATH12K_WIFI_DIR') or ROOT / 'drivers/Ath12kWifi').resolve()
ATH12K = Path(os.environ.get('ATH12K_SRC_DIR') or WIFI / 'out/ath12k-src')
OUT = ROOT / 'out/awdl-bridge-host'
TESTS = ROOT / 'package/tests'
SAN = ['-g', '-O1', '-fsanitize=address,undefined', '-fno-sanitize-recover=all', '-fno-omit-frame-pointer']
C = ['clang', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function', '-Wno-unused-parameter', '-Wno-unused-but-set-global', '-Wno-unknown-warning-option', *SAN]
CXX = ['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', *SAN]

DIAG, BRIDGE, BOARD, CORE, ASKED = 'src/nw_awdl_diag.h', 'src/nw_awdl_bridge.c', 'package/WifiAwdlDiag.h', 'package/WifiAwdlCore.h', 'package/WifiAwdl.cpp'
LOOK = '  nw_wifi_status_get(&link);\n'
# file, text (once in it), what it becomes, the case that must notice
BROKEN = [
    (BRIDGE, '  if (ev) awdl_diag_on();', '  awdl_diag_on();', 'off'),
    (BRIDGE, '  awdl_apply_config_if_needed();\n  awdl_settle_stop();\n', '  awdl_apply_config_if_needed(); awdl_diag_on();\n  awdl_settle_stop();\n', 'off'),
    (DIAG, '  return nw_awdl_is_action_frame(frame, len);', '  return awdl_diag_why(frame, len) == AWDL_WHY_OK;', 'off'),
    (DIAG, '  if (f[1] & 0x40u) return AWDL_WHY_PROT;\n', '', 'gates'),
    (DIAG, '  if (n > NW_AWDL_MAX_FRAME_LEN) return AWDL_WHY_LONG;\n', '', 'gates'),
    (DIAG, 'in[src][awdl_diag_why(frame, len)]++', 'in[0][awdl_diag_why(frame, len)]++', 'gates'),
    (DIAG, 'bad_fcs ? AWDL_WHY_FCS : AWDL_WHY_DECAP', 'bad_shape ? AWDL_WHY_DECAP : AWDL_WHY_FCS', 'gates'),
    (BRIDGE, '  awdl_diag_ended(reason);\n', '', 'rocs'),
    (BRIDGE, '  awdl_diag_filter(mode, rc);\n', '', 'rocs'),
    (BRIDGE, '    awdl_diag_refused(rc, g_awdl_radio.roc_n != sent);\n', '', 'rocs'),
    (BRIDGE, 'awdl_diag_refused(rc, g_awdl_radio.roc_n != sent)', 'awdl_diag_refused(rc, false)', 'timeout'),
    (BRIDGE, 'awdl_diag_begin(desc->freq_mhz, rt->last_home_freq_mhz, dwell, ', 'awdl_diag_begin(desc->freq_mhz, 0u, dwell, ', 'rocs'),
    (DIAG, '    if (!waits) d->late++;\n', '', 'rocs'),
    (DIAG, 'r->fw = waits ? 1u : 2u;', 'r->fw = 1u;', 'rocs'),
    (DIAG, 'd->open && r->end == NW_ROC_END_NONE && r->fw == 0u;', 'd->open && r->fw == 0u;', 'timeout'),
    (DIAG, 'const bool ours = scan_id ? scan_id == d->id : ', 'const bool ours = scan_id ? true : ', 'timeout'),
    (DIAG, ' : !g_awdl_radio.there && !g_awdl_radio.ended;', ' : true;', 'timeout'),
    (DIAG, ' : !g_awdl_radio.there && !g_awdl_radio.ended;', ' : false;', 'noid'),
    (DIAG, '  d->rocs--;\n', '', 'rocs'),
    (DIAG, 'd->left_ms && r->beacon == AWDL_DIAG_NEVER)', 'd->left_ms)', 'rocs'),
    (DIAG, 'd->left_ms && r->data == AWDL_DIAG_NEVER)', 'd->left_ms)', 'rocs'),
    (DIAG, 'r->dwell = awdl_diag_ms(d->ready_ms, now);', 'r->dwell = awdl_diag_ms(d->ready_ms, now + 1u);', 'rocs'),
    (DIAG, '    if (d->open && d->ready_ms) awdl_diag_left_locked(d, r, now);\n', '', 'ways'),
    (DIAG, '  if (d->left_ms) return;\n', '', 'ways'),
    (DIAG, ' r->told = awdl_diag_ms(d->left_ms, now);', '', 'ways'),
    (DIAG, '  d->cur = g;\n', '', 'runtimes'),
    (DIAG, '  memset(g, 0, sizeof(*g));\n', '', 'runtimes'),
    (DIAG, '  lx_shared_spin_lock(&g_awdl_lock);\n  d->cur = &d->gen[AWDL_DIAG_GENS];\n  lx_shared_spin_unlock(&g_awdl_lock);\n', '', 'runtimes'),
    (DIAG, '  awdl_diag_ring(ring);\n  g->ran_ms', '  g->ran_ms', 'runtimes'),
    (DIAG, 'if (p->sync_rx_seq != sync_before)', 'if (p->sync_rx_seq == sync_before)', 'runtimes'),
    (DIAG, '  if (*left == 0u) return false;\n  --*left;\n', '', 'runtimes'),
    (DIAG, 'd->stall_shots > 1u ||', 'd->stall_shots > 100u ||', 'stall'),
    (DIAG, 'tx - d->tx_then < 10u', 'tx - d->tx_then < 9u', 'stall'),
    (DIAG, 'd->beacons >= 20u && quiet >= 3000u', 'd->beacons >= 20u && quiet >= 9000u', 'stall'),
    (DIAG, '  if (!d->connected) {', '  if (0) {', 'stall'),
    (DIAG, '#define AWDL_DIAG_LINE_MS   10000u', '#define AWDL_DIAG_LINE_MS   1000u', 'stall'),
    # a look that moves the window of en0's traffic: seen without a runtime, and in what the bridge is told while there is one
    (DIAG, LOOK, LOOK + '  { struct nw_sta_coex_state asked; nw_mainline_p2p_coex_get(&asked); }\n', 'stall'),
    (DIAG, LOOK, LOOK + '  if (ring) { struct nw_sta_coex_state asked; nw_mainline_p2p_coex_get(&asked); }\n', 'trace'),
    (DIAG, 'if (n > 76u) { n = 76u;', 'if (n > 96u) { n = 96u;', 'text'),
    (DIAG, '    if (r->seq != d->rocs - i + 1u) continue;', '    if (r->seq) continue;', 'text'),
    # a stop is a stop
    (BRIDGE, '  if (awdl_holds() || awdl_radio_away()) return -EBUSY;\n', '  if (awdl_holds()) return -EBUSY;\n', 'late'),
    (BRIDGE, '  if (!cfg.enable || was_quiesced || was_stopped) {', '  if (!cfg.enable || was_quiesced) {', 'quick'),
    (BRIDGE, '  cfg.enable = cfg.enable && !g_awdl_admin_down;\n', '', 'stop'),
    (BRIDGE, '    g_awdl_rt->tx_head = g_awdl_rt->tx_tail = g_awdl_rt->tx_count = 0;\n', '', 'stop'),
    (BRIDGE, '    g_awdl_rt->proto.enabled = false;\n', '', 'stop'),
    (BRIDGE, '  if (!enable) drop_early = awdl_stop_locked();\n', '', 'quick'),
    (BRIDGE, 'g_awdl_cfg.enable && !g_awdl_admin_down && !g_awdl_cfg.sleep_quiesced', 'g_awdl_cfg.enable && !g_awdl_cfg.sleep_quiesced', 'down-first'),
    (BRIDGE, '    if (up) g_awdl_cfg.dirty = true;\n', '    if (up) {}\n', 'down-first'),
    (BRIDGE, '  if (rt->rx_filter_mode != 0) awdl_owe_filter();\n', '', 'power'),
    # nobody but en0's own filter pays for it, however the next start goes
    (BRIDGE, 'static void awdl_restore_filter(void) {\n', 'static void awdl_restore_filter(void) {\n  if (g_awdl_rt && g_awdl_rt->rx_filter_mode >= 0) g_awdl_radio.filter_owed = false;\n', 'owed'),
    (BRIDGE, '  if (g_awdl_radio.filter_owed) return;                                   /* en0', '  /* en0', 'heals'),
    (BRIDGE, '  if (!fn) return;  ', '  if (!fn) { rt->rx_filter_mode = mode; return; }  ', 'gone'),
    (BRIDGE, '    if (g_awdl_radio.stop_ms && maximum > NW_AWDL_STOP_POLL_MS) maximum = NW_AWDL_STOP_POLL_MS;\n', '', 'whose'),
    (BRIDGE, '  awdl_stop_done("the stay");\n', '', 'late'),
    (BRIDGE, '  if (over && type == AWDL_FW_DEQUEUED) nw_awdl_scan_event_hook(0u, 0, 1, 1);', '', 'late'),
    (BRIDGE, '    g_awdl_radio.roc_until_ms = g_awdl_radio.roc_ms + dwell_ms + NW_AWDL_ROC_END_MS;\n', '', 'late'),
    # nothing goes out after it: the last look, the mark on the runtime, and one made while nobody could mark it
    (BRIDGE, '  if (g_awdl_rt && !g_awdl_rt->stopping && !awdl_holds()) {\n    id', '  if (g_awdl_rt && !awdl_holds()) {\n    id', 'midway'),
    (BRIDGE, '  if (g_awdl_rt && !g_awdl_rt->stopping && !awdl_holds()) {\n    id', '  if (g_awdl_rt && !g_awdl_rt->stopping) {\n    id', 'gate'),
    (BRIDGE, '  if (awdl_holds() || awdl_radio_away()) return -EBUSY;\n', '  if (awdl_radio_away()) return -EBUSY;\n', 'gate'),
    (BRIDGE, '    g_awdl_rt->stopping = true;\n', '', 'midway'),
    (BRIDGE, '    rt->stopping = g_awdl_admin_down || !g_awdl_cfg.enable;', '    rt->stopping = false;', 'midway'),
    (BRIDGE, '  if (rt->stopping) {             /* told', '  if (0) {             /* told', 'midway'),
    (BRIDGE, '  if (!rt || rt->stopping || !rt->proto.enabled) {\n    if', '  if (!rt || !rt->proto.enabled) {\n    if', 'marked'),
    (BRIDGE, '  if (!rt || rt->stopping || !rt->proto.enabled) {\n    lx', '  if (!rt || !rt->proto.enabled) {\n    lx', 'marked'),
    # whose end it is
    (BRIDGE, ' && vdev_id == g_awdl_radio.roc_vdev, over', ', over', 'whose'),
    (BRIDGE, '    if (!g_awdl_radio.roc_there) { g_awdl', '    { g_awdl', 'match'),
    (BRIDGE, '    if (g_awdl_radio.roc_there) g_awdl_radio.both++;\n    else if (', '    g_awdl_radio.both++;\n    if (!g_awdl_radio.roc_there && ', 'match'),
    (BRIDGE, ' g_awdl_radio.roc_there = g_awdl_radio.roc_back = false;\n', ' g_awdl_radio.roc_back = false;\n', 'match'),
    (BRIDGE, ' g_awdl_radio.roc_there = g_awdl_radio.roc_back = false;\n', ' g_awdl_radio.roc_there = false;\n', 'match'),
    (BRIDGE, '  g_awdl_radio.roc_back = !g_awdl_radio.roc_there;\n', '', 'match'),
    (BRIDGE, '    else if (g_awdl_radio.roc_back) g_awdl_radio.early++;\n', '    else g_awdl_radio.early++;\n', 'match'),
    (BRIDGE, '  g_awdl_radio.roc_until_ms = 0u;\n  lx_shared', '  g_awdl_radio.roc_id = 0u; g_awdl_radio.roc_until_ms = 0u;\n  lx_shared', 'whose'),
    (BRIDGE, "id = NW_AWDL_SCAN_ID + 1u + g_awdl_radio.roc_n++ % 0xfffu;", "id = NW_AWDL_SCAN_ID + 1u;", 'whose'),
    (BRIDGE, 'over = last && end;', 'over = end;', 'whose'),
    (BRIDGE, '    if (g_awdl_radio.roc_id) g_awdl_radio.roc_lost = true;\n', '', 'lost'),
    (BRIDGE, '    if (g_awdl_radio.roc_id) g_awdl_radio.roc_lost = true;\n', '    g_awdl_radio.roc_lost = g_awdl_radio.roc_id != 0u;\n', 'lost'),
    (BRIDGE, '  if (last && type == AWDL_FW_FOREIGN) {\n', '  if (last) {\n', 'whose'),
    (BRIDGE, '    g_awdl_radio.roc_lost = false;\n    if', '    if', 'lost'),
    (BRIDGE, 'g_awdl_radio.roc_id || g_awdl_radio.roc_lost;', 'g_awdl_radio.roc_id;', 'lost'),
    (BRIDGE, '  if (!scan_id) {\n    if (!g_awdl_radio.noid++)', '  if (!scan_id && !g_awdl_radio.roc_id) {\n    if (!g_awdl_radio.noid++)', 'noid'),
    # the filter's own way back
    (BRIDGE, '  awdl_restore_filter();\n  if (!g_awdl_radio.stop_ms) return;\n', '  if (!g_awdl_radio.stop_ms) return;\n  awdl_restore_filter();\n', 'filter'),
    (BRIDGE, '  g_awdl_radio.retry_wait_ms *= 2u;\n', '', 'filter'),
    (BRIDGE, '  if (g_awdl_radio.retry_wait_ms > NW_AWDL_FILTER_RETRY_MAX_MS) g_awdl_radio.retry_wait_ms = NW_AWDL_FILTER_RETRY_MAX_MS;\n', '', 'filter'),
    (BRIDGE, '      if (left < maximum) maximum = (unsigned)left;\n', '', 'filter'),
    # nor is it lost when a stay ends as it should
    (BRIDGE, '    if (!mode) awdl_owe_filter();\n', '', 'restore'),
    (BRIDGE, '    if (g_awdl_rt) g_awdl_rt->rx_filter_mode = 0;\n', '', 'restore'),
    # no frame is taken while no stay goes out, and none stays for ever
    (BRIDGE, '  if (awdl_holds() && awdl_wanted_locked()) {  ', '  if (0) {  ', 'held'),
    (BRIDGE, '  if (awdl_holds() && awdl_wanted_locked()) {\n', '  if (0) {\n', 'held'),
    (BRIDGE, '  if (awdl_holds() && awdl_wanted_locked()) {  ', '  if (awdl_holds()) {  ', 'held'),
    (BRIDGE, '  if (awdl_holds() && awdl_wanted_locked()) {\n', '  if (awdl_holds()) {\n', 'held'),
    # and whoever asked for it hears so
    (ASKED, '    case -11: return EAGAIN; ', '    case -11: return 0; ', 'asked'),
    (ASKED, '    case -100: return ENETDOWN; ', '    case -100: return 0; ', 'asked'),
    (ASKED, '    default: return ENOBUFS;\n', '    default: return 0;\n', 'asked'),
    (CORE, '16u + (size_t)data_len);\n        if (rc == 0 && ', '16u + (size_t)data_len);\n        if (', 'asked'),
    (CORE, '    case SHENG_A80211_AWDL_OOB_AUTO_REQ: {\n      const int rc = sheng_awdl_try_tx_oob_payload(st, ops, buf, len);\n      if (rc == 0 && ', '    case SHENG_A80211_AWDL_OOB_AUTO_REQ: {\n      const int rc = sheng_awdl_try_tx_oob_payload(st, ops, buf, len);\n      if (', 'asked'),
    (BRIDGE, 'static bool awdl_holds(void) { return g_awdl_rescue.held || g_awdl_radio.filter_owed; }', 'static bool awdl_holds(void) { return g_awdl_rescue.held; }', 'held'),
    (BRIDGE, '(is_uc || holds) && now_ms', 'is_uc && now_ms', 'held'),
    (BRIDGE, 'if (stale && (holds || target_freq == 0u ||', 'if (stale && (target_freq == 0u ||', 'held'),
    (BRIDGE, '  while (holds && rt->af_tx_count', '  while (0 && rt->af_tx_count', 'held'),
    (BRIDGE, '      g_awdl_radio.expired++;\n      continue;', '      continue;', 'held'),
    # nothing is written while en0 is down, from neither side
    (BRIDGE, 'if (rt->rx_filter_mode == mode || !awdl_filter_writable()) return;', 'if (rt->rx_filter_mode == mode) return;', 'restore'),
    (BRIDGE, 'if (!g_awdl_radio.filter_owed || !awdl_filter_writable()) return;', 'if (!g_awdl_radio.filter_owed) return;', 'power'),
    (BRIDGE, '    if (g_awdl_radio.filter_owed && awdl_filter_writable()) {\n', '    if (g_awdl_radio.filter_owed) {\n', 'power'),
    # power-off
    (BRIDGE, '    g_awdl_radio.roc_id = 0u; g_awdl_radio.roc_lost = false; g_awdl_radio.roc_until_ms = 0u;\n', '', 'power'),
    (BRIDGE, '  if (g_awdl_radio.cut_off || (!stay', '  if ((!stay', 'power'),
    (BRIDGE, '    if (owes && (rt || g_awdl_radio.stop_ms)) ', '    if (0) ', 'power'),
    (BRIDGE, ' || (rt && rt->rx_filter_mode != 0);', ';', 'power'),
    (BRIDGE, 'if (owes && (rt || g_awdl_radio.stop_ms))', 'if (owes)', 'power'),
    (BRIDGE, '    if (g_awdl_radio.stop_ms) g_awdl_radio.cut_off = true;\n', '', 'power'),
    (BRIDGE, '    g_awdl_radio.cut_off = false;\n', '', 'power'),
    (BRIDGE, '    g_awdl_radio.cut_off = false; g_awdl_radio.cut++;\n', '    g_awdl_radio.cut++;\n', 'power'),
    # en0 hears nothing: whose silence it is, what is done about it, and how often
    (BRIDGE, '    nw_awdl_bridge_preempt_roc(NW_ROC_END_CANCELLED);\n    awdl_owe_filter();\n', '    awdl_owe_filter();\n', 'heals'),
    (BRIDGE, '    awdl_owe_filter();\n    awdl_restore_filter();\n', '', 'rescue'),
    (BRIDGE, '    if (!d->stall_shots) awdl_diag_shoot(d, now, nw_wifi_tx_enqueued(), true); ', '    ', 'heals'),
    (BRIDGE, 'g_awdl_rescue.quiet_ms >= NW_AWDL_REJOIN_MS && ', '', 'heals'),
    (BRIDGE, ' && nw_mainline_link_dead(link)) {', ') {', 'rescue'),
    (BRIDGE, 'if (known && g_awdl_rescue.held && !g_awdl_rescue.rejoined && ', 'if (g_awdl_rescue.held && ', 'often'),
    (BRIDGE, '    if (last == 0u || now - last >= NW_AWDL_REJOIN_EVERY_MS) {', '    if (1) {', 'often'),
    (BRIDGE, ' && now - g_awdl_rescue.back_ms >= NW_AWDL_HEARD_MS) {', ') {', 'rescue'),
    (BRIDGE, 'g_awdl_rescue.back_ms == 0u || g_awdl_rescue.quiet_ms >= NW_AWDL_QUIET_MS / 2u', 'g_awdl_rescue.back_ms == 0u', 'heals'),
    (BRIDGE, 'now - before > 1000u ? 1000u : ', '', 'not-ours'),
    (BRIDGE, 'now - g_awdl_radio.roc_ms <= NW_AWDL_RECENT_MS;', 'true;', 'not-ours'),
    (BRIDGE, '++g_awdl_rescue.odd >= 8u', '++g_awdl_rescue.odd >= 800000u', 'not-ours'),
    (BRIDGE, '  if (state == 0 || link != g_awdl_rescue.link) {', '  if (state == 0) {', 'roams'),
    (BRIDGE, '  } else if (state > 0) {\n    g_awdl_rescue.quiet_ms', '  } else {\n    g_awdl_rescue.quiet_ms', 'roams'),
    (BRIDGE, '  const bool known = g_awdl_rescue.seen >= 20u;', '  const bool known = true;', 'roams'),
    (BRIDGE, '  if (state < 0) g_awdl_rescue.back_ms = 0u; ', '  ', 'roams'),
    # kern.unixnu_awdl_try: each thing on its own, and only for en0's channel
    (BRIDGE, 'own_seldom = (rt->tried & NW_AWDL_TRY_RATE) && ', 'own_seldom = ', 'rate'),
    (BRIDGE, 'NW_AWDL_TRY_RATE) && coex.connected && target_freq == coex.home_freq_mhz &&', 'NW_AWDL_TRY_RATE) && coex.connected &&', 'rate'),
    (BRIDGE, 'peer_count == 0u && !escalated && !discovery_boost && !has_pending_tx && !af_waits;', '!escalated && !discovery_boost && !has_pending_tx && !af_waits;', 'rate'),
    (BRIDGE, '!escalated && !discovery_boost && !has_pending_tx && !af_waits;', '!escalated && !has_pending_tx && !af_waits;', 'rate'),
    (BRIDGE, '!escalated && !discovery_boost && !has_pending_tx && !af_waits;', '!escalated && !discovery_boost && !af_waits;', 'rate'),
    (BRIDGE, '!escalated && !discovery_boost && !has_pending_tx && !af_waits;', '!escalated && !discovery_boost && !has_pending_tx;', 'rate'),
    (BRIDGE, '          if (own_seldom && req_dwell > NW_AWDL_MIN_ROC_DWELL) req_dwell = NW_AWDL_MIN_ROC_DWELL;\n', '', 'rate'),
    (BRIDGE, 'roc_n != sent && target_freq == coex.home_freq_mhz) rt', 'roc_n != sent) rt', 'rate'),
    (BRIDGE, 'if (g_awdl_radio.roc_n != sent && target_freq', 'if (rc == 0 && target_freq', 'rate'),
    (BRIDGE, 'if (g_awdl_radio.roc_n != sent && target_freq', 'if (target_freq', 'rate'),
    (BRIDGE, 'rt->last_own_roc_ms = g_awdl_radio.roc_ms;', 'rt->last_own_roc_ms = lx_now_ms();', 'rate'),
    (BRIDGE, 'rt->roc_try = desc->freq_mhz == rt->last_home_freq_mhz ? ', 'rt->roc_try = true ? ', 'filters'),
    (BRIDGE, ' ? rt->tried & NW_AWDL_TRY_NO_FILTER : 0;', ' ? g_awdl_try & NW_AWDL_TRY_NO_FILTER : 0;', 'filters'),
    (BRIDGE, ', dwell, rt->tried);', ', dwell, g_awdl_try);', 'filters'),
    (BRIDGE, '      if (!(rt->roc_try & NW_AWDL_TRY_NO_FILTER)) rt->rx_filter_mode = -1;', '      rt->rx_filter_mode = -1;', 'filters'),
    (BRIDGE, '|| (rt->roc_try & NW_AWDL_TRY_NO_FILTER)) return', '|| (g_awdl_try & NW_AWDL_TRY_NO_FILTER)) return', 'filters'),
    (BRIDGE, '|| (rt->roc_try & NW_AWDL_TRY_NO_FILTER)) return', ') return', 'filters'),
    (BRIDGE, '  if (set && (value & ~(NW_AWDL_TRY_RATE | NW_AWDL_TRY_NO_FILTER))) return -EINVAL;\n', '', 'rate'),
    # the monitor ring is emptied in every round, and a hardware without receive buffers gets new ones
    (BRIDGE, '  awdl_drain();\n  awdl_apply_config_if_needed();', '  awdl_apply_config_if_needed();', 'flood'),
    (BRIDGE, '  awdl_drain();\n  awdl_apply_config_if_needed();', '  if (READ_ONCE(g_awdl_rt)) awdl_drain();\n  awdl_apply_config_if_needed();', 'dry'),
    (BRIDGE, '  awdl_drain();\n  awdl_apply_config_if_needed();', '  if (g_awdl_diag && g_awdl_diag->filter_now > 0) awdl_drain();\n  awdl_apply_config_if_needed();', 'dry'),
    (BRIDGE, '  d->reaping = true;\n', '', 'flood'),
    (BRIDGE, '  d->reaping = false;\n', '', 'dry'),
    (BRIDGE, '  if (n > (int)d->reap_most) d->reap_most = (uint32_t)n;\n', '  d->reap_most += (uint32_t)n;\n', 'flood'),
    (DIAG, 'd->reap[d->reaping].bufs += bufs;', 'd->reap[d->reaping].bufs++;', 'flood'),
    (DIAG, ' d->reap[d->reaping].ms = lx_now_ms();', '', 'flood'),
    (BRIDGE, '.quiet_ms, nw_wifi_rx_refill());', '.quiet_ms, 0);', 'dry'),
    (BRIDGE, '    g_awdl_rescue.refilled = true; g_awdl_rescue.refills++;', '    g_awdl_rescue.refills++;', 'dry'),
    (BRIDGE, '    g_awdl_rescue.silent = g_awdl_rescue.refilled = false;\n    return;', '    g_awdl_rescue.silent = false;\n    return;', 'dry'),
    (BRIDGE, 'g_awdl_rescue.quiet_ms = 0u; g_awdl_rescue.silent = g_awdl_rescue.refilled = false;', 'g_awdl_rescue.quiet_ms = 0u; g_awdl_rescue.silent = false;', 'dry'),
    (BRIDGE, '  if (g_awdl_rescue.held && !g_awdl_rescue.refilled) {', '  if (!g_awdl_rescue.refilled) {', 'dry'),
    (BRIDGE, '  if (g_awdl_rescue.held && !g_awdl_rescue.refilled) {', '  if (known && g_awdl_rescue.held && !g_awdl_rescue.refilled) {', 'dry'),
    (BRIDGE, '  if (g_awdl_rescue.quiet_ms < NW_AWDL_QUIET_MS) return;', '  if (g_awdl_rescue.quiet_ms == 0u) return;', 'dry'),
    # where the frames for en0 went
    (DIAG, 'const unsigned first = f[at + 4u] & 0xfeu;', 'const unsigned first = 0u;', 'ways'),
    (DIAG, 'byte - first < len - 3u &&', '1 &&', 'ways'),
    (DIAG, '    if (at + 2u + len > n) return AWDL_TIM_CUT;\n', '', 'ways'),
    (DIAG, 'if (len < 4u || !aid) return AWDL_TIM_CUT;', '', 'ways'),
    (DIAG, '  if (fate != 1) d->mon', '  d->mon', 'ways'),
    (DIAG, 'fate == 2 ? AWDL_RX_BACK', 'fate ? AWDL_RX_BACK', 'ways'),
    (DIAG, ' awdl_diag_mark(d, r, 0u); }', ' }', 'ways'),
    (DIAG, '  awdl_diag_mark(d, r, 1u);\n', '', 'ways'),
    (DIAG, ' awdl_diag_mark(d, r, 2u); }', ' }', 'ways'),
    (DIAG, '    to[i]->miss[r->home] += r->data == AWDL_DIAG_NEVER;\n', '', 'ways'),
    (DIAG, 'to[i]->rx[r->home][k] += r->rx[0][k];', 'to[i]->rx[0][k] += r->rx[0][k];', 'ways'),
    (DIAG, '.home ? 3u : 2u;', '.home ? 2u : 3u;', 'ways'),
    (DIAG, '!d->open || !d->ready_ms || d->left_ms ? 1u', '!d->open || !d->ready_ms ? 1u', 'ways'),
    (DIAG, '  if (!d || when - 1u > 2u) return;', '  if (!d) return;', 'ways'),
    (DIAG, 'd->seen.wait <= 0 || d->seen.n[AWDL_RX_TAKEN] != taken)', 'd->seen.wait <= 0)', 'ways'),
    (DIAG, '        if (tim != AWDL_TIM_SET) d->tim_since = 0u;\n        else if', '        if', 'ways'),
    (DIAG, 'quiet = now - (d->data_ms > busy ? d->data_ms : busy);', 'quiet = now - d->data_ms; (void)busy;', 'roams'),
    (DIAG, 'g_awdl_rescue.seen < 20u && !g_awdl_rescue.held ? ", no rescue" : ""', '""', 'not-ours'),
    (DIAG, 'g_awdl_rescue.seen < 20u && !g_awdl_rescue.held ? ", no rescue" : ""', 'g_awdl_rescue.seen < 20u ? ", no rescue" : ""', 'dry'),
    (DIAG, 'if (d->connected && memcmp(frame + 16u, d->bssid, sizeof(d->bssid)) == 0) {', 'if (d->connected) {', 'not-ours'),
    (DIAG, 'if (d->connected && memcmp(frame + 16u, d->bssid, sizeof(d->bssid)) == 0) {', 'if (d->connected && freq_mhz == 5180u && memcmp(frame + 16u, d->bssid, sizeof(d->bssid)) == 0) {', 'not-ours'),
    (CORE, 'if (tlv[0] == 0x01u) {\n      n[', 'if (tlv[0] == 0x06u) {\n      n[', 'notes'),
    (CORE, ' == SHENG_AWDL_SVC_QUEUED &&\n               sheng_awdl_svc_allowed(st->svc_name, name_len)) {', ' == SHENG_AWDL_SVC_QUEUED) {', 'notes'),
    # who counts as using it
    (CORE, 'SHENG_AWDL_USE_UNSURE, 1u, "look" }', 'SHENG_AWDL_USE_NO, 1u, "look" }', 'demand'),
    (CORE, 'SHENG_AWDL_USE_UNSURE, 0u, "hint" }', 'SHENG_AWDL_USE_UNSURE, 1u, "hint" }', 'demand'),
    (CORE, 'SHENG_AWDL_USE_UNSURE, 1u, "other" }', 'SHENG_AWDL_USE_YES, 1u, "other" }', 'demand'),
    (CORE, 'SHENG_AWDL_USE_YES,    1u, "transfer" }', 'SHENG_AWDL_USE_UNSURE, 1u, "transfer" }', 'demand'),
    (CORE, 'st->peer_traffic_active - st->explicit_awdl_active, st->active', 'st->peer_traffic_active, st->active', 'demand'),
    (CORE, ' || (st->use_left_out & (1u << i))) continue;', ') continue;', 'demand'),
    (CORE, '  st->use_left_out = (uint32_t)rows;\n  sheng_awdl_sync_hardware(st, ops);\n', '  st->use_left_out = (uint32_t)rows;\n  (void)ops;\n', 'demand'),
    (CORE, '  if (rows < 0 || rows >> SHENG_AWDL_BY_N) return -1;\n', '', 'demand'),
    (CORE, '  st->use_told |= by;\n', '', 'demand'),
    (CORE, ' && kShengAwdlUse[i].verdict == SHENG_AWDL_USE_YES) return 0u;', ' && i > 31u) return 0u;', 'demand'),
    (CORE, '  if (!st->power_on || st->sleeping || st->oper_mode == SHENG_AWDL_OPER_MODE_SUSPENDED) return 0u;\n', '  if (!st->power_on || st->sleeping) return 0u;\n', 'demand'),
    (BOARD, '  if (rc) did = SHENG_AWDL_DID_FAIL;', '  (void)rc;', 'notes'),
    (BOARD, 'return buf[16] | buf[17] ? SHENG_AWDL_DID_DEL : SHENG_AWDL_DID_CLEAR;', 'return SHENG_AWDL_DID_DEL;', 'notes'),
    (BOARD, 'return sheng_awdl_is_zero_mac(buf + 4) ? SHENG_AWDL_DID_ADD : SHENG_AWDL_DID_PEER;', 'return SHENG_AWDL_DID_ADD;', 'notes'),
    (BOARD, 'return sheng_awdl_is_zero_mac(buf + 38) ? SHENG_AWDL_DID_CLEAR : SHENG_AWDL_DID_ADD;', 'return SHENG_AWDL_DID_ADD;', 'notes'),
    (BOARD, 'return v == SHENG_AWDL_OPER_MODE_SUSPENDED ?', 'return v != SHENG_AWDL_OPER_MODE_SUSPENDED ?', 'notes'),
    (BOARD, 'st->explicit_awdl_active, st->peer_traffic_active', 'st->peer_traffic_active, st->explicit_awdl_active', 'notes'),
    (BOARD, '  b->left--;\n', '', 'notes'),
    (BOARD, 'if (strcmp(name, kShengAwdlWho[i]) == 0) return i;', 'if (strcmp(name, kShengAwdlWho[i]) == 0) return 1;', 'notes'),
    (BOARD, 'if (up) t->ups++; else t->downs++;', 'if (up) t->downs++; else t->ups++;', 'notes'),
]


def run(command, **kw):
    return subprocess.run([str(c) for c in command], capture_output=True, text=True, **kw)


def must(command, **kw):
    result = run(command, **kw)
    if result.returncode:
        raise SystemExit(f'{result.stdout}{result.stderr}FAIL: {" ".join(str(c) for c in command[:1] + command[-3:])}')
    return result.stdout


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    return path


REST = ('src/nw_p2p_awdl.c', 'src/nw_awdl_proto.c')


def bridge(exe, src, flags=(), over=None, rest=None):
    """awdl_bridge_host.c with the component at `src`; `over`: a directory whose files come first; `rest`: REST, built already."""
    dirs = [d for d in (over and over / 'src', src / 'src', src / 'include', OUT / 'stub', OUT / 'coex' / src.name, TESTS) if d]
    return [*C, *flags, *(f'-I{d}' for d in dirs), TESTS / 'awdl_bridge_host.c', *(rest or (src / f for f in REST)), '-o', exe]


def requests(exe, over=None):
    return [*CXX, *(f'-I{d}' for d in (over, ROOT / 'package', WIFI / 'include') if d), TESTS / 'awdl_requests_host.cpp', '-o', exe]


def asked(exe, src, flags=(), over=None, rest=None):
    """The bridge again, with the board's request handler over it. `over`: its files come from there."""
    text = ((over or ROOT / 'package') / Path(ASKED).name).read_text()
    write(exe.parent / 'tx_action.inc', function(text, 'int opsTxAction('))
    board = exe.with_suffix('.board.o')
    must([*CXX, *(f'-I{d}' for d in (over, exe.parent, ROOT / 'package', src / 'include') if d), '-c', TESTS / 'awdl_board_host.cpp', '-o', board])
    return bridge(exe, src, [*flags, '-DWUJI_BOARD', board], None, rest)


def function(text, start):
    at = text.index('\n' + start) + 1
    return text[at:text.index('\n}\n', at) + 3]


def coex_window(src, where):
    """What decides how busy en0 is, out of the component's nw_mainline.c, for awdl_bridge_world.h."""
    text = (src / 'src/nw_mainline.c').read_text()
    first, last = '#define NW_STA_ACTIVITY_WINDOW_MS ', 'static u64 sta_bulk_throughput_until_ms;\n'
    write(where / 'coex_window.inc', text[text.index(first):text.index(last) + len(last)] + function(text, 'static void sync_p2p_coex_locked(')
          + function(text, 'void nw_mainline_p2p_coex_get('))
    if 'nw_mainline_link(' in text:          # ours: which join en0 is on, and how one that hears nothing is ended
        write(where / 'link.inc', ''.join(function(text, f) for f in ('static void request_p2p_preempt_locked(', 'static void clear_connection(', 'static bool link_busy_locked(',
                                                                      'int nw_mainline_link(', 'int nw_mainline_link_dead(')))


MAC = ('void __ath12k_mac_scan_finish(', 'static int ath12k_scan_stop(', 'static void ath12k_scan_abort(', 'static int ath12k_start_scan(', 'static int ath12k_mac_initiate_hw_scan(',
       'int ath12k_mac_op_cancel_remain_on_channel(', 'int ath12k_mac_op_remain_on_channel(')
WMI = ('static void ath12k_wmi_event_scan_started(', 'static void ath12k_wmi_event_scan_start_failed(', 'static void ath12k_wmi_event_scan_completed(',
       'static void ath12k_wmi_event_scan_bss_chan(', 'static void ath12k_wmi_event_scan_foreign_chan(',
       'static struct ath12k *ath12k_get_ar_on_scan_state(', 'static void ath12k_scan_event(')
# the first two only since 0012; with the brace, as one of them is declared further up as well
RINGS = tuple(f'static int ath12k_dp_rxdma_rings_{c}(struct ath12k_base *ab, int *any)\n{{' for c in ('wcn7850', 'qcc2072'))
FILTER = ('int ath12k_dp_rxdma_ring_sel_config_wcn7850(', 'int ath12k_dp_rxdma_ring_sel_config_wcn7850_awdl(', 'int ath12k_dp_rxdma_ring_sel_config_qcc2072(')
SCAN, RX_FILTER, DP_RX = 'awdl_scan_events_host', 'awdl_rx_filter_host', 'wifi7/dp_rx.c'
RING, DP_MON, MON = 'awdl_mon_ring_host', 'wifi7/dp_mon.c', 'dp_mon.c'
RING_WALK = ('static bool\nath12k_wifi7_dp_mon_link_is_whole(', 'static void\nath12k_wifi7_dp_mon_get_buf_len(', 'static void\nath12k_wifi7_dp_mon_next_link_desc_get(', 'static u32\nath12k_wifi7_dp_rx_mon_mpdu_pop(',
             'static u32\nath12k_wifi7_dp_rx_mon_dest_process(', 'int ath12k_wifi7_dp_mon_drain(')
SOURCES = ('wmi.c', 'mac.c', DP_RX, DP_MON, MON)
TEST_OF = {DP_RX: RX_FILTER, DP_MON: RING}
# the same for the driver: file, text, what it becomes
DRIVER_BROKEN = [
    ('wmi.c', 'if (!ar || ar->scan.is_roc) {', 'if (ar && ar->scan.is_roc) {'),
    ('wmi.c', 'if (!ar || ar->scan.is_roc) {', 'if (1) {'),
    ('wmi.c', 'numbered ? scan_id : 0);', 'scan_id);'),
    ('wmi.c', 'numbered ? scan_id : 0);', '0);'),
    ('wmi.c', '\tif (numbered)\n\t\tnw_awdl_roc_event(le32_to_cpu(scan_ev.event_type), scan_id,\n\t\t\t\t  le32_to_cpu(scan_ev.vdev_id));\n', ''),
    ('wmi.c', 'scan_id,\n\t\t\t\t  le32_to_cpu(scan_ev.vdev_id));\n', 'scan_id,\n\t\t\t\t  1);\n'),
    ('mac.c', 'nw_awdl_roc_submit(arg->vdev_id, fw_dwell)', 'nw_awdl_roc_submit(0, fw_dwell)'),
    ('wmi.c', '\tif (numbered)\n\t\tnw_awdl_roc_event(le32', '\tif (1)\n\t\tnw_awdl_roc_event(le32'),
    ('wmi.c', '\tif (ar->scan.awdl) {\n', '\tif (1) {\n'),
    ('wmi.c', '\tif (ar->scan.awdl) {\n', '\tif (0) {\n'),
    ('wmi.c', '!ar->scan.arvif || ar->scan.arvif->vdev_id != le32_to_cpu(scan_ev.vdev_id) ||\n', '!ar->scan.arvif ||\n'),
    ('wmi.c', '!ar->scan.arvif || ar->scan.arvif->vdev_id != le32_to_cpu(scan_ev.vdev_id) ||\n', '(ar->scan.arvif && ar->scan.arvif->vdev_id != le32_to_cpu(scan_ev.vdev_id)) ||\n'),
    ('wmi.c', '(numbered && scan_id != ar->scan.id)', '0'),
    ('wmi.c', '(numbered && scan_id != ar->scan.id)', '(scan_id != ar->scan.id)'),
    ('wmi.c', 'if (!numbered && ar->scan.is_roc)', 'if (0)'),
    ('mac.c', '\t\t.scan_id = ar->scan.id,\n', '\t\t.scan_id = ATH12K_SCAN_ID,\n'),
    ('mac.c', '\t\tar->scan.is_roc = false;\n\t\tar->scan.id = ATH12K_SCAN_ID;\n', '\t\tar->scan.is_roc = false;\n'),
    ('mac.c', '\t\tar->scan.is_roc = true;\n\t\tar->scan.id = ATH12K_SCAN_ID;\n', '\t\tar->scan.is_roc = true;\n'),
    ('mac.c', '\t\tar->scan.id = arg->scan_id;\n', ''),
    ('mac.c', '\t\tar->scan.awdl = true;\n', ''),
    ('mac.c', 'ret = arg->scan_id ? ath12k_start_scan(ar, arg) : -ENETDOWN;', 'ret = ath12k_start_scan(ar, arg);'),
    (DP_RX, '\t\t\tif (err)\n\t\t\t\tret = err;\n', '\t\t\t(void)err;\n'),
    (DP_RX, 'ath12k_dp_rxdma_rings_qcc2072(ab, &ret);', 'ret = ath12k_dp_rxdma_rings_qcc2072(ab, NULL);'),
    (DP_RX, 'ath12k_dp_rxdma_rings_wcn7850(ab, &ret);', 'ret = ath12k_dp_rxdma_rings_wcn7850(ab, NULL);'),
    (DP_MON, 'nw_awdl_mon_dbg(2, 1); }\n\t\t\tdrop_mpdu = true;\n\t\t\tbreak;', 'nw_awdl_mon_dbg(2, 1); }\n\t\t\tspin_unlock_bh(&pmon->mon_lock);\n\t\t\treturn rx_bufs_used;'),
    (DP_MON, 'nw_awdl_mon_dbg(3, 1); }\n\t\t\tdrop_mpdu = true;\n\t\t\tbreak;', 'nw_awdl_mon_dbg(3, 1); }\n\t\t\tspin_unlock_bh(&pmon->mon_lock);\n\t\t\treturn rx_bufs_used;'),
    (DP_MON, '&msdu_list, num_msdus)) {\n\t\t\tdrop_mpdu = true;\n\t\t\tbreak;', '&msdu_list, num_msdus)) {\n\t\t\tspin_unlock_bh(&pmon->mon_lock);\n\t\t\treturn rx_bufs_used;'),
    (DP_MON, 'if (!desc_info || !desc_info->skb) {', 'if (!desc_info) {'),
    (DP_MON, 'if (!desc_info || !desc_info->skb) {', 'if (!desc_info->skb) {'),
    (DP_MON, 'if (j < i || ATH12K_SKB_RXCB(desc_info->skb)->paddr != list->paddr[i]) {', 'if (j < i) {'),
    (DP_MON, 'if (j < i || ATH12K_SKB_RXCB', 'if (ATH12K_SKB_RXCB'),
    (DP_MON, '\tfor (i = 0; i < num_msdus; i++) {\n\t\tif (ar->monitor_started &&', '\tfor (i = 1; i < num_msdus; i++) {\n\t\tif (ar->monitor_started &&'),
    (DP_MON, '\t\tif (paddr >= dp->link_desc_banks[desc_bank].paddr &&\n\t\t    paddr - dp->link_desc_banks[desc_bank].paddr <\n\t\t    dp->link_desc_banks[desc_bank].size) {\n', '\t\tif (1) {\n'),
    (DP_MON, 'if (!drop_mpdu && (msdu_cnt || is_frag || cut)) {', 'if (!drop_mpdu && (is_frag || cut)) {'),
    (DP_MON, 'if (!drop_mpdu && (msdu_cnt || is_frag || cut)) {', 'if (!drop_mpdu && (msdu_cnt || cut)) {'),
    (DP_MON, 'if (!drop_mpdu && (msdu_cnt || is_frag || cut)) {', 'if (!drop_mpdu && (msdu_cnt || is_frag || (cut && 0))) {'),
    (DP_MON, '\t\t\t\tis_frag = false;\n\t\t\t\ttotal_len = 0;\n', '\t\t\t\ttotal_len = 0;\n'),
    (DP_MON, '\t\t\t\tis_frag = false;\n\t\t\t\ttotal_len = 0;\n', '\t\t\t\tis_frag = false;\n'),
    (DP_MON, ' && ++links < MON_MPDU_MAX_LINKS);', ' && ++links <= MON_MPDU_MAX_LINKS);'),
    (DP_MON, ' && ++links < MON_MPDU_MAX_LINKS);', ' && ++links < MON_MPDU_MAX_LINKS - 1);'),
    (DP_MON, ' && ++links < MON_MPDU_MAX_LINKS);', ' && ++links < 1000 * MON_MPDU_MAX_LINKS);'),
    (DP_MON, '\twhile (drop_mpdu && *head_msdu) {', '\twhile (0) {'),
    (DP_MON, 'nw_awdl_diag_mpdu(fate, mpdu_rx_bufs_used);\n', 'nw_awdl_diag_mpdu(fate && 0, mpdu_rx_bufs_used);\n'),
    (DP_MON, 'nw_awdl_diag_mpdu(fate, mpdu_rx_bufs_used);\n', 'nw_awdl_diag_mpdu(fate, 0);\n'),
    (DP_MON, 'if (ar && !ar->monitor_started) {', 'if (ar && !ar->monitor_started && nw_awdl_bridge_is_active()) {'),
    (DP_MON, 'if (ar->monitor_started || ar->ab->hw_params->rxdma1_enable ||', 'if (ar->ab->hw_params->rxdma1_enable ||'),
    (DP_MON, 'if (ar->monitor_started || ar->ab->hw_params->rxdma1_enable ||', 'if (ar->monitor_started ||'),
    (DP_MON, '!test_bit(ATH12K_FLAG_EXT_IRQ_ENABLED, &ar->ab->dev_flags))\n\t\treturn 0;', '0)\n\t\treturn 0;'),
    (DP_MON, '\tpmon->mon_ppdu_info.freq = 0;\n', ''),
    (DP_MON, '\tpmon->mon_ppdu_info.rssi_comb = 0;\n', ''),
    (DP_MON, '\trcu_read_lock();\n\tn = ath12k_wifi7_dp_rx_mon_dest_process(ar, 0, 0, NULL);', '\tn = 0; rcu_read_lock();\n'),
    (DP_MON, '\trcu_read_lock();\n\tn = ath12k_wifi7_dp_rx_mon_dest_process(ar, 0, 0, NULL);\n\trcu_read_unlock();', '\tn = ath12k_wifi7_dp_rx_mon_dest_process(ar, 0, 0, NULL);'),
    (DP_MON, 'ath12k_wifi7_dp_rx_mon_dest_process(ar, 0, 0, NULL);', 'ath12k_wifi7_dp_rx_mon_dest_process(ar, 0, 64, NULL);'),
    (DP_MON, '\t\t\t\t\t\t\tif (!lost)\n\t\t\t\t\t\t\t\tfate = 2;', '\t\t\t\t\t\t\tfate = lost ? 0 : 2;'),
    (DP_MON, '\t\t\t\tfate = 0;\n\t\t\t\tif (decap_seen', '\t\t\t\tif (decap_seen'),
    (DP_MON, 'nw_awdl_mon_dbg(12, 1);\n\t\t\t\t\t\t\t\tfate = 1;\n', 'nw_awdl_mon_dbg(12, 1);\n'),
    (DP_MON, 'nw_awdl_mon_dbg(13, 1);\n\t\t\t\t\t\t\t\tfate = 1;\n', 'nw_awdl_mon_dbg(13, 1);\n'),
    (DP_MON, ' &&\n\t\t    ppdu_id != pmon->mon_ppdu_info.ppdu_id) {', ') {'),
    (DP_RX, '\treturn ath12k_dp_rxdma_rings_qcc2072(ab, NULL);\n', '\tint any = 0;\n\n\tath12k_dp_rxdma_rings_qcc2072(ab, &any);\n\treturn any;\n'),
    (DP_RX, '\treturn ath12k_dp_rxdma_rings_wcn7850(ab, NULL);\n', '\tint any = 0;\n\n\tath12k_dp_rxdma_rings_wcn7850(ab, &any);\n\treturn any;\n'),
]


def without_awdl(where):
    """The driver's files without the patches for AWDL: 0010 and what comes after it taken back."""
    series = [n for n in (ROOT / 'patches/Ath12kWifi/series').read_text().split('\n') if n.startswith('00') and n >= '0010']
    for f in SOURCES:
        write(where / f, (ATH12K / f).read_text())
    for name in reversed(series):
        must(['git', 'apply', '-R', '-p1', *(f'--include={f}' for f in SOURCES), ROOT / 'patches/Ath12kWifi' / name], cwd=where,
             env=dict(os.environ, GIT_CEILING_DIRECTORIES=str(where.parent)))
    return {f: (where / f).read_text() for f in SOURCES}


def driver(test, src, where, plain=False):
    """The driver's functions as `src` has them, over package/tests/<test>.c. plain: what it does in a start without awdl=1, as text."""
    if test == SCAN:
        write(where / 'mac_scan.inc', '\n'.join(function(src['mac.c'], p) for p in MAC))
        write(where / 'wmi_scan.inc', '\n'.join(function(src['wmi.c'], p) for p in WMI))
    elif test == RING:
        sizes = '#define HAVE_DRAIN\n' * (RING_WALK[-1] in src[DP_MON]) + ''.join(re.findall(r'^#define MON_\w+ +\d+\n', src[DP_MON], re.M)) + '#define DP_NOT_PPDU_ID_WRAP_AROUND 20000\n#define MON_DEST_RING_STUCK_MAX_CNT 16\n'
        write(where / 'mon_ring.inc', sizes + function(src[MON], 'u32 ath12k_dp_mon_comp_ppduid(') + ''.join(function(src[DP_MON], p) for p in RING_WALK if p in src[DP_MON]))      # the first only since 0013
        deliver = function(src[DP_MON], 'static int\nath12k_wifi7_dp_mon_rx_deliver(').replace('ath12k_wifi7_dp_mon_rx_deliver(', 'deliver_for_real(')
        write(where / 'mon_deliver.inc', deliver[:deliver.index('\n\tmon_skb = ath12k_dp_mon_rx_merg_msdus(')] + '\n\treturn -22;\n}\n')
    else:
        text = '\n'.join(function(src[DP_RX], p) for p in (*RINGS, *FILTER) if p in FILTER or p in src[DP_RX])
        write(where / 'rx_filter.inc', text)
        write(where / 'rx_filter_names.inc', ''.join(f'#define {n} 1u\n' for n in sorted(set(re.findall(r'\bHTT_\w+', text))))
              + 'struct htt_rx_ring_tlv_filter { u32 ' + ', '.join(sorted(set(re.findall(r'_filter\.(\w+)', text)))) + '; };\n')
    must([*C, f'-I{where}', TESTS / f'{test}.c', '-o', where / test])
    if plain:
        must([where / test, where / f'{test}.plain'])
        return (where / f'{test}.plain').read_text()
    return run([where / test])


def main():
    quick = '--quick' in sys.argv[1:]
    if not (WIFI / BRIDGE).is_file():
        raise SystemExit(f'{WIFI}: no Ath12kWifi checkout (ATH12K_WIFI_DIR)')
    plain, patched = WIFI, OUT / 'patched'
    must([sys.executable, ROOT / 'patches/Ath12kWifi/apply.py', '--src-only', WIFI, patched])
    for name in ('lx_pci.h', 'lx_os.h', 'net/cfg80211.h', 'cfg80211/core.h', 'cfg80211/rdev-ops.h'):
        write(OUT / 'stub' / name, '')
    texts = {DIAG: (patched / DIAG).read_text(), BRIDGE: (patched / BRIDGE).read_text(), **{f: (ROOT / f).read_text() for f in (BOARD, CORE, ASKED)}}
    for src in (plain, patched):
        coex_window(src, OUT / 'coex' / src.name)
    flags = ['-DWUJI_DIAG', '-DWUJI_STOP', '-DWUJI_TRY']
    must(bridge(OUT / 'bridge', patched, flags)); must(bridge(OUT / 'bridge-plain', plain)); must(requests(OUT / 'requests')); must(asked(OUT / 'asked', patched, flags))
    cases = [(OUT / 'bridge', c) for c in ('off', 'gates', 'rocs', 'runtimes', 'stall', 'text', 'stop', 'down-first', 'quick', 'late', 'whose', 'lost', 'noid', 'power', 'filter', 'midway', 'gate', 'orders',
                                       'match', 'gone', 'owed', 'restore', 'held', 'marked', 'rescue', 'heals', 'user', 'roams', 'often', 'not-ours', 'timeout', 'ways', 'rate', 'filters', 'flood', 'dry')] + [(OUT / 'asked', 'asked')] + [(OUT / 'requests', c) for c in ('notes', 'demand')]
    exe_of = {case: exe for exe, case in cases}
    with ThreadPoolExecutor(max_workers=min(8, os.cpu_count() or 2)) as pool:
        for exe, case, result in pool.map(lambda c: (*c, run([*c])), cases):
            if result.returncode:
                raise SystemExit(f'{result.stdout}{result.stderr}FAIL: {exe.name} {case}')
            print(result.stdout, end='')
        for exe in ('bridge', 'bridge-plain'):
            print(run([OUT / exe, 'trace', OUT / f'{exe}.trace'], check=True).stderr, end='')
            must([OUT / exe, 'plain', OUT / f'{exe}.off'])
        if (OUT / 'bridge.off').read_bytes() != (OUT / 'bridge-plain.off').read_bytes():
            raise SystemExit('FAIL: without awdl=1 the bridge does something else than the component as it is (bridge.off, bridge-plain.off)')
        print(f'PASS: without awdl=1 the bridge answers as the component as it is ({len((OUT / "bridge.off").read_text().splitlines())} looks)')
        if (OUT / 'bridge.trace').read_bytes() != (OUT / 'bridge-plain.trace').read_bytes():
            raise SystemExit('FAIL: the diagnostics change what the hardware is told (bridge.trace, bridge-plain.trace)')
        if (OUT / 'bridge.trace.coex').read_bytes() != (OUT / 'bridge-plain.trace.coex').read_bytes():
            raise SystemExit('FAIL: the diagnostics change how busy en0 looks (bridge.trace.coex, bridge-plain.trace.coex)')
        print(f'PASS: the bridge is told the same about en0 ({len((OUT / "bridge.trace.coex").read_text().splitlines())} questions)')
        print(f'PASS: the hardware is told the same with and without the diagnostics ({len((OUT / "bridge.trace").read_text().splitlines())} calls)')

        src = {f: (ATH12K / f).read_text() if (ATH12K / f).is_file() else '' for f in SOURCES}
        if 'nw_awdl_roc_event' in src['wmi.c']:
            before = without_awdl(OUT / 'driver-before/src')
            for test in (SCAN, RX_FILTER, RING):
                was, now = driver(test, before, OUT / 'driver-before', plain=True), driver(test, src, OUT / 'driver', plain=True)
                if was != now:
                    raise SystemExit(f'FAIL: without awdl=1 the driver does something else than before the patches ({test}.plain in {OUT}/driver, driver-before)')
                print(f'PASS: without awdl=1 the driver does the same as before the patches ({test}, {len(now.splitlines())} lines)')
                result = driver(test, src, OUT / 'driver')
                if result.returncode:
                    raise SystemExit(f'{result.stdout}{result.stderr}FAIL: {test}')
                print(result.stdout, end='')

            def driver_broken(numbered):
                i, (f, old, new) = numbered
                if src[f].count(old) != 1:
                    return f'{f}: {src[f].count(old)} times, not once: {old!r}'
                test, changed = TEST_OF.get(f, SCAN), {**src, f: src[f].replace(old, new)}
                if driver(test, changed, OUT / f'driver{i}').returncode or driver(test, changed, OUT / f'driver{i}', plain=True) != driver(test, src, OUT / f'driver{i}', plain=True):
                    return None
                return f'{f}: still passes with {new!r} for {old!r}'
            wrong = [w for w in pool.map(driver_broken, enumerate(DRIVER_BROKEN)) if w]
            if wrong:
                raise SystemExit('\n'.join(['FAIL: tests that see nothing:', *wrong]))
            print(f'PASS: each of {len(DRIVER_BROKEN)} changes to the driver is noticed')
        else:
            print(f'SKIP: the driver: {ATH12K} is not a prepared and patched ath12k (tools/prepare.sh, then patches/Ath12kWifi/apply.py)')
        if quick:
            return

        # -O0 builds in a quarter of the time, with the same checks; unchanged, it has to pass as well
        flags += ['-O0', '-Wno-error']
        rest = [OUT / f'{Path(f).stem}.o' for f in REST]
        for f, o in zip(REST, rest):
            must([*C, *flags, f'-I{patched}/src', f'-I{patched}/include', f'-I{OUT}/stub', '-c', patched / f, '-o', o])
        must(bridge(OUT / 'bridge-O0', patched, flags, rest=rest))
        for result in pool.map(lambda c: run([OUT / 'bridge-O0', c[1]]), [c for c in cases if c[0].name == 'bridge']):
            if result.returncode:
                raise SystemExit(f'{result.stdout}{result.stderr}FAIL: bridge-O0')

        def broken(numbered):
            n, (name, old, new, case) = numbered
            if texts[name].count(old) != 1:
                return f'{name}: {texts[name].count(old)} times, not once: {old!r}'
            over = OUT / f'broken{n}'
            exe = over / 'test'
            # both files of the pair: an #include "" looks beside the file that has it first, and the last run's are still there
            ours = (BOARD, CORE, ASKED)
            for f in ours if name in ours else (DIAG, BRIDGE):
                write(over / (Path(f).name if name in ours else f), texts[f].replace(old, new) if f == name else texts[f])
            built = run(asked(exe, patched, flags, over, rest) if case == 'asked' else requests(exe, over) if name in ours else bridge(exe, patched, flags, over, rest))
            if built.returncode:
                return f'{name}: does not build with {new!r}:\n{built.stderr[:600]}'
            tried = run([exe, case, over / 'trace'], timeout=120)
            if case == 'trace':
                same = all((over / f'trace{x}').read_bytes() == (OUT / f'bridge-plain.trace{x}').read_bytes() for x in ('', '.coex'))
                return f'{name}: the trace is the same with {new!r}' if same and not tried.returncode else None
            if 'FAIL' not in tried.stderr and 'runtime error' not in tried.stderr and 'ERROR: AddressSanitizer' not in tried.stderr:
                return f'{name}: {case} still passes with {new!r} for {old!r}'
            return None
        wrong = [w for w in pool.map(broken, enumerate(BROKEN)) if w]
    if wrong:
        raise SystemExit('\n'.join(['FAIL: tests that see nothing:', *wrong]))
    print(f'PASS: each of {len(BROKEN)} changed sources is noticed')


if __name__ == '__main__':
    main()
