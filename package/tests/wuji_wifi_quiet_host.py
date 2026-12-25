#!/usr/bin/env python3
"""Builds and runs the tests that wuji_wifi_quiet_host.sh names. The component's own sources, as prepared and patched, for this Linux host: every object
once (kept in OUT by source time), then the test and the few files under test."""
import os, re, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
T = Path(__file__).resolve().parent; PKG = T.parent
R = Path(os.environ['ATH12K_WIFI_DIR']).resolve(); FAST = bool(os.environ.get('FAST')); JOBS = int(os.environ.get('JOBS', 3))
OUT = Path(os.environ.get('OUT') or Path.home() / '.cache/wuji-wifi-quiet') / ('fast' if FAST else 'full'); OBJ = OUT / 'obj'; OBJ.mkdir(parents=True, exist_ok=True)
SAN = ['-Os'] if FAST else ['-O1', '-g', '-fsanitize=address', '-fno-omit-frame-pointer']
FLAGS = ['-std=gnu11', *SAN, '-w', '-DCONFIG_CFG80211=1', '-DCONFIG_MAC80211=1', '-DCONFIG_MAC80211_STA_HASH_MAX_SIZE=0', '-DCONFIG_MAC80211_RC_DEFAULT=""', '-DCONFIG_ATH12K_DEBUG', '-fno-strict-aliasing', '-fwrapv',
  '-ffunction-sections', '-fdata-sections', '-Wno-incompatible-pointer-types', '-Wno-pointer-sign', '-Wno-int-conversion', '-include', str(T / 'wuji_wifi_quiet_host.h'), '-include', 'lx_pci.h']
for d in ('shim/include', 'out/wuji-src/include', 'out/wuji-src/src', 'include', 'src', 'out/pinned', 'out'): FLAGS += ['-I', str(R / d)]
TREES = {'mac80211': 'out/mac80211', 'cfg80211': 'out/cfg80211', 'crypto': 'out/crypto', 'ath12k': 'out/ath12k-src', 'mhi': 'out/mhi-src', 'qmi': 'out/os-src', 'generated': 'out'}
ATH, MAC, CFG = ['-I', str(R / 'out/ath12k-src'), '-I', str(R / 'out/ath12k-src/wifi7')], ['-I', str(R / 'out/mac80211')], ['-I', str(R / 'out/cfg80211')]
WRAP = ['-Wl,--wrap=' + n for n in ('ath12k_wmi_vdev_install_key', 'ath12k_wmi_send_scan_chan_list_cmd', 'ath12k_wmi_vdev_set_param_cmd', 'ath12k_wmi_set_sta_ps_param', 'ath12k_wmi_pdev_set_ps_mode', 'nw_wifi_status_get', 'ath12k_dp_link_peer_get_sta_rate_info_stats')]
# the files under test: name of their object, include paths
FILES = {'out/ath12k-src/mac.c': ('ath12k_mac.o', ATH), 'out/ath12k-src/dp_rx.c': ('ath12k_dp_rx.o', ATH), 'out/wuji-src/src/nw_fils.c': ('w_src_nw_fils.o', MAC + ATH), 'out/wuji-src/src/nw_wifi.c': ('w_src_nw_wifi.o', ATH), 'out/wuji-src/src/nw_control.c': ('w_src_nw_control.o', ATH)}
RX = 'out/ath12k-src/wifi7/dp_rx.c'      # the test includes it
def run(cmd, **k): return subprocess.run([str(c) for c in cmd], capture_output=True, text=True, **k)
def cc(src, dst, *x):
    r = run(['nice', '-n', '10', 'clang', '-c', *x, *FLAGS, src, '-o', dst])
    if r.returncode: raise SystemExit(f'{src}\n' + '\n'.join(l for l in r.stderr.splitlines() if 'error' in l)[:3000])
    return dst
def opened(path, text):   # two statics of mac.c that the test calls
    if path != 'out/ath12k-src/mac.c': return text
    for a in ('static struct ieee80211_hw *nw_ps_hw;', 'static void ath12k_peer_assoc_h_basic('):
        assert text.count(a) >= 1, a; text = text.replace(a, a[7:])
    return text
def jobs():
    for line in (R / 'tools/sources.txt').read_text().splitlines():
        line = line.strip()
        if not line or line[0] == '#': continue
        tree, _, name = line.partition(':') if ':' in line else ('', '', line)
        src = R / TREES[tree] / name if tree else R / 'out/wuji-src' / name if (R / 'out/wuji-src' / name).exists() else R / name
        tag = 'w/' + name if not tree and 'wuji-src' in str(src) else name; x = []
        if tree == 'mac80211' or name == 'src/nw_fils.c': x += MAC
        if tree == 'cfg80211' or 'src/nw_cfg80211_' in name: x += CFG
        if tree == 'crypto' or name == 'src/nw_crypto_mac80211.c': x += ['-I', R / 'shim/crypto', '-I', R / 'out/crypto', *(MAC if tree != 'crypto' else [])]
        if name == 'aes-siv.c': x += ['-Daes_siv_encrypt=nw_aes_siv_encrypt', '-Daes_siv_decrypt=nw_aes_siv_decrypt']
        if tree in ('ath12k', 'mhi', 'qmi') or 'src/' in name: x += ATH
        yield src, OBJ / ((tree + '_' if tree else '') + tag.replace('/', '_')[:-2] + '.o'), x
def objects():
    newest = max(p.stat().st_mtime for d in ('shim/include', 'out/wuji-src/include', 'out/ath12k-src', 'include') for p in (R / d).rglob('*.h')); own = {o for o, _ in FILES.values()}
    every = [j for j in jobs() if j[1].name not in own | {'ath12k_wifi7_dp_rx.o'}]
    todo = [j for j in every if not j[1].exists() or j[1].stat().st_mtime < max(newest, j[0].stat().st_mtime)]
    with ThreadPoolExecutor(JOBS) as p: list(p.map(lambda j: cc(j[0], j[1], *j[2]), todo))
    assert len(every) > 120, len(every); return [j[1] for j in every]
def driver(name, others, changed={}, base={}):
    """The test linked with these changed texts; base: objects of the unchanged files."""
    d = OUT / name; d.mkdir(parents=True, exist_ok=True); own = dict(base)
    for path, (obj, x) in FILES.items():
        if path in changed or path not in own:
            f = d / Path(path).name; f.write_text(opened(path, changed.get(path) or (R / path).read_text())); own[path] = cc(f, d / obj, *x)
    if RX in changed or 'main' not in own:
        f = R / RX
        if RX in changed: f = d / 'dp_rx.c'; own_h = (R / RX).parent; f.write_text(re.sub(r'#include "([^"]+)"', lambda m: f'#include "{own_h / m[1]}"' if (own_h / m[1]).exists() else m[0], changed[RX]))
        own['main'] = cc(T / 'wuji_wifi_quiet_host.c', d / 'main.o', f'-DDP_RX="{f}"', *ATH, *MAC, *CFG)
    r = run(['clang', *([] if FAST else ['-fsanitize=address']), '-fuse-ld=lld', '-Wl,--gc-sections', *WRAP, *own.values(), *others, '-o', d / 't'])
    if r.returncode: raise SystemExit('link: ' + '\n'.join(l for l in r.stderr.splitlines() if 'error' in l)[:3000])
    return d / 't', own
def play(t, *args, limit=60):
    try: r = run([t, *args], timeout=limit, env=dict(os.environ, ASAN_OPTIONS='detect_leaks=0'))
    except subprocess.TimeoutExpired: return False, f'FAIL no end in {limit} s'
    return r.returncode == 0 and 'FAIL' not in r.stdout, r.stdout + '\n'.join(l for l in r.stderr.splitlines() if 'ERROR' in l or 'SUMMARY' in l or 'Assert' in l)
PROBE, STANDBY = 'WujiWifiProbe.cpp', 'WujiDisplayStandby.cpp'
def board(name, changed={}):
    """The board's side: cut out as it is, against a played station."""
    d = OUT / name; d.mkdir(parents=True, exist_ok=True); probe, standby = (changed.get(f) or (PKG / f).read_text() for f in (PROBE, STANDBY))
    def cut(t, a, b): assert t.count(a) == 1, a; i = t.index(a); return t[i:t.index(b, i) + len(b)]
    (d / 'decl.inc').write_text(cut(probe, 'extern "C" int nw_ath12k_power_save(', '\n')); (d / 'save.inc').write_text(cut(probe, 'void radioSave(', '\n}\n'))
    (d / 'park.inc').write_text(cut(probe, '        if (parkIfAsked(', '\n')); (d / 'idle.inc').write_text(cut(standby, 'void idleSwitch(bool dark) {', '\n}\n'))
    r = run(['clang++', '-std=gnu++20', *(['-Os'] if FAST else ['-O1', '-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=all']), '-Wall', '-Wno-unused-function', f'-I{d}', T / 'wuji_wifi_save_host.cpp', '-o', d / 't'])
    if r.returncode: raise SystemExit(f'{name}: ' + r.stderr[:3000])
    return d / 't'
CASES = [('board',), ('keys',), ('commands',), ('row',), ('peers',), ('unicast',), ('descriptor',), *(('close', str(i)) for i in range(10))]
MAC_C, DELIVER, FILS, WIFI, CONTROL = FILES
# --break: every edit undone or bent, one at a time. (file, what is there, what is put in its place)
BREAKS = [
  (MAC_C, 'vif->type == NL80211_IFTYPE_STATION ? 1 :', ''), (MAC_C, 'const bool on = how & 2;', 'const bool on = how;'),
  (MAC_C, 'if (on && (opm || opm_sent))', 'if (on && opm)'), (MAC_C, 'if (on && (opm || opm_sent))', 'if (opm || opm_sent)'), (MAC_C, '(opm ?: 2) - 1', 'opm - 1'),
  (MAC_C, 'if (n && on)\n', 'if (on)\n'), (MAC_C, 'if (n && on)\n', 'if (n)\n'), (MAC_C, 'how >> 16 & 0xff ?: 1', 'how >> 16 & 0xff'), (MAC_C, 'how >> 16 & 0xff ?: 1', '1'),
  (MAC_C, 'if (on)\n\t\t\t\tath12k_wmi_vdev_set_param_cmd(ar, arvif->vdev_id,\n\t\t\t\t\t\t\t      WMI_VDEV_PARAM_LISTEN_INTERVAL', 'if (0)\n\t\t\t\tath12k_wmi_vdev_set_param_cmd(ar, arvif->vdev_id,\n\t\t\t\t\t\t\t      WMI_VDEV_PARAM_LISTEN_INTERVAL'),
  (MAC_C, 'if (on && policy)', 'if (on)'), (MAC_C, 'if (on && policy)', 'if (policy)'), (MAC_C, 'arvif->ahvif->ps = on;\n', 'arvif->ahvif->ps = on; ath12k_mac_vif_setup_ps(arvif);\n'),
  (MAC_C, 'if (!arvif->is_up ||\n\t\t\t    arvif->ahvif->vdev_type', 'if (arvif->ahvif->vdev_type'), (MAC_C, ' ||\n\t\t\t    arvif->ahvif->vdev_subtype != WMI_VDEV_SUBTYPE_NONE', ''),
  (RX, 'nw_rx_group[!peer ? 2 : !is_decrypted]++', 'nw_rx_group[!is_decrypted]++'), (RX, 'nw_rx_group[!peer ? 2 : !is_decrypted]++', 'nw_rx_group[0]++'), (RX, '\tif (rx_info->is_mcbc || refused) {', '\t{'), (RX, '\tif (rx_info->is_mcbc || refused) {', '\tif (rx_info->is_mcbc) {'), (RX, '\t\tif (rx_info->is_mcbc) {\n\t\t\tnw_rx_group[', '\t\tif (1) {\n\t\t\tnw_rx_group['),
  (RX, 'nw_rx_group[11]++;', ''), (RX, 'nw_rx_group[12] = how;', ''),
  (RX, 'le32_to_cpu(m->pn[1]) & 0xffff', 'le32_to_cpu(m->pn[1])'), (RX, 'nw_rx_group[7] = le32_to_cpu(m->pn[0])', 'nw_rx_group[7] = 0'),
  # whose frame it is: each of the sources left out, taken in another order, taken for unicast too, or believed without being known
  (RX, '\t\tpeer = ath12k_wifi7_dp_rx_group_peer(dp_pdev, rxcb, rx_info);\n\telse\n', '\t\trxcb->peer_id = rx_info->peer_id;\n'), (RX, '\tif (rxcb->is_mcbc)\n\t\tpeer = ath12k_wifi7_dp_rx_group_peer', '\tif (1)\n\t\tpeer = ath12k_wifi7_dp_rx_group_peer'),
  (RX, '\tif (peer) {\n\t\trxcb->peer_id = rx_info->peer_id;\n\t\treturn peer;\n\t}\n', ''), (RX, '\t\trxcb->peer_id = rx_info->peer_id;\n\t\treturn peer;\n', '\t\treturn peer;\n'), (RX, 'if (!peer && rx_info->addr2_present) {', 'if (0) {'), (RX, 'if (!peer && rx_info->addr2_present) {', 'if (!peer) {'), (RX, 'if (!peer && rx_info->addr2_present) {', 'if (rx_info->addr2_present) {'),
  (RX, '\t\tif (link_peer)\n\t\t\trxcb->peer_id = link_peer->peer_id;\n', ''), (RX, '\t\tspin_unlock_bh(&dp->dp_lock);\n\t\tpeer = ath12k_dp_peer_find_by_peerid(dp_pdev, rxcb->peer_id);\n', '\t\tspin_unlock_bh(&dp->dp_lock);\n'), (RX, '\tif (peer)\n\t\tnw_rx_group[way]++;', '\tnw_rx_group[way]++;'), (RX, '\t\tway = 4;\n', ''),
  (RX, 'nw_rx_group[6] = (u32)rx_info->peer_id << 16 | rxcb->peer_id;', ''), (RX, 'nw_rx_group[6] = (u32)rx_info->peer_id << 16 | rxcb->peer_id;', 'nw_rx_group[6] = rxcb->peer_id;'), (DELIVER, 'ath12k_dp_peer_find_by_peerid(dp_pdev, rxcb->peer_id);\n\n\tpubsta', 'ath12k_dp_peer_find_by_peerid(dp_pdev, rx_info->peer_id);\n\n\tpubsta'),
  (RX, 'u32 peer_id = ath12k_wifi7_dp_rx_get_peer_id(dp, dp->peer_metadata_ver,\n\t\t\t\t\t\t     ring_desc->rx_mpdu_info.peer_meta_data);', 'u32 peer_id = rx_info->peer_id;'),
  # what the chip says of the decryption: believed whatever it is, and what of it is shown
  (RX, '\tif (enctype != HAL_ENCRYPT_TYPE_OPEN && !err_bitmap)\n\t\tis_decrypted = rx_info->is_decrypted;', '\tis_decrypted = peer;'), (RX, '\tif (enctype != HAL_ENCRYPT_TYPE_OPEN && !err_bitmap)\n', '\tif (enctype != HAL_ENCRYPT_TYPE_OPEN)\n'),
  # one that should have been decrypted and was not keeps its station: for all, for unicast, for group frames, if both numbers agree; taken from an open network's too; errors not looked at; a bad MIC
  (RX, '\tif (refused)\n', '\tif (0)\n'), (RX, '\tif (refused)\n', '\tif (refused && rxcb->is_mcbc)\n'), (RX, '\tif (refused)\n', '\tif (refused && !rxcb->is_mcbc)\n'), (RX, '\tif (refused)\n', '\tif (refused && (rxcb->is_mcbc || !named))\n'),
  (RX, 'refused = (enctype != HAL_ENCRYPT_TYPE_OPEN && !is_decrypted) ||', 'refused = !is_decrypted ||'), (RX, '!is_decrypted) || err_bitmap;', '!is_decrypted);'), (RX, 'refused = (enctype != HAL_ENCRYPT_TYPE_OPEN && !is_decrypted) ||', 'refused ='),
  (RX, '\trxcb->peer_id = ATH12K_DP_PEER_ID_INVALID;\n\n\tath12k_dp_rx_h_undecap', '\n\tath12k_dp_rx_h_undecap'),
  # a frame in the clear gets an IV it never had, native and Ethernet
  (DELIVER, ' &&\n\t    ieee80211_has_protected(hdr->frame_control)', ''), (DELIVER, ' &&\n\t    ieee80211_has_protected(hdr.frame_control)', ''),
  (RX, 'if (peer && !named && !is_decrypted)', 'if (peer && !is_decrypted)'), (RX, 'if (peer && !named && !is_decrypted)', 'if (!named && !is_decrypted)'), (RX, 'if (peer && !named && !is_decrypted)', 'if (peer && !named)'), (RX, 'nw_rx_group[named && is_decrypted ? 9 : 10]', 'nw_rx_group[named ? 9 : 10]'), (RX, 'nw_rx_group[named && is_decrypted ? 9 : 10]', 'nw_rx_group[is_decrypted ? 9 : 10]'),
  (RX, 'const u32 how = err_bitmap |', 'const u32 how ='), (RX, 'RX_MSDU_END_INFO14_DECRYPT_STATUS_CODE) << 8 |', 'RX_MSDU_END_INFO14_DECRYPT_STATUS_CODE) << 9 |'), (RX, 'rx_info->decap_type << 12 |', ''), (RX, '\t\t\t  rx_info->msdu_len) & 0xff) << 16 |', '\t\t\t  rx_info->msdu_len) & 0x1f) << 16 |'), (RX, 'RX_MPDU_START_INFO5_KEY_ID) << 24;', 'RX_MPDU_START_INFO5_KEY_ID) << 25;'),
  (FILS, 'case WLAN_CIPHER_SUITE_CCMP: case WLAN_CIPHER_SUITE_CCMP_256:', 'case WLAN_CIPHER_SUITE_TKIP: case WLAN_CIPHER_SUITE_CCMP: case WLAN_CIPHER_SUITE_CCMP_256:'), (FILS, 'case WLAN_CIPHER_SUITE_GCMP: case WLAN_CIPHER_SUITE_GCMP_256:\n', '\n'),
  (FILS, 'get_unaligned_be64(k->u.ccmp.rx_pn[0]) >> 16', 'get_unaligned_be64(k->u.ccmp.rx_pn[0])'), (FILS, 'i < 4 && o < n', 'i < 3 && o < n'), (FILS, 'i < 4 && o < n', 'i < 4'), (FILS, 'return o < n ? o : n;\n}', 'return o;\n}'), (FILS, '(u64)g[8] << 32 | ', ''), (FILS, 'g[6] >> 16, g[6] & 0xffff', 'g[6] >> 16, g[6]'),
  (FILS, 'sta ? (u32)sta->deflink.rx_stats.dropped : 0', '(u32)sta->deflink.rx_stats.dropped'),
  (FILS, 'g[11], g[12], (u64)', 'g[12], g[11], (u64)'), (WIFI, 'char text[448]; nw_wifi_rx_state', 'char text[320]; nw_wifi_rx_state'), (WIFI, 'if (o < n) o += nw_rx_group_text(b + o, n - o);', ''), (WIFI, 'lx_pump(); nw_wifi_control_outer();', 'lx_pump();'),
  (CONTROL, 'closing = item; nw_control_held += nw_wifi_where[2] > 1;', 'closing = item; nw_control_held += nw_wifi_where[2] > 1; nw_wifi_control_outer();'), (CONTROL, 'nw_control_held += nw_wifi_where[2] > 1;', ''), (CONTROL, 'nw_control_held += nw_wifi_where[2] > 1;', 'nw_control_held++;'),
  (CONTROL, 'budget < 16 && !closing;', 'budget < 16;'), (CONTROL, 'if (!closing && nw_wifi_control_pending())', 'if (nw_wifi_control_pending())'), (CONTROL, 'int pending = closing || ', 'int pending = '),
  (CONTROL, 'cancel_work_sync(&control_work); nw_wifi_control_outer(); }', 'cancel_work_sync(&control_work); }'), (CONTROL, 'closing = NULL; lx_free', 'lx_free'), (CONTROL, '  if (dispatch.closed) dispatch.closed(dispatch.context, item->session);\n  closing', '  closing'),
  (STANDBY, 'dark ? 10 : 0;', '(uint32_t)what & 10;'), (PROBE, 'nw_ath12k_power_save(uint32_t how);', 'nw_ath12k_power_save(bool on);'), (PROBE, 'if (save & 2) save |=', 'save |='), (PROBE, 'if (save & 2) save |= idle & 0xffff0000u;', ''),
  (PROBE, 'nw_ath12k_power_save(save & 0xffff0002u)', 'nw_ath12k_power_save(save)'), (PROBE, 'if (up && (changed & 0xffff0002u)) {', 'if (up && (changed & 2)) {'), (PROBE, 'if (up && (changed & 0xffff0002u)) {', 'if (changed & 0xffff0002u) {'),
  (PROBE, 'uint32_t save = up ? __atomic_load_n(&wuji_wifi_save, __ATOMIC_RELAXED) & idle : 0;', 'uint32_t save = __atomic_load_n(&wuji_wifi_save, __ATOMIC_RELAXED) & idle;'), (PROBE, 'if (now >= again) {stations', 'if (1) {stations'), (PROBE, '            again = 0;\n', ''),
  (PROBE, 'if (stations > 0) {', 'if (stations >= 0) {'), (PROBE, 'if (stations > 0) {', 'if (stations) {'), (PROBE, '} else changed &= 8;', '}'), (PROBE, '} else changed &= 8;', '} else changed = 0;'), (PROBE, 'save & 2, stations, save >> 16)', 'save & 2, stations, save)'),
  (PROBE, 'saving &= ~8u;', 'saving = 0;'), (PROBE, 'saving &= ~8u;', ';'),
]
def broken(k):
    f, a, b = BREAKS[k]; mine = f in (PROBE, STANDBY); path = PKG / f if mine else R / f; text = path.read_text(); assert text.count(a) == 1, (text.count(a), f, a)
    text = text.replace(a, b); why = None
    try: t = board(f'break{k}', {f: text}) if mine else driver(f'break{k}', others, {f: text}, base)[0]
    except SystemExit as e: return k, f'does not build: {e}', 'conflicting types' in str(e)
    for c in [('board',)] if mine else CASES[1:]:
        good, out = play(t, *([] if mine else c), limit=20)
        if not good: why = ' '.join(c) + ': ' + next((l.strip() for l in out.splitlines() if re.search('FAIL|ERROR|Assert', l)), 'it ended early')[:150]; break
    return k, why, bool(why)
def sizes():   # who asks for the row has room for all of it
    return {re.search(p, (R / f).read_text())[1] for f, p in ((WIFI, r'char text\[(\d+)\]; nw_wifi_rx_state'), ('out/wuji-src/src/nw_awdl_diag.h', r'char b\[(\d+)\];\n  lx_log\(6, "awdl: d%u stall'))}
if __name__ == '__main__':
    assert len(sizes()) == 1, sizes()
    others = objects(); t, base = driver('now', others); ok = True
    if '--break' in sys.argv:
        only = [int(x) for x in sys.argv[sys.argv.index('--break') + 1:]] or range(len(BREAKS))
        with ThreadPoolExecutor(JOBS) as p:
            for k, why, caught in p.map(broken, only):
                ok &= caught; print('ok  ' if caught else 'FAIL', k, Path(BREAKS[k][0]).name, repr(BREAKS[k][1][:70]), '->', repr(BREAKS[k][2][:50]), '|', why or 'NOT CAUGHT', flush=True)
        sys.exit(not ok)
    with ThreadPoolExecutor(JOBS) as p: done = list(p.map(lambda c: play(board('board')) if c == ('board',) else play(t, *c), CASES))
    for c, (good, text) in zip(CASES, done):
        ok &= good
        if '-v' in sys.argv or not good: print(text)
        print('ok  ' if good else 'FAIL', *c, f"({len(re.findall('^ok', text, re.M))} checks)")
    sys.exit(not ok)
