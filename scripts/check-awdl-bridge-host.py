#!/usr/bin/env python3
"""Host ASan/UBSan tests of the AWDL scheduler as patches/Ath12kWifi leaves it, and of the record of who asked for it.

The bridge (the component's src/nw_awdl_bridge.c) runs over a small firmware and cfg80211 (package/tests/awdl_bridge_world.h). Besides
the cases: the calls to the hardware of one long scenario, and what the bridge was told each time it asked how busy en0 is, are the same,
byte for byte, with the diagnostics and without them; and each change of the sources in BROKEN must make its case fail.

    ATH12K_WIFI_DIR=<Ath12kWifi checkout, its deps present> python3 scripts/check-awdl-bridge-host.py [--quick]

--quick leaves the changed sources out. The driver's scan event handling is tested when the checkout has been prepared and patched
(out/ath12k-src); ATH12K_SRC_DIR names another place for it. Everything goes to out/awdl-bridge-host."""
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

DIAG, BRIDGE, BOARD, CORE = 'src/nw_awdl_diag.h', 'src/nw_awdl_bridge.c', 'package/WifiAwdlDiag.h', 'package/WifiAwdlCore.h'
LOOK = '  nw_wifi_status_get(&link);\n'
# file, text (once in it), what it becomes, the case that must notice
BROKEN = [
    (BRIDGE, '  if (ev) awdl_diag_on();', '  awdl_diag_on();', 'off'),
    (BRIDGE, '  awdl_apply_config_if_needed();\n  struct nw_awdl_runtime *rt = READ_ONCE(g_awdl_rt);\n', '  awdl_apply_config_if_needed(); awdl_diag_on();\n  struct nw_awdl_runtime *rt = READ_ONCE(g_awdl_rt);\n', 'off'),
    (DIAG, '  return nw_awdl_is_action_frame(frame, len);', '  return awdl_diag_why(frame, len) == AWDL_WHY_OK;', 'off'),
    (DIAG, '  if (f[1] & 0x40u) return AWDL_WHY_PROT;\n', '', 'gates'),
    (DIAG, '  if (n > NW_AWDL_MAX_FRAME_LEN) return AWDL_WHY_LONG;\n', '', 'gates'),
    (DIAG, 'in[src][awdl_diag_why(frame, len)]++', 'in[0][awdl_diag_why(frame, len)]++', 'gates'),
    (DIAG, 'bad_fcs ? AWDL_WHY_FCS : AWDL_WHY_DECAP', 'bad_shape ? AWDL_WHY_DECAP : AWDL_WHY_FCS', 'gates'),
    (BRIDGE, '  awdl_diag_ended(reason);\n', '', 'rocs'),
    (BRIDGE, '    awdl_diag_filter(mode, rc);\n', '', 'rocs'),
    (BRIDGE, '    awdl_diag_refused(rc);\n', '', 'rocs'),
    (BRIDGE, 'awdl_diag_begin(desc->freq_mhz, rt->last_home_freq_mhz, dwell)', 'awdl_diag_begin(desc->freq_mhz, 0u, dwell)', 'rocs'),
    (DIAG, '      d->late++;\n', '', 'rocs'),
    (DIAG, ' r->fw = 2u; r->reason = (uint8_t)reason; ', ' ', 'rocs'),
    (DIAG, '  d->rocs--;\n', '', 'rocs'),
    (DIAG, 'd->end_ms && r->beacon == AWDL_DIAG_NEVER)', 'd->end_ms)', 'rocs'),
    (DIAG, 'd->end_ms && r->data == AWDL_DIAG_NEVER)', 'd->end_ms)', 'rocs'),
    (DIAG, 'uint64_t left = d->exit_ms ? d->exit_ms : now;', 'uint64_t left = now + 1u;', 'rocs'),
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
    (CORE, 'if (tlv[0] == 0x01u) {\n      n[', 'if (tlv[0] == 0x06u) {\n      n[', 'notes'),
    (CORE, ' == SHENG_AWDL_SVC_QUEUED &&\n               sheng_awdl_svc_allowed(st->svc_name, name_len)) {', ' == SHENG_AWDL_SVC_QUEUED) {', 'notes'),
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


def bridge(exe, src, flags=(), over=None):
    """awdl_bridge_host.c with the component at `src`; `over`: a directory whose files come first."""
    dirs = [d for d in (over and over / 'src', src / 'src', src / 'include', OUT / 'stub', OUT / 'coex' / src.name, TESTS) if d]
    return [*C, *flags, *(f'-I{d}' for d in dirs), TESTS / 'awdl_bridge_host.c', src / 'src/nw_p2p_awdl.c', src / 'src/nw_awdl_proto.c', '-o', exe]


def requests(exe, over=None):
    return [*CXX, *(f'-I{d}' for d in (over, ROOT / 'package', WIFI / 'include') if d), TESTS / 'awdl_requests_host.cpp', '-o', exe]


def function(text, start):
    at = text.index('\n' + start) + 1
    return text[at:text.index('\n}\n', at) + 3]


def coex_window(src, where):
    """What decides how busy en0 is, out of the component's nw_mainline.c, for awdl_bridge_world.h."""
    text = (src / 'src/nw_mainline.c').read_text()
    first, last = '#define NW_STA_ACTIVITY_WINDOW_MS ', 'static u64 sta_bulk_throughput_until_ms;\n'
    write(where / 'coex_window.inc', text[text.index(first):text.index(last) + len(last)] + function(text, 'static void sync_p2p_coex_locked(')
          + function(text, 'void nw_mainline_p2p_coex_get('))


def scan_events(wmi, name, flags=()):
    parts = ('static void ath12k_wmi_event_scan_started(', 'static void ath12k_wmi_event_scan_start_failed(', 'static void ath12k_wmi_event_scan_completed(',
             'static void ath12k_wmi_event_scan_bss_chan(', 'static void ath12k_wmi_event_scan_foreign_chan(',
             'static struct ath12k *ath12k_get_ar_on_scan_state(', 'static void ath12k_scan_event(')
    where = write(OUT / name / 'wmi_scan.inc', '\n'.join(function(wmi, p) for p in parts)).parent
    built = run([*C, *flags, f'-I{where}', TESTS / 'awdl_scan_events_host.c', '-o', where / 'test'])
    if built.returncode:
        raise SystemExit(f'{built.stderr}FAIL: awdl_scan_events_host.c does not build')
    return run([where / 'test'])


def main():
    quick = '--quick' in sys.argv[1:]
    if not (WIFI / BRIDGE).is_file():
        raise SystemExit(f'{WIFI}: no Ath12kWifi checkout (ATH12K_WIFI_DIR)')
    plain, patched = WIFI, OUT / 'patched'
    must([sys.executable, ROOT / 'patches/Ath12kWifi/apply.py', '--src-only', WIFI, patched])
    for name in ('lx_pci.h', 'lx_os.h', 'net/cfg80211.h', 'cfg80211/core.h', 'cfg80211/rdev-ops.h'):
        write(OUT / 'stub' / name, '')
    texts = {DIAG: (patched / DIAG).read_text(), BRIDGE: (patched / BRIDGE).read_text(), BOARD: (ROOT / BOARD).read_text(), CORE: (ROOT / CORE).read_text()}
    for src in (plain, patched):
        coex_window(src, OUT / 'coex' / src.name)
    flags = ['-DWUJI_DIAG']
    must(bridge(OUT / 'bridge', patched, flags)); must(bridge(OUT / 'bridge-plain', plain)); must(requests(OUT / 'requests'))
    cases = [(OUT / 'bridge', c) for c in ('off', 'gates', 'rocs', 'runtimes', 'stall', 'text')] + [(OUT / 'requests', 'notes')]
    exe_of = {case: exe for exe, case in cases}
    with ThreadPoolExecutor(max_workers=min(8, os.cpu_count() or 2)) as pool:
        for exe, case, result in pool.map(lambda c: (*c, run([*c])), cases):
            if result.returncode:
                raise SystemExit(f'{result.stdout}{result.stderr}FAIL: {exe.name} {case}')
            print(result.stdout, end='')
        for exe in ('bridge', 'bridge-plain'):
            print(run([OUT / exe, 'trace', OUT / f'{exe}.trace'], check=True).stderr, end='')
        if (OUT / 'bridge.trace').read_bytes() != (OUT / 'bridge-plain.trace').read_bytes():
            raise SystemExit('FAIL: the diagnostics change what the hardware is told (bridge.trace, bridge-plain.trace)')
        if (OUT / 'bridge.trace.coex').read_bytes() != (OUT / 'bridge-plain.trace.coex').read_bytes():
            raise SystemExit('FAIL: the diagnostics change how busy en0 looks (bridge.trace.coex, bridge-plain.trace.coex)')
        print(f'PASS: the bridge is told the same about en0 ({len((OUT / "bridge.trace.coex").read_text().splitlines())} questions)')
        print(f'PASS: the hardware is told the same with and without the diagnostics ({len((OUT / "bridge.trace").read_text().splitlines())} calls)')

        wmi = (ATH12K / 'wmi.c').read_text() if (ATH12K / 'wmi.c').is_file() else ''
        if 'nw_awdl_scan_fw_event' in wmi:
            result = scan_events(wmi, 'wmi')
            if result.returncode:
                raise SystemExit(f'{result.stdout}{result.stderr}FAIL: scan events')
            print(result.stdout, end='')
            for i, (old, new) in enumerate([('if (!ar || ar->scan.is_roc) {', 'if (ar && ar->scan.is_roc) {'), ('if (!ar || ar->scan.is_roc) {', 'if (1) {')]):
                if wmi.count(old) != 1 or not scan_events(wmi.replace(old, new), f'wmi-broken{i}').returncode:
                    raise SystemExit(f'FAIL: scan events still pass with: {new}')
        else:
            print(f'SKIP: scan events: {ATH12K} is not a prepared and patched ath12k (tools/prepare.sh, then patches/Ath12kWifi/apply.py)')
        if quick:
            return

        def broken(numbered):
            n, (name, old, new, case) = numbered
            if texts[name].count(old) != 1:
                return f'{name}: {texts[name].count(old)} times, not once: {old!r}'
            over = OUT / f'broken{n}'
            exe = over / 'test'
            # both files of the pair: an #include "" looks beside the file that has it first, and the last run's are still there
            for f in (BOARD, CORE) if name in (BOARD, CORE) else (DIAG, BRIDGE):
                write(over / (Path(f).name if name in (BOARD, CORE) else f), texts[f].replace(old, new) if f == name else texts[f])
            built = run(requests(exe, over) if name in (BOARD, CORE) else bridge(exe, patched, [*flags, '-Wno-error'], over))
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
