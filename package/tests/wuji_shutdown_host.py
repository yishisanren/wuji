#!/usr/bin/env python3
"""Run with a macos-series XNU directory, package directory and scratch directory."""
from pathlib import Path
import subprocess, sys

xnu, pkg, out = map(Path, sys.argv[1:4])
def part(src, a, b):
    start = src.index(a)
    return src[start:src.index(b, start + len(a))]

pm = (xnu/'iokit/Kernel/IOPMrootDomain.cpp').read_text()
owner = part(pm, 'enum { kWujiOwnerNone', '#endif')
owner += part(pm, 'extern "C" bool\nwuji_sleep_own(', '\nIOReturn\nIOPMrootDomain::wujiSleepSystem')
if 'wuji_shutdown_claim(' in pm:
    owner += part(pm, 'extern "C" bool\nwuji_shutdown_claim(', '\n/* wuji: returns only as the owner.')
(out/'ownership.inc').write_text(owner.replace('extern "C" ', ''))
# The real normal PM entry after early claims, including the arm64 owner wait.
normal = part(pm, 'static void\nwujiShutdownOwns(void)', '\n#endif')
normal += '\n' + part(pm, 'static void\nIOPMRootDomainWillShutdown(void)', '\nextern "C" IONotifier')
normal = normal.replace('#if defined(__arm64__)', '#if 1').replace('IOService::willShutdown();','++notifications;')
(out/'normal.inc').write_text(normal)
k = (xnu/'bsd/kern/kern_xxx.c').read_text()
p = (pkg/'BootReset.c').read_text()
u = (xnu/'bsd/dev/wuji_ufs.c').read_text()
code = part(p, 'enum {PsciVersion', '// SMCCC') + part(p, 'static int platform_off_available', 'void boot_reset_install_platform')
# Include the actual stop routine. Direct watchdog control in these paths must never compile here.
stop = part(p, 'void boot_reset_watchdog_stop(void) {', 'static uint64_t watchdog_ticks')
code += stop.replace('void boot_reset_watchdog_stop(void) {', 'static void real_stop(void) {')
code += part(u, 'static void\nwuji_log_flush(boolean_t final)', '/* wuji_log_lock held.') + part(u, '\nvoid\nwuji_log_flush_emergency(void)', '/*\n * 0055:')
pos = u.index('wuji_log_flush_final(void);')
code += u[u.rfind('\n',0,pos)+1:u.index('static void\nwuji_log_thread',pos)]
if "WUJI_NONE" in k: code += part(k, "enum { WUJI_NONE", "void wuji_snapshot(void);")
code += part(k, 'volatile int wuji_snapshot_taken;\nstatic ', 'static uint64_t\nwuji_psci')
code += part(k, 'void\nwuji_snapshot(void)', '/* 0051:') + '}\n'
code += part(k, 'static uint64_t\nwuji_uptime_ns', 'int\nsys_panic_with_data')
code = code.replace('__asm__ volatile ("wfe");','finish(WAIT);').replace('__asm__ volatile("wfe");','finish(WAIT);')
code = code.replace('__attribute__((weak_import))','')
if len(sys.argv) == 6:
    old, new = sys.argv[4:6]
    assert old in code
    code = code.replace(old, new, 1)
(out/'power.inc').write_text(code)
exe = out/'shutdown'
subprocess.run(['cc','-std=gnu11','-Wall','-Werror','-Wno-address','-Wno-format','-Wno-unused-function','-Wno-unused-variable','-Wno-unused-parameter',
                '-I',pkg,'-I',out,Path(__file__).with_suffix('.c'),'-o',exe],check=True)
sys.exit(subprocess.run([exe]).returncode)
