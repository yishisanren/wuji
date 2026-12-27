// SPDX-License-Identifier: MIT
// Board power transitions for held requests and the platform callback.
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <machine/machine_routines.h>
#include <string.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/sched.h>
#include <pexpert/pexpert.h>
#include "BootResetCore.h"
#include "WujiLog.h"
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
#include "BootPower.h"
#endif

// Physical windows from the sheng devicetree (spmi@c400000 reg, reg-names core/chnls/obsrvr/cnfg).
enum {SpmiCore = 0xc400000, SpmiCoreSize = 0x3000, SpmiObsrvr = 0xc440000, SpmiChnls = 0xc500000, SpmiCnfg = 0xc42d000, SpmiCnfgSize = 0x4000};
enum {PsciVersion = 0x84000000u, PsciFeatures = 0x8400000au, PsciSystemReset = 0x84000009u, PsciSystemReset2_32 = 0x84000012u,
      PsciSystemReset2_64 = 0xc4000012u};

// SMCCC call with two arguments; x0 and x2 come back (the Gunyah watchdog's status reports the time since the last ping in x2).
static uint64_t smc2(uint64_t fid, uint64_t a1, uint64_t a2, uint64_t *r2) {
  register uint64_t x0 __asm__("x0") = fid, x1 __asm__("x1") = a1, x2 __asm__("x2") = a2, x3 __asm__("x3") = 0;
  __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) :: "memory", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13",
                   "x14", "x15", "x16", "x17");
  if (r2) *r2 = x2;
  return x0;
}

static uint64_t psci(uint64_t fid, uint64_t a1) {
  register uint64_t x0 __asm__("x0") = fid, x1 __asm__("x1") = a1, x2 __asm__("x2") = 0, x3 __asm__("x3") = 0;
  __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) :: "memory", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13",
                   "x14", "x15", "x16", "x17");
  return x0;
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
static int platform_off_available, platform_reset_available;
static int platform_power_invoke(uint32_t fid) {
  const int64_t status = (int64_t)psci(fid, 0);
  // A completed PSCI transition never returns to this kernel.
  IOLog("[power] PSCI %x returned %lld\n", fid, (long long)status);
  return -1;
}
extern int wuji_power_latch(int halt);
void boot_reset_watchdog_stop(void);
void boot_reset_finish(int off) __attribute__((noreturn));

// Also called from the deadline handler. Never go back to the disk: slot 0 may be locked.
void boot_reset_finish(int off) {
  static unsigned entered;
  if (!__atomic_exchange_n(&entered, 1, __ATOMIC_ACQ_REL)) {
    boot_reset_watchdog_stop();
    if (off) {
      const int rc = (int32_t)psci(BootPowerOff, 0);
      IOLog("[power] SYSTEM_OFF returned %d, resetting\n", rc);
    }
    if ((int32_t)psci(PsciFeatures, PsciSystemReset2_64) >= 0) (void)psci(PsciSystemReset2_64, 0);
    (void)psci(BootPowerReset, 0);
    IOLog("[power] reset returned, waiting for watchdog\n");
  }
  for (;;) __asm__ volatile("wfe");
}
extern void wuji_torch_restart(void);   // WujiTorch.c
static int platform_halt_restart(unsigned type) {
  const int halt = type == kPEHaltCPU || type == kPEUPSDelayHaltCPU;
  if (halt || type == kPERestartCPU) {
    if (wuji_power_latch(halt)) {
      for (;;) __asm__ volatile("wfe");  // the owner is already finishing
    }
    boot_reset_watchdog_stop();
    wuji_torch_restart();
    if (halt) {
      if (!platform_off_available) IOLog("[power] SYSTEM_OFF unsupported, resetting\n");
      boot_reset_finish(platform_off_available);
    }
    if (platform_reset_available) (void)platform_power_invoke(BootPowerReset);
    boot_reset_finish(0);
  }
  IOLog("[power] platform request %u off=%d reset=%d\n", type,
        platform_off_available, platform_reset_available);
  return boot_power_dispatch(type, platform_off_available, platform_reset_available,
                             platform_power_invoke);
}
void boot_reset_install_platform(void) {
  platform_off_available = (int32_t)psci(PsciFeatures, BootPowerOff) >= 0;
  platform_reset_available = (int32_t)psci(PsciFeatures, BootPowerReset) >= 0;
  int (*expected)(unsigned) = NULL;
  const int installed = __atomic_compare_exchange_n(&PE_halt_restart, &expected,
      platform_halt_restart, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
  IOLog("[power] platform handler %s off=%d reset=%d\n",
        installed ? "installed" : "retained", platform_off_available, platform_reset_available);
}
#endif

// ml_io_map hands out permanent mappings (io_submap, KMA_PERMANENT) that ml_io_unmap cannot free: its kmem_free on kernel_map panics with the
// map lock held (int-105 hung launchd that way). Mappings that are unmapped again must be unmappable ones (flags 7 = VM_WIMG_IO).
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, uint32_t flags);
static volatile uint32_t *map(uint64_t phys, uint64_t size) {return (volatile uint32_t *)ml_io_map_unmappable((vm_offset_t)phys, (vm_size_t)size, 7);}

struct reset_maps {
  struct br_arbiter a;
  struct br_found f;
  volatile uint32_t *obs, *chn;
  uint64_t obs_size, chn_size;
  int find;   // br_find's result, -1 before it ran
};
static void unmap_all(struct reset_maps *m) {
  if (m->a.core) ml_io_unmap((vm_offset_t)m->a.core, SpmiCoreSize);
  if (m->a.cnfg) ml_io_unmap((vm_offset_t)m->a.cnfg, SpmiCnfgSize);
  if (m->obs) ml_io_unmap((vm_offset_t)m->obs, (vm_size_t)m->obs_size);
  if (m->chn) ml_io_unmap((vm_offset_t)m->chn, (vm_size_t)m->chn_size);
  memset(m, 0, sizeof *m);
}
// Maps the arbiter, finds the SDAM's APID and maps its observer (and, when asked, read/write) channels. 0 = ready.
static int open_maps(struct reset_maps *m, int want_write) {
  memset(m, 0, sizeof *m);
  m->find = -1;
  m->a.ee = 0;   // qcom,ee = <0>
  m->a.core = map(SpmiCore, SpmiCoreSize);
  m->a.cnfg = map(SpmiCnfg, SpmiCnfgSize);
  if (!m->a.core || !m->a.cnfg) return 1;
  m->find = br_find(&m->a, &m->f);
  if (m->find) return 2;
  m->obs_size = ((uint64_t)BR_OBS_APID_STRIDE * ((uint64_t)m->f.apid + 1) + 0xfff) & ~0xfffull;
  m->obs = map(SpmiObsrvr, m->obs_size);
  if (!m->obs) return 3;
  if (want_write) {
    m->chn_size = (uint64_t)BR_CHNL_APID_STRIDE * ((uint64_t)m->f.apid + 1);
    m->chn = map(SpmiChnls, m->chn_size);
    if (!m->chn) return 4;
  }
  return 0;
}

// The arbiter and the SDAM cell, read only. Fills text; returns 0 when the cell can be written (version known, APID found, owned by this EE).
int boot_reset_probe(char *text, unsigned cap) {
  const uint64_t ver = psci(PsciVersion, 0);
  const int64_t f_reset = (int64_t)psci(PsciFeatures, PsciSystemReset), f2_32 = (int64_t)psci(PsciFeatures, PsciSystemReset2_32),
                f2_64 = (int64_t)psci(PsciFeatures, PsciSystemReset2_64);
  // wuji (SM8850): the SPMI arbiter and SDAM facts above are SM8550's and unverified here, and wuji returns to Android
  // through PSCI alone; an arbiter transaction at BootLog's start lined up with the hangs right after storage start.
  // reset-probe=1 runs it anyway.
  uint32_t spmi = 0;
  PE_parse_boot_argn("reset-probe", &spmi, sizeof spmi);
  if (spmi != 1) {
    snprintf(text, cap, "psci v%x reset=%lld reset2_32=%lld reset2_64=%lld | spmi not probed (wuji)", (unsigned)ver,
             (long long)f_reset, (long long)f2_32, (long long)f2_64);
    return 1;
  }
  struct reset_maps m;
  uint8_t cell = 0xff;
  int open_rc = open_maps(&m, 0), read_rc = -1;
  if (!open_rc) read_rc = br_read8(m.obs, &m.a, m.f.apid, BR_REBOOT_CELL, &cell);
  const int writable = !open_rc && !read_rc && m.f.owner == m.a.ee;
  snprintf(text, cap, "psci v%x reset=%lld reset2_32=%lld reset2_64=%lld | spmi v%08x apids=%u open=%d find=%d apid=%d owner=%d sdam48=%02x read=%d ok=%d",
           (unsigned)ver, (long long)f_reset, (long long)f2_32, (long long)f2_64, m.a.core ? m.f.version : 0, m.a.core ? m.f.apids : 0, open_rc,
           m.find, m.find ? -1 : m.f.apid, m.find ? -1 : m.f.owner, cell, read_rc, writable);
  unmap_all(&m);
  return writable ? 0 : 1;
}

// Writes "bootloader" into the reboot-reason cell and verifies it, without restarting. Done once early in an unattended run, it sends every
// later restart to fastboot: the timed one below, a watchdog bite, or a long press of the power key.
int boot_reset_mark_bootloader(char *text, unsigned cap) {
  struct reset_maps m;
  uint8_t before = 0xff, after = 0xff;
  int rc = open_maps(&m, 1);
  if (rc) {snprintf(text, cap, "mark refused: open=%d find=%d", rc, m.find); unmap_all(&m); return rc;}
  if (m.f.owner != m.a.ee) {snprintf(text, cap, "mark refused: apid %d is owned by EE %d", m.f.apid, m.f.owner); unmap_all(&m); return 5;}
  rc = br_set_bootloader(m.obs, m.chn, &m.a, m.f.apid, &before, &after);
  snprintf(text, cap, "mark: cell %02x -> %02x rc=%d", before, after, rc);
  unmap_all(&m);
  return rc ? 10 + rc : 0;
}

// Gunyah accepts watchdog timeouts up to 32000 ms. Firmware hands over an armed 30000 ms timer;
// this kernel pings it every 10 s until the unattended deadline, in seconds of uptime as wuji-autoreset= counts them: the last resort when the
// thread that should have reset the tablet by then is stuck. A zero deadline keeps it running.
_Static_assert(BR_WDT_TIMEOUT_MS <= 32000, "Gunyah watchdog timeout exceeds the hypervisor limit");
volatile int32_t boot_reset_wdt_stats[5];   // [0] status call result, [1] set-time result, [2] enable result, [3] pings taken, [4] refused
static uint32_t wdt_deadline;
static unsigned wdt_stopped;
static unsigned wdt_pinging;   // 1 while wdt_thread pings
// The one way into the reset: a guard that ran out, the low battery, "reset" on the serial port and reboot(2) (all three through
// wuji_autoreset_note_reboot), the unattended deadline, a panic. Any context, no lock.
void boot_reset_watchdog_stop(void) {
  __atomic_store_n(&wdt_stopped, 1, __ATOMIC_RELEASE);
}
static uint64_t watchdog_ticks(void) {
  uint64_t value;
  __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(value));
  return value;
}
static uint64_t wdt_frequency(void) {
  uint64_t f = 0;
  __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
  return f ? f : 19200000;
}
static uint64_t guards[BR_GUARDS];
// One ping: 0 once the hypervisor has taken it, and only that counts as one.
static uint64_t wdt_taken_at;
static int32_t wdt_ping(void) {
  const int32_t rc = (int32_t)smc2(BR_WDT_PING, 0, 0, NULL);
  const unsigned n = rc ? 4 : 3;
  boot_reset_wdt_stats[n] = boot_reset_wdt_stats[n] + 1;
  if (!rc) __atomic_store_n(&wdt_taken_at, watchdog_ticks(), __ATOMIC_RELEASE);
  return rc;
}
// Seconds since the hypervisor last took a ping, ~0 before the first.
uint32_t boot_reset_watchdog_ago(void) {
  const uint64_t at = __atomic_load_n(&wdt_taken_at, __ATOMIC_ACQUIRE);
  return at ? (uint32_t)((watchdog_ticks() - at) / wdt_frequency()) : ~0u;
}
// The watchdog is ours, its thread pings, and the hypervisor has taken a ping within the last S seconds.
int boot_reset_watchdog_alive(uint32_t s) {
  return __atomic_load_n(&wdt_pinging, __ATOMIC_ACQUIRE) && !__atomic_load_n(&wdt_stopped, __ATOMIC_ACQUIRE) && !boot_reset_wdt_stats[2] &&
         boot_reset_watchdog_ago() < s;
}
// Arms one of the guards for so many seconds from now, 0 disarms it; the other guards stay as they are. Any context. The reset comes at most
// 15 s after the guard has run out (the thread below looks every 10 s, then asks for an orderly one), 40 s if only the watchdog is left.
// What it returns: BootResetCore.h.
int boot_reset_guard(unsigned which, uint32_t seconds) {
  if (which >= BR_GUARDS || seconds > 86400) return BR_GUARD_INVALID;
  if (seconds && !__atomic_load_n(&wdt_pinging, __ATOMIC_ACQUIRE) && !br_guard_over(guards, &wdt_stopped, watchdog_ticks)) return BR_GUARD_NOBODY;
  return br_guard_set(guards, &wdt_stopped, which, seconds * wdt_frequency(), watchdog_ticks);
}
// Seconds left of that guard, 0 for none.
uint32_t boot_reset_guard_left(unsigned which) {
  const uint64_t at = which < BR_GUARDS ? __atomic_load_n(&guards[which], __ATOMIC_ACQUIRE) : 0, now = watchdog_ticks();
  return at > now ? (uint32_t)((at - now) / wdt_frequency()) + 1 : 0;
}
extern void wuji_autoreset_note_reboot(void) __attribute__((weak_import));   // kern_xxx.c (patch 0037)
static uint64_t uptime_s(void) {
  uint64_t ns = 0;
  absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
  return ns / 1000000000;
}
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
// Seconds of uptime until wdt_thread's deadline, ~0 without one. Asleep, uptime stands still.
uint32_t boot_reset_deadline_left(void) {
  const uint64_t now = uptime_s();
  return !wdt_deadline ? ~0u : now < wdt_deadline ? (uint32_t)(wdt_deadline - now) : 0;
}
#endif
static void wdt_thread(void *arg, wait_result_t wr) {
  (void)arg; (void)wr;
  thread_set_thread_name(current_thread(), "boot_watchdog");
  __atomic_store_n(&wdt_pinging, 1, __ATOMIC_RELEASE);
  uint64_t before = 0;   // the counter as the last wait began, of ms
  unsigned slept = 0;
  // The guards before the ping: one that has run out gets no further 30 s.
  while (!br_guard_over(guards, &wdt_stopped, watchdog_ticks) && (!wdt_deadline || uptime_s() < wdt_deadline)) {
    const unsigned ms = br_guard_sleep_ms(guards, watchdog_ticks(), wdt_frequency());
    if (!ms) continue;   // run out, or disarmed, just now
    const uint64_t now = watchdog_ticks();
    if (slept && !br_counter_moved(before, now, slept, wdt_frequency())) {
      WUJI_LOG("watchdog: the counter stands still (%llu after %u ms): no more pings\n", (unsigned long long)(now - before), slept);
      break;
    }
    before = now;
    slept = ms;
    wdt_ping();
    IOSleep(ms);
  }
  boot_reset_watchdog_stop();   // no ping from here on, whatever the reason: no guard is armed or disarmed any more
  if (br_guard_first(guards) == BR_GUARD_LATCHED && &wuji_autoreset_note_reboot) wuji_autoreset_note_reboot();
  // For sleep-trial.sh, after the reset has been asked for: whose guard it was.
  if (__atomic_load_n(&guards[BR_GUARD_SLEEP], __ATOMIC_ACQUIRE) == BR_GUARD_LATCHED) WUJI_LOG("wuji sleep: its time is up\n");
  __atomic_store_n(&wdt_pinging, 0, __ATOMIC_RELEASE);
}
// Platform sleep (WujiSleep.cpp, through ArmCpu's board tick every 10 s): the ping wdt_thread cannot send while the system sleeps, sent
// from the boot core with interrupts masked. Nothing unless that thread is pinging (the watchdog taken over, not stopped, its deadline
// not passed) and no guard has run out. 0 taken, 1 a guard has run out, 2 nobody pings any more, 3 the counter has not moved since the last
// one, else the hypervisor's refusal.
int boot_reset_watchdog_ping(void) {
  if (br_guard_over(guards, &wdt_stopped, watchdog_ticks)) return br_guard_first(guards) == BR_GUARD_LATCHED ? 1 : 2;
  if (!__atomic_load_n(&wdt_pinging, __ATOMIC_ACQUIRE)) return 2;
  if (watchdog_ticks() <= __atomic_load_n(&wdt_taken_at, __ATOMIC_ACQUIRE)) return 3;
  return wdt_ping();
}
int boot_reset_watchdog(uint32_t deadline, char *text, unsigned cap) {
  uint64_t since = 0;
  const int64_t status = (int64_t)smc2(BR_WDT_STATUS, 0, 0, &since);
  boot_reset_wdt_stats[0] = (int32_t)status;
  if (status != 0) {snprintf(text, cap, "watchdog: status %lld, not armed", (long long)status); return 1;}
  uint32_t inherited = 0;
  PE_parse_boot_argn("uefi-watchdog", &inherited, sizeof inherited);
  if (inherited) {
    boot_reset_wdt_stats[1] = (int32_t)smc2(BR_WDT_PING, 0, 0, NULL);
  } else {
    smc2(BR_WDT_CONTROL, BR_WDT_DISABLE, 0, NULL);
    boot_reset_wdt_stats[1] = (int32_t)smc2(BR_WDT_SET_TIME, BR_WDT_TIMEOUT_MS, BR_WDT_TIMEOUT_MS, NULL);
  }
  if (boot_reset_wdt_stats[1]) {snprintf(text, cap, "watchdog: prepare %d", boot_reset_wdt_stats[1]); return 2;}
  boot_reset_wdt_stats[2] = inherited ? 0 : (int32_t)smc2(BR_WDT_CONTROL, BR_WDT_ENABLE, 0, NULL);
  if (boot_reset_wdt_stats[2]) {snprintf(text, cap, "watchdog: enable %d", boot_reset_wdt_stats[2]); return 4;}
  wdt_deadline = deadline;
  // A reset four hours away is soon enough for a system that hangs. A day is not: BR_GUARD_DEADMAN. Not on an image that sleeps: it would run out in there.
  uint32_t sleeps = 0;
  if (deadline > 14430 && (!PE_parse_boot_argn("wuji-sleep", &sleeps, sizeof sleeps) || !sleeps))
    __atomic_store_n(&guards[BR_GUARD_DEADMAN], watchdog_ticks() + 3600 * wdt_frequency(), __ATOMIC_RELEASE);
  thread_t thread;
  if (kernel_thread_start_priority(wdt_thread, NULL, MAXPRI_KERNEL, &thread) != KERN_SUCCESS) {snprintf(text, cap, "watchdog: no thread"); return 3;}
  thread_deallocate(thread);
  snprintf(text, cap, "watchdog: armed=1 inherited=%u timeout=%u ms deadline=%us last-ping=%llu ms", inherited,
           BR_WDT_TIMEOUT_MS, deadline, (unsigned long long)since);
  return 0;
}

// Writes "bootloader" into the reboot-reason cell, verifies it, then PSCI SYSTEM_RESET. Returns only when something refused (text says what);
// the cell is left as it was in every refusal before the write.
int boot_reset_bootloader(char *text, unsigned cap) {
  struct reset_maps m;
  uint8_t before = 0xff, after = 0xff;
  int rc = open_maps(&m, 1);
  if (rc) {
    snprintf(text, cap, "reset refused: open=%d find=%d", rc, m.find);
    unmap_all(&m);
    return rc;
  }
  if (m.f.owner != m.a.ee) {
    snprintf(text, cap, "reset refused: apid %d is owned by EE %d", m.f.apid, m.f.owner);
    unmap_all(&m);
    return 5;
  }
  rc = br_set_bootloader(m.obs, m.chn, &m.a, m.f.apid, &before, &after);
  snprintf(text, cap, "reset: cell %02x -> %02x rc=%d", before, after, rc);
  unmap_all(&m);
  if (rc) return 10 + rc;
  psci(PsciSystemReset, 0);
  return 99;   // SYSTEM_RESET returned
}
