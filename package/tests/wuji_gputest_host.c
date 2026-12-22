// Host test of WujiGpuTest.h and of WujiGpu.c's three voting threads; run it with wuji_gputest_host.sh, which cuts them out.
#include <errno.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#undef ENOTSUP
#define ENOTSUP 45
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s: %s\n", __FILE__, __LINE__, test_name, #x); dump(); exit(1); } } while (0)
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define NSEC_PER_MSEC 1000000ull
#define NSEC_PER_SEC 1000000000ull
#define THREAD_UNINT 0
#define THREAD_AWAKENED 0
#define THREAD_CONTINUE_NULL NULL
typedef int wait_result_t;

// ---- the world: one clock, a GMU that acks or not, a ring, sensors
static const char *test_name = "";
static uint64_t now_ns, end_ns, deadline_ns;
static jmp_buf done;
static struct sent { uint64_t ms; uint32_t perf, bw; bool locked, empty; } sent[20000];
static unsigned nsent, lose_from, lose_only, stops, lost_lines;   // votes not acked: from the lose_from-th on, or the lose_only-th
static bool locked, frozen, print_log;
static uint32_t gpu_seqno, retired, busy_percent;
static uint64_t busy_ticks, retire_at_ms;                                // work in hand until then
static void (*on_ms)(uint64_t ms);
static char last_log[600];
static int gpu_lock, gpu_dcvs_chan;
static uint32_t gpu_dcvs_kick, gpu_wf, gpu_fixed_perf = 9, gpu_fixed_bw = 2;
static uint64_t gpu_frame_longest_abs;
static bool gpu_gov_frames;
uint32_t pandora_gpu_thermal_top, pandora_gpu_body_top;
static const uint32_t gpu_ddr_kbps[12];
volatile int32_t wuji_cpu_thermal_now[4], native_battery_stats[16];
static void dump(void) {
  for (unsigned i = nsent > 12 ? nsent - 12 : 0; i < nsent; i++) fprintf(stderr, "  vote %u at %llu ms: %#x %#x\n", i + 1, (unsigned long long)sent[i].ms, sent[i].perf, sent[i].bw);
  fprintf(stderr, "  last line: %s", last_log);
}
static void say(const char *f, ...) {
  va_list ap; va_start(ap, f); vsnprintf(last_log, sizeof last_log, f, ap); va_end(ap);
  stops += strstr(last_log, "GT stop") != NULL; lost_lines += strstr(last_log, "VOTE LOST") != NULL;
  if (print_log) printf("[%9.3f] %s", now_ns / 1e9, last_log);
}
#define GPU_LOG(...) say(__VA_ARGS__)
static void pass(uint64_t to) {
  while (now_ns < to) {
    now_ns += NSEC_PER_MSEC;
    busy_ticks += 192 * busy_percent;     // 19200 XO ticks a ms
    const uint64_t ms = now_ns / NSEC_PER_MSEC;
    if (ms % 100 == 0 && !frozen) wuji_cpu_thermal_now[3]++;
    if (retire_at_ms && ms >= retire_at_ms) { retired = gpu_seqno; retire_at_ms = 0; }
    if (on_ms) on_ms(ms);
    if (now_ns >= end_ns) longjmp(done, 1);
  }
}
static void gpu_sleep(unsigned ms) { pass(now_ns + ms * NSEC_PER_MSEC); }
static uint64_t mach_absolute_time(void) { return now_ns; }
static void absolutetime_to_nanoseconds(uint64_t a, uint64_t *n) { *n = a; }
static void clock_interval_to_deadline(uint32_t n, uint64_t scale, uint64_t *d) { *d = now_ns + n * scale; }
static int assert_wait_deadline(void *c, int i, uint64_t d) { deadline_ns = d; return 0; }
static void thread_block(void *c) { pass(deadline_ns); }
static void *current_thread(void) { return NULL; }
static void clear_wait(void *t, int r) { deadline_ns = now_ns; }
static void lck_mtx_lock(int *l) { locked = true; }
static void lck_mtx_unlock(int *l) { locked = false; }
static uint32_t gpu_retired(void) { return retired; }
static uint64_t gpu_busy_ticks(void) { return busy_ticks; }
static void gpu_fault_check(void) {}
static uint32_t gmu_rd(uint32_t r) { return 0; }
static void gmu_wr(uint32_t r, uint32_t v) {}
static uint32_t gr(uint32_t r) { return 1; }
static uint32_t *hfi_q(unsigned q) { static uint32_t h[3][12]; return h[q]; }
static void hfi_inval(const void *p, size_t n) {}
static bool hfi_send(uint32_t id, uint32_t *m, uint32_t n) {
  CHECK(id == 30 && n == 4 && m[1] == 1 && nsent < sizeof sent / sizeof sent[0]);
  sent[nsent++] = (struct sent){now_ns / NSEC_PER_MSEC, m[2], m[3], locked, retired == gpu_seqno};
  const bool ok = (!lose_from || nsent < lose_from) && nsent != lose_only;
  gpu_sleep(ok ? 1 : 1000);
  return ok;
}
static bool PE_parse_boot_argn(const char *n, void *v, int s) { return false; }
struct sysctl_oid;
struct sysctl_req { const int *newptr; };
#define SYSCTL_HANDLER_ARGS (struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
#define SYSCTL_DECL(x) struct sysctl_oid
#define SYSCTL_PROC(...) struct sysctl_oid
static int sysctl_handle_int(struct sysctl_oid *o, void *a, int b, struct sysctl_req *r) { *(int *)a = *r->newptr; return 0; }
#define weak_import unused
#include "tables.inc"
#include "defines.inc"
#define printf(...) say(__VA_ARGS__)
#include "threads.inc"
#undef printf

static int put(uint32_t v) { const int i = (int)v; struct sysctl_req r = {&i}; return wuji_gpu_test(NULL, NULL, 0, &r); }
#define V(a, ad, b, bd, every) ((a) | (ad) << 5 | (b) << 9 | (bd) << 14 | (uint32_t)(every) << 18)
static void run(const char *name, void (*thread)(void *, int), uint64_t ms, void (*events)(uint64_t)) {
  test_name = name;
  now_ns = 5 * NSEC_PER_SEC; end_ns = now_ns + ms * NSEC_PER_MSEC; on_ms = events;
  nsent = stops = lost_lines = 0; locked = false; gpu_level_unknown = false; gt_state = GT_OFF; gt_mail = 0; gt_cap = 0;
  gpu_dcvs_kick = 0;
  if (!setjmp(done)) { thread(NULL, 0); CHECK(!"the thread returned"); }
  on_ms = NULL;
}
static void good(void) {   // everything readable and cool; the previous test's guard hold is over, because the look count jumps
  frozen = false; lose_from = lose_only = 0; busy_percent = 0; gpu_seqno = retired = 100; retire_at_ms = 0; pandora_gpu_thermal_top = pandora_gpu_body_top = 0;
  wuji_cpu_thermal_now[2] = 450; wuji_cpu_thermal_now[3] += 7;
  native_battery_stats[0] = 4; native_battery_stats[1] = 85; native_battery_stats[4] = 3000; native_battery_stats[5] = 1;
}
#define AT(s) (ms == 5000 + (uint64_t)((s) * 1000))

// ---- the value: every one of the 2^27, against the device tree's numbers written out again
static void test_values(void) {
  static const uint8_t lo[19] = {0, 1, 1, 1, 1, 1, 1, 2, 2, 2, 3, 3, 5, 6, 6, 8, 8, 10, 11}, hi[19] = {0, 1, 2, 2, 2, 2, 2, 5, 5, 5, 7, 7, 8, 9, 9, 10, 10, 11, 11};
  test_name = "values";
  struct gt_req r;
  unsigned long taken = 0;
  for (uint32_t v = 0; v < 1u << 27; v++) {
    const uint32_t a = v & 31, ad = v >> 5 & 15, b = v >> 9 & 31, bd = v >> 14 & 15, t = v >> 18 & 63, over = v >> 26;
#define DDR(l, d) ((l) >= 1 && (l) <= 18 && (d) >= lo[l] && (over ? (d) == 5 : (d) <= hi[l]))
    const bool ok = a <= 18 && DDR(a, ad) && (b ? b <= 18 && DDR(b, bd) && t >= 2 : bd == 0 && t == 0);
    if (gt_parse(v, &r) != ok) { fprintf(stderr, "value %#x: want %d\n", v, ok); exit(1); }
    if (ok) { taken++; if (r.s[0].level != a || r.s[0].ddr != ad || r.s[1].level != b || r.every_ms != t * 100) { fprintf(stderr, "value %#x decoded wrong\n", v); exit(1); } }
  }
  for (unsigned bit = 27; bit < 32; bit++) CHECK(!gt_parse(1u << bit | V(9, 2, 0, 0, 0), &r));
  CHECK(!gt_parse(V(9, 1, 0, 0, 0), &r) && !gt_parse(V(3, 11, 0, 0, 0), &r) && !gt_parse(V(3, 5, 0, 0, 0), &r) && gt_parse(GT_OVER | V(3, 5, 9, 5, 10), &r));
  fprintf(stderr, "values: %lu of 2^27 taken, as the device tree says\n", taken);
}

// ---- the test thread
static void ev_idle(uint64_t ms) { if (AT(1)) { CHECK(put(V(9, 1, 0, 0, 0)) == EINVAL && put(V(3, 11, 0, 0, 0)) == EINVAL && put(1u << 27) == EINVAL); struct sysctl_req r = {NULL}; CHECK(wuji_gpu_test(NULL, NULL, 0, &r) == EPERM); } }
static void ev_toggle(uint64_t ms) {   // 9/2 <-> 9/3 every second, renewed at 25, 50 and 75 s and then no more
  if (AT(1) || AT(26) || AT(51) || AT(76)) CHECK(put(V(9, 2, 9, 3, 10)) == 0);
}
static void ev_fast(uint64_t ms) { if (AT(1)) CHECK(put(V(3, 1, 9, 3, 2)) == 0); if (AT(31)) CHECK(put(0) == 0); }
static void ev_step(uint64_t ms) { if (AT(1)) CHECK(put(V(10, 3, 0, 0, 0)) == 0); if (AT(30)) CHECK(put(V(9, 3, 0, 0, 0)) == (gpu_level_unknown ? EIO : 0)); }
static void ev_split(uint64_t ms) { if (AT(1)) CHECK(put(GT_SPLIT | V(3, 1, 0, 0, 0)) == 0); if (AT(3)) CHECK(put(GT_SPLIT | V(9, 3, 0, 0, 0)) == (gpu_level_unknown ? EIO : 0)); if (AT(5)) CHECK(put(0) == (gpu_level_unknown ? EIO : 0)); }
static void ev_blind(uint64_t ms) { if (AT(1)) { CHECK(put(V(10, 3, 0, 0, 0)) == EBUSY); CHECK(put(V(9, 3, 10, 3, 10)) == EBUSY); CHECK(put(V(9, 3, 0, 0, 0)) == 0); } }
static int which;
static void ev_fades(uint64_t ms) {   // at 578 MHz a reading goes bad at 10 s
  if (AT(1)) CHECK(put(V(10, 3, 0, 0, 0)) == 0);
  if (AT(10)) switch (which) {
    case 0: frozen = true; break;
    case 1: wuji_cpu_thermal_now[2] = INT32_MIN; break;
    case 2: wuji_cpu_thermal_now[2] = 800; break;
    case 3: native_battery_stats[0] = 3; break;
    case 4: native_battery_stats[1] = 40; break;
    case 5: native_battery_stats[4] = 4500; break;
    case 6: native_battery_stats[4] = 0; break;
    case 7: pandora_gpu_thermal_top = 9; break;
    case 8: pandora_gpu_body_top = 9; break;
    case 9: native_battery_stats[5] = 0; break;
  }
  if (AT(20)) CHECK(put(V(10, 3, 0, 0, 0)) == EBUSY);
}
static void ev_quiet(uint64_t ms) { if (AT(1)) CHECK(put(GT_QUIET | V(9, 3, 0, 0, 0)) == 0); if (AT(1)) { gpu_seqno += 3; retire_at_ms = which ? ms + which : 0; } }
static void ev_quiet_high(uint64_t ms) {   // quiet at 578, then the ring hangs from 10 s to 15 s and the lease is let go
  if (AT(1)) CHECK(put(GT_QUIET | V(10, 3, 0, 0, 0)) == 0);
  if (AT(10)) { gpu_seqno++; CHECK(put(0) == 0); }
  if (AT(15)) retired = gpu_seqno;
}

static void test_thread(void) {
  test_name = "off";
  CHECK(put(V(9, 2, 0, 0, 0)) == ENOTSUP);
  good(); run("nothing written", gpu_test_thread, 600000, ev_idle);
  CHECK(nsent == 0 && stops == 0);
  good(); gpu_fixed_perf = 6; gpu_fixed_bw = 1; run("another fixed level, nothing written", gpu_test_thread, 60000, NULL); gpu_fixed_perf = 9; gpu_fixed_bw = 2;
  CHECK(nsent == 0);

  good(); run("toggle, renewed, then let go", gpu_test_thread, 200000, ev_toggle);
  CHECK(stops == 1 && !lost_lines);
  for (unsigned i = 0; i + 1 < nsent; i++) CHECK(sent[i].perf == 9 && sent[i].bw == (i % 2 ? 2 : 3));   // a renewal does not restart it
  CHECK(sent[1].ms - sent[0].ms >= 1000 && sent[1].ms - sent[0].ms <= 1010 && nsent >= 133 && nsent <= 136);
  CHECK(sent[nsent - 1].bw == 2 && sent[nsent - 1].ms >= 5000 + 135000 && sent[nsent - 1].ms <= 5000 + 137000);   // 60 s after the last write

  good(); run("0.2 s", gpu_test_thread, 60000, ev_fast);
  CHECK(nsent >= 140 && nsent <= 152 && sent[nsent - 1].perf == 9 && sent[nsent - 1].bw == 2 && sent[nsent - 1].ms <= 5000 + 31500);

  good(); lose_from = 1; run("no ack", gpu_test_thread, 300000, ev_step);
  CHECK(lost_lines == 1 && nsent == 2 && sent[0].perf == 10 && sent[1].perf == 9 && sent[1].bw == 2);
  good(); lose_only = 1; run("no ack, the way back acked", gpu_test_thread, 300000, ev_step);   // still the end: no vote after it
  CHECK(lost_lines == 1 && nsent == 2 && sent[1].perf == 9 && sent[1].bw == 2);

  // split: down GX then DDR, up DDR then GX (KGSL)
  good(); run("split", gpu_test_thread, 20000, ev_split);
  CHECK(nsent == 5 && sent[0].perf == 3 && sent[0].bw == 0xffff00ff && sent[1].perf == 0xff && sent[1].bw == 0xffff0001);
  CHECK(sent[2].perf == 0xff && sent[2].bw == 0xffff0003 && sent[3].perf == 9 && sent[3].bw == 0xffff00ff);
  CHECK(sent[4].perf == 0xff && sent[4].bw == 0xffff0002);
  good(); lose_only = 4; run("split, only the first half acked", gpu_test_thread, 20000, ev_split);
  CHECK(lost_lines == 1 && nsent == 5 && sent[4].perf == 9 && sent[4].bw == 2);                     // both halves at once, not the pair again

  // over 500 MHz only with readings, and only while they last
  good(); native_battery_stats[0] = 0; run("no battery", gpu_test_thread, 20000, ev_blind); CHECK(nsent == 1 && sent[0].perf == 9);
  good(); wuji_cpu_thermal_now[2] = INT32_MIN; run("no GPU temperature", gpu_test_thread, 20000, ev_blind); CHECK(nsent == 1);
  for (which = 0; which < 10; which++) {
    good();
    run("a reading fades at 578", gpu_test_thread, 25000, ev_fades);
    CHECK(nsent == 2 && stops == 1 && sent[1].perf == 9 && sent[1].bw == 2 && sent[1].ms <= 15000 + 2500);
  }

  which = 400; good(); run("quiet", gpu_test_thread, 10000, ev_quiet);
  CHECK(nsent == 1 && sent[0].locked && sent[0].empty && !locked && stops == 0);
  which = 0; good(); run("quiet, never empty", gpu_test_thread, 30000, ev_quiet);
  CHECK(nsent == 0 && stops == 1 && !locked && !lost_lines);
  good(); run("quiet, never empty at 578", gpu_test_thread, 30000, ev_quiet_high);
  CHECK(nsent == 2 && sent[0].perf == 10 && sent[1].perf == 9 && sent[1].bw == 2 && sent[1].locked && sent[1].empty && !locked);
  CHECK(sent[1].ms >= 20000 && sent[1].ms <= 21700 && stops >= 2 && stops <= 5);
}

// ---- the DCVS thread and the governor: same rules
static void ev_busy(uint64_t ms) { if (ms % 8 == 0) { gpu_seqno++; retired = gpu_seqno; gpu_dcvs_kick = 1; } }
static void ev_waves(uint64_t ms) { busy_percent = ms / 2000 % 2 ? 0 : 100; if (busy_percent) ev_busy(ms); }
static void ev_flap(uint64_t ms) { ev_busy(ms); wuji_cpu_thermal_now[2] = ms / 50 % 2 ? 800 : 790; }
static uint32_t top_sent(void) { uint32_t top = 0; for (unsigned i = 0; i < nsent; i++) top = MAX(top, sent[i].perf); return top; }
static void test_auto(const char *name, void (*thread)(void *, int)) {
  char n[64];
  snprintf(n, sizeof n, "%s, all good", name); good(); busy_percent = 100; run(n, thread, 60000, ev_busy);
  CHECK(top_sent() > 10 && !lost_lines);
  snprintf(n, sizeof n, "%s, no readings", name); good(); busy_percent = 100; native_battery_stats[0] = 0; run(n, thread, 60000, ev_busy);
  CHECK(nsent > 0 && top_sent() == 9);
  snprintf(n, sizeof n, "%s, 79.0 / 80.0 C", name); good(); busy_percent = 100; run(n, thread, 120000, ev_flap);
  unsigned crossings = 0;
  for (unsigned i = 1; i < nsent; i++) crossings += (sent[i].perf > 9) != (sent[i - 1].perf > 9);
  CHECK(crossings <= 2);                                                                     // up once, down once, and it stays down
  snprintf(n, sizeof n, "%s, no ack", name);
  for (unsigned k = 1; k <= 2; k++) {
    good(); lose_only = k; run(n, thread, 60000, ev_waves);
    CHECK(lost_lines == 1 && nsent == k + 1 && sent[k].perf == 9 && sent[k].bw == 2);
  }
}

int main(int argc, char **argv) {
  print_log = argc > 1;
  test_values();
  test_thread();
  gpu_fixed_perf = gpu_fixed_bw = 1;                             // what level 8 votes without pandora_gpu_perf
  test_auto("DCVS", gpu_dcvs_thread);
  test_auto("governor", gpu_gov_thread);
  puts("wuji_gputest_host: all passed");
}
