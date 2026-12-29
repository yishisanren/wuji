// Host test of WujiGpuTest.h and of WujiGpu.c's three voting threads; run it with wuji_gputest_host.sh, which cuts them out.
#include <errno.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>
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

// ---- the world: one clock, a GMU that acks or not, a ring, sensors and the times they were read
static const char *test_name = "";
static uint64_t now_ns, end_ns, deadline_ns;
static jmp_buf done;
static struct sent { uint64_t ms; uint32_t perf, bw; bool locked, empty; } sent[20000];
static unsigned nsent, lose_from, lose_only, stops, lost_lines;   // votes not acked: from the lose_from-th on, or the lose_only-th
static bool locked, frozen, batt_frozen, print_log;                 // frozen: the GPU sensor's reader stands still; batt_frozen: the battery's
static uint64_t locked_ns, lock_most;                               // the longest the submissions waited for gpu_lock
static uint32_t gpu_seqno, retired, busy_percent;
static uint64_t busy_ticks, retire_at_ms;                                // work in hand until then
static void (*on_ms)(uint64_t ms);
static char last_log[600];
static unsigned used_lines;
static int gpu_lock, gpu_dcvs_chan;
static uint32_t gpu_dcvs_kick, gpu_wf, gpu_fixed_perf = 9, gpu_fixed_bw = 2;
static uint64_t gpu_frame_longest_abs;
static bool gpu_gov_frames;
static bool gpu_slept;
uint32_t pandora_gpu_thermal_top, pandora_gpu_body_top;
static const uint32_t gpu_ddr_kbps[12];
volatile int32_t wuji_cpu_thermal_now[4], native_battery_stats[16];
volatile uint64_t wuji_cpu_thermal_at, native_battery_at;
static uint32_t ao_irq, g2h, fsr = 0x400, counter_writes;           // GMU and SMMU registers; writes that set up the busy counter
static uint32_t arg_min, arg_step;                                  // wuji-gpu-perf-min, wuji-gpu-dcvs-step
enum reply { ACK, LOST, SHORT, OTHER_ID, OTHER_REQUEST, ERROR_THEN_ACK, ACK_THEN_ERROR, REFUSED, SLOW, JUNK_SLOW, JUNK_FAST };
static enum reply reply_with; static unsigned reply_at;             // how the reply_at-th vote is answered
static void (*on_vote)(unsigned n);
static void dump(void) {
  for (unsigned i = nsent > 12 ? nsent - 12 : 0; i < nsent; i++) fprintf(stderr, "  vote %u at %llu ms: %#x %#x\n", i + 1, (unsigned long long)sent[i].ms, sent[i].perf, sent[i].bw);
  fprintf(stderr, "  last line: %s", last_log);
}
static void say(const char *f, ...) {
  va_list ap; va_start(ap, f); vsnprintf(last_log, sizeof last_log, f, ap); va_end(ap);
  stops += strstr(last_log, "GT stop") != NULL; lost_lines += strstr(last_log, "VOTE LOST") != NULL;
  used_lines += strstr(last_log, "DCVS: busy") != NULL;
  if (print_log) printf("[%9.3f] %s", now_ns / 1e9, last_log);
}
#define GPU_LOG(...) say(__VA_ARGS__)
static void pass(uint64_t to) {
  while (now_ns < to) {
    now_ns += NSEC_PER_MSEC;
    busy_ticks += 192 * busy_percent;     // 19200 XO ticks a ms
    const uint64_t ms = now_ns / NSEC_PER_MSEC;
    if (ms % 100 == 0 && !frozen) { wuji_cpu_thermal_now[3]++; wuji_cpu_thermal_at = now_ns; }
    if (ms % 30000 == 0 && !batt_frozen) native_battery_at = now_ns;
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
static bool woken;
static void thread_block(void *c) { for (woken = false; now_ns < deadline_ns && !woken; ) pass(now_ns + NSEC_PER_MSEC); }
static void *current_thread(void) { return NULL; }
static void clear_wait(void *t, int r) { deadline_ns = now_ns; }
static void lck_mtx_lock(int *l) { locked = true; locked_ns = now_ns; }
static void lck_mtx_unlock(int *l) { locked = false; lock_most = MAX(lock_most, now_ns - locked_ns); }
static uint64_t gpu_busy_ticks(void) { return busy_ticks; }
static struct { uintptr_t va; uint64_t pa; } gmu_bufs[4], gpu_bufs[3];
static uint32_t hfi_mem[0x3000 / 4], ring_mem[4];
static uint32_t *hfi_q(unsigned q) { return hfi_mem + 6 + 12 * q; }
static bool endless;                                                // the firmware adds a message each time one is taken
static void hfi_inval(const void *p, size_t n);
static void hfi_clean(const void *p, size_t n) {}
typedef uint64_t addr64_t;
#define TRUE 1
#define MEMPTRS_OFF 0
static void flush_dcache64(addr64_t pa, unsigned n, int phys) { ring_mem[1] = retired; }
static uint32_t gr(uint32_t r) { return 1; }
#include "defines.inc"
// The GMU takes the message at once and has the answer there a millisecond later.
static uint64_t answer_ms; static uint32_t answer_hdr; static enum reply answer;
static void put_answer(const uint32_t *w, unsigned n) {
  uint32_t *rq = hfi_q(1), *d = hfi_mem + 0x2000 / 4;
  for (unsigned i = 0; i < (n + 3) / 4 * 4; i++) { d[rq[11]] = i < n ? w[i] : 0xfafafafa; rq[11] = (rq[11] + 1) % GMU_RING_WORDS; }
}
static void hfi_inval(const void *p, size_t n) { if (endless && p == hfi_q(1)) put_answer((uint32_t[4]){4u << 8 | 9}, 4); }
static void gmu_answers(void) {
  if (!answer_ms || now_ns / NSEC_PER_MSEC < answer_ms) return;
  const uint32_t h = answer_hdr, id = h & 0xff, ack[3] = {3u << 8 | 1u << 16 | id, h, answer == REFUSED ? 5 : 0}, err[4] = {4u << 8 | 100, 7, 8, 9};
  const uint32_t other[3] = {ack[0] ^ 1, h, 0}, request[3] = {ack[0], h ^ 2, 0}, old[3] = {ack[0], h - (1u << 20), 0}, two[2] = {2u << 8 | 1u << 16 | id, h};
  answer_ms = 0;
  switch (answer) {
    case LOST: return;
    case SHORT: put_answer(two, 2); break;
    case OTHER_ID: put_answer(other, 3); break;
    case OTHER_REQUEST: put_answer(request, 3); break;
    case ERROR_THEN_ACK: put_answer(err, 4); put_answer(ack, 3); break;
    case ACK_THEN_ERROR: put_answer(ack, 3); put_answer(err, 4); break;
    case JUNK_SLOW: case JUNK_FAST: put_answer(old, 3); answer_ms = now_ns / NSEC_PER_MSEC + (answer == JUNK_SLOW ? 900 : 5); break;
    default: put_answer(ack, 3);
  }
  g2h |= 1;
}
static uint32_t gmu_rd(uint32_t r) { return r == GMU_GMU2HOST_INTR_INFO ? g2h : r == GMU_AO_HOST_INTR_STATUS ? ao_irq : 0; }
static void gmu_wr(uint32_t r, uint32_t v) {
  if (print_log) printf("[%9.3f] write %#x = %#x\n", now_ns / 1e9, r, v);
  if (r == GMU_GMU2HOST_INTR_CLR) g2h &= ~v;
  counter_writes += r == GMU_POWER_COUNTER_ENABLE_A8 || r == GMU_POWER_COUNTER_SELECT_XO0 || r == GMU_AO_GPU_CX_BUSY_MASK;
  if (r != GMU_HOST2GMU_INTR_SET) return;
  uint32_t *cq = hfi_q(0), m[4];
  for (unsigned i = 0; i < 4; i++) { m[i] = (hfi_mem + 0x1000 / 4)[cq[10]]; cq[10] = (cq[10] + 1) % GMU_RING_WORDS; }
  CHECK(cq[10] == cq[11] && (m[0] & 0xffff) == (4u << 8 | 30) && m[1] == 1 && nsent < sizeof sent / sizeof sent[0]);
  sent[nsent++] = (struct sent){now_ns / NSEC_PER_MSEC, m[2], m[3], locked, retired == gpu_seqno};
  answer = (lose_from && nsent >= lose_from) || nsent == lose_only ? LOST : nsent == reply_at ? reply_with : ACK;
  answer_hdr = m[0]; answer_ms = now_ns / NSEC_PER_MSEC + (answer == SLOW ? 900 : 1);
  if (on_vote) on_vote(nsent);
}
static uintptr_t gpu_gmu, gpu_smmu_va;
static struct { uint32_t cb; } gpu_smmu;
#undef GMU_REG
#define GMU_REG(r) (r)
static uint32_t gpu_rd(uintptr_t b, uint32_t r) { return r == 0x58 ? fsr : 0; }
static uint32_t gpu_poll(uintptr_t b, uint32_t r, uint32_t mask, uint32_t want, unsigned us, bool *ok) {
  const uint64_t end = now_ns + us * 1000ull;
  for (;;) { gmu_answers(); if ((*ok = (gmu_rd(r) & mask) == want) || now_ns >= end) return gmu_rd(r); gpu_sleep(1); }
}
#define GPU_HIST 4
#define GPU_MAX_CLIENTS 1
static struct gpu_hist { uint32_t seq; int client; uint32_t thread, n, dw0; uint64_t ib0; } gpu_hist[GPU_HIST];
static struct { char name[8]; } gpu_clients[GPU_MAX_CLIENTS];
static bool gpu_ready = true;
static bool PE_parse_boot_argn(const char *n, void *v, int s) {
  const uint32_t a = !strcmp(n, "wuji-gpu-perf-min") ? arg_min : !strcmp(n, "wuji-gpu-dcvs-step") ? arg_step : 0;
  if (a) *(uint32_t *)v = a;
  return a != 0;
}
struct sysctl_oid;
struct sysctl_req { const int *newptr; };
#define SYSCTL_HANDLER_ARGS (struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req)
#define SYSCTL_DECL(x) struct sysctl_oid
#define SYSCTL_PROC(...) struct sysctl_oid
static int sysctl_handle_int(struct sysctl_oid *o, void *a, int b, struct sysctl_req *r) { *(int *)a = *r->newptr; return 0; }
#define weak_import unused
static bool dark_;   /* 32 of kern.wuji_idle: the DVFS line every 10 s stays away in the dark */
static bool wuji_dark(int32_t bit) { return dark_ && bit == 32; }
#include "tables.inc"
#define printf(...) say(__VA_ARGS__)
static int gpu_chan;
#include "hfi.inc"
#define LCK_SLEEP_DEFAULT 0
typedef void *event_t;
static int lck_mtx_sleep(int *l, int mode, event_t e, int how) { abort(); }   // nobody shuts the door here
#include "door.inc"
#include "fault.inc"
#include "vote.inc"
#include "threads.inc"
#undef printf

static int put(uint32_t v) { const int i = (int)v; struct sysctl_req r = {&i}; return wuji_gpu_test(NULL, NULL, 0, &r); }
static void gpu_bad_clear(void) {
#ifdef GPU_BAD_SMMU
  gpu_bad = 0;
#endif
}
#define V(a, ad, b, bd, every) ((a) | (ad) << 5 | (b) << 9 | (bd) << 14 | (uint32_t)(every) << 18)
static void run(const char *name, void (*thread)(void *, int), uint64_t ms, void (*events)(uint64_t)) {
  test_name = name;
  now_ns = 5 * NSEC_PER_SEC; end_ns = now_ns + ms * NSEC_PER_MSEC; on_ms = events; lock_most = 0; counter_writes = 0;
  wuji_cpu_thermal_at = native_battery_at = now_ns; gpu_bad_clear();
  memset(hfi_mem, 0, sizeof hfi_mem); gmu_bufs[3].va = (uintptr_t)hfi_mem; gpu_bufs[2].va = (uintptr_t)ring_mem; answer_ms = 0;
  nsent = stops = lost_lines = 0; locked = false; gpu_level_unknown = false; gt_state = GT_OFF; gt_mail = 0; gt_cap = 0;
  gpu_dcvs_kick = 0;
  if (!setjmp(done)) { thread(NULL, 0); CHECK(!"the thread returned"); }
  on_ms = NULL;
}
static void good(void) {   // everything readable and cool, no fault, every vote acked
  frozen = batt_frozen = endless = false; on_vote = NULL; reply_at = 0; ao_irq = g2h = 0; fsr = 0x400; arg_min = arg_step = 0; lose_from = lose_only = 0; busy_percent = 0; gpu_seqno = retired = 100; retire_at_ms = 0; pandora_gpu_thermal_top = pandora_gpu_body_top = 0;
  wuji_cpu_thermal_now[2] = 450; wuji_cpu_thermal_now[3] += 7;
  native_battery_stats[0] = 4; native_battery_stats[1] = 85; native_battery_stats[4] = 3000; native_battery_stats[5] = 1;
}
#define AT(s) (ms == 5000 + (uint64_t)((s) * 1000))

// ---- the value: every one of the 2^27, against the device tree's numbers written out again
static void test_values(void) {
  static const uint8_t lo[19] = {0, 1, 1, 1, 1, 1, 1, 2, 2, 2, 3, 3, 5, 6, 6, 8, 8, 10, 11}, hi[19] = {0, 1, 2, 2, 2, 2, 2, 5, 5, 5, 7, 7, 8, 9, 9, 10, 10, 11, 11};
  test_name = "values";
  struct gt_req r;
  for (uint32_t v = 0; v < 1u << 27; v++) {
    const uint32_t a = v & 31, ad = v >> 5 & 15, b = v >> 9 & 31, bd = v >> 14 & 15, t = v >> 18 & 63, over = v >> 26;
#define DDR(l, d) ((l) >= 1 && (l) <= 18 && (d) >= lo[l] && (d) != 4 && ((d) == 5 ? over : (d) <= hi[l]))
    // split: between the two, the higher level never has the other's DDR 5 over its bus-max
#define MID(l, d, m, e) (!(v & GT_SPLIT) || ((l) == (m) ? (d) != (e) : (d) == (e) || ((l) > (m) ? (e) : (d)) <= hi[MAX(l, m)]))   // nor A = B
    const bool ok = a <= 18 && DDR(a, ad) && (b ? b <= 18 && DDR(b, bd) && t >= 2 && MID(a, ad, b, bd) : bd == 0 && t == 0) &&
        over == (ad == 5 || (b && bd == 5));
    if (gt_parse(v, &r) != ok) { fprintf(stderr, "value %#x: want %d\n", v, ok); exit(1); }
    if (ok && (r.s[0].level != a || r.s[0].ddr != ad || r.s[1].level != b || r.every_ms != t * 100)) { fprintf(stderr, "value %#x decoded wrong\n", v); exit(1); }
  }
  for (unsigned bit = 27; bit < 32; bit++) CHECK(!gt_parse(1u << bit | V(9, 2, 0, 0, 0), &r));
  CHECK(!gt_parse(V(9, 5, 0, 0, 0), &r) && !gt_parse(V(9, 2, 9, 5, 10), &r) && gt_parse(GT_OVER | V(9, 2, 9, 5, 10), &r));   // 500/5 is 169
  CHECK(!gt_parse(V(9, 4, 0, 0, 0), &r) && !gt_parse(GT_OVER | V(10, 4, 9, 5, 10), &r));
  CHECK(!gt_parse(V(9, 1, 0, 0, 0), &r) && !gt_parse(V(3, 11, 0, 0, 0), &r) && !gt_parse(V(3, 5, 0, 0, 0), &r) && gt_parse(GT_OVER | V(3, 5, 9, 5, 10), &r));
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
  CHECK(nsent >= 135 && nsent <= 152 && sent[nsent - 1].perf == 9 && sent[nsent - 1].bw == 2 && sent[nsent - 1].ms <= 5000 + 31500);

  good(); lose_from = 1; run("no ack", gpu_test_thread, 300000, ev_step);
  CHECK(lost_lines == 1 && nsent == 2 && sent[0].perf == 10 && sent[1].perf == 9 && sent[1].bw == 2);
  good(); lose_only = 1; run("no ack, the way back acked", gpu_test_thread, 300000, ev_step);   // still the end: no vote after it
  CHECK(lost_lines == 1 && nsent == 2 && sent[1].perf == 9 && sent[1].bw == 2);

  // split: down DDR then GX, up GX then DDR: never more DDR than the level's bus-max in between
  good(); run("split", gpu_test_thread, 20000, ev_split);
  CHECK(nsent == 5 && sent[0].perf == 0xff && sent[0].bw == 0xffff0001 && sent[1].perf == 3 && sent[1].bw == 0xffff00ff);
  CHECK(sent[2].perf == 9 && sent[2].bw == 0xffff00ff && sent[3].perf == 0xff && sent[3].bw == 0xffff0003);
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


// ---- the T28 review, one case per finding: each fails with the sources of ca05425 (SRC=)
#define T(l, d) V(l, d, 0, 0, 0)
static uint32_t since_ms, most;                                            // most: the highest level voted from since_ms on
static uint32_t highest(uint64_t from) { uint32_t m = 0; for (unsigned i = 0; i < nsent; i++) if (sent[i].ms > from && sent[i].perf != 0xff) m = MAX(m, sent[i].perf); return m; }
static uint32_t the_write;
static void ev_write(uint64_t ms) { if (AT(1)) CHECK(put(the_write) == 0); }
static void bad_answers(void) {
  static const char *const names[] = {[SHORT] = "a two-word ack", [OTHER_ID] = "an ack with another message's id", [OTHER_REQUEST] = "an ack for another request",
    [ERROR_THEN_ACK] = "an error packet, then an ack", [ACK_THEN_ERROR] = "an ack, then an error packet", [REFUSED] = "an ack with an error code"};
  for (enum reply k = SHORT; k <= REFUSED; k++) {
    good(); gpu_fixed_perf = 3; gpu_fixed_bw = 1; reply_with = k; reply_at = 1; the_write = GT_SPLIT | T(9, 3);
    run(names[k], gpu_test_thread, 60000, ev_write);
    const bool firmware = k == ERROR_THEN_ACK || k == ACK_THEN_ERROR;      // latched: no way back either
    CHECK(nsent == (firmware ? 1 : 2) && gt_state == GT_DEAD && (firmware || (sent[1].perf == 9 && sent[1].bw == 2)));
    gpu_fixed_perf = 9; gpu_fixed_bw = 2;
  }
}
static void boot_answers(void) {   // the bring-up's rule stays what it was: also what a vote would not take
  uint32_t m[4] = {0, 1, 9, 2};
  for (enum reply k = LOST; k <= REFUSED; k++) {
    good(); test_name = "bring-up"; now_ns = 5 * NSEC_PER_SEC; end_ns = ~0ull; nsent = 0; memset(hfi_mem, 0, sizeof hfi_mem); gmu_bufs[3].va = (uintptr_t)hfi_mem;
    reply_with = k; reply_at = 1;
    CHECK(hfi_send(30, m, 4) == (k != LOST && k != REFUSED));
    if (k == LOST) CHECK(now_ns / NSEC_PER_MSEC == 6000);
  }
}
static void ev_batt_frozen(uint64_t ms) { ev_busy(ms); }
static void battery_old(void) {
  void (*const threads[])(void *, int) = {gpu_dcvs_thread, gpu_gov_thread};
  for (unsigned i = 0; i < 2; i++) {
    good(); batt_frozen = true; busy_percent = 100; run("the battery's values stand still for 90 s", threads[i], 90000, ev_batt_frozen);
    CHECK(highest(0) > 10 && highest(5000 + 40000 + 100) <= 9 && sent[nsent - 1].perf == 9);
  }
  good(); batt_frozen = true; the_write = T(10, 3); run("the battery's values stand still at 578", gpu_test_thread, 55000, ev_write);
  CHECK(nsent == 2 && sent[1].perf == 9 && sent[1].ms > 44000 && sent[1].ms < 46000);
}
static void ev_batt_gone(uint64_t ms) { ev_write(ms); if (AT(10)) native_battery_at = 0; }   // WujiBattery: the channel went down, the words stay
static void battery_gone(void) {
  good(); the_write = T(10, 3); run("the battery's channel is lost at 578", gpu_test_thread, 25000, ev_batt_gone);
  CHECK(nsent == 2 && sent[1].perf == 9 && sent[1].ms <= 15000 + 400);
}
static void first_vote(void) {
  good(); native_battery_stats[0] = 0; arg_min = 10; run("DCVS, perf-min 10, no battery", gpu_dcvs_thread, 5000, ev_busy);
  CHECK(nsent >= 1 && highest(0) <= 9);
  good(); pandora_gpu_thermal_top = 1; gpu_fixed_perf = 1; run("DCVS, starts under a cap", gpu_dcvs_thread, 5000, ev_busy);
  CHECK(nsent >= 1 && highest(0) == 1);
}
static void ev_heat(uint64_t ms) { ev_busy(ms); if (AT(10)) wuji_cpu_thermal_now[2] = 850; }
static void step_down(void) {
  good(); arg_step = 1; busy_percent = 100; run("DCVS, one level a tick, hot at 10 s", gpu_dcvs_thread, 20000, ev_heat);
  unsigned over = 0;
  for (unsigned i = 0; i < nsent; i++) over += sent[i].ms > 15000 && sent[i].perf > 9;
  CHECK(highest(0) == 16 && over == 0 && sent[nsent - 1].perf == 9);
}
// At rest; the sensors' reader stops at 10 s and the GPU heats up unseen; work at 28 s wakes the governor.
static void ev_long_sleep(uint64_t ms) { if (AT(5)) frozen = true; if (ms >= 28000) ev_busy(ms); if (ms == 28000) woken = true; }
static void slept(void) {
  good(); gpu_fixed_perf = 1; run("governor, old readings after a sleep", gpu_gov_thread, 24000, ev_long_sleep);
  CHECK(highest(27999) <= 9 && highest(27999) > 3);
}
static void ev_cap1(uint64_t ms) { ev_write(ms); if (AT(5)) pandora_gpu_thermal_top = 1; if (AT(12)) pandora_gpu_thermal_top = 4; if (AT(15)) pandora_gpu_thermal_top = 0;
  if (AT(20)) CHECK(put(0) == 0); }
static void low_cap(void) {
  good(); the_write = T(3, 2); run("222 MHz, the cap falls to level 1", gpu_test_thread, 25000, ev_cap1);
  CHECK(nsent == 3 && sent[1].perf == 1 && sent[1].bw == 1 && sent[1].ms <= 10400);            // down, and not up again by itself
  CHECK(sent[2].perf == 9 && sent[2].bw == 2 && sent[2].ms >= 25000);                         // until 0 is written
}
static void ev_stuck_cap(uint64_t ms) { if (AT(1)) { CHECK(put(GT_QUIET | T(9, 3)) == 0); gpu_seqno++; } if (AT(4)) { retired = gpu_seqno; pandora_gpu_thermal_top = 3; } }
static void low_cap_dropped(void) {
  good(); run("the value is dropped at 500 MHz, then the cap falls to 222", gpu_test_thread, 9000, ev_stuck_cap);
  CHECK(nsent == 1 && sent[0].perf == 3 && sent[0].bw == 2);
  good(); lose_only = 1; pandora_gpu_thermal_top = 3; the_write = T(2, 1); run("no ack under a cap", gpu_test_thread, 9000, ev_write);
  CHECK(lost_lines == 1 && nsent == 2 && sent[1].perf == 3 && sent[1].bw == 2);
}
static void ev_gov_cap(uint64_t ms) { if (ms < 12000 || ms > 14000) ev_busy(ms); if (AT(5)) pandora_gpu_thermal_top = 1; }
static void ev_gov_idle(uint64_t ms) { if (ms < 9990) ev_busy(ms); if (AT(5)) pandora_gpu_thermal_top = 1; }
static void low_cap_auto(void) {
  gpu_fixed_perf = 1;
  good(); busy_percent = 50; run("governor, the cap falls to level 1", gpu_gov_thread, 20000, ev_gov_cap);
  CHECK(highest(5000) > 1 && highest(10020) <= 1 && sent[nsent - 1].perf == 1);
  good(); run("governor, the cap falls as the work ends", gpu_gov_thread, 20000, ev_gov_idle);
  CHECK(highest(10020) <= 1 && sent[nsent - 1].perf == 1 && sent[nsent - 1].ms <= 10040);      // not only once it rests
  good(); busy_percent = 50; run("DCVS, the cap falls to level 1", gpu_dcvs_thread, 20000, ev_gov_cap);
  CHECK(highest(10020) <= 1 && sent[nsent - 1].perf == 1);
}
// The 200 ms between the line and the vote: what changes in them counts.
static void ev_gap(uint64_t ms) {
  if (AT(1)) CHECK(put(the_write) == 0);
  if (AT(1.2)) switch (which) {
    case 0: wuji_cpu_thermal_now[2] = 900; break;
    case 1: pandora_gpu_thermal_top = 9; break;
    case 2: CHECK(put(0) == 0); break;
    case 3: native_battery_at = 0; break;
    case 4: fsr = 0x402; break;
    case 5: ao_irq = 1; break;
  }
}
static void in_the_gap(void) {
  static const char *const names[] = {"90 C", "the cap", "0 is written", "the battery goes", "an SMMU fault", "a GMU watchdog bite"};
  for (which = 0; which < 6; which++) {
    good(); the_write = T(10, 3); run(names[which], gpu_test_thread, 3000, ev_gap);
    CHECK(highest(0) <= 9);
    good(); the_write = GT_QUIET | T(10, 3); gpu_seqno++; retire_at_ms = 6350; run(names[which], gpu_test_thread, 3000, ev_gap);
    CHECK(highest(0) <= 9 && !locked);
  }
}
static void ev_lease(uint64_t ms) { if (AT(1)) CHECK(put(V(9, 2, 10, 3, 46)) == 0); }
static void lease_in_the_gap(void) {                                       // the 13th switch, up again, has its line at 59.8 s of the 60
  good(); run("the lease ends between the line and the vote", gpu_test_thread, 80000, ev_lease);
  const uint64_t taken = sent[0].ms - 4800;
  for (unsigned i = 0; i < nsent; i++) CHECK(sent[i].perf == 9 || sent[i].ms < taken + 60000);
  CHECK(nsent == 12 && sent[11].perf == 9 && sent[11].bw == 2);
}
static void half_way(unsigned n) { if (n == 1) wuji_cpu_thermal_now[2] = 900; }
static void half_way_zero(unsigned n) { if (n == 1) CHECK(put(0) == 0); }
static void between_halves(void) {
  good(); on_vote = half_way; the_write = GT_SPLIT | T(10, 3); run("split, 90 C after the first half", gpu_test_thread, 3000, ev_write);
  CHECK(nsent == 2 && sent[0].perf == 10 && sent[1].bw != 0xffff0003 && sent[1].perf == 9);   // from 578/2 straight back: DDR is 2 already
}
static void between_halves_zero(void) {
  good(); on_vote = half_way_zero; the_write = GT_SPLIT | T(10, 3); run("split, 0 written after the first half", gpu_test_thread, 3000, ev_write);
  CHECK(nsent == 2 && sent[0].perf == 10 && sent[1].perf == 9 && sent[1].bw == 0xffff00ff);
}
static void ddr5(void) {
  test_name = "DDR 5 needs bit 26"; good(); the_write = 0; run(test_name, gpu_test_thread, 1000, NULL);
  CHECK(put(169) == EINVAL && put(V(9, 3, 9, 5, 10)) == EINVAL && put(GT_OVER | 169) == 0);
}
static void ddr4(void) { test_name = "DDR 4 is refused"; good(); run(test_name, gpu_test_thread, 1000, NULL); CHECK(put(V(9, 4, 0, 0, 0)) == EINVAL && put(V(10, 4, 0, 0, 0)) == EINVAL); }
static void split_between(void) {                                          // every pair the parser takes, and every way home, message by message
  test_name = "split, the state in between";
  for (uint32_t v = 0; v < 1u << 18; v++) for (unsigned over = 0; over < 2; over++) {
    struct gt_req r;
    if (!(v >> 9 & 31) || !gt_parse(v | 10u << 18 | GT_SPLIT | (over ? GT_OVER : 0), &r)) continue;
    const struct gt_step home = {9, 2}, pair[4][2] = {{r.s[0], r.s[1]}, {r.s[1], r.s[0]}, {r.s[0], home}, {r.s[1], home}};
    for (unsigned p = 0; p < 4; p++) {
      uint32_t m[2][2];
      const unsigned n = gt_msgs(pair[p][0], pair[p][1], true, m);
      CHECK(n || (pair[p][0].level == pair[p][1].level && pair[p][0].ddr == pair[p][1].ddr));
      if (n < 2) continue;
      const uint32_t level = m[0][0] == 0xff ? pair[p][0].level : m[0][0], ddr = m[0][0] == 0xff ? m[0][1] & 0xff : pair[p][0].ddr;
      CHECK(ddr <= gpu_opps[level - 1].bw_max);
    }
  }
}
static void ev_over_then(uint64_t ms) { if (AT(1)) CHECK(put(GT_OVER | GT_SPLIT | T(3, 5)) == 0); if (AT(3)) CHECK(put(GT_SPLIT | T(5, 1)) == 0); }
static void split_refused(void) {
  good(); run("split, 222/5 to 342/1 has no way", gpu_test_thread, 6000, ev_over_then);
  for (unsigned i = 0; i < nsent; i++) CHECK(sent[i].perf != 5);
  CHECK(stops == 1 && nsent >= 4 && sent[nsent - 2].perf == 9 && sent[nsent - 1].bw == 0xffff0002);
}
static uint32_t gap_ao, gap_fsr, gap_g2h;
static void ev_fault(uint64_t ms) {
  if (ms > 8000) ev_busy(ms);
  if (gt_state == GT_ON && AT(1)) CHECK(put(V(9, 2, 9, 3, 10)) == 0);
  if (AT(5)) { ao_irq = gap_ao; fsr = gap_fsr; g2h |= gap_g2h; }
  if (AT(5.5)) { ao_irq = 0; fsr = 0x400; g2h = 0; }                        // gone again, the watch clears it: still latched
}
static void faults(void) {
  static const struct { const char *name; uint32_t ao, fsr, g2h; bool stop; } k[] = {{"SMMU translation fault", 0, 0x402, 0, true},
    {"GMU watchdog bite", 1, 0x400, 0, true}, {"GMU fence error", 8, 0x400, 0, true}, {"GMU AHB error", 0x20, 0x400, 0, true},
    {"CM3 fault", 0, 0x400, 1u << 15, true}, {"CM3 fault, Linux's bit", 0, 0x400, 1u << 23, true}, {"FSR bit 10 alone, RSCC and debug queue", 2, 0x400, 4, false}};
  void (*const threads[])(void *, int) = {gpu_test_thread, gpu_dcvs_thread, gpu_gov_thread};
  for (unsigned i = 0; i < sizeof k / sizeof k[0]; i++) for (unsigned j = 0; j < 3; j++) {
    good(); gap_ao = k[i].ao; gap_fsr = k[i].fsr; gap_g2h = k[i].g2h; busy_percent = 100;
    run(k[i].name, threads[j], 20000, ev_fault);
    unsigned after = 0;
    for (unsigned n = 0; n < nsent; n++) after += sent[n].ms > 10000 + 100;
    CHECK(k[i].stop ? after == 0 && gt_state == GT_DEAD && !lost_lines && put(T(9, 2)) == EIO : gt_state != GT_DEAD && (j || after > 5));
  }
}
static void slow_ack(void) {
  good(); reply_with = SLOW; reply_at = 1; the_write = T(9, 3); run("an ack after 0.9 s", gpu_test_thread, 5000, ev_write);
  CHECK(nsent == 1 && !lost_lines && gt_state == GT_ON);
}
static void ev_late_error(uint64_t ms) { if (AT(1)) CHECK(put(V(9, 2, 9, 3, 10)) == 0); if (AT(5)) { const uint32_t e[4] = {4u << 8 | 100, 7, 8, 9}; put_answer(e, 4); g2h |= 1; } }
static void late_error(void) {
  good(); run("an error packet between votes", gpu_test_thread, 20000, ev_late_error);
  CHECK(gt_state == GT_DEAD && highest(0) == 9 && sent[nsent - 1].ms <= 10100 && !lost_lines);
}
// A queue that is broken, at the vote or between two: latched, no vote after it, not even the way back.
static void spoil(void) {
  uint32_t *cq = hfi_q(0), *rq = hfi_q(1);
  switch (which) {
    case 0: rq[10] = GMU_RING_WORDS; break;
    case 1: rq[11] = ~0u; break;
    case 2: { const uint32_t none[4] = {30}; put_answer(none, 4); break; }                     // a message of no words
    case 3: { const uint32_t much[4] = {20u << 8 | 30}; put_answer(much, 4); break; }          // of more than there are
    case 4: cq[10] = GMU_RING_WORDS; break;                                                // seen at the next vote
    case 5: endless = true; break;
  }
  g2h |= 1;
}
static void spoil_at(unsigned n) { if (n == 3) { spoil(); answer_ms = 0; } }
static void ev_spoil(uint64_t ms) { if (AT(1)) CHECK(put(V(10, 3, 9, 3, 10)) == 0); if (AT(3.5) && !on_vote) spoil(); }
static void queue(void) {
  static const char *const names[] = {"read index", "write index", "a message of size 0", "a message of size 20", "command index", "no end of messages"};
  for (which = 0; which < 6; which++) for (unsigned at_vote = 0; at_vote < 2; at_vote++) {
    if (which >= 4 && at_vote == (which == 4)) continue;       // the mock GMU reads the one; the other only shows while a vote waits
    good(); on_vote = at_vote ? spoil_at : NULL; run(names[which], gpu_test_thread, 20000, ev_spoil);
    CHECK(nsent == 3 && !lost_lines && gt_state == GT_DEAD && put(T(9, 2)) == EIO);
  }
}
static void deadline(void) {
  for (unsigned split = 0; split < 2; split++) for (unsigned k = 0; k < 3; k++) {
    good(); reply_with = k == 0 ? LOST : k == 1 ? JUNK_SLOW : JUNK_FAST; reply_at = 1 + split; the_write = GT_QUIET | (split ? GT_SPLIT : 0) | T(3, 1); run("the lock's time", gpu_test_thread, 30000, ev_write);
    CHECK(lost_lines == 1 && !locked && lock_most <= 1250 * NSEC_PER_MSEC);
  }
}
static void everyday(void) {                                               // pandora_gpu_perf without 0x10; the log and the writes, to compare two trees
  boot_answers();
  good(); run("the everyday busy row", gpu_busy_thread, 95000, ev_waves);
  CHECK(nsent == 0 && counter_writes == 3);
}
static void counters(void) {
  good(); lose_only = 1; the_write = T(10, 3); run("after a lost vote", gpu_test_thread, 60000, ev_write);
  CHECK(lost_lines == 1 && counter_writes == 3);
}
static void autos(void) {
  gpu_fixed_perf = gpu_fixed_bw = 1;                             // what level 8 votes without pandora_gpu_perf
  test_auto("DCVS", gpu_dcvs_thread);
  test_auto("governor", gpu_gov_thread);
}

static void ev_dark(uint64_t ms) { ev_busy(ms); if (AT(25)) dark_ = true; if (AT(45)) dark_ = false; }
static void dark(void) {                                         // its line every 10 s stays away in the dark, the votes are the same
  static __typeof__(sent) was;
  good(); busy_percent = 70; run("DCVS, lit", gpu_dcvs_thread, 70000, ev_busy);
  const unsigned n = nsent, lines = used_lines; memcpy(was, sent, sizeof was); used_lines = 0;
  good(); busy_percent = 70; run("DCVS, dark from 25 s to 45 s", gpu_dcvs_thread, 70000, ev_dark);
  CHECK(lines >= 5 && used_lines == lines - 2 && n && nsent == n && !memcmp(was, sent, sizeof was));
}

int main(int argc, char **argv) {
  static const struct { const char *name; void (*run)(void); } cases[] = {
    {"values", test_values}, {"thread", test_thread}, {"auto", autos}, {"everyday", everyday},
    {"1-bad-answers", bad_answers}, {"1-late-error", late_error}, {"1-slow-ack", slow_ack}, {"2-battery-old", battery_old}, {"2-battery-gone", battery_gone},
    {"3-first-vote", first_vote}, {"3-step-down", step_down}, {"3-slept", slept}, {"4-low-cap", low_cap}, {"4-low-cap-auto", low_cap_auto}, {"4-low-cap-dropped", low_cap_dropped},
    {"5-in-the-gap", in_the_gap}, {"5-lease-in-the-gap", lease_in_the_gap}, {"5-between-halves", between_halves}, {"5-between-halves-zero", between_halves_zero},
    {"6-ddr5", ddr5}, {"6-split-between", split_between}, {"6-split-refused", split_refused}, {"9-faults", faults}, {"9-queue", queue},
    {"s1-deadline", deadline}, {"s2-ddr4", ddr4}, {"s3-counters", counters}, {"dark", dark},
  };
  unsigned bad = 0;
  print_log = argc > 1;
  for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
    if (argc > 1 && strcmp(argv[1], cases[i].name)) continue;
    fflush(stdout);
    const pid_t p = fork();                                      // each from a fresh start; one that fails does not hide the next
    if (!p) { cases[i].run(); exit(0); }
    int s;
    waitpid(p, &s, 0);
    printf("%s %s\n", s ? "FAIL" : "ok  ", cases[i].name);
    bad += s != 0;
  }
  if (bad) printf("wuji_gputest_host: %u FAILED\n", bad); else puts("wuji_gputest_host: all passed");
  return bad != 0;
}
