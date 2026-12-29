"""The GPU driver's side of the machine's sleep, as it is: slices of WujiGpu.c, all of WujiGpuPerf.c and WujiDeepGpu.c,
real WujiSleep.cpp/WujiDeep.cpp integration, and the user client's submission + D4 bridge on simulated hardware.
Nothing here says anything about the real GPU or Mac Submissions.mm.

usage: KIT=<UniXNU kits/ArmSmmu4K> DEEP=<the directory of fake-deep.h> [D4=<the Metal driver's sources>] [SRC=<package>]
       [SAN=address,undefined|thread|none] package/tests/wuji_deep_gpu_host.py [--mutate] [CASE...]"""
import hashlib
import os
from pathlib import Path
import re
import subprocess as sp
import sys
import tempfile

tests = Path(__file__).resolve().parent
package = Path(os.getenv("SRC", tests.parent)).resolve()
kit = Path(os.environ["KIT"]).resolve()
deep_dir = Path(os.environ["DEEP"]).resolve()
d4 = Path(os.environ["D4"]).resolve() if os.getenv("D4") else None
D4_EXPECTED_HEAD = "e9f6e886f6781f75cfbf13d09d22cc20b7b139b9"
FILES = ("WujiGpu.c", "WujiGpuPerf.c", "WujiAdrenoUserClient.cpp", "WujiDeepGpu.c")
CASES = (
    "table gate door gone wait dp tlb voters rounds readers threads nc_threads mail mail_nolock component line".split()
    + ["line, threads", "sleep"]
    + (["bridge"] if d4 else [])
)

# name, file, old, new, the case that has to fail
DEFECTS = [
    ("no second look at the door", "WujiGpu.c", "\twhile (gpu_held) {\n\t\t(void)lck_mtx_sleep", "\tif (gpu_held) {\n\t\t(void)lck_mtx_sleep", "door"),
    ("the timestamp past the door", "WujiGpu.c", "\tif (gpu_admit()) {\n\t\treturn 0;\n\t}\n\tuint32_t hi", "\tlck_mtx_lock(&gpu_lock);\n\tuint32_t hi", "door"),
    ("the watch past the door", "WujiGpu.c", "gpu_sleep(5000);\n\t\tgpu_enter();", "gpu_sleep(5000);\n\t\tlck_mtx_lock(&gpu_lock);", "door"),
    ("a closed client goes on", "WujiGpu.c", "opens != opens ? EBADF : gpu_torn()", "opens != opens ? 0 : gpu_torn()", "gone"),
    ("free/close skips latest fence recheck", "WujiGpu.c", "if (own && (!floor || (int32_t)(own - floor) > 0))", "if (!floor && own)", "gone"),
    ("import snaps opens after copy", "WujiGpu.c",
     "\tuint32_t opens;\n\tint err = gpu_snap_lock(client, &opens, false);\n\tif (err) {\n\t\treturn err;\n\t}\n\tgpu_leave();\n\tuint64_t *copy = kalloc_data(n * sizeof(uint64_t), Z_WAITOK);\n\tif (!copy) {\n\t\treturn ENOMEM;\n\t}\n\tmemcpy(copy, pages, n * sizeof(uint64_t));\n\tlck_mtx_lock(&gpu_lock);\n\terr = gpu_door_as(client, opens);",
     "\tuint32_t opens = 0;\n\tint err = 0;\n\tuint64_t *copy = kalloc_data(n * sizeof(uint64_t), Z_WAITOK);\n\tif (!copy) {\n\t\treturn ENOMEM;\n\t}\n\tmemcpy(copy, pages, n * sizeof(uint64_t));\n\tlck_mtx_lock(&gpu_lock);\n\topens = gpu_clients[client].opens;\n\terr = gpu_door_as(client, opens);", "gone"),
    ("alloc sys skips gone drop", "WujiGpu.c", "\t\t\tb->pages = pages;\n\t\t\tb->ref = ref;\n\t\t\tif (gone) {",
     "\t\t\tb->pages = pages;\n\t\t\tb->ref = ref;\n\t\t\tif (false && gone) {", "gone"),
    ("submit pace ignores opens", "WujiGpu.c", "\t\tlck_mtx_lock(&gpu_lock);\n\t\tconst int gone = gpu_door_as(client, opens);\n\t\tif (gone) {\n\t\t\treturn gone;\n\t\t}",
     "\t\tlck_mtx_lock(&gpu_lock);\n\t\tgpu_door();", "gone"),
    ("wait poll timeout skips re-read", "WujiGpu.c", "\t\t\tif (ns >= timeout_ns) {\n\t\t\t\treturn timeout_ns && gpu_fence_done(seq) ? 0 : ETIMEDOUT;",
     "\t\t\tif (ns >= timeout_ns) {\n\t\t\t\treturn ETIMEDOUT;", "wait"),
    ("wait irq timeout skips re-read", "WujiGpu.c", "\t\tif (now >= end) {\n\t\t\treturn timeout_ns && gpu_fence_done(seq) ? 0 : ETIMEDOUT;",
     "\t\tif (now >= end) {\n\t\t\treturn ETIMEDOUT;", "wait"),
    ("wait zero-timeout polls twice", "WujiGpu.c", "\t\t\tif (ns >= timeout_ns) {\n\t\t\t\treturn timeout_ns && gpu_fence_done(seq) ? 0 : ETIMEDOUT;",
     "\t\t\tif (ns >= timeout_ns) {\n\t\t\t\treturn gpu_fence_done(seq) ? 0 : ETIMEDOUT;", "wait"),
    ("held before disabled", "WujiGpu.c", "return gpu_boot_level() <= 0 || wuji_gpu_up();", "return !gpu_held && (gpu_boot_level() <= 0 || wuji_gpu_up());", "table"),
    ("a negative level is a GPU", "WujiGpu.c", "wuji_gpu_up() ? 0 : gpu_boot_level() > 0 ?", "wuji_gpu_up() ? 0 : gpu_boot_level() ?", "table"),
    ("up reads registers behind the door", "WujiGpu.c", "up = !gpu_held && __atomic_load_n(&gpu_full, __ATOMIC_ACQUIRE)", "up = __atomic_load_n(&gpu_full, __ATOMIC_ACQUIRE)", "table"),
    ("quiet waits for the lock", "WujiGpu.c", "\tif (!lck_mtx_try_lock(&gpu_lock)) {\n\t\treturn false;\n\t}\n\tconst bool still", "\tlck_mtx_lock(&gpu_lock);\n\tconst bool still", "table"),
    ("quiet before it is up", "WujiGpu.c", "== WUJI_GPU_RUN && __atomic_load_n(&gpu_full, __ATOMIC_ACQUIRE) &&", "== WUJI_GPU_RUN &&", "table"),
    ("quiet waits for lock in OFF", "WujiGpu.c", "if (state == WUJI_GPU_OFF || state == WUJI_GPU_READY || gpu_boot_level() <= 0)", "if (gpu_boot_level() <= 0)", "sleep"),
    ("the end of the hold opens a dead GPU", "WujiGpu.c", " && gpu_state() != WUJI_GPU_RUN;", " && false;", "gate"),
    ("an old epoch", "WujiGpu.c", "commit || epoch != __atomic_load_n(&gpu_view.epoch, __ATOMIC_ACQUIRE)", "commit", "gate"),
    ("gate skips in-lock epoch recheck", "WujiGpu.c", "const bool may = epoch == gpu_epoch && (from ||", "const bool may = (from ||", "gate"),
    ("parked without the hold", "WujiGpu.c", "(from || (gpu_held && gpu_still()", "(from || (gpu_still()", "gate"),
    ("parked with work on the ring", "WujiGpu.c", "(from || (gpu_held && gpu_still()", "(from || (gpu_held", "table"),
    ("a commit is thrown away", "WujiGpu.c", "commit || epoch !=", "epoch !=", "gate"),
    ("view omits resource publish", "WujiGpu.c", "\tgpu_view.gpu = gpu_regs;", "\tgpu_view.gpu = 0;", "gate"),
    ("the copy's look past the door", "WujiGpu.c", "\tif (gpu_admit()) {\n\t\treturn true;\n\t}\n\tconst bool bad = gpu_fault_seen();", "\tlck_mtx_lock(&gpu_lock);\n\tconst bool bad = gpu_fault_seen();", "dp"),
    ("DP private cmd skips admit", "WujiGpu.c", "\tif (gpu_admit()) {\n\t\treturn ENXIO;\n\t}\n\tvolatile uint32_t *to = (volatile uint32_t *)gpu_dp.va;",
     "\tlck_mtx_lock(&gpu_lock);\n\tvolatile uint32_t *to = (volatile uint32_t *)gpu_dp.va;", "dp"),
    ("a silent TLB is forgotten", "WujiGpu.c", "gpu_latch(GPU_BAD_SMMU | GPU_BAD_TLB);", "gpu_latch(GPU_BAD_SMMU);", "tlb"),
    ("quarantine prefix not recorded", "WujiGpu.c", "\t\tgpu_quarantine.prefix = bytes;", "\t\tgpu_quarantine.prefix = 0;", "tlb"),
    ("quarantine overwritten on second fault", "WujiGpu.c", "\tif (!gpu_quarantine.latched) {\n\t\tgpu_quarantine.latched = true;", "\tif (true) {\n\t\tgpu_quarantine.latched = true;", "tlb"),
    ("noncoherent changed after quarantine", "WujiGpu.c", "\tif (!gpu_admit()) {\n\t\tgpu_nc_lo = pa;", "\tgpu_enter();\n\tif (true) {\n\t\tgpu_nc_lo = pa;", "tlb"),
    ("its address is given back", "WujiGpu.c", "\t\tgpu_bo_quarantine(b);\n\t\treturn false;", "\t\tb->iova = 0;\n\t\treturn false;", "tlb"),
    ("its number is given back", "WujiGpu.c", "\tif (!gpu_torn()) {\n\t\tgpu_clients[client].used = false;", "\tif (true) {\n\t\tgpu_clients[client].used = false;", "tlb"),
    ("the rest of it is taken apart", "WujiGpu.c", "for (unsigned i = 0; !gpu_torn() && i < gpu_bo_limit", "for (unsigned i = 0; i < gpu_bo_limit", "tlb"),
    ("a new client after it", "WujiGpu.c", "gpu_ready && !gpu_torn() && window", "gpu_ready && window", "tlb"),
    ("half a map is not remembered", "WujiGpu.c", "\t\tb->iova = iova;\n\t\tgpu_bo_quarantine(b);", "\t\tgpu_bo_quarantine(b);", "tlb"),
    ("the old invalidate says nothing", "WujiGpu.c", "if (smmu_tlb_legacy(c)) {\n\t\t\treturn true;\n\t\t}\n\t\tgoto torn;", "return smmu_tlb_legacy(c) || true;", "tlb"),
    ("the scanout goes on after it", "WujiGpu.c", "\t\t\t\tgpu_bo_quarantine(&gpu_bos[i]);", "", "tlb"),
    ("maps after it", "WujiGpu.c", "gpu_snap_lock(client, &opens, true);\n\tif (err) {\n\t\treturn err;\n\t}\n\tstruct gpu_bo *b = gpu_bo_get(client, handle);",
     "gpu_snap_lock(client, &opens, false);\n\tif (err) {\n\t\treturn err;\n\t}\n\tgpu_door();\n\tstruct gpu_bo *b = gpu_bo_get(client, handle);", "tlb"),
    ("submits after it", "WujiGpu.c", "EBADF : gpu_torn() ? ENXIO : 0;", "EBADF : 0;", "tlb"),
    ("quiet after it", "WujiGpu.c", "gpu_state() == WUJI_GPU_RUN && __atomic_load_n(&gpu_full, __ATOMIC_ACQUIRE) && !gpu_torn() &&",
     "gpu_state() == WUJI_GPU_RUN && __atomic_load_n(&gpu_full, __ATOMIC_ACQUIRE) &&", "tlb"),
    ("the voting thread does not count", "WujiGpu.c", "\t    !__atomic_load_n(&gpu_bg, __ATOMIC_ACQUIRE) && (int32_t)(gpu_seqno - gpu_retired()) <= 0;",
     "\t    (int32_t)(gpu_seqno - gpu_retired()) <= 0;", "voters"),
    ("asleep it still counts", "WujiGpu.c", "(void)__atomic_sub_fetch(&gpu_bg, 1, __ATOMIC_RELEASE);", "(void)__atomic_sub_fetch(&gpu_bg, 0, __ATOMIC_RELEASE);", "voters"),
    ("it wakes up behind the door", "WujiGpu.c", "\t\tthread_block(THREAD_CONTINUE_NULL);\n\t}\n\tgpu_enter();", "\t\tthread_block(THREAD_CONTINUE_NULL);\n\t}\n\tlck_mtx_lock(&gpu_lock);", "voters"),
    ("the watch gives its count back", "WujiGpu.c", "\t\tgpu_bo_reap();   /* wuji: buffers of closed clients whose work has retired since */",
     "\t\tgpu_bg = 0;\n\t\tgpu_bo_reap();   /* wuji: buffers of closed clients whose work has retired since */", "voters"),
    ("200 ms without the count", "WujiGpu.c", "same = gpu_bg_sleep(200);", "same = (gpu_sleep(200), true);", "voters"),
    ("the busy row sleeps on its own", "WujiGpu.c", "same = gpu_bg_sleep(1000);", "same = (gpu_sleep(1000), true);", "voters"),
    ("the governor sleeps on its own", "WujiGpu.c", "\t\t\tsame = gpu_bg_block(0);\n\t\t\t(void)__atomic_exchange_n(&gpu_dcvs_kick", "\t\t\tsame = (thread_block(THREAD_CONTINUE_NULL), true);\n\t\t\t(void)__atomic_exchange_n(&gpu_dcvs_kick", "voters"),
    ("bg reads epoch late in block", "WujiGpu.c", "\tconst uint64_t epoch = gpu_bg_epoch;", "\tconst uint64_t epoch = __atomic_load_n(&gpu_epoch, __ATOMIC_ACQUIRE);", "rounds"),
    ("GT write not serialized with door", "WujiGpu.c", "\tgpu_enter();\n\tconst uint32_t state = __atomic_load_n(&gt_state, __ATOMIC_ACQUIRE);",
     "\tlck_mtx_lock(&gpu_lock);\n\tconst uint32_t state = __atomic_load_n(&gt_state, __ATOMIC_ACQUIRE);", "rounds"),
    ("gate ignores active GT lease", "WujiGpu.c", "&& !gpu_level_unknown && gt_idle", "&& !gpu_level_unknown", "rounds"),
    ("the last try after a round", "WujiGpu.c", "ok = same && gpu_vote_raw", "ok = gpu_vote_raw", "rounds"),
    ("a test's vote after a round", "WujiGpu.c", "\tif (!gpu_bg_sleep(200)) {", "\tif (!gpu_bg_sleep(200) && false) {", "rounds"),
    ("DCVS measures the sleep", "WujiGpu.c", "|| !same) {\n\t\t\tidle_since = t;", "|| false) {\n\t\t\tidle_since = t;", "rounds"),
    ("DCVS keeps stale kick over sleep", "WujiGpu.c", "\t\t\tfor (uint32_t l = 1; l < NGPU; l++) at_level[l] = 0;\n\t\t\t(void)__atomic_exchange_n(&gpu_dcvs_kick, 0, __ATOMIC_RELAXED);",
     "\t\t\tfor (uint32_t l = 1; l < NGPU; l++) at_level[l] = 0;", "rounds"),
    ("the governor measures the sleep", "WujiGpu.c", "\t\tif (!same) {\n\t\t\t(void)__atomic_exchange_n(&gpu_frame", "\t\tif (false) {\n\t\t\t(void)__atomic_exchange_n(&gpu_frame", "rounds"),
    ("the busy row measures the sleep", "WujiGpu.c", "\t\tif (!same) {\n\t\t\tlast_seq = gpu_seqno;", "\t\tif (false) {\n\t\t\tlast_seq = gpu_seqno;", "rounds"),
    ("the mailbox without its lock", "WujiGpu.c", "\tlck_mtx_lock(&wuji_aoss_lock);\n", "\t/* unlocked */\n", "mail"),
    ("the lock only until it is sent", "WujiGpu.c", "\t\tfor (unsigned t = 0; t < 1000 && st == QcomQmpSending; t++) { delay", "\t\tlck_mtx_unlock(&wuji_aoss_lock);\n\t\tfor (unsigned t = 0; t < 1000 && st == QcomQmpSending; t++) { delay", "mail"),
    ("an unanswered message is taken back", "WujiGpu.c", "\t/* Without an answer the message stays", "\tqcom_qmp_abandon(&q);\n\t/* Without an answer the message stays", "mail"),
    ("AOSS sends when lock absent", "WujiGpu.c", "\tif (!&wuji_aoss_lock) {\n\t\treturn false;\n\t}\n", "\t/* missing refusal */\n", "mail_nolock"),
    ("a GPU that runs, without its bus clock, is off", "WujiDeepGpu.c", "!(flags & WUJI_GPU_DISABLED) ||\n\t    (flags & ~(WUJI_GPU_DISABLED | WUJI_GPU_HELD | WUJI_GPU_LOCKS))", "false", "component"),
    ("disabled conflicts ignored", "WujiDeepGpu.c", "\t    (flags & ~(WUJI_GPU_DISABLED | WUJI_GPU_HELD | WUJI_GPU_LOCKS))) {", "\t    false) {", "component"),
    ("bus clock bit0 not checked", "WujiDeepGpu.c", "if ((look->value[1] & (WUJI_DEEP_BRANCH_OFF | 1u)) != 1u) return ENOTSUP;",
     "if (look->value[1] & WUJI_DEEP_BRANCH_OFF) return ENOTSUP;", "component"),
    ("no bus clock is no GPU", "WujiDeepGpu.c", "if ((look->value[1] & (WUJI_DEEP_BRANCH_OFF | 1u)) != 1u) return ENOTSUP;",
     "if ((look->value[1] & (WUJI_DEEP_BRANCH_OFF | 1u)) != 1u) return ENXIO;", "component"),
    ("half of the domain is enough", "WujiDeepGpu.c", "(look->value[2] | look->value[3])", "look->value[2]", "component"),
    ("no time is time enough", "WujiDeepGpu.c", "\tif (!limit_ms) return false;\n", "", "component"),
    ("positive budget expiry ignored", "WujiDeepGpu.c", "static bool gpu_expired(uint64_t until) {return ticks() >= until;}",
     "static bool gpu_expired(uint64_t until) {(void)until; return false;}", "component"),
    ("back omits look step", "WujiDeepGpu.c", "\t\tlook->step = 10;", "\t\tlook->step = 0;", "component"),
    ("refused at the door", "WujiGpu.c", "\tgpu_door();\n\treturn !gpu_clients", "\tif (gpu_held) return ENXIO;\n\treturn !gpu_clients", "bridge"),
    ("a submission past the door", "WujiGpu.c", "\tgpu_door();\n\treturn !gpu_clients", "\treturn !gpu_clients", "bridge"),
    ("bridge last-slice poll wait timeout skips re-read", "WujiGpu.c", "\t\t\tif (ns >= timeout_ns) {\n\t\t\t\treturn timeout_ns && gpu_fence_done(seq) ? 0 : ETIMEDOUT;",
     "\t\t\tif (ns >= timeout_ns) {\n\t\t\t\treturn ETIMEDOUT;", "bridge"),
    ("bridge last-slice irq wait timeout skips re-read", "WujiGpu.c", "\t\tif (now >= end) {\n\t\t\treturn timeout_ns && gpu_fence_done(seq) ? 0 : ETIMEDOUT;",
     "\t\tif (now >= end) {\n\t\t\treturn ETIMEDOUT;", "bridge"),
    ("a closed line is served", "WujiGpu.c", "if (in >= ((1u << 27) - 1))", "if ((in & ((1u << 27) - 1)) == ((1u << 27) - 1))", "line"),
    ("one handler too many", "WujiGpu.c", "if (in >= ((1u << 27) - 1))", "if (in & (1u << 31))", "line"),
    ("a handler does not say that it is inside", "WujiGpu.c", "&in, in + 1, true", "&in, in, true", "line"),
    ("a handler never leaves", "WujiGpu.c", "\t(void)__atomic_fetch_sub(&wuji_gpu_irq_gate, 1, __ATOMIC_RELEASE);\n", "", "line"),
    ("direct pandora_gpu_irq skips gate", "WujiGpu.c", "pandora_gpu_irq_gate(void)\n{\n\tif (!wuji_gpu_irq_enter()) {\n\t\treturn -1;\n\t}",
     "pandora_gpu_irq_gate(void)\n{", "line"),
    ("opened with a handler inside", "WujiGpuPerf.c", "(open && __atomic_load_n(&wuji_gpu_irq_gate, __ATOMIC_ACQUIRE) != WUJI_GPU_IRQ_CLOSED)",
     "(open && !(wuji_gpu_irq_gate & WUJI_GPU_IRQ_CLOSED))", "line"),
    ("any action is a query", "WujiGpuPerf.c", "action > WUJI_GPU_IRQ_OPEN || ", "", "line"),
    ("the storm goes on over a sleep", "WujiGpuPerf.c", "\t\tirq_window_abs = mach_absolute_time();\n\t\tirq_in_window = 0;\n\t\t__atomic", "\t\t__atomic", "line"),
    ("the empty ones go on over a sleep", "WujiGpu.c", "\tif (again) {\n\t\tgpu_irq_empty_run = 0;", "\tif (false) {\n\t\tgpu_irq_empty_run = 0;", "line"),
    ("looked at, and only then counted", "WujiGpu.c", "} while (!__atomic_compare_exchange_n(&wuji_gpu_irq_gate, &in, in + 1, true, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED));",
     "} while (false);\n\tusleep(1);\n\t__atomic_fetch_add(&wuji_gpu_irq_gate, 1, __ATOMIC_ACQUIRE);", "line, threads"),
]


def verify_d4():
    if not d4:
        return
    head = sp.check_output(["git", "-C", str(d4), "rev-parse", "HEAD"], text=True).strip()
    assert head == D4_EXPECTED_HEAD, f"D4 HEAD {head} != expected {D4_EXPECTED_HEAD}"
    print(f"d4 {head}")
    for rel in ("backend/wuji.inc", "backend/kernel.cc", "tests/wuji/bridge.cpp"):
        h = hashlib.sha256((d4 / rel).read_bytes()).hexdigest()
        print(f"  {rel}:{h}")


def build(sources, name, case=""):
    out = Path(tempfile.mkdtemp(prefix="u8-" + re.sub(r"\W+", "-", name) + "-"))
    g, perf, uc = (sources[f] for f in FILES[:3])

    def cut(a, b, source=g):
        assert source.count(a) == 1, a
        i = source.index(a)
        return source[i:source.index(b, i)]

    def maybe(a, b):
        return cut(a, b) if a in g else ""

    def emit(what, body):
        if name == "as it is" and not case:
            print("slice", what, hashlib.sha256(body.encode()).hexdigest())
        (out / (what + ".inc")).write_text(body.replace('"dsb sy"', '""'))

    fake = (tests / "wuji_gputest_host.c").read_text().split("// ---- the value:")[0]

    def change(old, new):
        nonlocal fake
        assert fake.count(old) == 1, old
        fake = fake.replace(old, new)

    for a, b in (("static void lck_mtx_lock", "static uint64_t gpu_busy_ticks"), ("#define GPU_HIST", "static bool gpu_ready")):
        change(cut(a, b, fake), "")
    for gone in (
        "static uintptr_t gpu_gmu, gpu_smmu_va;",
        "static struct { uint32_t cb; } gpu_smmu;",
        "static int gpu_lock, gpu_dcvs_chan;",
        "static uint64_t gpu_frame_longest_abs;",
        "static bool gpu_gov_frames;",
    ):
        change(gone, "")
    change("static struct { uintptr_t va; uint64_t pa; } gmu_bufs[4], gpu_bufs[3];", '#include "bufs.inc"')
    change("static uint32_t gpu_dcvs_kick, ", "static uint32_t ")
    change("static uint32_t gpu_seqno, ", "static uint32_t ")
    change("  va_list ap; va_start(ap, f); vsnprintf(", "  if (threaded) return;\n  va_list ap; va_start(ap, f); vsnprintf(")
    change('  stops += strstr(', '  if (on_say) on_say(last_log);\n  if (strstr(last_log, "may still know")) strcpy(torn_log, last_log);\n  stops += strstr(')
    change("return r == 0x58", "touch(); return (r & 0xffff) == 0x58")
    change("static uint64_t mach_absolute_time(void) { return now_ns; }", "static uint64_t mach_absolute_time(void) { return __atomic_load_n(&now_ns, __ATOMIC_RELAXED); }")
    change("return r == GMU_", "touch(); return r == GMU_")
    change("static uint32_t gr(uint32_t r) { return 1; }", "static uint32_t gr(uint32_t r) { touch(); return bus(r); }")
    change("static void gmu_wr(uint32_t r, uint32_t v) {", "static void gmu_wr(uint32_t r, uint32_t v) { touch();")
    change("static void thread_block(void *c)", "static int thread_block(void *c)")
    change("NSEC_PER_MSEC); }\nstatic void *current_thread", "NSEC_PER_MSEC); return 0; }\nstatic void *current_thread")
    change("static int thread_block(void *c) {", "static int thread_block(void *c) { if (threaded) { usleep(20); return 0; }")
    change("static int assert_wait_deadline(void *c, int i, uint64_t d) {", "static int assert_wait_deadline(void *c, int i, uint64_t d) { if (threaded) return 0;")
    change("static void gpu_sleep(unsigned ms) {", "static void gpu_sleep(unsigned ms) { if (ms == 5000) { watch_tick(); return; }")
    pe_start = "static bool PE_parse_boot_argn"
    pe_end = "struct sysctl_oid;"
    pe_body = cut(pe_start, pe_end, fake)
    pe_new = pe_body.replace("static bool PE_parse_boot_argn", "int PE_parse_boot_argn").replace(
        "const uint32_t a = !strcmp(n,",
        'if (!strcmp(n, "pudding_gpu")) { *(int *)v = level; return 1; }\n  const uint32_t a = !strcmp(n,',
    )
    change(pe_body, "#ifndef SLEEP_LINK\n" + pe_new + "#endif\n")
    change("#define weak_import unused", "#ifndef weak_import\n#define weak_import weak\n#endif")
    change("ring_mem[1] = retired;", "if (ring_mem[1] != retired) ring_mem[1] = retired;\n  fence_probe_hook();")
    if "gt_done" in g:
        change("gt_mail = 0;", "gt_mail = 0; gt_done = 0;")
    change(cut("#define LCK_SLEEP_DEFAULT 0", '#include "fault.inc"', fake), "")
    change('#include "fault.inc"', '#include "driver.inc"\n#include "fault.inc"')
    emit("fake", fake)
    emit("defines", "\n".join(re.findall(r"^#define (?:DCVS_|GMU_|HFI_|RBBM_|CP_|UCHE_CLIENT).*", g, re.M)))
    bufs = [
        cut("#define GMU_SID", "/*\n * Physically contiguous, zeroed, wired for good;"),
        cut("#define GPU_SID", "static bool\ngpu_level9(void)"),
        cut("static struct wuji_gpu_view_v2 gpu_view;", "extern const uint8_t *wuji_gpu_firmware") if "static uint32_t gpu_view_bits;" in g else "",
        cut("static uint32_t ring_wptr", "\nstatic uint32_t\ngr("),
    ]
    emit("bufs", "\n".join(bufs))
    emit("tables", cut("struct gpu_opp {", "/* cmd-db aux data"))
    emit("hfi", cut("enum { GMU_RING_PAD_WORD", "/* a8xx_hfi_send_perf_table. */"))
    emit("fault", cut("static uint32_t gpu_fault_fsr", "static uint64_t\ngpu_busy_ticks(void)"))
    emit("vote", cut("/* The last fence the ring retired", "/* The lowest level up to TOP whose"))
    emit("threads", cut("/* The lowest level up to TOP whose", "static void\ngpu_thread("))
    desktop = "#if XNU_TARGET_OS_OSX\n/* The macOS desktop"
    control = cut("/* ---- the whole machine's sleep", "/*\n * The external display's two blocks")
    stubs = "/* Only the separately linked"
    view_pub = maybe("static __attribute__((noinline, minsize)) void\ngpu_view_bank(", "#endif\n\n/* Level 14:")
    aoss_start = "/* WujiAudioPas.c:" if "/* WujiAudioPas.c:" in g else "#define WUJI_AOSS_PA"
    watch_start = "static __attribute__((noinline, minsize)) void\ngpu_watch(void)" if "static __attribute__((noinline, minsize)) void\ngpu_watch(void)" in g else "static void\ngpu_watch(void)"
    emit("driver", "\n".join([
        "" if stubs in control else maybe(stubs, "\n#endif"),
        cut(aoss_start, "static void\ngpu_acd_enable("),
        view_pub,
        maybe("/*\n * The door (wuji_gpu_hold)", desktop),
        cut("static bool\nsmmu_map_pages(struct smmu_ctx *c, uint64_t iova, uint64_t pa, const uint64_t *pages, uint64_t bytes,\n    unsigned perm);",
            "/* The buffer pool: physically contiguous, 1 GiB"),
        cut("/* adreno_pm4: PKT7", "/* a6xx_flush + fenced write"),
        cut("static uint32_t\npkt4(", "/* Until the ring timestamp reaches").replace("#define MEMPTRS_OFF       0x100u", "#define MEMPTRS_OFF 0"),
        cut(desktop, "/* ---- level 15:"),
        cut("static const struct gpu_bo *\ngpu_bo_at(", "/*\n * 0325: post15"),
        cut(watch_start, "/*\n * Patch 0198"),
    ]))
    emit("control", control + g[g.index("/*\n * The external display's two blocks"):])
    irq_start = min(i for i in (perf.find("/* WujiGpu.c (pudding 0216"), perf.find("#if defined(XNU_TARGET_OS_OSX)")) if i >= 0)
    emit("irq", perf[irq_start:])
    emit("uc", cut("case NativeAdrenoMethodSubmitManifest:", "case NativeAdrenoMethodWaitFence:", uc).replace("nullptr", "NULL"))
    (out / "WujiDeepGpu.c").write_text(sources["WujiDeepGpu.c"])
    flags = [
        "-O1", "-g", "-pthread", "-std=gnu11", "-Werror", "-Wno-format", "-Wno-macro-redefined", "-Wno-ignored-attributes",
        "-Wno-pointer-bool-conversion", "-DWUJI_DEEP_HOST_TEST", "-DXNU_TARGET_OS_OSX=1",
        "-I" + str(out), "-I" + str(package), "-I" + str(kit), "-I" + str(deep_dir),
    ]
    if "gpu_door(void)" not in g:
        flags.append("-DBEFORE")
    if "gpu_bg_sleep(unsigned ms)" not in g:
        flags.append("-DBEFORE_BG")
    if "GPU_BO_QUARANTINE" not in g:
        flags.append("-DBEFORE_TLB")
    if "irq_gate" not in perf:
        flags.append("-DBEFORE_IRQ")
    if "gpu_quarantine" not in g:
        flags.append("-DBEFORE_Q")
    if "gpu_view_publish(" not in g:
        flags.append("-DBEFORE_VIEW")
    if "gt_done" not in g:
        flags.append("-DBEFORE_GT_DONE")
    if "pandora_gpu_irq_gate" not in g:
        flags.append("-DBEFORE_IRQ2")
    san = os.getenv("SAN", "address,undefined")
    san_flags = ["-fsanitize=" + san, "-fno-sanitize-recover=all"] if san != "none" else []
    flags += san_flags
    files = [tests / "wuji_deep_gpu_host.c", out / "WujiDeepGpu.c", package / "QcomQmp.c"]
    files += [kit / ("ArmSmmu4K" + n + ".c") for n in ("", "Context", "Program")]

    if case == "mail_nolock":
        nl_flags = [*flags, "-DNOLOCK", "-Dweak_import=weak"]
        sp.run([os.getenv("CC", "clang"), *nl_flags, *files, "-o", out / "run"], check=True)
        return out / "run"

    if case == "sleep":
        joint_dir = deep_dir.parent / "joint"
        assert (joint_dir / "fake.h").is_file(), f"missing {joint_dir / 'fake.h'}"
        (out / "deep_tu.cpp").write_text(
            '#include "WujiDeep.cpp"\n'
            'extern "C" const uint64_t wuji_deep_tag = 0x1234567812345678ull;\n'
            'extern "C" void joint_deep_allow_all(void) { D.passed.timer = 0x1fu; D.passed.alarm = 0x1eu; }\n'
        )
        c_files = [*files, package / "QcomSmem.c"]
        c_objs = [out / (f.stem + ".o") for f in c_files]
        c_flags = [f for f in flags if f != "-I" + str(deep_dir)] + ["-I" + str(joint_dir), "-I" + str(package / "Sm8850Platform"), "-DSLEEP_LINK"]
        for f, o in zip(c_files, c_objs):
            extra = ["-Wno-unused-parameter", "-Wno-unused-function"] if f.name == "QcomSmem.c" else []
            sp.run([os.getenv("CC", "clang"), *c_flags, *extra, "-c", f, "-o", o], check=True)
        cxx_san = ["-fsanitize=thread", "-mllvm", "-tsan-distinguish-volatile=1"] if san == "thread" else san_flags
        cxx_link_san = ["-fsanitize=thread"] if san == "thread" else san_flags
        cxx_base = [
            os.getenv("CXX", "clang++"), "-std=gnu++20", "-O1", "-g", "-pthread",
            "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-unused-function", "-Wno-unknown-attributes", "-Wno-misleading-indentation",
            *cxx_san, "-I" + str(joint_dir), "-I" + str(package), "-I" + str(package / "Sm8850Platform"), "-I" + str(kit),
        ]
        sp.run([*cxx_base, "-DWUJI_DEEP_HOST_TEST", "-c", out / "deep_tu.cpp", "-o", out / "deep_tu.o"], check=True)
        faster = "20" if san == "thread" else "40"
        sp.run([*cxx_base, "-DWUJI_SLEEP_HOST_TEST", "-DFAST=" + faster, "-c", tests / "wuji_deep_gpu_sleep.cpp", "-o", out / "sleep_tu.o"], check=True)
        sp.run([os.getenv("CXX", "clang++"), *cxx_link_san, out / "sleep_tu.o", out / "deep_tu.o", *c_objs, "-o", out / "run", "-pthread"], check=True)
        return out / "run"

    if case == "bridge":
        emit("ret", cut("pudding_gpu_ret(int err)", "class AGXDeviceUserClient", uc))
        theirs = (d4 / "tests/wuji/bridge.cpp").read_text()
        for old, new in (
            ("int IOConnectCallMethod(", "static int bridge_call("),
            ("int main() {\n    setbuf", "[[maybe_unused]] static int bridge_main() {\n    setbuf"),
            ('"../../backend/kernel.cc"', f'"{d4}/backend/kernel.cc"'),
            ('"../../backend/adreno.h"', f'"{d4}/backend/adreno.h"'),
        ):
            assert theirs.count(old) == 1, old
            theirs = theirs.replace(old, new)
        (out / "d4.inc").write_text(theirs)
        objects = [out / (f.stem + ".o") for f in files]
        for f, o in zip(files, objects):
            sp.run([os.getenv("CC", "clang"), *flags, "-DBRIDGE", "-c", f, "-o", o], check=True)
        sp.run(
            [
                os.getenv("CXX", "clang++"), "-std=c++20", "-w", "-g", "-O1", "-pthread", "-DWUJI_4147",
                *san_flags, "-I" + str(out), "-I" + str(d4 / "tests/wuji"), "-I" + str(d4 / "tests/backend/include"),
                "-I" + str(d4), "-I" + str(d4 / "d4/host-build/mesa/include"),
                tests / "wuji_deep_gpu_bridge.cpp", *objects, "-o", out / "run",
            ],
            check=True,
        )
        return out / "run"

    sp.run([os.getenv("CC", "clang"), *flags, *files, "-o", out / "run"], check=True)
    return out / "run"


# Words the driver has always read without the lock: the fence the GPU writes (flush_dcache64 fetches it here), and the last one issued.
(Path(tempfile.gettempdir()) / "u8-tsan").write_text("race_top:pandora_gpu_wait\nrace_top:gpu_fence_done\nrace_top:flush_dcache64\n")
os.environ["TSAN_OPTIONS"] = "report_thread_leaks=0:suppressions=" + str(Path(tempfile.gettempdir()) / "u8-tsan")
os.environ["ASAN_OPTIONS"] = "detect_leaks=0"


def summarize_failure(said):
    lines = [ln.strip() for ln in said.splitlines() if ln.strip()]
    for pat in (
        r":\d+:",
        r"(?:Assertion|CHECK|FAIL|NEED|the GPU is touched behind the door|AddressSanitizer|UndefinedBehaviorSanitizer|ThreadSanitizer|SUMMARY:|FAILED:)",
    ):
        for ln in lines:
            if re.search(pat, ln):
                return ln[:160]
    return lines[0][:160] if lines else "(no stderr)"


def run_case(run, case, quiet=False):
    timeout_s = 120 if case in ("bridge", "sleep") else 60
    try:
        r = sp.run([run, case], timeout=timeout_s, capture_output=True, text=True, errors="replace")
        code, said = r.returncode, r.stdout + r.stderr
    except sp.TimeoutExpired as exc:
        code = "timeout"
        out = (exc.stdout or "") + (exc.stderr or "")
        said = out.decode("utf-8", errors="replace") if isinstance(out, bytes) else out
    if not quiet:
        print(f"{case}: {'ok' if code == 0 else 'FAILED ' + str(code)}", flush=True)
        if code:
            print("  " + "\n  ".join(said.strip().splitlines()[:40]), flush=True)
    if code == 0:
        return "ok", 0, ""
    if code == "timeout":
        return "timeout", "timeout", summarize_failure(said)
    return "assert", code, summarize_failure(said)


verify_d4()
sources = {f: (package / f).read_text() for f in FILES}
wanted = [a for a in sys.argv[1:] if a != "--mutate"] or (
    ["threads", "nc_threads", "line, threads", "sleep"] + ["bridge"] * bool(d4) if os.getenv("SAN") == "thread" else CASES
)
bad = 0
if "--mutate" not in sys.argv:
    print("sources", *(f"{f}:{hashlib.sha256(t.encode()).hexdigest()}" for f, t in sources.items()), sep="\n  ")
    base_run = build(sources, "as it is")
    special = {}
    for c in wanted:
        exe = special.setdefault(c, build(sources, c, c)) if c in ("bridge", "mail_nolock", "sleep") else base_run
        st, _, _ = run_case(exe, c)
        bad += st != "ok"
    print(f"{len(wanted) - bad} of {len(wanted)} cases pass")
else:
    ran = hits = timeouts = missed = 0
    for name, file, old, new, case in DEFECTS:
        if case not in wanted:
            continue
        assert sources[file].count(old) == 1, (name, file, sources[file].count(old))
        exe = build({**sources, file: sources[file].replace(old, new)}, name, case if case in ("bridge", "mail_nolock", "sleep") else "")
        st, rc, detail = run_case(exe, case, quiet=True)
        if st == "assert":
            print(f"seen    [rc={rc}] {name} ({case}) :: {detail}", flush=True)
            hits += 1
        elif st == "timeout":
            print(f"TIMEOUT [rc=timeout] {name} ({case}) :: {detail}", flush=True)
            timeouts += 1
            bad += 1
        else:
            print(f"MISSED  [rc=0] {name} ({case})", flush=True)
            missed += 1
            bad += 1
        ran += 1
    print(f"{hits} assertion-hit, {timeouts} timeout, {missed} missed (of {ran} defects)")
raise SystemExit(bool(bad))
