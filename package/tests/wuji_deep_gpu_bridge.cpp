// SPDX-License-Identifier: BSD-2-Clause-Patent
// The Metal driver's backend over a sleep of the machine: D4 e9f6e88's kernel.cc and wuji.inc as they are,
// on the kernel's submission, buffers and fences as they are (wuji_deep_gpu_host.c).
// Covers sleep Pending->Issued, 300 sleeps x 3 queues, TLBI lost, issuedRange 4-state contract, closed queue
// snapshot, >2048 history truncation, tail failure & monotonic fault, cross-door close, and last-slice wait patience.
// Built by wuji_deep_gpu_host.py when D4 is set. It says nothing about driver/Submissions.mm, the real GPU or the tablet.
#include "d4.inc"
extern "C" {                                                    // wuji_deep_gpu_host.c
int driver_import(uint64_t bytes, uint64_t *handle);
int driver_map(uint64_t handle, uint64_t iova);
int driver_free(uint64_t handle);
int driver_submit(int method, const void *in, size_t bytes, void *out);
int driver_wait(uint64_t fence, uint64_t ns);
void driver_start(void);
void driver_sleep(bool on);
void driver_tlb_is_silent(void);
void driver_set_auto_retire(bool on);
void driver_set_irq_mode(bool on);
void driver_set_fast_slice(bool on, uint32_t retire_on_slice);
void driver_reset_probes(void);
void driver_retire_all(void);
}
#undef ETIMEDOUT
enum { ETIMEDOUT = 60 };                                        // the kernel's, not this computer's
constexpr int kIOReturnSuccess = 0;
constexpr int kIOReturnError = int(0xe00002bc);
static int
#include "ret.inc"

static std::mutex names;
static std::map<uint64_t, uint64_t> handles;                    // bridge.cpp's: the driver's
static uint64_t named(uint64_t h) { std::lock_guard lock(names); return handles.at(h); }
static std::atomic<int> inject_fail_submit_at{0};
static std::atomic<int> driver_submit_calls{0};

int IOConnectCallMethod(unsigned port, unsigned method, const uint64_t *a, unsigned b, const void *in, size_t n, uint64_t *c, unsigned *d, void *out, size_t *s) {
    if (method == NativeAdrenoMethodSubmit || method == NativeAdrenoMethodSubmitManifest) {
        const int call_no = ++driver_submit_calls;
        const int fail_at = inject_fail_submit_at.load(std::memory_order_acquire);
        if (fail_at > 0 && call_no == fail_at) return kIOReturnBadArgument;
        NativeAdrenoAbiSubmitManifest m{};
        memcpy(&m, in, n);
        auto &r = reinterpret_cast<NativeAdrenoAbiSubmit &>(m);
        for (unsigned i = 0; i < r.buffer_count; i++) r.buffers[i].handle = named(r.buffers[i].handle);
        const int rc = driver_submit(int(method), &m, n, out);
        return rc == -101 ? kIOReturnBadArgument : rc == -102 ? kIOReturnTimeout : pudding_gpu_ret(rc);
    }
    if (method == NativeAdrenoMethodWaitFence) {
        const auto r = request<NativeAdrenoAbiWaitFence>(in, n);
        driver_reset_probes();
        return pudding_gpu_ret(driver_wait(r.fence, r.timeout_ns));
    }
    if (method == NativeAdrenoMethodBoFree)
        if (const int rc = driver_free(named(request<NativeAdrenoAbiBoFree>(in, n).handle))) return pudding_gpu_ret(rc);
    if (method == NativeAdrenoMethodBoMap) {
        const auto r = request<NativeAdrenoAbiBoMap>(in, n);
        if (const int rc = driver_map(named(r.handle), r.iova)) return pudding_gpu_ret(rc);
    }
    const int rc = bridge_call(port, method, a, b, in, n, c, d, out, s);
    if (!rc && (method == NativeAdrenoMethodBoAlloc || method == NativeAdrenoMethodBoImport)) {
        const uint64_t h = static_cast<NativeAdrenoAbiBoAllocReply *>(out)->handle;
        uint64_t bytes, mine;
        { std::lock_guard lock(guard); bytes = sizes.at(h); }
        if (const int bad = driver_import(bytes, &mine)) return pudding_gpu_ret(bad);
        std::lock_guard lock(names);
        handles[h] = mine;
    }
    return rc;
}

#define NEED(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s (lost %d)\n", __FILE__, __LINE__, #x, lost()); _exit(1); } } while (0)
struct Work { GpuSubmit r; GpuIb ib; };
struct Work2 { GpuSubmit r; GpuIb ib[2]; };
struct WaitWork { GpuSubmit r; GpuPoint wait; };

static uint64_t give_at(const GpuQueueCreated &q, const GpuBoCreated &b, int line) {
    GpuSubmitted result{};
    const int rc = call(GpuMethodSubmit, Work{{q.handle, 1, 0, 0, 0}, {b.iova, 8, 0}}, &result);
    if (rc) { fprintf(stderr, "%s:%d (from %d): give failed rc=%#x (lost %d)\n", __FILE__, __LINE__, line, rc, lost()); _exit(1); }
    return result.value;
}
#define give(q, b) give_at((q), (b), __LINE__)
static IssueStatus now(const GpuQueueCreated &q, uint64_t v) { return issued_range(q.handle, v, v, false); }

static void run_sub(const char *tag, void (*fn)()) {
    fflush(stdout); fflush(stderr);
    pid_t pid = fork();
    if (!pid) {
        driver_start();
        NEED(connect(1));
        fn();
        fflush(stdout);
        _exit(0);
    }
    int st = 0;
    NEED(waitpid(pid, &st, 0) == pid);
    if (st) { fprintf(stderr, "FAIL bridge subcase %s (status %d)\n", tag, st); _exit(1); }
}

static void sub_main_sleep_and_tlbi() {
    const auto q = queue(), other = queue();
    const auto b = buffer();
    NEED(give(q, b) == 1 && !waitFor(q.handle, 1) && now(q, 1) == IssueStatus::Issued);

    // 1. Longer than the backend waits for a GPU without progress (12 s): the work stays Pending, and nothing is lost.
    driver_sleep(true);
    std::atomic<bool> made{};
    std::thread app([&] { NEED(give(q, b) == 2); }), second([&] { NEED(give(other, b) == 1); }), maker([&] { buffer(); made = true; });
    for (int i = 0; i < 130; i++) {
        std::this_thread::sleep_for(milliseconds(100));
        NEED(now(q, 2) == IssueStatus::Pending && now(other, 1) == IssueStatus::Pending && !slot(q.fault_slot) && !lost() && !made);
        NEED(waitFor(q.handle, 2, mach_absolute_time() + 1000) == kIOReturnTimeout);
    }
    // issued_range(wait=true) blocks while Pending and wakes as Issued when door opens.
    std::atomic<IssueStatus> waited_st{IssueStatus::Unknown};
    std::thread waiter([&] { waited_st = issued_range(q.handle, 2, 2, true); });
    std::this_thread::sleep_for(milliseconds(20));
    NEED(waited_st == IssueStatus::Unknown);
    driver_sleep(false);
    waiter.join();
    NEED(waited_st == IssueStatus::Issued);
    NEED(!waitFor(q.handle, 2) && !waitFor(other.handle, 1) && now(q, 2) == IssueStatus::Issued && now(other, 1) == IssueStatus::Issued);
    app.join(); second.join(); maker.join();
    puts("PASS asleep for 13 s: Pending, then Issued; not lost");

    // 2. 300 sleeps under 3 concurrent queues
    std::atomic<bool> enough{};
    std::atomic<unsigned> submitted{};
    std::vector<std::thread> apps;
    for (int t = 0; t < 3; t++) apps.emplace_back([&] {
        const auto mine = queue();
        const auto own = buffer();
        uint64_t v = 0;
        while (!enough) {
            for (int i = 0; i < 3; i++) NEED(give(mine, own) == ++v);
            NEED(!waitFor(mine.handle, v) && issued_range(mine.handle, 1, v, false) == IssueStatus::Issued && !slot(mine.fault_slot));
            submitted += 3;
        }
    });
    for (int i = 0; i < 300; i++) { driver_sleep(true); std::this_thread::sleep_for(microseconds(500)); driver_sleep(false); std::this_thread::sleep_for(microseconds(500)); }
    enough = true;
    for (auto &a : apps) a.join();
    NEED(!lost() && submitted);
    printf("PASS 300 sleeps under %u submissions of three queues: all of them issued, none lost\n", unsigned(submitted));

    // 3. TLBI silent -> lost at once; already-issued stays Issued, future returns Failed
    const auto last = buffer();
    NEED(!waitFor(q.handle, give(q, b)));
    driver_tlb_is_silent();
    NEED(!call(GpuMethodClose, GpuHandle{last.handle}));
    for (int i = 0; i < 400 && !lost(); i++) std::this_thread::sleep_for(milliseconds(5));
    NEED(lost());
    GpuSubmitted result{};
    NEED(call(GpuMethodSubmit, Work{{q.handle, 1, 0, 0, 0}, {b.iova, 8, 0}}, &result) == kIOReturnAborted);
    NEED(issued_range(q.handle, 1, 3, false) == IssueStatus::Issued);
    NEED(issued_range(q.handle, 4, 4, true) == IssueStatus::Failed && waitFor(q.handle, 4) == kIOReturnAborted);
    puts("PASS a TLB that does not answer: lost at once, issued stays Issued, future Failed");
}

static void sub_d4_contract() {
    const auto q = queue();
    const auto b = buffer();
    GpuEventCreated ev{};
    NEED(!call(GpuMethodEventCreate, GpuEventCreate{0, 0, 0}, &ev));

    // 1. Unknown cases: zero, reversed, non-existent handle, non-queue event handle
    NEED(issued_range(q.handle, 0, 1, false) == IssueStatus::Unknown);
    NEED(issued_range(q.handle, 1, 0, false) == IssueStatus::Unknown);
    NEED(issued_range(q.handle, 3, 2, false) == IssueStatus::Unknown);
    NEED(issued_range(0xdeadbeefull, 1, 1, false) == IssueStatus::Unknown);
    NEED(issued_range(ev.handle, 1, 1, false) == IssueStatus::Unknown);
    NEED(issued_range(ev.handle, 1, 1, true) == IssueStatus::Unknown);

    // 2. Closed queue snapshot (closed_queues)
    const auto qc = queue();
    NEED(give(qc, b) == 1 && give(qc, b) == 2 && !waitFor(qc.handle, 2));
    NEED(!call(GpuMethodClose, GpuHandle{qc.handle}));
    NEED(issued_range(qc.handle, 1, 2, false) == IssueStatus::Issued);
    NEED(issued_range(qc.handle, 1, 3, false) == IssueStatus::Unknown);
    NEED(issued_range(qc.handle, 3, 3, true) == IssueStatus::Unknown);     // does not hang on closed queue

    // 3. History truncation (> 2048 failed submissions via 3 waves x 700 sourceless waits = 2100 failed -> 52 dropped)
    const auto qh = queue();
    uint64_t total_dead = 0;
    for (int wave = 0; wave < 3; wave++) {
        GpuEventCreated dead_ev{};
        NEED(!call(GpuMethodEventCreate, GpuEventCreate{0, 0, 0}, &dead_ev));
        for (int j = 0; j < 700; j++) {
            GpuSubmitted res{};
            NEED(!call(GpuMethodSubmit, WaitWork{{qh.handle, 0, 0, 1, 0}, {dead_ev.handle, 1}}, &res) && res.value == ++total_dead);
        }
        NEED(!call(GpuMethodClose, GpuHandle{dead_ev.handle}));            // closes event without signaling -> mark_dead_jobs retires all 700
        NEED(!waitFor(qh.handle, total_dead));
    }
    // 2100 - 2048 = 52 earliest failures dropped (history_dropped_up_to == 52)
    NEED(issued_range(qh.handle, 1, 1, false) == IssueStatus::Unknown);
    NEED(issued_range(qh.handle, 52, 52, false) == IssueStatus::Unknown);
    NEED(issued_range(qh.handle, 53, 53, false) == IssueStatus::Failed);
    NEED(issued_range(qh.handle, total_dead, total_dead, false) == IssueStatus::Failed);
    // Normal job 2101 succeeds; range [2101, 2101] is Issued while [1, 2101] is Failed (53..2100 failed)
    NEED(give(qh, b) == total_dead + 1 && !waitFor(qh.handle, total_dead + 1));
    NEED(issued_range(qh.handle, total_dead + 1, total_dead + 1, false) == IssueStatus::Issued);
    NEED(issued_range(qh.handle, 1, total_dead + 1, false) == IssueStatus::Failed);
    NEED(!lost());

    // 4. Tail failure (batch 2 of 2-batch job fails with kIOReturnBadArgument) & monotonic record_fault
    const auto qt = queue();
    NEED(give(qt, b) == 1 && !waitFor(qt.handle, 1));
    const int base_calls = driver_submit_calls.load(std::memory_order_acquire);
    inject_fail_submit_at.store(base_calls + 2, std::memory_order_release); // batch 1 succeeds, batch 2 fails
    GpuSubmitted res{};
    NEED(!call(GpuMethodSubmit, Work2{{qt.handle, 2, 0, 0, 0}, {{b.iova, 8, 0}, {b.iova, 8, GpuIbBegins}}}, &res) && res.value == 2);
    NEED(!waitFor(qt.handle, 2));
    inject_fail_submit_at.store(0, std::memory_order_release);
    NEED(!lost());
    NEED(issued_range(qt.handle, 1, 1, false) == IssueStatus::Issued);
    NEED(issued_range(qt.handle, 2, 2, false) == IssueStatus::Failed);
    NEED(slot(qt.fault_slot) == 2);
    // Earlier/later checks: fault_slot stays monotonic
    NEED(give(qt, b) == 3 && !waitFor(qt.handle, 3) && slot(qt.fault_slot) == 2);

    // 5. Cross-door close: GpuMethodClose while issuing_job is blocked inside kernel Submit at GPU door
    const auto qd = queue();
    driver_sleep(true);
    const int calls_before = driver_submit_calls.load(std::memory_order_acquire);
    std::atomic<uint64_t> door_val{0};
    std::thread door_app([&] { door_val = give(qd, b); });
    // Wait until door_app has actually entered kernel Submit with issuing_job set and blocked at gpu_door
    for (int i = 0; i < 400 && driver_submit_calls.load(std::memory_order_acquire) == calls_before; i++)
        std::this_thread::sleep_for(milliseconds(5));
    NEED(driver_submit_calls.load(std::memory_order_acquire) > calls_before);
    NEED(issued_range(qd.handle, 1, 1, false) == IssueStatus::Pending);
    // Close qd while its job 1 is issuing_job blocked at the door! mark_dead_jobs must NOT kill issuing_job.
    NEED(!call(GpuMethodClose, GpuHandle{qd.handle}));
    std::this_thread::sleep_for(milliseconds(20));
    driver_sleep(false);
    door_app.join();
    NEED(door_val == 1);
    NEED(issued_range(qd.handle, 1, 1, true) == IssueStatus::Issued);
    NEED(issued_range(qd.handle, 2, 2, false) == IssueStatus::Unknown);
    NEED(!lost());
    puts("PASS D4 contract: Unknown, closed snapshot, >2048 truncation, tail failure, cross-door close");
}

static void sub_patience_last_slice_ok() {
    // Blocker #3 + #8: 5 slices time out, 6th (last slice before 12s patience) completes before timeout re-read -> NOT lost!
    for (int irq_mode = 0; irq_mode < 2; irq_mode++) {
        const auto q = queue();
        const auto b = buffer();
        driver_set_auto_retire(false);
        driver_set_irq_mode(irq_mode != 0);
        driver_set_fast_slice(true, 6);
        const uint64_t v = give(q, b);
        NEED(!waitFor(q.handle, v));
        NEED(!lost() && !slot(q.fault_slot) && now(q, v) == IssueStatus::Issued);
        driver_set_fast_slice(false, 0);
        driver_set_auto_retire(true);
    }
    driver_set_irq_mode(false);
    puts("PASS patience last-slice wait re-read (poll & IRQ): completed on 6th slice, NOT lost");
}

static void sub_patience_stuck_lost() {
    // Negative control: truly stuck across all 6 slices (12s patience) -> lost()!
    const auto q = queue();
    const auto b = buffer();
    driver_set_auto_retire(false);
    driver_set_irq_mode(false);
    driver_set_fast_slice(true, 0);                                         // never retires
    const uint64_t v = give(q, b);
    NEED(waitFor(q.handle, v) == kIOReturnAborted);
    NEED(lost() && slot(q.fault_slot) == v);
    puts("PASS patience stuck negative control: 6 unretired slices -> lost");
}

int main() {
    setbuf(stdout, nullptr);
    run_sub("main-sleep-tlbi", sub_main_sleep_and_tlbi);
    run_sub("d4-contract", sub_d4_contract);
    run_sub("patience-last-slice-ok", sub_patience_last_slice_ok);
    run_sub("patience-stuck-lost", sub_patience_stuck_lost);
    return 0;
}
