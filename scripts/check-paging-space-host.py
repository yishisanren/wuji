#!/usr/bin/env python3
"""Host check of 0111: what the memorystatus thread does when the compressor or the swap space fills up under macOS.

usage: check-paging-space-host.py XNU_TREE     (a tree with the macOS patches applied)

Takes memorystatus_pick_action() and the health check from kern_memorystatus_policy.c, memstat_perform_shortage_action()
with the choice and the end of a process, memstat_evaluate_page_shortage(), the walk through the bands and the wake from
the compressor from kern_memorystatus.c and the pool sizing from vm_compressor.c as they are, and runs them against one
queue of processes, a clock and stand-ins for the rest.
Ends with one line per case and exits 1 when one is wrong. --mutate also breaks each rule once and expects a failure."""
import concurrent.futures, pathlib, re, subprocess, sys, tempfile

args = [a for a in sys.argv[1:] if a != "--mutate"]
tree = pathlib.Path(args[0])


def cut(path, start, end):
    text = (tree / path).read_text()
    at = text.index(start)
    return text[at:text.index(end, at) + len(end)]


policy = "bsd/kern/kern_memorystatus_policy.c"
memstat = "bsd/kern/kern_memorystatus.c"
source = {
    "evaluate": cut(policy, "static void\nmemstat_evaluate_health_conditions(", "\n}\n"),
    "health": cut(policy, "static bool\nmemstat_is_system_healthy(", "\n}\n"),
    "cause": cut(policy, "static uint32_t\nmemorystatus_pick_kill_cause(", "\n}\n"),
    "pick": cut(policy, "memorystatus_action_t\nmemorystatus_pick_action(", "\n}\n"),
    "short": cut("bsd/kern/kern_memorystatus.c", "bool\nmemstat_evaluate_page_shortage(\n	bool *should_enforce_memlimits,", "\n}\n"),
    "wake": cut("bsd/kern/kern_memorystatus.c", "void\nmemorystatus_respond_to_compressor_exhaustion(", "\n}\n"),
    "pause": cut(memstat, "/* When this shortage was first seen (MAS)", "\nbool\nmemstat_shortage_is_paused(").rsplit("bool\n", 1)[0]
    + cut(memstat, "bool\nmemstat_shortage_is_paused(", "\n}\n"),
    "pages": "#if CONFIG_JETSAM && " + cut("osfmk/vm/vm_page.h", "!XNU_TARGET_OS_OSX\n\n#define VM_CHECK_MEMORYSTATUS \\\n", "#endif /* CONFIG_JETSAM && !XNU_TARGET_OS_OSX */\n"),
    "queue": cut(memstat, "proc_t\nmemorystatus_get_first_proc_locked(", "\n}\n") + cut(memstat, "proc_t\nmemorystatus_get_next_proc_locked(", "\n}\n"),
    "may": cut(memstat, "static bool\nmemstat_shortage_may_end_locked(", "\n}\n"),
    "largest": cut(memstat, "static proc_t\nmemstat_largest_process(", "\n}\n"),
    "end": cut(memstat, "static bool\nmemstat_shortage_end(", "\n}\n"),
    "action": cut(memstat, "static bool\nmemstat_perform_shortage_action(", "\n}\n"),
    "loop": cut(memstat, "		if (killed && is_reason_thrashing(cause)) {", "\n	}\n").rsplit("	}\n", 1)[0],
    "notify": cut("bsd/kern/kern_memorystatus_notify.c", "#if CONFIG_JETSAM && XNU_TARGET_OS_OSX\n/*\n * A macOS userspace on the jetsam configuration: nothing from this thread.", "#endif\n"),
    "limits": cut("osfmk/vm/vm_compressor.c", "bool\nvm_compressor_compressed_pages_nearing_limit(", "\n}\n")
    + cut("osfmk/vm/vm_compressor.c", "static bool\nvm_compressor_segments_nearing_limit(", "\n}\n")
    + cut("osfmk/vm/vm_compressor.c", "bool\nvm_compressor_low_on_space(", "\n}\n")
    + cut("osfmk/vm/vm_compressor.c", "bool\nvm_compressor_out_of_space(", "\n}\n"),
    "count": cut("osfmk/vm/vm_compressor.c", "uint32_t\nvm_compressor_pages_compressed(", "\n}\n"),
    "acct": cut("osfmk/vm/vm_compressor.c", "#if CONFIG_FREEZE\n#if XNU_TARGET_OS_OSX", "#endif /* CONFIG_FREEZE */\n"),
    "size": cut("osfmk/vm/vm_compressor.c", "	if (compressor_pool_max_size > max_mem) {", "	/*\n	 * Submap needs space for:"),
}
header = (tree / "bsd/sys/kern_memorystatus.h").read_text()
source["bits"] = "".join(re.findall(r"^#define (?:P_MEMSTAT|JETSAM_PRIORITY)_\w+[ \t]+(?:-?\w+|JETSAM_\w+).*\n", header, re.M))
source["bits"] = re.sub(r"/\*.*", "", source["bits"])
actions = (tree / "bsd/kern/kern_memorystatus_internal.h").read_text()
source["status"] = actions[actions.index("typedef struct memorystatus_system_health_s {"):].split("*memorystatus_system_health_t;")[0] + "*memorystatus_system_health_t;"
source["enum"] = "typedef enum {\n" + actions[actions.index("MEMORYSTATUS_KILL_HIWATER"):].split(");")[0] + "} memorystatus_action_t;\n"
source["size"] = "#if 1\n" + source["size"].rsplit("	/*\n", 1)[0]   # it starts behind the #else of the large layout

HEAD = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#undef __x86_64__   /* the tablet is not */
#define CONFIG_JETSAM 1
#define CONFIG_FREEZE 1
#define CONFIG_PHANTOM_CACHE 1
#define XNU_TARGET_OS_OSX 1
#define VM_PRESSURE_EVENTS 1
#define PAGE_SIZE 4096
#define PAGE_SIZE_64 4096ull
#define FALSE false
#define TRUE true
#define __unused __attribute__((unused))
#define assertf(c, ...) assert(c)
#define assert3u(a, op, b) assert((a) op (b))
#define os_atomic_load(p, how) (*(p))
#define os_atomic_store(p, v, how) (*(p) = (v))
#define os_atomic_xchg(p, v, how) __atomic_exchange_n(p, v, __ATOMIC_SEQ_CST)
#define _Atomic
#define os_sub_overflow(a, b, r) __builtin_sub_overflow((uint64_t)(a), (uint64_t)(b), r)
#define memorystatus_log(...) snprintf(said, sizeof said, __VA_ARGS__)
#define memorystatus_log_info(...) ((void)0)
#define memorystatus_log_debug(...) ((void)0)
#define panic(...) abort()
#define bzero(p, n) memset(p, 0, n)
#define SECOND 1000000000ull
#define PE_parse_boot_argn(...) ((void)0)
typedef uint32_t memorystatus_kill_cause_t;
typedef uint64_t vm_size_t;
typedef bool boolean_t;
typedef void *os_reason_t;
typedef void *thread_call_t;
typedef void *thread_call_param_t;
static char said[256];
enum { kMemorystatusKilled = 1, kMemorystatusKilledHiwat, kMemorystatusKilledVMPageShortage, kMemorystatusKilledVMCompressorSpaceShortage,
	kMemorystatusKilledVMCompressorThrashing, kMemorystatusKilledFCThrashing, kMemorystatusKilledZoneMapExhaustion,
	kMemorystatusKilledVMPageoutStarvation, kMemorystatusKilledLowSwap, kMemorystatusKilledIdleExit, kMemorystatusKilledLongIdleExit,
	kMemorystatusKilledProcThrashing };
HEALTH
typedef struct { bool limit_to_low_bands, post_snapshot; uint32_t errors; uint64_t memory_reclaimed; } *jetsam_state_t;
static uint64_t clock_now, call_at;
static int idle_count;
static bool memorystatus_swap_all_apps, jetsam_kill_on_low_swap, memstat_reaper_is_currently_sweeping;
static uint64_t mach_absolute_time(void) { return clock_now; }
#define NSEC_PER_SEC SECOND
#define NSEC_PER_MSEC 1000000ull
#define absolutetime_to_nanoseconds(t, ns) (*(ns) = (t))
#define clock_interval_to_deadline(n, unit, t) (*(t) = clock_now + (n) * (unit))
#define thread_call_enter_delayed(call, at) ((void)(call), call_at = (at))
static int wakes, notes, purges, refs, locked;
static void memorystatus_thread_wake(void) { wakes++; }
/* the exec() it is in may wait for the reference, and the thread that sends the other notes for the exec() */
static void memorystatus_send_low_swap_note(void) { assert(refs == 0 && !locked); notes++; }
static uint64_t memstat_last_cache_purge_ts, memstat_cache_purge_backoff_ns = 60 * SECOND, purge_frees;
static int memstat_get_idle_proccnt(void) { return idle_count; }
static bool vm_swapout_is_running(void) { return false; }
static bool memorystatus_check_aggressive_jetsam_needed(int *kills) { (void)kills; return false; }

/* what the health check looks at */
static bool swap_low, swap_out, memorystatus_zone_map_is_exhausted, memorystatus_pageout_starved, memorystatus_compressor_space_shortage, memorystatus_phantom_cache_pressure;
static uint32_t vm_page_free_count, vm_page_free_target = 8000, memorystatus_available_pages;
#define vm_swap_low_on_space() swap_low
#define vm_swap_out_of_space() swap_out
#define memorystatus_swap_over_trigger(n) false
#define memorystatus_swapin_over_trigger() false
static bool memorystatus_hwm_candidates = true, memstat_reaper_enabled;
static uint64_t memstat_reaper_can_run_after_ts_matu, memstat_oldest_reapable_proc_prio_start, memstat_oldest_reapable_proc_will_be_reapable_at_ts_matu;
#define MEMSTAT_OLDEST_REAPABLE_PROC_PRIO_START_NONE 1
BITS
static uint32_t memorystatus_get_critical_page_shortage_threshold(void) { return 133000; }
static uint32_t memorystatus_get_idle_exit_page_shortage_threshold(void) { return 267000; }
static uint32_t memorystatus_get_soft_memlimit_page_shortage_threshold(void) { return 401000; }
static uint32_t memorystatus_get_reaper_page_shortage_threshold(void) { return 635000; }
static void _memstat_reaper_check_oldest_reapable_proc_info_timeout(void) { }
static void _memstat_reaper_start_sweep(void) { }

/* the pages by queue */
static uint32_t vm_page_active_count, vm_page_inactive_count, vm_page_speculative_count, vm_page_pageable_external_count, vm_page_purgeable_count;
#define AVAILABLE_NON_COMPRESSED_MEMORY (vm_page_active_count + vm_page_inactive_count + vm_page_free_count + vm_page_speculative_count)
#define VM_PAGE_SECLUDED_COUNT_OVER_TARGET() 0
#define VM_DYNAMIC_PAGING_ENABLED() true
#define counter_load(c) (*(c))
#define memorystatus_update_available_page_count(n) (memorystatus_available_pages = (n))
/* the pool */
static uint32_t c_seg_bufsize = 65536, c_seg_allocsize = 65536 + 4096;
static uint64_t compressor_pool_size, compressor_pool_max_size = 0xffffffffull * 65536, max_mem, vm_compression_limit;
static uint32_t compressor_pool_multiplier, c_seg_max_pages, c_seg_slot_var_array_min_len, c_seg_off_limit;
static uint32_t c_segments_limit, c_segments_nearing_limit, c_segments_incore_limit, c_segment_pages_compressed_limit, c_segment_pages_compressed_nearing_limit;
static uint32_t c_segment_count, c_swappedout_count, c_swappedout_sparse_count, c_segment_pages_compressed, c_segment_pages_compressed_incore;
struct c_slot_mapping { uint32_t s_cseg:22, s_cindx:10; };
#define C_SEG_BYTES_TO_OFFSET(b) ((b) / 4)
static uint64_t vm_swap_get_max_configured_space(void) { return 5ull << 30; }

/* the processes, all of them in the one queue of bands */
enum { P_REF_WILL_EXEC = 4, P_REF_IN_EXEC = 8, P_REF_SHADOW = 0x20, P_LEXIT = 8 };
struct proc { int pid, control, p_memstat_effectivepriority; uint32_t p_memstat_state, p_refcount, p_lflag; bool sigwait; uint8_t p_crash_behavior;
	uint64_t size; bool no_task, leaving, execs, stuck; int kills; int after; struct proc *next; };
typedef struct proc *proc_t;
static struct proc procs[600];
static int nprocs;
static proc_t initproc = &procs[1];
#define PROC_NULL NULL
#define TASK_NULL NULL
#define MEMSTAT_BUCKET_COUNT 211
typedef struct { struct { proc_t first; } list; uint32_t count; } memstat_bucket_t;
static memstat_bucket_t memstat_bucket[MEMSTAT_BUCKET_COUNT];
#define TAILQ_FIRST(l) ((l)->first)
#define TAILQ_NEXT(p, field) ((p)->next)
#define P_PCTHROTTLE 1
#define P_PCSUSP 2
#define P_PCKILL 3
#define PROC_CONTROL_STATE(p) ((p)->control)
#define proc_task(p) ((p)->no_task ? NULL : (p))
static uint64_t get_task_phys_footprint(proc_t p) { assert(p != NULL); return p->size; }
#define proc_getpid(p) ((p)->pid)
#define proc_best_name(p) "x"
#define proc_is_shadow(p) (((p)->p_refcount & P_REF_SHADOW) != 0)
#define proc_list_lock() (assert(locked == 0), locked = 1)
#define proc_list_unlock() (assert(locked == 1), locked = 0)
static int new_images;
/* an exec() that begins after the look: the reference comes once it is over, and to the old one */
static proc_t proc_ref(proc_t p, int l) {
	assert(l && locked && !(p->p_refcount & (P_REF_WILL_EXEC | P_REF_IN_EXEC)));
	if (p->leaving) { p->p_lflag |= P_LEXIT; return PROC_NULL; }
	if (p->execs) { p->execs = false; p->p_refcount |= P_REF_SHADOW; new_images++; }
	refs++; return p;
}
#define proc_rele(p) (refs--)
static int reasons, snapshots;
static os_reason_t create_jetsam_reason(uint32_t why) { (void)why; reasons++; return &reasons; }
#define os_reason_free(r) (reasons--)
#define JETSAM_PRIORITY_NONE 0
static int memorystatus_jetsam_snapshot_count;
#define memorystatus_jetsam_snapshot_init (void)0
static void memorystatus_init_jetsam_snapshot_locked(void *s, uint32_t n) { (void)s; (void)n; assert(locked); memorystatus_jetsam_snapshot_count = nprocs; snapshots++; }
static void freed(uint64_t bytes);
static uint64_t purgeable;       /* the target holds so much that it can do without */
static bool starves_meanwhile;   /* the pageout thread comes with a new one during the kill */
static bool memorystatus_kill_proc(proc_t p, uint32_t why, os_reason_t r, bool *killed, uint64_t *bytes) {
	(void)why; assert(!locked && refs == 1 && r && (p->p_memstat_state & P_MEMSTAT_TERMINATED) && memorystatus_jetsam_snapshot_count);
	/* what would bring the kernel or the session down, or not come back */
	assert(p != initproc && !p->p_crash_behavior && !p->sigwait && !proc_is_shadow(p) && p->pid != 2 && p->pid != 3);
	if (starves_meanwhile) { memorystatus_pageout_starved = true; }
	if (purgeable) { *bytes = purgeable; purgeable = 0; freed(*bytes); *killed = false; return true; }
	if (p->stuck) { *killed = false; *bytes = 0; return false; }
	p->kills++; *killed = true; *bytes = p->size; freed(p->size); return true;
}
static bool is_reason_thrashing(uint32_t c) { return c == kMemorystatusKilledVMCompressorSpaceShortage; }
static bool is_reason_zone_map_exhaustion(uint32_t c) { return c == kMemorystatusKilledZoneMapExhaustion; }
static void vm_thrashing_jetsam_done(void) { }
static void memstat_purge_caches(jetsam_state_t s) { (void)s; assert(refs == 0 && !locked); purges++; if (purge_frees) { freed(purge_frees); } }
enum { MEMSTAT_WARNING_KILL_SUSTAINED = 0x10, MEMSTAT_WARNING_KILL_IDLE_THROTTLED = 2, MEMSTAT_CRITICAL_PURGE_CACHES = 4 };
"""

TAIL = r"""
static void set_size(void) { struct c_slot_mapping tmp_slot_ptr;
	compressor_pool_max_size = 0xffffffffull * 65536; compressor_pool_size = 0;
	POOL
}
static bool memstat_check_system_health(memorystatus_system_health_t s) { memstat_evaluate_health_conditions(s); return memstat_is_system_healthy(s); }
PICK
static int bad;
static void is(const char *what, long got, long want) { printf("%s %s: %ld%s", got == want ? "ok " : "BAD", what, got, got == want ? "\n" : ""); if (got != want) { printf(", not %ld\n", want); bad++; } }
static uint32_t cause;
static struct { bool low, post; uint32_t errors; uint64_t reclaimed; } st;
static int pick(void) { int kills = 0; cause = 99; return memorystatus_pick_action((jetsam_state_t)&st, &cause, true, false, false, &kills); }
static const uint64_t MiB = 1 << 20;
enum { APP = 100, SHELL = 180, MS = 1000000 };
/* what is short: a full pool, a nearly full one, few pages, a starved pageout thread */
enum { FULL, NEAR, PAGES, STARVED };
static void shortage(int what, bool on) {
	switch (what) {
	case FULL: c_segment_count = on ? 1000 : 10; break;
	case NEAR: c_segment_count = on ? 985 : 10; break;
	case PAGES: memorystatus_available_pages = on ? 132999 : 700000; break;
	case STARVED: memorystatus_pageout_starved = on; vm_page_free_count = on ? 100 : 9000; break;
	}
}
static void requeue(void) {
	proc_t *last[MEMSTAT_BUCKET_COUNT];
	memset(memstat_bucket, 0, sizeof memstat_bucket);
	for (int i = 0; i < MEMSTAT_BUCKET_COUNT; i++) { last[i] = &memstat_bucket[i].list.first; }
	for (int i = 0; i < nprocs; i++) {
		proc_t p = &procs[i]; p->next = NULL;
		if (p->p_memstat_state & P_MEMSTAT_INTERNAL) { continue; }   /* memorystatus_add leaves these out */
		*last[p->p_memstat_effectivepriority] = p; last[p->p_memstat_effectivepriority] = &p->next; memstat_bucket[p->p_memstat_effectivepriority].count++;
	}
}
/* n processes: the kernel, launchd, loginwindow, WindowServer and daemons of 1 MB, half of them idle */
static void people(int n) {
	nprocs = n; memset(procs, 0, sizeof procs);
	for (int i = 0; i < n; i++) { procs[i] = (struct proc){ .pid = i, .size = MiB, .p_memstat_effectivepriority = i % 2 ? 40 : 0 }; }
	procs[0].p_memstat_state = P_MEMSTAT_INTERNAL; procs[1].p_memstat_effectivepriority = 180; procs[2].p_memstat_effectivepriority = 160; procs[3].p_memstat_effectivepriority = 170;
	requeue();
}
static uint64_t wanted;
static void world(void) {
	memset(&st, 0, sizeof st); idle_count = 300; clock_now += 1000 * SECOND; call_at = 0; max_mem = 13688111104ull;
	memstat_shortage_since = 0; memset(memstat_shortage_pause_until, 0, sizeof memstat_shortage_pause_until);
	c_segments_limit = 1000; c_segments_nearing_limit = 980; c_segment_pages_compressed = 0; c_segment_pages_compressed_limit = c_segment_pages_compressed_nearing_limit = 32000;
	for (int i = 0; i < 4; i++) { shortage(i, false); }
	swap_low = swap_out = memorystatus_zone_map_is_exhausted = false; wakes = notes = purges = snapshots = new_images = memorystatus_jetsam_snapshot_count = 0;
	purge_frees = purgeable = 0; starves_meanwhile = false; wanted = ~0ull; people(600);
}
static proc_t big(int i, uint64_t mib, int band, int control) { procs[i].size = mib * MiB; procs[i].p_memstat_effectivepriority = band; procs[i].control = control; requeue(); return &procs[i]; }
static int killed(void) { int k = 0; for (int i = 0; i < nprocs; i++) { k += procs[i].kills; } return k; }
/* the shortage goes away once this much was freed */
static void freed(uint64_t b) { wanted = b >= wanted ? 0 : wanted - b; if (wanted == 0) { for (int i = 0; i < 4; i++) { shortage(i, false); } } }
/* the loop of memorystatus_thread_internal() for one wake; how many actions it did */
static int thread(void) {
	int n = 0; bool killed;
	st.errors = 0; st.post = false;
	while (pick() != MEMORYSTATUS_KILL_NONE) {
		assert(++n < 700); st.reclaimed = 0;
		killed = memstat_perform_shortage_action((jetsam_state_t)&st, cause); assert(refs == 0 && !locked && reasons == 0);
		LOOP
	}
	if (st.errors) { for (int i = 0; i < nprocs; i++) { procs[i].p_memstat_state &= ~P_MEMSTAT_ERROR; } }
	return n;
}
static int later(void) { assert(call_at > clock_now); clock_now = call_at; return thread(); }   /* the end of the pause */
/* until somebody was ended, in ms; -1 if nobody within a minute */
static long until_a_kill(void) {
	int before = killed(); uint64_t from = clock_now;
	thread();
	while (killed() == before) { if (call_at <= clock_now || call_at > from + 60 * SECOND) { return -1; } later(); }
	return (clock_now - from) / MS;
}
int main(void) {
	const uint32_t why[] = { kMemorystatusKilledVMCompressorSpaceShortage, kMemorystatusKilledVMCompressorSpaceShortage, kMemorystatusKilledVMPageShortage, kMemorystatusKilledVMPageoutStarvation };
	const long first[] = { 0, 1000, 1000, 1000 };
	world(); is("healthy: nothing", pick(), MEMORYSTATUS_KILL_NONE);
	swap_low = swap_out = true; is("swap space full, room in memory: nothing", pick(), MEMORYSTATUS_KILL_NONE);
	for (int i = 0; i < 4; i++) {
		world(); shortage(i, true);
		is("short: one action", pick(), MEMORYSTATUS_NO_PAGING_SPACE); is("short: its cause", cause, why[i]);
		st.low = true; is("short, another thread: nothing", pick(), MEMORYSTATUS_KILL_NONE); st.low = false;
		memstat_shortage_pause(1000, true); is("short, in the pause: nothing", pick(), MEMORYSTATUS_KILL_NONE);
		memorystatus_zone_map_is_exhausted = true;
		is("in the pause, zone map: kill", pick(), MEMORYSTATUS_KILL_TOP_PROCESS); is("in the pause, zone map: cause", cause, kMemorystatusKilledZoneMapExhaustion);
		memorystatus_zone_map_is_exhausted = false; clock_now += SECOND; is("short, the pause over: again", pick(), MEMORYSTATUS_NO_PAGING_SPACE);
	}
	/* few pages: nobody is woken before the last 4 % */
	uint32_t left[] = { 700000, 390000, 241000, 132999 };
	for (int i = 0; i < 4; i++) {
		world(); memorystatus_available_pages = left[i];
		is("pages left: wake the thread", memstat_evaluate_page_shortage(NULL, NULL, NULL, NULL), i == 3);
		is("pages left: action", pick(), i == 3 ? MEMORYSTATUS_NO_PAGING_SPACE : MEMORYSTATUS_KILL_NONE);
	}
	/* tablet 139: the memory in use, the compressor empty. That is no shortage; wired memory and the compressor are. */
	world(); vm_page_active_count = 1900000; vm_page_inactive_count = 500000; vm_page_pageable_external_count = 60000; vm_page_free_count = 16000; VM_CHECK_MEMORYSTATUS; is("all in use, nothing compressed: nothing", pick(), MEMORYSTATUS_KILL_NONE);
	vm_page_active_count = 60000; vm_page_inactive_count = 50000; VM_CHECK_MEMORYSTATUS; is("4 % left beside wired and compressed: act", pick(), MEMORYSTATUS_NO_PAGING_SPACE);
	world(); memorystatus_available_pages = 132999;
	/* a pause for a nearly full pool holds nothing up that is urgent */
	memstat_shortage_pause(5000, false); is("no pages, a pause for the pool: wake", memstat_evaluate_page_shortage(NULL, NULL, NULL, NULL), 1); is("and act", pick(), MEMORYSTATUS_NO_PAGING_SPACE);
	memstat_shortage_pause(1000, true); is("no pages, in their pause: no wake", memstat_evaluate_page_shortage(NULL, NULL, NULL, NULL), 0);
	clock_now += SECOND; is("no pages, the pause over: wake", memstat_evaluate_page_shortage(NULL, NULL, NULL, NULL), 1);
	world(); shortage(NEAR, true); memstat_shortage_pause(5000, false); memorystatus_respond_to_compressor_exhaustion(); is("pool nearly full, in the pause: no wake", wakes, 0);
	is("nor an action", pick(), MEMORYSTATUS_KILL_NONE);
	shortage(FULL, true); memorystatus_respond_to_compressor_exhaustion(); is("now full: wake", wakes, 1); is("and act", pick(), MEMORYSTATUS_NO_PAGING_SPACE);
	/* tablet 137: four perl from a shell and 600 daemons, the pages and the pool gone. One perl is enough. */
	for (int i = 0; i < 4; i++) {
		world(); for (int j = 40; j < 44; j++) { big(j, 3000 + (j == 42), SHELL, 0); }
		shortage(i, true); wanted = 2000 * MiB;
		if (i == STARVED) { thread(); shortage(i, true); is("starved once: nobody yet", killed(), 0); later(); } else { is("ms until one is ended", until_a_kill(), first[i]); }
		is("the largest", procs[42].kills, 1); is("and no other", killed(), 1); is("asked once", notes, 1); is("caches purged once", purges, 1); is("a report", st.post, 1);
		is("looked at again after 1 s", call_at - clock_now, SECOND); is("then nothing", later(), 0);
	}
	/* over by itself, or with the caches */
	for (int i = 0; i < 4; i++) {
		world(); big(42, 3000, SHELL, 0); shortage(i, true); purge_frees = wanted = MiB; thread(); is("the purge was enough: nobody", killed(), 0); clock_now += 9 * SECOND; is("still nobody", thread() + killed(), 0);
		if (i == FULL) { continue; }
		world(); big(42, 3000, SHELL, 0); shortage(i, true); thread(); is("a short one: nobody", killed(), 0); shortage(i, false); later(); is("nobody later", killed(), 0); is("no more looks", call_at <= clock_now, 1);
	}
	/* few pages again and again, never for a second: the compressor keeps up. The user is asked about the pool meanwhile. */
	world(); big(30, 5000, APP, P_PCSUSP); shortage(NEAR, true); thread(); later();
	for (int i = 0; i < 20; i++) { shortage(PAGES, true); thread(); later(); later(); shortage(PAGES, false); later(); clock_now += SECOND; }
	is("few pages for half a second, 20 times: nobody", killed(), 0);
	/* one is not enough: another one a second, the small ones after the large ones, never the session */
	for (int i = 0; i < 4; i += 2) {
		world(); big(1, 9000, 180, 0); big(2, 9000, 160, 0); big(3, 9000, 170, 0); big(4, 9000, 190, 0); big(5, 200, 40, 0); big(6, 300, 100, 0); big(7, 400, 0, 0); big(8, 130, 40, 0);
		shortage(i, true); wanted = 1033 * MiB;
		until_a_kill(); is("1st", procs[7].kills, 1); later(); is("2nd", procs[6].kills, 1); later(); is("3rd", procs[5].kills, 1); is("one a second", killed(), 3);
		later(); is("nobody with 1 %: the next largest", procs[8].kills, 1); is("still one a second", killed(), 4);
		int seconds = 0; while (wanted) { later(); seconds++; } is("then the small ones, one a second", seconds, 3); is("no more than needed", killed(), 7);
	}
	/* nobody left at all */
	world(); people(4); shortage(PAGES, true); is("only the session left: nobody", until_a_kill(), -1); is("looked at again", call_at - clock_now, SECOND);
	world(); big(2, 9000, 160, 0); shortage(NEAR, true); is("pool nearly full, nobody large: ask", until_a_kill(), -1); is("asked", notes, 1); is("again after 5 s", call_at - clock_now, 5 * SECOND);
	/* who does not count */
	world(); big(9, 900, 40, 0)->p_lflag = P_LEXIT; big(10, 900, 40, 0)->sigwait = true; big(11, 900, 40, 0)->p_refcount = P_REF_SHADOW; big(12, 900, 40, 0)->p_memstat_state = P_MEMSTAT_TERMINATED;
	big(13, 900, 40, 0)->p_memstat_state = P_MEMSTAT_LOCKED; big(14, 900, 40, 0)->p_memstat_state = P_MEMSTAT_SKIP; big(15, 500, 40, 0); big(16, 900, 180, 0)->p_crash_behavior = 1; big(17, 900, 40, 0)->no_task = true;
	big(18, 900, 40, 0)->p_refcount = P_REF_WILL_EXEC; big(19, 900, 40, 0)->p_refcount = P_REF_IN_EXEC; big(20, 900, 40, 0)->p_memstat_state = P_MEMSTAT_INTERNAL; procs[20].next = NULL;
	shortage(FULL, true); wanted = 1; thread(); is("not one of those", procs[15].kills, 1); is("and no other", killed(), 1);
	/* it cannot be ended now: the next one at once; it is asked again later */
	world(); big(20, 900, 40, 0)->stuck = true; big(21, 800, 40, 0); shortage(PAGES, true); wanted = 1000 * MiB;
	until_a_kill(); is("the first fails: the next one", procs[21].kills, 1); is("not the first", procs[20].kills, 0); is("free to be ended later", procs[20].p_memstat_state, 0); procs[20].stuck = false; later(); is("later the first", procs[20].kills, 1);
	world(); for (int i = 4; i < nprocs; i++) { procs[i].stuck = true; } big(20, 900, 40, 0); shortage(FULL, true); is("nobody can be ended: a few tries", thread(), 9); is("and again in a second", call_at - clock_now, SECOND);
	/* it leaves, or becomes something else by exec(), while we look */
	world(); big(22, 900, 40, 0)->leaving = true; big(23, 800, 40, 0); shortage(FULL, true); wanted = 1; thread(); is("gone already: the next one", procs[23].kills, 1); is("and no other", killed(), 1);
	world(); big(22, 900, 40, 0)->execs = true; big(23, 800, 40, 0); shortage(FULL, true); wanted = 1; thread(); is("exec() meanwhile", new_images, 1); is("not the old image", procs[22].kills, 0); is("the next one", procs[23].kills, 1);
	world(); big(22, 900, 40, 0)->leaving = true; big(23, 800, 40, 0); shortage(NEAR, true); wanted = 1; is("gone already, pool nearly full: no wait for the next one", until_a_kill(), 1000);
	/* the target can do without some of its memory */
	world(); big(22, 900, 40, 0); shortage(FULL, true); wanted = MiB; purgeable = MiB; is("purged only: two actions", thread(), 2); is("nobody ended", killed(), 0); is("free to be ended later", procs[22].p_memstat_state, 0);
	world(); big(22, 900, 40, 0); big(23, 800, 40, 0); shortage(FULL, true); purgeable = MiB; thread(); is("purged, not enough: nobody yet", killed(), 0); later(); is("a second later the same one", procs[22].kills, 1);
	/* an application is the user's to quit while there is room; without any it ends */
	world(); proc_t app = big(30, 5000, APP, P_PCSUSP); big(31, 700, SHELL, 0); shortage(NEAR, true); is("app, pool nearly full: left alone", until_a_kill(), -1); is("asked once", notes, 1);
	shortage(FULL, true); thread(); is("the pool full after all: ended at once", app->kills, 1); is("and no other", killed(), 1);
	world(); app = big(30, 5000, APP, P_PCSUSP); shortage(PAGES, true); wanted = 1; is("app, no pages: ended after", until_a_kill(), 1000);
	world(); app = big(30, 5000, APP, P_PCKILL); shortage(NEAR, true); wanted = 1; until_a_kill(); is("one that asked for it: ended", app->kills, 1);
	world(); app = big(30, 700, APP, P_PCSUSP); big(31, 5000, SHELL, 0); shortage(NEAR, true); wanted = 1; until_a_kill(); is("a shell command is larger than the app: that", procs[31].kills, 1); is("the app is left alone", app->kills, 0);
	/* the next shortage: asked again, the caches at most once a minute */
	world(); big(42, 3000, SHELL, 0); shortage(NEAR, true); thread(); shortage(NEAR, false); later(); clock_now += 10 * SECOND; shortage(NEAR, true); thread(); is("again after 10 s: asked", notes, 2); is("no second purge", purges, 1);
	shortage(NEAR, false); later(); clock_now += 60 * SECOND; shortage(NEAR, true); thread(); is("a minute later: purge", purges, 2);
	/* the event of the pageout thread */
	world(); big(40, 3000, SHELL, 0); shortage(STARVED, true); thread(); is("starved: event taken", memorystatus_pageout_starved, 0); later(); is("not again: nobody", killed(), 0);
	world(); big(40, 3000, SHELL, 0); shortage(STARVED, true); vm_page_free_count = 8000; is("starved, but it got there: nothing", pick(), MEMORYSTATUS_KILL_NONE); is("event dropped", memorystatus_pageout_starved, 0);
	world(); big(40, 3000, SHELL, 0); shortage(STARVED, true); thread(); shortage(STARVED, true); starves_meanwhile = true; later(); is("starved again: one", killed(), 1); is("a new event during the kill stays", memorystatus_pageout_starved, 1);
	world(); for (int i = 4; i < nprocs; i++) { procs[i].stuck = true; } shortage(STARVED, true); thread(); shortage(STARVED, true); later(); is("starved, nobody could be ended: event stays", memorystatus_pageout_starved, 1); is("and again in a second", call_at - clock_now, SECOND);
	world(); big(40, 3000, SHELL, 0); shortage(STARVED, true); thread(); shortage(STARVED, true); later(); is("starved again: one", killed(), 1); is("that answered the event", memorystatus_pageout_starved, 0);
	/* what was just ended counts before the next one, however bad it looks */
	world(); big(40, 3000, SHELL, 0); shortage(NEAR, true); until_a_kill(); shortage(FULL, true); is("full right after: a second first", thread(), 0); later(); is("then one more", killed(), 2);
	/* ten minutes of pressure are no reason of their own */
	is("nothing from the notification thread", MEMSTAT_PRESSURE_CONFIG_DEFAULT, 0);
	/* 13.7 and 15.8 GB of RAM: as much address space as before, all of it for segments in memory or on disk */
	uint64_t rams[] = { 13688111104ull, 15847989248ull };
	for (int i = 0; i < 2; i++) {
		max_mem = rams[i]; set_size();
		is("pool: segments", c_segments_limit, 200463); is("pool: in memory", c_segments_incore_limit, 200463);
		is("pool: near the end", c_segments_nearing_limit, 196453); is("pool: pages", c_segment_pages_compressed_limit, 200463 * 32);
		is("pool: more pages than RAM", c_segment_pages_compressed_limit > max_mem / 4096, 1);
	}
	/* what tablet 135 had when it began to kill: 6.1 GB in memory, 1.9 GB on disk, sparse segments */
	c_segment_count = 122000 + 29000; c_swappedout_count = 29000; c_segment_pages_compressed = 2600000; c_segment_pages_compressed_incore = 2100000;
	is("tablet 135: room", vm_compressor_low_on_space(), 0);
	c_segment_count = 196454; is("98 % of the segments: low", vm_compressor_low_on_space(), 1); is("98 %: not out", vm_compressor_out_of_space(), 0);
	c_segment_count = 200463; is("all segments: out", vm_compressor_out_of_space(), 1);
	c_segment_count = 1000; c_segment_pages_compressed = c_segment_pages_compressed_limit; is("all pages: out", vm_compressor_out_of_space(), 1);
	printf(bad ? "FAIL: %d wrong\n" : "PASS\n", bad); return bad != 0;
}
"""


def build(parts):
    # The compressor sizing is a piece of a function; the rest are whole functions.
    body = "".join(parts[k] for k in ("enum", "notify", "pages", "pause", "acct", "count", "limits", "health", "cause", "short", "evaluate", "wake", "queue", "may", "largest", "end", "action"))
    tail = TAIL.replace("POOL", parts["size"]).replace("PICK", parts["pick"]).replace("LOOP", parts["loop"])
    return HEAD.replace("BITS", parts["bits"]).replace("HEALTH", parts["status"]) + body + tail


def run(parts):
    with tempfile.TemporaryDirectory() as d:
        c = pathlib.Path(d, "t.c")
        c.write_text(build(parts))
        done = subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wno-unused", "-O1", "-g", "-fsanitize=undefined", "-o", d + "/t", str(c)], capture_output=True, text=True)
        if done.returncode:
            return None, done.stderr
        try:
            done = subprocess.run([d + "/t"], capture_output=True, text=True, timeout=20)
        except subprocess.TimeoutExpired:
            return 124, "BAD it never ends\n"
        return done.returncode, done.stdout + done.stderr


code, said = run(source)
print(said, end="")
if code != 0 or "--mutate" not in sys.argv:
    sys.exit(2 if code is None else code)
broken = [
    ("short", "#if !XNU_TARGET_OS_OSX\n", "#if 1\n"),
    ("short", "#if !XNU_TARGET_OS_OSX /*", "#if 1 /*"),
    ("short", "#if XNU_TARGET_OS_OSX\n", "#if 0\n"),
    ("short", "memstat_shortage_is_paused(true)", "memstat_shortage_is_paused(false)"),
    ("wake", "#if XNU_TARGET_OS_OSX", "#if 0"),
    ("wake", "memstat_shortage_is_paused(vm_compressor_out_of_space())", "memstat_shortage_is_paused(false)"),
    ("wake", "memstat_shortage_is_paused(vm_compressor_out_of_space())", "memstat_shortage_is_paused(true)"),
    ("pause", "mach_absolute_time() <", "mach_absolute_time() <="),
    ("pause", "	if (urgent_too) {", "	{"),
    ("pause", "	if (urgent_too) {", "	if (false) {"),
    ("pause", "thread_call_enter_delayed(memstat_shortage_call, until);", ""),
    ("pick", "!state->limit_to_low_bands && !memstat_shortage_is_paused(status", "!memstat_shortage_is_paused(status"),
    ("pick", "status.msh_compressor_exhausted ||\n		    status.msh_available_pages_below_critical))", "false))"),
    ("pick", "status.msh_compressor_exhausted ||\n		    status.msh_available_pages_below_critical))", "true))"),
    ("pick", "status.msh_compressor_exhausted ||\n		    status.msh_available_pages_below_critical))", "status.msh_compressor_exhausted))"),
    ("pick", "status.msh_compressor_exhausted || status.msh_compressor_low_on_space ||\n	    status.msh_avail", "status.msh_swap_exhausted || status.msh_compressor_exhausted || status.msh_compressor_low_on_space ||\n	    status.msh_avail"),
    ("pick", "status.msh_available_pages_below_critical || status.msh_pageout_starved)", "status.msh_pageout_starved)"),
    ("pick", "status.msh_available_pages_below_critical || status.msh_pageout_starved)", "status.msh_available_pages_below_critical)"),
    ("pick", "status.msh_compressor_exhausted = status.msh_compressor_low_on_space = false;", ""),
    ("pick", "status.msh_available_pages_below_critical = status.msh_pageout_starved = false;", ""),
    ("pick", "is_system_healthy = memstat_is_system_healthy(&status);", "is_system_healthy = true;"),
    ("pick", "status.msh_pageout_starved ? kMemorystatusKilledVMPageoutStarvation :", ""),
    ("pick", "memstat_shortage_since = 0;", ""),
    ("pick", " && !memstat_shortage_is_paused(false)) {", ") {"),
    ("evaluate", "vm_page_free_count >= vm_page_free_target", "vm_page_free_count > vm_page_free_target"),
    ("evaluate", "vm_page_free_count >= vm_page_free_target", "true"),
    ("evaluate", "		os_atomic_store(&memorystatus_pageout_starved, false, release);\n", ""),
    ("may", "p != initproc && ", ""),
    ("may", "p->p_crash_behavior == 0 && ", ""),
    ("may", "!proc_is_shadow(p) && ", ""),
    ("may", "!(p->p_lflag & P_LEXIT) && ", ""),
    ("may", "!p->sigwait &&", ""),
    ("may", " | P_MEMSTAT_ERROR", ""),
    ("may", " | P_MEMSTAT_SKIP", ""),
    ("may", " | P_MEMSTAT_LOCKED", ""),
    ("may", " |\n	       P_MEMSTAT_TERMINATED", ""),
    ("may", "(band < JETSAM_PRIORITY_HOME || band == JETSAM_PRIORITY_DEFAULT)", "true"),
    ("may", "(band < JETSAM_PRIORITY_HOME || band == JETSAM_PRIORITY_DEFAULT)", "(band <= JETSAM_PRIORITY_HOME || band == JETSAM_PRIORITY_DEFAULT)"),
    ("may", " || band == JETSAM_PRIORITY_DEFAULT", ""),
    ("largest", " || proc_task(p) == TASK_NULL", ""),
    ("largest", "P_REF_WILL_EXEC | ", ""),
    ("largest", " | P_REF_IN_EXEC", ""),
    ("largest", "largest_size = size;", ""),
    ("largest", "largest_size = above;", "largest_size = 0;"),
    ("largest", "tries < 8", "tries < 1"),
    ("end", "	if (!memstat_shortage_may_end_locked(p)) {", "	if (true) {"),
    ("end", "	p->p_memstat_state |= P_MEMSTAT_TERMINATED;\n", ""),
    ("end", "		memorystatus_init_jetsam_snapshot_locked(NULL, 0);\n", ""),
    ("end", "	os_reason_free(jetsam_reason);\n", ""),
    ("end", "		state->post_snapshot = true;\n", ""),
    ("end", "	p->p_memstat_state &= ~P_MEMSTAT_TERMINATED;\n", ""),
    ("end", "if (!freed) {", "if (true) {"),
    ("end", "		p->p_memstat_state |= P_MEMSTAT_ERROR;\n", ""),
    ("end", "		p->p_memstat_state |= P_MEMSTAT_ERROR;\n		state->errors++;", "		p->p_memstat_state |= P_MEMSTAT_ERROR;"),
    ("action", "os_atomic_xchg(&memorystatus_pageout_starved, false, acq_rel)", "memorystatus_pageout_starved"),
    ("action", "pool_full || cause == kMemorystatusKilledVMPageShortage", "pool_full"),
    ("action", "pool_full || cause == kMemorystatusKilledVMPageShortage", "cause == kMemorystatusKilledVMPageShortage"),
    ("action", "		urgent_since = 0;\n", ""),
    ("action", "first_look || urgent_since == 0", "urgent_since == 0"),
    ("action", "first_look || urgent_since == 0", "true"),
    ("action", "		memstat_shortage_since = now;\n", ""),
    ("action", "age >= memstat_cache_purge_backoff_ns", "true"),
    ("action", "age >= memstat_cache_purge_backoff_ns", "false"),
    ("action", "			memstat_last_cache_purge_ts = now;\n", ""),
    ("action", "		memorystatus_send_low_swap_note();\n", ""),
    ("action", "first_look ? !pool_full :", "first_look ? true :"),
    ("action", "first_look ? !pool_full :", "first_look ? false :"),
    ("action", "(urgent && !pool_full && age < NSEC_PER_SEC)", "false"),
    ("action", "(urgent && !pool_full && age < NSEC_PER_SEC)", "(urgent && age < NSEC_PER_SEC)"),
    ("action", "urgent ? 250 : 1000, urgent", "1000, urgent"),
    ("action", "	if (first_look) {\n		return false;", "	if (false) {\n		return false;"),
    ("action", "	urgent = urgent || starved;\n", ""),
    ("action", "max_mem / 100", "0"),
    ("action", "p == PROC_NULL && urgent", "p == PROC_NULL"),
    ("action", "p == PROC_NULL && urgent", "false"),
    ("action", "urgent || PROC_CONTROL_STATE(p) == 0", "PROC_CONTROL_STATE(p) == 0"),
    ("action", "urgent || PROC_CONTROL_STATE(p) == 0", "true"),
    ("action", " || PROC_CONTROL_STATE(p) == P_PCKILL", ""),
    ("action", "		os_atomic_store(&memorystatus_pageout_starved, true, release);\n", ""),
    ("action", "starved && !killed", "starved"),
    ("action", "state->errors != errors && state->errors < 8", "false"),
    ("action", "state->errors != errors && state->errors < 8", "state->errors != errors"),
    ("action", "killed || urgent ? 1000 : 5000", "5000"),
    ("action", "killed || urgent ? 1000 : 5000", "1000"),
    ("action", ", killed || urgent);", ", urgent);"),
    ("action", ", killed || urgent);", ", killed);"),
    ("loop", "#if !XNU_TARGET_OS_OSX", "#if 1"),
    ("notify", "#if CONFIG_JETSAM && XNU_TARGET_OS_OSX", "#if 0"),
    ("pages", "#if CONFIG_JETSAM && !XNU_TARGET_OS_OSX", "#if CONFIG_JETSAM"),
    ("acct", "acct = FALSE", "acct = TRUE"),
    ("limits", "#if XNU_TARGET_OS_OSX", "#if 0"),
    ("size", "+ vm_swap_get_max_configured_space()", ""),
    ("size", "compressor_pool_multiplier = 2; /*", "compressor_pool_multiplier = 1; /*"),
    ("size", "compressor_pool_max_size = compressor_pool_size;", ""),
]
for part, old, new in broken:
    assert source[part].count(old) >= 1, (part, old)
with concurrent.futures.ThreadPoolExecutor(4) as pool:
    results = list(pool.map(lambda b: run({**source, b[0]: source[b[0]].replace(b[1], b[2])}), broken))
missed = 0
for (part, old, new), (code, said) in zip(broken, results):
    ok = code not in (0, None)
    missed += not ok
    print(("noticed " if ok else "MISSED  " if code == 0 else "NO BUILD ") + part + ": " + repr(old) + " -> " + repr(new))
print("FAIL: mutations missed" if missed else f"PASS: {len(broken)} broken rules, all noticed")
sys.exit(missed != 0)
