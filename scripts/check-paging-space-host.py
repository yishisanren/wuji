#!/usr/bin/env python3
"""Host check of 0111: what the memorystatus thread does when the compressor or the pages run out under macOS.

usage: check-paging-space-host.py XNU_TREE [--mutate]     (a tree with the macOS patches applied)

Takes memorystatus_pick_action() and the health check, memstat_shortage_decide() with the look, the choice and the action,
proc_ref() and proc_ref_nowait(), the way to the exit (memorystatus_do_kill(), the start of exit_with_reason(), sig_try_locked()),
memstat_kill_top_process(), memorystatus_kill_specific_process(), the wakes and the pool sizing as they are in the tree, and runs
them against one queue of processes, a clock and stand-ins for the rest; all of it three times: from boot, from half a minute later
and after hours. Prints a line per case and exits 1 when one is wrong. --mutate also breaks each rule once and expects a failure.
The sixth version of 0111 can be run as well: it fails cases marked [T213] and some about the pageout thread that starves."""
import concurrent.futures, pathlib, re, subprocess, sys, tempfile

args = [a for a in sys.argv[1:] if a != "--mutate"]
tree = pathlib.Path(args[0])


def cut(path, start, end="\n}\n"):
    text = (tree / path).read_text()
    at = text.index(start)
    return text[at:text.index(end, at) + len(end)]


policy, memstat, pool = "bsd/kern/kern_memorystatus_policy.c", "bsd/kern/kern_memorystatus.c", "osfmk/vm/vm_compressor.c"
source = {
    "evaluate": cut(policy, "static void\nmemstat_evaluate_health_conditions("),
    "health": cut(policy, "static bool\nmemstat_is_system_healthy("),
    "cause": cut(policy, "static uint32_t\nmemorystatus_pick_kill_cause("),
    "pick": cut(policy, "memorystatus_action_t\nmemorystatus_pick_action("),
    "short": cut(memstat, "bool\nmemstat_evaluate_page_shortage(\n	bool *should_enforce_memlimits,"),
    "wake": cut(memstat, "void\nmemorystatus_respond_to_compressor_exhaustion("),
    "starve": cut(memstat, "void\nmemorystatus_kill_on_vps_starvation("),
    "scan_end": cut(memstat, "void\nmemorystatus_on_pageout_scan_end("),
    "scan": cut("osfmk/vm/vm_pageout.c", "	vm_pageout_scan();\n", "	assert(vm_page_free_wanted == 0);\n").split("\n", 1)[1],
    "ref": "".join(cut("bsd/kern/kern_proc.c", f) for f in ("static inline uint32_t\nproc_ref_try_fast(", "static void\nproc_ref_wait(", "static proc_t\nproc_ref_wait_for_exec(",
        "static inline bool\nproc_ref_needs_wait_for_exec(", "static proc_t\nproc_ref_impl(", "proc_t\nproc_ref(proc_t p, int locked)", "proc_t\nproc_ref_nowait(")),
    "specific": cut("bsd/kern/kern_memorystatus_internal.h", "static inline bool\n_memstat_proc_was_killed(") + cut(memstat, "static bool\nmemorystatus_kill_specific_process(pid_t victim_pid, uint32_t cause, os_reason_t jetsam_reason)\n{"),
    "pages": "#if CONFIG_JETSAM && " + cut("osfmk/vm/vm_page.h", "!XNU_TARGET_OS_OSX\n\n#define VM_CHECK_MEMORYSTATUS \\\n", "#endif /* CONFIG_JETSAM && !XNU_TARGET_OS_OSX */\n"),
    "queue": cut(memstat, "proc_t\nmemorystatus_get_first_proc_locked(") + cut(memstat, "proc_t\nmemorystatus_get_next_proc_locked("),
    "trans": cut("bsd/kern/kern_proc.c", "int\nproc_transstart(") + cut("bsd/kern/kern_proc.c", "void\nproc_transend(") + cut("bsd/kern/kern_sig.c", "int\nsig_try_locked("),
    "exit": cut("bsd/kern/kern_exit.c", "	proc_lock(p);\n	error = proc_transstart(p, 1, (jetsam_flags ? 1 : 0));", "	if (exit_reason != OS_REASON_NULL) {\n").rsplit("	if (", 1)[0],
    "do": cut(memstat, "static int\njetsam_do_kill(") + cut(memstat, "static bool\nmemorystatus_do_kill(proc_t p, uint32_t cause, os_reason_t jetsam_reason, uint64_t *footprint_out)\n{"),
    "kill": cut(memstat, "static bool\nmemorystatus_kill_proc(proc_t p, uint32_t cause, os_reason_t jetsam_reason, bool *killed, uint64_t *footprint_out)\n{"),
    "top": cut(memstat, "static bool\nmemstat_kill_top_process(uint32_t cause, os_reason_t jetsam_reason,\n    int32_t max_priority, memstat_kill_options_t options,\n    int32_t *priority_out, uint32_t *errors_out, uint64_t *memory_reclaimed_out)\n{"),
    "largest": cut(memstat, "static proc_t\nmemstat_largest_process("),
    "action": cut(memstat, "static bool\nmemstat_perform_shortage_action("),
    "loop": cut(memstat, "		if (killed && is_reason_thrashing(cause)) {", "\n	}\n").rsplit("	}\n", 1)[0],
    "notify": cut("bsd/kern/kern_memorystatus_notify.c", "#if CONFIG_JETSAM && XNU_TARGET_OS_OSX\n/*\n * A macOS userspace on the jetsam configuration: nothing from this thread.", "#endif\n"),
    "limits": cut(pool, "bool\nvm_compressor_compressed_pages_nearing_limit(") + cut(pool, "static bool\nvm_compressor_segments_nearing_limit(")
    + cut(pool, "bool\nvm_compressor_low_on_space(") + cut(pool, "bool\nvm_compressor_out_of_space("),
    "count": cut(pool, "uint32_t\nvm_compressor_pages_compressed("),
    "acct": cut(pool, "#if CONFIG_FREEZE\n#if XNU_TARGET_OS_OSX", "#endif /* CONFIG_FREEZE */\n"),
    # it starts behind the #else of the large layout
    "size": "#if 1\n" + cut(pool, "	if (compressor_pool_max_size > max_mem) {", "	/*\n	 * Submap needs space for:").rsplit("	/*\n", 1)[0],
}
V6 = "memstat_starved_since" not in (tree / memstat).read_text()
source |= {"state": cut(memstat, "typedef enum {\n	MEMSTAT_SHORTAGE_NONE,", "static thread_call_t memstat_shortage_call;\n"),
           "decide": cut(memstat, "static memstat_shortage_step_t\nmemstat_shortage_decide("), "look": cut(memstat, "bool\nmemstat_shortage_look("),
           "may": cut(memstat, "static bool\nmemstat_may_end_locked(")}
header = (tree / "bsd/sys/kern_memorystatus.h").read_text()
source["bits"] = re.sub(r"/\*.*", "", "".join(re.findall(r"^#define (?:P_MEMSTAT|JETSAM_PRIORITY)_\w+[ \t]+(?:-?\w+|JETSAM_\w+).*\n", header, re.M))
                        + "".join(re.findall(r"^#define P_(?:L|JETSAM_)\w+[ \t]+0x\w+.*\n", (tree / "bsd/sys/proc_internal.h").read_text(), re.M)))
actions = (tree / "bsd/kern/kern_memorystatus_internal.h").read_text()
source["status"] = actions[actions.index("typedef struct memorystatus_system_health_s {"):].split("*memorystatus_system_health_t;")[0] + "*memorystatus_system_health_t;"
source["enum"] = "typedef enum {\n" + actions[actions.index("MEMORYSTATUS_KILL_HIWATER"):].split(");")[0] + "} memorystatus_action_t;\n"

HEAD = r"""
#include <assert.h>
#include <errno.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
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
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define assertf(c, ...) assert(c)
#define assert3u(a, op, b) assert((a) op (b))
#define os_atomic_load(p, how) (*(p))
#define os_atomic_store(p, v, how) (*(p) = (v))
#define os_atomic_inc(p, how) (++*(p))
#define os_atomic_cmpxchg(p, old, new, how) (*(p) == (old) ? (*(p) = (new), true) : false)
#define atop_64(b) ((uint64_t)(b) >> 12)
#define __probable(a) (a)
#define __improbable(a) (a)
#define os_atomic_xchg(p, v, how) __atomic_exchange_n(p, v, __ATOMIC_SEQ_CST)
#define _Atomic
#define os_sub_overflow(a, b, r) __builtin_sub_overflow((uint64_t)(a), (uint64_t)(b), r)
#define memorystatus_log(...) snprintf(said, sizeof said, __VA_ARGS__)
#define memorystatus_log_info(...) ((void)0)
#define memorystatus_log_debug(...) ((void)0)
#define KDBG(...) ((void)0)
#define DTRACE_MEMORYSTATUS4(...) ((void)0)
#define panic(...) abort()
#define bzero(p, n) memset(p, 0, n)
#define PE_parse_boot_argn(...) ((void)0)
#define SECOND 1000000000ull
#define NSEC_PER_SEC SECOND
#define NSEC_PER_MSEC 1000000ull
#define absolutetime_to_nanoseconds(t, ns) (*(ns) = (t))
#define absolutetime_to_microtime(t, s, us) (*(s) = 0, *(us) = 0)
#define clock_interval_to_deadline(n, unit, t) (*(t) = clock_now + (n) * (unit))
#define thread_call_enter_delayed(call, at) ((void)(call), call_at = (at))
#define W_EXITCODE(a, b) 0
typedef uint32_t memorystatus_kill_cause_t, clock_sec_t, clock_usec_t;
typedef uint64_t vm_size_t;
typedef bool boolean_t;
typedef int memstat_kill_options_t;
typedef char *caddr_t;
typedef void *thread_t, *thread_call_t, *thread_call_param_t, *task_t;
static char said[512];
enum { kMemorystatusKilled = 1, kMemorystatusKilledHiwat, kMemorystatusKilledVMPageShortage, kMemorystatusKilledVMCompressorSpaceShortage,
	kMemorystatusKilledVMCompressorThrashing, kMemorystatusKilledFCThrashing, kMemorystatusKilledZoneMapExhaustion,
	kMemorystatusKilledVMPageoutStarvation, kMemorystatusKilledLowSwap, kMemorystatusKilledIdleExit, kMemorystatusKilledLongIdleExit,
	kMemorystatusKilledProcThrashing, kMemorystatusKilledVnodes, kMemorystatusKilledPerProcessLimit, kMemorystatusKilledConclaveLimit, CAUSES };
static const char *memstat_kill_cause_name[CAUSES];
enum { JETSAM_REASON_VNODE = 1000, JETSAM_REASON_MEMORY_LONGIDLE_EXIT };
@HEALTH@
@BITS@
typedef struct jetsam_state_s { bool limit_to_low_bands, post_snapshot; uint32_t errors; uint64_t memory_reclaimed; } *jetsam_state_t;
static uint64_t clock_now, call_at;
static uint64_t mach_absolute_time(void) { return clock_now; }
static int wakes, notes, purges, refs, locked, held_locks;
static void memorystatus_thread_wake(void) { wakes++; }
static void between(void);
/* the exec() it is in may wait for the reference, and the thread that sends the other notes for the exec() */
static void memorystatus_send_low_swap_note(void) { assert(refs == 0 && !locked); notes++; }
static uint64_t memstat_last_cache_purge_ts, memstat_cache_purge_backoff_ns = 60 * SECOND, purge_frees;

/* what the health check looks at */
static bool memorystatus_swap_all_apps, jetsam_kill_on_low_swap, memstat_reaper_is_currently_sweeping;
static bool swap_low, swap_out, memorystatus_zone_map_is_exhausted, memorystatus_pageout_starved, memorystatus_compressor_space_shortage, memorystatus_phantom_cache_pressure;
static uint32_t vm_page_free_count, vm_page_free_target = 16000, vm_page_free_wanted, vm_page_free_wanted_privileged, memorystatus_available_pages;
#define vm_swap_low_on_space() swap_low
#define vm_swap_out_of_space() swap_out
#define memorystatus_swap_over_trigger(n) false
#define memorystatus_swapin_over_trigger() false
static int memstat_get_idle_proccnt(void) { return 300; }
static bool vm_swapout_is_running(void) { return false; }
static bool memorystatus_check_aggressive_jetsam_needed(int *kills) { (void)kills; return false; }
static bool memorystatus_hwm_candidates = true, memstat_reaper_enabled;
static uint64_t memstat_reaper_can_run_after_ts_matu, memstat_oldest_reapable_proc_prio_start, memstat_oldest_reapable_proc_will_be_reapable_at_ts_matu;
#define MEMSTAT_OLDEST_REAPABLE_PROC_PRIO_START_NONE 1
static uint32_t memorystatus_get_available_page_count(void) { return memorystatus_available_pages; }
static uint32_t memorystatus_get_critical_page_shortage_threshold(void) { return 133672; }
static uint32_t memorystatus_get_idle_exit_page_shortage_threshold(void) { return 267000; }
static uint32_t memorystatus_get_soft_memlimit_page_shortage_threshold(void) { return 401016; }
static uint32_t memorystatus_get_reaper_page_shortage_threshold(void) { return 635000; }
static void _memstat_reaper_check_oldest_reapable_proc_info_timeout(void) { }
static void _memstat_reaper_start_sweep(void) { }
#define _memstat_reaper_end_sweep() ((void)0)
#define _memstat_reaper_record_kill(n) ((void)0)
#define _memstat_refresh_oldest_reapable_proc_info() ((void)0)
#define _memstat_proc_is_reapable(p) false
#define _memstat_relaunch_flags_description(f) ""
#define _memstat_proc_type_description(p) ""
#define _memstat_record_kill(band, cause) ((void)0)
#define memorystatus_priority_band_name(band) ""
#define vm_compressor_pool_size() 0u
#define MEMORYSTATUS_LOG_AVAILABLE_PAGES 0
#define vm_run_compactor() ((void)0)
#define vm_wake_compactor_swapper() ((void)0)
#define memstat_sort_bucket(band, order) 0
#define jetsam_current_thread() ((jetsam_state_t)NULL)
#define task_donates_own_pages(t) false
enum { MEMSTAT_ONLY_LONG_IDLE = 1, MEMSTAT_ONLY_SWAPPABBLE = 2, MEMSTAT_SORT_BUCKET = 4 };
static char memorystatus_jetsam_proc_name_panic[4];
static uint32_t memorystatus_jetsam_proc_cause_panic, memorystatus_jetsam_proc_size_panic, memorystatus_purge_before_jetsam_success;
static bool memorystatus_idle_snapshot;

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

/* why somebody is ended */
typedef struct os_reason { int refs, osr_code; } *os_reason_t;
#define OS_REASON_NULL NULL
static int reasons;
static void os_reason_ref(os_reason_t r) { r->refs++; reasons++; }
static void os_reason_free(os_reason_t r) { assert(r->refs > 0); reasons--; if (--r->refs == 0) { free(r); } }
static os_reason_t os_reason_create(int space, int why) { (void)space; os_reason_t r = calloc(1, sizeof *r); r->osr_code = why; os_reason_ref(r); return r; }

/* the processes, all of them in the one queue of bands */
enum { P_REF_NEW = 1, P_REF_DEAD = 2, P_REF_WILL_EXEC = 4, P_REF_IN_EXEC = 8, P_REF_SHADOW = 0x20, P_REF_BITS = 8 };
struct proc { int pid, control, p_memstat_effectivepriority, p_waitref; uint32_t p_memstat_state, p_refcount, p_lflag; bool sigwait; uint8_t p_crash_behavior;
	void *exit_thread, *sigwait_thread, *p_transholder; int p_mlock; char p_name[8]; int p_memstat_memlimit; uint32_t p_memstat_relaunch_flags; uint64_t p_memstat_prio_start;
	uint64_t size; bool no_task, leaving, execs, stuck, last; int kills, recorded, after; struct proc *next; };
typedef struct proc *proc_t;
static struct proc procs[600];
static int nprocs;
static proc_t initproc = &procs[1], self_proc = &procs[0], held;
#define p_pid pid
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
static task_t proc_task(proc_t p) { return p->no_task ? NULL : p; }
static uint64_t get_task_phys_footprint(task_t t) { assert(t != NULL); return ((proc_t)t)->size; }
#define proc_getpid(p) ((p)->pid)
#define proc_best_name(p) "x"
#define proc_is_shadow(p) (((p)->p_refcount & P_REF_SHADOW) != 0)
#define proc_list_lock() (assert(locked == 0), locked = 1)
#define proc_list_unlock() (assert(locked == 1), locked = 0)
#define proc_lock(p) (assert(!locked && !held_locks), held_locks = 1)   /* never inside the list lock */
#define proc_unlock(p) (assert(held_locks), held_locks = 0)
static int new_images;
/* taking a reference: an exec() or the exit can begin just before. The exec() may wait for memory, and only this thread makes room. */
static int hung;
typedef uint32_t proc_ref_bits_t;
typedef void *event_t;
typedef struct uthread { void *uu_wchan; const char *uu_wmesg; int uu_proc_refcount; } *uthread_t;
static struct uthread this_uthread;
#define current_uthread() (&this_uthread)
#define proc_require(...) ((void)0)
#define record_procref(p, n) (refs += (n), this_uthread.uu_proc_refcount += (n))
#define os_ref_retain_raw(c, group) (++*(c))
#define os_ref_get_raw_mask(c) (*(c))
#define proc_wait_release(p) (--(p)->p_waitref)
#define assert_wait(...) ((void)0)
#define clear_wait(...) ((void)0)
#define thread_block(...) (assert(!locked), hung++, p->p_refcount = (p->p_refcount & ~(P_REF_WILL_EXEC | P_REF_IN_EXEC)) | P_REF_SHADOW)
static int proc_rele(proc_t p) { assert(p->p_refcount >> P_REF_BITS); p->p_refcount -= 1u << P_REF_BITS; record_procref(p, -1); return 0; }
static uint32_t os_ref_retain_try_mask(uint32_t *c, int bits, uint32_t reject, void *group) {
	proc_t p = (proc_t)((char *)c - offsetof(struct proc, p_refcount)); (void)group;
	if (p->leaving) { p->leaving = false; p->p_lflag |= P_LEXIT; *c |= P_REF_DEAD; }
	if (p->execs) { p->execs = false; *c |= P_REF_WILL_EXEC; new_images++; }
	return *c & reject ? 0 : (*c += 1u << bits);
}
@REF@
static proc_t proc_find(int pid) { return proc_ref(&procs[pid], false); }
static void (*meanwhile)(proc_t);        /* what happens to the chosen one between the last look at it and its exit */
static os_reason_t create_jetsam_reason(uint32_t why) { if (meanwhile && held) { meanwhile(held); } return os_reason_create(0, why); }
static int snapshots, memorystatus_jetsam_snapshot_count;
static struct { int entry_count; } snapshot, *memorystatus_jetsam_snapshot = &snapshot;
static void memorystatus_init_jetsam_snapshot_locked(void *s, uint32_t n) { (void)s; (void)n; assert(locked); memorystatus_jetsam_snapshot_count = nprocs; snapshots++; }
static void memorystatus_update_jetsam_snapshot_entry_locked(proc_t p, uint32_t why, uint64_t when) { (void)why; (void)when; assert(locked && memorystatus_jetsam_snapshot_count); p->recorded++; }
#define networking_memstatus_callout(p, why) ((void)0)
static void freed(uint64_t bytes);
static uint64_t purgeable;               /* the target holds so much that it can do without */
static uint32_t (*purge_effect)(void);   /* or this happens; the pages purged */
static uint64_t vm_purgeable_purge_task_owned(task_t t) {
	assert(t && !locked && refs == 1); held = t;
	if (purge_effect) { return purge_effect(); }
	uint64_t n = purgeable; purgeable = 0; if (n) { freed(n); } return n / 4096;
}

/* the exit itself. Counted instead of asserted: what never comes back, and what brings the kernel or the session down */
static int sleeps, ruin; static uint64_t last_kill, shortest = ~0ull; static bool by_shortage;
static int me;
#define current_thread() ((thread_t)&me)
#define current_proc() self_proc
#define get_threadtask(t) proc_task(self_proc)
#define thread_should_abort(t) false
#define thread_terminate(t) abort()
#define thread_exception_return() abort()
#define wakeup(c) ((void)0)
enum { THREAD_UNINT, THREAD_WAIT_NOREPORT, THREAD_CONTINUE_NULL, THREAD_AWAKENED };
enum { PCATCH = 1, PDROP = 2, SIGKILL = 9 };
#define msleep(c, l, how, name, ts) (held_locks = 0, sleeps++, p->sigwait = false, p->p_lflag &= ~P_LINTRANSIT)
static void sig_lock_to_exit(proc_t p) { p->exit_thread = current_thread(); }
@TRANS@
static int exit_begins(proc_t p, int rv, int *retval, boolean_t thread_can_terminate, boolean_t perf, int jetsam_flags, os_reason_t exit_reason) {
	thread_t self = current_thread(); task_t task = proc_task(p); int error = 0; bool proc_exiting = false; (void)rv; (void)retval; (void)perf;
@EXIT@
	if (jetsam_flags && self_proc != p) { ruin += p == initproc || p->p_crash_behavior || proc_is_shadow(p) || p->pid == 2 || p->pid == 3 || (p->p_lflag & P_LINSIGNAL); }
	p->p_lflag |= P_LEXIT; proc_transend(p, 1); proc_unlock(p); os_reason_free(exit_reason);
	if (by_shortage) { if (last_kill && clock_now - last_kill < shortest) { shortest = clock_now - last_kill; } last_kill = clock_now; }
	p->kills++; freed(p->size); return 0;
}
static int exit_with_reason(proc_t p, int rv, int *retval, boolean_t a, boolean_t b, int jetsam_flags, os_reason_t exit_reason) {
	if (p->stuck) { p->p_lflag |= P_LINTRANSIT; }
	int error = exit_begins(p, rv, retval, a, b, jetsam_flags, exit_reason);
	if (p->stuck) { p->p_lflag &= ~P_LINTRANSIT; }
	return error;
}
@DO@
@KILL@
static bool is_reason_thrashing(uint32_t c) { return c == kMemorystatusKilledVMCompressorSpaceShortage; }
static bool is_reason_zone_map_exhaustion(uint32_t c) { return c == kMemorystatusKilledZoneMapExhaustion; }
static void vm_thrashing_jetsam_done(void) { }
static void (*purge_does)(void);
static void memstat_purge_caches(jetsam_state_t s) { (void)s; assert(refs == 0 && !locked); purges++; if (purge_does) { purge_does(); } if (purge_frees) { freed(purge_frees); } }
enum { MEMSTAT_WARNING_KILL_SUSTAINED = 0x10, MEMSTAT_WARNING_KILL_IDLE_THROTTLED = 2, MEMSTAT_CRITICAL_PURGE_CACHES = 4 };
"""

TAIL = r"""
static void set_size(void) { struct c_slot_mapping tmp_slot_ptr;
	compressor_pool_max_size = 0xffffffffull * 65536; compressor_pool_size = 0;
	@POOL@
}
/* the structure is on the stack: it holds anything before */
static bool memstat_check_system_health(memorystatus_system_health_t s) { memset(s, 1, sizeof *s); memstat_evaluate_health_conditions(s); return memstat_is_system_healthy(s); }
@PICK@
static int bad, cases, first_only;
static void is(const char *what, long got, long want) { cases++; printf("%s %s: %ld%s", got == want ? "ok " : "BAD", what, got, got == want ? "\n" : ""); if (got != want) { printf(", not %ld\n", want); bad++; if (first_only) { exit(1); } } }
static uint32_t cause;
static struct jetsam_state_s st;
static int pick(void) { int kills = 0; cause = 99; return memorystatus_pick_action(&st, &cause, true, false, false, &kills); }
static const uint64_t MiB = 1 << 20;
enum { APP = 100, SHELL = 180, MS = 1000000 };
/* what is short: a full pool, a nearly full one, few pages, a starved pageout thread */
enum { FULL, NEAR, PAGES, STARVED };
/* what vm_pageout_continue() does once vm_pageout_scan() is back, which is with enough free pages and nobody waiting for one */
static void scan(void) { if (vm_page_free_count >= vm_page_free_target && !vm_page_free_wanted && !vm_page_free_wanted_privileged) {
@SCAN@
} }
static void shortage(int what, bool on) {
	switch (what) {
	case FULL: c_segment_count = on ? 1000 : 10; break;
	case NEAR: c_segment_count = on ? 985 : 10; break;
	case PAGES: memorystatus_available_pages = on ? 133671 : 700000; break;
	case STARVED: vm_page_free_count = on ? 100 : 18000; vm_page_free_wanted = on; if (on) { memorystatus_kill_on_vps_starvation(); } else { scan(); } break;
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
static uint64_t wanted, start;            /* start: when the shortage begins, 0 for long after the last one */
static bool helps;                       /* what an exit frees stays free: nobody takes it, and launchd starts nothing again */
static void world(void) {
	memset(&st, 0, sizeof st); clock_now = start ? start : clock_now + 1000 * SECOND; max_mem = 13688111104ull;
	@RESET@
	memorystatus_pageout_starved = false; self_proc = &procs[0]; held = NULL; by_shortage = true; last_kill = 0;
	c_segments_limit = 1000; c_segments_nearing_limit = 980; c_segment_pages_compressed = 3000000; c_segment_pages_compressed_limit = c_segment_pages_compressed_nearing_limit = 6400000; helps = true; hung = 0;
	for (int i = 0; i < 4; i++) { shortage(i, false); }
	swap_low = swap_out = memorystatus_zone_map_is_exhausted = false; wakes = notes = purges = snapshots = new_images = memorystatus_jetsam_snapshot_count = sleeps = 0; call_at = 0;
	purge_frees = purgeable = 0; meanwhile = NULL; purge_effect = NULL; purge_does = NULL; wanted = ~0ull; people(600);
}
static proc_t big(int i, uint64_t mib, int band, int control) { procs[i].size = mib * MiB; procs[i].p_memstat_effectivepriority = band; procs[i].control = control; requeue(); return &procs[i]; }
static int killed(void) { int k = 0; for (int i = 0; i < nprocs; i++) { k += procs[i].kills; } return k; }
static int recorded(void) { int k = 0; for (int i = 0; i < nprocs; i++) { k += procs[i].recorded; } return k; }
/* the shortage goes away once this much was freed */
static void freed(uint64_t b) { if (helps) { c_segment_pages_compressed -= b / 4096; } wanted = b >= wanted ? 0 : wanted - b; if (wanted == 0) { for (int i = 0; i < 4; i++) { shortage(i, false); } } }
/* the loop of memorystatus_thread_internal() for one wake; how many actions it did */
static int thread(void) {
	int n = 0; bool killed;
	wakes = 0; st.errors = 0; st.post_snapshot = false;
	for (;;) {
		st.memory_reclaimed = 0;
		int action = pick();
		if (action == MEMORYSTATUS_KILL_NONE) { break; }
		assert(++n < 700 && action == MEMORYSTATUS_NO_PAGING_SPACE);
		killed = memstat_perform_shortage_action(&st, cause); assert(refs == 0 && !locked && !held_locks && reasons == 0);
		@LOOP@
	}
	if (st.errors) { for (int i = 0; i < nprocs; i++) { procs[i].p_memstat_state &= ~P_MEMSTAT_ERROR; } }
	return n;
}
/* what the pageout thread and the compressor tell; they do so all the time */
static void vm(void) {
	scan();
	if (vm_compressor_low_on_space() || vm_compressor_out_of_space()) { memorystatus_respond_to_compressor_exhaustion(); }
	if (memstat_evaluate_page_shortage(NULL, NULL, NULL, NULL)) { memorystatus_thread_wake(); }
	if (wakes) { thread(); }
}
/* some time goes by: the timer, and a report every 10 ms */
static void pass(uint64_t ms) {
	uint64_t end = clock_now + ms * MS;
	while (clock_now < end) {
		uint64_t step = MIN(end, clock_now + 10 * MS);
		while (call_at > clock_now && call_at <= step) { clock_now = call_at; call_at = 0; thread(); }
		clock_now = step; vm();
	}
}
/* it is short now: until somebody is ended, in ms; -1 if nobody within these seconds */
static long until_a_kill(int seconds) {
	int before = killed(); uint64_t from = clock_now;
	vm();
	while (killed() == before && clock_now < from + seconds * SECOND) { pass(10); }
	return killed() == before ? -1 : (long)((last_kill - from) / MS);
}
/* something happens between the last look at what is short and what the thread makes of it */
static void (*in_between)(void);
static void between(void) { if (in_between) { void (*f)(void) = in_between; in_between = NULL; f(); } }
static void more_pressure(void) { shortage(NEAR, true); memorystatus_respond_to_compressor_exhaustion(); }
static void fewer_pages(void) { shortage(PAGES, true); if (memstat_evaluate_page_shortage(NULL, NULL, NULL, NULL)) { memorystatus_thread_wake(); } }
static void starves(void) { shortage(STARVED, true); }
static bool near_too; static int calls;
static uint32_t purge_20000(void) { memorystatus_available_pages += 20000; return 20000; }
static uint32_t purge_nothing(void) { memorystatus_available_pages = 700000; return 0; }
static uint32_t purge_pool(void) { c_segment_count = near_too ? 985 : 10; memorystatus_available_pages = 300000; return 100; }
static uint32_t purge_one(void) { calls++; return 1; }
static uint32_t purge_shrinks(void) { held->size = 100 * MiB; return 1; }
static uint32_t purge_full(void) { c_segment_count = 1000; return 0; }
static void waits(proc_t p) { p->sigwait = true; meanwhile = NULL; }
static void protects(proc_t p) { p->p_crash_behavior = 1; meanwhile = NULL; }
static void leaves(proc_t p) { p->p_lflag |= P_LEXIT; p->exit_thread = &nprocs; meanwhile = NULL; }
static void moves(proc_t p) { p->p_lflag |= P_LINTRANSIT; meanwhile = NULL; }
static void recovers(void) { shortage(FULL, false); }
@DECIDE_TEST@
static void suite(void) {
	const uint32_t why[] = { kMemorystatusKilledVMCompressorSpaceShortage, kMemorystatusKilledVMCompressorSpaceShortage, kMemorystatusKilledVMPageShortage, kMemorystatusKilledVMPageoutStarvation };
	const long first[] = { 0, 1000, 1000, 1000 };
	world(); is("healthy: nothing", pick(), MEMORYSTATUS_KILL_NONE);
	swap_low = swap_out = true; is("swap space full, room in memory: nothing", pick(), MEMORYSTATUS_KILL_NONE);
	for (int i = 0; i < 4; i++) {
		world(); shortage(i, true); st.limit_to_low_bands = true; is("short, another thread: nothing", pick(), MEMORYSTATUS_KILL_NONE); st.limit_to_low_bands = false;
		is("short: one action", pick(), MEMORYSTATUS_NO_PAGING_SPACE); is("short: its cause", cause, why[i]);
		if (i == NEAR || i == PAGES) { thread(); }
		else if (i == STARVED) { world(); shortage(i, true); thread(); }
		else { big(9, 900, 40, 0); thread(); }
		is("short, the wait: nothing", pick(), MEMORYSTATUS_KILL_NONE);
		memorystatus_zone_map_is_exhausted = true;
		is("in the wait, zone map: kill", pick(), MEMORYSTATUS_KILL_TOP_PROCESS); is("in the wait, zone map: cause", cause, kMemorystatusKilledZoneMapExhaustion);
	}
	/* few pages: nobody is woken before the last 4 % */
	uint32_t left[] = { 700000, 390000, 241000, 133672, 133671 };
	for (int i = 0; i < 5; i++) {
		world(); memorystatus_available_pages = left[i];
		is("pages left: wake the thread", memstat_evaluate_page_shortage(NULL, NULL, NULL, NULL), i == 4);
		is("pages left: action", pick(), i == 4 ? MEMORYSTATUS_NO_PAGING_SPACE : MEMORYSTATUS_KILL_NONE);
	}
	/* tablet 139: the memory in use, the compressor empty. That is no shortage; wired memory and the compressor are. */
	world(); vm_page_active_count = 1900000; vm_page_inactive_count = 500000; vm_page_pageable_external_count = 60000; vm_page_free_count = 16000; VM_CHECK_MEMORYSTATUS; is("all in use, nothing compressed: nothing", pick(), MEMORYSTATUS_KILL_NONE);
	vm_page_active_count = 60000; vm_page_inactive_count = 50000; VM_CHECK_MEMORYSTATUS; is("4 % left beside wired and compressed: act", pick(), MEMORYSTATUS_NO_PAGING_SPACE);
	/* [T213 4] it gets short just after the last look found nothing: that wake is not lost */
	void (*then_short[])(void) = { more_pressure, fewer_pages, starves };
	for (int i = 0; i < 3; i++) {
		world(); shortage(PAGES, true); thread(); is("few pages: it looks again", call_at > clock_now, 1); shortage(PAGES, false); clock_now = call_at; call_at = 0; in_between = then_short[i]; thread();
		is("[T213] short just after the look: a wake is left", wakes > 0, 1); if (wakes) { thread(); } is("[T213] it looks on", call_at > clock_now, 1);
	}
	/* tablet 137: four perl from a shell and 600 daemons, the pages and the pool gone. One perl is enough. */
	for (int i = 0; i < 4; i++) {
		world(); for (int j = 40; j < 44; j++) { big(j, 3000 + (j == 42), SHELL, 0); }
		shortage(i, true); wanted = 2000 * MiB;
		is("ms until one is ended", until_a_kill(60), first[i]);
		is("the largest", procs[42].kills, 1); is("and no other", killed(), 1); is("asked once", notes, 1); is("caches purged once", purges, 1); is("one record", recorded(), 1); is("in one report", snapshots, 1);
		pass(5000); is("then nothing", killed(), 1);
	}
	world(); big(42, 3000, SHELL, 0); shortage(FULL, true); wanted = MiB; thread(); is("a report", st.post_snapshot, 1);
	/* over by itself, or with the caches */
	for (int i = 0; i < 4; i++) {
		world(); big(42, 3000, SHELL, 0); shortage(i, true); purge_frees = wanted = MiB; thread(); is("the purge was enough: nobody", killed(), 0); pass(9000); is("still nobody", killed(), 0);
		if (i == FULL) { continue; }
		world(); big(42, 3000, SHELL, 0); shortage(i, true); thread(); is("a short one: nobody", killed(), 0); shortage(i, false); pass(2000); is("nobody later", killed(), 0); is("no more looks", call_at, 0);
	}
	/* few pages again and again, never for a second: the compressor keeps up. The user is asked about the pool meanwhile. */
	world(); big(30, 5000, APP, P_PCSUSP); shortage(NEAR, true); vm();
	for (int i = 0; i < 20; i++) { shortage(PAGES, true); pass(500); shortage(PAGES, false); pass(1500); }
	is("few pages for half a second, 20 times: nobody", killed(), 0);
	world(); big(41, 3000, SHELL, 0); big(42, 3000, SHELL, 0); shortage(NEAR, true); is("nearly full: the first after ms", until_a_kill(60), 1000); is("the second after ms", until_a_kill(60), 1000);
	/* one is not enough: another one a second, the small ones after the large ones, never the session */
	for (int i = 0; i < 4; i += 2) {
		world(); big(1, 9000, 180, 0); big(2, 9000, 160, 0); big(3, 9000, 170, 0); big(4, 9000, 190, 0); big(5, 200, 40, 0); big(6, 300, 100, 0); big(7, 400, 0, 0); big(8, 130, 40, 0); big(9, 7000, 40, 0)->stuck = true;
		shortage(i, true); wanted = 1033 * MiB;
		until_a_kill(60); is("1st", procs[7].kills, 1); pass(1000); is("2nd", procs[6].kills, 1); pass(1000); is("3rd", procs[5].kills, 1); is("one a second", killed(), 3);
		pass(1000); is("nobody with 1 %: the next largest", procs[8].kills, 1); is("still one a second", killed(), 4);
		int seconds = 0; while (wanted && seconds < 30) { pass(1000); seconds++; } is("then the small ones, one a second", seconds, 3); is("no more than needed", killed(), 7); is("all in one report", snapshots, 1);
	}
	/* nobody left at all */
	world(); people(4); shortage(PAGES, true); is("only the session left: nobody", until_a_kill(60), -1); is("looked at again", call_at > clock_now, 1);
	world(); big(2, 9000, 160, 0); shortage(NEAR, true); is("pool nearly full, nobody large: nobody", until_a_kill(50), -1); is("asked once", notes, 1);
	big(9, 900, 40, 0); long ms = until_a_kill(50); is("somebody large: within 5 s", ms >= 0 && ms <= 5000, 1);
	/* who does not count */
	world(); big(9, 900, 40, 0)->p_lflag = P_LEXIT; big(10, 900, 40, 0)->sigwait = true; big(11, 900, 40, 0)->p_refcount = P_REF_SHADOW; big(12, 900, 40, 0)->p_memstat_state = P_MEMSTAT_TERMINATED;
	big(13, 900, 40, 0)->p_memstat_state = P_MEMSTAT_LOCKED; big(14, 900, 40, 0)->p_memstat_state = P_MEMSTAT_SKIP; big(15, 500, 40, 0); big(16, 900, 180, 0)->p_crash_behavior = 1; big(17, 900, 40, 0)->no_task = true;
	big(18, 900, 40, 0)->p_refcount = P_REF_WILL_EXEC; big(19, 900, 40, 0)->p_refcount = P_REF_IN_EXEC; big(20, 900, 40, 0)->p_memstat_state = P_MEMSTAT_INTERNAL; procs[20].next = NULL; big(21, 900, 40, 0)->p_lflag = P_LINTRANSIT;
	shortage(FULL, true); wanted = 1; thread(); is("not one of those", procs[15].kills, 1); is("and no other", killed(), 1); is("nor tried", recorded(), 1);
	/* it cannot be ended now: the next one at once; it is asked again later */
	world(); big(20, 900, 40, 0)->stuck = true; big(21, 800, 40, 0); shortage(PAGES, true); wanted = 1000 * MiB;
	until_a_kill(60); is("the first fails: the next one", procs[21].kills, 1); is("not the first", procs[20].kills, 0); is("free to be ended later", procs[20].p_memstat_state, 0); procs[20].stuck = false; pass(1000); is("later the first", procs[20].kills, 1);
	world(); people(20); for (int i = 4; i < nprocs; i++) { procs[i].stuck = true; } shortage(FULL, true); thread(); is("nobody can be ended: all were tried", killed(), 0); procs[9].stuck = false; pass(1000); is("again in a second", procs[9].kills, 1);
	/* it leaves, or becomes something else by exec(), while we look */
	world(); big(22, 900, 40, 0)->leaving = true; big(23, 800, 40, 0); shortage(FULL, true); wanted = 1; is("gone already: the next one within a second", until_a_kill(60) <= 1000, 1); is("the next one", procs[23].kills, 1); is("and no other", killed(), 1);
	/* [T213 3] also when it is the first one it takes, or another one is held; the exec() may wait for memory itself */
	for (int i = 0; i < 2; i++) {
		world(); big(22, 900, 40, 0)->execs = true; big(23, 800, 40, 0); if (i) { big(21, 700, 40, 0); } else { people(24); procs[22].size = 900 * MiB; procs[22].execs = true; procs[23].size = 800 * MiB; for (int j = 4; j < 22; j++) { procs[j].no_task = true; } }
		shortage(FULL, true); wanted = 1; until_a_kill(60); is("exec() meanwhile", new_images, 1); is("[T213] no wait for it", hung, 0); is("not that one", procs[22].kills, 0); is("the next one", procs[23].kills, 1);
		int left_over = 0; for (int j = 0; j < nprocs; j++) { left_over += procs[j].p_refcount >> P_REF_BITS; } is("[T213] no reference left over", left_over + refs, 0);
	}
	/* the target can do without some of its memory */
	world(); big(22, 900, 40, 0); shortage(FULL, true); wanted = MiB; purgeable = MiB; is("purged only: two actions", thread(), 2); is("nobody ended", killed(), 0); is("free to be ended later", procs[22].p_memstat_state, 0); is("no record of it", recorded(), 0);
	/* an application is the user's to quit while there is room; without any it ends */
	world(); proc_t app = big(30, 5000, APP, P_PCSUSP); big(31, 700, SHELL, 0); shortage(NEAR, true); is("app, pool nearly full: left alone", until_a_kill(50), -1); is("asked once", notes, 1);
	purge_effect = purge_one; calls = 0; pass(50000); is("tried every 5 s", calls, 10); purge_effect = NULL;
	shortage(FULL, true); is("the pool full after all: ended within a second", until_a_kill(60) <= 1000, 1); is("the app", app->kills, 1); is("and no other", killed(), 1);
	world(); app = big(30, 5000, APP, P_PCSUSP); shortage(PAGES, true); wanted = 1; is("app, no pages: ended after", until_a_kill(60), 1000);
	world(); app = big(30, 5000, APP, P_PCKILL); shortage(NEAR, true); wanted = 1; until_a_kill(60); is("one that asked for it: ended", app->kills, 1);
	world(); app = big(30, 700, APP, P_PCSUSP); big(31, 5000, SHELL, 0); shortage(NEAR, true); wanted = 1; until_a_kill(60); is("a shell command is larger than the app: that", procs[31].kills, 1); is("the app is left alone", app->kills, 0);
	/* the next shortage: caches and user again, once a minute */
	world(); big(42, 3000, SHELL, 0); shortage(NEAR, true); vm(); shortage(NEAR, false); pass(20000); shortage(NEAR, true); vm(); is("again after 20 s: no second purge", purges, 1); shortage(NEAR, false); pass(40000); shortage(NEAR, true); vm(); is("after a minute: purge", purges, 2); is("and ask", notes, 2);
	/* the reports of the pageout thread */
	uint64_t t0;
	world(); big(40, 3000, SHELL, 0); shortage(STARVED, true); vm_page_free_count = 16000; vm_page_free_wanted = 0; scan(); is("starved, but the scan got there: nothing", pick(), MEMORYSTATUS_KILL_NONE); vm_page_free_count = 100; pass(5000); is("that is over", killed() + notes, 0);
	/* [T213 1] as long as the scan that starved is not over, and only that long, however often it says so */
	const int apart[] = { 1000, 1250, 10001, 10251, 11000 };
	for (int i = 0; i < 5; i++) {
		world(); big(40, 3000, SHELL, 0); t0 = clock_now; for (int n = 0; n < 3 && !killed(); n++) { shortage(STARVED, true); vm(); for (int ms = 0; ms < apart[i] && !killed(); ms++) { pass(1); } } is("[T213] starved, however often it says so: ended after ms", killed() ? (long)((last_kill - t0) / MS) : -1, 1000);
		world(); people(300); for (int ms = 0; ms < 120100; ms += apart[i]) { shortage(STARVED, true); vm(); pass(MIN(apart[i], 120100 - ms)); } is("[T213] starved for 2 minutes, only 300 of 1 MB: ended", killed(), 6);
	}
	world(); app = big(30, 2400, APP, P_PCSUSP); shortage(STARVED, true); thread(); pass(80); shortage(STARVED, false); pass(100); vm_page_free_count = 100; vm_page_free_wanted = 1; pass(1070); shortage(STARVED, true); thread(); is("[T213] starved for 80 ms, again after 1250 ms: nobody", killed(), 0);
	pass(990); is("[T213] not before a second of the second time", killed(), 0); pass(20); is("[T213] then it", app->kills, 1);
	world(); big(40, 3000, SHELL, 0); shortage(STARVED, true); vm_page_free_wanted = 0; vm(); pass(5000); is("[T213] starved, but nobody waits for a page: nobody", killed(), 0); is("it looks on", call_at > clock_now, 1); vm_page_free_wanted_privileged = 1; is("[T213] somebody does: within a second and a look", until_a_kill(9) <= 1250 && killed(), 1); vm_page_free_wanted_privileged = 0;
	world(); for (int i = 4; i < nprocs; i++) { procs[i].stuck = true; } shortage(STARVED, true); thread(); pass(1100); is("starved, nobody could be ended", killed(), 0); procs[50].stuck = false; pass(1000); is("again in a second", procs[50].kills, 1);
	world(); big(40, 3000, SHELL, 0); shortage(STARVED, true); wanted = MiB; pass(1100); is("starved: one", killed(), 1); pass(5000); is("that was enough", killed(), 1);
	world(); app = big(30, 5000, APP, P_PCSUSP); shortage(NEAR, true); vm(); pass(100); shortage(FULL, true); ms = until_a_kill(60); is("full while the user is asked: within a look", ms >= 0 && ms <= 250, 1);
	/* what was just ended counts before the next one, however bad it looks */
	world(); big(40, 3000, SHELL, 0); shortage(NEAR, true); until_a_kill(60); shortage(FULL, true); pass(900); is("full right after: a second first", killed(), 1); pass(200); is("then one more", killed(), 2);
	/* ten minutes of pressure are no reason of their own */
	is("nothing from the notification thread", MEMSTAT_PRESSURE_CONFIG_DEFAULT, 0);

	/* T200: each cause has a clock of its own */
	world(); big(42, 3000, SHELL, 0); shortage(NEAR, true); vm(); t0 = clock_now; pass(5); shortage(PAGES, true); vm(); shortage(PAGES, false); until_a_kill(60); is("[new] pool nearly full, pages short for a moment: a second and a look at most", last_kill - t0 >= 1000 * MS && last_kill - t0 <= 1250 * MS, 1);
	world(); big(42, 3000, SHELL, 0); big(43, 2900, APP, P_PCSUSP); shortage(FULL, true); thread(); shortage(FULL, false);
	for (int i = 0; i < 60; i++) { pass(999); shortage(PAGES, true); vm(); pass(1); shortage(PAGES, false); }
	is("[new] full once, then 60 moments without pages: ended", killed(), 1);
	world(); app = big(30, 5000, APP, P_PCSUSP); shortage(FULL, true); app->stuck = true; vm(); app->stuck = false; people(4); app = big(3, 1, 170, 0); shortage(FULL, false); vm(); shortage(PAGES, true); is("[new] full just before does not count for the pages", until_a_kill(1), -1);
	/* T222: too few pages for 5 ms again and again, seldom at the moment of a look; and somebody new who waits, long after the scan starved */
	for (int i = 0; i < 2; i++) {
		int often[] = { 200, 170 };
		world(); app = big(30, 2400, APP, P_PCSUSP); for (int t = 0; t < 20000; t += often[i]) { shortage(PAGES, true); vm(); pass(5); shortage(PAGES, false); pass(often[i] - 5); } is("[T222] 5 ms short of pages every 200 or 170 ms, for 20 s: nobody", killed(), 0);
	}
	world(); app = big(30, 2400, APP, P_PCSUSP); for (int t = 0; t < 2000; t += 200) { shortage(PAGES, true); vm(); pass(200); } is("[T222] short all the time, woken every 200 ms: ended", app->kills, 1);
	world(); app = big(30, 2400, APP, P_PCSUSP); shortage(STARVED, true); vm(); pass(80); vm_page_free_wanted = 0; vm_page_free_count = 12000; pass(1915); vm_page_free_wanted = 1; vm_page_free_count = 100; pass(5); vm(); is("[T222] waits for 5 ms, the scan starved 2 s ago: nobody", killed(), 0);
	pass(900); is("[T222] for 0.9 s: nobody", killed(), 0); pass(400); is("[T222] for more than a second: ended", app->kills, 1);
	/* T200: starved, with pages that could be used and never enough free ones */
	world(); big(42, 3000, SHELL, 0); shortage(PAGES, true); shortage(STARVED, true); thread(); pass(500); shortage(PAGES, false); pass(600); is("only the pages recovered: starved ends one", killed(), 1);
	world(); app = big(30, 5000, APP, P_PCSUSP); shortage(NEAR, true); thread(); pass(1100); shortage(STARVED, true); thread(); pass(900); shortage(STARVED, false); pass(9000); is("the app is asked about, starved for less than a second: left alone", killed(), 0);
	/* T200: after the purge it is what is short now that counts */
	world(); app = big(30, 5000, APP, P_PCSUSP); shortage(PAGES, true); vm(); pass(900); purge_effect = purge_20000; pass(200); is("[new] purged above 4 %: nobody", killed(), 0); is("[new] no record of it", recorded(), 0);
	world(); app = big(30, 5000, APP, P_PCSUSP); shortage(PAGES, true); vm(); pass(900); purge_effect = purge_nothing; pass(200); is("[new] nothing purged, the pages came back: nobody", killed(), 0);
	near_too = false; world(); app = big(30, 5000, APP, P_PCSUSP); shortage(FULL, true); purge_effect = purge_pool; thread(); is("[new] purged, room in the pool: nobody", killed(), 0);
	purge_effect = NULL; pass(100); shortage(FULL, true); is("[new] full again: no wait for one that was not ended, ms", until_a_kill(60), 0);
	near_too = true; world(); big(42, 100, SHELL, 0); shortage(NEAR, true); vm(); pass(990); shortage(FULL, true); purge_effect = purge_pool; pass(3000); is("[new] only nearly full now: no small one", killed(), 0);
	world(); app = big(30, 5000, APP, P_PCSUSP); shortage(FULL, true); purge_effect = purge_pool; thread(); pass(900); is("[new] purged, only nearly full now: the app is left alone", killed(), 0);
	world(); big(42, 3000, SHELL, 0); shortage(FULL, true); purge_effect = purge_one; calls = 0; is("[new] a page purged each time, still full: ended after ms", until_a_kill(60), 0); is("[new] with one purge", calls, 1);
	world(); big(22, 900, 40, 0); big(23, 800, 40, 0); shortage(FULL, true); purgeable = MiB; thread(); is("[new] purged, not enough: the same one at once", procs[22].kills, 1);
	world(); app = big(30, 5000, APP, P_PCSUSP); shortage(NEAR, true); vm(); pass(900); purge_effect = purge_full; pass(200); is("the pool full by the last look: the app after all", app->kills, 1);
	world(); app = big(30, 5000, APP, P_PCSUSP); shortage(FULL, true); purge_does = recovers; thread(); pass(3000); is("full, the caches were enough", killed(), 0);
	/* T200: the first eight fail, the ninth would do */
	world(); for (int i = 10; i < 18; i++) { big(i, 1000 + i, 40, 0)->stuck = true; } big(18, 800, 40, 0); shortage(FULL, true); wanted = MiB; is("[new] the ninth after ms", until_a_kill(20), 0); is("[new] the ninth", procs[18].kills, 1);
	/* T200: it does not help to end small ones */
	world(); people(300); shortage(FULL, true); vm(); pass(120 * 1000 + 100); is("[new] full, only 300 of 1 MB, 2 minutes: ended", killed(), 6); is("[new] caches each minute", purges, 3); is("[new] asked each minute", notes, 3);
	/* [T213 2] what counts is whether there is more room, and a moment without shortage is not the end of it */
	int before = killed(); shortage(FULL, false); pass(1000); shortage(FULL, true); vm(); pass(3000); is("[T213] a second without, full again: the same shortage", killed() - before, 0);
	shortage(FULL, false); pass(12000); shortage(FULL, true); vm(); pass(5000); is("over for 12 s: the next one starts anew", killed() - before, 4);
	for (int i = 0; i < 4; i++) { world(); people(300); if (i == NEAR) { continue; } for (int n = 0; n < 40; n++) { shortage(i, true); vm(); pass(1300); shortage(i, false); pass(100); } is("[T213] each exit helps for a moment, for 56 s: ended", killed(), 4); }
	for (int i = 0; i < 2; i++) {
		world(); people(64); for (int j = 4; j < 64; j++) { procs[j].size = 50 * MiB; } helps = i; shortage(FULL, true); vm(); pass(120 * 1000 + 100); is(i ? "[T213] each of 50 MB leaves more room: one a second" : "each of 50 MB is started again: ended in 2 minutes", killed(), i ? 60 : 6);
	}
	uint64_t ram[] = { 13688111104ull, 15847989248ull };
	for (int i = 0; i < 2; i++) {
		world(); max_mem = ram[i]; people(104); for (int j = 4; j < 104; j++) { procs[j].size = 50 * MiB; } helps = false; shortage(FULL, true); vm(); pass(3500); before = killed(); for (int j = 4; j < 104; j++) { procs[j].size = 100 * MiB; }
		wanted = 200 * MiB; pass(2000); is("[T213] 100 of 50 MB grow to 100 MB: another two within 2 s", killed() - before, 2); pass(5000); is("no more than needed", killed() - before, 2);
	}
	for (int i = 0; i < 2; i++) {
		world(); people(60); for (int j = 4; j < 60; j++) { procs[j].size = 100 * MiB; } memorystatus_available_pages = 8192; vm_page_free_count = i ? 16000 : 100; helps = false; vm();
		for (int n = 1, last = 0; n <= 12; n++) { pass(1000); int added = (killed() - last) * 25600; memorystatus_available_pages += added; vm_page_free_count += i ? 0 : added; last = killed(); if (n == 4) { is("four of 100 MB, 23080 pages missing", 133672 - memorystatus_available_pages, 23080); } if (n == 5) { is("[T213] the fifth, a second later", last, 5); is("enough", memorystatus_available_pages, 136192); } }
		is("no more", killed(), 5); is("no more looks", call_at, 0);
	}
	world(); people(300); shortage(STARVED, true); vm(); for (int n = 0, last = 0; n < 30; n++) { pass(1000); vm_page_free_count += (killed() - last) * 1500; last = killed(); if (vm_page_free_count >= 16000) { vm_page_free_wanted = 0; } } is("starved, each exit leaves 1500 free pages: until there are enough", killed(), 11);
	world(); people(300); helps = false; shortage(FULL, true); vm(); for (int n = 0, last = 0; n < 50; n++) { pass(1000); vm_page_free_count += (killed() - last) * 25600; last = killed(); } is("full, each exit leaves free pages only, which are not short: ended", killed(), 4);
	/* tablet 140: 190 of 115 MB fill the pool. Each is less than 1 %, all of them are what fills it. */
	world(); for (int i = 100; i < 290; i++) { big(i, 115, SHELL, 0); } shortage(FULL, true); wanted = 45 * 115 * MiB; vm(); pass(44 * 1000); is("190 of 115 MB: 45 in 44 s", killed(), 45); pass(5000); is("then no more", killed(), 45);
	world(); for (int i = 100; i < 104; i++) { big(i, 130, SHELL, 0); } big(104, 3000, SHELL, 0)->stuck = true; helps = false; shortage(FULL, true); vm(); pass(3500); is("four small ones", killed(), 4); procs[104].stuck = false; pass(1000); is("a large one still counts", procs[104].kills, 1);
	world(); for (int i = 100; i < 105; i++) { big(i, 130, SHELL, 0); } big(105, 150, SHELL, 0)->stuck = true; helps = false; shortage(FULL, true); vm(); pass(9000); is("[new] four of 130 MB did not help: no fifth", killed(), 4);
	procs[105].stuck = false; purge_effect = purge_shrinks; pass(9000); is("[T213] nor a large one that got small meanwhile", killed(), 4);
	world(); big(10, 500, SHELL, 0); big(11, 400, APP, P_PCSUSP); shortage(NEAR, true); vm(); purge_effect = purge_shrinks; pass(9000); is("[T213] nearly full, the large one got small meanwhile: nobody", killed(), 0);

	/* T200: what the chosen one becomes before its exit */
	void (*then[])(proc_t) = { waits, protects, moves };
	for (int i = 0; i < 3; i++) {
		world(); big(22, 900, 40, 0); big(23, 800, 40, 0); shortage(FULL, true); wanted = MiB; meanwhile = then[i]; ruin = 0; thread();
		is(i == 0 ? "[new] stops for a debugger: no sleep" : i == 1 ? "[new] its exit would panic: no sleep" : "in exec(): no sleep", sleeps, 0); is("[new] not ended", procs[22].kills + ruin, 0); is("the next one", procs[23].kills, 1);
		is("no change of its own", procs[22].p_lflag, i == 2 ? P_LINTRANSIT : 0); is("free to be ended later", procs[22].p_memstat_state, 0); ruin = 0;
	}
	world(); big(22, 900, 40, 0); big(23, 800, 40, 0); shortage(FULL, true); wanted = MiB; meanwhile = leaves; thread(); is("leaves by itself: a second for that", killed(), 0); shortage(FULL, false); pass(2000); is("nobody else", killed(), 0);
	/* one that is being made has no band yet, and what its exit does is not known */
	for (int i = 0; i < 2; i++) { world(); big(22, 900, SHELL, 0)->p_lflag = i ? P_LINSIGNAL : P_LINTRANSIT | P_LINSIGNAL; big(23, 800, 40, 0); shortage(FULL, true); wanted = 1700 * MiB; ruin = 0; thread(); is("[new] still being made: not that one", procs[22].kills + procs[22].recorded + ruin, 0); is("the next one", procs[23].kills, 1); procs[22].p_lflag = 0; pass(1000); is("made: that one", procs[22].kills, 1); ruin = 0; }
	/* the other ways into exit_with_reason() are as they were */
	world(); proc_t p = big(22, 900, 40, 0); p->p_crash_behavior = 1; self_proc = p; is("over its own limit: ends itself", exit_with_reason(p, 0, NULL, false, false, P_LTERM_JETSAM, os_reason_create(0, 1)), 0); is("done", p->kills, 1);
	world(); p = big(22, 900, 40, 0); p->p_crash_behavior = 1; is("ended by something else: as before", exit_with_reason(p, 0, NULL, false, false, 0, os_reason_create(0, 1)), 0); is("done", p->kills, 1);
	world(); p = big(22, 900, 40, 0); p->sigwait = true; p->p_lflag = P_LINTRANSIT; is("in transition and stopped: busy", exit_with_reason(p, 0, NULL, false, false, P_LTERM_JETSAM, os_reason_create(0, 1)), EDEADLK); is("the transition of the other goes on", p->p_lflag, P_LINTRANSIT);

	/* vnodes and zones: everybody in priority order, but not the session and what would panic */
	const uint32_t other[] = { kMemorystatusKilledVnodes, kMemorystatusKilledZoneMapExhaustion };
	for (int i = 0; i < 2; i++) {
		world(); people(9); procs[8].p_refcount = P_REF_IN_EXEC; by_shortage = false; big(5, 1, SHELL, 0); procs[6].p_crash_behavior = 1; requeue(); self_proc = &procs[7]; ruin = 0; uint32_t errors = 0; uint64_t bytes = 0; int n = 0;
		while (n < 20 && memstat_kill_top_process(other[i], os_reason_create(0, other[i]), JETSAM_PRIORITY_MAX, 0, NULL, &errors, &bytes)) { n++; }
		is("vnodes, zones: a daemon and the shell job", procs[4].kills + procs[5].kills, 2); is("not one in exec(), and no wait for it", procs[8].kills + hung, 0); is("[new] not the session, nor one that panics", procs[1].kills + procs[2].kills + procs[3].kills + procs[6].kills + ruin, 0); ruin = 0; is("no reason left over", reasons, 0);
	}
	/* [T213 6] zones: the process with the most map entries, named by zalloc */
	for (int i = 1; i <= 6; i++) {
		world(); by_shortage = false; ruin = 0; procs[5].p_crash_behavior = 1; if (i == 1) { procs[1].p_memstat_state = P_MEMSTAT_INTERNAL; requeue(); }
		is(i == 6 ? "zones, a daemon: ended" : i == 4 ? "zones, another daemon: ended" : "[T213] zones, launchd, the session or one that panics: not ended", memorystatus_kill_specific_process(i, kMemorystatusKilledZoneMapExhaustion, create_jetsam_reason(1)), i == 4 || i == 6);
		is("[T213] nothing left over", ruin + refs + reasons + (i != 4 && i != 6 && (procs[i].p_memstat_state & P_MEMSTAT_TERMINATED)), 0); ruin = 0;
	}
	world(); by_shortage = false; self_proc = &procs[3]; is("over its own limit, WindowServer too: as before", memorystatus_kill_specific_process(3, kMemorystatusKilledPerProcessLimit, create_jetsam_reason(1)), 1);
	/* [T213 5] the first shortage after boot */
	world(); big(10, 768, SHELL, 0); shortage(PAGES, true); wanted = purge_frees = 20 * MiB; vm(); pass(1100); is("[T213] the caches first", purges, 1); is("[T213] and ask", notes, 1); is("[T213] that was enough: nobody", killed(), 0);
	is("never two within a second", shortest >= SECOND, 1);
}
int main(int n_args, char **args) {
	first_only = n_args > 1; (void)args;
	const uint64_t starts[] = { 1, 30 * SECOND, 0 };
	for (int i = 0; i < 3; i++) { start = starts[i]; printf("== the shortage begins %s\n", i == 0 ? "at boot" : i == 1 ? "30 s after boot" : "hours after boot"); suite(); }
	@DECIDE_RUN@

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
	printf(bad ? "FAIL: %d of %d wrong\n" : "PASS: %2$d\n", bad, cases); return bad != 0;
}
"""

# Any order of events against the rules in other words: how long has each cause been there in every look?
DECIDE_TEST = r"""
static long decide_wrong(uint64_t now) {
	struct memstat_shortage s = { 0 }; uint32_t x = 1; uint64_t seen[3] = { 0 }, first = 0, waited = 0, purged = 0, ended = 0; long wrong = 0;
	bool on[3] = { 0 }, waiting = true; long steps[5] = { 0 };
#define RANDOM(n) ((x = x * 1103515245u + 12345u, x >> 16) % (n))
	for (long i = 0; i < 400000; i++) {
		static const uint64_t later[] = { 0, 1, 5 * MS, 250 * MS, 250 * MS, 250 * MS, 999999999, SECOND };
		uint64_t before = now; now += later[RANDOM(8)]; if (RANDOM(400) == 0) { now += (1 + RANDOM(60)) * SECOND; }
		for (int c = 0; c < 3; c++) { if (RANDOM(12) == 0) { on[c] = !on[c]; } }   /* full, low, pages */
		if (RANDOM(5) == 0) { waiting = !waiting; }
		if (RANDOM(6) == 0) { first = 0; } if (RANDOM(6) == 0 && !first) { first = before + (now - before) / 2; }   /* the scan is over; it starved */
		bool low = on[0] || on[1]; bool is_on[3] = { on[0], low, on[2] };
		for (int c = 0; c < 3; c++) { seen[c] = !is_on[c] ? 0 : seen[c] ? seen[c] : now; }
		bool waits_now = first && waiting; waited = !waits_now ? 0 : waited ? waited : now;
		s.useless = RANDOM(9); struct memstat_shortage was = s; int step = memstat_shortage_decide(&s, now, on[0], on[1], on[2], first, waiting);
		struct memstat_shortage once = s; wrong += memstat_shortage_decide(&s, now, on[0], on[1], on[2], first, waiting) != step || memcmp(&once, &s, sizeof s) != 0;
		wrong += s.purged != was.purged || s.ended != was.ended || s.room != was.room || s.useless != (now - ended >= 10 * SECOND ? 0 : was.useless);
		bool any = on[0] || (seen[2] && now - seen[2] >= SECOND) || (waits_now && now - first >= SECOND && now - waited >= SECOND), large = seen[1] && now - seen[1] >= SECOND;
		int want = !low && !on[2] && !first ? MEMSTAT_SHORTAGE_NONE : purged == 0 || now - purged >= 60 * SECOND ? MEMSTAT_SHORTAGE_PURGE : now - ended < SECOND ? MEMSTAT_SHORTAGE_WAIT :
		    any ? MEMSTAT_SHORTAGE_END_ANY : large ? MEMSTAT_SHORTAGE_END_LARGE : MEMSTAT_SHORTAGE_WAIT;
		wrong += step != want; steps[want]++;
		if (step == MEMSTAT_SHORTAGE_PURGE) { s.purged = purged = now; }
		if (step > MEMSTAT_SHORTAGE_PURGE) { s.ended = ended = now; }
	}
	for (int c = 0; c < 5; c++) { wrong += steps[c] < 1000; }
	return wrong;
}
"""


def build(parts):
    # The compressor sizing, the exit and the end of a pageout scan are pieces of functions; the rest are whole functions.
    parts = {**parts, "look": re.sub(r"s->step = (memstat_shortage_decide\(.*?\));", r"{ int found = \1; between(); s->step = found; }", parts["look"], flags=re.S)}
    body = "".join(parts[k] for k in ("enum", "notify", "pages", "state", "acct", "count", "limits", "health", "cause", "short", "evaluate", "wake", "starve", "scan_end", "queue", "decide", "look", "may", "largest", "action", "top", "specific"))
    fill = {"HEALTH": parts["status"], "BITS": parts["bits"], "TRANS": parts["trans"], "EXIT": parts["exit"], "DO": parts["do"], "KILL": parts["kill"], "POOL": parts["size"], "PICK": parts["pick"], "LOOP": parts["loop"], "REF": parts["ref"], "SCAN": parts["scan"],
            "DECIDE_TEST": "" if V6 else DECIDE_TEST, "DECIDE_RUN": "" if V6 else 'is("any order of events, 400000 looks from boot: wrong", decide_wrong(1), 0); is("and from hours later: wrong", decide_wrong(10000 * SECOND), 0);',
            "RESET": "memset(&memstat_shortage, 0, sizeof memstat_shortage); " + ("memstat_shortage_starved = 0;" if V6 else "memstat_starved_since = 0;")}
    return re.sub("@([A-Z_]+)@", lambda m: fill[m[1]], HEAD + body + TAIL)


def run(parts, *first):
    with tempfile.TemporaryDirectory() as d:
        c = pathlib.Path(d, "t.c")
        c.write_text(build(parts))
        done = subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wno-unused", "-Wno-format", "-O0", "-fsanitize=undefined", "-o", d + "/t", str(c)], capture_output=True, text=True)
        if done.returncode:
            return None, done.stderr
        try:
            done = subprocess.run([d + "/t", *first], capture_output=True, text=True, timeout=60)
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
    ("short", "		requires_action = true;\n	}\n#endif", "	}\n#endif"),
    ("short", "		requires_action = true;\n	}\n#endif", "		requires_action = memstat_shortage.step == MEMSTAT_SHORTAGE_NONE;\n	}\n#endif"),
    ("wake", "#if CONFIG_JETSAM\n	memorystatus_thread_wake();", "#if CONFIG_JETSAM\n"),
    ("wake", "#if CONFIG_JETSAM\n", "#if CONFIG_JETSAM\n	if (memstat_shortage.step != MEMSTAT_SHORTAGE_NONE) { return; }\n"),
    ("starve", "os_atomic_cmpxchg(&memstat_starved_since, 0, mach_absolute_time(), relaxed);", ""),
    ("starve", "os_atomic_cmpxchg(&memstat_starved_since, 0, mach_absolute_time(), relaxed);", "os_atomic_store(&memstat_starved_since, mach_absolute_time(), relaxed);"),
    ("starve", "	memorystatus_thread_wake();\n", ""),
    ("scan_end", "#if CONFIG_JETSAM && XNU_TARGET_OS_OSX", "#if 0"),
    ("scan", "	memorystatus_on_pageout_scan_end();\n", ""),
    ("ref", "			/* can't wait - just return null */\n			proc_rele(p);\n", ""),
    ("specific", "cause == kMemorystatusKilledZoneMapExhaustion && ", ""),
    ("specific", " && !memstat_may_end_locked(p)", ""),
    ("specific", "#if CONFIG_JETSAM && XNU_TARGET_OS_OSX", "#if 0"),
    ("starve", "#if XNU_TARGET_OS_OSX", "#if 0"),
    ("pick", "!state->limit_to_low_bands && memstat_shortage_look", "memstat_shortage_look"),
    ("pick", "status.msh_compressor_exhausted = status.msh_compressor_low_on_space = ", ""),
    ("pick", "status.msh_compressor_low_on_space = status.msh_available_pages_below_critical = false", "status.msh_compressor_low_on_space = false"),
    ("pick", "is_system_healthy = memstat_is_system_healthy(&status);", ""),
    ("pick", "is_system_healthy = memstat_is_system_healthy(&status);", "is_system_healthy = true;"),
    ("decide", "low || full ?", "low ?"),
    ("decide", "s->low_since ?: now : 0", "s->low_since ?: now : s->low_since"),
    ("decide", "s->low_since ?: now : 0", "now : 0"),
    ("decide", "s->pages_since ?: now : 0", "s->pages_since ?: now : s->pages_since"),
    ("decide", "s->pages_since ?: now : 0", "now : 0"),
    ("decide", " && !s->pages_since && !starved_since", " && !starved_since"),
    ("decide", " && !s->pages_since && !starved_since", " && !s->pages_since"),
    ("decide", "!s->low_since && !s->pages_since", "!s->pages_since"),
    ("decide", "s->ended + 10 * NSEC_PER_SEC ? 0 : s->useless", "s->ended + 10 * NSEC_PER_SEC ? s->useless : s->useless"),
    ("decide", "s->ended + 10 * NSEC_PER_SEC ? 0 : s->useless", "s->ended + 10 * NSEC_PER_SEC ? 0 : 0"),
    ("decide", "s->ended + 10 *", "s->ended + 1 *"),
    ("decide", "s->purged + 60", "s->purged + 59"),
    ("decide", "!s->purged || ", ""),
    ("decide", "s->ended && now < s->ended", "now < s->ended"),
    ("decide", "now < s->ended + NSEC_PER_SEC", "now <= s->ended + NSEC_PER_SEC"),
    ("decide", "s->ended && now < s->ended + NSEC_PER_SEC", "false"),
    ("decide", "full || (s->pages_since", "(s->pages_since"),
    ("decide", "full || (s->pages_since", "full || low || (s->pages_since"),
    ("decide", "now >= s->pages_since + NSEC_PER_SEC", "true"),
    ("decide", "starved_since && waiting ?", "starved_since ?"),
    ("decide", "starved_since && waiting ?", "waiting ?"),
    ("decide", "s->waited_since ?: now : 0", "now : 0"),
    ("decide", "s->waited_since ?: now : 0", "s->waited_since ?: now : s->waited_since"),
    ("decide", "MAX(s->waited_since, starved_since)", "s->waited_since"),
    ("decide", "MAX(s->waited_since, starved_since)", "starved_since"),
    ("decide", "s->waited_since && now >=", "now >="),
    ("look", "if (mach_absolute_time() >= s->look_at) {", "{"),
    ("look", "if (mach_absolute_time() >= s->look_at) {", "if (s->look_at == 0) {"),
    ("decide", "s->low_since && now >= s->low_since + NSEC_PER_SEC", "s->low_since"),
    ("look", "vm_compressor_out_of_space(), vm_compressor_low_on_space()", "false, vm_compressor_low_on_space()"),
    ("look", "vm_compressor_out_of_space(), vm_compressor_low_on_space()", "vm_compressor_out_of_space(), false"),
    ("look", "memorystatus_get_critical_page_shortage_threshold()", "memorystatus_get_soft_memlimit_page_shortage_threshold()"),
    ("look", "vm_page_free_wanted || vm_page_free_wanted_privileged", "vm_page_free_wanted"),
    ("look", "vm_page_free_wanted || vm_page_free_wanted_privileged", "vm_page_free_wanted_privileged"),
    ("look", "s->step != MEMSTAT_SHORTAGE_NONE", "false"),
    ("look", "s->step != MEMSTAT_SHORTAGE_NONE", "true"),
    ("look", "clock_interval_to_deadline(250,", "clock_interval_to_deadline(1300,"),
    ("look", "s->pages_since ? kMemorystatusKilledVMPageShortage : ", ""),
    ("look", "starved_since ? kMemorystatusKilledVMPageoutStarvation :", ""),
    ("look", "s->step > MEMSTAT_SHORTAGE_WAIT", "s->step > MEMSTAT_SHORTAGE_PURGE"),
    ("may", "p != initproc && ", ""),
    ("may", "!p->sigwait && ", ""),
    ("may", "P_LEXIT | ", ""),
    ("may", "P_LINTRANSIT | ", ""),
    ("may", " | P_LINSIGNAL", ""),
    ("may", "p->p_crash_behavior == 0 &&", ""),
    ("may", "P_REF_WILL_EXEC | ", ""),
    ("may", "P_REF_IN_EXEC | ", ""),
    ("may", " | P_REF_SHADOW", ""),
    ("may", " | P_MEMSTAT_ERROR", ""),
    ("may", " | P_MEMSTAT_SKIP", ""),
    ("may", " | P_MEMSTAT_LOCKED", ""),
    ("may", " |\n	       P_MEMSTAT_TERMINATED", ""),
    ("may", "band < JETSAM_PRIORITY_HOME ||", "true ||"),
    ("may", "band < JETSAM_PRIORITY_HOME ||", "band <= JETSAM_PRIORITY_HOME ||"),
    ("may", " || band == JETSAM_PRIORITY_DEFAULT", ""),
    ("largest", " && proc_task(p) != TASK_NULL", ""),
    ("largest", "				above = size;\n", ""),
    ("largest", "size = get_task_phys_footprint(proc_task(p));", "size = get_task_phys_footprint(proc_task(p)); if (size <= above) { continue; }"),
    ("largest", "size > above", "true"),
    ("largest", "proc_ref_nowait(p) != PROC_NULL", "proc_ref(p, true) != PROC_NULL"),
    ("largest", "					proc_rele(largest);\n", ""),
    ("action", "		memstat_purge_caches(state);\n", ""),
    ("action", "		absolutetime_to_nanoseconds(mach_absolute_time(), &s->purged);\n", ""),
    ("action", "		s->useless = MIN(s->useless, 3);\n", ""),
    ("action", "s->useless = MIN(s->useless, 3);", "s->useless = 0;"),
    ("action", "(int64_t)memorystatus_get_available_page_count() + ", "(int64_t)0 + "),
    ("action", "MIN(vm_page_free_count, vm_page_free_target)", "0"),
    ("action", "MIN(vm_page_free_count, vm_page_free_target)", "vm_page_free_count"),
    ("action", " -\n	    vm_compressor_pages_compressed();", ";"),
    ("action", "s->useless == 0 || room >=", "room >="),
    ("action", "room >= s->room + (int64_t)atop_64(max_mem / 1000)", "false"),
    ("action", "room >= s->room + (int64_t)atop_64(max_mem / 1000)", "room >= s->room"),
    ("action", "		s->useless = 0;\n", ""),
    ("action", "		s->room = room;\n", ""),
    ("action", "		memorystatus_send_low_swap_note();\n", ""),
    ("action", "get_task_phys_footprint(proc_task(p)) > max_mem / 100 ?", "true ?"),
    ("action", "get_task_phys_footprint(proc_task(p)) > max_mem / 100 ?", "false ?"),
    ("action", "s->step == MEMSTAT_SHORTAGE_END_ANY && (s->useless", "(s->useless"),
    ("action", "s->useless < 4 || ", ""),
    ("action", "s->useless < 4", "s->useless < 5"),
    ("action", "s->useless < 4 || all >= max_mem / 2", "s->useless < 4"),
    ("action", "		vm_purgeable_purge_task_owned(proc_task(p));\n", ""),
    ("action", "		memstat_shortage_look(&cause);\n", ""),
    ("action", "s->step < step", "false"),
    ("action", "s->step == MEMSTAT_SHORTAGE_END_ANY || PROC", "step == MEMSTAT_SHORTAGE_END_ANY || PROC"),
    ("action", "s->step == MEMSTAT_SHORTAGE_END_ANY || PROC", "true || PROC"),
    ("action", "PROC_CONTROL_STATE(p) == 0 || ", ""),
    ("action", " || PROC_CONTROL_STATE(p) == P_PCKILL", ""),
    ("action", "if (memstat_may_end_locked(p)) {", "if (true) {"),
    ("action", "					memorystatus_init_jetsam_snapshot_locked(NULL, 0);\n", ""),
    ("action", "if (memorystatus_jetsam_snapshot_count == 0) {", "{"),
    ("action", "				memorystatus_update_jetsam_snapshot_entry_locked(p, cause, mach_absolute_time());\n", ""),
    ("action", "				p->p_memstat_state |= P_MEMSTAT_ERROR;\n", ""),
    ("action", "				state->errors++;\n", ""),
    ("action", "				state->errors++;\n				again = true;\n", "				state->errors++;\n"),
    ("action", "			again = true;\n		} else if", "		} else if"),
    ("action", "		absolutetime_to_nanoseconds(mach_absolute_time(), &s->ended);\n", ""),
    ("action", "!killed && step == MEMSTAT_SHORTAGE_END_LARGE", "false"),
    ("action", "!killed && step == MEMSTAT_SHORTAGE_END_LARGE", "step == MEMSTAT_SHORTAGE_END_LARGE"),
    ("action", "s->ended + 4 * NSEC_PER_SEC", "s->ended + 9 * NSEC_PER_SEC"),
    ("action", "		state->post_snapshot = true;\n", ""),
    ("action", "		s->useless++;\n", ""),
    ("exit", "error == 0 && jetsam_flags", "jetsam_flags"),
    ("exit", "jetsam_flags && current_proc() != p &&", "current_proc() != p &&"),
    ("exit", "jetsam_flags && current_proc() != p &&", "jetsam_flags &&"),
    ("exit", "p->sigwait || p->p_crash", "p->p_crash"),
    ("exit", "p->sigwait || p->p_crash_behavior != 0", "p->sigwait"),
    ("exit", "		proc_transend(p, 1);\n		error = EDEADLK;", "		error = EDEADLK;"),
    ("top", "		if (!memstat_may_end_locked(p)) {", "		if (false) {"),
    ("notify", "#if CONFIG_JETSAM && XNU_TARGET_OS_OSX", "#if 0"),
    ("pages", "#if CONFIG_JETSAM && !XNU_TARGET_OS_OSX", "#if CONFIG_JETSAM"),
    ("acct", "acct = FALSE", "acct = TRUE"),
    ("limits", "#if XNU_TARGET_OS_OSX", "#if 0"),
    ("size", "+ vm_swap_get_max_configured_space()", ""),
    ("size", "compressor_pool_multiplier = 2; /*", "compressor_pool_multiplier = 1; /*"),
    ("size", "compressor_pool_max_size = compressor_pool_size;", ""),
]
for part, old, new in broken:
    assert source[part].count(old) == 1, (part, source[part].count(old), old)
with concurrent.futures.ThreadPoolExecutor(4) as pool:
    results = list(pool.map(lambda b: run({**source, b[0]: source[b[0]].replace(b[1], b[2])}, "first"), broken))
missed = 0
for (part, old, new), (code, said) in zip(broken, results):
    ok = code not in (0, None)
    missed += not ok
    print(("noticed " if ok else "MISSED  " if code == 0 else "NO BUILD ") + part + ": " + repr(old) + " -> " + repr(new))
print("FAIL: mutations missed" if missed else f"PASS: {len(broken)} broken rules, all noticed")
sys.exit(missed != 0)
