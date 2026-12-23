#!/usr/bin/env python3
"""Host check of 0111: what the memorystatus thread does when the compressor or the swap space fills up under macOS.

usage: check-paging-space-host.py XNU_TREE     (a tree with the macOS patches applied)

Takes memorystatus_pick_action() and the health check from kern_memorystatus_policy.c, memstat_perform_shortage_action()
with its choice of a process, memstat_evaluate_page_shortage() and the wake from the compressor from kern_memorystatus.c
and the pool sizing from vm_compressor.c as they are, and runs them against stand-ins.
Ends with one line per case and exits 1 when one is wrong. --mutate also breaks each rule once and expects a failure."""
import pathlib, re, subprocess, sys, tempfile

args = [a for a in sys.argv[1:] if a != "--mutate"]
tree = pathlib.Path(args[0])


def cut(path, start, end):
    text = (tree / path).read_text()
    at = text.index(start)
    return text[at:text.index(end, at) + len(end)]


policy = "bsd/kern/kern_memorystatus_policy.c"
source = {
    "health": cut(policy, "static bool\nmemstat_is_system_healthy(", "\n}\n"),
    "cause": cut(policy, "static uint32_t\nmemorystatus_pick_kill_cause(", "\n}\n"),
    "pick": cut(policy, "memorystatus_action_t\nmemorystatus_pick_action(", "\n}\n"),
    "short": cut("bsd/kern/kern_memorystatus.c", "bool\nmemstat_evaluate_page_shortage(\n	bool *should_enforce_memlimits,", "\n}\n"),
    "wake": cut("bsd/kern/kern_memorystatus.c", "void\nmemorystatus_respond_to_compressor_exhaustion(", "\n}\n"),
    "largest": cut("bsd/kern/kern_memorystatus.c", "static proc_t\nmemstat_largest_process(", "\n}\n"),
    "action": cut("bsd/kern/kern_memorystatus.c", "static bool\nmemstat_perform_shortage_action(", "\n}\n"),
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
#define XNU_TARGET_OS_OSX 1
#define VM_PRESSURE_EVENTS 1
#define PAGE_SIZE 4096
#define PAGE_SIZE_64 4096ull
#define FALSE false
#define TRUE true
#define assertf(c, ...) assert(c)
#define assert3u(a, op, b) assert((a) op (b))
#define os_atomic_load(p, how) (*(p))
#define os_atomic_store(p, v, how) (*(p) = (v))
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
typedef void *os_reason_t;
static char said[256];
enum { kMemorystatusKilled = 1, kMemorystatusKilledHiwat, kMemorystatusKilledVMPageShortage, kMemorystatusKilledVMCompressorSpaceShortage,
	kMemorystatusKilledVMCompressorThrashing, kMemorystatusKilledFCThrashing, kMemorystatusKilledZoneMapExhaustion,
	kMemorystatusKilledVMPageoutStarvation, kMemorystatusKilledLowSwap, kMemorystatusKilledIdleExit, kMemorystatusKilledLongIdleExit,
	kMemorystatusKilledProcThrashing };
struct memorystatus_system_health_s { bool msh_available_pages_below_soft, msh_available_pages_below_idle, msh_available_pages_below_critical,
	msh_available_pages_below_reaper, msh_compressor_needs_to_swap, msh_compressor_exhausted, msh_compressor_low_on_space, msh_compressor_is_thrashing,
	msh_filecache_is_thrashing, msh_phantom_cache_pressure, msh_swappable_compressor_segments_over_limit, msh_swapin_queue_over_limit,
	msh_zone_map_is_exhausted, msh_pageout_starved, msh_swap_low_on_space, msh_swap_exhausted; };
typedef struct memorystatus_system_health_s *memorystatus_system_health_t;
typedef struct { bool limit_to_low_bands; uint32_t errors; } *jetsam_state_t;
static struct memorystatus_system_health_s health;
static uint64_t clock_now, memstat_shortage_pause_until, call_at;
static int idle_count;
static bool memorystatus_swap_all_apps, jetsam_kill_on_low_swap, memstat_reaper_is_currently_sweeping;
static uint64_t mach_absolute_time(void) { return clock_now; }
#define NSEC_PER_SEC SECOND
#define nanoseconds_to_absolutetime(ns, t) (*(t) = (ns))
#define thread_call_enter_delayed(call, at) (call_at = (at))
static int wakes, notes, first_come;   /* first_come: kills in priority order */
static bool memorystatus_pageout_starved;
static void memorystatus_thread_wake(void) { wakes++; }
static void memorystatus_send_low_swap_note(void) { notes++; }
static int memstat_get_idle_proccnt(void) { return idle_count; }
static bool vm_swapout_is_running(void) { return false; }
static bool memorystatus_check_aggressive_jetsam_needed(int *kills) { (void)kills; return false; }

/* the pages */
static uint32_t memorystatus_available_pages;
static bool memorystatus_hwm_candidates = true, memstat_reaper_enabled;
static uint64_t memstat_reaper_can_run_after_ts_matu, memstat_oldest_reapable_proc_prio_start, memstat_oldest_reapable_proc_will_be_reapable_at_ts_matu;
#define MEMSTAT_OLDEST_REAPABLE_PROC_PRIO_START_NONE 1
static struct { uint32_t count; } memstat_bucket[1] = { { 300 } };
BITS
static uint32_t memorystatus_get_critical_page_shortage_threshold(void) { return 133000; }
static uint32_t memorystatus_get_idle_exit_page_shortage_threshold(void) { return 267000; }
static uint32_t memorystatus_get_soft_memlimit_page_shortage_threshold(void) { return 401000; }
static uint32_t memorystatus_get_reaper_page_shortage_threshold(void) { return 635000; }
static void _memstat_reaper_check_oldest_reapable_proc_info_timeout(void) { }
static void _memstat_reaper_start_sweep(void) { }

/* the pool */
static uint32_t c_seg_bufsize = 65536, c_seg_allocsize = 65536 + 4096;
static uint64_t compressor_pool_size, compressor_pool_max_size = 0xffffffffull * 65536, max_mem, vm_compression_limit;
static uint32_t compressor_pool_multiplier, c_seg_max_pages, c_seg_slot_var_array_min_len, c_seg_off_limit;
static uint32_t c_segments_limit, c_segments_nearing_limit, c_segments_incore_limit, c_segment_pages_compressed_limit, c_segment_pages_compressed_nearing_limit;
static uint32_t c_segment_count, c_swappedout_count, c_swappedout_sparse_count, c_segment_pages_compressed, c_segment_pages_compressed_incore;
struct c_slot_mapping { uint32_t s_cseg:22, s_cindx:10; };
#define C_SEG_BYTES_TO_OFFSET(b) ((b) / 4)
static uint64_t vm_swap_get_max_configured_space(void) { return 5ull << 30; }

/* the processes */
struct proc { int pid, control, p_stat, p_memstat_effectivepriority; uint32_t p_memstat_state; uint64_t size; bool acted, shadow, leaving, stuck; int kills, controls; };
typedef struct proc *proc_t;
static struct proc procs[600];
static int nprocs, refs, smalls, locked;
static proc_t kernproc = &procs[0], initproc = &procs[1];
#define PROC_NULL NULL
#define SIDL 1
#define SZOMB 5
#define P_PCTHROTTLE 1
#define P_PCSUSP 2
#define P_PCKILL 3
#define ALLPROC_FOREACH(p) for ((p) = procs; (p) < procs + nprocs; (p)++)
#define PROC_CONTROL_STATE(p) ((p)->control)
#define PROC_ACTION_STATE(p) ((p)->acted ? (p)->control : 0)
#define proc_task(p) (p)
#define get_task_phys_footprint(p) ((p)->size)
#define proc_getpid(p) ((p)->pid)
#define proc_best_name(p) "x"
#define proc_is_shadow(p) ((p)->shadow)
#define create_jetsam_reason(c) NULL
#define proc_list_lock() (assert(locked == 0), locked = 1)
#define proc_list_unlock() (assert(locked == 1), locked = 0)
#define proc_ref(p, l) (assert(l && locked), (p)->leaving ? PROC_NULL : (refs++, (p)))
#define proc_rele(p) (refs--)
#define proc_dopcontrol(p, c) ((void)(c), (p)->controls += !(p)->acted, (p)->acted = true)
static void freed(uint64_t bytes);
static bool memstat_kill_process_sync(int pid, uint32_t why, void *reason) {
	(void)why; (void)reason; assert(!locked && refs == 1);
	proc_t p = &procs[pid];
	if (p->stuck) { return false; }
	p->kills++; p->p_memstat_state |= P_MEMSTAT_TERMINATED; freed(p->size); return true;
}
static bool memstat_do_priority_kill(jetsam_state_t s, uint32_t why, int32_t max, int how) { (void)s; (void)why; (void)how; assert(max == JETSAM_PRIORITY_MAX); if (smalls) { smalls--; first_come++; freed(1 << 20); return true; } return false; }
#define __unused __attribute__((unused))
"""

TAIL = r"""
static void set_size(void) { struct c_slot_mapping tmp_slot_ptr;
	compressor_pool_max_size = 0xffffffffull * 65536; compressor_pool_size = 0;
	POOL
}
static bool memstat_check_system_health(memorystatus_system_health_t s) { *s = health; return memstat_is_system_healthy(s); }
PICK
static int bad;
static void is(const char *what, long got, long want) { printf("%s %s: %ld%s", got == want ? "ok " : "BAD", what, got, got == want ? "\n" : ""); if (got != want) { printf(", not %ld\n", want); bad++; } }
static uint32_t cause;
static struct { bool low; uint32_t errors; } st;
static int pick(void) { int kills = 0; cause = 99; return memorystatus_pick_action((jetsam_state_t)&st, &cause, true, false, false, &kills); }
static const uint64_t MiB = 1 << 20;
enum { APP = 100, SHELL = 180 };
/* n processes: the kernel, launchd, loginwindow, WindowServer and daemons of 1 MB */
static void people(int n) {
	nprocs = n; memset(procs, 0, sizeof procs);
	for (int i = 0; i < n; i++) { procs[i] = (struct proc){ .pid = i, .size = MiB, .p_stat = 3, .p_memstat_effectivepriority = 40 }; }
	procs[1].p_memstat_state = P_MEMSTAT_INTERNAL; procs[2].p_memstat_effectivepriority = 160; procs[3].p_memstat_effectivepriority = 170;
}
static void world(void) {
	memset(&health, 0, sizeof health); memset(&st, 0, sizeof st); idle_count = 300; clock_now = 1000 * SECOND; memstat_shortage_pause_until = call_at = 0;
	max_mem = 13688111104ull; wakes = notes = first_come = 0; smalls = 500; memorystatus_pageout_starved = false; people(600);
}
static proc_t big(int i, uint64_t mib, int band, int control) { procs[i].size = mib * MiB; procs[i].p_memstat_effectivepriority = band; procs[i].control = control; return &procs[i]; }
static int killed(void) { int k = 0; for (int i = 0; i < nprocs; i++) { k += procs[i].kills; } return k; }
/* the shortage goes away once this much was freed */
static uint64_t wanted;
static void freed(uint64_t b) { wanted = b >= wanted ? 0 : wanted - b; if (wanted == 0) { memset(&health, 0, sizeof health); } }
/* the loop of memorystatus_thread_internal() for one wake; how many actions it did */
static int thread(void) {
	int n = 0;
	while (pick() != MEMORYSTATUS_KILL_NONE) {
		assert(++n < 700); memstat_perform_shortage_action((jetsam_state_t)&st, cause); assert(refs == 0 && !locked);
	}
	if (st.errors) { for (int i = 0; i < nprocs; i++) { procs[i].p_memstat_state &= ~P_MEMSTAT_ERROR; } st.errors = 0; }
	return n;
}
static int later(void) { assert(call_at > clock_now); clock_now = call_at; return thread(); }   /* the end of the pause */
int main(void) {
	bool *full[] = { &health.msh_compressor_exhausted, &health.msh_compressor_low_on_space, &health.msh_available_pages_below_critical, &health.msh_pageout_starved };
	const uint32_t why[] = { kMemorystatusKilledVMCompressorSpaceShortage, kMemorystatusKilledVMCompressorSpaceShortage, kMemorystatusKilledVMPageShortage, kMemorystatusKilledVMPageoutStarvation };
	world(); is("healthy: nothing", pick(), MEMORYSTATUS_KILL_NONE);
	health.msh_swap_exhausted = health.msh_swap_low_on_space = true; is("swap space full, room in memory: nothing", pick(), MEMORYSTATUS_KILL_NONE);
	for (int i = 0; i < 4; i++) {
		world(); *full[i] = true;
		is("short: one action", pick(), MEMORYSTATUS_NO_PAGING_SPACE); is("short: its cause", cause, why[i]);
		st.low = true; is("short, another thread: nothing", pick(), MEMORYSTATUS_KILL_NONE); st.low = false;
		memstat_shortage_pause_until = clock_now + 1; is("short, in the pause: nothing", pick(), MEMORYSTATUS_KILL_NONE);
		health.msh_zone_map_is_exhausted = true;
		is("in the pause, zone map: kill", pick(), MEMORYSTATUS_KILL_TOP_PROCESS); is("in the pause, zone map: cause", cause, kMemorystatusKilledZoneMapExhaustion);
		health.msh_zone_map_is_exhausted = false; clock_now++; is("short, the pause over: again", pick(), MEMORYSTATUS_NO_PAGING_SPACE);
	}
	/* few pages: nobody is woken before the last 4 % */
	uint32_t left[] = { 700000, 390000, 241000, 132999 };
	for (int i = 0; i < 4; i++) {
		world(); memorystatus_available_pages = left[i];
		is("pages left: wake the thread", memstat_evaluate_page_shortage(&health.msh_available_pages_below_soft, &health.msh_available_pages_below_idle,
		    &health.msh_available_pages_below_critical, &health.msh_available_pages_below_reaper), i == 3);
		is("pages left: action", pick(), i == 3 ? MEMORYSTATUS_NO_PAGING_SPACE : MEMORYSTATUS_KILL_NONE);
	}
	memstat_shortage_pause_until = clock_now + 1; is("no pages, in the pause: no wake", memstat_evaluate_page_shortage(NULL, NULL, NULL, NULL), 0);
	wakes = 0; memorystatus_respond_to_compressor_exhaustion(); is("compressor, in the pause: no wake", wakes, 0);
	clock_now++; memorystatus_respond_to_compressor_exhaustion(); is("compressor, the pause over: wake", wakes, 1);
	is("no pages, the pause over: wake", memstat_evaluate_page_shortage(NULL, NULL, NULL, NULL), 1);
	c_segment_count = 0; c_segments_limit = c_segments_nearing_limit = c_segment_pages_compressed_limit = 1;
	/* tablet 137: four perl from a shell and 600 daemons, the pages and the pool gone. One perl is enough. */
	for (int i = 0; i < 4; i++) {
		world(); for (int j = 40; j < 44; j++) { big(j, 3000 + (j == 42), SHELL, 0); }
		*full[i] = true; health.msh_available_pages_below_critical |= i == 0; wanted = 2000 * MiB;
		is("four large ones: one action", thread(), 1); is("the largest", procs[42].kills, 1); is("and no other", killed() + first_come, 1);
		is("looked at again after 1 s", call_at - clock_now, SECOND); is("then nothing", later(), 0);
	}
	/* one is not enough: another one a second, never the session */
	world(); big(0, 9000, 180, 0); big(1, 9000, 999, 0); big(2, 9000, 160, 0); big(3, 9000, 170, 0); big(4, 9000, 190, 0); big(5, 200, 40, 0); big(6, 300, 100, 0); big(7, 400, 0, 0); big(8, 130, 40, 0);
	health.msh_available_pages_below_critical = true; wanted = 1100 * MiB;
	thread(); is("1st", procs[7].kills, 1); later(); is("2nd", procs[6].kills, 1); later(); is("3rd", procs[5].kills, 1); is("so far", killed(), 3);
	later(); is("then in priority order", first_come, 200); is("the session is alive", killed(), 3);
	world(); big(2, 9000, 160, 0); health.msh_compressor_exhausted = true; wanted = 100 * MiB;
	is("pool full, nobody large: ask", thread(), 1); is("asked", notes, 1); is("nobody killed", killed() + first_come, 0); is("again after 5 s", call_at - clock_now, 5 * SECOND);
	is("and again", later(), 1); is("asked twice", notes, 2);
	/* who does not count */
	world(); big(9, 900, 40, 0)->p_stat = SIDL; big(10, 900, 40, 0)->p_stat = SZOMB; big(11, 900, 40, 0)->shadow = true; big(12, 900, 40, 0)->p_memstat_state = P_MEMSTAT_TERMINATED;
	big(13, 900, 40, 0)->p_memstat_state = P_MEMSTAT_LOCKED; big(14, 900, 40, 0)->p_memstat_state = P_MEMSTAT_SKIP; big(15, 500, 40, 0);
	health.msh_compressor_exhausted = true; wanted = 1; thread(); is("not one of those", procs[15].kills, 1); is("and no other", killed(), 1);
	/* it cannot be killed now: the next one at once; it is asked again later */
	world(); big(20, 900, 40, 0)->stuck = true; big(21, 800, 40, 0); health.msh_available_pages_below_critical = true; wanted = 1000 * MiB;
	is("the first fails: two actions", thread(), 2); is("the next one", procs[21].kills, 1); procs[20].stuck = false; later(); is("later the first", procs[20].kills, 1);
	/* it leaves while we look */
	world(); big(22, 900, 40, 0)->leaving = true; health.msh_compressor_exhausted = true; wanted = 1; thread(); is("gone already: nobody", killed(), 0); is("looked at again", call_at > clock_now, 1);
	/* an application: suspended, the user asked; killed only if that did not stop it */
	c_segments_limit = 1000; c_segment_count = 990; c_segment_pages_compressed = 0; c_segment_pages_compressed_limit = 1000;
	world(); proc_t app = big(30, 5000, APP, P_PCSUSP); big(31, 700, SHELL, 0); health.msh_compressor_low_on_space = true; wanted = 1000 * MiB;
	thread(); is("app: suspended", app->controls, 1); is("the user asked", notes, 1); is("nobody killed", killed(), 0); is("5 s to answer", call_at - clock_now, 5 * SECOND);
	for (int i = 0; i < 20; i++) { later(); } is("no worse: still waiting", killed(), 0); is("and asking", notes, 21);
	c_segment_count = 1000; health.msh_compressor_exhausted = true; later(); is("the pool full after all: killed", app->kills, 1); is("and no other", killed(), 1);
	c_segment_count = 990; world(); app = big(30, 5000, APP, P_PCSUSP); health.msh_available_pages_below_critical = true; wanted = 1; thread(); is("no pages: suspended first as well", app->controls, 1); is("not killed", killed(), 0);
	later(); is("5 s later: killed", app->kills, 1);
	world(); app = big(30, 5000, APP, P_PCKILL); health.msh_compressor_low_on_space = true; wanted = 1; c_segment_count = 990; thread(); is("one that asked for it: killed", app->kills, 1);
	world(); app = big(30, 700, APP, P_PCSUSP); big(31, 5000, SHELL, 0); health.msh_compressor_low_on_space = true; wanted = 1; thread(); is("a shell command is larger than the app: that", procs[31].kills, 1); is("the app is left alone", app->controls, 0);
	/* the flag of the pageout thread does not outlive the action */
	world(); big(40, 3000, SHELL, 0); memorystatus_pageout_starved = health.msh_pageout_starved = true; wanted = 1; thread(); is("starved: flag cleared", memorystatus_pageout_starved, 0);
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
    body = parts["enum"] + parts["acct"] + parts["count"] + parts["limits"] + parts["health"] + parts["cause"] + parts["short"] + parts["wake"] + parts["largest"] + parts["action"]
    tail = TAIL.replace("POOL", parts["size"]).replace("PICK", parts["pick"])
    return HEAD.replace("BITS", parts["bits"]) + body + tail


def run(parts):
    with tempfile.TemporaryDirectory() as d:
        c = pathlib.Path(d, "t.c")
        c.write_text(build(parts))
        done = subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wno-unused", "-O1", "-g", "-fsanitize=undefined", "-o", d + "/t", str(c)], capture_output=True, text=True)
        if done.returncode:
            return None, done.stderr
        done = subprocess.run([d + "/t"], capture_output=True, text=True, timeout=30)
        return done.returncode, done.stdout + done.stderr


code, said = run(source)
print(said, end="")
if code != 0 or "--mutate" not in sys.argv:
    sys.exit(2 if code is None else code)
broken = [
    ("short", "#if !XNU_TARGET_OS_OSX\n", "#if 1\n"),
    ("short", "#if !XNU_TARGET_OS_OSX /*", "#if 1 /*"),
    ("short", "#if XNU_TARGET_OS_OSX\n", "#if 0\n"),
    ("wake", "#if XNU_TARGET_OS_OSX", "#if 0"),
    ("pick", "!state->limit_to_low_bands &&\n		    mach", "mach"),
    ("pick", ">= os_atomic_load", "> os_atomic_load"),
    ("pick", "mach_absolute_time() >= os_atomic_load(&memstat_shortage_pause_until, relaxed)", "true"),
    ("pick", "status.msh_compressor_exhausted || status.msh_compressor_low_on_space ||\n	    status.msh_avail", "status.msh_swap_exhausted || status.msh_compressor_exhausted || status.msh_compressor_low_on_space ||\n	    status.msh_avail"),
    ("pick", "status.msh_available_pages_below_critical || status.msh_pageout_starved)", "status.msh_pageout_starved)"),
    ("pick", "status.msh_available_pages_below_critical || status.msh_pageout_starved)", "status.msh_available_pages_below_critical)"),
    ("pick", "status.msh_compressor_exhausted = status.msh_compressor_low_on_space = false;", ""),
    ("pick", "status.msh_available_pages_below_critical = status.msh_pageout_starved = false;", ""),
    ("pick", "is_system_healthy = memstat_is_system_healthy(&status);", "is_system_healthy = true;"),
    ("pick", "status.msh_pageout_starved ? kMemorystatusKilledVMPageoutStarvation :", ""),
    ("largest", "p == kernproc || ", ""),
    ("largest", "p->p_stat == SIDL || ", ""),
    ("largest", "p->p_stat == SZOMB || ", ""),
    ("largest", " || proc_is_shadow(p)", ""),
    ("largest", " | P_MEMSTAT_ERROR", ""),
    ("largest", " | P_MEMSTAT_SKIP", ""),
    ("largest", " | P_MEMSTAT_LOCKED", ""),
    ("largest", " |\n		    P_MEMSTAT_TERMINATED", ""),
    ("largest", " || (band >= JETSAM_PRIORITY_HOME && band != JETSAM_PRIORITY_DEFAULT)", ""),
    ("largest", "band != JETSAM_PRIORITY_DEFAULT", "true"),
    ("largest", "max_mem / 100", "0"),
    ("largest", "largest_size = size;", ""),
    ("action", "!is_pool || vm_compressor_out_of_space()", "true"),
    ("action", "!is_pool || vm_compressor_out_of_space()", "!is_pool"),
    ("action", "!is_pool || vm_compressor_out_of_space()", "vm_compressor_out_of_space()"),
    ("action", "os_atomic_store(&memorystatus_pageout_starved, false, release);", ""),
    ("action", "p == PROC_NULL && !is_pool", "p == PROC_NULL"),
    ("action", "p == PROC_NULL && !is_pool", "false"),
    ("action", " || PROC_CONTROL_STATE(p) == P_PCKILL", ""),
    ("action", " && PROC_ACTION_STATE(p) != 0", ""),
    ("action", "p->p_memstat_state |= P_MEMSTAT_ERROR;", "clock_now++; assert(clock_now < 1000 * SECOND + 600);"),
    ("action", "state->errors = true;", ""),
    ("action", "proc_dopcontrol(p, cause);", ""),
    ("action", "memorystatus_send_low_swap_note();", ""),
    ("action", "killed ? 1 : 5", "5"),
    ("action", "killed ? 1 : 5", "1"),
    ("action", "thread_call_enter_delayed(memstat_shortage_call, pause_until);", ""),
    ("acct", "acct = FALSE", "acct = TRUE"),
    ("limits", "#if XNU_TARGET_OS_OSX", "#if 0"),
    ("size", "+ vm_swap_get_max_configured_space()", ""),
    ("size", "compressor_pool_multiplier = 2; /*", "compressor_pool_multiplier = 1; /*"),
    ("size", "compressor_pool_max_size = compressor_pool_size;", ""),
]
missed = 0
for part, old, new in broken:
    assert source[part].count(old) >= 1, (part, old)
    code, said = run({**source, part: source[part].replace(old, new)})
    ok = code not in (0, None)
    missed += not ok
    print(("noticed " if ok else "MISSED  " if code == 0 else "NO BUILD ") + part + ": " + old)
print("FAIL: mutations missed" if missed else f"PASS: {len(broken)} broken rules, all noticed")
sys.exit(missed != 0)
