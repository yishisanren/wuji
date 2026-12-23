#!/usr/bin/env python3
"""Host check of 0111: what the memorystatus thread does when the compressor or the swap space fills up under macOS.

usage: check-paging-space-host.py XNU_TREE     (a tree with the macOS patches applied)

Takes memorystatus_pick_action() and the health check from kern_memorystatus_policy.c, no_paging_space_action() with its
process filter from kern_proc.c, memstat_evaluate_page_shortage()
from kern_memorystatus.c and the pool sizing from vm_compressor.c as they are, and runs them against stand-ins.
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
    "nps": cut("bsd/kern/kern_proc.c", "struct no_paging_space {", "\n};\n"),
    "filter": cut("bsd/kern/kern_proc.c", "static int\nproc_pcontrol_filter(", "\n}\n"),
    "action": cut("bsd/kern/kern_proc.c", "bool\nno_paging_space_action(", "\n}\n"),
    "limits": cut("osfmk/vm/vm_compressor.c", "bool\nvm_compressor_compressed_pages_nearing_limit(", "\n}\n")
    + cut("osfmk/vm/vm_compressor.c", "static bool\nvm_compressor_segments_nearing_limit(", "\n}\n")
    + cut("osfmk/vm/vm_compressor.c", "bool\nvm_compressor_low_on_space(", "\n}\n")
    + cut("osfmk/vm/vm_compressor.c", "bool\nvm_compressor_out_of_space(", "\n}\n"),
    "count": cut("osfmk/vm/vm_compressor.c", "uint32_t\nvm_compressor_pages_compressed(", "\n}\n"),
    "acct": cut("osfmk/vm/vm_compressor.c", "#if CONFIG_FREEZE\n#if XNU_TARGET_OS_OSX", "#endif /* CONFIG_FREEZE */\n"),
    "size": cut("osfmk/vm/vm_compressor.c", "	if (compressor_pool_max_size > max_mem) {", "	/*\n	 * Submap needs space for:"),
}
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
typedef struct { bool limit_to_low_bands; } *jetsam_state_t;
static struct memorystatus_system_health_s health;
static uint64_t clock_now, last_no_space_action_ts, no_paging_space_action_throttle_delay_ns = 5 * SECOND;
static int idle_count;
static bool memorystatus_swap_all_apps, jetsam_kill_on_low_swap, memstat_reaper_is_currently_sweeping;
static uint64_t mach_absolute_time(void) { return clock_now; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
static int memstat_get_idle_proccnt(void) { return idle_count; }
static bool vm_swapout_is_running(void) { return false; }
static bool memorystatus_check_aggressive_jetsam_needed(int *kills) { (void)kills; return false; }

/* the pages */
static uint32_t memorystatus_available_pages, idle_bucket = 300;
static bool memorystatus_hwm_candidates = true, memstat_reaper_enabled;
static uint64_t memstat_reaper_can_run_after_ts_matu, memstat_oldest_reapable_proc_prio_start, memstat_oldest_reapable_proc_will_be_reapable_at_ts_matu;
#define MEMSTAT_OLDEST_REAPABLE_PROC_PRIO_START_NONE 1
#define JETSAM_PRIORITY_IDLE 0
static struct { uint32_t count; } memstat_bucket[1] = { { 300 } };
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
struct proc { int pid; uint64_t id, size; bool control, acted; int signals, controls; };
typedef struct proc *proc_t;
static struct proc procs[600];
static int nprocs;
#define PROC_NULL NULL
#define PROC_ALLPROCLIST 0
#define SIGKILL 9
#define OS_REASON_JETSAM 1
#define PROC_CONTROL_STATE(p) ((p)->control)
#define PROC_ACTION_STATE(p) ((p)->acted)
#define proc_task(p) (p)
#define get_task_compressed(p) ((p)->size)
#define proc_getpid(p) ((p)->pid)
#define proc_uniqueid(p) ((p)->id)
#define proc_best_name(p) "x"
#define os_reason_create(a, b) NULL
#define proc_rele(p) ((void)0)
#define proc_dopcontrol(p, c) ((void)(c), (p)->controls++, (p)->acted = true)
#define psignal_with_reason(p, s, r) ((void)(r), (p)->signals++)
static proc_t proc_find(int pid) { for (int i = 0; i < nprocs; i++) { if (procs[i].pid == pid) { return &procs[i]; } } return NULL; }
#define proc_iterate(l, a, b, f, arg) do { for (int i_ = 0; i_ < nprocs; i_++) { f(&procs[i_], arg); } } while (0)
#define MB_SIZE (1024 * 1024ULL)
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
static int pick(void) { static struct { bool low; } st; int kills = 0; cause = 99; return memorystatus_pick_action((jetsam_state_t)&st, &cause, true, false, false, &kills); }
static void world(void) { memset(&health, 0, sizeof health); idle_count = 0; clock_now = 1000 * SECOND; last_no_space_action_ts = 0; }
static void people(int n, uint64_t each) { nprocs = n; memset(procs, 0, sizeof procs); for (int i = 0; i < n; i++) { procs[i] = (struct proc){ .pid = i + 1, .id = i + 100, .size = each }; } }
static void pages(void) { uint64_t b = 0; for (int i = 0; i < nprocs; i++) { b += procs[i].size; } c_segment_pages_compressed = (uint32_t)(b / 4096); }
static int killed(void) { int k = 0; for (int i = 0; i < nprocs; i++) { k += procs[i].signals; } return k; }
int main(void) {
	const uint64_t MiB = 1 << 20;
	bool *full[] = { &health.msh_compressor_exhausted, &health.msh_compressor_low_on_space, &health.msh_swap_exhausted, &health.msh_swap_low_on_space };
	world(); is("healthy: nothing", pick(), MEMORYSTATUS_KILL_NONE);
	for (int i = 0; i < 4; i++) {
		world(); *full[i] = true;
		is("full: one action", pick(), MEMORYSTATUS_NO_PAGING_SPACE);
		is("full: its cause", cause, i < 2 ? kMemorystatusKilledVMCompressorSpaceShortage : kMemorystatusKilledLowSwap);
		last_no_space_action_ts = clock_now; is("full, just acted: nothing", pick(), MEMORYSTATUS_KILL_NONE);
		clock_now += 5 * SECOND; is("full, 5 s later: nothing yet", pick(), MEMORYSTATUS_KILL_NONE);
		clock_now += 1; is("full, after 5 s: again", pick(), MEMORYSTATUS_NO_PAGING_SPACE);
		last_no_space_action_ts = clock_now + 7; is("full, another thread acted after us: nothing", pick(), MEMORYSTATUS_KILL_NONE);
		last_no_space_action_ts = clock_now; health.msh_available_pages_below_critical = true;
		is("full, just acted, no pages left: kill", pick(), MEMORYSTATUS_KILL_TOP_PROCESS);
		is("full, just acted, no pages left: cause", cause, kMemorystatusKilledVMPageShortage);
		health.msh_available_pages_below_critical = false; health.msh_zone_map_is_exhausted = true;
		is("full, just acted, zone map: kill", pick(), MEMORYSTATUS_KILL_TOP_PROCESS);
		is("full, just acted, zone map: cause", cause, kMemorystatusKilledZoneMapExhaustion);
	}
	/* few pages: nobody is woken before the last 4 %, and then a kill */
	uint32_t left[] = { 700000, 390000, 241000, 132999 };
	for (int i = 0; i < 4; i++) {
		world(); memorystatus_available_pages = left[i]; idle_count = 300;
		is("pages left: wake the thread", memstat_evaluate_page_shortage(&health.msh_available_pages_below_soft, &health.msh_available_pages_below_idle,
		    &health.msh_available_pages_below_critical, &health.msh_available_pages_below_reaper), i == 3);
		is("pages left: action", pick(), i == 3 ? MEMORYSTATUS_KILL_TOP_PROCESS : MEMORYSTATUS_KILL_NONE);
	}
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
	/* whom the action takes */
	people(500, MiB); procs[40].size = 6000 * MiB; pages(); c_segment_count = 150000;
	is("one with most of it: false", no_paging_space_action(4), 0); is("one with most of it: that one", procs[40].signals, 1); is("and no other", killed(), 1);
	people(500, MiB); for (int i = 40; i < 48; i++) { procs[i].size = 1100 * MiB; } procs[44].size += MiB; pages();
	no_paging_space_action(4); is("eight equal ones, room left: none", killed(), 0);
	c_segment_count = 197000; no_paging_space_action(4); is("eight equal ones, full: the largest", procs[44].signals, 1); is("and no other", killed(), 1);
	procs[10].control = true; procs[10].size = 50 * MiB; procs[44].signals = 0;
	is("an app to ask about: true", no_paging_space_action(4), 1); is("it is held", procs[10].controls, 1); is("nobody killed", killed(), 0);
	no_paging_space_action(4); is("it is held already, still full: the largest", procs[44].signals, 1);
	people(3, 0); pages(); no_paging_space_action(4); is("nothing compressed: none", killed(), 0);
	printf(bad ? "FAIL: %d wrong\n" : "PASS\n", bad); return bad != 0;
}
"""


def build(parts):
    # The structure of the compressor sizing is a piece of a function; the rest are whole functions.
    head = HEAD.replace("PICK", "")
    body = parts["enum"] + parts["acct"] + parts["count"] + parts["limits"] + parts["health"] + parts["cause"] + parts["short"]
    tail = TAIL.replace("POOL", parts["size"]).replace("PICK", parts["pick"] + parts["nps"] + parts["filter"]
        + "static int proc_pcontrol_null(__unused proc_t p, __unused void *arg) { return 0; }\n" + parts["action"])
    return head + body + tail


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
    ("pick", "delta_since_last_no_space_ns > no_paging", "true || no_paging"),
    ("pick", "if (now > last_action_ts)", "if (true)"),
    ("pick", "status.msh_swap_exhausted || status.msh_swap_low_on_space", "false"),
    ("pick", "kMemorystatusKilledVMCompressorSpaceShortage : kMemorystatusKilledLowSwap", "kMemorystatusKilledLowSwap : kMemorystatusKilledLowSwap"),
    ("health", "#if !XNU_TARGET_OS_OSX", "#if 1"),
    ("cause", "#if !XNU_TARGET_OS_OSX", "#if 1"),
    ("acct", "acct = FALSE", "acct = TRUE"),
    ("limits", "#if XNU_TARGET_OS_OSX", "#if 0"),
    ("size", "+ vm_swap_get_max_configured_space()", ""),
    ("size", "compressor_pool_multiplier = 2; /*", "compressor_pool_multiplier = 1; /*"),
    ("size", "compressor_pool_max_size = compressor_pool_size;", ""),
    ("action", "nps.pcs_max_size == 0 && ", ""),
    ("action", " && vm_compressor_low_on_space()", ""),
    ("action", "kill_largest = true;", ""),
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
