/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * kern.wuji_gpu_test (wuji-f 0x10 with pandora_gpu_perf), write only: the value, the temperature and battery guard, and what the test
 * thread does next, as arithmetic a host test runs (tests/wuji_gputest_host.sh). WujiGpu.c includes this after gpu_perf_from_legacy;
 * the registers, the votes and the log are there.
 *
 *   bits 0-4    A's level, pandora_gpu_perf's numbers (3 = 222, 9 = 500, 10 = 578 MHz)     bits 5-8    A's DDR level
 *   bits 9-13   B's level, 0: stay at A (then bits 14-23 are 0)                             bits 14-17  B's DDR level
 *   bits 18-23  the time at each of A and B, in 100 ms, 2..63
 *   bit 24 split (KGSL's two messages)   bit 25 quiet (vote with the ring empty)   bit 26 over (DDR 5, over the level's DT bus-max)
 *   0           back to 500 MHz, DDR 2
 */
#ifndef WUJI_GPU_TEST_H
#define WUJI_GPU_TEST_H

#define GT_SPLIT        (1u << 24)
#define GT_QUIET        (1u << 25)
#define GT_OVER         (1u << 26)
#define GT_LEASE_MS     60000u
#define GT_HOME_PERF    9u              /* 500 MHz */
#define GT_HOME_DDR     2u
#define GT_SAFE_HZ      500000000u      /* the most without good temperature and battery readings */
#define GT_WARM_HZ      726000000u      /* the most with the battery at 42 C or more */
#define GT_STALE_MS     2000u           /* wuji_cpu looks at the sensors every ~100 ms */
#define GT_HOLD_MS      30000u          /* a guard cap stays this long, so that a reading at the limit cannot toggle 500 <-> 578 MHz */

struct gt_step { uint8_t level, ddr; };                         /* level: into the active table */
struct gt_req { struct gt_step s[2]; uint32_t every_ms; };      /* every_ms 0: s[0] only */

/* False: not a value to run (0 is the caller's). */
static bool
gt_parse(uint32_t v, struct gt_req *r)
{
	const uint32_t b = (v >> 9) & 31, every = (v >> 18) & 63;
	*r = (struct gt_req){ { { v & 31, (v >> 5) & 15 }, { (uint8_t)b, (v >> 14) & 15 } }, every * 100 };
	if ((v >> 27) || (b ? every < 2 : (v >> 14 & 0x3ff) != 0)) {
		return false;
	}
	for (unsigned i = 0; i < (b ? 2u : 1u); i++) {
		struct gt_step *s = &r->s[i];
		if (!s->level || s->level > GPU_NLEGACY) {
			return false;
		}
		s->level = (uint8_t)gpu_perf_from_legacy(s->level);
		const struct gpu_opp *o = &gpu_opps[s->level - 1];
		if (s->ddr < o->bw_min || ((v & GT_OVER) ? s->ddr != 5 : s->ddr > o->bw_max)) {
			return false;
		}
	}
	return true;
}

/*
 * The highest frequency the readings allow; one that is missing or old allows GT_SAFE_HZ. gpu_tenths and looks: wuji_cpu_thermal_now
 * [2] and [3]; stage, percent, temp_c100, flags: native_battery_stats [0], [1], [4], [5] (4: published; bit 0: present; temperature 0:
 * never read).
 */
struct gt_guard { uint64_t looks_ms, hold_ms; uint32_t looks, hold_hz; };
static uint32_t
gt_guard_hz(struct gt_guard *g, uint64_t now, uint32_t looks, int32_t gpu_tenths, int32_t stage, int32_t percent, int32_t temp_c100,
    int32_t flags)
{
	if (looks != g->looks) {
		g->looks = looks;
		g->looks_ms = now;
	}
	const bool gpu_ok = looks && now - g->looks_ms < GT_STALE_MS && gpu_tenths >= -400 && gpu_tenths < 800;
	const bool batt_ok = stage == 4 && (flags & 1) && temp_c100 && temp_c100 >= -4000 && temp_c100 < 4500 && percent > 40 && percent <= 100;
	const uint32_t hz = !gpu_ok || !batt_ok ? GT_SAFE_HZ : temp_c100 >= 4200 ? GT_WARM_HZ : UINT32_MAX;
	if (!g->hold_hz || hz <= g->hold_hz || now - g->hold_ms >= GT_HOLD_MS) {
		g->hold_hz = hz;
		g->hold_ms = now;
	}
	return g->hold_hz;
}

struct gt {
	struct gt_req r;
	struct gt_step at;              /* the last level the GMU acked */
	uint32_t v, mode;               /* the value; its split and quiet bits, kept for the way back */
	bool run, home, b;              /* a value is in force; go to 500/2 without one; at B */
	uint64_t lease_ms, next_ms, retry_ms;
};
enum gt_why { GT_GO, GT_LEASE_OVER, GT_CAPPED };

/* A write (checked by gt_parse, or 0). The value in force again only renews the lease. */
static void
gt_take(struct gt *g, uint32_t v, uint64_t now)
{
	g->lease_ms = now;
	if (g->run && v == g->v) {
		return;
	}
	g->v = v;
	g->run = v && gt_parse(v, &g->r);
	g->home = true;
	g->b = false;
	g->next_ms = now + g->r.every_ms;
	g->retry_ms = 0;
	if (v) {
		g->mode = v & (GT_SPLIT | GT_QUIET);
	}
}

/* Where to be now, with CAP the highest level allowed. Not GT_GO: the value has just been dropped and needs a new write. */
static enum gt_why
gt_look(struct gt *g, uint64_t now, uint32_t cap, struct gt_step *want)
{
	enum gt_why why = GT_GO;
	if (g->run && now - g->lease_ms >= GT_LEASE_MS) {
		why = GT_LEASE_OVER;
	} else if (g->run && MAX(g->r.s[0].level, g->r.s[1].level) > cap) {
		why = GT_CAPPED;
	}
	if (why != GT_GO) {
		g->run = false;
	}
	if (g->run) {
		if (g->r.every_ms && now >= g->next_ms) {
			g->b = !g->b;
			g->next_ms = now + g->r.every_ms;
		}
		*want = g->r.s[g->b];
	} else if (g->home && now >= g->retry_ms) {
		*want = (struct gt_step){ (uint8_t)gpu_perf_from_legacy(GT_HOME_PERF), GT_HOME_DDR };
	} else {
		*want = g->at;
	}
	return why;
}

/* The ring did not empty for a quiet vote: the value is dropped. Up to 500 MHz it stays where it is; above, 500/2 is tried every second. */
static void
gt_not_quiet(struct gt *g, uint64_t now)
{
	g->run = false;
	g->home = gpu_opps[g->at.level - 1].hz > GT_SAFE_HZ;
	g->retry_ms = now + 1000;
}

/*
 * The GX_BW_PERF_VOTE messages (perf, bw) from AT to TO: one with both, or as KGSL sends them (gen8_hwsched_dcvs_set, kgsl_pwrctrl.c):
 * DDR before a higher GX level and after a lower one, 0xff for the half that stays, 0xffff for "no AB".
 */
static unsigned
gt_msgs(struct gt_step at, struct gt_step to, bool split, uint32_t m[2][2])
{
	if (!split) {
		m[0][0] = to.level;
		m[0][1] = to.ddr;
		return 1;
	}
	unsigned n = 0;
	for (unsigned k = 0; k < 2; k++) {
		const bool ddr = (k == 0) == (to.level > at.level);
		if (ddr && to.ddr != at.ddr) {
			m[n][0] = 0xff;
			m[n++][1] = 0xffff0000u | to.ddr;
		} else if (!ddr && to.level != at.level) {
			m[n][0] = to.level;
			m[n++][1] = 0xffff00ffu;
		}
	}
	return n;
}
#endif
