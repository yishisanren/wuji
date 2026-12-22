/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * kern.wuji_gpu_test (wuji-f 0x10 with pandora_gpu_perf), write only: the value, the temperature and battery guard, and what the test
 * thread does next, as arithmetic a host test runs (tests/wuji_gputest_host.sh). WujiGpu.c includes this after gpu_perf_from_legacy;
 * the registers, the votes and the log are there.
 *
 *   bits 0-4    A's level, pandora_gpu_perf's numbers (3 = 222, 9 = 500, 10 = 578 MHz)     bits 5-8    A's DDR level
 *   bits 9-13   B's level, 0: stay at A (then bits 14-23 are 0)                             bits 14-17  B's DDR level
 *   bits 18-23  the time at each of A and B, in 100 ms, 2..63
 *   bit 24 split (two messages)   bit 25 quiet (vote with the ring empty)   bit 26 over: DDR 5, at any level, needs it and it needs DDR 5
 *   DDR 4 is refused: gpu_ddr_kbps has 6672899 KBps there, the device tree 6671875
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
#define GT_BATT_STALE_MS 40000u         /* WujiBattery refreshes every 30 s; 10 s for a slow cycle (2 s per unanswered field) */
#define GT_VOTE_MS      1000u           /* the most the messages of one switch may take together */
#define GT_HOLD_MS      30000u          /* a guard cap stays this long, so that a reading at the limit cannot toggle 500 <-> 578 MHz */

struct gt_step { uint8_t level, ddr; };                         /* level: into the active table */
struct gt_req { struct gt_step s[2]; uint32_t every_ms; };      /* every_ms 0: s[0] only */

/*
 * The GX_BW_PERF_VOTE messages (perf, bw) from AT to TO: one with both, or split: GX before DDR on the way up, DDR before GX on the way
 * down, so that the state between them never has more DDR than its level's DT bus-max (KGSL's gen8_hwsched_dcvs_set has the other
 * order). 0xff is the half that stays, 0xffff "no AB". 0: that state would have more, do not send.
 */
static unsigned
gt_msgs(struct gt_step at, struct gt_step to, bool split, uint32_t m[2][2])
{
	if (!split) {
		m[0][0] = to.level;
		m[0][1] = to.ddr;
		return 1;
	}
	const bool up = to.level > at.level;
	if (to.level != at.level && to.ddr != at.ddr && (up ? at.ddr : to.ddr) > gpu_opps[(up ? to.level : at.level) - 1].bw_max) {
		return 0;
	}
	unsigned n = 0;
	for (unsigned k = 0; k < 2; k++) {
		const bool ddr = (k == 0) != up;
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

/* Where the GPU is after the GMU acked message M. */
static void
gt_acked(struct gt_step *at, const uint32_t m[2])
{
	if (m[0] != 0xff) {
		at->level = (uint8_t)m[0];
	}
	if ((m[1] & 0xff) != 0xff) {
		at->ddr = (uint8_t)m[1];
	}
}

/* False: not a value to run (0 is the caller's). */
static bool
gt_parse(uint32_t v, struct gt_req *r)
{
	const uint32_t b = (v >> 9) & 31, every = (v >> 18) & 63;
	*r = (struct gt_req){ { { v & 31, (v >> 5) & 15 }, { (uint8_t)b, (v >> 14) & 15 } }, every * 100 };
	if ((v >> 27) || (b ? every < 2 : (v >> 14 & 0x3ff) != 0)) {
		return false;
	}
	bool five = false;
	for (unsigned i = 0; i < (b ? 2u : 1u); i++) {
		struct gt_step *s = &r->s[i];
		if (!s->level || s->level > GPU_NLEGACY) {
			return false;
		}
		s->level = (uint8_t)gpu_perf_from_legacy(s->level);
		const struct gpu_opp *o = &gpu_opps[s->level - 1];
		if (s->ddr < o->bw_min || s->ddr == 4 || (s->ddr != 5 && s->ddr > o->bw_max)) {
			return false;
		}
		five |= s->ddr == 5;
	}
	uint32_t m[2][2];
	return five == ((v & GT_OVER) != 0) &&
	    (!b || !(v & GT_SPLIT) || (gt_msgs(r->s[0], r->s[1], true, m) && gt_msgs(r->s[1], r->s[0], true, m)));
}

/*
 * The highest frequency the readings allow; one that is missing or old allows GT_SAFE_HZ. gpu_ms, batt_ms: when the reader took them
 * (wuji_cpu_thermal_at, native_battery_at; 0 never, or the battery's channel is down), not when this looks, so that a long sleep here
 * cannot make an old one new. gpu_tenths: wuji_cpu_thermal_now[2]; stage, percent, temp_c100, flags: native_battery_stats [0], [1],
 * [4], [5] (4: published; bit 0: present; temperature 0: never read).
 */
struct gt_guard { uint64_t hold_ms; uint32_t hold_hz; };
static uint32_t
gt_guard_hz(struct gt_guard *g, uint64_t now, uint64_t gpu_ms, uint64_t batt_ms, int32_t gpu_tenths, int32_t stage, int32_t percent,
    int32_t temp_c100, int32_t flags)
{
	const bool gpu_ok = gpu_ms && now - gpu_ms < GT_STALE_MS && gpu_tenths >= -400 && gpu_tenths < 800;
	const bool batt_ok = batt_ms && now - batt_ms < GT_BATT_STALE_MS && stage == 4 && (flags & 1) && temp_c100 && temp_c100 >= -4000 &&
	    temp_c100 < 4500 && percent > 40 && percent <= 100;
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
	uint32_t top;                   /* the lowest cap since the value ended: home does not climb after it; 0 before the first write */
	bool run, home, b;              /* a value is in force; go to 500/2 without one; at B */
	uint64_t lease_ms, next_ms, retry_ms;
};
enum gt_why { GT_GO, GT_LEASE_OVER, GT_CAPPED };

/* 500 MHz DDR 2, or the cap when that is lower. */
static struct gt_step
gt_home(uint32_t cap)
{
	const uint32_t l = MIN(gpu_perf_from_legacy(GT_HOME_PERF), cap);
	return (struct gt_step){ (uint8_t)l, (uint8_t)MIN(GT_HOME_DDR, (uint32_t)gpu_opps[l - 1].bw_max) };
}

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
	g->top = UINT32_MAX;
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
		return why;
	}
	g->top = MIN(g->top, cap);
	g->home |= g->top && g->at.level > g->top;
	*want = g->home && now >= g->retry_ms ? gt_home(g->top) : g->at;
	return why;
}

/*
 * Whether the vote for TO may go out now: asked right before each message, with nothing that waits in between. MAIL is the last write (a
 * count << 32 | the value), SEEN the last one taken. A no only means that gt_look is to be asked again.
 */
static bool
gt_may(const struct gt *g, struct gt_step to, uint64_t now, uint32_t cap, uint64_t mail, uint64_t seen)
{
	return to.level <= cap && (!g->run || (now - g->lease_ms < GT_LEASE_MS && (mail == seen || (uint32_t)mail == g->v)));
}

/*
 * The ring did not empty for a quiet vote: the value is dropped. Up to 500 MHz it stays where it is unless a cap is lower (gt_look);
 * above, 500/2 is tried every second.
 */
static void
gt_not_quiet(struct gt *g, uint64_t now)
{
	g->run = false;
	g->home = gpu_opps[g->at.level - 1].hz > GT_SAFE_HZ;
	g->retry_ms = now + 1000;
}
#endif
