/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * WujiMdpClock.h. MDP_CLK_SRC of DISP_CC divides PLL0's 1011 MHz: by 3 as the boot loader left it, by 2.5 or by 2. More of it needs more voltage: mmcx.lvl is
 * voted to the top first, as the video decoder does (which level each step needs is not known), and withdrawn last. The withdrawal lowers nothing as long as
 * nobody else has a vote: what the boot loader voted cannot be read (Sm8850Rpmh.c).
 * Until somebody asks for more than 337 MHz nothing here is allocated, mapped, read or written.
 */
#include <sys/errno.h>
#include <mach/mach_time.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include "WujiLog.h"
#include "WujiMdpClock.h"
#include "Sm8850Platform/Sm8850Rpmh.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
bool wuji_dpout_busy(void);   /* WujiDp.cpp */

#define MDP_CC_PA    0x9ba2000u
#define MDP_CMD      0x8164u   /* bit 0: update, 1: root on whatever hangs on it, 4: written and not updated, 31: the root is off */
#define MDP_CFG      0x8168u   /* 12:8 of it the source, 1: PLL0; 4:0: twice the divider, less one */
#define MDP_BUSY     (1u << 31 | 1u << 4 | 1u)
#define MDP_ENDS_US  20000u    /* for an update, at most: the panel's transfers stand still, three frames */
#define MDP_WAIT_MS  1000u     /* for the standby's thread: it waits up to 0.5 s for one thing at a time, or 4 s for the external display itself */

struct mdp_clock {
	IOLock *lock;
	volatile uint32_t *cc;
	uint32_t want[MdpUsers];
	uint32_t ask;          /* MdpExternal's, while it waits for the standby's thread */
	uint32_t served;       /* the ask that answer is for */
	uint32_t khz;          /* read back last; stuck: at least */
	int answer, error;     /* to the one that waits; of the last change, 0 or an errno */
	bool voted, sure;      /* the voltage may be up; it is */
	bool open;             /* it was changed for the external display, and the panel's transfers have not been seen to go on since */
	bool stuck;            /* an update has not ended: nothing is changed any more until the next boot. Both clocks were enough for whoever had one */
};
static struct mdp_clock *mdp;

/* The kernel's __TEXT_EXEC is nearly full, and none of this is in a hurry. */
#pragma clang attribute push (__attribute__((minsize)), apply_to = function)

static struct mdp_clock *
mdp_get(void)
{
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (m) {
		return m;
	}
	struct mdp_clock *mine = (struct mdp_clock *)IOMallocZeroData(sizeof(*mine));
	if (!mine) {
		return NULL;
	}
	mine->khz = 337000u;
	mine->lock = IOLockAlloc();
	if (mine->lock && __atomic_compare_exchange_n(&mdp, &m, mine, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		return mine;
	}
	if (mine->lock) {
		IOLockFree(mine->lock);
	}
	IOFreeData(mine, sizeof(*mine));
	return m;
}

static uint32_t
mdp_rd(const struct mdp_clock *m, uint32_t at)
{
	const uint32_t v = m->cc[at / 4u];
	__asm__ volatile ("dsb ld" ::: "memory");
	return v;
}

static void
mdp_wr(const struct mdp_clock *m, uint32_t at, uint32_t v)
{
	m->cc[at / 4u] = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* The divider's field for the lowest step that is enough. */
static uint32_t
mdp_field(uint32_t khz)
{
	return khz <= 337000u ? 5u : khz <= 404400u ? 4u : 3u;
}

static uint32_t
mdp_khz(uint32_t field)
{
	return 2022000u / (field + 1u);
}

/* What is asked of it, with the one that waits. */
static uint32_t
mdp_need(const struct mdp_clock *m)
{
	uint32_t need = m->ask;
	for (unsigned u = 0; u < MdpUsers; u++) {
		need = m->want[u] > need ? m->want[u] : need;
	}
	return mdp_khz(mdp_field(need));
}

/* The field it runs at. 0: a change is still under way, or the root is off, or it is not one of ours from PLL0 at 1011 MHz, locked and let out. */
static uint32_t
mdp_now(const struct mdp_clock *m)
{
	const uint32_t cfg = mdp_rd(m, MDP_CFG), field = cfg & 0x1fu, mode = mdp_rd(m, 0);
	const bool good = !(mdp_rd(m, MDP_CMD) & MDP_BUSY) && (cfg & ~0x1fu) == 0x100100u && field >= 3u && field <= 5u && mode != ~0u && mode >> 31 && (mode & 5u) == 5u &&
	    (mdp_rd(m, 0x04) & 7u) == 1u && (mdp_rd(m, 0x10) & 0xffffu) == 52u && (mdp_rd(m, 0x14) & 0xffffu) == 0xa800u && (mdp_rd(m, 0x18) & 1u);
	return good ? field : 0u;
}

/* Caller holds m->lock, and the panel's transfers stand still. */
static int
mdp_change(struct mdp_clock *m)
{
	const uint32_t need = mdp_need(m), field = mdp_field(need);
	if (m->stuck) {
		return ETIMEDOUT;
	}
	if (!m->cc) {
		WUJI_LOG("wuji mdp: next: DISP_CC %#x: the MDP clock\n", MDP_CC_PA);
		m->cc = (volatile uint32_t *)ml_io_map(MDP_CC_PA, 0x9000);
		if (!m->cc) {
			return ENOMEM;
		}
	}
	const uint32_t was = mdp_now(m);
	if (!was) {
		WUJI_LOG("wuji mdp: the clock is not as expected (%08x %08x, PLL %08x): left alone\n", mdp_rd(m, MDP_CMD), mdp_rd(m, MDP_CFG), mdp_rd(m, 0));
		return mdp_rd(m, MDP_CMD) & 1u ? EBUSY : ENXIO;
	}
	m->khz = mdp_khz(was);
	if (field < 5u && !m->sure) {
		const int err = wuji_rpmh_vote(RpmhDisplay, "mmcx.lvl", UINT32_MAX);
		m->sure = !err;
		m->voted = m->voted || !err || err == ETIMEDOUT;
		if (err) {
			return err;
		}
	}
	if (field != was) {
		mdp_wr(m, MDP_CFG, 0x100100u | field);
		mdp_wr(m, MDP_CMD, mdp_rd(m, MDP_CMD) | 1u);
		unsigned us = 0;
		while ((mdp_rd(m, MDP_CMD) & 1u) && us < MDP_ENDS_US) {
			delay(10);      /* the reads take time, too */
			us += 10u;
		}
		const bool runs = (mdp_rd(m, MDP_CMD) & 1u) != 0u;      /* before the look at what it is: it may end between the two */
		const bool done = mdp_now(m) == field;
		m->stuck = runs && !done;
		WUJI_LOG("wuji mdp: %u -> %u kHz in %u us: %s\n", m->khz, need, us, done ? "done" : m->stuck ? "it does NOT end, the clock is left alone until the next boot" : "NOT done");
		if (!done) {            /* either of the two, now or, stuck, with the transfers going: no more than the lower one is there for sure, and the vote stays */
			m->khz = need < m->khz ? need : m->khz;
			return m->stuck ? ETIMEDOUT : EIO;
		}
		m->khz = need;
	}
	if (field == 5u && m->voted) {
		m->sure = false;
		m->voted = wuji_rpmh_vote(RpmhDisplay, "mmcx.lvl", 0) != 0;
	}
	return 0;
}

bool
wuji_mdp_due(void)
{
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (!m) {
		return false;
	}
	IOLockLock(m->lock);
	const bool more = m->ask != 0u, less = !m->error && mdp_need(m) < m->khz;
	IOLockUnlock(m->lock);
	return more || (less && !wuji_dpout_busy());
}

int
wuji_mdp_change(bool still)
{
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (!m) {
		return 0;
	}
	const bool busy = wuji_dpout_busy();
	IOLockLock(m->lock);
	/* The external display runs from it: it gets what it asks for itself, with its stream stopped, and nothing else is changed. */
	const uint32_t need = mdp_need(m);
	int err = 0;
	if (!still || (busy && !m->ask && need > m->khz)) {
		err = EAGAIN;
	} else if (m->ask || !busy) {
		err = m->error = mdp_change(m);
	}
	if (m->ask) {
		m->served = m->ask;
		m->answer = err;
		m->open = m->open || still;
	}
	IOLockUnlock(m->lock);
	return err;
}

void
wuji_mdp_told(bool going)
{
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (!m) {
		return;
	}
	IOLockLock(m->lock);
	if (m->ask && m->ask == m->served) {   /* else it has given up, or asks for something else by now */
		if (!m->answer) {
			m->want[MdpExternal] = m->ask;
		}
		m->ask = 0;
	}
	m->served = 0;
	m->open = m->open && !going;
	IOLockUnlock(m->lock);
}

int
wuji_mdp_clock(enum wuji_mdp_user who, uint32_t kHz)
{
	if ((unsigned)who >= MdpUsers) {
		return EINVAL;
	}
	if (kHz > 505500u) {
		return ERANGE;
	}
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (!m && kHz <= 337000u) {
		return 0;
	}
	if (!m && !(m = mdp_get())) {
		return ENOMEM;
	}
	IOLockLock(m->lock);
	const uint32_t was = m->want[who];
	const bool more = mdp_khz(mdp_field(kHz)) > m->khz || (kHz > 337000u && (!m->sure || m->error || m->open));
	if (who == MdpExternal && more && m->stuck) {
		IOLockUnlock(m->lock);
		return ETIMEDOUT;          /* nothing to stop the panel for */
	}
	if (who == MdpPanel || !more) {
		m->want[who] = kHz;
	} else {
		m->ask = kHz;
	}
	IOLockUnlock(m->lock);
	if (who == MdpPanel) {
		const int err = wuji_mdp_change(true);
		if (err && more) {
			IOLockLock(m->lock);
			m->want[who] = was;
			IOLockUnlock(m->lock);
		}
		return more ? err : 0;
	}
	if (!more) {
		return 0;                  /* less: the standby's thread sees to it (wuji_mdp_due) */
	}
	wuji_display_look();
	int err = EAGAIN;
	for (unsigned ms = 0; ; ms += 2u) {
		IOLockLock(m->lock);
		const bool over = ms >= MDP_WAIT_MS, done = !m->ask;
		err = done ? m->answer : EAGAIN;
		if (over) {
			m->ask = 0;
		}
		IOLockUnlock(m->lock);
		if (done || over) {
			return err;
		}
		IOSleep(2);
	}
}

uint32_t
wuji_mdp_state(void)
{
	struct mdp_clock *m = __atomic_load_n(&mdp, __ATOMIC_ACQUIRE);
	if (!m) {
		return 0;
	}
	IOLockLock(m->lock);
	const uint32_t s = m->khz / 1000u | (uint32_t)m->voted << 16 | ((uint32_t)m->error & 0xffu) << 24;
	IOLockUnlock(m->lock);
	return s;
}
#pragma clang attribute pop
