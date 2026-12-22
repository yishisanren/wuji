/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* One timed sleep of the whole machine (kern.wuji_sleep, boot-arg wuji-sleep=1): the rules, without the kernel. WujiSleep.cpp holds its
 * lock around every wsl_ call but the wsl_feed_ ones, which run on the boot core with interrupts off while no other core runs.
 *
 * A round:  Queued -> Quieting -> Quiet -> Entering -> Asleep -> Waking -> Restoring -> Awake -> (ok) Done
 * Given up: Queued, Quieting or Quiet -> Restoring -> Cancelled;  Entering -> Waking -> Restoring -> Cancelled
 * Only WujiSleep's worker leaves Queued, Quieting, Quiet for Restoring; everyone else raises abort, so stopping and starting the drivers
 * can never overlap. */
#ifndef WUJI_SLEEP_CORE_H
#define WUJI_SLEEP_CORE_H
#include <stdint.h>
#include <sys/errno.h>

enum wsl_stage {WslIdle, WslQueued, WslQuieting, WslQuiet, WslEntering, WslAsleep, WslWaking, WslRestoring, WslAwake, WslDone, WslCancelled,
                WslStages};
enum wsl_turn {WslNothing, WslStop, WslGiveUp, WslStart};

#define WSL_MIN_S 5u
#define WSL_MAX_S 7200u
#define WSL_ROUNDS 0x7fffu       /* the permit carries 15 bits of it (macos-0095) */
#define WSL_TICK_S 10u
#define WSL_QUEUE_MS 60000u      /* the display goes off and the programs answer before the drivers are asked */
#define WSL_QUIET_MS 60000u      /* the last looks before the drop */
#define WSL_GUARD_S 180u         /* on top of the sleep: queueing, stopping, starting, and the computer's answer */
#define WSL_GUARD_ENTER_S 130u   /* on top of the sleep, once the cores stop */
#define WSL_GUARD_AWAKE_S 120u   /* from the end of the wait to the computer's answer */
#define WSL_LATE_S 5u            /* a wait this much over its length gets no more pings */

struct wsl {
    uint32_t stage, round, seconds;
    uint32_t started;            /* the worker has taken this stage's work */
    int32_t abort, result;       /* 0 or an errno: asked to give up; why it was given up */
    uint64_t since;              /* ms, when the stage began */
};

static inline void wsl_go(struct wsl *w, uint32_t stage, uint64_t now) {w->stage = stage; w->started = 0; w->since = now;}

/* ---- kern.wuji_sleep's words: "N" sleeps, "ok N" confirms. Returns 1 or 2, 0 for anything else. ---- */
static inline int wsl_parse(const char *t, uint32_t *value)
{
    int what = 1;
    uint32_t v = 0, digits = 0;
    if (t[0] == 'o' && t[1] == 'k' && t[2] == ' ') {what = 2; t += 3;}
    for (; *t >= '0' && *t <= '9'; ++t) {
        if (++digits > 5) return 0;
        v = v * 10 + (uint32_t)(*t - '0');
    }
    if (*t == '\n') ++t;
    if (*t || !digits || (what == 1 ? v < WSL_MIN_S || v > WSL_MAX_S : !v || v > WSL_ROUNDS)) return 0;
    *value = v;
    return what;
}

static inline int wsl_free(const struct wsl *w) {return w->stage == WslIdle || w->stage == WslDone || w->stage == WslCancelled;}

static inline int wsl_begin(struct wsl *w, uint32_t seconds, uint64_t now)
{
    if (!wsl_free(w)) return EBUSY;
    w->round = w->round >= WSL_ROUNDS ? 1 : w->round + 1;
    w->seconds = seconds;
    w->abort = w->result = 0;
    wsl_go(w, WslQueued, now);
    return 0;
}
/* The power manager did not take the request. */
static inline void wsl_refused(struct wsl *w, int error, uint64_t now) {w->result = error; wsl_go(w, WslCancelled, now);}

/* The system is about to sleep. 1: the drivers have to stop, the answer waits for wsl_stopped. */
static inline int wsl_will_sleep(struct wsl *w, uint64_t now)
{
    if (w->stage != WslQueued || w->abort) return 0;
    wsl_go(w, WslQuieting, now);
    return 1;
}
/* All the drivers have stopped (0) or one did not. 0: go on; else the worker starts them again. */
static inline int wsl_stopped(struct wsl *w, int error, uint64_t now)
{
    if (!error) error = w->abort;
    if (error) {w->result = error; wsl_go(w, WslRestoring, now); w->started = 1;}
    else wsl_go(w, WslQuiet, now);
    return error;
}
/* Asked to give up, from any thread. */
static inline void wsl_give_up(struct wsl *w, uint32_t round, int error)
{
    if (round == w->round && w->stage >= WslQueued && w->stage <= WslQuiet && !w->abort) w->abort = error;
}
/* The last step before the cores stop, with the round the permit held (0: it was taken back). */
static inline int wsl_enter(struct wsl *w, uint32_t round, uint64_t now)
{
    if (!round || round != w->round || w->stage != WslQuiet || w->abort) {wsl_give_up(w, w->round, ECANCELED); return ECANCELED;}
    wsl_go(w, WslEntering, now);
    return 0;
}
static inline void wsl_entered(struct wsl *w, int error, uint64_t now) {if (error) w->result = error; else wsl_go(w, WslAsleep, now);}
static inline void wsl_woke(struct wsl *w, uint64_t now) {if (w->stage == WslEntering || w->stage == WslAsleep) wsl_go(w, WslWaking, now);}

/* What the worker does now. */
static inline enum wsl_turn wsl_turn(struct wsl *w, uint64_t now)
{
    if (w->stage == WslQueued || w->stage == WslQuiet) {
        if (!w->abort && now - w->since > (w->stage == WslQueued ? WSL_QUEUE_MS : WSL_QUIET_MS)) w->abort = ETIMEDOUT;
        if (!w->abort) return WslNothing;
        w->result = w->abort;
        wsl_go(w, WslRestoring, now);
        w->started = 1;
        return WslGiveUp;
    }
    if ((w->stage != WslQuieting && w->stage != WslWaking) || w->started) return WslNothing;
    if (w->stage == WslQuieting) {w->started = 1; return WslStop;}
    wsl_go(w, WslRestoring, now);
    w->started = 1;
    return WslStart;
}
static inline void wsl_restored(struct wsl *w, uint64_t now) {wsl_go(w, w->result ? WslCancelled : WslAwake, now);}

/* "ok N" from the computer. guard: seconds left of the reset; faults: the cores or the disk did not come back as they were. */
static inline int wsl_confirm(struct wsl *w, uint32_t round, uint32_t guard, uint32_t faults, uint64_t now)
{
    if (round != w->round) return ESRCH;
    if (w->stage == WslDone) return EALREADY;
    if (w->stage != WslAwake && w->stage != WslCancelled) return EAGAIN;
    if (faults) return EIO;
    if (!guard && w->stage == WslAwake) return ETIMEDOUT;
    if (w->stage == WslAwake) wsl_go(w, WslDone, now);
    return 0;
}

/* ---- the watchdog while nothing else runs ----
 * One ping as the wait begins, one as it ends, and between them one each 10 s: never more than the length allows, and none once the
 * counter is past the end. A timer that no longer fires, a counter that stands still or a wait that goes round and round all end in no
 * ping, and the hypervisor's watchdog resets the tablet 30 s after the last. */
struct wsl_feed {uint64_t from, until, last; uint32_t ticks_max, ticks, refused, begun, ended;};

static inline uint32_t wsl_ticks(uint32_t seconds) {return seconds ? (seconds + WSL_TICK_S - 1) / WSL_TICK_S - 1 : 0;}
static inline int wsl_feed_begin(struct wsl_feed *f, uint32_t seconds, uint64_t now, uint64_t hz)
{
    const int first = !f->begun;
    f->begun = 1;
    f->from = f->last = now;
    f->until = now + (uint64_t)(seconds + WSL_LATE_S) * hz;
    f->ticks_max = wsl_ticks(seconds);
    if (!first) f->refused++;
    return first;
}
/* A tick is worth a ping only if time has passed since the last one: at least half its distance. */
static inline int wsl_feed_tick(struct wsl_feed *f, uint64_t now, uint64_t hz)
{
    const int good = f->begun && !f->ended && f->ticks < f->ticks_max && now >= f->last + WSL_TICK_S * hz / 2 && now <= f->until;
    if (good) {f->ticks++; f->last = now;} else f->refused++;
    return good;
}
static inline int wsl_feed_end(struct wsl_feed *f, uint64_t now)
{
    const int good = f->begun && !f->ended && now > f->from && now <= f->until;
    f->ended = 1;
    if (!good) f->refused++;
    return good;
}
#endif
