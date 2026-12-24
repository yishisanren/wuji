/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* A driver's own loop stops at a place it chooses, for the whole machine's sleep (WujiSleep.cpp). The loop calls wuji_park_point where it
 * holds no lock and has no transfer under way; another thread asks, sleeps the machine, and lets it go.
 * want carries a new number each time: a loop that is just leaving the last stop cannot be taken for one that has reached the next. */
#ifndef WUJI_PARK_H
#define WUJI_PARK_H
#include <stdint.h>
#include <sys/errno.h>
#include <IOKit/IOLib.h>
struct wuji_park {volatile uint32_t alive, want, parked; uint32_t count;};

/* In the loop. before: what has to be done first, once each time. 1: it was stopped here and goes on. */
static inline int wuji_park_point(struct wuji_park *p, void (*before)(void))
{
    uint32_t want, was = 0;
    if (!__atomic_load_n(&p->alive, __ATOMIC_RELAXED)) __atomic_store_n(&p->alive, 1u, __ATOMIC_RELEASE);
    while ((want = __atomic_load_n(&p->want, __ATOMIC_ACQUIRE))) {
        if (p->parked != want) {before(); __atomic_store_n(&p->parked, want, __ATOMIC_RELEASE);}   /* for this want, not for one read before it */
        was = 1;
        IOSleep(10);
    }
    return (int)was;
}
/* One asker at a time. 0: stopped; ENXIO: no loop runs; ETIMEDOUT (it may still stop later: wuji_park_go either way). */
static inline int wuji_park_ask(struct wuji_park *p, uint32_t limit_ms)
{
    if (!__atomic_load_n(&p->alive, __ATOMIC_ACQUIRE)) return ENXIO;
    if (!++p->count) p->count = 1;
    __atomic_store_n(&p->want, p->count, __ATOMIC_RELEASE);
    uint64_t until;
    clock_interval_to_deadline(limit_ms, kMillisecondScale, &until);
    while (__atomic_load_n(&p->parked, __ATOMIC_ACQUIRE) != p->count) {
        if (mach_absolute_time() >= until) return ETIMEDOUT;
        IOSleep(5);
    }
    return 0;
}
static inline void wuji_park_go(struct wuji_park *p) {__atomic_store_n(&p->want, 0u, __ATOMIC_RELEASE);}
#endif
