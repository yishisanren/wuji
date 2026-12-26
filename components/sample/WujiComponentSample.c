// SPDX-License-Identifier: BSD-2-Clause-Patent
// The smallest kernel component: wuji-prelink.py puts it into the boot collection as a kext of its own, and it prints one line.
// The pointers below are there to have something in each of the four segments.
#include "../WujiKext.h"
extern int printf(const char *format, ...);
extern const int version_major;

static int say(int count) { return printf("wuji-component: start %d on Darwin %d\n", count, version_major); }
static int starts;
static int (*volatile current)(int) = say;
static int (*const volatile fixed)(int) = say;
static kern_return_t start(kmod_info_t *info, void *data) { (void)info; (void)data; current(++starts); return current == fixed ? 0 : 5; }
static kern_return_t stop(kmod_info_t *info, void *data) { (void)info; (void)data; return 0; }
kmod_info_t kmod_info = {0, 1, -1U, "wuji.component.sample", "1.0", -1, 0, 0, 0, 0, start, stop};
