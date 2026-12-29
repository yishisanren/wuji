// Shared fake kernel header for WujiDeep.cpp in the joint WujiSleep + WujiDeep host test.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#ifndef WUJI_JOINT_HAVE_ERRNO
#undef EPERM
#undef ENOENT
#undef EIO
#undef ENXIO
#undef EBUSY
#undef ENODEV
#undef EINVAL
#undef ENOSPC
#undef ENOTSUP
#undef ETIMEDOUT
#undef ECANCELED
#define ENXIO 6
enum {
    EPERM = 1, ENOENT = 2, EIO = 5, EBUSY = 16, ENODEV = 19, EINVAL = 22,
    ENOSPC = 28, ENOTSUP = 45, ETIMEDOUT = 60, ECANCELED = 89
};
#endif

#ifdef __cplusplus
extern "C" {
#endif
void IOLog(const char *format, ...) __attribute__((format(printf, 1, 2)));
void IOSleep(unsigned milliseconds);
void IODelay(unsigned microseconds);
int PE_parse_boot_argn(const char *name, void *value, int bytes);
#define WUJI_LOG(format, ...) IOLog(format, ##__VA_ARGS__)
#ifdef __cplusplus
}
uint32_t rd(volatile uint32_t *at);
void wr(volatile uint32_t *at, uint32_t v);
uint64_t counter(), rings();
void waitOn();
#endif
