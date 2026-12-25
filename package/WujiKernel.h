/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* What our components use of the kernel (components/exports.txt), for files that include no header of XNU. The values are its own. */
#ifndef WUJI_KERNEL_H
#define WUJI_KERNEL_H
#include <stddef.h>
#include <stdint.h>
enum {EPERM = 1, EIO = 5, ENOMEM = 12, EFAULT = 14, EBUSY = 16, ENODEV = 19, EINVAL = 22, EFBIG = 27, ENOSPC = 28, EAGAIN = 35, EMSGSIZE = 40, ENOTSUP = 45, ENETDOWN = 50,
    ENOBUFS = 55, ETIMEDOUT = 60, ECANCELED = 89, EILSEQ = 92, EPROTO = 100, EOPNOTSUPP = 102};
void IOLog(const char *format, ...) __attribute__((format(printf, 1, 2)));
void IODelay(unsigned microseconds);
void IOSleep(unsigned milliseconds);
int PE_parse_boot_argn(const char *name, void *value, int bytes);
void *memcpy(void *to, const void *from, size_t bytes);
void *memmove(void *to, const void *from, size_t bytes);
void *memset(void *at, int value, size_t bytes);
int memcmp(const void *a, const void *b, size_t bytes);
size_t strlen(const char *of);
int strcmp(const char *a, const char *b);
char *strchr(const char *in, int c);
char *strrchr(const char *in, int c);
int snprintf(char *to, size_t bytes, const char *format, ...) __attribute__((format(printf, 3, 4)));
int vsnprintf(char *to, size_t bytes, const char *format, __builtin_va_list values) __attribute__((format(printf, 3, 0)));
uint32_t crc32(uint32_t crc, const void *from, size_t bytes);
#define WUJI_LOG(format, ...) IOLog(format, ##__VA_ARGS__)
#define PAGE_MASK 16383
#define NSEC_PER_SEC 1000000000ull
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define __unused __attribute__((__unused__))
#endif
