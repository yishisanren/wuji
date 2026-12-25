/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Memory and registers for those who include no header of XNU. All of it is wired and starts as zeroes; physical addresses are of whole pages. */
#ifndef WUJI_MEMORY_H
#define WUJI_MEMORY_H
#include <stddef.h>
#include <stdint.h>
enum {WUJI_CONTIGUOUS = 1, WUJI_ALIGNED = 2 /* contiguous too, from a multiple of 2 MiB */, WUJI_KEPT = 4 /* never freed */, WUJI_NOW = 8 /* no wait for pages */};
#ifdef __cplusplus
extern "C" {
#endif
void *wuji_memory(size_t bytes, unsigned how);
void wuji_memory_free(void *memory, size_t bytes);
uint64_t wuji_memory_physical(const void *memory);               /* 0: nothing is there */
void wuji_memory_uncached(uint64_t physical, size_t bytes);      /* normal non-cacheable from here on, with nothing of it left in the caches */
void wuji_memory_clean(uint64_t physical, size_t bytes);         /* what the caches hold of it is in memory */
void *wuji_registers(uint64_t physical, size_t bytes);           /* Device-nGnRnE */
#ifdef __cplusplus
}
#endif
#endif
