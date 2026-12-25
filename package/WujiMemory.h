/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Memory and registers for those who include no header of XNU. The memory is wired, starts as zeroes and comes in whole pages. */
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
uint64_t wuji_memory_physical(const void *memory);               /* of this very byte; 0: nothing is there */
void wuji_memory_uncached(uint64_t physical, size_t bytes);      /* whole pages: normal non-cacheable from here on, with nothing left in the caches */
void wuji_memory_clean(uint64_t physical, size_t bytes);         /* what the caches hold of it is in memory */
void *wuji_registers(uint64_t physical, size_t bytes);           /* Device-nGnRnE; they need not begin or end with a page */
#ifdef __cplusplus
}
#endif
#endif
