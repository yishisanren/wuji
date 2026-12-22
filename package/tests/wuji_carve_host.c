// Host test of WujiCarve.h: every byte, nothing outside, only aligned stores, a barrier per chunk.
//   T=$(mktemp -d); clang -std=gnu11 -Wall -Wextra -Werror -fsanitize=address,undefined -o $T/t package/tests/wuji_carve_host.c && $T/t
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
static unsigned barriers;
#define WUJI_CARVE_BARRIER() (void)barriers++
#include "../WujiCarve.h"

// The sanitizer's alignment check covers the stores: an unaligned one ends the run.
static void check(uint32_t lead, uint64_t bytes, uint64_t zero_to) {
    const uint64_t want = zero_to > bytes ? zero_to : bytes, whole = (want + 3) & ~3ull;
    uint8_t *raw = aligned_alloc(16, (lead + whole + 16 + 15) & ~15ull), *src = malloc(bytes + 1);
    memset(raw, 0xaa, lead + whole + 16);
    for (uint64_t i = 0; i < bytes; i++) src[i + 1] = (uint8_t)(i * 31 + (i >> 8) + 1);   // + 1: an unaligned source
    barriers = 0;
    wuji_carve_store(raw + lead, src + 1, bytes, zero_to);
    for (uint64_t i = 0; i < lead; i++) assert(raw[i] == 0xaa);
    for (uint64_t i = 0; i < whole; i++) assert(raw[lead + i] == (i < bytes ? src[i + 1] : 0));
    for (uint64_t i = lead + whole; i < lead + whole + 16; i++) assert(raw[i] == 0xaa);
    assert(barriers == whole / WUJI_CARVE_CHUNK + 1);
    free(raw);
    free(src);
}

int main(void) {
    const uint64_t c = WUJI_CARVE_CHUNK;
    for (uint32_t lead = 0; lead < 16; lead += 4)
        for (uint64_t bytes = 0; bytes < 40; bytes++)
            for (uint64_t zero = 0; zero < 48; zero += 4) check(lead, bytes, zero);
    const uint64_t edge[] = {c - 8, c - 4, c - 1, c, c + 1, c + 4, 2 * c - 1, 2 * c, 2 * c + 3};
    for (unsigned i = 0; i < sizeof edge / sizeof *edge; i++)
        for (uint32_t lead = 0; lead < 8; lead += 4) {
            check(lead, edge[i], 0);
            check(lead, edge[i], (edge[i] + 3) & ~3ull);
            check(lead, 5, (edge[i] + 3) & ~3ull);
            check(lead, edge[i], 3 * c);
        }
    puts("wuji_carve_host: all passed");
}
