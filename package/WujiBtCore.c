// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji Bluetooth: register-free helpers for WujiBt.cpp, built on the host for standalone verification.
// The SE5 root clock lives in Sm8850Platform/Sm8850GeniUart.c; H4 framing and controller setup run through QcaBluetooth.
#include "WujiBt.h"

// Compute the 12-bit GENI serial clock divider [1, 4095] for 16x or 32x UART oversampling, rejecting rates off by more than 1%.
int wuji_bt_clk_div(uint32_t source_hz, uint32_t baud, unsigned oversampling, uint32_t *div) {
    enum { kDivMin = 1u, kDivMax = 4095u };
    if (div == NULL || source_hz == 0u || baud == 0u) return -1;
    switch (oversampling) {
    case 16u:
    case 32u:
        break;
    default:
        return -1;
    }
    const uint64_t wanted_hz = (uint64_t)baud * (uint64_t)oversampling;
    uint64_t ratio = (uint64_t)source_hz / wanted_hz;
    const uint64_t rem = (uint64_t)source_hz % wanted_hz;
    if (rem >= wanted_hz - rem) ratio++;
    if (ratio < kDivMin || ratio > kDivMax) return -1;
    const uint64_t produced_hz = (uint64_t)source_hz / ratio;
    if (produced_hz * 100u < wanted_hz * 99u || produced_hz * 100u > wanted_hz * 101u) return -1;
    *div = (uint32_t)ratio;
    return 0;
}

// One 10-bit GENI FIFO packing entry: [9:5] bit offset in the 32-bit word, [4] 0=LSB-first, [3:1] width-1, [0] final entry.
static inline uint32_t geni_pack_entry(uint32_t start_bit, uint32_t bits, uint32_t stop_flag) {
    return (start_bit << 5) | ((bits - 1u) << 1) | stop_flag;
}

static inline uint32_t geni_pack_pair(uint32_t low_entry, uint32_t high_entry) {
    return low_entry | (high_entry << 10);
}

// Pack four 8-bit UART bytes per 32-bit GENI FIFO word, byte 0 at bits [7:0] through byte 3 at bits [31:24].
void wuji_bt_geni_packing(uint32_t *cfg0, uint32_t *cfg1) {
    *cfg0 = geni_pack_pair(geni_pack_entry(0u, 8u, 0u), geni_pack_entry(8u, 8u, 0u));
    *cfg1 = geni_pack_pair(geni_pack_entry(16u, 8u, 0u), geni_pack_entry(24u, 8u, 1u));
}

int wuji_bt_address(const uint8_t *seed, size_t length, uint8_t address[6]) {
    static const char domain[] __attribute__((section("__DATA_CONST,__const"))) = "unixnu-bluetooth";
    uint64_t hash = 0xcbf29ce484222325ull;
    for (unsigned i = 0; i < sizeof(domain) - 1; i++) hash = (hash ^ (uint8_t)domain[i]) * 0x100000001b3ull;
    int nonzero = 0;
    for (size_t i = 0; seed && i < length; i++) {nonzero |= seed[i] != 0; hash = (hash ^ seed[i]) * 0x100000001b3ull;}
    if (!nonzero) return -1;
    for (unsigned i = 0; i < 6; i++) address[i] = (uint8_t)(hash >> (i * 8));
    address[0] = (uint8_t)((address[0] & 0xfe) | 2);
    return 0;
}
