// SPDX-License-Identifier: BSD-2-Clause-Patent
// The Wi-Fi module's log lines without hardware addresses: the digits of every aa:bb:cc:dd:ee:ff and of every run of 24 or more hex
// digits (AWDL's election TLVs, which carry addresses) become x. The lines go to the console, the disk log and a ring.
#pragma once
#include <stddef.h>

static inline bool wuji_log_hex(char c) {return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');}

// Copies in to out (size bytes, always terminated), cut to fit. An address across the cut is masked too: it is recognised in in.
static inline void wuji_log_scrub(const char *in, char *out, size_t size) {
    size_t n = 0;
    while (*in) {
        unsigned take = 0, mac = 0;
        while (wuji_log_hex(in[take])) ++take;
        while (mac < 17 && (mac % 3 == 2 ? in[mac] == ':' : wuji_log_hex(in[mac]))) ++mac;
        const bool address = mac == 17 && !wuji_log_hex(in[17]), mask = address || take >= 24;
        if (address) take = 17;
        if (!take) take = 1;
        for (; take; --take, ++in) {
            if (n + 1 >= size) {out[n] = 0; return;}
            out[n++] = mask && *in != ':' ? 'x' : *in;
        }
    }
    out[n] = 0;
}
