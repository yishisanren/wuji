// SPDX-License-Identifier: BSD-2-Clause-Patent
// The Wi-Fi module's log lines without hardware addresses. The digits become x in: three or more bytes written aa:bb:cc (an address or its
// maker's prefix, and also a time), a run of 24 or more hex digits, and all of the value in "awdl: rx 05 0123..." (a received election TLV,
// which names its sender; at any length). The lines go to the console, the disk log and a ring.
#pragma once
#include <stddef.h>

static inline bool wuji_log_hex(char c) {return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');}

// Copies in to out (size bytes, always terminated), cut to fit. What is masked is recognised in in, so a cut leaves nothing.
static inline void wuji_log_scrub(const char *in, char *out, size_t size) {
    if (!size) return;
    size_t n = 0, tag = 0;
    for (const char *want = "awdl: rx "; want[tag] && in[tag] == want[tag];) ++tag;
    const char *value = tag == 9 && wuji_log_hex(in[9]) && wuji_log_hex(in[10]) && in[11] == ' ' ? in + 12 : nullptr;
    while (*in) {
        unsigned take = 0, bytes = 0;
        while (wuji_log_hex(in[take])) ++take;
        if (take == 2) {
            for (bytes = 1; in[bytes * 3 - 1] == ':' && wuji_log_hex(in[bytes * 3]) && wuji_log_hex(in[bytes * 3 + 1]) &&
                            !wuji_log_hex(in[bytes * 3 + 2]);) ++bytes;
        }
        const bool address = bytes >= 3, mask = address || take >= 24 || (value && in >= value);
        if (address) take = bytes * 3 - 1;
        if (!take) {if (n + 1 >= size) break; out[n++] = *in++; continue;}
        for (; take; --take, ++in) {
            if (n + 1 >= size) {out[n] = 0; return;}
            out[n++] = mask && *in != ':' ? 'x' : *in;
        }
    }
    out[n] = 0;
}
