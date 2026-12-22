/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji's hardware clock, the part without registers (host test: tests/wuji_rtc_host.c). The PMK8850's RTC counts seconds and nobody ever
 * sets it: Android's node rtc@6100 has neither allow-set-time nor an nvmem cell "offset" (Linux rtc-pm8xxx.c), so its time daemon keeps
 * the difference to UTC in a file. The difference stays the same for as long as the PMIC has power.
 */
#ifndef WUJI_RTC_CORE_H
#define WUJI_RTC_CORE_H
#include <stdint.h>
#include <stdbool.h>

#define WUJI_RTC_PPID      0x061u          /* SID 0, rtc@6100 */
#define WUJI_RTC_CTRL      0x46u           /* bit 7: counting (pmk8350_regs) */
#define WUJI_RTC_READ      0x48u           /* 32-bit little-endian seconds */
#define WUJI_RTC_MAX_AHEAD (3653ull * 86400)       /* ten years */

/* The channel of a peripheral in the version 8 arbiter's map, as ButtonProbe.cpp findApid: the first, or the one this EE owns. */
static inline int
wuji_rtc_apid(const volatile uint32_t *map, const volatile uint32_t *owner, uint32_t count, uint32_t ppid)
{
	int found = -1;
	for (uint32_t i = 0; i < count; i++) {
		const uint32_t m = map[i];
		if (m && (m & 0x1fffu) == ppid && (found < 0 || (owner[i] & 7u) == 0)) {
			found = (int)i;
		}
	}
	return found;
}

/* UTC from the counter; false (the caller keeps the build date) when it is before the kernel's build or ten years after it. */
static inline bool
wuji_rtc_utc(uint32_t counter, uint32_t offset, uint64_t built, uint64_t *utc)
{
	*utc = (uint64_t)counter + offset;
	return built && *utc >= built && *utc <= built + WUJI_RTC_MAX_AHEAD;
}

/* What wuji-rtc-offset should be, from a time the system was set to; false for a time the counter cannot have. */
static inline bool
wuji_rtc_offset(uint64_t utc, uint32_t counter, uint32_t *offset)
{
	if (utc < counter || utc - counter > UINT32_MAX) {
		return false;
	}
	*offset = (uint32_t)(utc - counter);
	return true;
}
#endif
