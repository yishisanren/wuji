/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji: the time at boot from the PMK8850's hardware clock, before any network. Read only: the one store is the observer channel's read
 * command, as ButtonProbe.cpp's; the PMIC's write channels ("chnls") are never mapped here. After Opd2515Rtc.cpp of
 * OPPO-Pad-Mini-macOS-Release, without its offset cell in the PMIC's scratch memory (sdam@7100 0xbc), which it writes itself.
 *
 * The counter's distance to UTC is the boot-arg wuji-rtc-offset (seconds since 1970 when the counter was 0; BootWatchdogPolicy.c can carry
 * it). Each time the system sets the clock from the network and the offset is off by more than 2 s, the console says what it should be.
 * Without it, or after the battery has been flat, the time is out of range and ArmDTPlatform starts from the kernel's build date.
 *
 * Registers (arbiter version 8, wuji.dts arbiter@c400000): the four windows ButtonProbe.cpp reads from every boot, in the always-on domain.
 */
#include <stdint.h>
#include <stdbool.h>
#include <pexpert/pexpert.h>
#include "WujiLog.h"
#include "WujiRtcCore.h"
#include "BootResetCore.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern void armdt_platform_clock_register(int (*read)(uint64_t *seconds), void (*set)(uint64_t seconds));      /* ArmDTPlatform.cpp */
extern volatile uint64_t armdt_platform_clock_floor;
extern void clock_initialize_calendar(void);
void wuji_rtc_init(void);

#define RTC_CORE   0x0c400000ull
#define RTC_MAP    0x0c403000ull
#define RTC_OWNER  0x0c42a000ull
#define RTC_OBS    0x0c4c0000ull
#define RTC_APIDS  2048u

static const char kOffset[] __attribute__((section("__DATA_CONST,__const"))) = "wuji-rtc-offset";
static volatile uint32_t *rtc_channel;
static uint32_t rtc_offset, rtc_said, rtc_busy;

static int
rtc_reg(uint8_t reg, uint8_t bytes, uint32_t *value)
{
	int err = 1;
	for (unsigned n = 0; err && n < 3; n++) {       /* the bus fails one now and then (ButtonProbe.cpp, wuji_spmi_read8) */
		rtc_channel[BR_CMD / 4] = br_cmd(BR_OP_EXT_READL, reg, (uint8_t)(bytes - 1));
		err = br_wait(rtc_channel);
	}
	*value = err ? 0 : rtc_channel[BR_RDATA0 / 4];
	return err;
}

static int
rtc_map(void)
{
	volatile uint32_t *core = (volatile uint32_t *)ml_io_map(RTC_CORE, 0x1000);
	volatile uint32_t *map = (volatile uint32_t *)ml_io_map(RTC_MAP, 4 * RTC_APIDS);
	volatile uint32_t *owner = (volatile uint32_t *)ml_io_map(RTC_OWNER, 4 * RTC_APIDS);
	if (!core || !map || !owner) {
		return -1;
	}
	const uint32_t version = core[0], count = core[BR_FEATURES / 4] & 0x1fffu;
	if (version < BR_VERSION_V8_MIN || !count || count > RTC_APIDS) {
		return -2;
	}
	const int apid = wuji_rtc_apid(map, owner, count, WUJI_RTC_PPID);
	if (apid < 0) {
		return -3;
	}
	const uint64_t pa = RTC_OBS + (uint64_t)BR_OBS_APID_STRIDE * (uint32_t)apid;
	const vm_offset_t page = ml_io_map(pa & ~0xfffull, 0x1000);
	if (!page) {
		return -1;
	}
	rtc_channel = (volatile uint32_t *)(page + (pa & 0xfff));
	return 0;
}

static int
rtc_counter(uint32_t *seconds)
{
	int err = rtc_channel ? 0 : rtc_map();
	uint32_t ctrl = 0, again = 0;
	if (err || (err = rtc_reg(WUJI_RTC_CTRL, 1, &ctrl))) {
		return err;
	}
	if (!(ctrl & 0x80)) {
		return -4;
	}
	/* Four bytes in one command are no snapshot: two readings a second apart at most. */
	for (unsigned i = 0; i < 4; i++) {
		if ((err = rtc_reg(WUJI_RTC_READ, 4, &again)) || (err = rtc_reg(WUJI_RTC_READ, 4, seconds))) {
			return err;
		}
		if (*seconds - again <= 1) {
			return 0;
		}
	}
	return -5;
}

/* From clock_initialize_calendar, before any process. */
static int
rtc_read(uint64_t *seconds)
{
	uint32_t counter = 0;
	const int err = rtc_counter(&counter);
	const bool good = !err && wuji_rtc_utc(counter, rtc_offset, armdt_platform_clock_floor, seconds);
	WUJI_LOG("wuji rtc: counter %u (%d), offset %u: %s\n", counter, err, rtc_offset, good ? "used" : "not a time, build date used");
	return good ? 0 : -1;
}

/* The system's time was set. Nothing is written: only what the offset should have been, at most four times a boot. */
static void
rtc_set(uint64_t seconds)
{
	uint32_t counter = 0, offset = 0;
	if (__atomic_exchange_n(&rtc_busy, 1, __ATOMIC_ACQUIRE)) {
		return;
	}
	if (rtc_said < 4 && !rtc_counter(&counter) && wuji_rtc_offset(seconds, counter, &offset) &&
	    offset - rtc_offset + 2 > 4) {
		rtc_said++;
		WUJI_LOG("wuji rtc: time set to %llu at counter %u: wuji-rtc-offset=%u\n", (unsigned long long)seconds, counter, offset);
	}
	__atomic_store_n(&rtc_busy, 0, __ATOMIC_RELEASE);
}

/*
 * From native_legacy_display_probe: bsd_init has set the calendar by then (IOKitInitializeTime), from the build date, but started no process
 * yet. It is set once more, now with the counter. (Otherwise the first network time is a jump of hours, which the login session takes
 * for hours without a touch, and locks the screen.)
 */
void
wuji_rtc_init(void)
{
	PE_parse_boot_argn(kOffset, &rtc_offset, sizeof(rtc_offset));
	armdt_platform_clock_register(rtc_read, rtc_set);
	clock_initialize_calendar();
}
