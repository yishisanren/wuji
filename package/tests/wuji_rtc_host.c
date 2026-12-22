// Host test of WujiRtc.c and WujiRtcCore.h: the channel search, the range a time must be in, the offset the console names, and the whole
// read against an arbiter that is memory (its status word always says done, so every read answers with what RDATA0 holds).
//   T=$(mktemp -d); mkdir $T/pexpert; echo 'int PE_parse_boot_argn(const char *, void *, int);' > $T/pexpert/pexpert.h
//   clang -std=gnu11 -Wall -Wextra -Werror -fsanitize=address,undefined -I$T -o $T/t package/tests/wuji_rtc_host.c && $T/t
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define WUJI_LOG_H
static char said[256];
static int lines;
#define WUJI_LOG(...) ((void)(lines++, snprintf(said, sizeof said, __VA_ARGS__)))
typedef unsigned long vm_offset_t, vm_size_t;
#define section(name) unused       /* Mach-O section names */
#include "../WujiRtc.c"

static uint32_t core[1024], map[RTC_APIDS], owner[RTC_APIDS], obs[1024];
static uint32_t boot_offset;
static int (*reader)(uint64_t *);
static void (*setter)(uint64_t);
volatile uint64_t armdt_platform_clock_floor;
void IODelay(unsigned microseconds) { (void)microseconds; }

vm_offset_t ml_io_map(vm_offset_t pa, vm_size_t size) {
    if (pa == RTC_CORE && size == sizeof core) return (vm_offset_t)core;
    if (pa == RTC_MAP && size == sizeof map) return (vm_offset_t)map;
    if (pa == RTC_OWNER && size == sizeof owner) return (vm_offset_t)owner;
    assert(pa == RTC_OBS && size == sizeof obs);     // the read-only observer, and never the write channels
    return (vm_offset_t)obs;
}
int PE_parse_boot_argn(const char *name, void *value, int size) {
    assert(!strcmp(name, "wuji-rtc-offset") && size == 4);
    if (boot_offset) memcpy(value, &boot_offset, 4);
    return boot_offset != 0;
}
void armdt_platform_clock_register(int (*r)(uint64_t *), void (*s)(uint64_t)) {reader = r; setter = s;}
static uint64_t calendar;
void clock_initialize_calendar(void) {if (reader(&calendar)) calendar = armdt_platform_clock_floor;}

int main(void) {
    const uint64_t built = 1797800000, tenYears = WUJI_RTC_MAX_AHEAD;
    uint64_t utc = 0;
    uint32_t offset = 0;

    // the range: the build date and ten years after it are the last good values
    assert(wuji_rtc_utc(0, (uint32_t)built, built, &utc) && utc == built);
    assert(!wuji_rtc_utc(0, (uint32_t)built - 1, built, &utc));
    assert(wuji_rtc_utc((uint32_t)tenYears, (uint32_t)built, built, &utc) && !wuji_rtc_utc((uint32_t)tenYears + 1, (uint32_t)built, built, &utc));
    assert(!wuji_rtc_utc(5000000, 0, built, &utc));                         // no offset known
    assert(!wuji_rtc_utc(100, (uint32_t)built, 0, &utc));                   // build date unreadable
    assert(!wuji_rtc_utc(UINT32_MAX, UINT32_MAX, built, &utc) && utc == 2ull * UINT32_MAX);      // no wrap
    // the offset
    assert(wuji_rtc_offset(built, 5000000, &offset) && offset == built - 5000000);
    assert(!wuji_rtc_offset(99, 100, &offset) && !wuji_rtc_offset(1ull << 33, 1, &offset));

    // the channel: 13-bit PPIDs, the first mapping unless a later one is ours
    owner[7] = 4; owner[9] = 4; owner[11] = 0;
    assert(wuji_rtc_apid(map, owner, RTC_APIDS, WUJI_RTC_PPID) == -1);
    map[5] = 0x1061; map[7] = 0x80000061; map[9] = 0x61;
    assert(wuji_rtc_apid(map, owner, RTC_APIDS, WUJI_RTC_PPID) == 7);
    map[11] = 0x61;
    assert(wuji_rtc_apid(map, owner, RTC_APIDS, WUJI_RTC_PPID) == 11 && wuji_rtc_apid(map, owner, 11, WUJI_RTC_PPID) == 7);
    map[11] = 0;

    // the whole read
    volatile uint32_t *ch = obs + 7 * BR_OBS_APID_STRIDE / 4;
    const uint32_t counter = 5000064 | 0x80;     // one word answers both registers: bit 7 is also "counting"
    boot_offset = (uint32_t)(built + 1000 - counter);
    armdt_platform_clock_floor = built;
    wuji_rtc_init();
    assert(calendar == built);                                              // no arbiter: the build date stays
    core[0] = 0x70000000; core[1] = RTC_APIDS;
    assert(reader(&utc) == -1 && !rtc_channel);                             // another arbiter: nothing read
    core[0] = 0x80000001;
    ch[BR_STATUS / 4] = BR_STATUS_DONE; ch[BR_RDATA0 / 4] = counter;
    assert(reader(&utc) == 0 && utc == built + 1000);
    wuji_rtc_init();
    assert(calendar == built + 1000);                                       // the calendar set at once, not only from the next request on
    assert(ch[BR_CMD / 4] == ((1u << 27) | (0x48u << 4) | 3u));             // EXT_READL, 0x48, four bytes
    ch[BR_RDATA0 / 4] = counter & ~0x80u;
    assert(reader(&utc) == -1);                                             // stopped
    ch[BR_RDATA0 / 4] = counter; ch[BR_STATUS / 4] = BR_STATUS_DONE | 2;
    assert(reader(&utc) == -1);                                             // the bus refused
    ch[BR_STATUS / 4] = BR_STATUS_DONE;
    // the hint: silent within 2 s, four times at most
    lines = 0;
    setter(built + 1002); setter(built + 998);
    assert(!lines);
    for (unsigned i = 0; i < 9; i++) setter(built + 1003);
    char want[40]; snprintf(want, sizeof want, "wuji-rtc-offset=%u\n", boot_offset + 3);
    assert(lines == 4 && strstr(said, want));
    puts("wuji_rtc_host: all passed");
    return 0;
}
