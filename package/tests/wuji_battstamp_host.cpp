// Host test of native_battery_at: WujiBattery.cpp's resetCodec, stamp and dspState, cut out by wuji_gputest_host.sh, with the real codec.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <type_traits>
#include "ShengBattmgr.h"
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
static volatile uint64_t native_battery_at;
static uint64_t clock_now = 1000;
static uint64_t mach_absolute_time() { return clock_now; }
struct WujiBattery {
    struct { void interruptOccurred(void *, void *, int) {} } *inbox = nullptr;
    volatile uint32_t channelUp = 0, channelChanged = 0, channelLost = 0;
    ShengBattmgr bm;
    uint32_t sdpLimit = 0;
    uint8_t qtiIds = 1;
#include "battery.inc"
};
// One refresh cycle; the property SKIP is not answered (~0u: all of them are, 0xfffe: none is).
static void cycle(WujiBattery &b, uint32_t skip) {
    uint8_t out[SHENG_BATTMGR_REQUEST_BYTES];
    const uint32_t before = b.bm.cycles_done;
    sheng_battmgr_refresh(&b.bm, 0);
    while (sheng_battmgr_next(&b.bm, out)) {
        uint32_t w[6];
        memcpy(w, out, 24);
        const bool battery = w[2] == SHENG_BATTMGR_OP_BATTERY_GET;
        if (skip == 0xfffe || (battery && w[4] == skip)) { sheng_battmgr_timeout(&b.bm); continue; }
        const uint32_t answer[6] = {w[0], w[1], w[2], w[4], battery && w[4] == 12 ? 3570u : 8300u, 0};
        sheng_battmgr_receive(&b.bm, reinterpret_cast<const uint8_t *>(answer), 24);
    }
    CHECK(b.bm.cycles_done == before + 1);
    ShengBatterySnapshot s;
    sheng_battmgr_snapshot(&b.bm, &s);
    WujiBattery::stamp(s);
}
int main() {
    static WujiBattery b;
    static decltype(*b.inbox) none = *new std::remove_reference<decltype(*b.inbox)>::type;
    b.inbox = &none;
    b.resetCodec();
    CHECK(native_battery_at == 0);
    cycle(b, ~0u); CHECK(native_battery_at == 1000);
    clock_now = 2000; cycle(b, 0xfffe); CHECK(native_battery_at == 1000);      // the firmware hangs: cycles still end, with the old values
    clock_now = 3000; cycle(b, ~0u); CHECK(native_battery_at == 3000);
    clock_now = 4000; cycle(b, 12); CHECK(native_battery_at == 3000);          // no temperature
    clock_now = 5000; cycle(b, ~0u); CHECK(native_battery_at == 5000);
    WujiBattery::dspState(&b, 1); CHECK(native_battery_at == 5000);
    WujiBattery::dspState(&b, 0); CHECK(native_battery_at == 0);               // at once, before the work loop runs
    clock_now = 6000; cycle(b, ~0u); b.resetCodec(); CHECK(native_battery_at == 0);
    puts("wuji_battstamp_host: all passed");
}
