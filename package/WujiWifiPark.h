// SPDX-License-Identifier: BSD-2-Clause-Patent
// kern.wuji_wifi_park (root): the machine stays awake and the WiFi thread leaves the chip in MHI M3, its bus master off, for N seconds: does the chip
// stay off the memory, and does it come back? Included by WujiWifiProbe.cpp, and by the host test with a played chip.
// It all runs between two steps of the stack. An error once the chip has been asked ends the Wi-Fi until the next boot (parkIsolate), and so does
// anything that has moved while it was put aside.
// The whole machine's sleep goes the same way (wuji_wifi_sleep below, WujiSleep.cpp's part "wifi"), until it lets go of the chip. Only the WiFi thread
// touches the hardware, and what it has taken it brings to an end: once the sleep has let go it turns back at its next step.
#include "WujiSleep.h"
extern "C" {
extern volatile uint32_t wuji_wifi_parked;             // WifiNet.cpp, with the next two
int sheng_wifi_net_power(void);
void sheng_wifi_net_park(int parked);
}
namespace {
struct nw_wifi_stats wifiCounts() {struct nw_wifi_stats s{}; wuji_wifi_counts(&s, nullptr); return s;}
struct Park {uint64_t sums[WUJI_WIFI_DMA_MIB_MAX << 4]; IOLock *lock; uint32_t run; char text[WUJI_WIFI_PARK_TEXT];} *gPark;   // from the first write on; a sum for each 64 KiB
constexpr uint32_t kParkSleep = ~0u - 1, kParkTaken = ~0u - 2;
volatile uint32_t gParkAsk;                            // one at a time: a test's seconds; the sleep's kParkSleep, kParkTaken once this thread has it; ~0: being written; 0 again once it is over
volatile uint32_t gParkLet;                            // the sleep wants the chip back, whatever has become of it: from then on until the next request
volatile uint32_t gParkStopped;                        // M3, bus master and interrupts off, the memory summed up
volatile uint32_t gParkOdd;                            // it did not stay as it was stopped, if only for a moment
volatile int32_t gParkEnd;                             // 0: not over; 1: back; -1: no Wi-Fi any more, but nothing to fear from it; -2: nobody knows what the chip does
uint64_t gParkLetAt;                                   // ms, written before gParkLet
constexpr uint32_t kParkBackMs = 15000;
bool parkLet() {return __atomic_load_n(&gParkLet, __ATOMIC_ACQUIRE) != 0;}
// What has become of it, said once. So long after the sleep has let go nobody knows, whatever comes then. 0: only that.
void parkOver(int32_t how) {
    int32_t none = 0;
    if (parkLet() && pNow() - gParkLetAt >= kParkBackMs) how = -2;
    (void)__atomic_compare_exchange_n(&gParkEnd, &none, how, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

void parkNote(const char *format, ...) {
    char line[320]; va_list ap; va_start(ap, format); vsnprintf(line, sizeof line, format, ap); va_end(ap);
    WUJI_LOG("wuji wifi: park: %s\n", line);
    strlcat(line, K("\n"), sizeof line);
    IOLockLock(gPark->lock); strlcat(gPark->text, line, sizeof gPark->text); IOLockUnlock(gPark->lock);   // a reader has whole lines
}
// How many of the window's 64 KiB are not what they were the last time, and the first of them. Any one changed word changes its sum.
unsigned parkSums(unsigned *first) {
    unsigned changed = 0;
    for (unsigned c = 0; c < gArena.bytes >> 16; ++c) {
        const uint64_t *w = reinterpret_cast<const uint64_t *>(gArena.va + ((size_t)c << 16));
        uint64_t sum = 0;
        for (unsigned i = 0; i < 65536 / 8; ++i) sum = (sum ^ w[i]) * 0x9e3779b97f4a7c15ull;
        if (sum != gPark->sums[c] && !changed++) *first = c;
        gPark->sums[c] = sum;
    }
    return changed;
}
void parkBarrier() {__asm__ volatile("dsb sy" ::: "memory");}
[[noreturn]] void parkIsolate(const char *where, int error) {
    const int open = wuji_wifi_board_isolate();
    gDbi[kMsiMask0 / 4] = 0xffffffffu; parkBarrier();
    if (wuji_awdl_pair()) sheng_wifi_awdl_park(AwdlIsolate);
    __atomic_store_n(&wuji_wifi_parked, 2u, __ATOMIC_SEQ_CST);
    native_wifi_mhi[0] = (uint32_t)-31;
    unsigned first = 0, changed = 1;
    if (gPark) {
        (void)parkSums(&first); IOSleep(1000);
        changed = parkSums(&first);
        parkNote(K("result FAILED at %s (%d): Wi-Fi off until the next boot, bus master %s, %u chunks written in the second after"), where, error,
                 open ? K("NOT KNOWN TO BE OFF") : K("off"), changed);
    }
    wuji_wifi_board_done(EIO);
    parkOver(open || changed ? -2 : -1);               // whoever waits is told now: gParkAsk stays taken
    for (;;) IOSleep(1000);
}
template <class Done> bool parkUntil(unsigned ms, Done done) {
    for (const uint64_t end = pNow() + ms;;) {
        (void)nw_wifi_step();
        if (done()) return true;
        if (pNow() >= end) return false;
        msiWait(1);
    }
}
// What was stopped still is, by what can be read without waking it: the link first, without which nothing else is asked, the bus masters, the interrupts
// and what msiIrq has taken of them, the memory's faults, and the chip's own word if its registers are there to be read. Any thread. Seen wrong once, it is not brought back.
struct ParkSeen {uint32_t link, command, msi, mask, fsr;};
bool parkStill(ParkSeen *s) {
    char line[200];
    uint32_t f[10] = {};
    s->command = wuji_wifi_board_command();
    s->link = gDbi[0x80 / 4]; s->mask = gDbi[kMsiMask0 / 4];
    s->msi = gDbi[kMsiStatus0 / 4] | __atomic_load_n(&gMsiPending, __ATOMIC_ACQUIRE);
    (void)wuji_wifi_board_fault(f); s->fsr = f[2];
    const bool still = !(s->command & 4) && !s->msi && !~s->mask && !(s->fsr & 0xc00001feu) && wuji_wifi_board_decodes() && !nw_wifi_park_still(line, sizeof line);
    if (!still) __atomic_store_n(&gParkOdd, 1u, __ATOMIC_RELEASE);
    return still;
}
// Nobody steps the stack meanwhile: only looks. The number of those that saw something new. 0 s: one look, when the sleep lets go.
unsigned parkWatch(unsigned seconds) {
    const unsigned every = seconds < 10 ? 1000 : seconds > 300 ? 30000 : seconds * 100;
    unsigned looks = 0, odd = 0, first = 0;
    ParkSeen s = {};
    char rings[128] = {};
    const uint64_t start = pNow();
    (void)parkSums(&first);
    const uint64_t from = pNow(), end = from + seconds * 1000ull;
    __atomic_store_n(&gParkStopped, 1u, __ATOMIC_RELEASE);
    for (uint64_t now = from; now < end || !looks; now = pNow()) {
        if (seconds) IOSleep(end - now < every ? (unsigned)(end - now) : every);
        else while (!parkLet()) IOSleep(10);
        const unsigned changed = parkSums(&first);
        ++looks;
        if ((!parkStill(&s) || changed) && ++odd <= 4)
            parkNote(K("+%llu ms: %u chunks written, the first at %#x; link %08x command %08x msi %08x mask %08x fsr %08x"), pNow() - from, changed, first << 16,
                     s.link, s.command, s.msi, s.mask, s.fsr);
    }
    (void)nw_wifi_park_busy(rings, sizeof rings);
    parkNote(K("parked %llu ms, %u looks at %zu MiB (%llu ms each), %u saw something; link %08x command %08x msi %08x fsr %08x; %s"), pNow() - from, looks,
             gArena.bytes >> 20, from - start, odd, s.link, s.command, s.msi, s.fsr, rings);
    return odd | __atomic_load_n(&gParkOdd, __ATOMIC_ACQUIRE);   // the sleep's own looks too
}
// The radio as the user has it by now: from here on the switch works by itself again. It returns once that is so.
void parkRadio(const char *how, uint64_t from) {
    int on;
    do {on = sheng_wifi_net_power(); nw_wifi_power(on);} while (on != sheng_wifi_net_power());
    if (!parkUntil(10000, [] {
        nw_wifi_status now{}; nw_wifi_status_get(&now);
        return !nw_wifi_teardown_pending() && (now.state != NW_STA_OFF || !sheng_wifi_net_power());
    })) parkIsolate(K("the radio"), ETIMEDOUT);
    sheng_wifi_net_park(0);
    if (wuji_awdl_pair()) sheng_wifi_awdl_park(AwdlThaw);
    parkNote(K("result %s; radio %s %llu ms after"), how, on ? K("on") : K("off, as the user has it"), pNow() - from);
}
// Out of the loop of every other day. It returns with the Wi-Fi as it was. 0 s: the machine's sleep.
__attribute__((noinline)) void park(unsigned seconds, bool l1) {
    char line[200] = {};
    const auto quiet = [] {return parkLet() || (!nw_wifi_teardown_pending() && !nw_wifi_park_busy(nullptr, 0));};
    uint64_t from = pNow();
    parkNote(K("park #%u: %u s"), ++gPark->run, seconds);   // a script knows by the number that this is not the one before
    if (const int stays = l1 ? wuji_wifi_board_l1(0) : 0; stays && stays != ENOTSUP) {   // the health check has the rest
        parkNote(K("result refused: PCIe L1 stays on (%d)"), stays);
        return;
    }
    __atomic_store_n(&wuji_wifi_parked, 1u, __ATOMIC_SEQ_CST);   // no scan and no join from here on (WifiNet.cpp)
    // Both ways down forget the frames of the management that the firmware still has: they are waited for before.
    // Which may take seconds: whether the machine is still to sleep is asked all the while, for that is what counts the bytes too, and last before the network goes.
    // Not at every step, for it takes several locks.
    bool off = false;
    uint64_t look = 0;
    const bool paired = wuji_awdl_pair();
    const bool ready = parkUntil(5000, [&] {
        const bool waits = nw_wifi_park_mgmt();
        if (!waits || pNow() >= look) {off = parkLet() || (!seconds && wuji_sleep_called_off()); look = pNow() + 50;}
        return off || !waits;
    }) && !off;
    if (!ready || (paired && sheng_wifi_awdl_park(AwdlFreeze))) {
        if (ready) parkNote(K("refused: awdl"));
        __atomic_store_n(&wuji_wifi_parked, 0u, __ATOMIC_SEQ_CST);
        nw_wifi_status now{}; nw_wifi_status_get(&now);
        if ((now.state != NW_STA_OFF) == (sheng_wifi_net_power() != 0)) {parkNote(K("result refused: busy, and the network was left alone")); return;}
        sheng_wifi_net_park(1);                        // the switch was only noted meanwhile
        parkRadio(K("refused: busy"), from);
        return;
    }
    sheng_wifi_net_park(1);
    nw_wifi_power(0);
    const bool idle = parkUntil(5000, quiet) && !parkLet();
    (void)nw_wifi_park_busy(line, sizeof line);
    parkNote(K("radio %s in %llu ms: %s"), idle ? K("off") : K("STILL BUSY"), pNow() - from, line);
    int error = idle ? wuji_wifi_board_recheck(0) : 0;
    if (error) parkIsolate(K("the check before"), error);
    int refused = idle ? 0 : -EBUSY;
    if (idle) {
        gHealthAt = ~0ull;                             // it would turn the bus master on again; the board is checked here instead
        refused = nw_wifi_park(line, sizeof line, paired);
        parkNote(K("stop %d: %s"), refused, line);
        if (refused && refused != -EBUSY) parkIsolate(K("the stop"), refused);
    }
    if (!refused) {
        const uint32_t low = gDbi[kMsiAddrLo / 4], high = gDbi[kMsiAddrHi / 4], enable = gDbi[kMsiEnable0 / 4], mask = gDbi[kMsiMask0 / 4];
        error = wuji_wifi_board_master(0);
        if (error) parkIsolate(K("bus master off"), error);
        gDbi[kMsiMask0 / 4] = 0xffffffffu; parkBarrier();
        IOSleep(2);                                    // msiIrq, if it was running on another core
        const uint32_t late = gDbi[kMsiStatus0 / 4] | __atomic_exchange_n(&gMsiPending, 0u, __ATOMIC_ACQ_REL);
        gDbi[kMsiStatus0 / 4] = late; parkBarrier();
        if (gDbi[kMsiStatus0 / 4]) parkIsolate(K("interrupts off"), EIO);
        parkNote(K("off in %llu ms, interrupts %08x dropped"), pNow() - from, late);
        if (paired && nw_wifi_park_busy(line, sizeof line)) { refused = -EBUSY; parkNote(K("not empty after master off: %s"), line); }
        else if (parkWatch(seconds)) parkIsolate(K("the watch"), EIO);
        from = pNow();
        error = wuji_wifi_board_recheck(1);
        if (!error && (gDbi[kMsiAddrLo / 4] != low || gDbi[kMsiAddrHi / 4] != high || gDbi[kMsiEnable0 / 4] != enable)) error = EIO;
        if (error) parkIsolate(K("the check after"), error);
        error = nw_wifi_park_still(line, sizeof line);   // a chip that started again meanwhile gets no way to the memory
        parkNote(K("as it was left %d: %s"), error, line);
        if (!error) error = wuji_wifi_board_master(1);
        if (error) parkIsolate(K("the look at the chip"), error);
        gDbi[kMsiMask0 / 4] = mask; parkBarrier();
        error = nw_wifi_unpark(line, sizeof line);     // it takes up what came without an interrupt
        parkNote(K("back %d: %s"), error, line);
        if (error) parkIsolate(K("the way back"), error);
    }
    gHealthAt = 0;
    __atomic_store_n(&wuji_wifi_parked, 0u, __ATOMIC_SEQ_CST);
    parkRadio(refused ? K("refused: busy") : K("ok"), from);
}
// The WiFi thread, between two steps: 0, or a request and then all of it.
bool parkIfAsked(bool l1) {
    uint32_t ask = __atomic_load_n(&gParkAsk, __ATOMIC_ACQUIRE);
    if (ask == kParkSleep) {
        if (!__atomic_compare_exchange_n(&gParkAsk, &ask, kParkTaken, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return false;   // it waits no longer
        ask = 0;
    } else if (ask - 1 >= 3600) return false;
    park(ask, l1);
    parkOver(1);
    __atomic_store_n(&gParkAsk, 0u, __ATOMIC_RELEASE);
    return true;
}
int parkRequest(uint32_t ask) {
    if (native_wifi_mhi[0] != 21 || wifiCounts().stage < 4) return ENXIO;
    uint32_t none = 0;
    if (!__atomic_compare_exchange_n(&gParkAsk, &none, ~0u, false, __ATOMIC_SEQ_CST, __ATOMIC_ACQUIRE)) return EBUSY;
    if (ask != kParkSleep && wuji_sleep_holds()) {__atomic_store_n(&gParkAsk, 0u, __ATOMIC_RELEASE); return EBUSY;}
    Park *made = gPark;                                // only here, and one at a time
    if (!made && (made = static_cast<Park *>(IOMallocZeroData(sizeof(Park)))) && !(made->lock = IOLockAlloc())) {IOFreeData(made, sizeof(Park)); made = nullptr;}
    if (made) {IOLockLock(made->lock); made->text[0] = 0; IOLockUnlock(made->lock); __atomic_store_n(&gPark, made, __ATOMIC_RELEASE);}
    gParkLet = 0; gParkStopped = 0; gParkOdd = 0; gParkEnd = 0;
    __atomic_store_n(&gParkAsk, made ? ask : 0, __ATOMIC_RELEASE);
    sheng_wifi_wake();
    return made ? 0 : ENOMEM;
}
}  // namespace
extern "C" int wuji_wifi_park_command(const char *text) {
    unsigned seconds = 0;
    for (; *text; ++text) if (*text < '0' || *text > '9' || (seconds = seconds * 10 + (unsigned)(*text - '0')) > 3600) return EINVAL;
    if (!seconds) return EINVAL;
    if (!wuji_awdl_pair()) { if (wuji_awdl_on()) return ENOTSUP; }
    else if (sheng_wifi_awdl_park(AwdlCheck)) { WUJI_LOG("wuji wifi: park: %u s refused: awdl\n", seconds); return EBUSY; }
    if (!sheng_wifi_net_power()) return ENETDOWN;
    return parkRequest(seconds);
}
extern "C" size_t wuji_wifi_park_text(char *to, size_t size) {
    Park *const p = __atomic_load_n(&gPark, __ATOMIC_ACQUIRE);
    *to = 0;
    if (p) {IOLockLock(p->lock); strlcpy(to, p->text, size); IOLockUnlock(p->lock);}
    return strlen(to);
}
// ---- the whole machine's sleep (WujiSleep.cpp, its worker and the last looks) ----
// 0 the chip is stopped; ENOTSUP no Wi-Fi on this image; EAGAIN nothing was touched; else it was, and wuji_wifi_wake() has to be called and
// wuji_wifi_woke() to answer: EBUSY it has gone back by itself, ETIMEDOUT it is still at it and turns back, EIO.
extern "C" int wuji_wifi_sleep(uint32_t limit) {
    if (!(wuji_wifi_board_flags() & WUJI_F_WIFI)) return ENOTSUP;
    const uint64_t end = pNow() + limit;
    if (parkRequest(kParkSleep)) return EAGAIN;
    for (; pNow() < end; IOSleep(5)) {
        if (__atomic_load_n(&gParkStopped, __ATOMIC_ACQUIRE)) return 0;
        if (const int32_t how = __atomic_load_n(&gParkEnd, __ATOMIC_ACQUIRE)) return how > 0 ? EBUSY : EIO;
    }
    uint32_t mine = kParkSleep;
    return __atomic_compare_exchange_n(&gParkAsk, &mine, 0u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) ? EAGAIN : ETIMEDOUT;
}
extern "C" void wuji_wifi_wake(void) {
    gParkLetAt = pNow();
    __atomic_store_n(&gParkLet, 1u, __ATOMIC_SEQ_CST);
}
extern "C" int wuji_wifi_woke(void) {parkOver(0); return __atomic_load_n(&gParkEnd, __ATOMIC_ACQUIRE);}
// Nothing to stop, or a chip that can be: not on its way up, not lost, and no test has it (this thread may have it for the sleep already).
extern "C" bool wuji_wifi_idle(void) {
    const uint32_t ask = __atomic_load_n(&gParkAsk, __ATOMIC_SEQ_CST);
    return !(wuji_wifi_board_flags() & WUJI_F_WIFI) || (native_wifi_mhi[0] == 21 && wifiCounts().stage >= 4 && (!ask || ask == kParkTaken));
}
// What wuji_wifi_sleep() stopped still is, and always was.
extern "C" bool wuji_wifi_still(void) {
    ParkSeen s;
    return !parkLet() && parkStill(&s) && !__atomic_load_n(&gParkOdd, __ATOMIC_ACQUIRE);
}
