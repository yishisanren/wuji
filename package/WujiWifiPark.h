// SPDX-License-Identifier: BSD-2-Clause-Patent
// kern.wuji_wifi_park (root): the machine stays awake and the WiFi thread leaves the chip in MHI M3, its bus master off, for N seconds: does the chip
// stay off the memory, and does it come back? Included by WujiWifiProbe.cpp, and by the host test with a played chip.
// It all runs between two steps of the stack. An error once the chip has been asked ends the Wi-Fi until the next boot (parkIsolate).
extern "C" {
int nw_wifi_park_mgmt(void);                           // these five: patches/Ath12kWifi/src-0004
int nw_wifi_park_busy(char *b, int n);
int nw_wifi_park(char *b, int n);
int nw_wifi_park_still(char *b, int n);
int nw_wifi_unpark(char *b, int n);
extern volatile uint32_t wuji_wifi_parked;             // WifiNet.cpp, with the next two
int sheng_wifi_net_power(void);
void sheng_wifi_net_park(int parked);
}
namespace {
struct Park {uint64_t sums[WUJI_WIFI_DMA_MIB_MAX << 4]; IOLock *lock; uint32_t run; char text[WUJI_WIFI_PARK_TEXT];} *gPark;   // from the first write on; a sum for each 64 KiB
volatile uint32_t gParkAsk;                            // the seconds; ~0: being written; 0 again once it is over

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
    __atomic_store_n(&wuji_wifi_parked, 2u, __ATOMIC_SEQ_CST);
    native_wifi_mhi[0] = (uint32_t)-31;
    unsigned first = 0;
    if (gPark) {
        (void)parkSums(&first); IOSleep(1000);
        const unsigned changed = parkSums(&first);
        parkNote(K("result FAILED at %s (%d): Wi-Fi off until the next boot, bus master %s, %u chunks written in the second after"), where, error,
                 open ? K("NOT KNOWN TO BE OFF") : K("off"), changed);
    }
    wuji_wifi_board_done(EIO);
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
// Nobody steps the stack meanwhile: only looks. The number of those that saw something new.
unsigned parkWatch(unsigned seconds) {
    const unsigned every = seconds < 10 ? 1000 : seconds > 300 ? 30000 : seconds * 100;
    unsigned looks = 0, odd = 0, first = 0;
    uint32_t link = 0, command = 0, msi = 0, f[10] = {};
    char rings[128] = {};
    const uint64_t start = pNow();
    (void)parkSums(&first);
    const uint64_t from = pNow(), end = from + seconds * 1000ull;
    for (uint64_t now = from; now < end; now = pNow()) {
        IOSleep(end - now < every ? (unsigned)(end - now) : every);
        const unsigned changed = parkSums(&first);
        link = gDbi[0x80 / 4]; command = wuji_wifi_board_command(); msi = gDbi[kMsiStatus0 / 4];
        (void)wuji_wifi_board_fault(f);
        ++looks;
        if ((changed || (command & 4) || msi || (f[2] & 0xc00001feu)) && ++odd <= 4)
            parkNote(K("+%llu ms: %u chunks written, the first at %#x; link %08x command %08x msi %08x fsr %08x"), pNow() - from, changed, first << 16,
                     link, command, msi, f[2]);
    }
    (void)nw_wifi_park_busy(rings, sizeof rings);
    parkNote(K("parked %llu ms, %u looks at %zu MiB (%llu ms each), %u saw something; link %08x command %08x msi %08x fsr %08x; %s"), pNow() - from, looks,
             gArena.bytes >> 20, from - start, odd, link, command, msi, f[2], rings);
    return odd;
}
// The radio as the user has it by now.
int parkRadio() {
    int on;
    do {on = sheng_wifi_net_power(); nw_wifi_power(on);} while (on != sheng_wifi_net_power());
    return on;
}
__attribute__((noinline)) void park(unsigned seconds, bool l1) {   // out of the loop of every other day
    char line[200] = {};
    const auto quiet = [] {return !nw_wifi_teardown_pending() && !nw_wifi_park_busy(nullptr, 0);};
    unsigned odd = 0;
    uint64_t from = pNow();
    parkNote(K("park #%u: %u s"), ++gPark->run, seconds);   // a script knows by the number that this is not the one before
    if (const int stays = l1 ? wuji_wifi_board_l1(0) : 0; stays && stays != ENOTSUP) {   // the health check has the rest
        parkNote(K("result refused: PCIe L1 stays on (%d)"), stays);
        return;
    }
    __atomic_store_n(&wuji_wifi_parked, 1u, __ATOMIC_SEQ_CST);   // no scan and no join from here on (WifiNet.cpp)
    // Both ways down forget the frames of the management that the firmware still has: they are waited for before.
    if (!parkUntil(5000, [] {return !nw_wifi_park_mgmt();})) {
        __atomic_store_n(&wuji_wifi_parked, 0u, __ATOMIC_SEQ_CST);
        if (!sheng_wifi_net_power()) {sheng_wifi_net_park(1); (void)parkRadio();}   // the switch was only noted meanwhile
        parkNote(K("result refused: busy, and the network was left alone"));
        return;
    }
    sheng_wifi_net_park(1);
    nw_wifi_power(0);
    const bool idle = parkUntil(5000, quiet);
    (void)nw_wifi_park_busy(line, sizeof line);
    parkNote(K("radio %s in %llu ms: %s"), idle ? K("off") : K("STILL BUSY"), pNow() - from, line);
    int error = idle ? wuji_wifi_board_recheck(0) : 0;
    if (error) parkIsolate(K("the check before"), error);
    int refused = idle ? 0 : -EBUSY;
    if (idle) {
        gHealthAt = ~0ull;                             // it would turn the bus master on again; the board is checked here instead
        refused = nw_wifi_park(line, sizeof line);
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
        odd = parkWatch(seconds);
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
    const int on = parkRadio();                        // from here on the switch works by itself again
    const bool there = parkUntil(10000, [] {
        nw_wifi_status now{}; nw_wifi_status_get(&now);
        return !nw_wifi_teardown_pending() && (now.state != NW_STA_OFF || !sheng_wifi_net_power());
    });
    sheng_wifi_net_park(0);
    parkNote(K("result %s; radio %s %llu ms after"), refused ? K("refused: busy") : odd ? K("back, but it was NOT QUIET") : K("ok"),
             !there ? K("DID NOT COME BACK") : on ? K("on") : K("off, as the user has it"), pNow() - from);
}
}  // namespace
extern "C" int wuji_wifi_park_command(const char *text) {
    unsigned seconds = 0, awdl = 0;
    for (; *text; ++text) if (*text < '0' || *text > '9' || (seconds = seconds * 10 + (unsigned)(*text - '0')) > 3600) return EINVAL;
    if (!seconds) return EINVAL;
    PE_parse_boot_argn(K("awdl"), &awdl, sizeof awdl);
    if (awdl) return ENOTSUP;                          // the monitor's ring is never empty then
    if (native_wifi_mhi[0] != 21 || nw_wifi_stats.stage < 4) return ENXIO;
    if (!sheng_wifi_net_power()) return ENETDOWN;
    uint32_t none = 0;
    if (!__atomic_compare_exchange_n(&gParkAsk, &none, ~0u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return EBUSY;
    Park *made = gPark;                                // only here, and one at a time
    if (!made && (made = static_cast<Park *>(IOMallocZeroData(sizeof(Park)))) && !(made->lock = IOLockAlloc())) {IOFreeData(made, sizeof(Park)); made = nullptr;}
    if (made) {IOLockLock(made->lock); made->text[0] = 0; IOLockUnlock(made->lock); __atomic_store_n(&gPark, made, __ATOMIC_RELEASE);}
    __atomic_store_n(&gParkAsk, made ? seconds : 0, __ATOMIC_RELEASE);
    sheng_wifi_wake();
    return made ? 0 : ENOMEM;
}
extern "C" size_t wuji_wifi_park_text(char *to, size_t size) {
    Park *const p = __atomic_load_n(&gPark, __ATOMIC_ACQUIRE);
    *to = 0;
    if (p) {IOLockLock(p->lock); strlcpy(to, p->text, size); IOLockUnlock(p->lock);}
    return strlen(to);
}
