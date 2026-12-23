// Host test: a change of Apple80211's power save (WifiNet.cpp, the caller's thread) while the WiFi thread allocates and frees packet buffers. Real are the
// block table of the DMA window and the loop's line (WujiWifiProbe.cpp), the ioctl's case (WifiNet.cpp) and the component's nw_net.c.
//   C=<prepared Ath12kWifi>; T=$(mktemp -d); S="-fsanitize=thread -g -O1"; I="-I$C/shim/include -I$C/include -I$C/out/pinned -I$C/out/cfg80211 -I$C/src"
//   sed -n '/^constexpr unsigned kArenaBlocks/,/^uint64_t pNowNs/p' package/WujiWifiProbe.cpp | sed '$d' > $T/arena.inc
//   sed -n '/^    case kPowerSave: {/,/^    }$/p' package/WifiNet.cpp > $T/ioctl.inc; grep '^ .*nw_wifi_buffer_pool_trim();' package/WujiWifiProbe.cpp > $T/loop.inc
//   for f in src/nw_net.c shim/src/lx_rt.c deps/linux/lib/rbtree.c; do clang $S -std=gnu11 -w -ffunction-sections -D_POSIX_C_SOURCE=200809L \
//     -include asm-generic/errno.h -include lx_pci.h -DCONFIG_CFG80211=1 -DCONFIG_MAC80211=1 $I -c $C/$f -o $T/$(basename $f).o; done
//   clang++ $S -std=gnu++20 -I$T -I$C/include package/tests/wuji_wifi_arena_host.cpp $T/*.o -no-pie -Wl,--gc-sections -Wl,--unresolved-symbols=ignore-all \
//     -o $T/t && $T/t
#include <errno.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include "nw_abi.h"
#define K(s) s
#define IOMallocData malloc
struct wuji_wifi_arena {uint8_t *va; uint64_t iova; size_t bytes;};
struct sk_buff;
extern "C" {
struct sk_buff *alloc_skb(unsigned, unsigned); void kfree_skb(struct sk_buff *); void nw_wifi_buffer_pool_configure(size_t);
extern const struct lx_platform *lx_plat;
volatile uint32_t wuji_wifi_trim, wakes;
void sheng_wifi_wake(void) {__atomic_fetch_add(&wakes, 1u, __ATOMIC_RELEASE);}
}
namespace {
#include "arena.inc"
void pLog(int, const char *line) {puts(line);}
void log(int, const char *, ...) {}
struct apple80211req {uint32_t req_len, req_val; const void *req_data;};
int copy_in(const apple80211req &rq, void *to, size_t n) {memcpy(to, rq.req_data, n); return 0;}
volatile uint32_t gPowerSaveMode;
enum {kPowerSave = 5};
int apple80211(int type, const apple80211req &rq) {
    switch (type) {
#include "ioctl.inc"
    }
    return EOPNOTSUPP;
}
// The table covers the window without a gap or an overlap, no two free blocks touch, and `used` is the sum.
bool sound(unsigned *live) {
    uint64_t at = 4096, used = 4096; bool free = false; *live = 0;
    for (unsigned i = 0; i < gArena.count; ++i) {
        const Arena::Block &b = gArena.blocks[i];
        if (b.off != at || !b.size || (free && !b.used)) return false;
        at += b.size; free = !b.used; if (b.used) {used += b.size; ++*live;}
    }
    return at == gArena.bytes && used == gArena.used;
}
bool gDone;
void *daemon(void *) {   // airportd: off, on, off ...
    for (uint32_t n = 0; !__atomic_load_n(&gDone, __ATOMIC_ACQUIRE); ++n) {
        const uint32_t v[2] = {1, n & 1}; const apple80211req rq{sizeof v, 0, v};
        if (apple80211(kPowerSave, rq)) abort();
        nanosleep((const timespec[]) {{0, 20000}}, nullptr);
    }
    return nullptr;
}
}
int main() {
    static lx_platform plat{};
    plat.log = pLog; plat.alloc = malloc; plat.free = free;
    plat.dma_alloc = [](size_t n, uint64_t *bus) {return arenaAlloc(n, bus);}; plat.dma_free = [](size_t, void *p, uint64_t) {arenaFree(p);};
    lx_plat = &plat;
    constexpr size_t kBytes = 16u << 20; constexpr unsigned kHeld = 512;
    static sk_buff *held[kHeld]; unsigned live = 0, trims = 0, seed = 1;
    if (!arenaInit({static_cast<uint8_t *>(aligned_alloc(4096, kBytes)), 0x40000000, kBytes})) return 2;
    nw_wifi_buffer_pool_configure(4u << 20);
    pthread_t other; pthread_create(&other, nullptr, daemon, nullptr);
    for (unsigned n = 0; n < 200000; ++n) {
        const uint32_t before = __atomic_load_n(&wuji_wifi_trim, __ATOMIC_ACQUIRE);
#include "loop.inc"
        trims += before && !__atomic_load_n(&wuji_wifi_trim, __ATOMIC_ACQUIRE);
        sk_buff *&s = held[(seed = seed * 1103515245u + 12345u) >> 16 & (kHeld - 1)];
        if (s) {kfree_skb(s); s = nullptr;} else if (!(s = alloc_skb(200u << (seed >> 28 & 3), 0))) {puts("FAIL: the window is full"); return 1;}
    }
    __atomic_store_n(&gDone, true, __ATOMIC_RELEASE); pthread_join(other, nullptr);
    for (sk_buff *&s : held) {kfree_skb(s); s = nullptr;}
    if (!sound(&live) || !trims || !wakes) {printf("FAIL: table sound %d, trims %u, wakes %u\n", sound(&live), trims, wakes); return 1;}
    nw_wifi_buffer_pool_configure(0);
    if (!sound(&live) || live) {printf("FAIL: %u blocks never came back\n", live); return 1;}
    printf("ok: %u requests, %u trims by the loop, the table is sound\n", wakes, trims);
}
