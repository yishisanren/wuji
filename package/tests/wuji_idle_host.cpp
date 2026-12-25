// SPDX-License-Identifier: BSD-2-Clause-Patent
// See wuji_idle_host.sh. Virtual time in ns; each loop runs alone, and whatever comes to it comes from a script drawn from a seed.
#include <errno.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <functional>
#include <vector>
#define CHECK(x) do {if (!(x)) {printf("FAIL line %d at %.3f ms: %s\n", __LINE__, gNow / 1e6, #x); fflush(stdout); _Exit(1);}} while (0)
static uint64_t gNow, gEnd; static bool gDark, gTrace; static int32_t gIdle = 54; static jmp_buf gDone;
static uint32_t gSeed = 1; static uint32_t rnd(uint32_t n) {gSeed ^= gSeed << 13; gSeed ^= gSeed >> 17; gSeed ^= gSeed << 5; return gSeed % n;}
static bool wuji_dark(int32_t bit) {return gDark && (gIdle & bit);}
#define WUJI_LOG(...) ((void)0)
#define DC
typedef int wait_result_t, boolean_t; typedef const void *event_t;
enum {THREAD_UNINT, THREAD_AWAKENED = 0, THREAD_CONTINUE_NULL = 0, NSEC_PER_MSEC = 1000000};
constexpr uint64_t MS = 1000000;

// ---- the script: what happens at which time
struct Event {uint64_t at; std::function<void()> f;};
static std::vector<Event> gEvents; static size_t gNext;
static void at(uint64_t ms, std::function<void()> f) {gEvents.push_back({ms * MS + rnd(1000000), std::move(f)});}
static bool gWoken;                           // somebody woke whoever waits
static void advance(uint64_t to) {            // to there, or to where somebody wakes it
    while (gNext < gEvents.size() && gEvents[gNext].at <= to) {gNow = std::max(gNow, gEvents[gNext].at); gEvents[gNext++].f(); if (gWoken) return;}
    gNow = std::max(gNow, to);
}
static void play(uint64_t ms, void (*loop)()) {
    std::stable_sort(gEvents.begin(), gEvents.end(), [](auto &a, auto &b) {return a.at < b.at;});
    gNow = 0; gNext = 0; gWoken = false; gEnd = ms * MS; if (!setjmp(gDone)) loop(); gEvents.clear();
}

// ---- WujiBt.cpp's worker: a UART with 192 bytes, bluetoothd behind the transport
namespace bt {
struct qbt_info {int state, error; uint32_t baud;};
static struct Bt {bool powered; bool service; void *core; uint8_t tx[256]; uint32_t baud, rxTotal, refusedHost;} gBtState, *gBt = &gBtState;
static uint32_t gHardware = 1, gPowerRequest, TX_FIFO_STATUS; static int wuji_touch_stats[5]; enum {kTouchWaitS = 1};
static uint64_t gTxEnds; static uint32_t gTxLeft, gStats, gLooks; static bool gActive = true;
struct Bytes {uint64_t at; uint32_t n;}; static std::vector<Bytes> gComing; static size_t gCome;
static uint64_t gLate[2], gLateTx; static uint64_t gTxAsked;       // the longest wait of a byte: lit, dark
static std::vector<uint64_t> gLookAt;
static uint64_t nowNs() {return gNow;}
static bool PE_parse_boot_argn(const char *, void *, int) {return false;}
static void IOSleep(unsigned ms) {advance(gNow + ms * MS);}
static int powerOn() {gBt->powered = true; gBt->baud = 3200000; return 0;} static int powerOff() {gBt->powered = false; return 0;}
static void powerResult(bool, int) {} static void stats() {++gStats; if (gTrace) printf("stats %llu\n", (unsigned long long)gNow);}
static bool txDrained() {return gNow >= gTxEnds;} static uint32_t se(uint32_t) {return txDrained() ? 0 : (uint32_t)((gTxEnds - gNow) * gBt->baud / 40 / 1000000000ull);}
static void qPump(void *) {for (; gCome < gComing.size() && gComing[gCome].at <= gNow; gCome++) {
    uint64_t &late = gLate[gDark]; late = std::max(late, gNow - gComing[gCome].at); gBt->rxTotal += gComing[gCome].n; if (gTrace) printf("rx %u at %llu\n", gComing[gCome].n, (unsigned long long)gNow);}}
static bool qbt_transport_active() {return gActive;} static void qbt_set_service(void *, bool) {} static size_t qbt_transmit_capacity(void *) {return txDrained() ? 188 : 0;}
static uint32_t qbt_transport_tx_take(uint8_t *, uint32_t room) {const uint32_t n = std::min(room, gTxLeft); if (n) {if (gTrace) printf("tx %u at %llu\n", n, (unsigned long long)gNow); gLateTx = std::max(gLateTx, gNow - gTxAsked); gTxAsked = gNow; gTxLeft -= n; gTxEnds = gNow + n * 10000000000ull / gBt->baud;} return n;}
static uint32_t qbt_transmit(void *, const uint8_t *, uint32_t) {return 0;} static void qbt_step(void *) {} static uint64_t qbt_deadline(void *) {return UINT64_MAX;}
static void qbt_get_info(void *, qbt_info *i) {*i = {2, 0, 3200000};}
static void idle(uint64_t deadline) {
    ++gLooks; gLookAt.push_back(gNow); if (gTrace) printf("look %llu until %llu\n", (unsigned long long)gNow, (unsigned long long)deadline);
    if (!gWoken) advance(std::min(deadline, gEnd)); gWoken = false; gNow += 5000; if (gNow >= gEnd) longjmp(gDone, 1);
}
#include "bt.inc"
static void run() {worker(nullptr, 0);}
static void send(uint32_t n) {if (!gTxLeft) gTxAsked = gNow; gTxLeft += n; gWoken = true;}
static void receive(uint64_t ms, uint32_t n) {gComing.push_back({ms * MS + rnd(1000000), n});}
static unsigned looks(uint64_t from, uint64_t to) {return (unsigned)std::count_if(gLookAt.begin(), gLookAt.end(), [=](uint64_t t) {return t >= from * MS && t < to * MS;});}
static void fresh() {gBtState = {}; gBt->core = gBt; gTxEnds = gTxLeft = gStats = gLooks = 0; gCome = 0; gComing.clear(); gLookAt.clear(); gLate[0] = gLate[1] = gLateTx = 0; gActive = true;}
static void music(uint64_t from, uint64_t to) {for (uint64_t t = from; t < to; t += 20) {at(t, [] {send(660);}); receive(t + 3, 8);}}
static void ready() {std::stable_sort(gComing.begin(), gComing.end(), [](auto &a, auto &b) {return a.at < b.at;});}
#ifndef OLD
static void table() {
    // lit and quiet; dark at 5000; music from 10000 to 15000; a key every 700 ms or so from 20000 to 27000; light at 30000; dark at 31000 with the switch off at 33000 and on at 35000
    uint64_t late[2] = {0, 0}, lateTx = 0; unsigned cells[8] = {0};
    for (unsigned seed = 1; seed <= 200; seed++) {
        fresh(); gSeed = seed * 2654435761u | 1; gDark = false; gIdle = 54;
        at(5000, [] {gDark = true;}); music(10000, 15000); for (uint64_t t = 20000; t < 27000; t += 400 + rnd(600)) receive(t, 12), receive(t + 60 + rnd(90), 12);
        at(30000, [] {gDark = false;}); at(31000, [] {gDark = true;}); at(33000, [] {gIdle = 22;}); at(35000, [] {gIdle = 54;}); ready(); play(37000, run);
        const auto rate = [&](unsigned i, uint64_t from, uint64_t to, unsigned least, unsigned most) {const unsigned n = looks(from, to) * 1000 / (unsigned)(to - from); if (n < least || n > most) printf("seed %u: %u looks a second from %llu\n", seed, n, (unsigned long long)from); CHECK(n >= least && n <= most); cells[i] += looks(from, to);};
        rate(0, 2000, 5000, 900, 1100);       // lit
        rate(1, 5100, 10000, 60, 75);         // dark, quiet for more than 200 ms before it
        rate(2, 10100, 15000, 900, 2200);     // dark, in use: 1 ms, and what the bytes ask for
        rate(3, 15300, 20000, 60, 75);
        rate(4, 20000, 27000, 250, 700);      // a key now and then: 200 ms of 1 ms behind each
        rate(5, 30100, 31000, 900, 1100);     // lit again
        rate(6, 33100, 35000, 900, 1100);     // the switch off
        rate(7, 35300, 37000, 60, 75);
        late[0] = std::max(late[0], gLate[0]); late[1] = std::max(late[1], gLate[1]); lateTx = std::max(lateTx, gLateTx);
    }
    CHECK(late[0] <= 16 * MS && late[1] <= 15 * MS + 10000 && lateTx < 1 * MS);
    printf("ok  bluetooth: 200 seeds; looks: lit %u, dark and quiet %u, music %u, quiet again %u, keys %u, lit again %u, switch off %u, on %u; the longest wait of a byte %.1f ms dark, of one to send %.1f ms\n", cells[0], cells[1], cells[2], cells[3], cells[4], cells[5], cells[6], cells[7], (double)late[1] / 1e6, (double)lateTx / 1e6);
    // music in the dark as in the light: the same looks, but for the start
    uint32_t n[2]; for (int d : {0, 1}) {fresh(); gSeed = 7; gDark = d; gIdle = 54; music(0, 20000); ready(); play(20000, run); n[d] = gLooks;}
    CHECK(n[0] == n[1]); printf("ok  bluetooth: 20 s of music: %u looks lit, %u dark\n", n[0], n[1]);
    // sent every 100 ms, and nothing comes: the answer is looked for as in the light
    fresh(); gSeed = 9; gDark = true; for (uint64_t t = 1000; t < 6000; t += 100) at(t, [] {send(20);}); play(6000, run); CHECK(looks(1100, 5900) >= 4600); CHECK(looks(300, 900) < 50);
    // powered off, and without bluetoothd
    for (bool dark : {false, true}) {fresh(); gDark = dark; gActive = false; play(400, run); CHECK(gBt->powered && gLooks > 30 && gLooks < 45);}
    fresh(); gDark = true; at(3000, [] {gPowerRequest = 2; gWoken = true;}); play(20000, run); CHECK(!gBt->powered && looks(3100, 20000) < 20);
    puts("ok  bluetooth: without bluetoothd 10 ms for the 500 ms until it is off, off a look a second, dark or not");
}
#endif
}

// ---- the end of BootLog.c's round, and what watches it (SourceStorage.cpp boot_log_check: 20 s)
namespace bootlog {
static uint32_t log_asked, autoreset, diag_at, diag, hci_reserve, boot_log_rounds; static struct {int bufx;} msg_stream; static struct {int msg_bufx;} gMsgbuf, *msgbufp = &gMsgbuf; static uint8_t gRing, *boot_log_msg_ring = &gRing;
enum {LogPeriodMs = 2000}; static bool ok; static unsigned gWrites; static uint64_t gUntil, gWritten, gLate, gCounted, gStill; static uint32_t gLast;
static void *current_thread() {return nullptr;} static void clear_wait(void *, int) {gWoken = true;}
static void assert_wait_timeout(event_t, int, uint64_t n, uint64_t scale) {gUntil = gNow + n * scale;}
static void thread_block(int) {if (!gWoken) advance(gUntil); gWoken = false; gNow += 1000; if (boot_log_rounds != gLast) gLast = boot_log_rounds, gCounted = gNow; gStill = std::max(gStill, gNow - gCounted); if (gNow >= gEnd) longjmp(gDone, 1);}
static void writer() {
    for (;;) {
        const uint32_t asked = log_asked; gNow += 3 * MS; ++boot_log_rounds; ++gWrites; if (gTrace) printf("round %llu\n", (unsigned long long)gNow);
        if (ok && gMsgbuf.msg_bufx != msg_stream.bufx) {gLate = std::max(gLate, gNow - gWritten);} if (ok) msg_stream.bufx = gMsgbuf.msg_bufx;
#include "bootlog.inc"
    }
}
static void fresh() {log_asked = autoreset = diag_at = diag = hci_reserve = boot_log_rounds = gWrites = gLast = 0; ok = true; gLate = gCounted = gStill = 0; msg_stream.bufx = gMsgbuf.msg_bufx = 0;}
static void says() {if (gMsgbuf.msg_bufx == msg_stream.bufx) gWritten = gNow; ++gMsgbuf.msg_bufx;}
#ifndef OLD
static unsigned play_(uint64_t ms) {gStill = gCounted = 0; play(ms, writer); return gWrites;}
static void table() {
    fresh(); gDark = false; gIdle = 54; const unsigned lit = play_(100000); CHECK(lit >= 49); fresh(); gDark = true; const unsigned quiet = play_(100000); CHECK(quiet == 1 && boot_log_rounds >= 49 && gStill <= 2010 * MS);
    fresh(); gIdle = 22; const unsigned off = play_(100000); CHECK(off == lit); gIdle = 54;
    fresh(); for (int i = 0; i < 10; i++) at(5000 + 9000 * i, says); const unsigned ten = play_(100000); CHECK(ten == 11 && gLate <= 2010 * MS);                  // a message: its round within 2 s
    fresh(); at(5500, [] {++log_asked; gWoken = true;}); const unsigned asked = play_(100000); CHECK(asked == 2);                                             // a flush somebody waits for: at once
    fresh(); ok = false; CHECK(play_(100000) == lit);                                                                                                      // what could not be written is tried again
    fresh(); boot_log_msg_ring = nullptr; CHECK(play_(100000) == lit); boot_log_msg_ring = &gRing;                                                        // no ring: nobody knows what is new
    fresh(); msgbufp = nullptr; CHECK(play_(100000) == lit); msgbufp = &gMsgbuf;                                                                           // nor without the kernel's buffer
    for (uint32_t *p : {&autoreset, &diag_at, &diag, &hci_reserve}) {fresh(); *p = 1; CHECK(play_(100000) == lit);}                                        // boots with one of these need every round
    fresh(); at(50500, [] {gDark = false;}); const unsigned light = play_(100000); CHECK(light >= 25 && light <= 26 && gStill <= 2010 * MS);
    printf("ok  BootLog: rounds written in 100 s: lit %u, dark %u, switch off %u, dark with ten messages %u (at most %.1f s later), asked for once %u, light half way %u; a round is counted every 2 s at least\n", lit, quiet, off, ten, 2.0, asked, light);
}
#endif
}

// ---- the console log on UFS, a look a second
namespace ufs {
enum {TRUE = 1, WUJI_UFS_BLOCK = 4096, WUJI_LOG_RING_BLOCKS = 64, WUJI_LOG_MEM_BYTES = 1 << 20, DATA_BYTES = 131072}; constexpr uint64_t WUJI_LOG_MEM_SAFE = WUJI_LOG_MEM_BYTES - 64 * 1024;
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define os_atomic_load(p, how) (*(p))
#define bzero(p, n) memset(p, 0, n)
static char wuji_log_ring[WUJI_LOG_MEM_BYTES]; static uint64_t wuji_log_ring_total, wuji_log_flushed; static uint8_t gBuf[DATA_BYTES], *wuji_log_buf = gBuf, gFile[65][4096]; static unsigned gWrites, gFails;
static int wuji_log_write(uint64_t block, uint32_t n, const uint8_t *p) {++gWrites; if (gTrace) printf("write %llu %u at %llu\n", (unsigned long long)block, n, (unsigned long long)gNow); if (gFails && gFails--) return EIO; memcpy(gFile[block], p, n * 4096ull); return 0;}
#include "ufs.inc"
static void says(unsigned n) {while (n--) wuji_log_ring[wuji_log_ring_total++ % WUJI_LOG_MEM_BYTES] = (char)('a' + rnd(26));}
static void fresh() {memset(&wuji_log_hdr, 0, sizeof wuji_log_hdr); wuji_log_ring_total = wuji_log_flushed = 0; gWrites = gFails = 0; memset(gFile, 0, sizeof gFile);}
static bool whole() {                         // the file has all of it
    const auto *h = (const wuji_log_header *)gFile[0]; if (h->total != wuji_log_ring_total) return false;
    for (uint64_t i = wuji_log_ring_total > 60 * 4096 ? wuji_log_ring_total - 60 * 4096 : 0; i < wuji_log_ring_total; i++) if (gFile[1 + i / 4096 % 64][i % 4096] != (uint8_t)wuji_log_ring[i % WUJI_LOG_MEM_BYTES]) return false;
    return true;
}
static void looks(unsigned n, unsigned every) {for (unsigned i = 0; i < n; i++) {gNow += 1000 * MS; if (every && !rnd(every)) says(1 + rnd(9000)); const uint64_t seq = wuji_log_hdr.seq; wuji_log_flush_body(0); CHECK(wuji_log_hdr.seq == seq + 1); if (!gFails) CHECK(whole() || !every);}}
#ifndef OLD
static void table() {
    unsigned n[4]; for (int i = 0; i < 4; i++) {fresh(); gDark = i > 0; gIdle = i == 2 ? 22 : 54; says(5000); looks(1000, i == 3 ? 20 : 0); n[i] = gWrites;}
    CHECK(n[0] == n[2] && n[0] >= 1001 && n[1] == 2); CHECK(n[3] < 300);
    fresh(); gDark = true; gIdle = 54; says(100); looks(5, 0); const unsigned was = gWrites; wuji_log_flush_body(1); CHECK(gWrites == was + 2 && ((wuji_log_header *)gFile[0])->final == 1);       // the last one, before a reset, is always made
    fresh(); says(100); gFails = 1; wuji_log_flush_body(0); CHECK(!whole()); wuji_log_flush_body(0); CHECK(whole());                                                                         // and one that failed is made again
    printf("ok  console log: writes in 1000 looks: lit %u, dark %u, switch off %u, dark with 5000 bytes every 20 s or so %u; seq counts every look\n", n[0], n[1], n[2], n[3]);
}
#endif
}
// ---- kern.wuji_orientation and kern.wuji_idle
#ifndef OLD
namespace values {
struct req_t {const int *newptr; int out;}; static int gDegrees = 90, gLooks;
#define SYSCTL_HANDLER_ARGS (void *oidp, void *arg1, intptr_t arg2, req_t *req)
static int sysctl_handle_int(void *, void *p, intptr_t, req_t *q) {q->out = *(int *)p; if (q->newptr && *q->newptr < 0) return EINVAL; if (q->newptr) *(int *)p = *q->newptr; return 0;}
static int wuji_sensors_degrees() {return gDegrees;} static void wuji_idle_look() {++gLooks;}
#include "values.inc"
static int degrees() {req_t q{}; CHECK(!wuji_orientation(nullptr, nullptr, 0, &q)); return q.out;}
static int set(const int *to) {req_t q{to}; const int e = wuji_idle_switch(nullptr, &gIdle, 0, &q); return e ? -e : q.out;}
static void table() {
    gDark = false; gIdle = 54; CHECK(degrees() == 90); gDark = true; CHECK(degrees() == -2); gIdle = 22; CHECK(degrees() == 90); gDegrees = -1; CHECK(degrees() == -1); gIdle = 54; gDark = false; CHECK(degrees() == -1);
    const int to = 6, bad = -1; CHECK(set(nullptr) == 54 && !gLooks); CHECK(set(&to) == 54 && gIdle == 6 && gLooks == 1); CHECK(set(&bad) == -EINVAL && gLooks == 1);       // who waits looks again at once
    puts("ok  kern.wuji_orientation: -2 in the dark, else as before; kern.wuji_idle: a write is noticed at once, a read or a failed write is none");
}
}
#endif
int main(int argc, char **argv) {
    if (argc > 3) {                           // trace DARK SWITCH: all three with the same script, for the old and the new code
        gTrace = true; gDark = atoi(argv[2]); gIdle = atoi(argv[3]);
        for (unsigned seed = 1; seed < 6; seed++) {bt::fresh(); gSeed = seed * 7919; bt::music(3000, 5000); for (uint64_t t = 6000; t < 12000; t += 100 + rnd(900)) bt::receive(t, 1 + rnd(150)); at(12500, [] {bt::gActive = false;}); bt::ready(); play(14000, bt::run);}
        bootlog::fresh(); for (int i = 0; i < 20; i++) at(rnd(90000), rnd(2) ? bootlog::says : [] {++bootlog::log_asked; gWoken = true;}); play(100000, bootlog::writer);
        ufs::fresh(); gNow = 0; ufs::looks(500, 9);
        return 0;
    }
#ifndef OLD
    bt::table(); bootlog::table(); ufs::table(); values::table();
#endif
    return 0;
}
