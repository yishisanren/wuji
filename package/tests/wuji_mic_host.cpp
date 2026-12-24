// Host test of the microphones on the audio thread: the real WujiAudio.cpp, WujiMic.c and WujiAudioReach.c against a played DSP, played
// registers and simulated time. Time passes only where the audio thread waits, sleeps or unmutes an amplifier. The path comes up through
// serviceUp() and runs in serve(), on a stack of its own that the test takes turns with. Run by wuji_mic_host.sh, which also builds this file on the WujiAudio.cpp and
// WujiAudioReach.c from before the microphones (OLD_AUDIO) and compares the two traces.
//   wuji_mic_host trace <wuji-f>    what the speaker does without wuji-mic: every packet, every wait, every log line, with its time
//   wuji_mic_host                   the scenarios
// With DP_AUDIO it is a part of wuji_dpaudio_host.cpp, which has the external display's port (GPR 0x2004) at the DSP and a main of its own.
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ucontext.h>
#include <deque>
#include <functional>
#include <string>
#include <vector>
#include "mic_host_kernel.h"
extern "C" {
#include "QcomGlink.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#include "WujiAudio.h"
#include "WujiSensors.h"
#include "WujiSns.h"
#include "Sm8850Platform/Sm8850GeniUart.h"
}

static void failed(int line, const char *what);
#define assert(x) ((x) ? (void)0 : failed(__LINE__, #x))
// ---- time and the log ----
static const char *name = "trace";                              // the scenario
static uint64_t gNow = 100000;                                   // ms since boot
static ucontext_t gTest, gAudio;                                  // the test's stack and the audio thread's
static uint64_t gLeaveAt;
static bool gOnAudio;
static bool gTrace, gInMic, gVerbose;
static std::string gLog;
static void failed(int line, const char *what) {
    printf("%s\nFAILED in \"%s\", line %d: %s\n", gLog.c_str(), name, line, what);
    fflush(stdout);
    _Exit(1);
}
static std::vector<std::pair<uint64_t, std::function<void()>>> gPlan;   // what the plug-in and the test do, by time
static void dspMs();
static void traceLine(const char *f, ...) {
    va_list ap;
    va_start(ap, f);
    if (gTrace) {printf("%llu ", (unsigned long long)gNow); vprintf(f, ap); printf("\n");}
    va_end(ap);
}
extern "C" void hostLog(const char *f, ...) {
    char b[1024];
    va_list ap;
    va_start(ap, f);
    vsnprintf(b, sizeof b, f, ap);
    va_end(ap);
    gLog += b;
    if (gLog.size() > 4 << 20) {gLog.erase(4000); failed(__LINE__, "a log without an end");}
    if (gTrace) printf("%llu log %s", (unsigned long long)gNow, b);
    if (gVerbose) printf("%8llu %s", (unsigned long long)gNow, b);
}
#ifdef DP_AUDIO
static void dpBoot(), dpMs();
static int dpSend(const uint8_t *p, uint32_t n);
static uint64_t gSpeakerWaits;                                    // the link takes nothing of the speaker's until then
#endif
static void tickMs() {
    assert(!gInMic && "the microphone's step waited");
    ++gNow;
    dspMs();
    for (size_t i = 0; i < gPlan.size();)
        if (gPlan[i].first <= gNow) {auto f = gPlan[i].second; gPlan.erase(gPlan.begin() + (long)i); f();} else ++i;
    if (gOnAudio && gNow >= gLeaveAt) {gOnAudio = false; swapcontext(&gAudio, &gTest);}
}
static void serveFor(uint64_t ms) {gLeaveAt = gNow + ms; gOnAudio = true; swapcontext(&gTest, &gAudio);}
extern "C" uint64_t mach_absolute_time(void) {return gNow * 19200;}      // the tablet's 19.2 MHz
extern "C" void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) {*ns = (uint64_t)((__uint128_t)t * 1000000 / 19200);}
extern "C" void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *t) {*t = ns * 192 / 10000;}
void clock_timebase_info(mach_timebase_info_data_t *t) {t->numer = 625; t->denom = 12;}
static int gInAsker;                                             // a request in another thread: its sleeps are not the audio thread's
extern "C" void IOSleep(unsigned ms) {
    if (gInAsker) return;
    if (!gOnAudio) {serveFor(ms); return;}                       // kern.wuji_mic's caller waits, the audio thread runs
    traceLine("sleep %u", ms);
    while (ms--) tickMs();
}
void IODelay(unsigned) {assert(!gInMic);}
static bool gWoken;
static uint32_t gWait;
void assert_wait_timeout(event_t, int, uint32_t ms, uint32_t) {gWait = ms; gWoken = false;}
void clear_wait(thread_t, int) {}
void thread_wakeup(event_t) {gWoken = true;}
void thread_block(void *) {
    traceLine("wait %u", gWait);
    while (gWait && !gWoken) {--gWait; tickMs();}
}

// ---- registers: a read or write without its clocks would hang the tablet ----
static uint8_t gRegs[3][0x4000];                                  // VA, TX, pins
struct Store {unsigned window; uint32_t offset, value; uint64_t at;};
static std::vector<Store> gStores;
static unsigned gTouches;
static bool clocksOn();
static uint32_t *reg(uintptr_t window, uint32_t offset, unsigned *w) {
    for (*w = 0; *w < 3 && window != (uintptr_t)gRegs[*w]; ++*w) {}
    assert(*w < 3 && offset < sizeof gRegs[0] && clocksOn() && "a register without its clocks");
    ++gTouches;
    return (uint32_t *)(gRegs[*w] + offset);
}
static uint32_t gStuck = ~0u;                                    // window << 16 | offset that does not take a write
extern "C" uint32_t rd32(vm_offset_t window, uint32_t offset) {unsigned w; return *reg(window, offset, &w);}
extern "C" void wr32(vm_offset_t window, uint32_t offset, uint32_t value) {
    unsigned w;
    uint32_t *r = reg(window, offset, &w);
    static uint64_t raised, muted;                               // the high-pass change request: up for a whole ms, unless a stop (it mutes first) takes it
    if (offset == 0x400 && w < 2 && (value & 0x10)) muted = gNow;
    if (offset == 0x418 && w < 2) {
        if (value & 2) raised = gNow;
        else if (*r & 2) assert(muted >= raised || gNow - raised >= 2);
    }
    if (gStuck != (w << 16 | offset)) *r = value;
    gStores.push_back({w, offset, value, gNow});
}
extern "C" vm_offset_t ml_io_map(vm_offset_t pa, vm_size_t) {
    return (vm_offset_t)gRegs[pa == 0x7660000 ? 0 : pa == 0x6ae0000 ? 1 : (assert(pa == 0x7766000), 2)];
}
static std::vector<std::string> gRails;
static int gRailError;
extern "C" int wuji_rpmh_vrm_on(const char *name, uint32_t mv, uint32_t mode) {
    assert(!gInMic);
    gRails.push_back(std::string(name) + " " + std::to_string(mv) + " " + std::to_string(mode));
    return gRailError;
}

// ---- the DSP ----
struct Packet {uint64_t at; std::vector<uint8_t> bytes;};
struct Command {uint32_t opcode, token, a, b; uint64_t at;};       // a: subgraph, or clock id / vote block; b: its Hz
static uint32_t le(const uint8_t *p) {uint32_t v; memcpy(&v, p, 4); return v;}
static uint8_t gBuffer[65536] __attribute__((aligned(4096)));
struct Dsp {
    std::deque<Packet> out;                                      // answers on their way
    std::vector<Command> all;                                    // every command but the buffers
    int macro = 0, dcodec = 0, clock[3] = {0, 0, 0}, bit = 0;      // votes and clocks held
    struct Graph {bool open, prepared, started;} graph[4] = {};    // PLAY, CAPTURE, SPEAKER, MIC
    std::deque<Packet> writes, reads;                            // buffers it holds
    unsigned writesSeen = 0, readsSeen = 0, starved = 0, maxReads = 0;
    uint64_t playedAt = 0, filledAt = 0, blocks = 0;
    // What a scenario changes. refuse / lose: opcode and subgraph (or clock id, vote block; 0 any), counted down.
    uint32_t refuse = 0, refuseOn = 0, refuseTimes = 0, lose = 0, loseOn = 0, loseTimes = 0;
    uint32_t noRoomFor = 0;                                      // ms in which the link takes nothing of the microphone's
    bool silentMic = false, returnReadsLate = false, noToken = false, shortOnce = false, refuseReads = false;
    uint32_t latency = 2, startDelay = 0;
    unsigned modules = 0, channels = 0;                          // of the capture stream's graph and format
    uint64_t noRoomUntil = 0;
} dsp;
static bool clocksOn() {return dsp.macro > 0 && dsp.dcodec > 0 && dsp.clock[0] && dsp.clock[1] && dsp.clock[2];}
static int graphIndex(uint32_t sg) {return sg == 0x4001 ? 0 : sg == 0x4003 ? 1 : sg == 0x4005 ? 2 : (assert(sg == 0x4007), 3);}
static void reply(uint32_t opcode, uint32_t token, std::initializer_list<uint32_t> words, uint64_t at) {
    std::vector<uint32_t> w = {0, 0, 1, 0x2001, token, opcode};
    w.insert(w.end(), words);
    w[0] = 6u << 4 | (uint32_t)(w.size() * 4) << 8;
    std::vector<uint8_t> b((uint8_t *)w.data(), (uint8_t *)(w.data() + w.size()));
    auto i = dsp.out.end();
    while (i != dsp.out.begin() && (i - 1)->at > at) --i;
    dsp.out.insert(i, {at, b});
}
static void dspTake(const uint8_t *p, uint32_t n) {
    const uint32_t token = le(p + 16), op = le(p + 20);
    const uint64_t at = gNow + dsp.latency;
    assert(le(p) >> 8 == n);
    if (op == 0x0400100A) {++dsp.writesSeen; dsp.writes.push_back({gNow, {p, p + n}}); return;}
    if (op == 0x0400100B) {
        ++dsp.readsSeen;
        assert(token & 0x80000000u);
        assert(dsp.graph[1].started && "a buffer for a stream that does not run");
        const uint32_t from = le(p + 24) - 0xaf000000;
        assert(le(p + 28) == 1 && le(p + 32) == 77 && from >= 0x8000 && from + le(p + 36) <= 0x10000 && le(p + 36) == 960);
        if (dsp.refuseReads) {reply(0x02001005, token, {op, 7}, at); return;}
        dsp.reads.push_back({gNow, {p, p + n}});
        dsp.maxReads = std::max(dsp.maxReads, (unsigned)dsp.reads.size());
        return;
    }
    Command c = {op, token, 0, 0, gNow};
    if (op == 0x0100100C) {dsp.all.push_back(c); reply(0x02001001, token, {77}, at); return;}
    // command header 16 bytes, then parameters: instance, id, size, error; the subgraph is the open's and the management's word 1.
    const bool prm = op == 0x0100100F || op == 0x01001010;
    if (prm) {
        const bool clock = le(p + 44) == 0x0800102C;
        c.a = le(p + (clock ? 60 : 56));
        c.b = clock && op == 0x0100100F ? le(p + 64) : 0;
    } else {
        c.a = op == 0x01001006 ? le(p + 40) : le(p + 60);         // configuration: the first module's instance
    }
    for (uint32_t i = 40; op == 0x01001006 && i + 24 <= n; i += 4)   // the codec DMA interface: LPAIF type, index
        if (le(p + i) == 0x6070 && le(p + i + 4) == 0x08001063) c.b = le(p + i + 16) << 8 | le(p + i + 20);
    if (op == 0x01001000 && c.a == 0x4003)                         // its modules, and the first link: microphone to converter
        for (uint32_t i = 40; i + 16 <= n; i += 4) {
            if (le(p + i) == 1 && le(p + i + 4) == 0x08001002) dsp.modules = le(p + i + 28);
            if (le(p + i) == 0x6070) assert(le(p + i + 8) == 0x6022u);
        }
    for (uint32_t i = 40; op == 0x01001006 && c.a == 0x6070 && i + 28 <= n; i += 4)
        if (le(p + i) == 0x6070 && le(p + i + 4) == 0x08001063) dsp.channels = le(p + i + 24);
    dsp.all.push_back(c);
    if (dsp.loseTimes && dsp.lose == op && (!dsp.loseOn || dsp.loseOn == c.a)) {--dsp.loseTimes; return;}
    const bool refuse = dsp.refuseTimes && dsp.refuse == op && (!dsp.refuseOn || dsp.refuseOn == c.a);
    if (refuse) --dsp.refuseTimes;
    if (prm) {
        const int d = op == 0x0100100F ? 1 : -1;
        if (!refuse) {
            if (le(p + 44) == 0x08001032) (c.a == 1 ? dsp.macro : dsp.dcodec) += d;
            else if (c.a == 0x100) dsp.bit += d;
            else dsp.clock[c.a == 0x30c ? 0 : c.a == 0x307 ? 1 : (assert(c.a == 0x312), 2)] += d;
        }
        assert(dsp.macro >= 0 && dsp.dcodec >= 0 && dsp.clock[0] >= 0 && dsp.clock[1] >= 0 && dsp.clock[2] >= 0);
        reply(0x02001005, token, {op, 0}, at);                   // it came
        reply(op == 0x0100100F ? 0x02001002 : 0x02001003, token, {2, refuse ? 4u : 0u}, at + 1);   // it is done
        return;
    }
    if (!refuse && op != 0x01001006) {
        Dsp::Graph &g = dsp.graph[graphIndex(c.a)];
        switch (op) {
        case 0x01001000: assert(!g.open); g.open = true; break;
        case 0x01001001: assert(g.open); g.prepared = true; break;
        case 0x01001002: assert(g.prepared); g.started = true; if (c.a == 0x4003) dsp.filledAt = gNow + dsp.startDelay; if (c.a == 0x4001) dsp.playedAt = 0; break;
        case 0x01001003: g.started = g.prepared = false; if (c.a == 0x4001) dsp.writes.clear(); break;
        case 0x01001004: assert(g.open && !g.started); g = {}; break;
        default: assert(!"an opcode the DSP does not know");
        }
        if (c.a == 0x4007 && op == 0x01001002) assert(clocksOn() && *(uint32_t *)(gRegs[0]) & 1);
    }
    if (!refuse && op == 0x01001003 && c.a == 0x4003 && dsp.returnReadsLate) {   // what it still had comes back when the next recording runs
        for (const Packet &r : dsp.reads) reply(0x05001005, dsp.noToken ? 0 : le(r.bytes.data() + 16), {0, le(r.bytes.data() + 24), 1, 77, 960, (uint32_t)gNow * 1000, 0}, gNow + 400);
        dsp.reads.clear();
    }
    reply(0x02001005, token, {op, refuse ? 9u : 0u}, at);
}
static int16_t micSample(uint64_t block, unsigned i) {return (int16_t)((block * 480 + i) % 4000 - 2000);}
static void dspMs() {
    if (dsp.graph[0].started && dsp.graph[2].started) {           // a period every 10 ms, or a gap in the sound
        if (!dsp.writes.empty() && !dsp.playedAt) dsp.playedAt = gNow;
        if (dsp.playedAt && gNow >= dsp.playedAt + 10) {
            dsp.playedAt += 10;
            if (dsp.writes.empty()) {
                ++dsp.starved;
            } else {
                const Packet w = dsp.writes.front();
                dsp.writes.pop_front();
                reply(0x05001004, le(w.bytes.data() + 16), {le(w.bytes.data() + 24), 1, 77, 0}, gNow);
            }
        }
    }
    const uint32_t fill = 10;                                    // ms of sound in a buffer
    if (dsp.graph[1].started && dsp.graph[3].started && gNow >= dsp.filledAt + fill) {
        dsp.filledAt += fill;
        if (!dsp.reads.empty() && !dsp.silentMic) {
            const Packet r = dsp.reads.front();
            dsp.reads.pop_front();
            const uint32_t address = le(r.bytes.data() + 24), bytes = dsp.shortOnce ? 480 : 960;
            dsp.shortOnce = false;
            memset(gBuffer + (address - 0xaf000000), 0x77, 960);
            for (unsigned i = 0; i < bytes / 2; ++i) ((int16_t *)(gBuffer + (address - 0xaf000000)))[i] = micSample(dsp.blocks, i);
            ++dsp.blocks;
            reply(0x05001005, dsp.noToken ? 0 : le(r.bytes.data() + 16), {0, address, 1, 77, bytes, (uint32_t)gNow * 1000, 0}, gNow);   // the time in us, as on the tablet
        }
    }
    if (!dsp.graph[1].open) dsp.reads.clear();
#ifdef DP_AUDIO
    dpMs();
#endif
    if (!dsp.out.empty() && dsp.out.front().at <= gNow) gWoken = true;
}

// ---- the link: qcom_glink_send and _poll, no FIFO ----
static QcomGlinkClient gClient;
static uint8_t gRx[4096];
extern "C" {
void qcom_glink_init(QcomGlink *g, QcomGlinkFifo, QcomGlinkFifo, void (*)(void *), void *) {memset(g, 0, sizeof *g);}
void qcom_glink_set_rx(QcomGlink *, volatile uint8_t *, uint32_t) {}
QcomGlinkChannel *qcom_glink_channel(QcomGlink *g, const char *, uint32_t, uint32_t, uint8_t *, const QcomGlinkClient *c, void *, int) {
    gClient = *c;
    return &g->channel[0];
}
int qcom_glink_poll(QcomGlink *g) {
    int n = 0;
    for (; !dsp.out.empty() && dsp.out.front().at <= gNow; ++n) {
        const Packet p = dsp.out.front();
        dsp.out.pop_front();
        gClient.receive(nullptr, &g->channel[0], p.bytes.data(), (uint32_t)p.bytes.size());
    }
    return n;
}
int qcom_glink_send(QcomGlink *, QcomGlinkChannel *, const void *data, uint32_t n) {
    const uint8_t *p = static_cast<const uint8_t *>(data);
#ifdef DP_AUDIO
    if (le(p + 8) == 0x2004) return dpSend(p, n);
    if (!gInMic && gNow < gSpeakerWaits) return QcomGlinkAgain;
#endif
    if (gInMic && gNow < dsp.noRoomUntil) return QcomGlinkAgain;
    if (gTrace) {
        printf("%llu packet", (unsigned long long)gNow);
        for (uint32_t i = 0; i < n; ++i) printf("%s%02x", i % 4 ? "" : " ", p[i]);
        printf("\n");
    }
    assert(gInMic == !!(le(p + 16) & 0x80000000u) && "whose token");
    dspTake(p, n);
    return QcomGlinkOk;
}
}
static unsigned gMicTurns;
static size_t gMostPerTurn;
// The microphone's step, seen from outside.
// ---- the rest of the kernel and the kits ----
static uint32_t gFlags = 0x4, gMicArg;
extern "C" int PE_parse_boot_argn(const char *name, void *value, int) {
    if (!strcmp(name, "wuji-f")) {*(uint32_t *)value = gFlags; return 1;}
    if (!strcmp(name, "wuji-mic")) {*(uint32_t *)value = gMicArg; return 1;}
    return 0;
}
extern "C" void *IOMallocZero(size_t n) {return calloc(1, n);}
void *IOMallocData(size_t n) {return malloc(n);}
int kernel_thread_start(void (*)(void *, wait_result_t), void *, thread_t *) {return 0;}
void thread_deallocate(thread_t) {}
thread_t current_thread(void) {return nullptr;}
void thread_set_thread_name(thread_t, const char *) {}
task_t kernel_task;
static uint8_t gSmmu[4096] __attribute__((aligned(4096)));
void *hostWindow(uint64_t base) {return base == 0xaf000000 ? gBuffer : base == 0x15000000 ? gSmmu : (assert(!"a window"), nullptr);}
IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::inTaskWithOptions(task_t, IOOptionBits, size_t n, size_t) {return new IOBufferMemoryDescriptor{calloc(1, n)};}
extern "C" {
kmod_info_t g_kernel_kmod_info;
volatile int32_t native_audio_service[8];
void native_audio_service_static_init(void) {}
void sheng_audio_service_start(void) {native_audio_service[0] = 1;}
bool sheng_buttons_press(uint32_t, uint32_t) {return true;}
int qcom_smem_partition(const QcomSmem *, uint16_t, uint16_t, QcomSmemPartition *) {return -1;}
int qcom_smem_find(const QcomSmem *, const QcomSmemPartition *, uint16_t, uint32_t *, uint32_t *) {return -1;}
int qcom_smem_alloc(const QcomSmem *, const QcomSmemPartition *, uint16_t, uint32_t) {return -1;}
int qcom_smp2p_check_in(const volatile uint32_t *, uint16_t, uint16_t) {return -1;}
int qcom_smp2p_find_in(const QcomSmp2p *, const char *) {return -1;}
uint32_t qcom_smp2p_in_value(const QcomSmp2p *, int) {return 0;}
void qcom_smp2p_init_out(QcomSmp2p *, volatile uint32_t *, uint16_t, uint16_t) {}
int qcom_smp2p_add_entry(QcomSmp2p *, const char *) {return 0;}
int qcom_smp2p_service(QcomSmp2p *, const char *, uint32_t *, uint32_t *) {return 0;}
int wuji_audio_files_ready(unsigned) {return 0;}
int wuji_audio_pas_start(void) {return 0;}
void wuji_audio_pas_handover(void) {}
void wuji_audio_pas_stop(void) {}
void wuji_audio_gpio(unsigned n, unsigned f, unsigned pull, unsigned ma, int out) {traceLine("gpio %u %u %u %u %d", n, f, pull, ma, out);}
unsigned wuji_audio_amp_probe(void) {return 3;}
unsigned wuji_audio_amp_load(void) {return 3;}
unsigned wuji_audio_amp_power(int phase) {
    traceLine("amplifiers %d", phase);
    for (unsigned ms = phase == WUJI_AMP_ON ? 12 : phase == WUJI_AMP_UNMUTE ? 44 : phase == WUJI_AMP_DOWN ? 20 : 0; ms; --ms) tickMs();
    return 3;
}
static unsigned gAmpFault, gAmpsUp;
unsigned wuji_audio_amp_check(void) {return gAmpFault;}
unsigned wuji_audio_amps_up(void) {return gAmpsUp;}
extern volatile uint32_t wuji_sleep_hold;                         // the machine's sleep (WujiSleep.h)
volatile uint32_t wuji_sleep_hold;
int wuji_sns_channels(QcomGlink *) {return -1;}
void wuji_sns_service(QcomGlink *, int) {}
uint32_t wuji_sns_idle_ms(void) {return 250;}
void wuji_sns_serving(void) {}
bool sm8850_apps_smmu_lock(void) {return true;}
void sm8850_apps_smmu_unlock(void) {}
}
static sysctl_oid *gOid, *gDpOid;
extern "C" void sysctl_register_oid(sysctl_oid *o) {(strcmp(o->oid_name, "wuji_dpaudio") ? gOid : gDpOid) = o;}
bool hostRoot = true;
extern "C" int scnprintf(char *to, size_t room, const char *f, ...) {
    va_list ap;
    va_start(ap, f);
    const int n = vsnprintf(to, room, f, ap);
    va_end(ap);
    return (size_t)n < room ? n : (int)room - 1;
}

#include AUDIO_CPP
extern "C" {volatile int32_t native_battery_stats[16] = {4, 80}, wuji_soccp_stats[16];}

#ifndef OLD_AUDIO
extern "C" void real_wuji_mic_turn(int want, uint32_t gen, int quiet, int gone);
extern "C" void wuji_mic_turn(int want, uint32_t gen, int quiet, int gone) {
    const size_t before = dsp.all.size() + dsp.readsSeen;
    const size_t commands = dsp.all.size();
    gInMic = true;
    ++gMicTurns;
    real_wuji_mic_turn(want, gen, quiet, gone);
    gInMic = false;
    assert(dsp.all.size() - commands <= 1 && dsp.all.size() + dsp.readsSeen - before <= 4);
    assert(!(g->warm || g->commanding) || dsp.all.size() == commands);
    gMostPerTurn = std::max(gMostPerTurn, dsp.all.size() + dsp.readsSeen - before);
}
#endif

// ---- a boot: the path up, then serve() for ms ----
static void boot(uint32_t flags, uint32_t mic) {
    dsp = Dsp();
    memset(gRegs, 0, sizeof gRegs);
    memset(gBuffer, 0, sizeof gBuffer);
    for (unsigned w = 0; w < 3; ++w) for (unsigned i = 0; i < sizeof gRegs[0] / 4; ++i) ((uint32_t *)gRegs[w])[i] = 0x5a000000 | (w == 2 ? 0x201 : 0);
    gStores.clear(); gPlan.clear(); gRails.clear(); gLog.clear();
    gTouches = gMicTurns = 0; gMostPerTurn = 0; gRailError = 0; gAmpFault = gAmpsUp = 0; wuji_sleep_hold = 0; gStuck = ~0u; gLeaveAt = 0; gInMic = false; gInAsker = 0;
    gFlags = flags; gMicArg = mic; gOid = nullptr;
    native_audio_service[0] = 0;
    for (volatile int32_t &v : native_audio_stats) v = 0;
    for (volatile int32_t &v : native_audio_sync) v = 0;
    for (volatile int32_t &v : native_audio_serve) v = 0;
    gPending = 0;
    g = nullptr;
#ifdef DP_AUDIO
    dpBoot();
#endif
#ifndef OLD_AUDIO
    gAsleep = AsOn;
#endif
    makeState(flags);
    *(uint32_t *)(gSmmu + 0x20) = 4;                             // a stream already matched, and the two of the DSP
    const uint32_t smr[3] = {0x800000b6, 0x80801001, 0x80201041};
    memcpy(gSmmu + 0x800, smr, sizeof smr);
    g->channel = &g->glink.channel[0];
    gClient = {channelState, receive};
    g->channel->up = 1;
    g->glinkStarted = g->agreedNoted = true;
    g->glink.version_agreed = 1;
    g->threadAt = mach_absolute_time();
    static char stack[1 << 20];
    getcontext(&gAudio);
    gAudio.uc_stack.ss_sp = stack;
    gAudio.uc_stack.ss_size = sizeof stack;
    makecontext(&gAudio, [] {loadForService(); serviceUp(); assert(!"serviceUp came back");}, 0);
}
static void ask(uint32_t selector) {++gInAsker; assert(!sheng_audio_request(selector)); --gInAsker;}
static void at(uint64_t ms, std::function<void()> f) {gPlan.push_back({gNow + ms, f});}

// What the speaker does without the microphones, over all its paths: idle, start, play, stop, restart, a DSP that stalls.
static int trace(uint32_t flags) {
    gTrace = true;
    boot(flags, 0);
    at(6000, [] {ask(ShengAudioStartOutput);});
    at(6001, [] {ask(ShengAudioStartInput);});                   // the plug-in of before asks for it with every sound
    at(6500, [] {for (unsigned i = 0; i < kRingFrames * 2; ++i) g->out[i] = (int16_t)(i * 7);});
    at(9000, [] {ask(ShengAudioStopOutput); ask(ShengAudioStopInput);});
    at(16000, [] {ask(ShengAudioStartOutput);});
    at(18000, [] {dsp.playedAt = ~0ull >> 1;});                 // it plays no more: the run is aborted
    at(20000, [] {ask(ShengAudioStopOutput);});
    serveFor(26000);
    printf("control %u %u %llu\n", g->ctl->state, g->ctl->lead_frames, (unsigned long long)g->ctl->in_written);
#ifndef OLD_AUDIO
    assert(!gMicTurns && !gTouches && gRails.empty() && !gOid);
#endif
    return 0;
}

#ifndef OLD_AUDIO
#define CHECK(x) assert(x)
static unsigned count(const char *text) {
    unsigned n = 0;
    for (size_t p = 0; (p = gLog.find(text, p)) != std::string::npos; ++p) ++n;
    return n;
}
static int control(int value) {                                    // sysctl kern.wuji_mic=value, from its own thread
    sysctl_req r = {&value, true, sizeof value, nullptr};
    return gOid->oid_handler(gOid, nullptr, 0, &r);
}
static bool upAgain() {                                          // nothing of the microphone's left at the DSP, only the speaker's
    return dsp.macro == 1 && dsp.dcodec == 1 && !dsp.clock[0] && !dsp.clock[1] && !dsp.clock[2] && !dsp.graph[1].open && !dsp.graph[3].open &&
           dsp.graph[0].open && dsp.graph[2].open;
}
static bool regsBack() {
    for (unsigned w = 0; w < 3; ++w)
        for (unsigned i = 0; i < sizeof gRegs[0] / 4; ++i)
            if (((uint32_t *)gRegs[w])[i] != (0x5a000000u | (w == 2 ? 0x201 : 0))) return false;
    return true;
}
static std::string commands(size_t from = 0) {                    // the DSP's commands, as names
    std::string s;
    for (size_t i = from; i < dsp.all.size(); ++i) {
        const Command &c = dsp.all[i];
        if (!(c.token & 0x80000000u)) continue;
        char b[40];
        const char *op = c.opcode == 0x01001000 ? "open" : c.opcode == 0x01001001 ? "prepare" : c.opcode == 0x01001002 ? "start" :
            c.opcode == 0x01001003 ? "stop" : c.opcode == 0x01001004 ? "close" : c.opcode == 0x01001006 ? "config" : c.opcode == 0x0100100F ? "+" : "-";
        snprintf(b, sizeof b, *op == '+' && c.b ? "%s%x@%u " : "%s%x ", op, c.a, c.b);
        s += b;
    }
    return s;
}
#define UP "+30c@19200000 +307@19200000 +312@19200000 "
#define RUN "open4007 config6070 open4003 config6022 prepare4007 prepare4003 start4007 start4003 "
#define DOWN "stop4003 stop4007 close4003 close4007 -312 -307 -30c "
static uint64_t micFrames() {return g->ctl->in_written;}
static bool recording() {return (g->ctl->state & ShengAudioInputRunning) != 0;}
// The ring holds the played microphone's samples in order over the last n frames.
static bool ringGood(unsigned n) {
    const int16_t *ring = static_cast<const int16_t *>(g->inRing->getBytesNoCopy());
    for (uint64_t f = micFrames() - n + 1; f < micFrames(); ++f) {
        const int a = ring[(f - 1) & (kRingFrames - 1)], b = ring[f & (kRingFrames - 1)];
        if (b != a + 1 && !(a == 1999 && b == -2000)) return false;
    }
    return true;
}
static void begin(const char *n, uint32_t flags = 0x1000004) {
    name = n;
    boot(flags, 1);
    serveFor(6000);
    CHECK(g->serving && gOid && dsp.all.size() && commands().empty() && !gTouches && gRails.empty());
}
static void scenarios() {
    begin("a recording alone: order of commands, registers, ring, and all of it back");
    ask(ShengAudioStartInput);
    serveFor(1000);
    CHECK(commands() == UP RUN && recording() && dsp.maxReads == 8);
    CHECK(gRails == (std::vector<std::string>{"L10B_E0 1800 7", "L11B_E0 1200 7"}));
    CHECK(ringGood(40000) && framesNow() - micFrames() < 1440);
    // VA is window 0, TX 1, pins 2. What was there: 0x5a000000, pins | 0x201.
    const Store want[] = {{2, 4, 0x5a000203, 0}, {2, 0, 0x5a0002c4, 0}, {2, 0x1000, 0x5a0000c4, 0}, {0, 0, 0x5a000001, 0}, {0, 4, 0x5a000003, 0},
        {0, 4, 0x5a000001, 0}, {0, 0x80, 0x5a000002, 0}, {1, 0, 0x5a000001, 0}, {1, 4, 0x5a000001, 0}, {0, 0x94, 0x5a000000, 0},
        {0, 0x84, 0x5a000004, 0}, {0, 0x84, 0x5a000005, 0}, {1, 0x100, 0x5a000010, 0}, {1, 0x104, 0x5a000000, 0},
        {1, 0x42c, 0x5a00000a, 0}, {1, 0x430, 0x5a000003, 0}, {1, 0x800, 0x5a000041, 0}, {1, 0x810, 0x5a00004c, 0}, {1, 0x814, 0x5a00001d, 0},
        {1, 0x818, 0x5a00007c, 0}, {1, 0x81c, 0x5a00003c, 0}, {1, 0x820, 0x5a000067, 0}, {1, 0x824, 0x5a000016, 0}, {1, 0x828, 0x5a000003, 0},
        {1, 0x834, 0x5a000059, 0}, {1, 0x838, 0x5a000006, 0},
        {1, 0x404, 0x5a000040, 0},
        {1, 0x400, 0x5a000014, 0}, {1, 0x400, 0x5a000034, 0}, {1, 0x40c, 0x5a000018, 0},
        {1, 0x404, 0x5a000020, 0}, {1, 0x418, 0x5a000002, 0}, {1, 0x418, 0x5a000000, 0}, {1, 0x400, 0x5a000024, 0}};   // 24 dB; 24: as Android
    CHECK(gStores.size() == sizeof want / sizeof *want);
    for (size_t i = 0; i < gStores.size(); ++i)
        CHECK(gStores[i].window == want[i].window && gStores[i].offset == want[i].offset && gStores[i].value == want[i].value);
    CHECK(gStores[30].at - gStores[29].at >= 300 && gStores[32].at - gStores[31].at >= 2 && gStores[33].at - gStores[31].at >= 40);
    const size_t before = gStores.size();
    ask(ShengAudioStopInput);
    serveFor(500);
    CHECK(commands() == UP RUN DOWN && !recording() && upAgain() && regsBack());
    const uint32_t down[][2] = {{1, 0x400}, {1, 0x418}, {1, 0x40c}, {1, 0x400}, {1, 0x404},
        {1, 0x838}, {1, 0x834}, {1, 0x828}, {1, 0x824}, {1, 0x820}, {1, 0x81c}, {1, 0x818}, {1, 0x814}, {1, 0x810}, {1, 0x800}, {1, 0x430},
        {1, 0x42c},
        {1, 0x104}, {1, 0x100}, {0, 0x84}, {0, 0x94}, {1, 4}, {1, 0}, {0, 0x80}, {0, 4},
        {0, 0}, {2, 0x1000}, {2, 0}, {2, 4}};                     // mute, decimator, microphone clock, macro clocks, pins
    CHECK(gStores.size() == before + sizeof down / sizeof *down && gStores[before].value == 0x5a000034);
    for (size_t i = 0; i < sizeof down / sizeof *down; ++i) CHECK(gStores[before + i].window == down[i][0] && gStores[before + i].offset == down[i][1]);
    CHECK(count("result 0,") == 1 && count("short 0 bad 0 stale 0") == 1);
    const unsigned turns = gMicTurns;
    serveFor(2500);
    CHECK(gMicTurns - turns <= 12);                              // idle at the speaker's own pace again

    begin("recording first, then the speaker starts, plays, stops: the sound has no gap, the recording none either");
    ask(ShengAudioStartInput);
    serveFor(500);
    ask(ShengAudioStartOutput);
    serveFor(3000);
    ask(ShengAudioStopOutput);
    serveFor(8000);
    CHECK(recording() && ringGood(48000) && !dsp.starved && !dsp.writes.size() && !g->running && native_audio_serve[5] == 0 && !g->dropped);
    CHECK(count("resyncs 0") >= 1);
    ask(ShengAudioStopInput);
    serveFor(500);
    CHECK(upAgain() && regsBack() && count("resyncs 0, refused 0 lost 0") == 1);

    begin("the speaker plays while recordings come and go: not one gap in the sound");
    ask(ShengAudioStartOutput);
    serveFor(1500);
    const int returned = native_audio_stats[5];
    for (unsigned i = 0; i < 10; ++i) {
        ask(ShengAudioStartInput);
        serveFor(300 + i * 7);
        CHECK(recording());
        ask(ShengAudioStopInput);
        serveFor(300);
        CHECK(!recording() && upAgain());
    }
    CHECK(!dsp.starved && native_audio_serve[5] == 0 && g->running && native_audio_stats[5] - returned > 600 && native_audio_sync[0] == 0);
    CHECK(!g->dropped && gMostPerTurn <= 4);

    begin("the speaker aborts on a fault: the recording goes on");
    ask(ShengAudioStartInput);
    ask(ShengAudioStartOutput);
    serveFor(2000);
    gAmpFault = 1;
    serveFor(2000);
    CHECK(native_audio_serve[5] == 1 && recording() && ringGood(40000));

    static const struct {uint32_t opcode, on; const char *what;} steps[] = {
        {0x0100100F, 0x30c, "first clock"}, {0x0100100F, 0x307, "second clock"}, {0x0100100F, 0x312, "third clock"}, {0x01001000, 0x4007, "device"},
        {0x01001006, 0x6070, "device configuration"}, {0x01001000, 0x4003, "stream"}, {0x01001006, 0x6022, "stream configuration"},
        {0x01001001, 0x4007, "device prepare"}, {0x01001001, 0x4003, "stream prepare"}, {0x01001002, 0x4007, "device start"},
        {0x01001002, 0x4003, "stream start"}};
    for (const auto &s : steps) {
        begin(s.what);
        ask(ShengAudioStartOutput);
        serveFor(1500);
        dsp.refuse = s.opcode; dsp.refuseOn = s.on; dsp.refuseTimes = 99;
        ask(ShengAudioStartInput);
        serveFor(2000);
        CHECK(!recording() && upAgain() && regsBack() && !dsp.starved && g->running && native_audio_serve[5] == 0);
        CHECK(count("result 5,") == 1);                          // EIO, once: no new try before a new request
        if (s.opcode == 0x0100100F) CHECK(!gTouches && commands().find("open") == std::string::npos);
        dsp.refuseTimes = 0;
        ask(ShengAudioStopInput);
        ask(ShengAudioStartInput);
        serveFor(1000);
        CHECK(recording() && ringGood(20000));
        // The same step with no answer: the DSP may have done it or not, all is taken back; then the late answer means nothing.
        begin(s.what);
        ask(ShengAudioStartOutput);
        serveFor(1500);
        dsp.lose = s.opcode; dsp.loseOn = s.on; dsp.loseTimes = 1;
        ask(ShengAudioStartInput);
        serveFor(1900);
        CHECK(commands().find("stop") == std::string::npos && commands().find("-") == std::string::npos);
        dsp.graph[1] = dsp.graph[1].open ? dsp.graph[1] : Dsp::Graph{s.on == 0x4003 && s.opcode == 0x01001000, false, false};
        dsp.graph[3] = dsp.graph[3].open ? dsp.graph[3] : Dsp::Graph{s.on == 0x4007 && s.opcode == 0x01001000, false, false};
        if (s.opcode == 0x0100100F) dsp.clock[s.on == 0x30c ? 0 : s.on == 0x307 ? 1 : 2]++;
        serveFor(1500);
        CHECK(!recording() && upAgain() && regsBack() && !dsp.starved && native_audio_serve[5] == 0 && count("result 60,") + count("result 110,") == 1);
    }

    begin("an answer that comes after its command was given up is not the next command's");
    dsp.lose = 0x01001006; dsp.loseOn = 0x6022; dsp.loseTimes = 1;
    ask(ShengAudioStartInput);
    serveFor(1500);
    const Command given = dsp.all.back();
    CHECK(given.a == 0x6022);
    dsp.latency = 100;
    serveFor(given.at + 2050 - gNow);
    CHECK(dsp.all.back().opcode == 0x01001004);
    reply(0x02001005, given.token, {given.opcode, 9}, gNow);
    serveFor(3000);
    CHECK(count("refused 0 lost 1") == 1 && upAgain() && regsBack());

    begin("a clock takes sheng's second rate");
    dsp.refuse = 0x0100100F; dsp.refuseOn = 0x307; dsp.refuseTimes = 1;
    ask(ShengAudioStartInput);
    serveFor(1000);
    CHECK(commands() == "+30c@19200000 +307@19200000 +307@9600000 +312@19200000 " RUN && recording());

    begin("the speaker's votes were refused: our own, given back; the speaker's stay as they were");
    native_audio_stats[11] = 0x84ff; dsp.macro = dsp.dcodec = 0;
    ask(ShengAudioStartInput);
    serveFor(500);
    CHECK(commands() == "+1 +2 " UP RUN && recording());
    ask(ShengAudioStopInput);
    serveFor(500);
    CHECK(commands() == "+1 +2 " UP RUN DOWN "-2 -1 " && !dsp.macro && !dsp.dcodec && regsBack());

    begin("only one of the speaker's votes was refused, and ours too: no register, no graph");
    native_audio_stats[11] = 0x8400; dsp.dcodec = 0;
    dsp.refuse = 0x0100100F; dsp.refuseOn = 2; dsp.refuseTimes = 9;
    ask(ShengAudioStartInput);
    serveFor(500);
    CHECK(commands() == "+2 " && !gTouches && !recording() && dsp.macro == 1);

    begin("three commands without an answer end it for the boot, the sound goes on");
    ask(ShengAudioStartOutput);
    serveFor(1500);
    dsp.lose = 0x01001006; dsp.loseTimes = 9;                           // the configuration, and all of it can be given back
    for (unsigned i = 0; i < 4; ++i) {
        ask(ShengAudioStartInput);
        serveFor(3000);
        ask(ShengAudioStopInput);
        serveFor(100);
    }
    CHECK(count("no answer") == 3 && count("LOCKED") >= 1 && control(16) == ENXIO && !dsp.starved && g->running && native_audio_serve[5] == 0);

    begin("no room on the link for a while: tried again, nothing lost");
    ask(ShengAudioStartOutput);
    serveFor(1500);
    ask(ShengAudioStartInput);
    dsp.noRoomUntil = gNow + 700;
    serveFor(650);
    CHECK(commands().empty() && !dsp.starved);
    serveFor(1000);
    CHECK(recording() && count("no answer") == 0 && !dsp.starved);

    for (int noToken = 0; noToken < 2; ++noToken) {
    begin("buffers that come back after the stop do not enter the next recording");
    dsp.noToken = noToken;
    dsp.returnReadsLate = true;
    ask(ShengAudioStartInput);
    serveFor(500);
    ask(ShengAudioStopInput);
    serveFor(300);
    CHECK(!recording() && upAgain());
    dsp.returnReadsLate = false;
    ask(ShengAudioStartInput);
    serveFor(1000);
    CHECK(recording() && ringGood(30000));
    ask(ShengAudioStopInput);
    serveFor(300);
    CHECK(count("stale 8,") == 1 && upAgain());
    }

    begin("a buffer from two recordings ago does not enter the third, whose own it is not");
    uint32_t then = 0;
    unsigned sent3 = 0;
    for (unsigned r = 0; r < 3; ++r) {
        ask(ShengAudioStartInput);
        serveFor(500);
        CHECK(recording() && dsp.reads.size());
        if (r == 0) then = le(dsp.reads.back().bytes.data() + 16);
        if (r == 2) for (const Packet &read : dsp.reads) {              // the addresses of now, with the token of then
            WarAnswer a = {};
            a.opcode = 0x05001005; a.token = then; a.address = le(read.bytes.data() + 24) | 1ull << 32; a.data_bytes = 960;
            const uint64_t frames = g->ctl->in_frames;
            CHECK(wuji_mic_answer(&a) == 1 && g->ctl->in_frames == frames);
            ++sent3;
        }
        serveFor(300);
        CHECK(recording());
        ask(ShengAudioStopInput);
        serveFor(300);
    }
    CHECK(sent3 && count(("stale " + std::to_string(sent3) + ",").c_str()) == 1 && upAgain());

    static const uint32_t keeps[][2] = {{0x01001010, 0x312}, {0x01001004, 0x4007}, {0x01001004, 0x4003}};
    for (const auto &k : keeps) for (int lost = 0; lost < 2; ++lost) {   // it says no, or nothing
        begin("the DSP does not take something back: said, and no second recording on top of it");
        ask(ShengAudioStartInput);
        serveFor(500);
        CHECK(recording());
        (lost ? dsp.lose : dsp.refuse) = k[0]; (lost ? dsp.loseOn : dsp.refuseOn) = k[1]; (lost ? dsp.loseTimes : dsp.refuseTimes) = 1;
        ask(ShengAudioStopInput);
        serveFor(3000);
        CHECK(!recording() && regsBack() && count("result 5,") == 1 && count("LOCKED") == 1);
        const size_t sent = dsp.all.size();
        ask(ShengAudioStartInput);
        serveFor(500);
        CHECK(!recording() && dsp.all.size() == sent && control(16) == ENXIO);
    }

    begin("an open without an answer, a close that is refused: what the DSP has is not known, the sound goes on");
    ask(ShengAudioStartOutput);
    serveFor(1500);
    dsp.lose = 0x01001000; dsp.loseOn = 0x4007; dsp.loseTimes = 1;
    dsp.refuse = 0x01001004; dsp.refuseOn = 0x4007; dsp.refuseTimes = 1;
    ask(ShengAudioStartInput);
    serveFor(3000);
    CHECK(count("no answer") == 1 && count("LOCKED") == 1 && !recording() && control(16) == ENXIO && !dsp.starved && g->running);

    begin("a stop that is refused, and its close is not: nothing is left behind, the next one records");
    dsp.lose = 0x01001002; dsp.loseOn = 0x4007; dsp.loseTimes = 1;
    dsp.refuse = 0x01001003; dsp.refuseOn = 0x4007; dsp.refuseTimes = 1;
    ask(ShengAudioStartInput);
    serveFor(3000);
    CHECK(count("refused, status") == 1 && !count("LOCKED") && !recording());
    ask(ShengAudioStopInput);
    serveFor(100);
    ask(ShengAudioStartInput);
    serveFor(500);
    CHECK(recording());

    begin("a stop in the middle of the start");
    for (unsigned ms = 1; ms < 60; ms += 2) {
        ask(ShengAudioStartInput);
        serveFor(ms);
        ask(ShengAudioStopInput);
        serveFor(200);
        CHECK(!recording() && upAgain() && regsBack());
    }

    begin("a new recording starts with an empty ring and its own counters");
    ask(ShengAudioStartInput);
    serveFor(1500);
    ask(ShengAudioStopInput);
    serveFor(300);
    const uint64_t old = micFrames();
    dsp.silentMic = true;
    ask(ShengAudioStartInput);
    serveFor(200);
    CHECK(recording() && micFrames() > old && !g->ctl->in_frames && framesNow() - micFrames() < 48 * 220);
    for (unsigned i = 0; i < kRingFrames; ++i) CHECK(!static_cast<int16_t *>(g->inRing->getBytesNoCopy())[i]);
    serveFor(2500);
    CHECK(!recording() && upAgain() && regsBack() && count("result 61,") == 1 && count("no answer") == 0 && count("no data; pins high of 64: clock 64, data 64; buffers out 0xff") == 1);
    dsp.silentMic = false;

    begin("a buffer half full; buffers refused");
    ask(ShengAudioStartInput);
    serveFor(300);
    const uint64_t frames = g->ctl->in_frames;
    dsp.shortOnce = true;
    serveFor(100);
    CHECK((g->ctl->in_frames - frames) % 480 == 240 && recording());
    for (unsigned i = 0; i < kRingFrames; ++i) CHECK(static_cast<int16_t *>(g->inRing->getBytesNoCopy())[i] != 0x7777);
    dsp.refuseReads = true;
    serveFor(500);
    CHECK(!recording() && upAgain() && regsBack() && count("short 1 bad 0") == 1 && count("result 5,") == 1);

    begin("answers that lie about address or length write nowhere");
    ask(ShengAudioStartInput);
    serveFor(300);
    for (const auto &bad : std::vector<std::vector<uint32_t>>{{0, 0xaf000000, 1, 77, 960}, {0, 0xaf00fff0, 1, 77, 960}, {0, 0xaf008001, 1, 77, 960},
                                                              {0, 0xffffffff, 1, 77, 0xffffffff}}) {
        WarAnswer a = {};
        a.opcode = 0x05001005; a.status = bad[0]; a.address = bad[1] | (uint64_t)bad[2] << 32; a.data_bytes = bad[4];
        CHECK(wuji_mic_answer(&a) == 1);
    }
    serveFor(300);
    CHECK(recording() && ringGood(20000));
    ask(ShengAudioStopInput);
    serveFor(200);
    CHECK(count("stale 4,") == 1);

    begin("a graph that starts late, then a drift of the clocks");
    dsp.startDelay = 200;                                        // must not stay in the recording's delay
    ask(ShengAudioStartInput);
    serveFor(2000);
    CHECK(framesNow() - micFrames() < 1440 && !native_audio_sync[3]);
    dsp.filledAt += 100;                                         // the DSP stops for 100 ms: the position follows, silence between
    serveFor(2000);
    CHECK(recording() && native_audio_sync[3] == 1 && framesNow() - micFrames() < 1440 && ringGood(24000));

    begin("kern.wuji_mic");
    CHECK(control(0) == EINVAL && control(3) == EINVAL && control(15) == EINVAL && control(48) == EINVAL && control(18) == EINVAL && control(20) == EINVAL && control(34) == EINVAL && control(-1) == EINVAL);
    CHECK(control(0x100) == EINVAL && control(0x101) == EINVAL && control(0x110) == EINVAL && control(0x1010) == EINVAL && control(0x120) == EINVAL);
    CHECK(gRails.empty() && !gTouches && commands().empty());
    CHECK(control(1) == 0 && commands() == UP "-312 -307 -30c " && !gTouches && upAgain());
    CHECK(control(2) == 0 && gTouches && upAgain() && regsBack() && count("mic register") >= 14);
    for (int mic : {0, 1}) {
        gStores.clear();
        const size_t from = dsp.all.size();
        CHECK(control(16 + mic) == 0 && upAgain() && regsBack());
        unsigned select = 0;
        for (const Store &w : gStores) select += w.window == 1 && w.offset == 0x100 && w.value == (0x5a000000u | (uint32_t)(mic + 1) << 4);
        uint32_t interface = 0;
        for (size_t i = from; i < dsp.all.size(); ++i) if (dsp.all[i].b < 0x1000 && dsp.all[i].b) interface = dsp.all[i].b;
        CHECK(select == 1 && interface == 0x104 && dsp.modules == 3 && dsp.channels == 1 && commands(from) == UP RUN DOWN);
    }
    CHECK(count("blocks 200, peak 2000") == 2 && count("audio: mic test") == 4);     // 2 s each
    gStuck = 1u << 16 | 0x400;
    CHECK(control(2) == EIO && count("registers wrong 1") == 1);
    gStuck = ~0u;
    CHECK(control(33) == 0);                                     // recordings of macOS: microphone 1
    ask(ShengAudioStartInput);
    serveFor(500);
    CHECK(recording() && control(16) == EBUSY && recording());
    CHECK((*(uint32_t *)(gRegs[1] + 0x100) & 0xff) == 0x20);
    sysctl_req r = {nullptr, false, 0, nullptr};
    CHECK(gOid->oid_handler(gOid, nullptr, 0, &r) == EPERM && !(gOid->oid_kind & CTLFLAG_ANYBODY) && !(gOid->oid_kind & CTLFLAG_RD));

    begin("the supplies refuse: no recording, no register, and the next request tries again");
    gRailError = EBUSY;
    ask(ShengAudioStartInput);
    serveFor(500);
    CHECK(commands().empty() && !gTouches && !recording() && control(16) == EBUSY);
    gRailError = 0;
    ask(ShengAudioStopInput);
    ask(ShengAudioStartInput);
    serveFor(500);
    CHECK(recording());

    begin("400 requests in any order and at any distance, with refusals and a full link");
    srand(34);
    for (unsigned i = 0; i < 400; ++i) {
        static const uint32_t to[4][2] = {{0x01001002, 0x4003}, {0x0100100F, 0x312}, {0x01001000, 0x4007}, {0x01001006, 0x6022}};
        const unsigned r = (unsigned)rand();
        if (r % 5 == 0) dsp.noRoomUntil = gNow + r / 5 % 50;
        if (r % 7 == 0) {dsp.refuse = to[r / 7 % 4][0]; dsp.refuseOn = to[r / 7 % 4][1]; dsp.refuseTimes = 1;}
        ask(r >> 8 & 3);
        serveFor(r >> 10 & 1 ? r >> 11 & 15 : r >> 11 & 1023);
    }
    dsp.refuseTimes = 0;
    ask(ShengAudioStopOutput);
    ask(ShengAudioStopInput);
    serveFor(8000);
    CHECK(!recording() && upAgain() && regsBack() && !g->running && !dsp.starved && native_audio_serve[5] == 0 && !g->dropped && count("no answer") == 0);
    CHECK(count("mic recording") > 20);

    begin("the thread turns every millisecond while the high-pass changes");
    ask(ShengAudioStartInput);
    for (unsigned i = 1; i < 600; ++i) at(i, [] {wuji_audio_wake();});
    serveFor(700);
    CHECK(recording() && (*(uint32_t *)(gRegs[1] + 0x404) & 0xff) == 0x20 && !(*(uint32_t *)(gRegs[1] + 0x418) & 2));

    begin("the machine's sleep in the sound's tail: all stopped at once, nothing starts in it, the sound comes back");
    ask(ShengAudioStartOutput);
    serveFor(1500);
    CHECK(wuji_audio_busy());
    ask(ShengAudioStopOutput);
    serveFor(500);
    CHECK(g->running && !wuji_audio_busy() && !wuji_audio_still());
    CHECK(!wuji_audio_sleep(3000) && wuji_audio_still() && !g->running && !dsp.graph[0].started && !dsp.graph[2].started);
    ask(ShengAudioStartOutput);
    ask(ShengAudioStartInput);
    serveFor(3000);
    CHECK(wuji_audio_still() && !g->running && !recording());
    wuji_audio_resume();
    serveFor(1500);
    CHECK(wuji_audio_woke() == 1 && g->running && recording() && !dsp.starved);
    ask(ShengAudioStopOutput);
    CHECK(wuji_audio_busy());                                    // it still records
    ask(ShengAudioStopInput);
    serveFor(300);
    CHECK(!wuji_audio_busy() && !wuji_audio_sleep(3000));

    static const uint32_t stops[][2] = {{0x4001, 1}, {0x4005, 1}, {0, 2}};   // the stream, the device, both: refused, or never answered
    for (const auto &s : stops) for (int lost = 0; lost < 2; ++lost) {
        begin("a graph of the speaker does not say that it stopped: no sleep until a later stop is answered");
        ask(ShengAudioStartOutput);
        serveFor(1500);
        ask(ShengAudioStopOutput);
        serveFor(100);
        (lost ? dsp.lose : dsp.refuse) = 0x01001003; (lost ? dsp.loseOn : dsp.refuseOn) = s[0]; (lost ? dsp.loseTimes : dsp.refuseTimes) = s[1];
        CHECK(wuji_audio_sleep(8000) == ETIMEDOUT && !wuji_audio_still() && !g->running);
        CHECK(!(lost ? dsp.loseTimes : dsp.refuseTimes));
        wuji_audio_resume();
        serveFor(500);
        CHECK(wuji_audio_woke() == 1);
        ask(ShengAudioStartOutput);
        serveFor(1500);
        ask(ShengAudioStopOutput);
        serveFor(100);
        CHECK(g->running);
        CHECK(!wuji_audio_sleep(3000) && wuji_audio_still());
    }

    begin("an amplifier that is still up: no sleep");
    gAmpsUp = 1;
    g->quiesced = false;
    CHECK(wuji_audio_sleep(3000) == ETIMEDOUT && !wuji_audio_still());

    for (int lost = 0; lost < 2; ++lost) {
        begin("a microphone that the DSP did not let go of: busy, and no sleep");
        ask(ShengAudioStartInput);
        serveFor(500);
        (lost ? dsp.lose : dsp.refuse) = 0x01001004; (lost ? dsp.loseOn : dsp.refuseOn) = 0x4003; (lost ? dsp.loseTimes : dsp.refuseTimes) = 1;
        ask(ShengAudioStopInput);
        serveFor(3000);
        CHECK(count("LOCKED") == 1 && !recording() && !wuji_mic_idle() && wuji_audio_busy());
        CHECK(wuji_audio_sleep(3000) == ETIMEDOUT && !wuji_audio_still());
    }

    begin("no test of the microphone while a sleep is on");
    wuji_sleep_hold = 1;
    CHECK(control(1) == EBUSY && control(16) == EBUSY && commands().empty() && !wuji_audio_busy());
    wuji_sleep_hold = 0;
    CHECK(control(1) == 0);

    begin("the DSP dies: no register, no command after it");
    ask(ShengAudioStartInput);
    serveFor(500);
    g->slave |= kFatal;
    const unsigned touches = gTouches;
    const size_t sent = dsp.all.size();
    serveFor(3000);
    CHECK(!recording() && gTouches == touches && dsp.all.size() == sent && control(16) == ENXIO);
}
#endif

#ifndef DP_AUDIO
int main(int argc, char **argv) {
    gVerbose = getenv("VERBOSE") != nullptr;
    if (argc == 3 && !strcmp(argv[1], "trace")) return trace((uint32_t)strtoul(argv[2], nullptr, 0));
#ifndef OLD_AUDIO
    scenarios();
    printf("wuji_mic_host: all scenarios passed\n");
#endif
    return 0;
}
#endif
