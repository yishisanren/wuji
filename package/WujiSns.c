/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* wuji's sensors live in the audio DSP (WujiSensors.c says why). This file is the way to them, on the ADSP link WujiAudio.cpp runs:
 *   IPCRTR                 the IPC router (QcomQrtr.c from UniXNU-sheng, unchanged) with the service locator; the DSP announces
 *                          service 400 (SNS_CLIENT) on it, which WujiSensors.c speaks
 *   fastrpcglink-apps-dsp  FastRPC: we attach to the DSP's sensors domain and serve its file reads. The registry (the sensors'
 *                          configuration and calibration) is on the tablet's Android partitions; the DSP asks for it file by file
 *                          (apps_std), and gets it, read-only, from an archive on the Data volume
 *                          (/private/var/ngpu/firmware/sensors/sensors_registry.bin, made by pull-registry.sh)
 *
 * Two threads. The audio thread alone touches GLINK (QcomGlink.c has no lock): its receive callback copies a message into a ring, and
 * wuji_sns_service sends what it finds in two others. The sensor thread does the rest and may wait. The rings have one writer and one
 * reader each. A full ring drops the message and counts it.
 *
 * The attach / listener / next2 sequence follows OPPO-Pad-Mini-macOS-Release board/opd2515/package/Opd2515Sensors.cpp
 * (BSD-2-Clause-Patent), the listener1 variant K1ym-UniXNU-wuji scripts/wuji_fastrpc.c (BSD-2-Clause-Patent), the SMMU context
 * WujiWifi.c (UniXNU-pudding's pudding_wifi.c). wuji's DT: qcom,fastrpc compute-cb@3 (pd-type 3), iommus <0x1005 0x80>,
 * <0x1045 0x20>, reg 5, qcom,dsp-iova-format 1.
 *
 * Every step logs one "sns:" line; a failed one stops there and kern.wuji_sns=1 goes on from it. A dead DSP, an SMMU fault, SMMU
 * registers that cannot be taken back and a lost FastRPC message under the running listener end the sensors for this boot (the
 * orientation goes back to unknown). The buffer and its tables stay mapped until the reboot: a late write of
 * the DSP must not land in somebody else's memory. Nothing is written to the tablet's storage. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>     /* xnu-12377 declares kmem_alloc_contig and KMA_* here (as WujiWifi.c) */
#include <arm/caches_internal.h>
#include "ArmSmmu4KStreams.h"
#include "QcomQrtr.h"
#include "Sm8850Platform/Sm8850GeniUart.h"   /* sm8850_apps_smmu_lock */
#include "WujiAudio.h"
#include "WujiLog.h"
#include "WujiIdle.h"
#include "WujiSensors.h"
#include "WujiSensorsCore.h"
#include "WujiSleep.h"
#include "WujiSns.h"
#include "WujiSnsCore.h"

extern ppnum_t pmap_find_phys(pmap_t, addr64_t);
extern void pmap_set_cache_attributes(ppnum_t, unsigned int);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);

#define SNS_CONST __attribute__((section("__DATA_CONST,__const")))
#define SNS_STR(id, text) static const char id[] SNS_CONST = text
SNS_STR(kBootArg, "wuji-f");
SNS_STR(kThreadName, "wuji-sns");
SNS_STR(kRouterName, "IPCRTR");
SNS_STR(kRpcName, "fastrpcglink-apps-dsp");
SNS_STR(kRegistryDir, "sensors");
SNS_STR(kRegistryName, "sensors_registry.bin");
SNS_STR(kListener, "adsp_default_listener");
SNS_STR(kListener1, "file:///libadsp_default_listener1_skel.so?adsp_default_listener1_skel_handle_invoke&_modver=1.0");
SNS_STR(kFromAudio, "avs/audio");
SNS_STR(kDomainRoot, "msm/adsp/root_pd");
SNS_STR(kDomainSensors, "msm/adsp/sensor_pd");
SNS_STR(kDomainAudio, "msm/adsp/audio_pd");
SNS_STR(kDomainOis, "msm/adsp/ois_pd");
SNS_STR(kWhySmmu, "the SMMU could not be taken back");
SNS_STR(kWhyFault, "smmu fault");
SNS_STR(kWhyLost, "a FastRPC message was lost, the listener's state is unknown");
SNS_STR(kWhyGone, "the DSP or its link is gone, or the sound did not start");
static const char *const kAudioServices[] SNS_CONST = {kFromAudio, 0};
/* the tablet's /vendor/firmware/adsp*.jsn */
static const QcomPdDomain kDomains[] SNS_CONST = {
    {kDomainRoot, 74, 0}, {kDomainSensors, 74, 0}, {kDomainAudio, 74, kAudioServices}, {kDomainOis, 74, 0},
};

enum {Router, Rpc, Channels};
enum Sleep {On, Stop, Still, Wake, Drained};                     /* Wake: until the link has been emptied; Drained: until the ring has */
enum {RecordData, RecordUp, RecordDown};                         /* rx ring kinds: this * 2 + channel */
enum Step {StepChannels = 2, StepHello, StepService, StepRegistry, StepSmmu, StepAttach, StepListener, StepFiles, StepSuid, StepSamples,
           StepOrientation};
enum {
    /* wuji's DT gives IPCRTR intents of 0x800, 0x2000 and 0x4400 bytes; the library has one size a channel. */
    RouterIntent = 4096, RouterIntents = 8, RpcIntent = 512, RpcIntents = 8, RxBytes = 65536, TxBytes = 4096, TxMax = 512,
    LocalNode = 1, LocatorPort = 1, SensorPort = 0x4001,
    /* The DSP's buffer: next2's block, then the synchronous calls' slots (a metadata page and a data page each). */
    NextPages = 16, SlotPages = 2, Slots = 8, DmaPages = NextPages + SlotPages * Slots, DmaBytes = DmaPages * 4096, TablePages = 3,
    InBytes = 16384, ReplyMax = 40960, RequestMax = 65536, ChunkMax = 3840,
    CallMs = 5000, QuietMs = 800, StaleMs = 5000, LookupMs = 2000, Lookups = 60, OpenMs = 60000, FastMs = 60000,
    Unanswered = -1000,
    LastStaticHandle = 20,                                       /* Linux FASTRPC_MAX_STATIC_HANDLE: 0, 1, 3, 7 and 8 are used here */
    LostFull = 1, LostDown = 2, LostUnsent = 4,                  /* rpc_lost */
};
#define DMA_IOVA 0x10000000u
#define SMMU_PA 0x15000000ull
#define SMMU_BYTES 0x100000u
#define FSR_FAULT 0xc00001feu
_Static_assert(4096 + 128 + ReplyMax + 128 + InBytes <= NextPages * 4096, "next2's block");
static const uint32_t kStreams[2][2] SNS_CONST = {{0x1005, 0x80}, {0x1045, 0x20}};

struct sns {
    /* the audio thread's */
    QcomGlinkChannel *channel[Channels];
    uint64_t started, fast_at;
    uint8_t scratch[TxMax];
    uint32_t callback_us, send_us, sent, send_failed;            /* the longest of each, for the state line */
    /* shared */
    WsnRing rx, tx[Channels];
    volatile uint32_t wake, serving, gone, dead, fast, command, rpc_lost;
    volatile int32_t step;
    /* the sensor thread's */
    const char *why;                                             /* set: the sensors are over for this boot */
    uint8_t up[Channels], hello, service, attached, skip, listener1, listening, in_domain, next_busy, next_done;
    uint32_t node, port, locator;
    QcomQrtr router;
    uint8_t packet[RouterIntent];
    /* FastRPC */
    uint64_t sequence, call_context, next_context;
    int32_t call_rv, next_rv;
    uint32_t call_busy, poisoned, early, late, next_offset[4], next_calls, next_errors;
    uint8_t *archive, *request, *reply;
    size_t archive_bytes;
    WsnFs fs;
    uint32_t logged[WSN_NOTES];
    uint64_t file_at, listen_at, lookup_at, fault_at;
    uint32_t lookups, recoveries, depth;
    volatile uint32_t work;                                      /* odd: a message is in hand (taken); it only goes up */
    volatile uint32_t asleep;                                    /* enum Sleep */
    volatile uint32_t turns;                                     /* the audio thread's: each took what the link had before it */
    uint32_t turn, told, woke_from, failed_before, still_at, still_work;   /* send_failed as the stop began; samples and work when it had all */
    WsnFresh fresh;
    /* SMMU */
    vm_offset_t dma, tables, smmu;
    uint64_t dma_pa, tables_pa;
    uint32_t smr[128], s2cr[128], context, gfsr;                 /* context: the bank's offset, 0 none; gfsr: as last seen */
};
static struct sns *gL;

static uint64_t nowMs(void) {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000;}
static uint32_t usSince(uint64_t t0) {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns); return (uint32_t)(ns / 1000);}
static void barrier(void) {__asm__ volatile("dsb sy" ::: "memory");}
static __attribute__((noinline)) void wakeThread(void)
{
    struct sns *l = __atomic_load_n(&gL, __ATOMIC_ACQUIRE);      /* once: wuji_sns_look comes from any thread, at any time since the boot */
    if (!l) return;
    __atomic_store_n(&l->wake, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&l->wake);
}
void wuji_sns_look(void) {wakeThread();}
static int enabled(void)
{
    uint32_t flags = 0;
    return PE_parse_boot_argn(kBootArg, &flags, sizeof flags) && (flags & WUJI_F_SENSORS);
}

/* ==== the audio thread ==== */
static void onState(void *context, QcomGlinkChannel *c, int up)
{
    const uint32_t channel = (uint32_t)(uintptr_t)context;
    if (gL->dead) return;
    WUJI_LOG("sns: channel %s up %d\n", c->name, up);
    if (channel == Rpc && !up) (void)__atomic_fetch_or(&gL->rpc_lost, LostDown, __ATOMIC_ACQ_REL);
    (void)wsn_ring_push(&gL->rx, (up ? RecordUp : RecordDown) * 2 + channel, 0, 0);
    wakeThread();
}
static void onReceive(void *context, QcomGlinkChannel *c, const uint8_t *data, uint32_t length)
{
    (void)c;
    if (gL->dead) return;
    const uint64_t t0 = mach_absolute_time();
    if (wsn_ring_push(&gL->rx, RecordData * 2 + (uint32_t)(uintptr_t)context, data, length) && (uintptr_t)context == Rpc)
        (void)__atomic_fetch_or(&gL->rpc_lost, LostFull, __ATOMIC_ACQ_REL);
    wakeThread();
    const uint32_t us = usSince(t0);
    if (us > gL->callback_us) gL->callback_us = us;
}

static void snsThread(void *, wait_result_t);

int wuji_sns_channels(QcomGlink *glink)
{
    enum {Storage = RouterIntent * RouterIntents + RpcIntent * RpcIntents};
    if (gL) return -1;
    struct sns *l = IOMallocZero(sizeof *l);
    uint8_t *rings = IOMallocData(RxBytes + 2 * TxBytes), *storage = IOMallocZeroData(Storage);
    uint8_t *request = IOMallocData(RequestMax), *reply = IOMallocData(ReplyMax);
    thread_t thread = THREAD_NULL;
    if (l && rings && storage && request && reply) {
        wsn_ring_init(&l->rx, rings, RxBytes);
        wsn_ring_init(&l->tx[Router], rings + RxBytes, TxBytes);
        wsn_ring_init(&l->tx[Rpc], rings + RxBytes + TxBytes, TxBytes);
        l->request = request; l->reply = reply;
        l->started = nowMs();
        __atomic_store_n(&gL, l, __ATOMIC_RELEASE);
        if (kernel_thread_start(snsThread, 0, &thread) == KERN_SUCCESS) {
            thread_deallocate(thread);
            const QcomGlinkClient client = {onState, onReceive};
            l->channel[Router] = qcom_glink_channel(glink, kRouterName, RouterIntent, RouterIntents, storage, &client, (void *)(uintptr_t)Router, 0);
            l->channel[Rpc] = qcom_glink_channel(glink, kRpcName, RpcIntent, RpcIntents, storage + RouterIntent * RouterIntents, &client,
                                                 (void *)(uintptr_t)Rpc, 0);
            WUJI_LOG("sns: channels registered %d %d\n", l->channel[Router] != 0, l->channel[Rpc] != 0);
            if (l->channel[Router] && l->channel[Rpc]) return 0;
            l->step = -StepChannels;
            __atomic_store_n(&l->gone, 1u, __ATOMIC_RELEASE);   /* a channel that did register keeps its storage; the thread ends */
            wakeThread();
            return -1;
        }
        l->dead = 1;
        l = 0;                                                   /* it stays: another thread may be in wakeThread with it */
    }
    if (l) IOFree(l, sizeof *l);
    if (rings) IOFreeData(rings, RxBytes + 2 * TxBytes);
    if (storage) IOFreeData(storage, Storage);
    if (request) IOFreeData(request, RequestMax);
    if (reply) IOFreeData(reply, ReplyMax);
    WUJI_LOG("sns: no memory or thread: no sensors\n");
    return -1;
}

void wuji_sns_serving(void)
{
    __atomic_store_n(&gL->serving, 1u, __ATOMIC_RELEASE);
    wakeThread();
}

void wuji_sns_service(QcomGlink *glink, int gone)
{
    struct sns *l = gL;
    if (l->dead) return;
    if (gone) {
        if (!__atomic_exchange_n(&l->gone, 1u, __ATOMIC_ACQ_REL)) wakeThread();
        return;
    }
    for (unsigned i = 0; i < Channels; ++i) {
        QcomGlinkChannel *c = l->channel[i];
        if (!c->up && !c->initiator && !c->remote_open && glink->version_agreed && nowMs() - l->started > OpenMs) {
            c->initiator = 1;
            c->open_sent = 0;
            WUJI_LOG("sns: the ADSP did not open %s: opening it\n", c->name);
        }
        for (unsigned n = 0; n < 2; ++n) {
            uint32_t kind;
            const int length = wsn_ring_peek(&l->tx[i], &kind, l->scratch, sizeof l->scratch);
            if (length < 0) break;
            const uint64_t t0 = mach_absolute_time();
            const int rc = qcom_glink_send(glink, c, l->scratch, (uint32_t)length);
            const uint32_t us = usSince(t0);
            if (us > l->send_us) l->send_us = us;
            if (rc == QcomGlinkAgain) break;
            if (rc == QcomGlinkOk) {l->sent++; wsn_ring_pop(&l->tx[i]); continue;}
            if (i == Rpc) (void)__atomic_fetch_or(&l->rpc_lost, LostUnsent, __ATOMIC_ACQ_REL);
            if (++l->send_failed <= 4) WUJI_LOG("sns: %s: %d bytes not sent (%d)\n", c->name, length, rc);
            wsn_ring_pop(&l->tx[i]);                             /* last: an empty ring means that the failure is counted (settled) */
        }
    }
    __atomic_store_n(&l->turns, l->turns + 1, __ATOMIC_RELEASE);
}

uint32_t wuji_sns_idle_ms(void)
{
    struct sns *l = gL;
    if (l->dead || l->step == -StepRegistry) return 250;         /* no registry: nothing to hurry for until kern.wuji_sns=1 finds one */
    if (!__atomic_load_n(&l->fast, __ATOMIC_ACQUIRE)) {
        l->fast_at = 0;
        return wuji_sensors_resting() && wuji_sensors_quieted() && __atomic_load_n(&l->asleep, __ATOMIC_ACQUIRE) != Wake ? 250 : 20;
    }
    if (!l->fast_at) l->fast_at = nowMs();
    return nowMs() - l->fast_at < FastMs ? 2 : 20;
}

/* ==== the sensor thread ==== */
static void reached(int step) {if (gL->step < 0 ? -gL->step <= step : gL->step < step) gL->step = step;}
static void failed(int step) {gL->step = -step;}
static int stopped(void) {return gL->dead || gL->why || __atomic_load_n(&gL->gone, __ATOMIC_ACQUIRE);}

static void forgetService(void)
{
    gL->service = gL->attached = 0;
    wuji_sensors_detach();
}
static int post(unsigned channel, const uint8_t *data, uint32_t length)
{
    if (wsn_ring_push(&gL->tx[channel], 0, data, length)) return -1;
    wuji_audio_wake();
    return 0;
}

/* ---- IPCRTR ---- */
static int routerSend(void *context, const uint8_t *packet, uint32_t length) {(void)context; return post(Router, packet, length);}
static int sensorSend(void *context, const uint8_t *message, uint32_t length)
{
    (void)context;
    return qcom_qrtr_send_data(&gL->router, SensorPort, gL->node, gL->port, message, length);
}
static void locator(void *context, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t from, const uint8_t *data, uint32_t length)
{
    (void)context;
    uint8_t answer[400];
    char name[40] = {0};
    QcomQmiMessage m;
    uint32_t size = 0;
    const uint8_t *asked = qcom_qmi_parse(data, length, &m) ? 0 : qcom_qmi_tlv(&m, 0x01, &size);
    for (uint32_t i = 0; asked && i < size && i < sizeof name - 1; ++i) name[i] = asked[i] >= 32 && asked[i] < 127 ? (char)asked[i] : 0;
    const uint32_t n = qcom_servloc_answer(kDomains, sizeof kDomains / sizeof kDomains[0], data, length, answer, sizeof answer);
    const int sent = n && !qcom_qrtr_send_data(q, port, node, from, answer, n);
    if (++gL->locator <= 8) WUJI_LOG("sns: locator asked for \"%s\" by %u:%u, answered %d\n", name, node, from, sent);
}
static void routerUp(void)
{
    gL->hello = 0;
    qcom_qrtr_init(&gL->router, LocalNode, routerSend, 0);
    (void)qcom_qrtr_add_service(&gL->router, QCOM_SERVLOC_SERVICE, QCOM_SERVLOC_INSTANCE, LocatorPort, locator, 0);
    qcom_qrtr_start(&gL->router);
}
static void routerPacket(const uint8_t *packet, uint32_t length)
{
    uint32_t node = 0, port = 0, size = 0;
    const uint8_t *data = 0;
    const int what = wsn_qrtr_peek(packet, length, WSN_QMI_SERVICE, SensorPort, &node, &port, &data, &size);
    if (what == WSN_QRTR_ADDED && (!gL->service || node != gL->node || port != gL->port)) {
        if (gL->service) forgetService();
        gL->node = node; gL->port = port; gL->service = 1;
        WUJI_LOG("sns: service 400 at %u:%u (attached to the sensors domain: %d)\n", node, port, gL->in_domain);
        reached(StepService);
    } else if (what == WSN_QRTR_REMOVED && gL->service && node == gL->node && port == gL->port) {
        WUJI_LOG("sns: service 400 withdrawn\n");
        forgetService();
    } else if (what == WSN_QRTR_DATA && gL->attached && node == gL->node && port == gL->port) {
        wuji_sensors_receive(data, size);
    }
    if (qcom_qrtr_receive(&gL->router, packet, length) && gL->router.rx_bad <= 4) WUJI_LOG("sns: bad IPCRTR packet, %u bytes\n", length);
    if (gL->hello == gL->router.hello_received) return;
    gL->hello = gL->router.hello_received;
    if (gL->hello) {
        WUJI_LOG("sns: qrtr node %u hello\n", gL->router.remote_node);
        reached(StepHello);
    } else {
        WUJI_LOG("sns: qrtr node says bye\n");
        forgetService();
    }
}

/* ---- the message pump ---- */
static void rpcAnswer(const uint8_t *data, uint32_t length)
{
    uint64_t context = 0;
    int32_t rv = 0;
    uint32_t flags = 0;
    const int kind = wsn_rpc_answer(data, length, &context, &rv, &flags);
    if (kind < 0) return;
    if (!kind) {gL->early++; return;}                            /* the DSP is about to answer: not the answer */
    if (gL->next_busy && context == (gL->next_context & ~15ull)) {gL->next_busy = 0; gL->next_done = 1; gL->next_rv = rv; return;}
    if (gL->call_busy && context == (gL->call_context & ~15ull)) {gL->call_busy = 0; gL->call_rv = rv; return;}
    if (++gL->late <= 4) WUJI_LOG("sns: late answer %#llx result %d flags %#x\n", context, rv, flags);
}
/* A message is in hand from before it leaves its ring or next_done until all that came of it is queued. One may be served inside another
 * (serveRequest, rpc, pump): the outermost counts. */
static void taken(struct sns *l) {if (!l->depth++) __atomic_store_n(&l->work, l->work + 1, __ATOMIC_RELEASE);}
static void dealt(struct sns *l) {if (!--l->depth) __atomic_store_n(&l->work, l->work + 1, __ATOMIC_RELEASE);}
/* Handles every message that has come; waits up to ms for one when there is none. */
static void pump(uint32_t ms)
{
    struct sns *l = gL;
    for (unsigned pass = 0; pass < 2; ++pass) {
        uint32_t kind = 0;
        int length, any = 0;
        while (!stopped() && (length = wsn_ring_peek(&l->rx, &kind, l->packet, sizeof l->packet)) >= 0) {
            if (!any) taken(l);
            any = 1;
            wsn_ring_pop(&l->rx);
            const unsigned channel = kind & 1;
            if (kind / 2 == RecordData) {
                if (channel == Rpc) rpcAnswer(l->packet, (uint32_t)length);
                else routerPacket(l->packet, (uint32_t)length);
                continue;
            }
            l->up[channel] = kind / 2 == RecordUp;
            if (l->up[Router] && l->up[Rpc]) reached(StepChannels);
            if (channel != Router) continue;
            if (l->up[Router]) routerUp(); else forgetService();
        }
        if (any) dealt(l);
        if (any || pass || !ms || stopped()) return;
        if (__atomic_exchange_n(&l->wake, 0u, __ATOMIC_ACQ_REL)) continue;
        assert_wait_timeout((event_t)&l->wake, THREAD_UNINT, ms, NSEC_PER_MSEC);
        if (__atomic_exchange_n(&l->wake, 0u, __ATOMIC_ACQ_REL)) clear_wait(current_thread(), THREAD_AWAKENED);
        else thread_block(THREAD_CONTINUE_NULL);
        (void)__atomic_exchange_n(&l->wake, 0u, __ATOMIC_ACQ_REL);
    }
}

/* ---- the SMMU: our own context for the DSP's sensors streams (WujiWifi.c wifi_dma_setup_locked) ---- */
static uint32_t smmuRead(uint32_t at) {const uint32_t v = *(volatile uint32_t *)(gL->smmu + at); __asm__ volatile("dsb ld" ::: "memory"); return v;}
/* Gunyah emulates the global registers and cannot decode a store of the zero register, which the compiler picks for a constant 0:
 * "r" is always a general register. */
#ifndef WUJI_SNS_HOST_TEST
static void store32(vm_offset_t at, uint32_t v) {__asm__ volatile("str %w0, [%1]" : : "r"(v), "r"(at) : "memory");}
static void store64(vm_offset_t at, uint64_t v) {__asm__ volatile("str %0, [%1]" : : "r"(v), "r"(at) : "memory");}
#endif
static void smmuWrite(uint32_t at, uint32_t v) {barrier(); store32(gL->smmu + at, v); barrier();}
static int ioRead32(void *c, size_t at, uint32_t *v) {(void)c; if (at > SMMU_BYTES - 4) return EIO; *v = smmuRead((uint32_t)at); return 0;}
static int ioWrite32(void *c, size_t at, uint32_t v) {(void)c; if (at > SMMU_BYTES - 4) return EIO; smmuWrite((uint32_t)at, v); return 0;}
static int ioRead64(void *c, size_t at, uint64_t *v) {(void)c; if (at > SMMU_BYTES - 8) return EIO; *v = *(volatile uint64_t *)(gL->smmu + at); return 0;}
static int ioWrite64(void *c, size_t at, uint64_t v)
{
    (void)c;
    if (at > SMMU_BYTES - 8) return EIO;
    barrier(); store64(gL->smmu + at, v); barrier();
    return 0;
}
static int ioBarrier(void *c) {(void)c; barrier(); return 0;}

static vm_offset_t contiguous(uint32_t bytes, uint64_t *pa)
{
    vm_offset_t va = 0;
    if (kmem_alloc_contig(kernel_map, &va, bytes, PAGE_MASK, 0, 0, KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS)
        return 0;
    *pa = ptoa_64(pmap_find_phys(kernel_pmap, va));
    return va;
}

/* Our streams and bank taken back, each step only after the one before it has read back right (ArmSmmu4KStreams.c quarantine,
 * ArmSmmu4KProgram.c disable_sync). 0, or the steps that did not: that slot stays at FAULT, its old S2CR is not written. cb 0: the bank
 * was never touched. */
static uint32_t smmuTakeBack(const ArmSmmu4KIo *io, const unsigned slot[2], const uint32_t old[2], uint32_t cb, unsigned asid)
{
    ArmSmmu4KProgramResult result = {0};
    uint32_t left = 0;
    for (unsigned s = 0; s < 2; ++s) {
        const uint32_t s2cr = 0xc00 + 4 * slot[s], smr = 0x800 + 4 * slot[s];
        smmuWrite(s2cr, 2u << 16);
        if ((smmuRead(s2cr) >> 16 & 3) != 2) {left |= 1u << 2 * s; continue;}
        smmuWrite(smr, 0);
        if (smmuRead(smr)) {left |= 2u << 2 * s; continue;}
        smmuWrite(s2cr, old[s]);
    }
    if (!cb) return left;
    /* A stream that may still reach the bank keeps its translation: with SCTLR.M clear the DSP's addresses would be physical ones. */
    if (left & 5) return left | 64;
    smmuWrite(cb, 0);
    if (smmuRead(cb)) return left | 16;
    return ArmSmmu4KSyncContextTlb(io, cb, asid, 0, 1000, &result) == ArmSmmu4KSuccess ? left : left | 32;
}

#define SMMU_STOP(reason, a, b) do {WUJI_LOG("sns: smmu: " reason "\n", a, b); return -1;} while (0)
static int smmuLocked(void)
{
    struct sns *l = gL;
    const uint32_t scr0 = smmuRead(0), id0 = smmuRead(0x20), id1 = smmuRead(0x24), id2 = smmuRead(0x28);
    l->gfsr = smmuRead(0x48);                                    /* old faults may be anybody's: only news count (smmuFault) */
    const uint32_t slots = id0 & 255, banks = id1 & 255, s2banks = id1 >> 16 & 255, page = id1 >> 31 ? 0x10000 : 0x1000;
    const uint32_t first = page << ((id1 >> 28 & 7) + 1);
    if (!(id0 >> 27 & 1) || id0 >> 8 & 1 || !slots || slots > 128 || banks > 128 || (uint64_t)first + (uint64_t)banks * page > SMMU_BYTES)
        SMMU_STOP("idr0 %#x idr1 %#x are not what this code knows", id0, id1);
    /* on, global faults reported, unmatched streams fault (ArmSmmu4KStreams.c global) */
    if ((scr0 & 0x407) != 0x406) SMMU_STOP("scr0 %#x (gfsr %#x): not on, or strangers bypass it: nothing written", scr0, l->gfsr);
    for (uint32_t i = 0; i < slots; ++i) {l->smr[i] = smmuRead(0x800 + 4 * i); l->s2cr[i] = smmuRead(0xc00 + 4 * i);}
    unsigned slot[2] = {0, 0};
    uint64_t used[4], asids[4] = {1, 0, 0, 0};                   /* ASID 0 is never ours */
    const int plan = wsn_smmu_plan(l->smr, l->s2cr, slots, kStreams, slot, used);
    if (plan) SMMU_STOP("plan %d (-1 a stream is taken, -2 no free slots) of %u slots", plan, slots);
    for (uint32_t b = s2banks; b < banks; ++b) {
        if (!(used[b / 64] >> b % 64 & 1) || !(smmuRead(first + b * page) & 1)) continue;
        uint64_t ttbr = 0;
        (void)ioRead64(0, first + b * page + 0x20, &ttbr);
        if (ttbr >> 48 < 256) asids[(ttbr >> 48) / 64] |= 1ull << (ttbr >> 48) % 64;
    }
    /* From 78 down: 79 is Wi-Fi's whichever of us comes first. At most 8 looks, none below 16: Gunyah may own others. */
    uint32_t bank = 0;
    for (uint32_t b = banks > 81 ? 78 : banks - 3, n = 0; b >= 16 && b >= s2banks && b < banks && n < 8; --b, ++n)
        if (!(used[b / 64] >> b % 64 & 1) && !(smmuRead(first + b * page) & 1)) {bank = b; break;}
    unsigned asid = 1;
    while (asid < 256 && asids[asid / 64] >> asid % 64 & 1) ++asid;
    if (!bank || asid == 256) SMMU_STOP("no free bank (%u) or ASID (%u)", bank, asid);

    static const uint8_t widths[6] SNS_CONST = {32, 36, 40, 42, 44, 48};
    const uint32_t encoding = id2 >> 4 & 15;
    const unsigned bits = encoding < 6 ? widths[encoding] : 0;
    if (!bits || (l->dma_pa + DmaBytes) >> bits || (l->tables_pa + TablePages * 4096) >> bits)
        SMMU_STOP("memory at %#llx or %#llx out of its reach", l->dma_pa, l->tables_pa);
    const ArmSmmu4KConfig config = {32, bits, l->tables_pa, DmaPages};
    /* Normal non-cacheable on both sides: this SoC has no hardware coherence for Wi-Fi either, although its DT says dma-coherent. */
    const ArmSmmu4KRange range = {DMA_IOVA, l->dma_pa, DmaBytes, ArmSmmu4KRead | ArmSmmu4KWrite, 0, 2};
    ArmSmmu4KResult built;
    const ArmSmmu4KStatus status = ArmSmmu4KBuild(&config, &range, 1, (uint64_t *)l->tables, TablePages, &built);
    if (status != ArmSmmu4KSuccess || built.start_level != 1 ||
        wsn_smmu_check_tables((const uint64_t *)l->tables, l->tables_pa, TablePages, DMA_IOVA, l->dma_pa, DmaBytes))
        SMMU_STOP("page tables: status %d, %lu pages: not what was asked for", status, built.table_pages);
    clean_dcache64(l->tables_pa, TablePages * 4096, TRUE);

    /* From here on hardware is written. Whatever is wrong afterwards: smmuTakeBack, and no sensors this boot if that fails too. */
    const uint32_t cb = first + bank * page;
    const uint32_t old[2] = {l->s2cr[slot[0]], l->s2cr[slot[1]]};
    const ArmSmmu4KIo io = {0, SMMU_BYTES, ioRead32, ioRead64, ioWrite32, ioWrite64, ioBarrier};
    const ArmSmmu4KContextConfig context = {&config, 0, &built, 0, id0, id2, asid, 0, 0, 0, 0};
    ArmSmmu4KProgramResult result = {0};
    ArmSmmu4KStatus programmed = ArmSmmu4KIoError;
    uint32_t bad = 0;
    for (unsigned s = 0; s < 2; ++s) {
        smmuWrite(0xc00 + 4 * slot[s], 2u << 16);
        if ((smmuRead(0xc00 + 4 * slot[s]) >> 16 & 3) != 2 || smmuRead(0x800 + 4 * slot[s]) >> 31) bad |= 1;
    }
    if (!bad) {
        smmuWrite(cb + 4, 0);                                    /* no qcom,actlr entry of the DT is for these streams */
        if (smmuRead(cb + 4)) bad |= 2;
    }
    if (!bad && (programmed = ArmSmmu4KProgramDisabledContext(&io, bank, &context, 1000, &result)) != ArmSmmu4KSuccess) bad |= 4;
    if (!bad) {
        const uint32_t control = smmuRead(cb) & ~(1u << 6);      /* no interrupt handler: the FSR is polled */
        smmuWrite(cb, control);
        if (smmuRead(cb) != control) bad |= 8;
    }
    for (unsigned s = 0; !bad && s < 2; ++s) {
        const uint32_t smr = 1u << 31 | kStreams[s][1] << 16 | kStreams[s][0];
        smmuWrite(0xc00 + 4 * slot[s], bank);
        if ((smmuRead(0xc00 + 4 * slot[s]) & 0x300ff) != bank) {bad |= 16; break;}
        smmuWrite(0x800 + 4 * slot[s], smr);
        if (smmuRead(0x800 + 4 * slot[s]) != smr) bad |= 32;
    }
    WUJI_LOG("sns: smmu bank %u slots %u %u asid %u: smr %#x %#x s2cr %#x %#x sctlr %#x fsr %#x gfsr %#x checks %#x (%d)\n", bank, slot[0],
             slot[1], asid, smmuRead(0x800 + 4 * slot[0]), smmuRead(0x800 + 4 * slot[1]), smmuRead(0xc00 + 4 * slot[0]),
             smmuRead(0xc00 + 4 * slot[1]), smmuRead(cb), smmuRead(cb + 0x58), l->gfsr, bad, programmed);
    if (!bad) {l->context = cb; return 0;}
    const uint32_t left = smmuTakeBack(&io, slot, old, bad >= 4 ? cb : 0, asid);
    if (left) {
        WUJI_LOG("sns: smmu NOT taken back, stopped at %#x (slot %u: 1 fault, 2 match; slot %u: 4 fault, 8 match; bank: 16 off, 32 TLB, 64 "
                 "left on): s2cr %#x %#x smr %#x %#x sctlr %#x\n", left, slot[0], slot[1], smmuRead(0xc00 + 4 * slot[0]),
                 smmuRead(0xc00 + 4 * slot[1]), smmuRead(0x800 + 4 * slot[0]), smmuRead(0x800 + 4 * slot[1]), smmuRead(cb));
        l->why = kWhySmmu;                                       /* tables and buffer stay the hardware's */
    } else {
        WUJI_LOG("sns: smmu taken back: sctlr %#x\n", smmuRead(cb));
    }
    return -1;
}
static int smmuUp(void)
{
    struct sns *l = gL;
    if (!l->smmu) {
        const vm_offset_t va = ml_io_map_unmappable((vm_offset_t)SMMU_PA, SMMU_BYTES, VM_WIMG_IO);
        if (!va || pmap_find_phys(kernel_pmap, (addr64_t)va) != (ppnum_t)atop_64(SMMU_PA)) SMMU_STOP("window not mapped (%#lx, %u)", va, 0);
        l->smmu = va;
    }
    if (!l->tables && !(l->tables = contiguous(TablePages * 4096, &l->tables_pa))) SMMU_STOP("no memory for the tables (%u %u)", TablePages, 0);
    if (!l->dma) {
        const vm_offset_t va = contiguous(DmaBytes, &l->dma_pa);
        if (!va) SMMU_STOP("no contiguous memory for the buffer (%u %u)", DmaBytes, 0);
        for (uint32_t at = 0; at < DmaBytes; at += PAGE_SIZE) pmap_set_cache_attributes((ppnum_t)atop_64(l->dma_pa + at), VM_WIMG_WCOMB);
        flush_dcache64((addr64_t)l->dma_pa, DmaBytes, TRUE);
        barrier();
        l->dma = va;
    }
    if (!sm8850_apps_smmu_lock()) SMMU_STOP("no lock (%u %u)", 0, 0);
    const int result = smmuLocked();
    sm8850_apps_smmu_unlock();
    return result;
}
/* The context's fault status, logged when there is a fault. A change of the global one is only logged: it may be another master's. */
static uint32_t smmuFault(void)
{
    const uint32_t global = smmuRead(0x48);
    if (global != gL->gfsr) WUJI_LOG("sns: smmu global fault status: gfsr %#x, was %#x\n", global, gL->gfsr);
    gL->gfsr = global;
    const uint32_t fsr = smmuRead(gL->context + 0x58) & FSR_FAULT;
    if (!fsr) return 0;
    uint64_t far = 0;
    (void)ioRead64(0, gL->context + 0x60, &far);
    WUJI_LOG("sns: smmu fault: fsr %#x far %#llx fsynr0 %#x\n", fsr, far, smmuRead(gL->context + 0x68));
    return fsr;
}

/* ---- FastRPC ---- */
/* One call and its answer: 0 with the DSP's result in *rv (outputs copied back when it is 0), or -1: not sent, or no answer in 5 s. The
 * slot of an unanswered call is never used again: the DSP may still write into it. */
static int rpc(uint32_t handle, uint32_t method, const WsnRpcArg *args, uint32_t nin, uint32_t nout, int32_t *rv)
{
    struct sns *l = gL;
    uint32_t slot = 0, offset[WSN_RPC_MAX_ARGS];
    uint8_t message[WSN_RPC_MESSAGE];
    *rv = Unanswered;
    while (slot < Slots && l->poisoned >> slot & 1) ++slot;
    if (slot == Slots || !l->up[Rpc]) return -1;
    const uint32_t at = (NextPages + slot * SlotPages) * 4096;
    uint8_t *block = (uint8_t *)l->dma + at;
    const uint32_t used = wsn_rpc_layout(block, SlotPages * 4096, DMA_IOVA + at, args, nin, nout, offset);
    if (!used) return -1;
    barrier();
    l->call_context = wsn_rpc_context(++l->sequence, slot);
    wsn_rpc_message(message, handle, method, nin, nout, l->call_context, DMA_IOVA + at, used);
    l->call_busy = 1;
    if (post(Rpc, message, sizeof message)) {l->call_busy = 0; return -1;}
    __atomic_store_n(&l->fast, 1u, __ATOMIC_RELEASE);
    const uint64_t end = nowMs() + CallMs;
    while (l->call_busy && l->up[Rpc] && !stopped() && nowMs() < end) pump(20);
    if (l->call_busy) {
        l->call_busy = 0;
        l->poisoned |= 1u << slot;
        WUJI_LOG("sns: no answer from the DSP to handle %u method %u in %u ms (smmu fsr %#x)\n", handle, method, CallMs, smmuFault());
        return -1;
    }
    *rv = l->call_rv;
    barrier();
    for (uint32_t i = nin; !*rv && i < nin + nout; ++i) if (args[i].data) memcpy(args[i].data, block + offset[i], args[i].length);
    return 0;
}

static void onFile(WsnFs *fs, unsigned what, const char *text, uint32_t a, uint32_t b)
{
    (void)fs;
    /* the first opens, and everything that is not plain success */
    if (++gL->logged[what] > (what == WSN_NOTE_OPEN ? 12u : 64u)) return;
    if (what == WSN_NOTE_OPEN) WUJI_LOG("sns: fopen ok %s (%u bytes, fd %u)\n", text, a, b);
    if (what == WSN_NOTE_MISS) WUJI_LOG("sns: miss %s (%u: 0 fopen, 1 opendir, 2 no descriptor, 3 stat)\n", text, a);
    if (what == WSN_NOTE_REFUSED_PATH) WUJI_LOG("sns: refused path %s (%u)\n", text, a);
    if (what == WSN_NOTE_REFUSED_WRITE) WUJI_LOG("sns: refused write, method %u %s\n", a, text);
    if (what == WSN_NOTE_UNSUPPORTED)
        WUJI_LOG("sns: unsupported method: handle %u method %u, %u in %u out, first in %u out %u bytes\n", a >> 24 ? a >> 24 : 1, a >> 16 & 255,
                 a >> 8 & 255, a & 255, b >> 16, b & 0xffff);
    if (what == WSN_NOTE_REMOTECTL) WUJI_LOG("sns: the DSP opens %s: handle %u\n", text, a);
}

static int loadRegistry(void)
{
    struct sns *l = gL;
    const int error = wuji_audio_file(kRegistryDir, kRegistryName, &l->archive, &l->archive_bytes);
    if (error) {
        WUJI_LOG("sns: registry %s/%s not read: error %d (write kern.wuji_sns=1 once it is there)\n", kRegistryDir, kRegistryName, error);
        return -1;
    }
    memset(&l->fs, 0, sizeof l->fs);
    l->fs.note = onFile;
    if (wsn_archive_open(&l->fs.archive, l->archive, l->archive_bytes)) {
        WUJI_LOG("sns: registry: %lu bytes, not a whole OPDSNSR2 archive\n", l->archive_bytes);
        wuji_audio_file_free(l->archive, l->archive_bytes);
        l->archive = 0;
        return -1;
    }
    WUJI_LOG("sns: registry %u files, %lu bytes\n", l->fs.archive.count, l->archive_bytes);
    return 0;
}

/* Into the DSP's sensors domain (INIT_ATTACH: handle 1, method 0, one 4-byte input, pid 0). */
static int attach(void)
{
    uint32_t client = 1;
    const WsnRpcArg in = {&client, sizeof client};
    int32_t rv = Unanswered;
    for (unsigned n = 1; n <= 3 && !stopped(); ++n) {
        const int sent = rpc(1, 0, &in, 1, 0, &rv);
        WUJI_LOG("sns: attach to the sensors domain, try %u: rv %d (%#x)\n", n, rv, rv);
        if (!sent && !rv) return 0;
        pump(500);
    }
    return -1;
}

/* next2: hands the last request's result over and waits for the next request; answered whenever the DSP has one. */
static int next(uint32_t context, uint32_t result, uint32_t length)
{
    struct sns *l = gL;
    const uint32_t words[4] = {context, result, length, InBytes};
    const WsnRpcArg args[4] = {{(void *)(uintptr_t)words, sizeof words}, {l->reply, length}, {0, 16}, {0, InBytes}};
    uint8_t message[WSN_RPC_MESSAGE];
    const uint32_t used = wsn_rpc_layout((uint8_t *)l->dma, NextPages * 4096, DMA_IOVA, args, 2, 2, l->next_offset);
    if (!used) return -1;
    barrier();
    l->next_context = wsn_rpc_context(++l->sequence, Slots);
    wsn_rpc_message(message, l->listener1 ? 7 : 3, l->listener1 ? 6 : 4, 2, 2, l->next_context, DMA_IOVA, used);
    l->next_done = 0;
    l->next_busy = 1;
    if (!post(Rpc, message, sizeof message)) return 0;
    l->next_busy = 0;
    return -1;
}

static int openRemote(uint32_t handle, uint32_t method, const char *name, uint32_t length, uint32_t *opened)
{
    uint32_t in[2] = {length, 128}, out[2] = {0, 0};
    char why[128] = {0};
    const WsnRpcArg args[4] = {{in, sizeof in}, {(void *)(uintptr_t)name, length}, {out, sizeof out}, {why, sizeof why}};
    int32_t rv = Unanswered;
    const int sent = rpc(handle, method, args, 2, 2, &rv);
    why[sizeof why - 1] = 0;
    if (sent || rv || out[1]) {
        WUJI_LOG("sns: %s not opened: rv %d, dlerror %#x %s\n", name, rv, out[1], why);
        return -1;
    }
    if (out[0] <= LastStaticHandle) {
        WUJI_LOG("sns: %s: handle %u is none a DSP hands out\n", name, out[0]);
        return -1;
    }
    *opened = out[0];
    return 0;
}
static int plain(const char *what, uint32_t handle, uint32_t method)
{
    int32_t rv = Unanswered;
    const int sent = rpc(handle, method, 0, 0, 0, &rv);
    if (!sent && !rv) return 0;
    WUJI_LOG("sns: listener %s: rv %d (%#x)\n", what, rv, rv);
    return -1;
}
/* The listener through which the DSP calls us. The old interface as OPPO's port runs it (open, register, init2), or the multi-domain
 * one in the vendor library's order (init2, open, register). */
static int listenerUp(int one)
{
    SNS_STR(kInit, "init2");
    SNS_STR(kRegister, "register");
    uint32_t opened = 0;
    gL->listener1 = (uint8_t)one;
    __atomic_store_n(&gL->rpc_lost, 0u, __ATOMIC_RELEASE);        /* what was lost before is not next2's */
    if (one) {
        if (plain(kInit, 7, 5) || openRemote(8, 2, kListener1, sizeof kListener1, &opened) || plain(kRegister, opened, 2)) return -1;
    } else {
        if (openRemote(0, 0, kListener, sizeof kListener, &opened) || plain(kRegister, opened, 0) || plain(kInit, 3, 3)) return -1;
    }
    if (next(0, UINT32_MAX, 0)) return -1;
    gL->listening = 1;
    gL->next_calls = gL->next_errors = 0;
    gL->listen_at = nowMs();
    WUJI_LOG("sns: listener ready (adsp_listener1: %d)\n", one);
    return 0;
}
static int listen(void)
{
    if (!listenerUp(0)) return 0;
    if (stopped()) return -1;
    WUJI_LOG("sns: the old listener interface failed: trying adsp_listener1\n");
    return listenerUp(1);
}

/* The DSP's request in next2's answer, served, and the next next2. */
static void serveRequest(void)
{
    struct sns *l = gL;
    __atomic_store_n(&l->next_done, 0, __ATOMIC_RELEASE);        /* after taken */
    const int32_t rv = l->next_rv;
    if (rv) {
        if (rv == 0x2e) {(void)next(0, UINT32_MAX, 0); return;}   /* AEE_EINTERRUPTED: start over */
        WUJI_LOG("sns: listener next2: rv %d (%#x) after %u requests\n", rv, rv, l->next_calls);
        if (!l->next_calls && !l->listener1) {                   /* the old interface never delivered one */
            l->listening = 0;
            if (!listenerUp(1)) return;
        } else if (++l->next_errors < 3) {
            pump(100);
            if (!next(0, UINT32_MAX, 0)) return;
        }
        l->listening = 0;
        failed(StepListener);
        return;
    }
    barrier();
    uint32_t words[4];                                           /* context, handle, scalars, bytes of input */
    memcpy(words, (const void *)(l->dma + l->next_offset[2]), sizeof words);
    uint32_t have = words[3] < InBytes ? words[3] : InBytes, length = 0, result = WSN_AEE_FAILED;
    memcpy(l->request, (const void *)(l->dma + l->next_offset[3]), have);
    while (have < words[3] && words[3] <= RequestMax) {          /* a request longer than next2's buffer: the rest in pieces */
        const uint32_t in[3] = {words[0], have, words[3] - have < ChunkMax ? words[3] - have : ChunkMax};
        uint32_t needed = 0;
        const WsnRpcArg args[3] = {{(void *)(uintptr_t)in, sizeof in}, {&needed, 4}, {l->request + have, in[2]}};
        int32_t got = 0;
        if (rpc(l->listener1 ? 7 : 3, l->listener1 ? 7 : 5, args, 1, 2, &got) || got) break;
        have += in[2];
    }
    l->next_errors = 0;
    if (++l->next_calls == 1) reached(StepFiles);
    if (have == words[3]) result = wsn_fs_call(&l->fs, words[1], words[2], l->request, have, l->reply, ReplyMax, &length);
    else WUJI_LOG("sns: request of %u bytes: only %u read, refused\n", words[3], have);
    l->file_at = nowMs();
    if (next(words[0], result, length)) {
        WUJI_LOG("sns: next2 not sent\n");
        l->listening = 0;
        failed(StepListener);
    }
}

/* Steps 5 to 8, each only when it is not done yet. */
static void setup(void)
{
    struct sns *l = gL;
    const uint64_t end = nowMs() + OpenMs + 10000;
    while (!(l->up[Router] && l->up[Rpc]) && !stopped() && nowMs() < end) pump(200);
    if (stopped()) return;
    if (!l->up[Rpc] || !l->up[Router]) {
        WUJI_LOG("sns: channels not open: IPCRTR %u FastRPC %u\n", l->up[Router], l->up[Rpc]);
        failed(StepChannels);
        return;
    }
    if (!l->archive && loadRegistry()) {failed(StepRegistry); return;}
    reached(StepRegistry);
    if (!l->context && smmuUp()) {failed(StepSmmu); return;}
    reached(StepSmmu);
    if (!l->in_domain) {
        if (attach()) {failed(StepAttach); return;}
        l->in_domain = 1;
    }
    reached(StepAttach);
    if (!l->listening && listen()) {failed(StepListener); return;}
    reached(StepListener);
}

static void report(void)
{
    const struct sns *l = gL;
    const uint32_t *n = l->fs.notes;
    WUJI_LOG("sns: step %d: up %u %u hello %u service %u attached %u listener %u, requests %u, files: opened %u read %u (%u bytes) stat %u "
             "missed %u refused %u writes %u unsupported %u\n", l->step, l->up[0], l->up[1], l->hello, l->service, l->attached, l->listening,
             l->next_calls, n[WSN_NOTE_OPEN], l->fs.reads, l->fs.read_bytes, l->fs.stats, n[WSN_NOTE_MISS], n[WSN_NOTE_REFUSED_PATH],
             n[WSN_NOTE_REFUSED_WRITE], n[WSN_NOTE_UNSUPPORTED]);
    WUJI_LOG("sns: accel %d %d %d mm/s^2, %d samples, orientation %d; early wake-ups %u, late answers %u, dead slots %#x; dropped rx %u tx %u "
             "%u; sent %u failed %u; longest callback %u us, send %u us\n", wuji_sensors_accel[0], wuji_sensors_accel[1], wuji_sensors_accel[2],
             wuji_sensors_accel[3], wuji_sensors_degrees(), l->early, l->late, l->poisoned, l->rx.dropped, l->tx[0].dropped, l->tx[1].dropped,
             l->sent, l->send_failed, l->callback_us, l->send_us);
}

/* The streams are off, by the DSP's own word: each request to stop went out and was granted, nothing was lost, and nothing the DSP said waits
 * or is in hand. next2 being out (next_busy) is how it always is. Any thread may ask: work is the same before and after, or it is no. */
static int drained(const WsnRing *r) {return __atomic_load_n(&r->head, __ATOMIC_ACQUIRE) == __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);}
static int settled(const struct sns *l)
{
    const uint32_t work = __atomic_load_n(&l->work, __ATOMIC_ACQUIRE);
    return !(work & 1) && drained(&l->rx) && !__atomic_load_n(&l->next_done, __ATOMIC_ACQUIRE) && drained(&l->tx[Router]) && drained(&l->tx[Rpc]) &&
           wuji_sensors_quieted() && l->send_failed == l->failed_before && !__atomic_load_n(&l->rpc_lost, __ATOMIC_ACQUIRE) &&
           __atomic_load_n(&l->work, __ATOMIC_ACQUIRE) == work;
}
/* The sensor client: looked for once the DSP has read its registry (it knows no sensor before), dropped when its samples stop. */
static void sensors(uint64_t now)
{
    struct sns *l = gL;
    const uint32_t asleep = __atomic_load_n(&l->asleep, __ATOMIC_ACQUIRE);
    if (asleep == Stop) {                                        /* attached stays: the messages under way are still taken */
        uint32_t stop = Stop;
        if (!l->told) l->told = wuji_sensors_resting() || !wuji_sensors_quiet();
        if (l->told && settled(l))
            (void)__atomic_compare_exchange_n(&l->asleep, &stop, (uint32_t)Still, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
        return;
    }
    if (asleep == Wake && (int32_t)(__atomic_load_n(&l->turns, __ATOMIC_ACQUIRE) - l->turn) >= 2) {
        __atomic_store_n(&l->asleep, (uint32_t)Drained, __ATOMIC_RELEASE);
        wakeThread();                                            /* what the link had is in the ring: the next pump takes it */
        return;
    }
    if (asleep == Drained) {
        wuji_sensors_detach();
        l->attached = 0;
        l->woke_from = (uint32_t)wuji_sensors_accel[3];
        __atomic_store_n(&l->asleep, (uint32_t)On, __ATOMIC_RELEASE);
    } else if (asleep) {
        return;
    }
    const int dark = wuji_dark(32);
    if (wuji_sensors_resting()) {
        if (dark) {
            if (!l->told) l->told = !wuji_sensors_quiet();       /* there was no room for it */
            return;
        }
        wuji_sensors_detach();                                   /* lit: looked up anew at once, below, as after the machine's sleep */
        l->attached = 0;
    }
    /* the DSP asks for hundreds of files in a row; quiet for a while means done. Without any request for 10 s: ask anyway. */
    const int quiet = l->listening && (l->next_calls ? now - l->file_at >= QuietMs : now - l->listen_at >= 10000);
    if (!l->attached) {
        if (!l->service || !(quiet || l->skip)) return;
        report();
        if (wuji_sensors_attach(sensorSend, 0)) return;
        l->attached = 1;
        l->lookups = 1;
        l->lookup_at = now;
        l->fresh = (WsnFresh){0, 0};
        return;
    }
    if (!wuji_sensors_streaming()) {
        if (now - l->lookup_at < LookupMs || l->lookups > Lookups) return;
        l->lookup_at = now;
        if (++l->lookups <= Lookups) {wuji_sensors_lookup(); return;}
        WUJI_LOG("sns: no accelerometer after %u lookups: the DSP knows none (kern.wuji_sns=1 asks again)\n", Lookups);
        report();
        failed(StepSuid);
        return;
    }
    reached(StepSuid);
    const uint32_t samples = (uint32_t)wuji_sensors_accel[3];
    if (l->fresh.at && samples != l->fresh.samples) {
        reached(StepSamples);
        if (dark) {                                              /* only now: who waits for a sample (wuji_sns_woke) has it */
            l->told = !wuji_sensors_rest();
            return;
        }
    }
    if (wuji_sensors_degrees() >= 0) reached(StepOrientation);
    if (!wsn_stream_stale(&l->fresh, samples, now, StaleMs)) return;
    if (++l->recoveries <= 8) WUJI_LOG("sns: no samples for %u ms (%u so far): orientation unknown, looking again\n", StaleMs, samples);
    wuji_sensors_detach();
    l->attached = 0;
}

static void command(uint32_t c)
{
    struct sns *l = gL;
    WUJI_LOG("sns: command %u at step %d\n", c, l->step);
    if (c == 3) {report(); return;}
    if (c >= 16) {wuji_sensors_set_axes(c - 16); return;}
    if (c == 2) l->skip = 1;
    wuji_sensors_detach();
    l->attached = 0;
    if (c == 1 && !l->listening) setup();
}

static void snsThread(void *unused, wait_result_t result)
{
    (void)unused; (void)result;
    struct sns *l = gL;
    thread_set_thread_name(current_thread(), kThreadName);
    /* the router answers from the start (the DSP's domains wait for the locator); FastRPC and the SMMU wait for the sound */
    while (!__atomic_load_n(&l->serving, __ATOMIC_ACQUIRE) && !stopped()) pump(1000);
    if (!stopped()) setup();
    while (!stopped()) {
        const uint64_t now = nowMs();
        __atomic_store_n(&l->fast, (uint32_t)(l->listening && l->next_calls && now - l->file_at < 1000), __ATOMIC_RELEASE);
        pump(wuji_sensors_resting() && !__atomic_load_n(&l->asleep, __ATOMIC_ACQUIRE) ? 1000 : 100);
        const uint32_t lost = l->listening ? __atomic_load_n(&l->rpc_lost, __ATOMIC_ACQUIRE) : 0;
        if (lost) {                                              /* it may have been next2's answer: its pages stay as they are */
            WUJI_LOG("sns: FastRPC message lost: %#x (1 receive ring full, 2 channel down, 4 not sent), next2 pending %u\n", lost, l->next_busy);
            l->why = kWhyLost;
            break;
        }
        if (l->next_done) {taken(l); serveRequest(); dealt(l);}
        const uint32_t c = __atomic_exchange_n(&l->command, 0u, __ATOMIC_ACQ_REL);
        if (c) command(c);
        sensors(nowMs());
        if (l->context && now - l->fault_at >= 2000) {
            l->fault_at = now;
            if (smmuFault()) l->why = kWhyFault;
        }
    }
    __atomic_store_n(&l->dead, 1u, __ATOMIC_RELEASE);
    forgetService();
    if (l->step > 0) l->step = -l->step;
    WUJI_LOG("sns: stopped for this boot (%s): orientation unknown\n", l->why ? l->why : kWhyGone);
    report();
}

/* ==== kern.wuji_sns ==== */
int wuji_sns_step(int *step)
{
    if (!enabled()) return ENOTSUP;
    *step = gL ? gL->step : 0;
    return 0;
}
int wuji_sns_command(int c)
{
    if (!enabled()) return ENOTSUP;
    if (!gL) return EAGAIN;
    if (!((c >= 1 && c <= 3) || (c >= 16 && c <= 23))) return EINVAL;
    if (gL->dead) return ENXIO;
    if (c < 3 && wuji_sleep_holds()) return EBUSY;
    __atomic_store_n(&gL->command, (uint32_t)c, __ATOMIC_RELEASE);
    wakeThread();
    return 0;
}

/* ==== the machine's sleep ==== */
int wuji_sns_sleep(uint32_t limit_ms)
{
    struct sns *l = gL;
    if (!enabled()) return ENOTSUP;
    if (!l) return EAGAIN;
    if (l->dead) return ENXIO;
    if (!l->attached || !wuji_sensors_streaming()) return EAGAIN;
    l->told = 0;
    l->failed_before = l->send_failed;
    __atomic_store_n(&l->asleep, (uint32_t)Stop, __ATOMIC_RELEASE);
    wakeThread();
    int32_t seen = wuji_sensors_accel[3];
    uint32_t quiet = 0;
    for (const uint64_t until = nowMs() + limit_ms; nowMs() < until;) {
        IOSleep(20);
        if (l->dead) return EIO;
        const int32_t now = wuji_sensors_accel[3];
        const uint32_t work = __atomic_load_n(&l->work, __ATOMIC_ACQUIRE);
        quiet = __atomic_load_n(&l->asleep, __ATOMIC_ACQUIRE) == Still && now == seen && work == l->still_work && settled(l) ? quiet + 20 : 0;
        seen = now;
        l->still_work = work;
        l->still_at = (uint32_t)now;
        if (quiet >= 300) return 0;
    }
    return ETIMEDOUT;
}
int wuji_sns_still(void)
{
    const struct sns *l = gL;
    return l && !l->dead && __atomic_load_n(&l->asleep, __ATOMIC_ACQUIRE) == Still && settled(l) && (uint32_t)wuji_sensors_accel[3] == l->still_at &&
           __atomic_load_n(&l->work, __ATOMIC_ACQUIRE) == l->still_work;             /* nothing has come since, not even if it is dealt with */
}
void wuji_sns_wake(void)
{
    struct sns *l = gL;
    if (!l || l->dead || !__atomic_load_n(&l->asleep, __ATOMIC_ACQUIRE)) return;
    l->turn = __atomic_load_n(&l->turns, __ATOMIC_ACQUIRE);
    __atomic_store_n(&l->asleep, (uint32_t)Wake, __ATOMIC_RELEASE);
    wuji_audio_wake();
    wakeThread();
}
int wuji_sns_woke(void)
{
    const struct sns *l = gL;
    if (!l || l->dead) return -1;
    return !__atomic_load_n(&l->asleep, __ATOMIC_ACQUIRE) && wuji_sensors_streaming() && (uint32_t)wuji_sensors_accel[3] != l->woke_from;
}
