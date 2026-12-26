#!/usr/bin/env python3
"""Host test for en0 pull model (wuji-en0-pull=1, work/t480):
  - Real patched Ath12kWifi src/nw_mainline.c + include/nw_abi.h (via patches/Ath12kWifi/apply.py --src-only)
  - Real ShengEthernet.cpp pull-model methods and WifiNet.cpp TX/RX/park/link/stats paths
  - Faithful IONetworkInterface pull model matching IONetworkInterface.cpp & 26C5035r binary
  - Full 8 Events x 5 States matrix with per-cell hit counts
  - Default-off zero-regression, awdl0 isolation, WujiCell isolation, unsigned underflow bounds,
    opackets/obytes/ipackets/ibytes/wuji_wifi_bytes() exact 1x accounting, multi-threaded race stress
  - FAST=1 builds with -Os; default builds with ASan + UBSan (-fno-sanitize-recover=all)
  - --break mutates 14 critical invariants across ShengEthernet.cpp, WifiNet.cpp, and src-0007-tx-room.patch
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
COMP = Path(os.environ.get("ATH12K_WIFI_DIR") or (ROOT.parent / "comp")).resolve()
FAST = bool(os.environ.get("FAST"))


def body_of(text, start):
    at = text.rindex("\n", 0, text.index(start)) + 1
    line = text[at:text.index("\n", at)]
    indent = line[:len(line) - len(line.lstrip())]
    return text[at:text.index(f"\n{indent}}}\n", at) + len(indent) + 3]


MAINLINE_UNIT = r'''
#include "nw_mainline.c"

/* Minimal Linux/driver stubs for standalone nw_mainline.c execution */
struct nw_wifi_events nw_events;
struct nw_wifi_stats nw_wifi_stats;
struct workqueue_struct *system_bh_wq = (struct workqueue_struct *)1;

static uint64_t g_test_now_ms = 1000;
static struct net_device g_primary_dev;
static int g_xmit_frames = 0;
static size_t g_xmit_bytes = 0;
static int g_power_calls = 0;
static int g_last_power = 1;
static int g_work_queued = 0;

void nw_wifi_set_events(const struct nw_wifi_events *ev) {
    if (ev) nw_events = *ev;
    else memset(&nw_events, 0, sizeof(nw_events));
}
void *lx_alloc(size_t n, int zero) { (void)zero; return calloc(1, n ? n : 1); }
void lx_free(const void *p) { free((void *)p); }
void lx_log(int level, const char *fmt, ...) { (void)level; (void)fmt; }
u64 lx_now_ms(void) { return g_test_now_ms; }
u64 lx_now_ns(void) { return g_test_now_ms * 1000000ULL; }
u64 lx_boottime_ns(void) { return g_test_now_ms * 1000000ULL; }
void lx_spin_enter(void) {}
void lx_spin_leave(void) {}
void lx_rcu_read_lock(void) {}
void lx_rcu_read_unlock(void) {}
void lx_bug(const char *f, int l) { fprintf(stderr, "lx_bug %s:%d\n", f, l); abort(); }
int lx_queue_work_on(struct workqueue_struct *wq, struct work_struct *w) {
    (void)wq; (void)w; g_work_queued++; return 1;
}
bool lx_cancel_work_sync(struct work_struct *w) { (void)w; return false; }

struct sk_buff *alloc_skb(unsigned int size, gfp_t gfp) {
    (void)gfp;
    struct sk_buff *s = (struct sk_buff *)calloc(1, sizeof(*s));
    if (!s) return NULL;
    s->head = (unsigned char *)calloc(1, size + 64u);
    if (!s->head) { free(s); return NULL; }
    s->data = s->head;
    s->tail = s->head;
    s->end = s->head + size + 64u;
    return s;
}
void kfree_skb(struct sk_buff *s) { if (!s) return; free(s->head); free(s); }
int skb_copy_bits(const struct sk_buff *s, int off, void *to, int len) {
    if (!s || off < 0 || len < 0 || (unsigned)(off + len) > s->len) return -EINVAL;
    memcpy(to, s->data + off, (size_t)len);
    return 0;
}
int skb_linearize(struct sk_buff *s) { (void)s; return 0; }
int skb_csum_hwoffload_help(struct sk_buff *s, netdev_features_t f) { (void)s; (void)f; return 0; }
int dev_queue_xmit(struct sk_buff *s) {
    if (s) { g_xmit_frames++; g_xmit_bytes += s->len; kfree_skb(s); }
    return 0;
}

void cfg80211_bss_expire(struct cfg80211_registered_device *r) { (void)r; }
const struct element *cfg80211_find_elem_match(u8 id, const u8 *ies, unsigned int len, const u8 *m, unsigned int ml, unsigned int mo) {
    (void)id; (void)ies; (void)len; (void)m; (void)ml; (void)mo; return NULL;
}
unsigned int ieee80211_get_num_supported_channels(struct wiphy *w) { (void)w; return 1; }
struct ieee80211_hw *wiphy_to_ieee80211_hw(struct wiphy *w) { (void)w; return NULL; }
void nw_wifi_hw_ready(struct ieee80211_hw *hw) { (void)hw; }

void nw_awdl_bridge_init(void) {}
void nw_awdl_bridge_shutdown(void) {}
void nw_awdl_bridge_step(void) {}
void nw_awdl_bridge_drain_scan_events(void) {}
void nw_awdl_bridge_radio_off(void) {}
int nw_awdl_bridge_pending(void) { return 0; }
unsigned nw_awdl_bridge_next_wait_ms(unsigned m) { return m; }
void nw_awdl_bridge_preempt_roc(enum nw_roc_end_reason r) { (void)r; }
void nw_awdl_bridge_quiesce_p2p_device(enum nw_roc_end_reason r) { (void)r; }
void nw_awdl_ring_joined(void) {}
void nw_awdl_rx_hook_unbind(struct nw_awdl_rx_ring *p) { (void)p; }
void nw_roc_init(struct nw_roc_engine *e, const struct nw_roc_ops *a, void *b) { (void)e; (void)a; (void)b; }
int nw_roc_preempt(struct nw_roc_engine *e, enum nw_roc_end_reason r) { (void)e; (void)r; return 0; }
uint32_t nw_roc_tick(struct nw_roc_engine *e, uint64_t now) { (void)e; (void)now; return 0; }
uint32_t nw_roc_next_wait_ms(const struct nw_roc_engine *e, uint64_t now) { (void)e; (void)now; return 1000; }
int nw_vdev_table_init(struct nw_vdev_table *t, const uint8_t m[6], uint8_t f) { (void)t; (void)m; (void)f; return 0; }
void nw_vdev_set_primary_state(struct nw_vdev_table *t, bool c, uint32_t f) { (void)t; (void)c; (void)f; }

static struct nw_cfg80211_observer g_obs;
void nw_cfg80211_observe(const struct nw_cfg80211_observer *o) { if (o) g_obs = *o; }
struct net_device *nw_cfg80211_primary(void) { return &g_primary_dev; }
int nw_cfg80211_begin_attempt(void) { return 0; }
int nw_cfg80211_set_power(int on) { g_power_calls++; g_last_power = on; g_primary_dev.flags = on ? IFF_UP : 0; g_primary_dev.running = !!on; return 0; }
int nw_cfg80211_event_begin(struct nw_control_builder *b, void *bytes, size_t size, unsigned op, int st) {
    (void)b; (void)bytes; (void)size; (void)op; (void)st; return 0;
}
int nw_cfg80211_event_send(struct nw_control_builder *b) { (void)b; return 0; }
const void *nw_control_get(const struct nw_control_view *v, unsigned a, size_t *l) { (void)v; (void)a; if (l) *l = 0; return NULL; }
int nw_control_get_u32(const struct nw_control_view *v, unsigned a, uint32_t *out) { (void)v; (void)a; if (out) *out = 0; return -ENOENT; }
int nw_control_put(struct nw_control_builder *b, unsigned a, const void *p, size_t l) { (void)b; (void)a; (void)p; (void)l; return 0; }
int nw_control_put_u32(struct nw_control_builder *b, unsigned a, uint32_t v) { (void)b; (void)a; (void)v; return 0; }

/* White-box hooks for host test */
void test_ml_reset(void) {
    nw_mainline_shutdown();
    g_xmit_frames = 0; g_xmit_bytes = 0; g_power_calls = 0; g_last_power = 1; g_work_queued = 0;
    memset(&g_primary_dev, 0, sizeof(g_primary_dev));
    g_primary_dev.flags = IFF_UP;
    g_primary_dev.running = true;
    g_primary_dev.needed_headroom = 32;
    g_primary_dev.needed_tailroom = 16;
    if (nw_mainline_init() != 0) abort();
}
void test_ml_set_state(unsigned st) {
    lx_shared_spin_lock(&boundary_lock);
    status.state = st;
    if (st == NW_STA_UP) { radio.enabled = true; radio.pending = false; ui.operation = 0; }
    lx_shared_spin_unlock(&boundary_lock);
}
unsigned test_ml_get_state(void) {
    lx_shared_spin_lock(&boundary_lock);
    unsigned s = status.state;
    lx_shared_spin_unlock(&boundary_lock);
    return s;
}
void test_ml_set_ring_counts(unsigned count, unsigned bytes, int null_ring) {
    static struct tx_slot *saved_ring = NULL;
    lx_shared_spin_lock(&boundary_lock);
    if (null_ring) { if (tx_ring) saved_ring = tx_ring; tx_ring = NULL; }
    else if (!tx_ring && saved_ring) { tx_ring = saved_ring; saved_ring = NULL; }
    tx_count = count;
    tx_bytes = bytes;
    lx_shared_spin_unlock(&boundary_lock);
}
void test_ml_get_ring_counts(unsigned *count, unsigned *bytes, int *waits) {
    lx_shared_spin_lock(&boundary_lock);
    if (count) *count = tx_count;
    if (bytes) *bytes = tx_bytes;
    if (waits) *waits = tx_waits ? 1 : 0;
    lx_shared_spin_unlock(&boundary_lock);
}
void test_ml_drain_one_batch(void) { transmit(); }
void test_ml_drain_all(void) { while (nw_mainline_tx_pending()) transmit(); }
void test_ml_sim_connect_up(void) {
    struct nw_control_view v; memset(&v, 0, sizeof(v));
    lx_shared_spin_lock(&boundary_lock);
    radio.enabled = true; radio.pending = false; ui.operation = 0;
    lx_shared_spin_unlock(&boundary_lock);
    event(NW_CONTROL_SET_PORT, 1, &v);
}
void test_ml_sim_supplicant_exit(void) {
    /* Mirrors nw_cfg80211_control.c: closed() -> dev_close() -> NW_CONTROL_DISCONNECTED */
    struct nw_control_view v; memset(&v, 0, sizeof(v));
    lx_shared_spin_lock(&boundary_lock);
    radio.pending = false; ui.operation = 0;
    lx_shared_spin_unlock(&boundary_lock);
    event(NW_CONTROL_DISCONNECTED, 0, &v);
}
int test_ml_xmit_frames(void) { return g_xmit_frames; }
size_t test_ml_xmit_bytes(void) { return g_xmit_bytes; }
unsigned test_ml_ring_slots(void) { return NW_TX_RING_SLOTS; }
unsigned test_ml_max_bytes(void) { return NW_TX_MAX_BYTES; }
'''


HARNESS = r'''
#include <atomic>
#include <cassert>
#include <cerrno>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

extern "C" {
#include "nw_abi.h"
unsigned nw_wifi_tx_room(void);
void nw_wifi_set_tx_room(void (*cb)(void));
void nw_mainline_shutdown(void);
void test_ml_reset(void);
void test_ml_set_state(unsigned st);
unsigned test_ml_get_state(void);
void test_ml_set_ring_counts(unsigned count, unsigned bytes, int null_ring);
void test_ml_get_ring_counts(unsigned *count, unsigned *bytes, int *waits);
void test_ml_drain_one_batch(void);
void test_ml_drain_all(void);
void test_ml_sim_connect_up(void);
void test_ml_sim_supplicant_exit(void);
int test_ml_xmit_frames(void);
size_t test_ml_xmit_bytes(void);
unsigned test_ml_ring_slots(void);
unsigned test_ml_max_bytes(void);
}

#define CHECK(cond) do { \
    ++g_checks; \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static int g_checks = 0;

/* ---- Fake XNU / IOKit mbuf + ifnet + IONetworkInterface pull model ---- */
struct FakeMbuf {
    std::vector<uint8_t> data;
    size_t head_off = 0;
    FakeMbuf *nextpkt = nullptr;
    uint32_t csum_req = 0;
    bool freed = false;
};
typedef FakeMbuf *mbuf_t;
typedef int IOReturn;
typedef uint32_t UInt32;
typedef uint32_t IOOptionBits;
typedef int errno_t;
typedef uint32_t mbuf_csum_request_flags_t;

enum {
    kIOReturnSuccess = 0,
    kIOReturnError = -536870212,
    kIOReturnNoResources = -536870198,
    kIOReturnOffline = -536870185,
    kIOReturnNoFrames = -536870160,
};
enum {
    MBUF_CSUM_REQ_TCP = 1, MBUF_CSUM_REQ_UDP = 2,
    MBUF_CSUM_REQ_TCPIPV6 = 4, MBUF_CSUM_REQ_UDPIPV6 = 8,
    DLT_EN10MB = 1,
};

static std::atomic<int> g_live_mbufs{0};
static mbuf_t alloc_test_mbuf(size_t len, uint8_t tag = 0x5a) {
    auto *m = new FakeMbuf();
    m->data.assign(len, tag);
    if (len >= 14) { m->data[12] = 0x08; m->data[13] = 0x00; }
    g_live_mbufs.fetch_add(1, std::memory_order_relaxed);
    return m;
}
static size_t mbuf_pkthdr_len(mbuf_t m) { return m->data.size() - m->head_off; }
static size_t mbuf_len(mbuf_t m) { return m->data.size() - m->head_off; }
static void *mbuf_data(mbuf_t m) { return m->data.data() + m->head_off; }
static mbuf_t mbuf_nextpkt(mbuf_t m) { return m->nextpkt; }
static void mbuf_setnextpkt(mbuf_t m, mbuf_t n) { m->nextpkt = n; }
static void mbuf_get_csum_requested(mbuf_t m, mbuf_csum_request_flags_t *req, uint32_t *val) { *req = m->csum_req; *val = 0; }
static int mbuf_copydata(mbuf_t m, size_t off, size_t len, void *dst) {
    if (off + len > mbuf_len(m)) return EINVAL;
    memcpy(dst, m->data.data() + m->head_off + off, len);
    return 0;
}
static void mbuf_freem(mbuf_t m) {
    if (!m) return;
    assert(!m->freed && "double free mbuf");
    m->freed = true;
    g_live_mbufs.fetch_sub(1, std::memory_order_relaxed);
    delete m;
}
static void freePacket(mbuf_t m) { mbuf_freem(m); }

struct ifnet_stats_param {
    uint64_t packets_in = 0, bytes_in = 0, errors_in = 0;
    uint64_t packets_out = 0, bytes_out = 0, errors_out = 0;
};
struct ifnet_stat_increment_param {
    uint32_t packets_in = 0, bytes_in = 0, errors_in = 0;
    uint32_t packets_out = 0, bytes_out = 0, errors_out = 0;
};
struct FakeIfnet {
    std::mutex mu;
    ifnet_stats_param stats{};
    bool compat_rx_active = false; /* true once FlowSwitch/nx_netif_compat_receive attaches */
};
typedef FakeIfnet *ifnet_t;

static void ifnet_stat(ifnet_t ifp, struct ifnet_stats_param *out) {
    std::lock_guard<std::mutex> lk(ifp->mu);
    *out = ifp->stats;
}
static void ifnet_stat_increment_out(ifnet_t ifp, uint32_t pkts, uint32_t bytes, uint32_t errs) {
    std::lock_guard<std::mutex> lk(ifp->mu);
    ifp->stats.packets_out += pkts;
    ifp->stats.bytes_out += bytes;
    ifp->stats.errors_out += errs;
}
static void ifnet_stat_increment_in(ifnet_t ifp, uint32_t pkts, uint32_t bytes, uint32_t errs) {
    std::lock_guard<std::mutex> lk(ifp->mu);
    ifp->stats.packets_in += pkts;
    ifp->stats.bytes_in += bytes;
    ifp->stats.errors_in += errs;
}
static errno_t ifnet_input(ifnet_t ifp, mbuf_t head, void *) {
    uint32_t cnt = 0, bytes = 0;
    for (mbuf_t m = head; m;) {
        mbuf_t next = mbuf_nextpkt(m);
        cnt++;
        bytes += static_cast<uint32_t>(mbuf_pkthdr_len(m));
        mbuf_setnextpkt(m, nullptr);
        mbuf_freem(m);
        m = next;
    }
    /* Mirrors nx_netif_compat_receive() (nx_netif_compat.c:1173) vs dlil_input_sync skipping stats */
    if (ifp->compat_rx_active) ifnet_stat_increment_in(ifp, cnt, bytes, 0);
    return 0;
}

/* IOLock wrapper */
struct IOLock { std::mutex m; };
static std::atomic<int> g_live_locks{0};
static IOLock *IOLockAlloc() { g_live_locks.fetch_add(1); return new IOLock(); }
static void IOLockFree(IOLock *l) { g_live_locks.fetch_sub(1); delete l; }
static void IOLockLock(IOLock *l) { l->m.lock(); }
static void IOLockUnlock(IOLock *l) { l->m.unlock(); }

/* Boot arg hook */
static bool g_boot_pull_present = false;
static unsigned g_boot_pull_value = 0;
static bool PE_parse_boot_argn(const char *name, void *out, size_t sz) {
    if (!strcmp(name, "wuji-en0-pull") && g_boot_pull_present && sz == sizeof(unsigned)) {
        *static_cast<unsigned *>(out) = g_boot_pull_value;
        return true;
    }
    return false;
}

/* Faithful IONetworkInterface pull model matching IONetworkInterface.cpp & 26C5035r */
struct ShengEthernet;
struct IONetworkInterface {
    enum {
        kTxThreadStateInit = 0x001,
        kTxThreadStateStop = 0x100,
        kTxThreadStateHalted = 0x800,
        kTxThreadStatePurge = 0x1000,
    };
    enum { kTxThreadWakeupEnable = 1u, kTxThreadWakeupSignal = 2u, kTxThreadWakeupMask = 3u };

    FakeIfnet ifnet{};
    ShengEthernet *driver = nullptr;
    std::mutex priv_mu;
    std::condition_variable priv_cv;
    std::mutex sndq_mu;
    std::deque<mbuf_t> sndq;

    uint32_t tx_thread_state = kTxThreadStateInit | kTxThreadStateHalted;
    uint32_t tx_thread_flags = 0;
    bool config_frozen = false;
    bool config_tx_pull = false;
    bool fail_configure_pull = false;
    bool in_output_start = false;

    /* Untouched _driverStats exactly as in IONetworkInterface.cpp:2608-2624 */
    uint32_t driver_output_packets = 0, last_driver_output_packets = 0;
    uint32_t driver_output_errors = 0, last_driver_output_errors = 0;

    int configure_pull_calls = 0;
    int start_thread_calls = 0;
    int stop_thread_calls = 0;
    int flush_queue_calls = 0;
    int signal_thread_calls = 0;
    int output_start_calls = 0;
    int output_start_while_halted = 0;
    int purged_packets = 0;
    int ifnet_start_kicks = 0;

    IOReturn configureOutputPullModel(uint32_t, IOOptionBits, uint32_t, uint32_t, uint32_t) {
        configure_pull_calls++;
        if (config_frozen || fail_configure_pull) return kIOReturnError;
        config_tx_pull = true;
        return kIOReturnSuccess;
    }
    void purge_sndq() {
        std::deque<mbuf_t> drop;
        { std::lock_guard<std::mutex> lk(sndq_mu); drop.swap(sndq); }
        for (mbuf_t m : drop) { purged_packets++; mbuf_freem(m); }
    }
    size_t sndq_len() {
        std::lock_guard<std::mutex> lk(sndq_mu);
        return sndq.size();
    }
    bool is_halted() {
        std::lock_guard<std::mutex> lk(priv_mu);
        return (tx_thread_state & kTxThreadStateHalted) != 0;
    }
    void enqueue(mbuf_t m) {
        { std::lock_guard<std::mutex> lk(sndq_mu); sndq.push_back(m); }
        kick_if_start();
    }
    void kick_if_start() {
        ifnet_start_kicks++;
        run_if_start_once();
    }
    void run_if_start_once();

    IOReturn dequeueOutputPackets(uint32_t maxCount, mbuf_t *packetHead) {
        if (!maxCount || !packetHead) return kIOReturnError;
        *packetHead = nullptr;
        mbuf_t head = nullptr, tail = nullptr;
        uint32_t bytes = 0, cnt = 0;
        {
            std::lock_guard<std::mutex> lk(sndq_mu);
            while (cnt < maxCount && !sndq.empty()) {
                mbuf_t m = sndq.front(); sndq.pop_front();
                mbuf_setnextpkt(m, nullptr);
                if (tail) mbuf_setnextpkt(tail, m); else head = m;
                tail = m;
                cnt++;
                bytes += static_cast<uint32_t>(mbuf_pkthdr_len(m));
            }
        }
        if (!cnt) return kIOReturnNoFrames;
        /* Exact 26C5035r / IONetworkInterface.cpp:2682-2685 behavior:
           txPackets = delta(_driverStats.outputPackets) == 0, txByteCount = bytes! */
        uint32_t txPackets = driver_output_packets - last_driver_output_packets;
        last_driver_output_packets = driver_output_packets;
        uint32_t txErrors = driver_output_errors - last_driver_output_errors;
        last_driver_output_errors = driver_output_errors;
        ifnet_stat_increment_out(&ifnet, txPackets, bytes, txErrors);
        *packetHead = head;
        return kIOReturnSuccess;
    }
    void signalOutputThread() {
        signal_thread_calls++;
        uint32_t old = __atomic_fetch_or(&tx_thread_flags, kTxThreadWakeupSignal, __ATOMIC_ACQ_REL);
        bool skip = false;
        { std::lock_guard<std::mutex> lk(priv_mu); skip = (tx_thread_state & kTxThreadStateInit) != 0; }
        if (skip) return;
        if ((old & kTxThreadWakeupMask) == kTxThreadWakeupEnable) kick_if_start();
    }
    IOReturn startOutputThread() {
        start_thread_calls++;
        bool do_start = false, do_purge = false;
        {
            std::lock_guard<std::mutex> lk(priv_mu);
            do_purge = (tx_thread_state & kTxThreadStatePurge) != 0;
            tx_thread_state &= ~kTxThreadStatePurge;
            const uint32_t mask = kTxThreadStateHalted | kTxThreadStateStop;
            if (tx_thread_state & mask) {
                tx_thread_state &= ~mask;
                if (!(tx_thread_state & kTxThreadStateInit)) do_start = true;
            }
        }
        if (do_start) {
            if (do_purge) purge_sndq();
            kick_if_start();
        }
        return kIOReturnSuccess;
    }
    IOReturn stopOutputThread() {
        stop_thread_calls++;
        std::unique_lock<std::mutex> lk(priv_mu);
        tx_thread_state &= ~kTxThreadStatePurge;
        if (!(tx_thread_state & kTxThreadStateHalted)) {
            if (tx_thread_state & kTxThreadStateInit) {
                tx_thread_state |= kTxThreadStateHalted;
            } else {
                tx_thread_state |= kTxThreadStateStop;
                while (in_output_start) priv_cv.wait(lk);
                tx_thread_state &= ~kTxThreadStateStop;
                tx_thread_state |= kTxThreadStateHalted;
            }
        }
        return kIOReturnSuccess;
    }
    void flushOutputQueue() {
        flush_queue_calls++;
        {
            std::lock_guard<std::mutex> lk(priv_mu);
            if (tx_thread_state & kTxThreadStateHalted) tx_thread_state |= kTxThreadStatePurge;
        }
        purge_sndq();
    }
    /* Legacy push model IONetworkInterface::if_output (0xfffffe000aca5c98 / line 1523-1533) */
    errno_t legacy_if_output(mbuf_t m);
    ifnet_t getIfnet() { return &ifnet; }
};

struct IOEthernetController {
    virtual ~IOEthernetController() = default;
    virtual bool configureInterface(IONetworkInterface *) { return true; }
    virtual IOReturn enable(IONetworkInterface *) { return kIOReturnSuccess; }
    virtual IOReturn disable(IONetworkInterface *) { return kIOReturnSuccess; }
    virtual UInt32 outputPacket(mbuf_t, void *) { return 0; }
    virtual IOReturn outputStart(IONetworkInterface *, IOOptionBits) { return kIOReturnSuccess; }
};

/* ---- Extracted production ShengEthernet globals & methods ---- */
static int (*volatile gWifiOutput)(mbuf_t);
static int (*volatile gWifiRequest)(unsigned long, void *);
static int (*volatile gWifiKernelRequest)(unsigned long, void *, void *, uint32_t);
static volatile bool gWifiLink;
static int (*volatile gAwdlOutput)(mbuf_t);
static volatile bool gAwdlLink;
extern "C" volatile bool sheng_ethernet_pull = false;
extern "C" volatile uint32_t sheng_ethernet_held = 0;

static void sheng_wifi_awdl_interface(bool) {}
static void sheng_wifi_awdl_admin(bool) {}

struct ShengEthernet : public IOEthernetController {
    IONetworkInterface *interface = nullptr;
    IOLock *pullLock = nullptr;
    bool isAwdl = false;
    volatile bool enabled = false;
    volatile bool parked = false;
    bool pullRunning = false;
    bool lastLinkUp = false;

    void link(bool up) { lastLinkUp = up; }
@ETH_CLASS@
};

static ShengEthernet *volatile gController = nullptr;
@ETH_FREE@

void IONetworkInterface::run_if_start_once() {
    {
        std::lock_guard<std::mutex> lk(priv_mu);
        if (tx_thread_state & kTxThreadStateInit) tx_thread_state &= ~kTxThreadStateInit;
        if (tx_thread_state & kTxThreadStateStop) {
            tx_thread_state &= ~kTxThreadStateStop;
            tx_thread_state |= kTxThreadStateHalted;
        }
        if (tx_thread_state & kTxThreadStateHalted) {
            bool do_purge = (tx_thread_state & kTxThreadStatePurge) != 0;
            if (do_purge) purge_sndq();
            return;
        }
        if (in_output_start) return;
        in_output_start = true;
    }
    unsigned guard = 0;
    while (true) {
        bool halted_now = false;
        {
            std::lock_guard<std::mutex> lk(priv_mu);
            if (tx_thread_state & (kTxThreadStateStop | kTxThreadStateHalted)) halted_now = true;
        }
        if (halted_now || !sndq_len()) break;
        assert(++guard < 20000 && "drainOutputQueue spun without progress");
        __atomic_store_n(&tx_thread_flags, 0u, __ATOMIC_RELEASE);
        output_start_calls++;
        IOReturn st = driver->outputStart(this, 0);
        if (st != kIOReturnSuccess) {
            if (st == kIOReturnNoResources) {
                uint32_t expected = 0;
                if (__atomic_compare_exchange_n(&tx_thread_flags, &expected, kTxThreadWakeupEnable,
                                                false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
                    break;
            } else {
                break;
            }
        }
    }
    {
        std::lock_guard<std::mutex> lk(priv_mu);
        in_output_start = false;
        priv_cv.notify_all();
    }
}

errno_t IONetworkInterface::legacy_if_output(mbuf_t m) {
    uint32_t txPackets = driver_output_packets - last_driver_output_packets;
    last_driver_output_packets = driver_output_packets;
    uint32_t txErrors = driver_output_errors - last_driver_output_errors;
    last_driver_output_errors = driver_output_errors;
    ifnet_stat_increment_out(&ifnet, txPackets, static_cast<uint32_t>(mbuf_pkthdr_len(m)), txErrors);
    return static_cast<errno_t>(driver->outputPacket(m, nullptr));
}

/* ---- Extracted production WifiNet.cpp functions ---- */
#define SHENG_WIFI_ETHERNET 1
#define XNU_TARGET_OS_OSX 1
static ifnet_t gIf = nullptr;
static bool gPower = true;
static bool gHwCsum = true;
static uint64_t gLinkUpMs = 0;
static uint32_t gTxRefused = 0;
static mbuf_t gRxHead = nullptr, gRxTail = nullptr, gRxSpare = nullptr, gRxSpareParked = nullptr;
static uint32_t gRxPendingPackets = 0, gRxPendingBytes = 0, gRxBatches = 0, gRxLargestBatch = 0;
static uint32_t gRxBatchSizes[7] = {};
static uint32_t gRxFrames = 0, gRxErrors = 0;
static int gRxLastError = 0;
static struct { uint64_t input = 0; } gRxTime;
static int gWifiWakeCalls = 0;
static int gDriverAvailCalls = 0;
static int gPowerEvCalls = 0;
static int gDisconnectCalls = 0;
static int gLinkLostCalls = 0;

static uint64_t continuous_ms() { return 1000; }
static uint64_t rx_now() { return 0; }
static void free_rx_list(mbuf_t list) { while (list) { mbuf_t n = mbuf_nextpkt(list); mbuf_setnextpkt(list, nullptr); mbuf_freem(list); list = n; } }
static void note_frame(const uint8_t *, size_t, bool) {}
static void note_packet(void *, size_t, nw_packet_reader, bool) {}
static void log(int, const char *, ...) {}
static void sheng_wifi_wake() { gWifiWakeCalls++; }
static void post_driver_available() { gDriverAvailCalls++; }
static void post_event(uint32_t, const void *, size_t) { gPowerEvCalls++; }
enum { kEvPowerChanged = 1 };

extern "C" void sheng_ethernet_wifi_link(bool up) {
    gWifiLink = up;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    ShengEthernet *c = gController;
    if (c && c->enabled) c->syncLink();
}
extern "C" ifnet_t sheng_ethernet_ifnet(void) {
    ShengEthernet *c = gController;
    return c && c->interface ? c->interface->getIfnet() : nullptr;
}
static void disconnect_user();

@NET_FUNCS@

static void disconnect_user() {
    gDisconnectCalls++;
    nw_wifi_disconnect();
    sheng_wifi_wake();
    post_link(false);
}

static void on_connect_done_cb(int res) { post_link(res == NW_RES_OK); }
static void on_link_lost_cb(int) { gLinkLostCalls++; post_link(false); }

/* ---- Test world fixture ---- */
struct World {
    IONetworkInterface iface;
    ShengEthernet ctrl;
    bool pull_arg = true;

    void setup(bool pull_boot_arg, bool awdl = false, bool fail_pull = false, bool cache_ifnet = true, bool pull_arg_present = true) {
        g_boot_pull_present = pull_boot_arg ? true : pull_arg_present;
        g_boot_pull_value = pull_boot_arg ? 1u : 0u;
        sheng_ethernet_pull = false;
        sheng_ethernet_held = 0;
        gWifiOutput = nullptr;
        gWifiLink = false;
        gIf = nullptr;
        gPower = true;
        gTxRefused = 0;
        gRxHead = gRxTail = gRxSpare = gRxSpareParked = nullptr;
        gRxPendingPackets = gRxPendingBytes = gRxBatches = gRxLargestBatch = 0;
        gRxFrames = gRxErrors = 0;
        gWifiWakeCalls = gDriverAvailCalls = gPowerEvCalls = gDisconnectCalls = gLinkLostCalls = 0;

        test_ml_reset();
        ctrl.isAwdl = awdl;
        ctrl.interface = &iface;
        iface.driver = &ctrl;
        iface.fail_configure_pull = fail_pull;
        gController = &ctrl;

        bool ok = ctrl.configureInterface(&iface);
        assert(ok);
        iface.config_frozen = true;
        if (!awdl) {
            struct nw_wifi_events ev{};
            ev.connect_done = on_connect_done_cb;
            ev.link_lost = on_link_lost_cb;
            nw_wifi_set_events(&ev);
            if (sheng_ethernet_pull) nw_wifi_set_tx_room(sheng_ethernet_wifi_room);
            sheng_ethernet_wifi_attach(ethernet_output, nullptr, nullptr);
            if (cache_ifnet) gIf = sheng_ethernet_ifnet();
        }
    }
    void teardown() {
        test_ml_drain_all();
        iface.purge_sndq();
        if (ctrl.pullLock) { IOLockFree(ctrl.pullLock); ctrl.pullLock = nullptr; }
        gController = nullptr;
        nw_mainline_shutdown();
    }
    void send_frame(size_t len = 1500) {
        mbuf_t m = alloc_test_mbuf(len);
        if (ctrl.pulls()) iface.enqueue(m);
        else iface.legacy_if_output(m);
    }
    void recv_batch(unsigned cnt, size_t len = 1000) {
        for (unsigned i = 0; i < cnt; ++i) {
            mbuf_t m = alloc_test_mbuf(len);
            if (gRxTail) mbuf_setnextpkt(gRxTail, m); else gRxHead = m;
            gRxTail = m; gRxPendingPackets++; gRxPendingBytes += static_cast<uint32_t>(len);
        }
        flush_rx();
    }
    void fill_ring_and_hold(unsigned extra_held = 8) {
        const unsigned slots = test_ml_ring_slots();
        for (unsigned i = 0; i < slots + extra_held; ++i) send_frame(1000);
    }
};

/* ---- 8 Events x 5 States full matrix ---- */
enum EventId {
    E_CONNECT = 0, E_DISCONNECT, E_RECONNECT, E_PARK, E_UNPARK, E_IDLE, E_SUPP_EXIT, E_DISABLE, E_COUNT
};
enum StateId {
    S_SENDING = 0, S_FULL, S_EMPTY, S_DISABLED, S_RECOVERING, S_COUNT
};
static const char *kEventNames[E_COUNT] = {
    "连上", "断线", "重连", "停队列 park", "恢复 unpark", "省电 wuji-idle", "联网程序退出", "接口停用 disable"
};
static const char *kStateNames[S_COUNT] = {
    "发包中", "环满", "环空", "停用", "恢复"
};
static unsigned g_hits[E_COUNT][S_COUNT];

static int enter_state(World &w, StateId s, bool park_disabled = false) {
    w.setup(true);
    w.ctrl.enable(&w.iface);
    test_ml_sim_connect_up();
    if (s == S_SENDING) {
        for (int i = 0; i < 40; ++i) w.send_frame(1200);
        unsigned c = 0, b = 0; int wt = 0;
        test_ml_get_ring_counts(&c, &b, &wt);
        CHECK(c == 40 && wt == 0 && w.iface.sndq_len() == 0);
    } else if (s == S_FULL) {
        w.fill_ring_and_hold(12);
        unsigned c = 0, b = 0; int wt = 0;
        test_ml_get_ring_counts(&c, &b, &wt);
        CHECK(c == test_ml_ring_slots() && wt == 1 && w.iface.sndq_len() == 12 && sheng_ethernet_held >= 1);
    } else if (s == S_EMPTY) {
        unsigned c = 0, b = 0; int wt = 0;
        test_ml_get_ring_counts(&c, &b, &wt);
        CHECK(c == 0 && wt == 0 && w.iface.sndq_len() == 0);
    } else if (s == S_DISABLED) {
        if (park_disabled) {
            sheng_wifi_net_park(1);
            nw_wifi_power(0);
            test_ml_drain_all();
            CHECK(w.ctrl.parked && !w.ctrl.pullRunning && w.iface.is_halted());
        } else {
            w.ctrl.disable(&w.iface);
            CHECK(!w.ctrl.enabled && !w.ctrl.pullRunning && w.iface.is_halted());
        }
    } else if (s == S_RECOVERING) {
        sheng_wifi_net_park(1);
        nw_wifi_power(0);
        test_ml_drain_all();
        nw_wifi_power(1);
        test_ml_set_state(NW_STA_IDLE);
        sheng_wifi_net_park(0);
        CHECK(w.ctrl.enabled && !w.ctrl.parked && w.ctrl.pullRunning && !w.iface.is_halted());
        CHECK(test_ml_get_state() == NW_STA_IDLE);
    }
    return 0;
}

static int run_matrix_cell(EventId e, StateId s) {
    World w;
    if (enter_state(w, s, /*park_disabled=*/(e == E_UNPARK))) return 1;
    const unsigned slots = test_ml_ring_slots();

    if (e == E_CONNECT) {
        test_ml_sim_connect_up();
        if (s == S_DISABLED) {
            CHECK(w.iface.is_halted() && !w.ctrl.pullRunning);
            int before = w.iface.output_start_calls;
            w.send_frame(800);
            CHECK(w.iface.output_start_calls == before && w.iface.sndq_len() == 0);
        } else if (s == S_FULL) {
            CHECK(w.iface.sndq_len() == 12);
            test_ml_drain_all();
            CHECK(w.iface.sndq_len() == 0);
            test_ml_drain_all();
            CHECK(test_ml_xmit_frames() == (int)(slots + 12));
        } else {
            int before = test_ml_xmit_frames();
            w.send_frame(900);
            test_ml_drain_all();
            CHECK(test_ml_xmit_frames() >= before + 1 && w.iface.sndq_len() == 0);
        }
    } else if (e == E_DISCONNECT) {
        disconnect_user();
        CHECK(test_ml_get_state() == NW_STA_IDLE);
        if (s == S_FULL) {
            /* post_link(false) woke outputStart -> drained & dropped held frames, NOT stuck */
            CHECK(w.iface.sndq_len() == 0);
            test_ml_drain_all();
            CHECK(test_ml_xmit_frames() == 0); /* epoch bumped -> stale slots released cleanly */
        } else if (s == S_DISABLED) {
            CHECK(w.iface.is_halted());
        } else {
            uint32_t held_before = sheng_ethernet_held;
            w.send_frame(600);
            CHECK(w.iface.sndq_len() == 0 && sheng_ethernet_held == held_before);
            test_ml_drain_all();
        }
    } else if (e == E_RECONNECT) {
        disconnect_user();
        test_ml_drain_all();
        test_ml_sim_connect_up();
        if (s == S_DISABLED) {
            CHECK(w.iface.is_halted());
            w.ctrl.enable(&w.iface);
        }
        int before = test_ml_xmit_frames();
        w.send_frame(1100);
        w.send_frame(1100);
        test_ml_drain_all();
        CHECK(test_ml_xmit_frames() == before + 2 && w.iface.sndq_len() == 0);
    } else if (e == E_PARK) {
        sheng_wifi_net_park(1);
        nw_wifi_power(0);
        CHECK(w.ctrl.parked && !w.ctrl.pullRunning && w.iface.is_halted() && w.iface.sndq_len() == 0);
        int os_before = w.iface.output_start_calls;
        test_ml_drain_all(); /* even if tx_room fires during drain, halted thread MUST NOT run outputStart */
        w.send_frame(700);
        w.send_frame(700);
        CHECK(w.iface.output_start_calls == os_before && w.iface.sndq_len() == 0);
    } else if (e == E_UNPARK) {
        if (s == S_DISABLED) {
            /* Subcase A: enabled=true, parked=true -> unpark restarts output thread */
            nw_wifi_power(1);
            test_ml_set_state(NW_STA_IDLE);
            sheng_wifi_net_park(0);
            CHECK(!w.ctrl.parked && w.ctrl.pullRunning && !w.iface.is_halted());
            test_ml_sim_connect_up();
            int before = test_ml_xmit_frames();
            w.send_frame(1000);
            test_ml_drain_all();
            CHECK(test_ml_xmit_frames() == before + 1);
            /* Subcase B: enabled=false, parked=true -> unpark must NOT restart output thread */
            w.ctrl.disable(&w.iface);
            sheng_wifi_net_park(1);
            sheng_wifi_net_park(0);
            CHECK(!w.ctrl.parked && !w.ctrl.enabled && !w.ctrl.pullRunning && w.iface.is_halted());
        } else {
            int starts_before = w.iface.start_thread_calls;
            sheng_wifi_net_park(0);
            CHECK(!w.ctrl.parked && w.ctrl.pullRunning && w.iface.start_thread_calls == starts_before);
            if (s == S_FULL) {
                CHECK(w.iface.sndq_len() == 12);
                test_ml_drain_all();
                CHECK(w.iface.sndq_len() == 0);
                test_ml_drain_all();
                CHECK(test_ml_xmit_frames() == (int)(slots + 12));
            }
        }
    } else if (e == E_IDLE) {
        /* wuji-idle dark power-save path: stats (wuji_wifi_bytes) accurate 1x, queue stays live */
        w.iface.ifnet.compat_rx_active = true;
        uint64_t b0 = wuji_wifi_bytes();
        if (s == S_DISABLED) {
            w.send_frame(500);
            CHECK(wuji_wifi_bytes() == b0 && w.iface.is_halted());
        } else if (s == S_FULL) {
            test_ml_drain_all();
            test_ml_drain_all();
            CHECK(w.iface.sndq_len() == 0 && test_ml_xmit_frames() == (int)(slots + 12));
            CHECK(wuji_wifi_bytes() == b0 + 12ull * 1000ull); /* the 12 held frames dequeued once */
        } else if (s == S_RECOVERING) {
            test_ml_sim_connect_up();
            w.send_frame(400);
            w.recv_batch(1, 300);
            test_ml_drain_all();
            CHECK(wuji_wifi_bytes() == b0 + 700ull);
        } else {
            w.send_frame(640);
            w.recv_batch(2, 320);
            test_ml_drain_all();
            CHECK(wuji_wifi_bytes() == b0 + 640ull + 640ull);
        }
    } else if (e == E_SUPP_EXIT) {
        test_ml_sim_supplicant_exit();
        CHECK(test_ml_get_state() == NW_STA_IDLE);
        if (s == S_FULL) {
            CHECK(w.iface.sndq_len() == 0);
            test_ml_drain_all();
            CHECK(test_ml_xmit_frames() == 0);
        } else if (s == S_DISABLED) {
            CHECK(w.iface.is_halted());
            w.ctrl.enable(&w.iface);
        } else {
            w.send_frame(500);
            CHECK(w.iface.sndq_len() == 0);
            test_ml_drain_all();
        }
        /* Supplicant restarts and reconnects */
        test_ml_sim_connect_up();
        int before = test_ml_xmit_frames();
        w.send_frame(1024);
        test_ml_drain_all();
        CHECK(test_ml_xmit_frames() == before + 1);
    } else if (e == E_DISABLE) {
        int stops_before = w.iface.stop_thread_calls;
        w.ctrl.disable(&w.iface);
        CHECK(!w.ctrl.enabled && !w.ctrl.pullRunning && w.iface.is_halted() && w.iface.sndq_len() == 0);
        if (s == S_DISABLED) {
            CHECK(w.iface.stop_thread_calls == stops_before);
        } else {
            CHECK(w.iface.stop_thread_calls == stops_before + 1 && w.iface.flush_queue_calls >= 1);
        }
        int os_before = w.iface.output_start_calls;
        test_ml_drain_all(); /* tx_room during drain must NOT wake disabled output thread */
        w.send_frame(777);
        CHECK(w.iface.output_start_calls == os_before && w.iface.sndq_len() == 0);
        /* Re-enable recovers */
        w.ctrl.enable(&w.iface);
        if (s == S_RECOVERING) test_ml_sim_connect_up();
        int before = test_ml_xmit_frames();
        w.send_frame(777);
        test_ml_drain_all();
        CHECK(test_ml_xmit_frames() == before + 1);
    }

    g_hits[e][s]++;
    w.teardown();
    CHECK(g_live_mbufs.load() == 0);
    CHECK(g_live_locks.load() == 0);
    return 0;
}

static int test_default_off_and_fallback() {
    /* 1. Boot arg absent -> legacy push model, configureOutputPullModel never called */
    {
        World w;
        w.setup(/*pull=*/false, /*awdl=*/false, /*fail_pull=*/false, /*cache_ifnet=*/true, /*pull_arg_present=*/false);
        CHECK(!sheng_ethernet_pull && !w.ctrl.pulls() && w.iface.configure_pull_calls == 0);
        CHECK(w.ctrl.pullLock == nullptr);
        w.ctrl.enable(&w.iface);
        CHECK(w.iface.start_thread_calls == 0);
        test_ml_sim_connect_up();
        w.send_frame(500);
        w.send_frame(600);
        test_ml_drain_all();
        CHECK(test_ml_xmit_frames() == 2 && test_ml_xmit_bytes() == 1100);
        ifnet_stats_param st{}; ifnet_stat(&w.iface.ifnet, &st);
        CHECK(st.packets_out == 2 && st.bytes_out == 2200); /* exact legacy behavior preserved */
        /* Default-off full ring must NOT arm tx_waits (tx_room_cb == NULL) */
        const unsigned slots = test_ml_ring_slots();
        for (unsigned i = 0; i < slots; ++i) w.send_frame(100);
        w.send_frame(100); /* refused -ENOBUFS */
        unsigned rc = 0, rb = 0; int rwt = 0;
        test_ml_get_ring_counts(&rc, &rb, &rwt);
        CHECK(rc == slots && rwt == 0);
        w.ctrl.disable(&w.iface);
        CHECK(w.iface.stop_thread_calls == 0 && w.iface.flush_queue_calls == 0);
        w.teardown();
        CHECK(g_live_mbufs.load() == 0 && g_live_locks.load() == 0);
    }
    /* 1b. R2 must-fix #2: gIf==nullptr while ifnet already exists (first TX before RX/trafficLog).
       Default-off, wuji-en0-pull=0, and fallback MUST leave gIf==nullptr & match fb1d43e stats;
       pull=1 MUST also leave gIf==nullptr (no shared write) while counting 1x via sheng_ethernet_ifnet(). */
    for (int mode = 0; mode < 4; ++mode) {
        World w;
        const bool pull = (mode == 3);
        const bool fail_pull = (mode == 2);
        const bool arg_present = (mode != 0);
        w.setup(pull || fail_pull, false, fail_pull, /*cache_ifnet=*/false, arg_present);
        CHECK(gIf == nullptr && sheng_ethernet_ifnet() != nullptr);
        CHECK(sheng_ethernet_pull == pull);
        w.ctrl.enable(&w.iface);
        test_ml_sim_connect_up();
        w.send_frame(1000);
        test_ml_drain_all();
        CHECK(gIf == nullptr); /* TX must never mutate global gIf */
        ifnet_stats_param st{}; ifnet_stat(&w.iface.ifnet, &st);
        if (pull) {
            CHECK(st.packets_out == 1 && st.bytes_out == 1000 && st.errors_out == 0);
        } else {
            CHECK(st.packets_out == 0 && st.bytes_out == 1000 && st.errors_out == 0);
            CHECK(wuji_wifi_bytes() == 0); /* gIf still null -> exact fb1d43e behavior */
        }
        /* Offline refused first packet with gIf==nullptr */
        disconnect_user();
        w.send_frame(500);
        ifnet_stat(&w.iface.ifnet, &st);
        CHECK(gIf == nullptr);
        CHECK(st.errors_out == (pull ? 1u : 0u));
        w.teardown();
        CHECK(g_live_mbufs.load() == 0 && g_live_locks.load() == 0);
    }
    /* 2. awdl0 never pulls even with wuji-en0-pull=1 */
    {
        World w;
        w.setup(/*pull=*/true, /*awdl=*/true);
        CHECK(!sheng_ethernet_pull && !w.ctrl.pulls() && w.iface.configure_pull_calls == 0 && w.ctrl.pullLock == nullptr);
        w.teardown();
        CHECK(g_live_mbufs.load() == 0 && g_live_locks.load() == 0);
    }
    /* 3. configureOutputPullModel failure falls back cleanly and frees pullLock */
    {
        World w;
        w.setup(/*pull=*/true, /*awdl=*/false, /*fail_pull=*/true);
        CHECK(!sheng_ethernet_pull && !w.ctrl.pulls() && w.iface.configure_pull_calls == 1 && w.ctrl.pullLock == nullptr);
        w.ctrl.enable(&w.iface);
        CHECK(w.iface.start_thread_calls == 0);
        test_ml_sim_connect_up();
        w.send_frame(400);
        test_ml_drain_all();
        CHECK(test_ml_xmit_frames() == 1);
        w.teardown();
        CHECK(g_live_mbufs.load() == 0 && g_live_locks.load() == 0);
    }
    /* 4. Direct outputStart() check in the exact disable/park in-flight race window */
    {
        World w;
        w.setup(true);
        w.ctrl.enable(&w.iface);
        test_ml_sim_connect_up();
        { std::lock_guard<std::mutex> lk(w.iface.sndq_mu); w.iface.sndq.push_back(alloc_test_mbuf(500)); }
        w.ctrl.parked = true;
        CHECK(w.ctrl.outputStart(&w.iface, 0) == kIOReturnOffline && w.iface.sndq_len() == 1);
        w.ctrl.parked = false;
        w.ctrl.enabled = false;
        CHECK(w.ctrl.outputStart(&w.iface, 0) == kIOReturnOffline && w.iface.sndq_len() == 1);
        w.ctrl.enabled = true;
        CHECK(w.ctrl.outputStart(&w.iface, 0) == kIOReturnSuccess && w.iface.sndq_len() == 0);
        test_ml_drain_all();
        CHECK(test_ml_xmit_frames() == 1);
        w.teardown();
        CHECK(g_live_mbufs.load() == 0 && g_live_locks.load() == 0);
    }
    return 0;
}

static int test_stats_exact_1x_in_pull_mode() {
    World w;
    w.setup(true);
    CHECK(sheng_ethernet_pull && w.ctrl.pulls());
    w.ctrl.enable(&w.iface);
    test_ml_sim_connect_up();

    /* TX: 10 frames of 1000 B -> opackets == 10 (NOT 0, NOT 20), obytes == 10000 (NOT 20000) */
    for (int i = 0; i < 10; ++i) w.send_frame(1000);
    test_ml_drain_all();
    ifnet_stats_param st{}; ifnet_stat(&w.iface.ifnet, &st);
    CHECK(st.packets_out == 10 && st.bytes_out == 10000 && st.errors_out == 0);

    /* RX before FlowSwitch compat attach: WifiNet increments once */
    w.iface.ifnet.compat_rx_active = false;
    w.recv_batch(4, 500);
    ifnet_stat(&w.iface.ifnet, &st);
    CHECK(st.packets_in == 4 && st.bytes_in == 2000);

    /* RX after FlowSwitch compat attach: nx_netif_compat_receive counts, WifiNet skips duplicate */
    w.iface.ifnet.compat_rx_active = true;
    w.recv_batch(6, 500);
    ifnet_stat(&w.iface.ifnet, &st);
    CHECK(st.packets_in == 10 && st.bytes_in == 5000);
    CHECK(wuji_wifi_bytes() == 15000);

    /* TX error while disconnected increments oerrors without doubling opackets */
    disconnect_user();
    w.send_frame(700);
    ifnet_stat(&w.iface.ifnet, &st);
    CHECK(st.packets_out == 10 && st.errors_out == 1);

    w.teardown();
    CHECK(g_live_mbufs.load() == 0 && g_live_locks.load() == 0);
    return 0;
}

static int test_tx_room_underflow_and_concurrent_enobufs() {
    World w;
    w.setup(true);
    w.ctrl.enable(&w.iface);
    test_ml_sim_connect_up();
    const unsigned slots = test_ml_ring_slots();
    const unsigned maxb = test_ml_max_bytes();

    /* Exact byte boundaries & unsigned underflow tests */
    test_ml_set_ring_counts(10, maxb - 2000u, 0);
    CHECK(nw_wifi_tx_room() == 1u);

    test_ml_set_ring_counts(10, maxb - 1999u, 0);
    CHECK(nw_wifi_tx_room() == 0u);
    unsigned c = 0, b = 0; int wt = 0;
    test_ml_get_ring_counts(&c, &b, &wt);
    CHECK(wt == 1);

    test_ml_set_ring_counts(10, maxb, 0);
    CHECK(nw_wifi_tx_room() == 0u);

    test_ml_set_ring_counts(10, maxb + 12345u, 0); /* would underflow without guard! */
    CHECK(nw_wifi_tx_room() == 0u);

    test_ml_set_ring_counts(slots, 0, 0);
    CHECK(nw_wifi_tx_room() == 0u);

    test_ml_set_ring_counts(slots + 7u, 0, 0); /* would underflow without guard! */
    CHECK(nw_wifi_tx_room() == 0u);

    /* !tx_ring must not crash or hold */
    test_ml_set_ring_counts(0, 0, 1);
    CHECK(nw_wifi_tx_room() == slots);
    test_ml_set_ring_counts(0, 0, 0);

    /* Concurrent queue_slot -ENOBUFS while UP sets tx_waits=true and wakes on drain */
    for (unsigned i = 0; i < slots; ++i) {
        mbuf_t m = alloc_test_mbuf(100);
        CHECK(if_output(&w.iface.ifnet, m) == 0);
    }
    test_ml_get_ring_counts(&c, &b, &wt);
    CHECK(c == slots && wt == 0);
    mbuf_t extra = alloc_test_mbuf(100);
    CHECK(if_output(&w.iface.ifnet, extra) == ENOBUFS);
    test_ml_get_ring_counts(&c, &b, &wt);
    CHECK(wt == 1); /* queue_slot armed tx_waits! */
    int sig_before = w.iface.signal_thread_calls;
    test_ml_drain_all();
    CHECK(w.iface.signal_thread_calls == sig_before + 1);
    test_ml_get_ring_counts(&c, &b, &wt);
    CHECK(c == 0 && wt == 0);

    /* Verify tx_room fires at half-full, not before */
    w.fill_ring_and_hold(5);
    CHECK(w.iface.sndq_len() == 5);
    sig_before = w.iface.signal_thread_calls;
    test_ml_drain_one_batch(); /* pops 512 -> 1536 remaining (> 1024) */
    CHECK(w.iface.signal_thread_calls == sig_before && w.iface.sndq_len() == 5);
    test_ml_drain_one_batch(); /* pops 512 -> 1024 remaining (<= 1024) -> fires tx_room! */
    CHECK(w.iface.signal_thread_calls == sig_before + 1 && w.iface.sndq_len() == 0);
    test_ml_drain_all();
    CHECK(test_ml_xmit_frames() >= (int)(slots + 5));

    w.teardown();
    CHECK(g_live_mbufs.load() == 0 && g_live_locks.load() == 0);
    return 0;
}

static int test_concurrent_enable_disable_park_stress() {
    World w;
    w.setup(true);
    w.ctrl.enable(&w.iface);
    test_ml_sim_connect_up();

    std::atomic<bool> stop{false};
    std::thread t_ed([&] {
        for (int i = 0; i < 400; ++i) {
            w.ctrl.disable(&w.iface);
            w.ctrl.enable(&w.iface);
        }
    });
    std::thread t_pk([&] {
        for (int i = 0; i < 400; ++i) {
            sheng_ethernet_wifi_park(true);
            sheng_ethernet_wifi_park(false);
        }
    });
    std::thread t_tx([&] {
        while (!stop.load(std::memory_order_relaxed)) {
            w.send_frame(512);
            sheng_ethernet_wifi_room();
        }
    });
    std::thread t_dr([&] {
        while (!stop.load(std::memory_order_relaxed)) test_ml_drain_one_batch();
    });
    t_ed.join();
    t_pk.join();
    stop.store(true, std::memory_order_relaxed);
    t_tx.join();
    t_dr.join();

    /* Final invariant: pullRunning == (enabled && !parked), no deadlocks, no mbuf leaks */
    CHECK(w.ctrl.enabled && !w.ctrl.parked && w.ctrl.pullRunning && !w.iface.is_halted());
    test_ml_drain_all();
    w.iface.purge_sndq();
    w.teardown();
    CHECK(g_live_mbufs.load() == 0 && g_live_locks.load() == 0);
    return 0;
}

int main() {
    if (test_default_off_and_fallback()) return 1;
    if (test_stats_exact_1x_in_pull_mode()) return 1;
    if (test_tx_room_underflow_and_concurrent_enobufs()) return 1;

    for (int e = 0; e < E_COUNT; ++e) {
        for (int s = 0; s < S_COUNT; ++s) {
            if (run_matrix_cell(static_cast<EventId>(e), static_cast<StateId>(s))) {
                fprintf(stderr, "FAIL cell event=%s state=%s\n", kEventNames[e], kStateNames[s]);
                return 1;
            }
        }
    }
    if (test_concurrent_enable_disable_park_stress()) return 1;

    printf("PASS: check-en0-pull-host (%d checks, 0 live mbufs, 0 live locks)\n", g_checks);
    printf("MATRIX (Events x States):\n");
    printf("%-18s", "Event \\ State");
    for (int s = 0; s < S_COUNT; ++s) printf(" | %-8s", kStateNames[s]);
    printf("\n");
    for (int e = 0; e < E_COUNT; ++e) {
        printf("%-18s", kEventNames[e]);
        for (int s = 0; s < S_COUNT; ++s) {
            CHECK(g_hits[e][s] > 0);
            printf(" | %8u", g_hits[e][s]);
        }
        printf("\n");
    }
    return 0;
}
'''


def build_sources(td: Path, overrides: dict):
    eth = overrides.get("ShengEthernet.cpp") or (ROOT / "package/ShengEthernet.cpp").read_text()
    net = overrides.get("WifiNet.cpp") or (ROOT / "package/WifiNet.cpp").read_text()

    # Apply series-src (with optional override of src-0007-tx-room.patch) into td/wuji-src
    wuji_src = td / "wuji-src"
    if "src-0007-tx-room.patch" in overrides:
        pdir = td / "patches"
        shutil.copytree(ROOT / "patches/Ath12kWifi", pdir)
        (pdir / "src-0007-tx-room.patch").write_text(overrides["src-0007-tx-room.patch"])
        apply_py = pdir / "apply.py"
    else:
        apply_py = ROOT / "patches/Ath12kWifi/apply.py"
    r = subprocess.run([sys.executable, str(apply_py), "--src-only", str(COMP), str(wuji_src)],
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"apply.py failed: {r.stderr}")

    eth_class = "".join(body_of(eth, s) for s in (
        "bool configureInterface(IONetworkInterface *made) override",
        "void syncPullLocked(IONetworkInterface *target)",
        "void setEnabled(bool on, IONetworkInterface *from)",
        "void setParked(bool on)",
        "IOReturn enable(IONetworkInterface *from) override",
        "IOReturn disable(IONetworkInterface *from) override",
        "UInt32 outputPacket(mbuf_t packet, void *) override",
        "IOReturn outputStart(IONetworkInterface *from, IOOptionBits) override",
        "void roomAgain() const",
        "void syncLink()",
        "void syncAdmin()",
    ))
    eth_class = re.search(r"^ *bool pulls\(\) const .*\n", eth, re.M).group(0) + \
        re.search(r"^ *bool wantLink\(\) const .*\n", eth, re.M).group(0) + eth_class
    eth_free = "".join(body_of(eth, s) for s in (
        'extern "C" bool sheng_ethernet_wifi_attach(',
        'extern "C" void sheng_ethernet_wifi_room(void)',
        'extern "C" void sheng_ethernet_wifi_park(bool parked)',
    ))

    net_funcs = "".join(body_of(net, s) for s in (
        "void post_link(bool up)",
        "uint64_t en0_counted()",
        "void flush_rx()",
        "errno_t wifi_tx_errno(int result)",
        "errno_t if_output(ifnet_t ifp, mbuf_t m)",
        'extern "C" void sheng_wifi_net_park(int parked)',
        'extern "C" uint64_t wuji_wifi_bytes(void)',
    ))
    net_funcs = (
        re.search(r"^int mbuf_read\(.*\n", net, re.M).group(0)
        + re.search(r"^void mbuf_release\(.*\n", net, re.M).group(0)
        + net_funcs
        + re.search(r"^int ethernet_output\(.*\n", net, re.M).group(0)
    )

    ml_c = td / "mainline_unit.c"
    ml_c.write_text(MAINLINE_UNIT)
    har_cpp = td / "en0_pull_test.cpp"
    har_cpp.write_text(
        HARNESS.replace("@ETH_CLASS@", eth_class)
        .replace("@ETH_FREE@", eth_free)
        .replace("@NET_FUNCS@", net_funcs)
    )
    return wuji_src, ml_c, har_cpp


def check_official_abi_compile(td: Path, net_text: str, eth_text: str, wuji_src: Path):
    """R2 must-fix #1: compile real gEvents from WifiNet.cpp against OFFICIAL unpatched COMP/include/nw_abi.h
    (the exact include path used by scripts/build-wuji-legacy-display-27.py:844), for both macOS and iPadOS,
    and verify COMP/include/nw_abi.h == wuji-src/include/nw_abi.h + keep exports."""
    orig_abi = (COMP / "include/nw_abi.h").read_bytes()
    patched_abi = (wuji_src / "include/nw_abi.h").read_bytes()
    if orig_abi != patched_abi:
        return False, "nw_abi.h differs between COMP/include and out/wuji-src/include"

    m = re.search(r"^const struct nw_wifi_events gEvents\s*=\s*\{.*?\};", net_text, re.M | re.S)
    if not m:
        return False, "gEvents definition not found in package/WifiNet.cpp"
    gevents_stmt = m.group(0)

    def compile_gevents(stmt: str, eth_flag: int):
        src = td / f"abi_check_{eth_flag}.cpp"
        src.write_text(
            f"#define SHENG_WIFI_ETHERNET {eth_flag}\n"
            '#include "nw_abi.h"\n'
            "static void on_scan_done(void) {}\n"
            "static void on_connect_done(int) {}\n"
            "static void on_link_lost(int) {}\n"
            "static void on_rx(const uint8_t *, size_t) {}\n"
            "static void flush_rx(void) {}\n"
            "static void on_rx_packet(void *, size_t, nw_packet_reader) {}\n"
            "static void on_link_update(const struct nw_wifi_status *) {}\n"
            "static void on_rx_packet_ex(void *, size_t, nw_packet_reader, uint32_t) {}\n"
            "extern \"C\" void sheng_ethernet_wifi_room(void);\n"
            f"{stmt}\n"
            "const struct nw_wifi_events *abi_use(void) { return &gEvents; }\n"
        )
        return subprocess.run(
            ["clang++", "-std=c++17", "-fsyntax-only", "-Wall", "-Wextra", "-Werror",
             "-I", str(COMP / "include"), str(src)],
            capture_output=True, text=True,
        )

    for eth_flag in (1, 0):
        r = compile_gevents(gevents_stmt, eth_flag)
        if r.returncode != 0:
            return False, f"official nw_abi.h compile failed (SHENG_WIFI_ETHERNET={eth_flag}):\n{r.stderr}"

    # Verify the check actually catches the Round-1 9-field gEvents bug against unpatched COMP/include/nw_abi.h!
    bad_stmt = re.sub(r"\};\s*$", ", sheng_ethernet_wifi_room };", gevents_stmt)
    r_bad = compile_gevents(bad_stmt, 1)
    if r_bad.returncode == 0 or "excess elements in struct initializer" not in r_bad.stderr:
        return False, f"ABI check failed to catch 9-field gEvents regression: rc={r_bad.returncode} {r_bad.stderr}"

    # Verify board extern "C" nw_wifi_* calls in ShengEthernet.cpp & WifiNet.cpp are kept in build-ath12k-wifi.py
    build_py = (ROOT / "scripts/build-ath12k-wifi.py").read_text()
    for fn in ("nw_wifi_tx_room", "nw_wifi_set_tx_room"):
        if f"_{fn}" not in build_py:
            return False, f"_{fn} missing from scripts/build-ath12k-wifi.py keep set"
        if fn not in (eth_text + net_text):
            return False, f"{fn} missing from board source"
    return True, "PASS: official nw_abi.h gEvents compile check (both branches + 9-field regression caught)"


def compile_and_run(td: Path, overrides: dict, fast: bool, timeout=45):
    """Returns (compiled_ok, run_ok, output). Compile failure is NEVER treated as a caught runtime break."""
    wuji_src, ml_c, har_cpp = build_sources(td, overrides)
    san = ["-Os"] if fast else ["-O1", "-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-omit-frame-pointer"]
    c_flags = [
        "clang", "-c", "-std=gnu11", *san, "-w",
        "-DCONFIG_CFG80211=1", "-DCONFIG_MAC80211=1",
        "-DCONFIG_MAC80211_STA_HASH_MAX_SIZE=0", '-DCONFIG_MAC80211_RC_DEFAULT=""',
        "-fno-strict-aliasing", "-fwrapv",
        "-include", str(ROOT / "package/tests/wuji_wifi_quiet_host.h"),
        "-include", "lx_pci.h",
        "-I", str(COMP / "shim/include"),
        "-I", str(wuji_src / "include"),
        "-I", str(wuji_src / "src"),
        "-I", str(COMP / "include"),
        "-I", str(COMP / "src"),
        "-I", str(COMP / "out/pinned"),
        "-I", str(COMP / "out"),
        "-I", str(COMP / "out/mac80211"),
        "-I", str(COMP / "out/cfg80211"),
        str(ml_c), "-o", str(td / "mainline.o"),
    ]
    r = subprocess.run(c_flags, capture_output=True, text=True)
    if r.returncode != 0:
        return False, False, f"C compile failed:\n{r.stderr[:2000]}"

    cpp_flags = [
        "clang++", "-std=c++17", *san, "-pthread",
        "-Wall", "-Wextra", "-Wno-unused-function", "-Wno-unused-variable", "-Wno-unused-parameter", "-Wno-unused-but-set-variable",
        "-I", str(COMP / "include"),
        str(har_cpp), str(td / "mainline.o"), "-o", str(td / "en0_pull_test"),
    ]
    r = subprocess.run(cpp_flags, capture_output=True, text=True)
    if r.returncode != 0:
        return False, False, f"C++ compile failed:\n{r.stderr[:2000]}"

    try:
        run = subprocess.run(
            [str(td / "en0_pull_test")],
            capture_output=True, text=True, timeout=timeout,
            env={**os.environ, "UBSAN_OPTIONS": "halt_on_error=1", "ASAN_OPTIONS": "detect_leaks=0"},
        )
    except subprocess.TimeoutExpired:
        return True, False, f"TIMEOUT ({timeout}s)"
    return True, run.returncode == 0, run.stdout + run.stderr


# 16 runtime mutations: EVERY mutation MUST compile cleanly and fail at runtime (compile failure != caught)!
BREAKS = [
    ("pull-on-awdl0", "ShengEthernet.cpp",
     '!isAwdl && PE_parse_boot_argn("wuji-en0-pull"', 'PE_parse_boot_argn("wuji-en0-pull"'),
    ("pull-ignoring-boot-arg", "ShengEthernet.cpp",
     '!isAwdl && PE_parse_boot_argn("wuji-en0-pull", &pull, sizeof pull) && pull == 1', '!isAwdl'),
    ("no-start-output-thread", "ShengEthernet.cpp",
     "target->startOutputThread();", ""),
    ("no-stop-output-thread", "ShengEthernet.cpp",
     "target->stopOutputThread();", ""),
    ("no-flush-output-queue", "ShengEthernet.cpp",
     "target->flushOutputQueue();", ""),
    ("outputStart-ignores-parked", "ShengEthernet.cpp",
     "|| __atomic_load_n(&parked, __ATOMIC_ACQUIRE)", ""),
    ("outputStart-drops-when-full", "ShengEthernet.cpp",
     "return kIOReturnNoResources;", "return kIOReturnSuccess;"),
    ("double-obytes-in-pull", "WifiNet.cpp",
     "sheng_ethernet_pull ? 0 : static_cast<uint32_t>(length)", "static_cast<uint32_t>(length)"),
    ("zero-opackets-in-pull", "WifiNet.cpp",
     "if (ifp) ifnet_stat_increment_out(ifp, 1, sheng_ethernet_pull ? 0 : static_cast<uint32_t>(length), 0);",
     "if (ifp && !sheng_ethernet_pull) ifnet_stat_increment_out(ifp, 1, static_cast<uint32_t>(length), 0);"),
    ("double-rx-stats-in-pull", "WifiNet.cpp",
     "if (en0_counted() == counted) ifnet_stat_increment_in(gIf, count, bytes, 0);",
     "ifnet_stat_increment_in(gIf, count, bytes, 0);"),
    ("default-off-mutates-gIf", "WifiNet.cpp",
     "int ethernet_output(mbuf_t m) { return if_output(gIf ? gIf : sheng_ethernet_pull ? sheng_ethernet_ifnet() : nullptr, m); }",
     "int ethernet_output(mbuf_t m) { if (!gIf) gIf = sheng_ethernet_ifnet(); return if_output(gIf, m); }"),
    ("park-forgets-halt-queue", "WifiNet.cpp",
     "if (sheng_ethernet_pull) sheng_ethernet_wifi_park(true);", ""),
    ("post-link-forgets-room", "WifiNet.cpp",
     "if (sheng_ethernet_pull) sheng_ethernet_wifi_room();", ""),
    ("tx-room-unsigned-underflow", "src-0007-tx-room.patch",
     "+    if (tx_count >= NW_TX_RING_SLOTS || tx_bytes >= NW_TX_MAX_BYTES) room = 0;",
     "+    if (0) room = 0;"),
    ("tx-room-set-cb-ignored", "src-0007-tx-room.patch",
     "+  lx_shared_spin_lock(&boundary_lock); tx_room_cb = cb; lx_shared_spin_unlock(&boundary_lock);",
     "+  (void)cb;"),
    ("tx-room-never-wakes", "src-0007-tx-room.patch",
     "+    if (room_cb) room_cb();",
     "+    (void)room_cb;"),
]


def main():
    if "--break" in sys.argv:
        ok_all = True
        for i, (name, rel, old, new) in enumerate(BREAKS, 1):
            src_path = (ROOT / "patches/Ath12kWifi" / rel) if rel.endswith(".patch") else (ROOT / "package" / rel)
            text = src_path.read_text()
            if text.count(old) != 1:
                raise SystemExit(f"FAIL break {i} ({name}): target count {text.count(old)} != 1 in {rel}")
            mutated = text.replace(old, new, 1)
            with tempfile.TemporaryDirectory(prefix=f"en0-pull-brk-{i}-") as td:
                compiled, passed, out = compile_and_run(Path(td), {rel: mutated}, fast=True, timeout=20)
            caught = compiled and (not passed)
            ok_all &= caught
            if not compiled:
                print(f"COMPILE-ERR [{i:2d}/{len(BREAKS)}] {name}: NOT COUNTED AS CAUGHT\n{out[:400]}")
            else:
                first_err = next((l.strip() for l in out.splitlines() if "FAIL" in l or "ERROR" in l or "Assert" in l or "TIMEOUT" in l), out.strip()[:120])
                print(f"{'CAUGHT' if caught else 'MISSED'} [{i:2d}/{len(BREAKS)}] {name}: {first_err}")
        if not ok_all:
            raise SystemExit("FAIL: one or more mutations failed to compile or were NOT caught at runtime")
        print(f"PASS: all {len(BREAKS)}/{len(BREAKS)} runtime mutations compiled cleanly and were caught")
        return

    with tempfile.TemporaryDirectory(prefix="en0-pull-test-") as td:
        td_p = Path(td)
        wuji_src, _, _ = build_sources(td_p, {})
        abi_ok, abi_msg = check_official_abi_compile(
            td_p,
            (ROOT / "package/WifiNet.cpp").read_text(),
            (ROOT / "package/ShengEthernet.cpp").read_text(),
            wuji_src,
        )
        print(abi_msg)
        if not abi_ok:
            raise SystemExit(1)
        compiled, passed, out = compile_and_run(td_p, {}, fast=FAST)
    print(out, end="")
    if not (compiled and passed):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
