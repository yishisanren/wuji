// SPDX-License-Identifier: BSD-2-Clause-Patent
// macOS: the modem's data session as a network interface. An IOEthernetController of the original IONetworkingFamily, as ShengEthernet.cpp
// is for the Wi-Fi radio, but nothing here says Wi-Fi: the system takes it for a USB network adapter, gives it the next free name (en1 or
// later), runs DHCP on it and routes through it. Behind it is a router that does not exist (WujiCellNet.h): its ARP and DHCP answers are
// made here from what the network told the modem, everything else IPv4 for its MAC goes to the modem side (WujiCell.h). No IPv6.
//
// The interface is made when the modem side asks for it (wuji_cell_prepare(): before it starts the modem), at the latest at the first
// session, and then stays: without a session its link is down.
//
// kern.wuji_cell_loop=1 (root; unless boot-arg wuji-mpss=0, as kern.wuji_mpss) makes a session without a modem, whose far end answers pings and
// nothing else; =0 ends it. EBUSY while the modem has a session; a session of the modem's ends the test.
//
// Two locks. gGate: one change of session at a time; held while the interface is made and its link set, taken by nobody the stack calls.
// gLock: the session and the queue; never held across a call to the stack or to the modem side, either may come straight back here.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/OSKextLib.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kpi_mbuf.h>
#include <sys/sysctl.h>
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-anon-enum-enum-conversion"   // the family's headers mix anonymous enums
#define __PRIVATE_SPI__   // as in ShengEthernet.cpp: the shipped family uses reserved slots
#include <IOKit/network/IOEthernetController.h>
#include <IOKit/network/IOEthernetInterface.h>
#include <IOKit/network/IONetworkMedium.h>
#pragma clang diagnostic pop
#include "WujiLog.h"
#include "WujiCellNet.h"

static_assert(sizeof(IOEthernetController) == SHENG_ETHERNET_CONTROLLER_SIZE, "IOEthernetController as the collection has it");

extern kmod_info_t g_kernel_kmod_info;
extern "C" void wuji_cell_static_init(void) __asm__("__GLOBAL__sub_I_WujiCell.cpp");
extern "C" int wuji_cell_transmit(const uint8_t *packet, size_t length, const uint32_t *turns, uint32_t turn) __attribute__((weak_import));
extern "C" void wuji_cell_init(void);
SYSCTL_DECL(_kern);

class WujiCell;

namespace {

enum { kQueueMax = 256 };

IOLock *gGate, *gLock;
WujiCell *volatile gCell;       // once made, for good
int gState;                     // 0 not made yet, 1 made, negative: the step that failed; not tried again
bool gReal;                     // gGate: the modem has a session
cell_net gNet;                  // gLock, as all below: the session; address 0: none
bool gLoop;                     // the session is the self test's
mbuf_t gHead, gTail;            // what the stack sent and nobody took yet, oldest first; only the thread that set gDraining takes from it
uint32_t gQueued, gRooms;
uint32_t gTurn;                 // so many sessions have begun or ended: what was sent in one is not for the next
bool gDraining, gStalled;       // gStalled: the modem side said ENOBUFS; until wuji_cell_room()

struct { uint32_t sent, answered, dropped, tooLong, full, received, bad, idle, noBuffer; } gCount;

void count(uint32_t &counter) { __atomic_fetch_add(&counter, 1u, __ATOMIC_RELAXED); }

}  // namespace

class WujiCell : public IOEthernetController {
    OSDeclareDefaultStructors(WujiCell)
    const IONetworkMedium *medium = nullptr;
    bool enabled = false;       // gLock
public:
    IOEthernetInterface *interface = nullptr;
    bool start(IOService *provider) override;
    UInt32 getFeatures() const override { return kIONetworkFeatureNoBSDWait; }   // ShengEthernet.cpp says why
    IOReturn getHardwareAddress(IOEthernetAddress *out) override {
        if (!out) return kIOReturnBadArgument;
        memcpy(out->bytes, cell_mac, sizeof cell_mac);
        return kIOReturnSuccess;
    }
    IOReturn enable(IONetworkInterface *) override {
        WUJI_LOG("cell: en%u is on\n", interface->getUnitNumber());
        turn(true);
        return kIOReturnSuccess;
    }
    IOReturn disable(IONetworkInterface *) override {
        turn(false);
        return kIOReturnSuccess;
    }
    // The link as the session is. The stack's thread (enable) and the session's may both be here: the last to look sets it right.
    void link() {
        for (uint32_t mtu = sessionMtu(), now;; mtu = now) {
            if (mtu) {
                if (ifnet_t ifp = interface->getIfnet()) ifnet_set_mtu(ifp, mtu);
                setLinkStatus(kIONetworkLinkValid | kIONetworkLinkActive, medium);
            } else {
                setLinkStatus(kIONetworkLinkValid, nullptr);
            }
            if ((now = sessionMtu()) == mtu) return;
        }
    }
    uint32_t sessionMtu() {   // the session's MTU; 0: no session or the interface is off, nothing passes
        IOLockLock(gLock);
        const uint32_t mtu = enabled ? gNet.mtu : 0;
        IOLockUnlock(gLock);
        return mtu;
    }
    UInt32 outputPacket(mbuf_t packet, void *) override;
    IOReturn setPromiscuousMode(bool) override { return kIOReturnSuccess; }
    IOReturn setMulticastMode(bool) override { return kIOReturnSuccess; }
    IOReturn setMulticastList(IOEthernetAddress *, UInt32) override { return kIOReturnSuccess; }
private:
    void turn(bool on) {
        IOLockLock(gLock);
        enabled = on;
        IOLockUnlock(gLock);
        link();
    }
};

OSDefineMetaClassAndStructors(WujiCell, IOEthernetController)

bool WujiCell::start(IOService *provider)
{
    if (!IOEthernetController::start(provider)) return false;
    OSDictionary *media = OSDictionary::withCapacity(1);
    IONetworkMedium *automatic = IONetworkMedium::medium(kIOMediumEthernetAuto, 1000ULL * 1000 * 1000);
    const bool ok = media && automatic && IONetworkMedium::addMedium(media, automatic) && publishMediumDictionary(media);
    medium = ok ? IONetworkMedium::getMediumWithType(getMediumDictionary(), kIOMediumEthernetAuto) : nullptr;
    OSSafeReleaseNULL(automatic);
    OSSafeReleaseNULL(media);
    if (!medium || !setSelectedMedium(medium)) return false;
    return attachInterface(reinterpret_cast<IONetworkInterface **>(&interface), false);
}

namespace {

// An Ethernet frame for the stack: 14 bytes of head, then the body. The IP header lands on a multiple of 4, else ip_input() copies it.
mbuf_t makeFrame(const uint8_t *head, const uint8_t *body, size_t length)
{
    mbuf_t m = nullptr;
    unsigned chunks = 1;
    if (mbuf_allocpacket(MBUF_DONTWAIT, 2048, &chunks, &m)) { count(gCount.noBuffer); return nullptr; }
    uint8_t *data = static_cast<uint8_t *>(mbuf_datastart(m)) + 2;
    if (mbuf_setdata(m, data, CELL_ETHER + length)) { mbuf_freem(m); count(gCount.noBuffer); return nullptr; }
    mbuf_pkthdr_setlen(m, CELL_ETHER + length);
    memcpy(data, head, CELL_ETHER);
    memcpy(data + CELL_ETHER, body, length);
    return m;
}

// An answer of our own, from whatever thread sent the question. The family's input queue is the modem thread's (wuji_cell_receive); a
// packet given as its own parameter goes past that queue (IONetworkInterface::inputPacket, the same in the collection's code). turn: as in pass().
void answer(const uint8_t *frame, size_t length, uint32_t turn)
{
    WujiCell *cell = gCell;
    mbuf_t m = cell && cell->sessionMtu() ? makeFrame(frame, frame + CELL_ETHER, length - CELL_ETHER) : nullptr;
    if (!m) return;
    if (turn != __atomic_load_n(&gTurn, __ATOMIC_RELAXED)) { mbuf_freem(m); count(gCount.dropped); return; }   // an address of the session before
    cell->interface->inputPacket(m, 0, 0, m);
    count(gCount.answered);
}

// One frame of the stack's; the caller has set gDraining and keeps the mbuf. ENOBUFS: again later; anything else: done with it. turn: the
// session it was sent in; looked at last where it is written to the ring or given to the stack.
int pass(const cell_net &net, bool loop, uint32_t turn, mbuf_t packet)
{
    static uint8_t frame[CELL_FRAME_MAX], reply[CELL_REPLY_MAX];
    uint8_t *ip = frame + CELL_ETHER;
    const size_t length = mbuf_pkthdr_len(packet);
    size_t size = 0;
    const cell_verdict verdict = mbuf_copydata(packet, 0, length, frame) ? CELL_DROP : cell_net_out(&net, frame, length, reply, &size);
    if (verdict == CELL_ANSWER) {
        answer(reply, size, turn);
        if (reply[12] == 8 && !reply[13]) WUJI_LOG("cell: DHCP answered (%u: 2 offer, 5 yes, 6 no)\n", reply[CELL_ETHER + 28 + 242]);
        return 0;
    }
    int error = ENETDOWN;
    if (verdict == CELL_SEND && loop) {
        if (cell_echo(ip, size)) {
            cell_ether(frame, cell_mac, 0x0800);
            answer(frame, CELL_ETHER + size, turn);
            return 0;
        }
    } else if (verdict == CELL_SEND) {
        error = wuji_cell_transmit(ip, size, &gTurn, turn);
    }
    if (!error) count(gCount.sent);
    else if (error != ENOBUFS) count(gCount.dropped);
    return error;
}

// Sends what is queued, in order, one thread at a time: who comes while another is at it leaves it to that one.
void drain()
{
    IOLockLock(gLock);
    if (!gDraining) {
        gDraining = true;
        while (gHead && !gStalled) {
            mbuf_t m = gHead;
            const cell_net net = gNet;
            const bool loop = gLoop;
            const uint32_t rooms = gRooms, turn = gTurn;
            IOLockUnlock(gLock);
            const int error = pass(net, loop, turn, m);
            IOLockLock(gLock);
            if (error == ENOBUFS && turn == gTurn) {
                gStalled = rooms == gRooms;   // the room may have come between the answer and here
                continue;
            }
            gHead = mbuf_nextpkt(m);
            if (!gHead) gTail = nullptr;
            gQueued--;
            mbuf_setnextpkt(m, nullptr);
            mbuf_freem(m);
        }
        gDraining = false;
    }
    IOLockUnlock(gLock);
}

}  // namespace

// The stack's threads, several at once. The mbuf is ours whatever is returned: queued here (drain() frees it) or freed here. The value goes
// back to the stack as a BSD errno (ShengEthernet.cpp), so none of IOKit's:
//   0         queued; also for what is then not carried (IPv6, multicast) or dropped because the session ended: counted, as if lost on the way
//   EINVAL    shorter than an Ethernet header
//   EMSGSIZE  longer than the session's MTU: TCP looks at the interface's MTU again
//   ENETDOWN  no session, or no modem side in this kernel
//   ENOBUFS   kQueueMax packets are waiting for the modem: TCP slows down
UInt32 WujiCell::outputPacket(mbuf_t packet, void *)
{
    const size_t length = mbuf_pkthdr_len(packet);
    UInt32 error = 0;
    IOLockLock(gLock);
    if (!gNet.address || (!gLoop && !&wuji_cell_transmit)) { error = ENETDOWN; count(gCount.dropped); }
    else if (length < CELL_ETHER) { error = EINVAL; count(gCount.dropped); }
    else if (length > CELL_ETHER + gNet.mtu) { error = EMSGSIZE; count(gCount.tooLong); }
    else if (gQueued >= kQueueMax) { error = ENOBUFS; count(gCount.full); }
    else {
        mbuf_setnextpkt(packet, nullptr);
        if (gTail) mbuf_setnextpkt(gTail, packet);
        else gHead = packet;
        gTail = packet;
        gQueued++;
    }
    IOLockUnlock(gLock);
    if (error) mbuf_freem(packet);
    else drain();
    return error;
}

namespace {

// gGate held. The class registers here, late, as ShengEthernet's.
bool make()
{
    if (gState) return gState == 1;
    // IONetworkingFamily has no personality on this board; loading it runs its constructors before this class registers.
    const OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IONetworkingFamily");
    void *handle = loaded == kOSReturnSuccess || loaded == kOSKextReturnStartStopError ? OSMetaClass::preModLoad(g_kernel_kmod_info.name) : nullptr;
    if (handle) wuji_cell_static_init();
    WujiCell *cell = nullptr;
    IOService *root = IOService::getResourceService(), *radio = nullptr;
    unsigned attached = 0;
    if (!handle) gState = -1;
    else if (OSMetaClass::postModLoad(handle)) gState = -2;
    else if (!root || !(radio = OSTypeAlloc(IOService)) || !radio->init(nullptr) || !(cell = OSTypeAlloc(WujiCell)) || !cell->init(nullptr)) gState = -3;
    else {
        // What the system takes it for (configd: SCNetworkInterface.c, ifnamer.c). Below a "radio" its service comes after Wi-Fi's; as any other
        // Ethernet's it would come before, and all traffic with it. An interface that is not built in gets no name while the screen is locked.
        radio->setName("radio");
        radio->setProperty("name", "radio");
        radio->setProperty("built-in", true);
        attached = !radio->attach(root) ? 0 : !cell->attach(radio) ? 1 : 2;
        gState = attached < 2 ? -4 : !cell->start(radio) ? -5 : 1;
    }
    if (gState != 1) {
        if (attached == 2) cell->detach(radio);
        if (attached) radio->detach(root);
        OSSafeReleaseNULL(cell);
        OSSafeReleaseNULL(radio);
        WUJI_LOG("cell: no interface (%d)\n", gState);
        return false;
    }
    __atomic_store_n(&gCell, cell, __ATOMIC_RELEASE);   // our reference stays: never freed
    cell->registerService();
    cell->interface->registerService();                 // the system names it, then turns it on
    return true;
}

// gGate held. A session over, begun or changed. s: null, or one with an address.
void change(const struct wuji_cell_session *s, bool loop)
{
    const cell_net net = cell_net_of(s);
    IOLockLock(gLock);
    const bool same = !memcmp(&net, &gNet, sizeof net) && loop == gLoop, had = gNet.address != 0;
    mbuf_t old = nullptr;           // what waits was for this session; the first one is drain()'s while a thread is at it
    if (!same) {
        gNet = cell_net();
        gLoop = gStalled = false;
        gRooms++;
        __atomic_fetch_add(&gTurn, 1u, __ATOMIC_RELAXED);
        if (gDraining && gHead) {
            old = mbuf_nextpkt(gHead);
            mbuf_setnextpkt(gHead, nullptr);
            gTail = gHead;
            gQueued = 1;
        } else {
            old = gHead;
            gHead = gTail = nullptr;
            gQueued = 0;
        }
    }
    IOLockUnlock(gLock);
    if (same) return;
    while (mbuf_t m = old) {
        old = mbuf_nextpkt(m);
        mbuf_setnextpkt(m, nullptr);
        mbuf_freem(m);
        count(gCount.dropped);
    }
    if (had) {
        gCell->link();
        WUJI_LOG("cell: down; %u sent, %u answered here, %u not carried, %u too long, %u with the queue full; %u received, %u bad, %u with the "
                 "interface off, %u without a buffer\n", gCount.sent, gCount.answered, gCount.dropped, gCount.tooLong, gCount.full,
                 gCount.received, gCount.bad, gCount.idle, gCount.noBuffer);
    }
    if (!net.address || !make()) return;
    // configd reads the link's state some time after it is told of a change: a link that is back at once was never down for it, and it would
    // keep the old address.
    if (had) IOSleep(500);
    IOLockLock(gLock);      // a thread that is still at a packet of the old session's has the old gTurn with it
    gNet = net;
    gLoop = loop;
    IOLockUnlock(gLock);
    WUJI_LOG("cell: up%s, DNS servers %u, MTU %u\n", loop ? " (self test)" : "", !!net.dns1 + !!net.dns2, net.mtu);
    gCell->link();
}

int loopSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
    static const struct wuji_cell_session kTest = { 0x0a564802, 0xc0000235, 0, 0 };   // 10.86.72.2; 192.0.2.53, nobody's
    int value = 0;
    if (!req->newptr) return EPERM;
    if (const int err = SYSCTL_IN(req, &value, sizeof(value))) return err;
    if (value != 0 && value != 1) return EINVAL;
    IOLockLock(gGate);
    int err = gReal && value ? EBUSY : 0;
    if (!gReal) {
        change(value ? &kTest : nullptr, value);
        if (value && gState != 1) err = ENXIO;
    }
    IOLockUnlock(gGate);
    return err;
}

struct sysctl_oid gLoopOid;

}  // namespace

extern "C" bool wuji_cell_prepare(void)
{
    if (!gGate) return false;
    IOLockLock(gGate);
    const bool made = make();
    IOLockUnlock(gGate);
    return made;
}

extern "C" void wuji_cell_session(const struct wuji_cell_session *s)
{
    if (!gGate) return;
    IOLockLock(gGate);
    // The end of a session the modem did not have is no reason to end the self test.
    const bool real = s && s->address;
    if (real || gReal) change(real ? s : nullptr, false);
    gReal = real;
    IOLockUnlock(gGate);
}

extern "C" void wuji_cell_receive(const uint8_t *packet, size_t length)
{
    WujiCell *cell = gCell;
    const size_t total = length <= WUJI_CELL_MTU_MAX ? cell_ip4(packet, length) : 0;
    if (!total) { count(gCount.bad); return; }
    if (!cell || !cell->sessionMtu()) { count(gCount.idle); return; }
    uint8_t head[CELL_ETHER];
    cell_ether(head, cell_mac, 0x0800);
    mbuf_t m = makeFrame(head, packet, total);
    if (!m) return;
    cell->interface->inputPacket(m, 0, IONetworkInterface::kInputOptionQueuePacket);
    count(gCount.received);
}

extern "C" void wuji_cell_receive_flush(void)
{
    if (WujiCell *cell = gCell) cell->interface->flushInputQueue();
}

extern "C" void wuji_cell_room(void)
{
    if (!gLock) return;
    IOLockLock(gLock);
    gRooms++;
    gStalled = false;
    IOLockUnlock(gLock);
    drain();
}

// LegacyDisplayProbe.cpp, once: with wuji-mpss=0 nothing is registered. The interface is not made here.
extern "C" void wuji_cell_init(void)
{
    static const char kFmt[] = "I";
    uint32_t on = 1;
    (void)PE_parse_boot_argn("wuji-mpss", &on, sizeof(on));
    if (!on) return;
    gLock = IOLockAlloc();
    gGate = gLock ? IOLockAlloc() : nullptr;
    if (!gGate) return;
    gLoopOid.oid_parent = &sysctl__kern_children;
    gLoopOid.oid_number = OID_AUTO;
    gLoopOid.oid_kind = CTLTYPE_INT | CTLFLAG_WR | CTLFLAG_LOCKED | CTLFLAG_OID2;
    gLoopOid.oid_name = "wuji_cell_loop";
    gLoopOid.oid_handler = loopSysctl;
    gLoopOid.oid_fmt = kFmt;
    gLoopOid.oid_descr = kFmt + 1;
    gLoopOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gLoopOid);
}
