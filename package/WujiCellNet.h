/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* What the made-up router behind the cellular interface does (WujiCell.cpp): which of the stack's Ethernet frames go to the modem, which
 * are answered here (ARP, DHCP), which are dropped. No kernel in it: work/t96/host tests it on the computer. Addresses in host byte order.
 *
 * A cellular session is a point-to-point link: the network's own gateway and mask need not fit the address, and DHCP cannot say that. So
 * the interface is told a /24 around its address with a router in it, and everything for the router's MAC goes to the modem. */
#ifndef WUJI_CELL_NET_H
#define WUJI_CELL_NET_H
#include "WujiCell.h"

enum {
	CELL_ETHER = 14, CELL_FRAME_MAX = CELL_ETHER + WUJI_CELL_MTU_MAX,
	CELL_BOOTP_MIN = 300,           /* the least a DHCP message is padded to */
	CELL_REPLY_MAX = CELL_ETHER + 20 + 8 + CELL_BOOTP_MIN,
	CELL_MTU_MIN = 576, CELL_MTU_UNTOLD = 1430,
	/* Seconds. A new session flaps the link, which makes the system ask again; should it miss that, it learns of the new address when
	 * it renews (after half the time). Renewals are answered here and never wake the modem. */
	CELL_LEASE = 600,
};
enum {CELL_DHCP_DISCOVER = 1, CELL_DHCP_OFFER, CELL_DHCP_REQUEST, CELL_DHCP_DECLINE, CELL_DHCP_ACK, CELL_DHCP_NAK};

/* locally administered; not made from anything of the tablet's */
static const uint8_t cell_mac[6] = {0x02, 0x77, 0x75, 0x6a, 0x69, 0x01}, cell_router_mac[6] = {0x02, 0x77, 0x75, 0x6a, 0x69, 0xfe};

struct cell_net {uint32_t address, mask, router, dns1, dns2, mtu;};     /* address 0: no session */

enum cell_verdict {CELL_DROP, CELL_ANSWER, CELL_SEND};

static inline uint32_t cell_get16(const uint8_t *p) {return (uint32_t)(p[0] << 8 | p[1]);}
static inline uint32_t cell_get32(const uint8_t *p) {return cell_get16(p) << 16 | cell_get16(p + 2);}
static inline void cell_put16(uint8_t *p, uint32_t v) {p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v;}
static inline void cell_put32(uint8_t *p, uint32_t v) {cell_put16(p, v >> 16); cell_put16(p + 2, v);}
static inline void cell_copy(uint8_t *to, const uint8_t *from, size_t n) {while (n--) *to++ = *from++;}
static inline bool cell_same(const uint8_t *a, const uint8_t *b, size_t n) {while (n && *a == *b) {a++; b++; n--;} return !n;}

/* The Internet checksum, ready to be stored; 0 over data that has a right one in it. */
static inline uint32_t
cell_checksum(const uint8_t *p, size_t n)
{
	uint32_t sum = 0;
	for (; n > 1; p += 2, n -= 2) {
		sum += cell_get16(p);
	}
	sum += n ? (uint32_t)*p << 8 : 0;
	sum = (sum & 0xffff) + (sum >> 16);
	sum = (sum & 0xffff) + (sum >> 16);
	return ~sum & 0xffff;
}

/* A /24, or as much shorter (to /8) as it takes for the address to be neither the subnet's first nor its last. */
static inline uint32_t
cell_mask(uint32_t address)
{
	uint32_t mask = 0xffffff00;
	while (mask != 0xff000000 && (!(address & ~mask) || (address | mask) == 0xffffffff)) {
		mask <<= 1;
	}
	return mask;
}

static inline struct cell_net
cell_net_of(const struct wuji_cell_session *s)
{
	struct cell_net n = {0, 0, 0, 0, 0, 0};
	if (s && s->address) {
		n.address = s->address;
		n.mask = cell_mask(s->address);
		n.router = (s->address & n.mask) | 1;
		n.router += n.router == s->address;
		n.dns1 = s->dns1;
		n.dns2 = s->dns2;
		n.mtu = s->mtu < CELL_MTU_MIN ? CELL_MTU_UNTOLD : s->mtu > WUJI_CELL_MTU_MAX ? WUJI_CELL_MTU_MAX : s->mtu;
	}
	return n;
}

/* A whole IPv4 packet? Its length by its own header, 0 if not. */
static inline size_t
cell_ip4(const uint8_t *ip, size_t length)
{
	if (length < 20 || ip[0] >> 4 != 4) {
		return 0;
	}
	const size_t header = 4 * (ip[0] & 15u), total = cell_get16(ip + 2);
	return header >= 20 && total >= header && total <= length ? total : 0;
}

/* The Ethernet header of a frame from the router. */
static inline void
cell_ether(uint8_t *frame, const uint8_t *to, uint32_t type)
{
	cell_copy(frame, to, 6);
	cell_copy(frame + 6, cell_router_mac, 6);
	cell_put16(frame + 12, type);
}

/* A request for the router's address, from the session's address or from none. An address of an earlier session gets no answer, so that
 * the system does not take its old lease for good; nor does a question for our own address, which would look like a conflict. */
static inline size_t
cell_arp(const struct cell_net *n, const uint8_t *frame, size_t length, uint8_t *reply)
{
	const uint8_t *arp = frame + CELL_ETHER;
	if (length < CELL_ETHER + 28 || cell_get32(arp) != 0x00010800 || cell_get32(arp + 4) != 0x06040001 || cell_get32(arp + 24) != n->router ||
	    (cell_get32(arp + 14) && cell_get32(arp + 14) != n->address)) {
		return 0;
	}
	cell_ether(reply, frame + 6, 0x0806);
	cell_put32(reply + 14, 0x00010800);
	cell_put32(reply + 18, 0x06040002);
	cell_copy(reply + 22, cell_router_mac, 6);
	cell_put32(reply + 28, n->router);
	cell_copy(reply + 32, arp + 8, 10);
	return CELL_ETHER + 28;
}

static inline uint8_t *
cell_option(uint8_t *o, uint8_t code, uint32_t value)
{
	o[0] = code;
	o[1] = 4;
	cell_put32(o + 2, value);
	return o + 6;
}

/* dhcp: the UDP payload. The answer's length, 0: none (a release, a decline, an inform, not DHCP, malformed). */
static inline size_t
cell_dhcp(const struct cell_net *n, const uint8_t *frame, const uint8_t *dhcp, size_t length, uint8_t *reply)
{
	uint32_t type = 0, wanted = 0;
	if (length < 240 || cell_get16(dhcp) != 0x0101 || dhcp[2] != 6 || cell_get32(dhcp + 236) != 0x63825363) {
		return 0;
	}
	for (size_t i = 240; i < length && dhcp[i] != 255;) {
		if (!dhcp[i]) {
			i++;
			continue;
		}
		if (length - i < 2 || length - i - 2 < dhcp[i + 1]) {
			return 0;
		}
		if (dhcp[i] == 53 && dhcp[i + 1] == 1) {
			type = dhcp[i + 2];
		} else if (dhcp[i] == 50 && dhcp[i + 1] == 4) {
			wanted = cell_get32(dhcp + i + 2);
		}
		i += 2u + dhcp[i + 1];
	}
	if (type != CELL_DHCP_DISCOVER && type != CELL_DHCP_REQUEST) {
		return 0;
	}
	wanted = wanted ? wanted : cell_get32(dhcp + 12);       /* a renewal has it as ciaddr */
	const uint8_t kind = type == CELL_DHCP_DISCOVER ? CELL_DHCP_OFFER : wanted && wanted != n->address ? CELL_DHCP_NAK : CELL_DHCP_ACK;

	for (size_t i = 0; i < CELL_REPLY_MAX; i++) {
		reply[i] = 0;
	}
	uint8_t *ip = reply + CELL_ETHER, *udp = ip + 20, *boot = udp + 8, *o = boot + 240;
	cell_ether(reply, frame + 6, 0x0800);
	cell_put16(ip, 0x4500);
	cell_put16(ip + 2, CELL_REPLY_MAX - CELL_ETHER);
	cell_put16(ip + 8, 64 << 8 | 17);
	cell_put32(ip + 12, n->router);
	cell_put32(ip + 16, 0xffffffff);
	cell_put16(ip + 10, cell_checksum(ip, 20));
	cell_put16(udp, 67);
	cell_put16(udp + 2, 68);
	cell_put16(udp + 4, 8 + CELL_BOOTP_MIN);                /* no UDP checksum */
	cell_put32(boot, 0x02010600);
	cell_copy(boot + 4, dhcp + 4, 4);                       /* the transaction */
	cell_copy(boot + 10, dhcp + 10, 2);                     /* the flags */
	cell_copy(boot + 28, dhcp + 28, 16);                    /* the client's MAC */
	cell_put32(boot + 236, 0x63825363);
	*o++ = 53; *o++ = 1; *o++ = kind;
	o = cell_option(o, 54, n->router);
	if (kind != CELL_DHCP_NAK) {
		cell_put32(boot + 16, n->address);
		cell_put32(boot + 20, n->router);
		o = cell_option(o, 51, CELL_LEASE);
		o = cell_option(o, 1, n->mask);
		o = cell_option(o, 3, n->router);
		if (n->dns1 || n->dns2) {
			uint8_t *servers = o;
			o = cell_option(o, 6, n->dns1 ? n->dns1 : n->dns2);
			if (n->dns1 && n->dns2) {
				servers[1] = 8;
				cell_put32(o, n->dns2);
				o += 4;
			}
		}
		*o++ = 26; *o++ = 2; cell_put16(o, n->mtu); o += 2;
	}
	*o = 255;
	return CELL_REPLY_MAX;
}
/* the most options there are: 53, 54, 51, 1, 3, two DNS servers, 26, the end */
_Static_assert(240 + 3 + 4 * 6 + 10 + 4 + 1 <= CELL_BOOTP_MIN, "a DHCP answer is always CELL_BOOTP_MIN long");

/* A frame from the stack. CELL_ANSWER: the reply is *size bytes in reply[CELL_REPLY_MAX]. CELL_SEND: the IP packet is at
 * frame + CELL_ETHER, *size bytes (what pads the frame is left out). */
static inline enum cell_verdict
cell_net_out(const struct cell_net *n, const uint8_t *frame, size_t length, uint8_t *reply, size_t *size)
{
	*size = 0;
	if (!n->address || length < CELL_ETHER) {
		return CELL_DROP;
	}
	const uint32_t type = cell_get16(frame + 12);
	if (type == 0x0806) {
		return (*size = cell_arp(n, frame, length, reply)) ? CELL_ANSWER : CELL_DROP;
	}
	const uint8_t *ip = frame + CELL_ETHER;
	const size_t total = type == 0x0800 ? cell_ip4(ip, length - CELL_ETHER) : 0;
	if (!total) {
		return CELL_DROP;
	}
	const uint32_t to = cell_get32(ip + 16);
	const size_t header = 4 * (ip[0] & 15u);
	/* UDP to the router's DHCP port, not a fragment: the router's business, whatever it says; never the modem's */
	if (ip[9] == 17 && !(cell_get16(ip + 6) & 0x3fff) && (to == 0xffffffff || to == n->router) && total >= header + 8 &&
	    cell_get16(ip + header + 2) == 67) {
		const uint8_t *udp = ip + header;
		const size_t bytes = cell_get16(udp + 4);
		if (cell_get16(udp) == 68 && bytes >= 8 && bytes <= total - header) {
			*size = cell_dhcp(n, frame, udp + 8, bytes - 8, reply);
		}
		return *size ? CELL_ANSWER : CELL_DROP;
	}
	/* what a LAN keeps to itself: everyone, the subnet's everyone, multicast */
	if (!cell_same(frame, cell_router_mac, 6) || to == 0xffffffff || to == (n->address | ~n->mask) || to >> 28 == 0xe) {
		return CELL_DROP;
	}
	*size = total;
	return CELL_SEND;
}

/* The self test's far end: an ICMP echo request becomes its answer, in place. */
static inline bool
cell_echo(uint8_t *ip, size_t length)
{
	const size_t header = 4 * (ip[0] & 15u);
	if (cell_ip4(ip, length) != length || length < header + 8 || ip[9] != 1 || (cell_get16(ip + 6) & 0x3fff) || cell_get16(ip + header) != 0x0800 ||
	    cell_checksum(ip, header) || cell_checksum(ip + header, length - header)) {
		return false;
	}
	const uint32_t from = cell_get32(ip + 12);
	cell_copy(ip + 12, ip + 16, 4);         /* the header's checksum stays right */
	cell_put32(ip + 16, from);
	ip[header] = 0;
	cell_put16(ip + header + 2, 0);
	cell_put16(ip + header + 2, cell_checksum(ip + header, length - header));
	return true;
}
#endif
