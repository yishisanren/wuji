/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The first packets over a data session: five echo requests and one question to the DNS server, and which of them an IPv4 packet answers.
 * RFC 791, 792, 768, 1035. Addresses with the first number in the highest byte. */
#ifndef WUJI_CELL_PING_H
#define WUJI_CELL_PING_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define CELL_PINGS     5u
#define CELL_NAME      CELL_PINGS       /* cell_reply(): the DNS server's answer */
#define CELL_PING_ID   0x7763u
#define CELL_PING_PORT 0xc763u
#define CELL_PING_BYTES 60u

static inline void cell_be16(uint8_t *p, uint32_t v) {p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v;}
static inline void cell_be32(uint8_t *p, uint32_t v) {cell_be16(p, v >> 16); cell_be16(p + 2, v);}
static inline uint32_t cell_get16(const uint8_t *p) {return (uint32_t)p[0] << 8 | p[1];}

/* The checksum over n bytes, `sum` what else is in it; over bytes that hold their own: 0. */
static inline uint16_t
cell_sum(const uint8_t *p, uint32_t n, uint32_t sum)
{
	for (uint32_t i = 0; i < n; i++) {
		sum += i & 1 ? p[i] : (uint32_t)p[i] << 8;
	}
	sum = (sum & 0xffff) + (sum >> 16);
	return (uint16_t)~(sum + (sum >> 16));
}
/* UDP's pseudo header: both addresses of the IP header at p, the protocol, the length. */
static inline uint32_t
cell_udp_sum(const uint8_t *p, uint32_t length)
{
	uint32_t sum = 17 + length;
	for (unsigned i = 12; i < 20; i += 2) {
		sum += cell_get16(p + i);
	}
	return sum;
}

static inline void
cell_ip(uint8_t *p, uint32_t length, uint8_t protocol, uint32_t from, uint32_t to, uint32_t number)
{
	memset(p, 0, length);
	p[0] = 0x45;
	cell_be16(p + 2, length);
	cell_be16(p + 4, number);
	p[8] = 64;
	p[9] = protocol;
	cell_be32(p + 12, from);
	cell_be32(p + 16, to);
	cell_be16(p + 10, cell_sum(p, 20, 0));
}

static inline uint32_t
cell_echo(uint8_t out[CELL_PING_BYTES], uint32_t from, uint32_t to, unsigned n)
{
	cell_ip(out, CELL_PING_BYTES, 1, from, to, n + 1);
	out[20] = 8;
	cell_be16(out + 24, CELL_PING_ID);
	cell_be16(out + 26, n);
	cell_be16(out + 22, cell_sum(out + 20, CELL_PING_BYTES - 20, 0));
	return CELL_PING_BYTES;
}

/* The address of www.apple.com */
static inline uint32_t
cell_query(uint8_t out[CELL_PING_BYTES], uint32_t from, uint32_t to)
{
	static const uint8_t ask[] __attribute__((section("__DATA_CONST,__const"))) = {CELL_PING_ID >> 8, CELL_PING_ID & 255, 1, 0, 0, 1, 0, 0,
		0, 0, 0, 0, 3, 'w', 'w', 'w', 5, 'a', 'p', 'p', 'l', 'e', 3, 'c', 'o', 'm', 0, 0, 1, 0, 1};
	const uint32_t udp = 8 + sizeof(ask);
	_Static_assert(20 + 8 + sizeof(ask) <= CELL_PING_BYTES, "the question fits");
	cell_ip(out, 20 + udp, 17, from, to, CELL_NAME + 1);
	cell_be16(out + 20, CELL_PING_PORT);
	cell_be16(out + 22, 53);
	cell_be16(out + 24, udp);
	memcpy(out + 28, ask, sizeof(ask));
	cell_be16(out + 26, cell_sum(out + 20, udp, cell_udp_sum(out, udp)));
	return 20 + udp;
}

/* Which of ours the packet answers, whole and with every checksum right: 0 to 4 the echo, CELL_NAME, -1 none. */
static inline int
cell_reply(const uint8_t *p, size_t length, uint32_t us, uint32_t them)
{
	uint8_t both[8];
	if (length < 28 || p[0] >> 4 != 4) {
		return -1;
	}
	const uint32_t head = 4u * (p[0] & 15), whole = cell_get16(p + 2), n = whole - head;
	cell_be32(both, them);
	cell_be32(both + 4, us);
	if (head < 20 || whole > length || whole < head + 8 || cell_sum(p, head, 0) || cell_get16(p + 6) & 0x3fff || memcmp(p + 12, both, 8)) {
		return -1;                      /* a fragment is none either */
	}
	const uint8_t *d = p + head;
	if (p[9] == 1) {
		const uint32_t number = cell_get16(d + 6);
		return !d[0] && !d[1] && !cell_sum(d, n, 0) && cell_get16(d + 4) == CELL_PING_ID && number < CELL_PINGS ? (int)number : -1;
	}
	const uint32_t udp = cell_get16(d + 4);
	if (p[9] != 17 || cell_get16(d) != 53 || cell_get16(d + 2) != CELL_PING_PORT || udp > n || udp < 8 + 12 ||
	    (cell_get16(d + 6) && cell_sum(d, udp, cell_udp_sum(p, udp)))) {
		return -1;
	}
	return cell_get16(d + 8) == CELL_PING_ID && d[10] & 0x80 ? (int)CELL_NAME : -1;
}
#endif
