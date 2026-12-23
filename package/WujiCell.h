/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Between the modem's side (WujiMpss.c, WujiIpa.c: the session and the packets) and the network interface (WujiCell.cpp). C, IPv4 only.
 * Addresses in host byte order. Packets are bare IP packets: the QMAP header is the modem side's business. */
#ifndef WUJI_CELL_H
#define WUJI_CELL_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

enum { WUJI_CELL_MTU_MAX = 1500 };

struct wuji_cell_session {
	uint32_t address, dns1, dns2;   /* dns 0: none */
	uint32_t mtu;                   /* 0: not told; then 1430 */
};

/* Neither side calls the other with a lock of its own held: the stack may answer from inside wuji_cell_receive_flush() and
 * wuji_cell_room(), with a wuji_cell_transmit(). The modem side calls the five below from one thread at a time, and through weak
 * references: without WujiCell.cpp they are NULL. */
/* The interface, made now if it is not yet, link down; it stays. May take seconds. false: there is none, nor will be before a restart. */
bool wuji_cell_prepare(void);
/* The session came up, changed or (NULL) is over; *s is copied before the return. NULL also ends a wait for wuji_cell_room(): what waited
 * is dropped; a thread may still be at one packet: wuji_cell_transmit() refuses it, whenever that comes. While
 * kern.wuji_cell_loop runs, a real session ends the loop first. */
void wuji_cell_session(const struct wuji_cell_session *s);
/* One IP packet from the modem; copied before the return. */
void wuji_cell_receive(const uint8_t *packet, size_t length);
/* The end of a batch of wuji_cell_receive(). */
void wuji_cell_receive_flush(void);
/* There is room again after wuji_cell_transmit() said ENOBUFS. */
void wuji_cell_room(void);

/* The modem side, called by WujiCell.cpp from the network stack's threads, several at once; a weak reference there too. Copies the
 * packet; neither waits nor allocates. 0, ENOBUFS (the ring is
 * full: the stack keeps the packet and stalls until wuji_cell_room()), ENETDOWN (no session, or *turns, the count of the sessions, is not
 * `turn` any more), EMSGSIZE. */
int wuji_cell_transmit(const uint8_t *packet, size_t length, const uint32_t *turns, uint32_t turn);

#ifdef __cplusplus
}
#endif
#endif
