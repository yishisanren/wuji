/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The IPA's data rings and the QMAP frames in them, no hardware here: WujiIpa.c reads the write pointers and rings the doorbells.
 *
 * QMAP (what the endpoints are set to, WujiIpaCore.h; WDA's "5"): 4 bytes before each packet, in both directions: bit 7 a command, bits
 * 5:0 how many bytes of padding end the packet; the mux; the length with the padding, big-endian. One frame in a transmit buffer, without
 * padding (ios-hyper, the same SoC); up to 16 in a receive buffer, never across two. */
#ifndef WUJI_IPA_DATA_H
#define WUJI_IPA_DATA_H
#include "WujiIpaCore.h"

#define IPA_QMAP 4u
#define IPA_MUX  1u
#define IPA_QMAP_COMMAND 0x80u

/* Both count up; a slot is the number modulo the ring's length. Each TRE makes one event, in order. */
struct ipa_ring {
	uint32_t next, done;            /* TREs given to the IPA; those whose event has been read */
	bool broken;                    /* an event that cannot be: nothing of this ring is believed any more */
	uint32_t first;                 /* a receiving one's: the event ring's write pointer before there was any event */
};

/* The next event, once the event ring's write pointer wp is past it: its slot, the length and the code (1 to 6 are
 * ends of a transfer). A pointer outside the ring says nothing yet. */
#define IPA_EVENT_OVERFLOW 3u           /* more than the buffer held */
static inline bool
ipa_event(const volatile uint32_t *pool, const struct ipa_channel *c, struct ipa_ring *r, uint32_t wp, uint32_t *slot, uint32_t *length,
    uint32_t *code)
{
	const uint32_t at = wp - (IPA_IOVA + c->events_at), mine = r->done % c->slots;
	if (r->broken || at >= c->slots * IPA_ELEMENT || at / IPA_ELEMENT == mine) {
		return false;
	}
	const volatile uint32_t *e = pool + (c->events_at + mine * IPA_ELEMENT) / 4;
	*code = e[2] >> 24;
	if (r->done == r->next || e[0] != IPA_IOVA + c->ring_at + mine * IPA_ELEMENT || e[1] || *code - 1 > 5) {
		r->broken = true;
		return false;
	}
	*slot = mine;
	*length = e[2] & 0xffff;
	r->done++;
	return true;
}

/* Where the doorbells go: behind the last TRE, on the last event read. */
static inline uint32_t ipa_ring_end(const struct ipa_channel *c, const struct ipa_ring *r) {return IPA_IOVA + c->ring_at + r->next % c->slots * IPA_ELEMENT;}
static inline uint32_t ipa_ring_read(const struct ipa_channel *c, const struct ipa_ring *r) {return IPA_IOVA + c->events_at + (r->done - 1) % c->slots * IPA_ELEMENT;}

/* One frame into the next free transmit buffer; false: there is none. One slot stays free, a full ring would look empty. */
static inline bool
ipa_send_put(volatile uint32_t *pool, const struct ipa_channel *c, struct ipa_ring *r, const uint8_t head[IPA_QMAP], const uint8_t *data,
    uint32_t length)
{
	if (r->next - r->done >= c->slots - 1u) {
		return false;
	}
	const uint32_t slot = r->next % c->slots, at = c->buffers_at + slot * IPA_OUT_BUFFER;
	uint8_t *buffer = (uint8_t *)(uintptr_t)pool + at;
	memcpy(buffer, head, IPA_QMAP);
	memcpy(buffer + IPA_QMAP, data, length);
	ipa_tre(pool, c->ring_at, slot, IPA_IOVA + at, IPA_QMAP + length, TRE_TRANSFER);
	r->next++;
	return true;
}

/* A receive buffer given back for one that was filled. All slots but one are always out: the next one's buffer is the one filled before
 * the last, so what the last one holds stays until the next event. */
static inline void
ipa_receive_again(volatile uint32_t *pool, const struct ipa_channel *c, struct ipa_ring *r)
{
	const uint32_t slot = r->next++ % c->slots;
	ipa_tre(pool, c->ring_at, slot, IPA_IOVA + c->buffers_at + slot * c->buffer_bytes, c->buffer_bytes, TRE_TRANSFER);
}

/* The answer to a QMAP command, the same frame with its type (the low bits of its second byte) from 0, a request, to 1: without it the
 * modem may hold the downlink back (ios-hyper; Linux's rmnet does it too). false: it is none, or longer than any we know. */
#define IPA_COMMAND_MAX 256u
struct ipa_frame {const uint8_t *head, *packet; uint32_t length; uint8_t mux; bool command;};
/* The next frame of a receive buffer, *at where it begins: 1, 0 at the end, -1: what follows makes no sense, the rest is dropped. */
static inline int
ipa_frame_next(const uint8_t *buffer, uint32_t length, uint32_t *at, struct ipa_frame *f)
{
	if (*at == length) {
		return 0;
	}
	if (length - *at < IPA_QMAP) {
		return -1;
	}
	const uint8_t *h = buffer + *at;
	const uint32_t whole = (uint32_t)h[2] << 8 | h[3], pad = h[0] & 0x3f;
	if (!whole && length - *at == IPA_QMAP) {
		*at = length;                   /* an empty one of the hardware (2026-12-23: a buffer each); Linux's rmnet drops them too */
		return 0;
	}
	if (whole <= pad || whole > length - *at - IPA_QMAP) {
		return -1;
	}
	*f = (struct ipa_frame){h, h + IPA_QMAP, whole - pad, h[1], (h[0] & IPA_QMAP_COMMAND) != 0};
	*at += IPA_QMAP + whole;
	return 1;
}
/* What follows a frame made no sense, from `at` on: where an IPv4 packet for our mux begins again, one whose own length is its frame's;
 * 0: nowhere. 2026-12-23, the first session: such a rest behind the packet in every buffer, and the DNS server's answer missing. */
static inline uint32_t
ipa_frame_again(const uint8_t *buffer, uint32_t length, uint32_t at)
{
	while (++at < length) {
		uint32_t next = at;
		struct ipa_frame f;
		if (ipa_frame_next(buffer, length, &next, &f) > 0 && !f.command && f.mux == IPA_MUX && f.length >= 20 && f.packet[0] == 0x45 &&
		    ((uint32_t)f.packet[2] << 8 | f.packet[3]) == f.length) {
			return at;
		}
	}
	return 0;
}
static inline bool
ipa_command_ack(const struct ipa_frame *f, uint8_t out[IPA_COMMAND_MAX])
{
	if (f->length < 2 || f->length > IPA_COMMAND_MAX || f->packet[1] & 3) {
		return false;
	}
	memcpy(out, f->packet, f->length);
	out[1] |= 1;
	return true;
}
#endif
