/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The QMI requests from "the card is there" to "the session has an address", and what their answers say. No hardware and no state here:
 * WujiMpss.c asks one after the other. Nothing in this file knows how to send a PIN.
 *
 * Service, message and TLV numbers and their values are facts read out of ios-hyper's mpss.c and nas.c (the same SoC under XNU) and
 * libqmi's enumerations, none of their text is here:
 *   UIM 0x0b  0x2f card status: 0x10 {primary GW application {u8 its number in the slot, u8 the logical slot, both from 0}, 3 more, u8
 *             slots, per slot {card, 4 bytes, applications, each {type, state, 4 bytes, AID with its length, 7 bytes}}}
 *             0x46 switch slot: 0x01 u8 logical slot, 0x02 u32 physical slot, from 1
 *             0x47 slot status: 0x10 {u8 slots, per physical slot {u32 card, 2 there, u32 state, 1 active, u8 logical slot, from 1, ICCID
 *             with its length}}; the EID is in another TLV that is not read
 *             0x38 change provisioning session: 0x01 {0 primary GW, 1 activate}, 0x10 {u8 slot, AID with its length}
 *   DMS 0x02  0x2d operating mode, answer 0x01 u8; 0x2e set it, 0x01 u8: 0 online, 1 low power
 *   NAS 0x03  0x24 serving system: 0x01 {u8 registration, CS, PS, network, radios, a u8 each}, 0x10 u8 roaming indicator, 0x12 the
 *             network {u16 country, u16 network, its name with its length}
 *             0x22 register: 0x01 u8 1 automatic
 *             0x25 home network: 0x01 as 0x12 above
 *             0x33 system selection: 0x17 u8 how long, 0 until the modem is switched off, 1 for good; 0x21 u32 usage, 1 voice first, 2 data;
 *             0x11 u16 the radios that are allowed, a bit each: 0x10 4G, 0x40 5G
 *             0x34 what that is now: 0x1f u32 usage, 0x11 the allowed ones, 0x22 u16 the radios that are switched off
 *             0x4d system info: 0x19 LTE, 0x4b NR, each with {.., u8 valid, u8 domain, u8 cause} of a refusal behind its first 16 bytes; what is
 *             before and behind that says where the tablet is, and is not read
 *             0x4f signal: 0x14 LTE {i8 RSSI, i8 RSRQ, i16 RSRP, i16 SNR}, 0x17 NR {i16 RSRP, i16 SNR}, 0x18 NR i16 RSRQ
 *   DPM 0x2f  0x20 open port: 0x11 {u8 count, u32 type, interface, the modem's receiving endpoint, its sending one}
 *   WDA 0x1a  0x20 data format: u32 each, 0x11 link layer (2 raw IP), 0x12 up, 0x13 down (5 QMAP), 0x15 packets, 0x16 bytes at a time;
 *             0x17 {u32 type, interface}
 *   WDS 0x01  0xa2 bind: 0x10 {u32 type, interface}, 0x11 u8 mux; 0xaf subscription: 0x01 u32 1 the first; 0x4d family: 0x01 u8 4
 *             0x20 start: 0x19 u8 4, with an APN 0x14 its text, 0x16 0, 0x35 1, 0x39 1, 0x3c 1; answer 0x01 u32 handle, 0x10 u16
 *             reason, 0x11 {u16 type, u16 reason}; 0x21 stop: 0x01 u32 handle; 0x22 indication: 0x01 u8 1 over,
 *             0x10 and 0x11 as in the answer to 0x20
 *             0x2d settings: 0x10 u32 which; answer u32 each, 0x15 0x16 DNS, 0x1e address, 0x20 gateway, 0x21 mask, 0x29 MTU */
#ifndef WUJI_CELL_QMI_H
#define WUJI_CELL_QMI_H
#include "WujiIpaQmi.h"

enum { CellUim, CellDms, CellNas, CellDpm, CellWda, CellWds, CellServices };
/* In this order; CellPing is no request but the session itself, CellStop belongs to the way back, CellHome to a refused CellStart,
 * CellOwn is asked beside the steps. */
enum { CellCard, CellSlot, CellSlots, CellProvision, CellMode, CellUse, Cell4G, CellOnline, CellLow, CellServing, CellRegister, CellPort, CellFormat,
	CellBind, CellSubscription, CellFamily, CellStart, CellSettings, CellPing, CellStop, CellHome, CellOwn, CellAsks };
/* Per service: its number, and where to begin again once it has gone. */
static const struct {uint8_t number, first;} cell_services[CellServices] IPA_CONST = {
	{0x0b, CellCard}, {0x02, CellMode}, {0x03, CellServing}, {0x2f, CellPort}, {0x1a, CellFormat}, {0x01, CellBind},
};
#define CELL_LONGEST_BODY 46u
/* CellUse, all of it: until the modem is switched off (1 in place of the first 0 would write it down for good), data before voice. There is no other
 * 0x33 but the two below. Voice first is a modem that leaves a network where nobody makes calls for it (T246). */
#define CELL_USE_BODY 0x17, 1, 0, 0, 0x21, 4, 0, 2, 0, 0, 0
#define CELL_USE_IS(t, n, n1, good, u, m, m1, use, a, b, c) ((t) == 0x17 && (n) == 1 && !(n1) && (good) == 0 && (u) == 0x21 && (m) == 4 && \
	!(m1) && (use) == 2 && !(a) && !(b) && !(c))
#define CELL_USE_ONLY(...) CELL_USE_IS(__VA_ARGS__)
_Static_assert(CELL_USE_ONLY(CELL_USE_BODY), "0x33: for this start only, data before voice, nothing else");
/* Cell4G and CellOwn: until then, too, which radios are allowed, and nothing else: 4G alone, or what 0x34 has said at first (behind this body). */
#define CELL_RATS_BODY 0x17, 1, 0, 0, 0x11, 2, 0
#define CELL_4G_BODY CELL_RATS_BODY, 0x10, 0
#define CELL_RATS_IS(t, n, n1, good, r, m, m1, lo, hi) ((t) == 0x17 && (n) == 1 && !(n1) && (good) == 0 && (r) == 0x11 && (m) == 2 && !(m1) && \
	(lo) == 0x10 && !(hi))
#define CELL_RATS_ONLY(...) CELL_RATS_IS(__VA_ARGS__)
_Static_assert(CELL_RATS_ONLY(CELL_4G_BODY) && sizeof((uint8_t[]){CELL_4G_BODY}) == 9, "0x33: for this start only, 4G alone, nothing else");
/* changes: it changes what the modem does, and gets a "next:" line. body: the TLVs that are always the same. */
static const struct {
	uint8_t service, message, changes, seconds, bytes, body[CELL_LONGEST_BODY];
	char name[45];
} cell_asks[CellAsks] IPA_CONST = {
	[CellCard] = {CellUim, 0x2f, 0, 10, 0, {0}, "the card's status"},
	[CellSlot] = {CellUim, 0x46, 1, 10, 11, {1, 1, 0, 1, 2, 4, 0, 2, 0, 0, 0}, "logical slot 1 pointed at physical slot 2"},
	[CellSlots] = {CellUim, 0x47, 0, 10, 0, {0}, "the slots' status"},
	[CellProvision] = {CellUim, 0x38, 1, 10, 5, {1, 2, 0, 0, 1}, "slot 1's application made the primary one"},
	[CellMode] = {CellDms, 0x2d, 0, 10, 0, {0}, "the operating mode"},
	[CellUse] = {CellNas, 0x33, 1, 10, sizeof((uint8_t[]){CELL_USE_BODY}), {CELL_USE_BODY}, "data before voice, for this start only"},
	[Cell4G] = {CellNas, 0x33, 1, 10, sizeof((uint8_t[]){CELL_4G_BODY}), {CELL_4G_BODY}, "4G alone, for this start only"},
	[CellOnline] = {CellDms, 0x2e, 1, 10, 4, {1, 1, 0, 0}, "the modem online"},
	[CellLow] = {CellDms, 0x2e, 1, 10, 4, {1, 1, 0, 1}, "the modem to low power"},
	[CellServing] = {CellNas, 0x24, 0, 10, 0, {0}, "the serving system"},
	[CellRegister] = {CellNas, 0x22, 1, 10, 4, {1, 1, 0, 1}, "automatic registration"},
	[CellPort] = {CellDpm, 0x20, 1, 10, 20, {0x11, 17, 0, 1, 4, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 24, 0, 0, 0}, "the data port opened"},
	[CellFormat] = {CellWda, 0x20, 1, 10, 46, {0x11, 4, 0, 2, 0, 0, 0, 0x12, 4, 0, 5, 0, 0, 0, 0x13, 4, 0, 5, 0, 0, 0,
	    0x15, 4, 0, 16, 0, 0, 0, 0x16, 4, 0, 0, 0x38, 0, 0, 0x17, 8, 0, 4, 0, 0, 0, 1, 0, 0, 0}, "the data format"},
	[CellBind] = {CellWds, 0xa2, 1, 10, 15, {0x10, 8, 0, 4, 0, 0, 0, 1, 0, 0, 0, 0x11, 1, 0, 1}, "our WDS client bound to mux 1"},
	[CellSubscription] = {CellWds, 0xaf, 1, 10, 7, {1, 4, 0, 1, 0, 0, 0}, "our WDS client bound to subscription 1"},
	[CellFamily] = {CellWds, 0x4d, 1, 10, 4, {1, 1, 0, 4}, "IPv4"},
	[CellStart] = {CellWds, 0x20, 1, 40, 4, {0x19, 1, 0, 4}, "the data session started"},
	[CellSettings] = {CellWds, 0x2d, 0, 10, 7, {0x10, 4, 0, 0x10, 0xa3, 0, 0}, "the session's settings"},
	[CellPing] = {CellWds, 0, 0, 0, 0, {0}, "the pings"},
	[CellStop] = {CellWds, 0x21, 1, 3, 0, {0}, "the data session stopped"},
	[CellHome] = {CellNas, 0x25, 0, 10, 0, {0}, "the home network"},
	[CellOwn] = {CellNas, 0x33, 1, 10, sizeof((uint8_t[]){CELL_RATS_BODY}), {CELL_RATS_BODY}, "the radios of before, for this start only"},
};
#define CELL_DISCONNECT 0x22u           /* the indication of WDS */
#define CELL_BAD_HANDLE 9u              /* QMI errors: there is no such session */
#define CELL_NO_EFFECT  26u             /* it is so already */
#define CELL_NOT_READY  52u             /* of 0x2e: by way of low power, then */
#define CELL_NOT_YET    70u             /* of 0x20: the packet domain is not attached yet */

#define CELL_APN_MAX       62u
#define CELL_AID_MAX       32u
#define CELL_MORE_BYTES    (3u + CELL_APN_MAX + 16u)
#define CELL_REQUEST_BYTES (QCOM_QMI_HEADER + CELL_LONGEST_BODY + CELL_MORE_BYTES)

/* The request `ask`, `more` TLVs behind those that are always the same; returns its length. */
static inline uint32_t
cell_request(uint8_t out[CELL_REQUEST_BYTES], unsigned ask, uint16_t transaction, const uint8_t *more, uint32_t bytes)
{
	const uint32_t fixed = cell_asks[ask].bytes;
	ipa_put_header(out, QCOM_QMI_REQUEST, transaction, cell_asks[ask].message, fixed + bytes);
	memcpy(out + QCOM_QMI_HEADER, cell_asks[ask].body, fixed);
	if (bytes) {
		memcpy(out + QCOM_QMI_HEADER + fixed, more, bytes);
	}
	return QCOM_QMI_HEADER + fixed + bytes;
}

/* What CellStart needs with an APN. Only with one: the default profile refuses the four numbers (17, a missing argument). */
static inline uint32_t
cell_put_apn(uint8_t *out, const char *apn)
{
	static const uint8_t with[16] IPA_CONST = {0x16, 1, 0, 0, 0x35, 1, 0, 1, 0x39, 1, 0, 1, 0x3c, 1, 0, 1};
	const uint32_t n = (uint32_t)strnlen(apn, CELL_APN_MAX);
	uint8_t *at = ipa_put_tlv(out, 0x14, (uint8_t)n);
	memcpy(at, apn, n);
	memcpy(at + n, with, sizeof(with));
	return 3 + n + sizeof(with);
}

static inline uint32_t
cell_get32(const uint8_t *v)
{
	return (uint32_t)v[0] | (uint32_t)v[1] << 8 | (uint32_t)v[2] << 16 | (uint32_t)v[3] << 24;
}

/* The answer's result: 0 or the QMI error; -1: it has none. */
static inline int
cell_result(const QcomQmiMessage *m)
{
	uint32_t size = 0;
	const uint8_t *v = qcom_qmi_tlv(m, 2, &size);
	if (!v || size != 4) {
		return -1;
	}
	const uint32_t both = cell_get32(v);
	return !(both & 0xffff) ? 0 : both >> 16 ? (int)(both >> 16) : 0xffff;
}

static inline uint32_t
cell_number(const QcomQmiMessage *m, uint8_t type)
{
	uint32_t size = 0;
	const uint8_t *v = qcom_qmi_tlv(m, type, &size);
	return v && size == 4 ? cell_get32(v) : 0;
}

static inline uint16_t
cell_le16(const uint8_t *v)
{
	return (uint16_t)((uint32_t)v[0] | (uint32_t)v[1] << 8);
}

/* Why a dial was refused, or a session has ended; 0: not told. */
struct cell_end {uint16_t reason, type, detail;};
static inline struct cell_end
cell_end_read(const QcomQmiMessage *m)
{
	uint32_t size = 0, more = 0;
	const uint8_t *v = qcom_qmi_tlv(m, 0x10, &size), *detail = qcom_qmi_tlv(m, 0x11, &more);
	const bool all = detail && more == 4;
	return (struct cell_end){v && size == 2 ? cell_le16(v) : 0, all ? cell_le16(detail) : 0, all ? cell_le16(detail + 2) : 0};
}

/* The country of a network {u16 country, u16 network, its name with its length}; 0: not told, or no country's number: two of those are not the same
 * country. It is compared, and never printed. */
static inline uint16_t
cell_country(const QcomQmiMessage *m, uint8_t type)
{
	uint32_t size = 0;
	const uint8_t *v = qcom_qmi_tlv(m, type, &size);
	const uint16_t country = v && size >= 5 && size >= 5u + v[4] ? cell_le16(v) : 0;
	return country <= 999 ? country : 0;
}

/* ---- the card ---- */
#define CELL_NO_APP 0xffu
struct cell_card {
	uint8_t primary, primary_slot;  /* the primary application's number in its logical slot, both from 0; 0xff 0xff: none */
	struct {
		uint8_t card, app;      /* card 1: there; app: the state of its first SIM or USIM application */
		uint8_t number;         /* that application's */
		uint8_t aid_bytes, aid[CELL_AID_MAX];   /* never printed */
	} slot[2];
};
static inline bool
cell_card_read(const uint8_t *v, uint32_t size, struct cell_card *c)
{
	uint32_t at = 9;
	memset(c, 0, sizeof(*c));
	c->slot[0].app = c->slot[1].app = CELL_NO_APP;
	if (!v || size < at || v[8] > 8) {
		return false;
	}
	c->primary = v[0];
	c->primary_slot = v[1];
	for (unsigned slot = 0; slot < v[8]; slot++) {
		if (at + 6 > size) {
			return false;
		}
		const unsigned apps = v[at + 5];
		if (slot < 2) {
			c->slot[slot].card = v[at];
		}
		at += 6;
		for (unsigned a = 0; a < apps; a++) {
			if (at + 7 > size || at + 14 + v[at + 6] > size) {
				return false;
			}
			if (slot < 2 && c->slot[slot].app == CELL_NO_APP && (v[at] == 1 || v[at] == 2)) {
				c->slot[slot].app = v[at + 1];
				c->slot[slot].number = (uint8_t)a;
				if (v[at + 6] <= CELL_AID_MAX) {
					c->slot[slot].aid_bytes = v[at + 6];
					memcpy(c->slot[slot].aid, v + at + 7, v[at + 6]);
				}
			}
			at += 14u + v[at + 6];
		}
	}
	return true;
}
/* Is the application we go by, of logical slot 1, the primary one? That one the modem registers and dials with. */
static inline bool
cell_card_primary(const struct cell_card *c)
{
	return c->slot[0].app != CELL_NO_APP && c->primary_slot == 0 && c->primary == c->slot[0].number;
}
/* Which card is wanted, as kern.wuji_cell_want has it: the one in physical slot 1, the eSIM in physical slot 2, or slot 1's if there is one. */
enum { CellWant1 = 1, CellWant2, CellWantAny };
/* What to do about it: look again later, CellSlot, CellSlots, CellProvision, on with CellMode, or stop: it wants a PIN or PUK, is locked or
 * refused. The modem starts with either physical slot at the logical one of its number. switched, provisioned: it was asked for, that is once
 * a run, whatever the answer was. mapped: the wanted card is known to be at logical slot 1; nothing is done with that one before. */
enum { CardWait = -1, CardStop = -2 };
static inline int
cell_card_next(const struct cell_card *c, unsigned want, bool mapped, bool switched, bool provisioned)
{
	const unsigned s = want == CellWantAny ? c->slot[0].card != 1 : !mapped;
	const uint8_t app = c->slot[s].app;
	if (c->slot[s].card != 1 || app == CELL_NO_APP) {
		return CardWait;
	}
	if (app >= 2 && app <= 6) {
		return CardStop;
	}
	if (s) {
		return switched || want == CellWant1 ? CardWait : CellSlot;
	}
	if (!mapped) {
		return CellSlots;
	}
	if (cell_card_primary(c)) {
		return app == 7 ? CellMode : CardWait;
	}
	return !provisioned && c->slot[0].aid_bytes && (app == 7 || app == 1) ? CellProvision : CardWait;
}
static inline uint32_t
cell_put_aid(uint8_t *out, const struct cell_card *c)
{
	uint8_t *at = ipa_put_tlv(out, 0x10, (uint8_t)(2 + c->slot[0].aid_bytes));
	*at++ = 1;
	*at++ = c->slot[0].aid_bytes;
	memcpy(at, c->slot[0].aid, c->slot[0].aid_bytes);
	return 5u + c->slot[0].aid_bytes;
}
_Static_assert(5 + CELL_AID_MAX <= CELL_MORE_BYTES, "an AID in a request");

/* The first two physical slots. Their ICCIDs are stepped over, not copied. */
struct cell_slots {struct {uint32_t card, state; uint8_t logical;} at[2];};
static inline bool
cell_slots_read(const QcomQmiMessage *m, struct cell_slots *s)
{
	uint32_t size = 0, at = 1;
	const uint8_t *v = qcom_qmi_tlv(m, 0x10, &size);
	if (!v || !size || v[0] < 2) {
		return false;
	}
	for (unsigned i = 0; i < 2; i++) {
		if (at + 10 > size || at + 10 + v[at + 9] > size) {
			return false;
		}
		s->at[i].card = cell_get32(v + at);
		s->at[i].state = cell_get32(v + at + 4);
		s->at[i].logical = v[at + 8];
		at += 10u + v[at + 9];
	}
	return true;
}
/* The physical slot that is active at logical slot 1, from 1; 0: none, or both say so. */
static inline unsigned
cell_slots_first(const struct cell_slots *s)
{
	const bool one = s->at[0].state == 1 && s->at[0].logical == 1, two = s->at[1].state == 1 && s->at[1].logical == 1;
	return one == two ? 0 : one ? 1 : 2;
}

/* ---- the network ---- */
struct cell_serving {
	uint8_t registration;           /* 1 registered, 3 denied */
	uint8_t attached;               /* the packet domain: 1 yes */
	uint8_t roaming;                /* 0 roaming, 1 at home (libqmi), CELL_NOT_TOLD */
	uint8_t radio;                  /* 5 UMTS, 8 LTE, 12 NR; 0 none */
	uint16_t country;               /* 0: not told */
};
#define CELL_NOT_TOLD 0xffu
static inline bool
cell_serving_read(const QcomQmiMessage *m, struct cell_serving *s)
{
	uint32_t size = 0, more = 0;
	const uint8_t *v = qcom_qmi_tlv(m, 1, &size), *roaming = qcom_qmi_tlv(m, 0x10, &more);
	if (!v || size < 5 || size < 5u + v[4]) {
		return false;
	}
	*s = (struct cell_serving){v[0], v[2], roaming && more == 1 ? roaming[0] : CELL_NOT_TOLD, v[4] ? v[5] : 0,
		cell_country(m, 0x12)};
	return true;
}
/* Where we are registered. Domestic: not at home as the modem sees it, but in the card's own country, where one network carries another's cards.
 * Abroad: another country, whether the modem says that it roams or nothing. Roaming: it says so, and one of the countries is not told. Only the
 * first two are dialled in, and the last two end a session. */
enum { CellNowhere, CellAtHome, CellDomestic, CellAbroad, CellRoaming };
static inline unsigned
cell_place(const struct cell_serving *s, uint16_t home)
{
	if (s->registration != 1) {
		return CellNowhere;
	}
	if (s->roaming == 1) {
		return CellAtHome;
	}
	if (home && s->country) {
		return s->country == home ? CellDomestic : CellAbroad;
	}
	return s->roaming == CELL_NOT_TOLD ? CellNowhere : CellRoaming;
}

/* What NAS is asked besides, each time the network is looked at: these four questions, all without a body. */
enum { CellExtraHome, CellExtraSystem, CellExtraSignal, CellExtraUse, CellExtras };
static const uint8_t cell_extras[CellExtras] IPA_CONST = {0x25, 0x4d, 0x4f, 0x34};
struct cell_extra {
	uint16_t country;       /* the home network's */
	uint8_t refused[2];     /* LTE, NR: the cause, 3GPP's */
	int16_t signal[2][3];   /* LTE, NR: RSRP in dBm, RSRQ in dB, SNR in 0.1 dB */
	uint16_t off, allowed;  /* the radios that are switched off, and that are allowed, a bit each */
	uint8_t use;            /* 1 voice first, 2 data first */
	uint8_t told;           /* a bit for each question that was answered; what is 0 above was not told */
};
static inline int16_t
cell_level(const uint8_t *v)
{
	const int16_t level = (int16_t)cell_le16(v);
	return level == INT16_MIN ? 0 : level;  /* the modem's word for none */
}
static inline void
cell_extra_read(struct cell_extra *x, unsigned what, const QcomQmiMessage *m)
{
	uint32_t size = 0;
	const uint8_t *v;
	x->told |= (uint8_t)(1u << what);
	switch (what) {
	case CellExtraHome:
		x->country = cell_country(m, 1);
		break;
	case CellExtraSystem:
		for (unsigned i = 0; i < 2; i++) {
			v = qcom_qmi_tlv(m, i ? 0x4b : 0x19, &size);
			x->refused[i] = v && size >= 19 && v[16] ? v[18] : 0;
		}
		break;
	case CellExtraSignal:
		v = qcom_qmi_tlv(m, 0x14, &size);
		if (v && size == 6) {
			x->signal[0][0] = cell_level(v + 2);
			x->signal[0][1] = (int8_t)v[1];
			x->signal[0][2] = cell_level(v + 4);
		}
		v = qcom_qmi_tlv(m, 0x17, &size);
		if (v && size == 4) {
			x->signal[1][0] = cell_level(v);
			x->signal[1][2] = cell_level(v + 2);
		}
		v = qcom_qmi_tlv(m, 0x18, &size);
		x->signal[1][1] = v && size == 2 ? cell_level(v) : 0;
		break;
	default:
		v = qcom_qmi_tlv(m, 0x22, &size);
		x->off = v && size == 2 ? cell_le16(v) : 0;
		v = qcom_qmi_tlv(m, 0x11, &size);
		x->allowed = v && size == 2 ? cell_le16(v) : 0;
		x->use = (uint8_t)cell_number(m, 0x1f);
		break;
	}
}

/* Whose card it is, and the APN with it: LineageOS' apns-conf.xml, the last one AOSP's apns-full-conf.xml. */
enum { CellHomeOther, CellHomeMobile, CellHomeUnicom, CellHomeTelecom, CellHomeBroadnet };
static const struct {char name[9], apn[6];} cell_homes[] IPA_CONST = {{"another", ""}, {"Mobile", "cmnet"}, {"Unicom", "3gnet"}, {"Telecom", "ctnet"},
	{"Broadnet", "cbnet"}};
/* 0x25, TLV 1: {u16 country, u16 network, its name with its length}. */
static inline unsigned
cell_home_read(const QcomQmiMessage *m)
{
	uint32_t size = 0;
	const uint8_t *v = qcom_qmi_tlv(m, 1, &size);
	if (cell_country(m, 1) != 460) {
		return CellHomeOther;
	}
	switch ((uint32_t)v[2] | (uint32_t)v[3] << 8) {
	case 0: case 2: case 4: case 7: case 8: return CellHomeMobile;
	case 1: case 6: case 9: return CellHomeUnicom;
	case 3: case 11: case 12: return CellHomeTelecom;
	case 15: return CellHomeBroadnet;
	default: return CellHomeOther;
	}
}
/* The network refused a dial for its APN: a reason of 3GPP's (type 6), 27 unknown or missing APN, 33 not subscribed. */
static inline bool
cell_apn_refused(uint32_t type, uint32_t reason)
{
	return type == 6 && (reason == 27 || reason == 33);
}

/* The first TLV of the data format that the modem has not taken as asked, 0: none. The two limits may be left out. */
static inline uint8_t
cell_format_other(const QcomQmiMessage *m)
{
	const uint8_t *want = cell_asks[CellFormat].body;
	for (unsigned i = 0; i < 5; i++, want += 7) {
		uint32_t size = 0;
		const uint8_t *v = qcom_qmi_tlv(m, want[0], &size);
		if (v ? size != 4 || memcmp(v, want + 3, 4) : i < 3) {
			return want[0];
		}
	}
	return 0;
}

/* Addresses with the first number in the highest byte. */
struct cell_settings {uint32_t address, gateway, mask, dns1, dns2, mtu;};
static inline struct cell_settings
cell_settings_read(const QcomQmiMessage *m)
{
	return (struct cell_settings){cell_number(m, 0x1e), cell_number(m, 0x20), cell_number(m, 0x21), cell_number(m, 0x15),
		cell_number(m, 0x16), cell_number(m, 0x29)};
}

/* An APN as the sysctl takes it: letters, digits, '.', '-', '_'. */
static inline bool
cell_apn_ok(const char *apn, uint32_t n)
{
	for (uint32_t i = 0; i < n; i++) {
		const char c = apn[i];
		if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '.' || c == '-' || c == '_')) {
			return false;
		}
	}
	return n && n <= CELL_APN_MAX;
}
#endif
