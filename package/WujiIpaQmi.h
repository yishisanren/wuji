/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The QMI service 0x31 (IPA) between the modem and us, no hardware here: our INIT_DRIVER, and the answers to what the modem asks of us.
 *
 * Message numbers, TLVs and values are facts read out of Android's dataipa (sm8850) ipa_qmi_service.c and _v01.c and ios-hyper's mpss.c
 * (the same SoC under XNU), none of their text is here. Table and choices: docs/2026-12-23-cellular-ipa-plan.md, 1.1 and 1.2, of the
 * port's workspace. */
#ifndef WUJI_IPA_QMI_H
#define WUJI_IPA_QMI_H
#include "QcomQrtr.h"
#include "WujiIpaCore.h"

#define IPA_QMI_SERVICE   0x31u
#define IPA_QMI_OURS      0x101u        /* version 1 | instance 1 << 8 */
#define IPA_QMI_MODEMS    0x201u
enum { IpaRegister = 0x20, IpaInitDriver = 0x21, IpaInitComplete = 0x22, IpaInstallRules = 0x23, IpaRulesInstalled = 0x24,
	IpaConfig = 0x27, IpaDriverUp = 0x35 };

#define IPA_SMEM_ITEM       497u        /* made by the modem; ios-hyper: made by us, the modem asserts */
#define IPA_SMEM_ITEM_BYTES 0x19000u    /* DT qcom,ipa-q6-smem-size */
#define IPA_SMEM_STATS      0x800u      /* of it, for statistics */

#define IPA_INIT_BYTES    189u          /* 11 fewer without the item */
#define IPA_RESULT_BYTES  14u
#define IPA_RULES         64u           /* the most in a request */
#define IPA_RULE_BYTES    173u
#define IPA_RULE_ID       168u
#define IPA_ANSWER_BYTES  (IPA_RESULT_BYTES + 4u + 4u * IPA_RULES)
#define IPA_NOT_SUPPORTED 94u

/* TLVs of 32-bit numbers: the first is `type`, a pair when `second` is there. In Android's order. */
struct ipa_init_tlv {
	uint8_t type;
	bool pair, in_memory;                   /* the first, and of "both" the second too, is an offset in the IPA's memory */
	bool both;
	uint32_t first, second;
};
static const struct ipa_init_tlv ipa_init_tlvs[] IPA_CONST = {
	{0x10, 0, 0, 0, 3, 0},                                          /* the platform: a phone's */
	{0x11, 1, 1, 1, MemHeaders, MemHeaders + 0x23f},                /* first and last byte */
	{0x12, 1, 1, 0, MemRoute4, 10}, {0x13, 1, 1, 0, MemRoute6, 10}, /* and the last route of the modem's */
	{0x14, 0, 1, 0, MemFilter4, 0}, {0x15, 0, 1, 0, MemFilter6, 0},
	{0x16, 1, 1, 0, 0x2e78, 0xd48},                                 /* the modem's own */
	{0x17, 0, 0, 0, 24, 0},                                         /* our endpoint for its control messages: channel 1's */
	{0x19, 1, 1, 1, MemContexts, MemContexts + 0xb1f},
	{0x1b, 1, 1, 0, MemRoute4Hash, 10}, {0x1c, 1, 1, 0, MemRoute6Hash, 10},
	{0x1d, 0, 1, 0, MemFilter4Hash, 0}, {0x1e, 0, 1, 0, MemFilter6Hash, 0},
	{0x1f, 0, 1, 0, 0x19e8, 0}, {0x20, 0, 0, 0, 0x60, 0},           /* quota statistics */
	{0x21, 0, 1, 0, 0x2e50, 0}, {0x22, 0, 0, 0, 0x20, 0},           /* drop statistics */
};

static inline uint8_t *
ipa_put32(uint8_t *at, uint32_t v)
{
	for (unsigned b = 0; b < 4; b++) {
		*at++ = (uint8_t)(v >> 8 * b);
	}
	return at;
}

static inline uint8_t *
ipa_put_tlv(uint8_t *at, uint8_t type, uint8_t size)
{
	*at++ = type;
	*at++ = size;
	*at++ = 0;
	return at;
}

static inline void
ipa_put_header(uint8_t *out, uint8_t type, uint16_t transaction, uint16_t message, uint32_t length)
{
	const uint8_t h[QCOM_QMI_HEADER] = {type, (uint8_t)transaction, (uint8_t)(transaction >> 8), (uint8_t)message,
		(uint8_t)(message >> 8), (uint8_t)length, (uint8_t)(length >> 8)};
	memcpy(out, h, sizeof(h));
}

/* off: where the IPA's memory begins; item: the physical address of the SMEM item, 0: there is none, and TLV 0x25 is left out (ios-hyper
 * never sends it). So is TLV 0x18 (the microcontroller runs already): this is the first start. Returns the length. */
static inline uint32_t
ipa_init_driver(uint8_t out[IPA_INIT_BYTES], uint16_t transaction, uint32_t off, uint32_t item)
{
	uint8_t *at = out + QCOM_QMI_HEADER;
	for (unsigned i = 0; i < IPA_COUNT(ipa_init_tlvs); i++) {
		const struct ipa_init_tlv *t = &ipa_init_tlvs[i];
		at = ipa_put_tlv(at, t->type, t->pair ? 8 : 4);
		at = ipa_put32(at, t->first + (t->in_memory ? off : 0));
		if (t->pair) {
			at = ipa_put32(at, t->second + (t->both ? off : 0));
		}
	}
	at = ipa_put_tlv(at, 0x23, 10);         /* filter statistics, the modem's 64 to 254; Android counts these without off */
	at = ipa_put32(at, 0x1e50);
	at = ipa_put32(at, 191 * 16);
	*at++ = 64;
	*at++ = 254;
	at = ipa_put_tlv(at, 0x24, 8);
	at = ipa_put32(at, 0);
	at = ipa_put32(at, IPA_SMEM_ITEM_BYTES);
	if (item) {
		at = ipa_put_tlv(at, 0x25, 8);
		at = ipa_put32(at, item);
		at = ipa_put32(at, IPA_SMEM_STATS);
	}
	const uint32_t whole = (uint32_t)(at - out);
	ipa_put_header(out, QCOM_QMI_REQUEST, transaction, IpaInitDriver, whole - QCOM_QMI_HEADER);
	return whole;
}

/* A message of nothing but a result: error 0 is success. */
static inline void
ipa_result(uint8_t out[IPA_RESULT_BYTES], uint8_t type, uint16_t transaction, uint16_t message, uint8_t error)
{
	const uint8_t tlv[7] = {2, 4, 0, error != 0, 0, error, 0};
	ipa_put_header(out, type, transaction, message, sizeof(tlv));
	memcpy(out + QCOM_QMI_HEADER, tlv, sizeof(tlv));
}

/* The answer to a request of the modem's; returns its length. *rules: how many filter rules it brought; they are not installed, there is
 * no way for data yet, but the modem wants their numbers back. A list of another shape gets the bare success (ios-hyper). */
static inline uint32_t
ipa_answer(const QcomQmiMessage *m, uint8_t out[IPA_ANSWER_BYTES], unsigned *rules)
{
	const bool known = m->message == IpaRegister || m->message == IpaDriverUp || m->message == IpaInstallRules ||
	    m->message == IpaRulesInstalled || m->message == IpaConfig;
	uint32_t size = 0;
	const uint8_t *list = m->message == IpaInstallRules ? qcom_qmi_tlv(m, 0x15, &size) : NULL;

	*rules = 0;
	ipa_result(out, QCOM_QMI_RESPONSE, m->transaction, m->message, known ? 0 : IPA_NOT_SUPPORTED);
	if (!list || !size || list[0] > IPA_RULES || size != 1 + list[0] * IPA_RULE_BYTES) {
		return IPA_RESULT_BYTES;
	}
	const uint32_t n = 1 + 4u * list[0], whole = IPA_RESULT_BYTES - QCOM_QMI_HEADER + 3 + n;
	uint8_t *at = out + IPA_RESULT_BYTES;
	*at++ = 0x11;
	*at++ = (uint8_t)n;
	*at++ = (uint8_t)(n >> 8);
	*at++ = list[0];
	for (unsigned i = 0; i < list[0]; i++) {
		memcpy(at, list + 1 + i * IPA_RULE_BYTES + IPA_RULE_ID, 4);
		at += 4;
	}
	out[5] = (uint8_t)whole;
	out[6] = (uint8_t)(whole >> 8);
	*rules = list[0];
	return QCOM_QMI_HEADER + whole;
}
#endif
