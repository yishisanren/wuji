/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* WujiCamera.c's facts and arithmetic without hardware, so the host tests run the same code: which regulator chip feeds the cameras,
 * what a register value of it means in millivolts, and the voltages of the two cameras with their hard limits. */
#ifndef WUJI_CAMERA_CORE_H
#define WUJI_CAMERA_CORE_H
#include <stdint.h>
#include <stdbool.h>

enum { CamFront, CamRear, CamLenses };
enum { CamNone, CamWL2868C, CamET5907, CamFAN53870, CamChips };

/* The rails of each camera, in the order they come up; they go down the other way round. ldo counts from 0, as the chips' registers do.
 * max_mv: no code above it is ever written, on any chip. code: for each chip, rounded up to its step; 0: this camera has not been
 * measured on that chip and stays off.
 * Front: wuji DT qcom,cam-sensor1: cam_vio ldo_7, cam_vdig ldo_2, cam_vana ldo_3; 1.800, 1.284 and 2.880 V.
 * Rear: qcom,cam-sensor0: cam_vio ldo_7, cam_vdig ldo_1, cam_vana ldo_4, cam_vaf ldo_5; the limits are what this tablet's Android had on
 * them (out/android-facts-4/rear/a-open.txt, out/android-facts-7/rear/b-rear-open.txt). */
enum { CamVio, CamVdig, CamVana, CamVaf, CamRails };
struct cam_rail {
	uint8_t ldo;
	uint16_t max_mv;
	uint8_t code[CamChips];
};
struct cam_lens {
	uint8_t rails;
	struct cam_rail rail[CamRails];
};
static const struct cam_lens cam_lenses[CamLenses] = {
	[CamFront] = {3, {{6, 1810, {0, 0x25, 0x3c, 0x36}}, {1, 1300, {0, 0x63, 0x72, 0xa0}}, {2, 2900, {0, 0xac, 0xa8, 0xbd}}}},
	[CamRear]  = {4, {{6, 1800, {0, 0x25}}, {0, 1184, {0, 0x56}}, {3, 2832, {0, 0xa6}}, {4, 2832, {0, 0xa6}}}},
};
#define CAM_LDOS       7u
#define CAM_LDO_BITS   0x7fu    /* every output in every chip's enable register: bit = ldo; the sixth is no camera's */

/* Lenovo ships one of three chips and tells them apart by an identity register, at two addresses. The devicetree (et5907 at 0x35) does
 * not say which: this tablet's Android found a WL2868C (out/android-facts-4). The same code is another voltage on each of them. */
struct cam_chip {
	uint8_t addr, id_reg, id, enable, volt;    /* volt: the register of ldo 0, the others follow */
	uint16_t low_mv, high_mv;                  /* ldo 0-1 and ldo 2-6: mv + step * (code - zero) */
	uint8_t low_step, low_zero, high_step, high_zero;
	uint8_t master;                            /* in the enable register: without it no output comes up */
};
static const struct cam_chip cam_chips[CamChips] = {
	[CamWL2868C]  = {0x2f, 0x00, 0x82, 0x0e, 0x03, 496, 1504, 8, 0, 8, 0, 0x80},
	[CamET5907]   = {0x35, 0x00, 0x01, 0x03, 0x04, 600, 1200, 6, 0, 10, 0, 0},
	[CamFAN53870] = {0x35, 0x01, 0x01, 0x03, 0x04, 800, 1500, 8, 99, 8, 16, 0},
};

static inline int
cam_mv(unsigned chip, unsigned ldo, uint8_t code)
{
	const struct cam_chip *c = &cam_chips[chip];
	return ldo < 2 ? c->low_mv + c->low_step * ((int)code - c->low_zero) : c->high_mv + c->high_step * ((int)code - c->high_zero);
}

/* got[i]: what chip i's identity register read as at chip i's address, negative when nothing answered. The chip, or CamNone unless
 * exactly one fits. */
static inline unsigned
cam_identify(const int got[CamChips])
{
	unsigned found = CamNone, count = 0;
	for (unsigned i = CamNone + 1; i < CamChips; i++) {
		if (got[i] == cam_chips[i].id) {
			found = i;
			count++;
		}
	}
	return count == 1 ? found : (unsigned)CamNone;
}

/* The outputs that are on and above the limit of a camera on them, as enable bits: either camera's, whichever is asked for. code: all seven voltage
 * registers. */
static inline uint8_t
cam_too_high(unsigned chip, uint8_t enable, const uint8_t code[CAM_LDOS])
{
	uint8_t bad = 0;
	for (unsigned r = 0; r < CamLenses * CamRails; r++) {
		const struct cam_rail *rail = &cam_lenses[r / CamRails].rail[r % CamRails];
		if (rail->max_mv && (enable & (1u << rail->ldo)) && cam_mv(chip, rail->ldo, code[rail->ldo]) > rail->max_mv) {
			bad |= (uint8_t)(1u << rail->ldo);
		}
	}
	return bad;
}
#endif
