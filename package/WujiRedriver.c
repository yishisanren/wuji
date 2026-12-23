/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* WujiRedriver.h. What the registers mean is known from the mainline driver (drivers/usb/typec/mux/nb7vpq904m.c), no line of which is here:
 *   0x00       bit 0 chip on, bits 1-3 what it is: 0 and 1 two lanes of display and USB 3 on either side, 2 four lanes, 5 USB; bits 4-7 channel A-D on
 *   0x01 + 2n  equalizer of channel n, bits 1-3        0x02 + 2n  output compression, bits 1-2
 *   0x09       AUX: 0 as plugged in normally, 1 reversed, 2 nowhere
 *   0x17       version
 *   0x18 + 2n  flat gain, bits 0-1                     0x19 + 2n  loss match, bits 0-1
 * The values are this board's (device tree, redriver@1c): four channels for USB, then four for the display. */
#include <string.h>
#include <sys/errno.h>
#include "WujiRedriver.h"
#include "WujiSe5.h"

enum { Address = 0x1c, Mode = 0x00, Aux = 0x09 };
struct tuning { uint8_t base, shift, mask, usb[4], display[4]; };
static const struct tuning kTuning[4] __attribute__((section("__DATA_CONST,__const"))) = {
	{0x01, 1, 0x0e, {4, 4, 4, 4}, {5, 7, 7, 5}},   /* eq */
	{0x18, 0, 0x03, {3, 1, 1, 3}, {0, 3, 3, 0}},   /* flat-gain */
	{0x02, 1, 0x06, {3, 3, 3, 3}, {3, 3, 3, 3}},   /* output-comp */
	{0x19, 0, 0x03, {1, 3, 3, 1}, {3, 3, 3, 3}},   /* loss-match */
};
enum { LaneSwap = 1 };                             /* lane-channel-swap */

int
wuji_redriver_read(uint8_t r[REDRIVER_REGS])
{
	int error = 0;
	for (uint8_t i = 0; i < REDRIVER_REGS && !error; i++) error = wuji_se5_i2c(Address, &i, 1, &r[i], 1);
	return error;
}

static bool
plain(unsigned reg) { return reg <= Aux || reg >= 0x18; }   /* what is written; the others may count or tell a state */

int
wuji_redriver_known(const uint8_t r[REDRIVER_REGS], const uint8_t *accepted)
{
	if (accepted) {
		bool same = r[0x17] == accepted[0x17];
		for (unsigned i = 0; i < REDRIVER_REGS; i++) same = same && (!plain(i) || r[i] == accepted[i]);
		if (same) return REDRIVER_ACCEPTED;
	}
	if (!r[0x17] || r[0x17] == 0xff || !(r[Mode] & 1) || r[Aux] > 2) return REDRIVER_UNKNOWN;
	for (unsigned n = 0; n < 4; n++) {
		bool usb = true, display = true;
		for (unsigned t = 0; t < 4; t++) {
			const uint8_t is = (r[kTuning[t].base + 2 * n] & kTuning[t].mask) >> kTuning[t].shift;
			usb = usb && is == kTuning[t].usb[n];
			display = display && is == kTuning[t].display[n];
		}
		if (!usb && !display) return REDRIVER_UNKNOWN;
	}
	return REDRIVER_ANDROID;
}

unsigned
wuji_redriver_plan(bool four, bool reversed, uint8_t out[][2])
{
	/* Two lanes: the display has channels C and D as the chip counts sides, A and B on the other one. The board has its lanes crossed. */
	const bool cd = !(reversed ^ LaneSwap);
	unsigned count = 0;
	for (unsigned n = 0; n < 4; n++) {
		const bool display = four || (n >= 2) == cd;
		for (unsigned t = 0; t < 4; t++, count++) {
			out[count][0] = (uint8_t)(kTuning[t].base + 2 * n);
			out[count][1] = (uint8_t)((display ? kTuning[t].display[n] : kTuning[t].usb[n]) << kTuning[t].shift);
		}
	}
	out[count][0] = Mode;
	out[count++][1] = four ? 0xf5 : cd ? 0xf3 : 0xf1;
	out[count][0] = Aux;
	out[count++][1] = reversed;
	return count;
}

static int
store(uint8_t reg, uint8_t value)
{
	const uint8_t bytes[2] = {reg, value};
	return wuji_se5_i2c(Address, bytes, 2, NULL, 0);
}

int
wuji_redriver_back(const uint8_t was[REDRIVER_REGS])
{
	int first = store(Aux, was[Aux]);              /* AUX and the lanes first, then how they were tuned */
	for (unsigned i = 0; i < REDRIVER_REGS; i++) {
		if (!plain(i) || i == Aux) continue;
		const int error = store((uint8_t)i, was[i]);
		if (!first) first = error;
	}
	return first;
}

int
wuji_redriver_display(bool four, bool reversed, const uint8_t *accepted, uint8_t was[REDRIVER_REGS])
{
	uint8_t plan[REDRIVER_PLAN][2];
	int error = wuji_redriver_read(was);
	if (error) return error;
	if (wuji_redriver_known(was, accepted) == REDRIVER_UNKNOWN) return EPERM;
	const unsigned n = wuji_redriver_plan(four, reversed, plan);
	for (unsigned i = 0; i < n && !error; i++) {
		uint8_t is = 0;
		if (i < 16) {                              /* the bits around a tuning value stay */
			const uint8_t mask = kTuning[i % 4].mask;
			plan[i][1] = (uint8_t)((was[plan[i][0]] & ~mask) | plan[i][1]);
		}
		if (!(error = store(plan[i][0], plan[i][1]))) error = wuji_se5_i2c(Address, &plan[i][0], 1, &is, 1);
		if (!error && is != plan[i][1]) error = EIO;
	}
	if (error) (void)wuji_redriver_back(was);
	return error;
}
