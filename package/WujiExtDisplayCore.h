// SPDX-License-Identifier: BSD-2-Clause-Patent
// The second display (WujiExtDisplay.cpp) without the kernel: its two modes and their EDID, who may plug it and when, and a frame's way
// into its own memory. work/t114/host tests this file as it is.
#ifndef WUJI_EXT_DISPLAY_CORE_H
#define WUJI_EXT_DISPLAY_CORE_H
#include <stdint.h>
#include <string.h>
#include <sys/errno.h>

enum { EXT_OFF, EXT_1080P, EXT_1440P };          // what kern.wuji_extdisp takes, and the state
enum { EXT_OPEN, EXT_WINDOWSERVER };             // why no display is plugged any more in this boot

struct ext_mode {
	uint16_t w, hfront, hsync, hback, h, vfront, vsync, vback;
	uint32_t clock;                              // Hz
	uint8_t cmw, cmh, sync;                      // sync: EDID detailed timing byte 17
	uint16_t product;
	char name[14];
};
static const struct ext_mode ext_modes[] = {
	{ 1920, 88, 44, 148, 1080, 4, 5, 36, 148500000, 53, 30, 0x1e, 0x1080, "WUJI TEST FHD" },   // CTA-861, +h +v
	{ 2560, 48, 32, 80, 1440, 3, 5, 33, 241500000, 60, 34, 0x1a, 0x1440, "WUJI TEST QHD" },    // CVT reduced blanking, +v -h
};
static inline const struct ext_mode *ext_mode(uint32_t state) { return state == EXT_1440P ? &ext_modes[1] : &ext_modes[0]; }
static inline uint32_t ext_htotal(const struct ext_mode *m) { return m->w + m->hfront + m->hsync + m->hback; }
static inline uint32_t ext_vtotal(const struct ext_mode *m) { return m->h + m->vfront + m->vsync + m->vback; }
static inline uint64_t ext_period_ns(const struct ext_mode *m) { return (uint64_t)ext_htotal(m) * ext_vtotal(m) * 1000000000ull / m->clock; }
static inline uint32_t ext_hz_16_16(const struct ext_mode *m) { return (uint32_t)(((uint64_t)m->clock << 16) / (ext_htotal(m) * ext_vtotal(m))); }

enum { EXT_VENDOR = 23 << 10 | 21 << 5 | 10 };   // "WUJ"

static inline void ext_edid(const struct ext_mode *m, uint8_t e[128])
{
	static const uint8_t srgb[10] = { 0xee, 0x91, 0xa3, 0x54, 0x4c, 0x99, 0x26, 0x0f, 0x50, 0x54 };
	const uint32_t hb = m->hfront + m->hsync + m->hback, vb = m->vfront + m->vsync + m->vback, mw = m->cmw * 10u, mh = m->cmh * 10u;
	memset(e, 0, 128);
	memset(e + 1, 0xff, 6);
	e[8] = EXT_VENDOR >> 8; e[9] = EXT_VENDOR & 0xff;
	e[10] = (uint8_t)m->product; e[11] = (uint8_t)(m->product >> 8);
	e[16] = 1; e[17] = 2026 - 1990; e[18] = 1; e[19] = 4;
	e[20] = 0xa5;                                // digital, 8 bits a color, DisplayPort
	e[21] = m->cmw; e[22] = m->cmh; e[23] = 120;
	e[24] = 0x06;                                // RGB 4:4:4, sRGB, the first timing is the native one
	memcpy(e + 25, srgb, sizeof srgb);
	memset(e + 38, 1, 16);                       // no standard timings
	uint8_t *d = e + 54;
	d[0] = (uint8_t)(m->clock / 10000); d[1] = (uint8_t)(m->clock / 10000 >> 8);
	d[2] = (uint8_t)m->w; d[3] = (uint8_t)hb; d[4] = (uint8_t)((m->w >> 8) << 4 | hb >> 8);
	d[5] = (uint8_t)m->h; d[6] = (uint8_t)vb; d[7] = (uint8_t)((m->h >> 8) << 4 | vb >> 8);
	d[8] = (uint8_t)m->hfront; d[9] = (uint8_t)m->hsync; d[10] = (uint8_t)(m->vfront << 4 | m->vsync);
	d[12] = (uint8_t)mw; d[13] = (uint8_t)mh; d[14] = (uint8_t)((mw >> 8) << 4 | mh >> 8);
	d[17] = m->sync;
	e[75] = 0xfc;                                // the name: 13 characters
	memcpy(e + 77, m->name, 13);
	e[93] = e[111] = 0x10;                       // two empty descriptors
	uint8_t sum = 0;
	for (unsigned i = 0; i < 127; i++) sum = (uint8_t)(sum + e[i]);
	e[127] = (uint8_t)-sum;
}

// Who asks and what is so. One lock of the caller's around every function. The workloop does what `want` says (ext_next, ext_did); a
// writer holds a ticket (`asked`) until `done` reaches it.
struct ext_ctl { uint32_t want, now, asked, done, why; int status, gone; };

static inline int ext_ask(struct ext_ctl *c, uint32_t to)
{
	if (to > EXT_1440P) return EINVAL;
	if (c->gone) return ENXIO;
	if (to && c->why) return EPERM;
	if (c->asked != c->done || (to && c->now && to != c->now)) return EBUSY;   // from one mode to the other only through 0
	c->want = to;
	c->status = 0;
	c->asked++;
	return 0;
}
// The writer waits no longer. What it asked for must not happen behind its back later: 0 stays wanted, a plug does not.
static inline void ext_give_up(struct ext_ctl *c) { if (c->asked != c->done) c->want = EXT_OFF; }
// WindowServer is gone: no display from here on. True when the workloop has something to take away.
static inline bool ext_lock_out(struct ext_ctl *c, uint32_t why)
{
	if (c->gone || !(c->now || c->want)) return false;
	c->why = why;
	c->want = EXT_OFF;
	if (c->asked != c->done) c->status = EPERM;
	return true;
}
// The workloop: true with the state to bring about, false when all is as wanted (and every ticket is done).
static inline bool ext_next(struct ext_ctl *c, uint32_t *to)
{
	*to = c->want;
	if (c->want != c->now) return true;
	c->done = c->asked;
	return false;
}
static inline void ext_did(struct ext_ctl *c, uint32_t to, int error)
{
	c->now = error ? (uint32_t)EXT_OFF : to;
	if (!error) return;
	c->want = EXT_OFF;
	c->status = error;
}
static inline void ext_gone(struct ext_ctl *c)
{
	if (c->asked != c->done) c->status = ENXIO;
	c->done = c->asked;
	c->want = c->now = EXT_OFF;
	c->gone = 1;
}

// One frame: a w x h piece of the source at (sx, sy) shown at (dx, dy), black around it; w 0 is a black screen. half: the source is
// RGBA half float and this its table (one byte per positive bit pattern), else BGRA.
struct ext_frame {
	const uint8_t *src, *half;
	uint64_t stride;
	uint32_t width, height, sx, sy, dx, dy, w, h;
};
static inline uint32_t ext_half(const uint8_t *table, uint64_t bits) { return bits & 0x8000 ? 0 : table[bits & 0x7fff]; }
static inline void ext_row(const struct ext_frame *f, uint32_t y, uint32_t *out)
{
	const uint32_t black = 0xff000000u;
	const bool in = f->w && y >= f->dy && y - f->dy < f->h;
	const uint32_t from = in ? f->dx : f->width, to = in ? f->dx + f->w : f->width;
	for (uint32_t x = 0; x < from; x++) out[x] = black;
	if (in) {
		const uint8_t *row = f->src + f->stride * (f->sy + (y - f->dy));
		if (!f->half) memcpy(out + from, row + (uint64_t)f->sx * 4, (size_t)f->w * 4);
		else for (uint32_t x = 0; x < f->w; x++) {
			uint64_t p;
			memcpy(&p, row + ((uint64_t)f->sx + x) * 8, 8);
			out[from + x] = black | ext_half(f->half, p) << 16 | ext_half(f->half, p >> 16) << 8 | ext_half(f->half, p >> 32);
		}
	}
	for (uint32_t x = to; x < f->width; x++) out[x] = black;
}
// Whether the row on show is this one already. Only a BGRA piece as wide as the screen is compared where it lies.
static inline bool ext_row_shown(const struct ext_frame *f, uint32_t y, const uint32_t *front, uint32_t *scratch)
{
	const uint32_t *now = front + (uint64_t)y * f->width;
	if (f->w == f->width && !f->half && y >= f->dy && y - f->dy < f->h)
		return !memcmp(f->src + f->stride * (f->sy + (y - f->dy)) + (uint64_t)f->sx * 4, now, (size_t)f->width * 4);
	ext_row(f, y, scratch);
	return !memcmp(scratch, now, (size_t)f->width * 4);
}
// The frame into `back`, unless `front` (nullptr: nothing on show) is the same picture: then false and `back` is no longer of use.
// digest: 64 bits over what `back` holds, from which no picture can be had again. Widths are even.
static inline bool ext_compose(const struct ext_frame *f, uint32_t *back, const uint32_t *front, uint64_t *digest)
{
	uint32_t y = 0;
	if (front) while (y < f->height && ext_row_shown(f, y, front, back)) y++;
	if (front && y == f->height) return false;
	uint64_t h = 0xcbf29ce484222325ull;
	for (y = 0; y < f->height; y++) {
		uint32_t *row = back + (uint64_t)y * f->width;
		ext_row(f, y, row);
		for (uint32_t x = 0; x + 2 <= f->width; x += 2) {
			h = (h ^ (row[x] | (uint64_t)row[x + 1] << 32)) * 0x9e3779b97f4a7c15ull;
			h ^= h >> 32;
		}
	}
	*digest = h;
	return true;
}
#endif
