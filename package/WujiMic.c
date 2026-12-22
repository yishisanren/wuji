/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji's built-in microphones: digital (PDM) ones on the SoC's low power audio pins, clocked by the VA macro, decimated by the TX macro
 * (or by the VA macro itself, the spare way), taken to memory by a capture graph of the audio DSP. No codec, no SoundWire.
 *
 * Boot-arg wuji-mic=1; without it wuji_mic_init says 0 and nothing else here runs. The recording is a list of steps, up and then down
 * again, that WujiAudio.cpp's thread moves on by one command at a time and never waits for: the speaker's queue is 40 ms long. Every
 * failure turns the list round at the step it happened in, stops the recording only, and takes the same way down as a normal stop.
 *
 * kern.wuji_mic, write-only, root only; each value logs its result and returns it as an errno:
 *   1       the DSP's votes and clocks only, then back
 *   2       also the pins and macros, read back, then back
 *   16..21  records for 2 s and logs figures, never samples: 16 + microphone 0 or 1 (Android uses no other), + 4 through the VA macro's
 *           decimator and interface instead of TX3
 *   32..37  the same choice for the recordings of macOS from now on (and for 2); touches nothing
 *           Both take + 0x100, a media format converter first in the stream's graph, + 0x200, the stream started, then given its buffers, before the device.
 *           16..21 also + 0x400, buffers of 80 ms (40 with both), + 0x800, both microphones as two channels.
 *
 * Sources: docs/2026-12-22-mic-plan.md of the port's workspace; UniXNU-sheng package/AudioProbe.cpp (graphs, clocks, startInput,
 * syncCapture, captured); Linux lpass-va-macro.c, lpass-tx-macro.c, pinctrl-lpass-lpi.c; Android's wuji.dts, and the registers of this
 * tablet while Android recorded (logs/mic-android).
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/kalloc.h>
#include <pexpert/pexpert.h>
#include "WujiLog.h"
#include "WujiMic.h"
#include "Sm8850Platform/Sm8850Rpmh.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);

#define MIC_STR(id, text) static const char id[] __attribute__((section("__DATA_CONST,__const"))) = text
MIC_STR(kBootArg, "wuji-mic");
MIC_STR(kOidName, "wuji_mic");
MIC_STR(kOidFmt, "I");
MIC_STR(kEmpty, "");
MIC_STR(kAvdd, "L10B_E0");               /* DT dmic-avdd-supply, 1.8 V */
MIC_STR(kDvdd, "L11B_E0");               /* DT dmic-dvdd-supply, 1.2 V */
MIC_STR(kTx3, "TX3");
MIC_STR(kVa, "VA");
MIC_STR(kTest, "test");
MIC_STR(kRecording, "recording");

#define COUNT(a)        (sizeof(a) / sizeof((a)[0]))
#define MIC_VA_PA       0x7660000ull
#define MIC_TX_PA       0x6ae0000ull
#define MIC_LPI_PA      0x7766000ull     /* the LPASS pins from gpio6 on, 0x1000 each */
#define MIC_PORT        0x2001u          /* WujiAudio.cpp kPort */
#define MIC_TOKEN       0x80000000u      /* in the token of everything sent here; the speaker's tokens stay below it */
#define MIC_OFFSET      0x8000u          /* our half of the DSP's buffer */
#define MIC_PERIOD      SHENG_AUDIO_PERIOD_FRAMES
#define MIC_BYTES       (MIC_PERIOD * 2) /* 10 ms, mono, 16 bits */
/* 80 ms asked ahead: the thread is away for about 44 ms while the amplifiers unmute. Two sets of buffers, used in turn from one
 * recording to the next: a buffer that comes back late from the last one is not one of this one's. */
#define MIC_READS       8u
#define MIC_BIG_BYTES   7680u            /* a test's buffers of 80 ms, two in a set: what the OPPO port records with */
#define MIC_BIG_READS   2u
#define MIC_ANSWER_MS   2000u            /* an unanswered command; MIC_LOST of them in a boot end it for that boot */
#define MIC_LOST        3u
#define MIC_DRAIN_MS    100u
#define MIC_UNMUTE_MS   40u              /* Linux TX_MACRO_DMIC_UNMUTE_DELAY_MS */
#define MIC_HPF_MS      300u             /* Linux TX_MACRO_DMIC_HPF_DELAY_MS */
#define MIC_SETTLE_MS   100u             /* after that, before a test counts samples */
#define MIC_TEST_BLOCKS 200u
#define MIC_DRIFT       (3 * (int64_t)MIC_PERIOD)
_Static_assert(MIC_OFFSET + 2 * MIC_READS * MIC_BYTES <= 0x10000 && MIC_OFFSET + 2 * MIC_BIG_READS * MIC_BIG_BYTES <= 0x10000,
    "our half of the DSP's buffer");

enum { PickMic = 1, PickVa = 4, PickMfc = 0x100, PickLast = 0x200, PickBig = 0x400, PickTwo = 0x800 };
enum { PickAlways = PickMic | PickVa | PickMfc | PickLast, PickTest = PickAlways | PickBig | PickTwo };
enum { TestVotes = 1, TestRegs = 2, TestRecord = 16, Pick = 32 };

/* The steps in order. The ones that send a command are needed or not; a failure at or before StRun goes on at StStopStream. */
enum {
	StIdle, StMacro, StDcodec, StClkTx, StClkVa, StClkRxTx, StRegs, StOpenDev, StCfgDev, StOpenStream, StCfgStream, StPrepDev,
	StPrepStream, StStartDev, StStartStream, StRun,
	StStopStream, StStopDev, StDrain, StRegsOff, StCloseStream, StCloseDev, StUnclkRxTx, StUnclkVa, StUnclkTx, StUnDcodec, StUnMacro,
	StEnd
};
/* What the DSP holds for us. Set when the command is sent, cleared when it says no: unanswered counts as held. */
enum { HasMacro = 1, HasDcodec = 2, HasClk = 4 /* << 0..2 */, HasDev = 32, HasStream = 64, HasGraph = 128 };

static const uint32_t kClk[3] = {WAR_CLK_TX_CORE_MCLK, WAR_CLK_VA_CORE_MCLK, WAR_CLK_RX_TX_CORE_MCLK};
static const struct {uint32_t hz, attribute;} kRate[3] = {{19200000, 1}, {9600000, 1}, {19200000, 0}};   /* sheng micPrm, in its order */

struct mic_reg {vm_offset_t window; uint32_t offset, was, mask, value;};

struct mic {
	WujiMicLink link;
	uint32_t attached;
	vm_offset_t va, tx, lpi;
	int power;                      /* wuji_mic_prepare: -1 not tried, else its errno */
	uint32_t ask, pick;             /* kern.wuji_mic: the test asked for; the choice for macOS's recordings */
	int result;                     /* of that test, -1 not yet */
	/* The audio thread's only, from here on. */
	unsigned step, test, how;       /* test: 0 a recording for the plug-in */
	int error;
	bool locked, failed, leak;      /* leak: the DSP did not let go of something on the way down */
	uint32_t failed_gen, gen;
	uint32_t held, lost, refused;   /* held: what the DSP may have given us; lost: unanswered commands this boot */
	bool trying, sent, answered;    /* the step's command: tried, sent, answered */
	uint32_t token, serial, status, attempt;
	uint64_t since;
	uint32_t said[5], took[3];      /* the votes' and clocks' answers; which kRate each clock took, from 1 */
	struct mic_reg reg[48];
	unsigned regs, wrong;
	uint64_t regs_at, hpf_at, data_at;
	bool running, unmuted, settled, done;
	uint32_t round, next, out;      /* buffers: which set, asked so far, a bit for each one the DSP has */
	uint32_t slot_token[2 * MIC_READS];     /* the READ each one went out with */
	uint32_t bytes, reads;          /* of a buffer; buffers in a set */
	uint32_t read_refused;
	uint64_t pos;                   /* the frame of the timeline the next sample goes to */
	int64_t base;
	uint32_t returned, off, resyncs, shorts, bad, stale;
	uint32_t blocks, samples, nonzero;
	uint64_t sum;
	int32_t low, high;
};
static struct mic *mic;
LCK_GRP_DECLARE(mic_grp, "wuji_mic");
LCK_MTX_DECLARE(mic_power_lock, &mic_grp);
LCK_MTX_DECLARE(mic_test_lock, &mic_grp);

static uint64_t
now_ms(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000;
}

/* ---- registers: only between the clocks' grant and their release, a read without a clock hangs the bus ---- */

#ifdef WUJI_MIC_HOST_TEST
uint32_t rd32(vm_offset_t window, uint32_t offset);
void wr32(vm_offset_t window, uint32_t offset, uint32_t value);
#else
static uint32_t
rd32(vm_offset_t window, uint32_t offset)
{
	return *(volatile uint32_t *)(window + offset);
}

static void
wr32(vm_offset_t window, uint32_t offset, uint32_t value)
{
	*(volatile uint32_t *)(window + offset) = value;
	__asm__ volatile ("dsb sy" ::: "memory");
}
#endif

/* The bits of mask become value; what the register held before its first change is kept for regs_off. */
static void
set(struct mic *m, vm_offset_t window, uint32_t offset, uint32_t mask, uint32_t value)
{
	const uint32_t was = rd32(window, offset);
	unsigned i = 0;

	while (i < m->regs && (m->reg[i].window != window || m->reg[i].offset != offset)) {
		i++;
	}
	if (i == m->regs) {
		if (i == COUNT(m->reg)) {
			return;
		}
		m->reg[m->regs++] = (struct mic_reg){window, offset, was, 0, 0};
	}
	m->reg[i].mask |= mask;
	m->reg[i].value = (m->reg[i].value & ~mask) | value;
	wr32(window, offset, (was & ~mask) | value);
}

static vm_offset_t
decimator(const struct mic *m)
{
	return m->how & PickVa ? m->va : m->tx;
}

/* The same bits in each decimator in use. */
static void
set_dec(struct mic *m, uint32_t offset, uint32_t mask, uint32_t value)
{
	set(m, decimator(m), offset, mask, value);
	if (m->how & PickTwo) {
		set(m, decimator(m), offset + 0x80, mask, value);
	}
}

/* What Android has in both decimators of the TX macro while they record, and we did not find there (logs/mic-android/regs.txt): 0x800 is 0x51
 * when idle; 0x810 to 0x828 are DT adapt-tuning-reg-values. */
static const struct {uint16_t offset; uint8_t value;} kTune[] __attribute__((section("__DATA_CONST,__const"))) = {
	{0x430, 0x03}, {0x800, 0x41}, {0x810, 0x4c}, {0x814, 0x1d}, {0x818, 0x7c}, {0x81c, 0x3c}, {0x820, 0x67}, {0x824, 0x16}, {0x828, 0x03}, {0x834, 0x59},
	{0x838, 0x06},
};

/*
 * Bits: Linux pinctrl-lpass-lpi.h; lpass-va-macro.c lines 24-120; lpass-tx-macro.c lines 20-110. Both macros' decimator 0 has the same
 * registers at the same offsets.
 */
static void
regs_on(struct mic *m)
{
	const uint32_t clock = 0, data = 0x1000;        /* gpio6 and gpio7; both microphones share them, one on each clock edge */
	const vm_offset_t dec = decimator(m);

	m->regs = m->wrong = 0;
	/* Pin +4: bit 1 the output level. Pin +0: 1:0 pull (0 none), 5:2 function 1, 8:6 drive (mA / 2 - 1: 3 is 8 mA), 9 output. */
	set(m, m->lpi, clock + 4, 1u << 1, 1u << 1);
	set(m, m->lpi, clock, 0x3ff, 1u << 9 | 3u << 6 | 1u << 2);
	set(m, m->lpi, data, 0x3ff, 3u << 6 | 1u << 2);
	/* VA macro, DT qcom,fs-gen-sequence. 0x0 bit 0: master clock on. 0x4 bit 0: frame counter on, bit 1: clear it. 0x80 bit 1: its
	 * frame sync to the other macros. */
	set(m, m->va, 0x0, 1, 1);
	set(m, m->va, 0x4, 3, 3);
	set(m, m->va, 0x4, 3, 1);
	set(m, m->va, 0x80, 2, 2);
	if (!(m->how & PickVa)) {
		/* TX macro. 0x0 bit 0: master clock on. 0x4 bit 0: frame counter on. (0x90, Linux's clock rate select, takes no write here.) */
		set(m, m->tx, 0x0, 1, 1);
		set(m, m->tx, 0x4, 1, 1);
	}
	/* VA macro. 0x94 bit 7: all digital microphones in reset. 0x84 (0x88 is the same for microphones 2 and 3): 3:1 divider (0 /2, 1 /3,
	 * 2 /4, 3 /6, 4 /8, 5 /16), bit 0 clock on; 19.2 MHz / 4 is DT qcom,tx-dmic-clk-div-factor. */
	set(m, m->va, 0x94, 1u << 7, 0);
	set(m, m->va, 0x84, 7u << 1, 2u << 1);
	set(m, m->va, 0x84, 1, 1);
	/* Decimator 0. 0x100: 7:4 the digital microphone from 1 (0 none), 3:0 the SoundWire one. 0x104 bit 0: 0 digital, 1 SoundWire.
	 * 0x404: 6:5 high-pass (0 4 Hz, 1 75 Hz, 2 150 Hz), 2:1 mode (0 normal), bit 0 phase, bit 7 in Linux a digital input. Android records from
	 * these microphones with 0 in all of it, so bit 7 stays clear; 150 Hz only to begin with, as both do: run() takes it back.
	 * 0x400: 3:0 rate (4 is 48 kHz), bit 4 mute, bit 5 clock on. */
	set(m, dec, 0x100, 0xf0, ((m->how & PickMic) + 1) << 4);
	set(m, dec, 0x104, 1, 0);
	if (m->how & PickTwo) {         /* the second one: the other microphone */
		set(m, dec, 0x108, 0xf0, (((m->how & PickMic) ^ 1) + 1) << 4);
		set(m, dec, 0x10c, 1, 0);
	}
	if (dec == m->tx) {
		set(m, dec, 0x42c, 0x3f, 0x0a);
		for (unsigned i = 0; i < COUNT(kTune); i++) {
			set_dec(m, kTune[i].offset, 0xff, kTune[i].value);
		}
	}
	set_dec(m, 0x404, 0xff, 2u << 5);
	set_dec(m, 0x400, 0x1f, 1u << 4 | 4);
	set_dec(m, 0x400, 1u << 5, 1u << 5);
	for (unsigned i = 0; i < m->regs; i++) {
		const struct mic_reg *r = &m->reg[i];
		const uint32_t v = rd32(r->window, r->offset);
		const bool ok = (v & r->mask) == r->value;
		m->wrong += !ok;
		if (m->test == TestRegs || !ok) {
			WUJI_LOG("audio: mic register %#llx: %#x -> %#x, wanted %#x of %#x\n", (r->window == m->va ? MIC_VA_PA :
			    r->window == m->tx ? MIC_TX_PA : MIC_LPI_PA) + r->offset, r->was, v, r->value, r->mask);
		}
	}
	if (m->test == TestRegs && dec == m->tx) {      /* not written; Android had 0x1b 0 1 0x3c 0x20 0xa 3 */
		WUJI_LOG("audio: mic TX 0x408 %#x 0x40c %#x 0x418 %#x 0x41c %#x 0x420 %#x 0x42c %#x 0x430 %#x\n", rd32(dec, 0x408), rd32(dec, 0x40c),
		    rd32(dec, 0x418), rd32(dec, 0x41c), rd32(dec, 0x420), rd32(dec, 0x42c), rd32(dec, 0x430));
	}
}

/* Mute, then everything back as it was, last change first: decimator, microphone clock, macro clocks, pins. */
static void
regs_off(struct mic *m)
{
	if (m->regs) {
		set_dec(m, 0x400, 1u << 4, 1u << 4);
	}
	while (m->regs) {
		const struct mic_reg *r = &m->reg[--m->regs];
		wr32(r->window, r->offset, r->was);
	}
}

/* ---- the samples ---- */

static void
run_begin(struct mic *m, uint64_t now)
{
	m->running = true;
	m->bytes = m->how & PickBig ? MIC_BIG_BYTES : MIC_BYTES;
	m->reads = m->how & PickBig ? MIC_BIG_READS : MIC_READS;
	m->unmuted = m->settled = m->done = false;
	m->hpf_at = 0;
	m->round++;
	m->next = m->out = m->read_refused = 0;
	m->returned = m->off = m->resyncs = m->shorts = m->bad = 0;
	m->blocks = m->samples = m->nonzero = 0;
	m->sum = 0;
	m->low = INT16_MAX;
	m->high = INT16_MIN;
	m->base = 0;
	m->data_at = now;
	if (!m->test) {
		memset(m->link.ring, 0, SHENG_AUDIO_RING_FRAMES * sizeof(int16_t));
		m->pos = wuji_audio_frames();
		m->link.ctl->in_frames = 0;
		m->link.ctl->in_late = 0;
		__atomic_store_n(&m->link.ctl->in_written, m->pos, __ATOMIC_RELEASE);
		__atomic_or_fetch(&m->link.ctl->state, ShengAudioInputRunning, __ATOMIC_ACQ_REL);
	}
}

static void
run_end(struct mic *m)
{
	if (m->running && !m->test) {
		__atomic_and_fetch(&m->link.ctl->state, ~(uint32_t)ShengAudioInputRunning, __ATOMIC_ACQ_REL);
	}
	m->running = false;
}

static void
put(struct mic *m, uint64_t at, int16_t v)
{
	m->link.ring[at % SHENG_AUDIO_RING_FRAMES] = v;
}

/*
 * sheng syncCapture: how far the position is behind now settles once a recording, after 2 * MIC_READS returns; the position follows when
 * that changes by 3 periods. wuji: only when it stays so for MIC_READS returns, as buffers that waited for a busy thread come in a
 * bunch; the frames jumped over are silenced; and the first block ends now, so that the DSP's start does not stay in the delay.
 */
static void
sync_capture(struct mic *m, uint32_t count)
{
	const int64_t gap = (int64_t)(wuji_audio_frames() - m->pos), drift = gap - m->base;

	if (m->returned == 0 && gap > count) {
		m->pos += (uint64_t)gap - count;
	} else if (m->returned == 2 * MIC_READS) {
		m->base = gap;
	} else if (m->returned > 2 * MIC_READS) {
		m->off = drift > MIC_DRIFT || drift < -MIC_DRIFT ? m->off + 1 : 0;
		if (m->off == MIC_READS) {
			for (int64_t i = 0; i < drift && i < SHENG_AUDIO_RING_FRAMES; i++) {
				put(m, m->pos + (uint64_t)i, 0);
			}
			m->pos += (uint64_t)drift;
			m->off = 0;
			m->resyncs++;
			native_audio_sync[3] = native_audio_sync[3] + 1;
		}
	}
	m->returned++;
}

/* A buffer is back (sheng captured): only what the DSP says it filled is taken. */
static void
captured(struct mic *m, const WarAnswer *a)
{
	const uint32_t at = (uint32_t)a->address - (uint32_t)(m->link.dsp + MIC_OFFSET), slot = at / m->bytes;
	const uint64_t now = now_ms();
	uint32_t count = 0;

	if (at % m->bytes || slot >= 2 * m->reads || !(m->out & 1u << slot) ||
	    ((a->token & MIC_TOKEN) && a->token != m->slot_token[slot])) {      /* (a DSP that gives no token back: the two sets only) */
		m->stale++;
		return;
	}
	m->out &= ~(1u << slot);
	if (!m->running) {
		return;
	}
	if (!a->status && !(a->offset & 1) && a->offset < m->bytes) {
		count = MIN(a->data_bytes, m->bytes - a->offset) / 2;
	}
	if (count < m->bytes / 2) {
		m->shorts++;
		native_audio_sync[3] = native_audio_sync[3] + (1 << 16);
	}
	if (!count) {
		if (++m->bad <= 3) {
			WUJI_LOG("audio: mic: an empty buffer: status %#x, %u bytes from %u of %u\n", a->status, a->data_bytes, a->offset, m->bytes);
		}
		m->link.ctl->in_late = m->link.ctl->in_late + 1;
		return;
	}
	m->data_at = now;
	if (!m->test) {
		sync_capture(m, count);
	}
	__atomic_thread_fence(__ATOMIC_ACQUIRE);        /* the samples after the message that says they are there */
	const volatile int16_t *from = (const volatile int16_t *)(m->link.buffer + MIC_OFFSET + slot * m->bytes + a->offset);
	const bool counts = !m->test || (m->settled && now - m->hpf_at >= MIC_SETTLE_MS);
	for (uint32_t i = 0; i < count; i++) {
		const int16_t v = from[i];
		if (!m->test) {
			put(m, m->pos + i, v);
		}
		if (counts) {
			m->low = MIN(m->low, v);
			m->high = MAX(m->high, v);
			m->sum += (uint64_t)(v < 0 ? -(int32_t)v : v);
			m->nonzero += v != 0;
		}
	}
	if (!m->test) {
		m->pos += count;
		__atomic_store_n(&m->link.ctl->in_written, m->pos, __ATOMIC_RELEASE);
		m->link.ctl->in_frames = m->link.ctl->in_frames + count;
	}
	if (counts) {
		m->samples += count;
		m->blocks++;
		m->done = m->test && m->samples >= (m->how & PickTwo ? 2 : 1) * MIC_TEST_BLOCKS * MIC_PERIOD;
	}
}

/* No sound came: does the microphone clock run (its pin, read back, is then high about half of the time), and what are the macros set to? */
static void
no_data(struct mic *m)
{
	unsigned clock = 0, data = 0;

	for (unsigned i = 0; i < 64; i++) {
		clock += rd32(m->lpi, 0x4) & 1;
		data += rd32(m->lpi, 0x1004) & 1;
	}
	WUJI_LOG("audio: mic: no data; pins high of 64: clock %u, data %u; buffers out %#x; VA 0x0 %#x 0x4 %#x 0x80 %#x 0x84 %#x 0x94 %#x 0x100 %#x 0x400 %#x\n",
	    clock, data, m->out, rd32(m->va, 0x0), rd32(m->va, 0x4), rd32(m->va, 0x80), rd32(m->va, 0x84), rd32(m->va, 0x94), rd32(m->va, 0x100),
	    rd32(m->va, 0x400));
	if (decimator(m) == m->tx) {
		WUJI_LOG("audio: mic: TX 0x0 %#x 0x4 %#x 0x100 %#x 0x104 %#x 0x400 %#x 0x404 %#x 0x418 %#x 0x42c %#x 0x430 %#x 0x800 %#x\n", rd32(m->tx, 0x0),
		    rd32(m->tx, 0x4), rd32(m->tx, 0x100), rd32(m->tx, 0x104), rd32(m->tx, 0x400), rd32(m->tx, 0x404), rd32(m->tx, 0x418), rd32(m->tx, 0x42c),
		    rd32(m->tx, 0x430), rd32(m->tx, 0x800));
	}
}

/* Every buffer that is not out goes out. */
static void
give(struct mic *m)
{
	uint8_t b[WGPR_MAX_PACKET];

	if (m->read_refused) {
		m->error = EIO;
	}
	for (unsigned n = 0; n < 4 && !m->error && !m->done; n++) {
		const uint32_t slot = (m->round & 1) * m->reads + m->next % m->reads;
		if (m->out & 1u << slot) {
			break;
		}
		const uint32_t token = MIC_TOKEN | (++m->serial & ~MIC_TOKEN);
		const int sent = wuji_audio_try_send(b, wuji_ar_read(b, sizeof(b), MIC_PORT, token,
		    m->link.dsp + MIC_OFFSET + slot * m->bytes, m->link.handle, m->bytes));
		if (sent < 0) {
			m->error = EIO;
		}
		if (sent <= 0) {
			break;
		}
		m->out |= 1u << slot;
		m->slot_token[slot] = token;
		m->next++;
	}
}

/* The graph runs: buffers go out as they come back. */
static void
run(struct mic *m, uint64_t now)
{
	if (!m->running) {
		run_begin(m, now);
	}
	if (!m->unmuted && now - m->regs_at >= MIC_UNMUTE_MS) {
		set_dec(m, 0x400, 1u << 4, 0);
		m->unmuted = true;
	}
	/* The high-pass from 150 Hz to Android's 4 Hz, Linux tx_macro_tx_hpf_corner_freq_callback: 0x418 bit 1 up for 1 ms or more takes the
	 * change over (its bit 0, as it was: no zero gate). */
	if (!m->hpf_at && now - m->regs_at >= MIC_HPF_MS) {
		set_dec(m, 0x404, 0xff, 0);
		set_dec(m, 0x418, 2, 2);
		m->hpf_at = now;
	} else if (m->hpf_at && !m->settled && now - m->hpf_at >= 2) {
		set_dec(m, 0x418, 2, 0);
		m->settled = true;
	}
	if (!m->read_refused && now - m->data_at >= MIC_ANSWER_MS) {
		no_data(m);
		m->error = ENODATA;             /* the DSP may be fine and only the clock or the interface wrong: not counted as lost */
	}
	give(m);
}

/* ---- the commands ---- */

/* What a step gets or gives back, as a bit of held; 0 for the others. */
static uint32_t
held_bit(unsigned step)
{
	switch (step) {
	case StMacro: case StUnMacro: return HasMacro;
	case StDcodec: case StUnDcodec: return HasDcodec;
	case StClkTx: case StUnclkTx: return HasClk;
	case StClkVa: case StUnclkVa: return HasClk << 1;
	case StClkRxTx: case StUnclkRxTx: return HasClk << 2;
	case StOpenDev: case StCloseDev: return HasDev;
	case StOpenStream: case StCloseStream: return HasStream;
	}
	return 0;
}

/* The step's command. 0: nothing to do in it. */
static uint32_t
build(const struct mic *m, uint8_t *b, uint32_t token)
{
	const bool va = m->how & PickVa, two = m->how & PickTwo, mfc = m->how & PickMfc, last = m->how & PickLast;
	const WarFormat f = {SHENG_AUDIO_RATE, 16, two ? 2 : 1};
	const uint32_t n = WGPR_MAX_PACKET, bit = held_bit(m->step);
	uint32_t op = 0, sg = WAR_SG_MIC;

	if (m->step > StRun && bit && !(m->held & bit)) {
		return 0;
	}
	switch (m->step) {
	/* The speaker's own votes (prm in WujiAudio.cpp, never taken back while serving) are enough where the DSP granted them. */
	case StMacro:
		return native_audio_stats[11] & 0xff ? wuji_ar_prm_vote(b, n, WAR_PRM_IID, token, WAR_HW_MACRO, 1) : 0;
	case StDcodec:
		return native_audio_stats[11] & 0xff00 ? wuji_ar_prm_vote(b, n, WAR_PRM_IID, token, WAR_HW_DCODEC, 1) : 0;
	case StClkTx: case StClkVa: case StClkRxTx:
		return wuji_ar_prm_clock(b, n, WAR_PRM_IID, token, kClk[m->step - StClkTx], kRate[m->attempt].hz, kRate[m->attempt].attribute);
	case StOpenDev: return wuji_ar_open_mic_device(b, n, MIC_PORT, token);
	case StCfgDev:
		return wuji_ar_config_mic_device(b, n, MIC_PORT, token, &f, va ? WAR_LPAIF_VA : WAR_LPAIF_RXTX, va ? WAR_CODEC_TX0 : WAR_CODEC_TX3, two ? 3 : 1);
	case StOpenStream: return wuji_ar_open_capture_stream(b, n, MIC_PORT, token, mfc);
	case StCfgStream: return wuji_ar_config_capture_stream(b, n, MIC_PORT, token, &f, mfc);
	case StPrepStream: sg = WAR_SG_CAPTURE; __attribute__((fallthrough));
	case StPrepDev: op = WAR_OP_GRAPH_PREPARE; break;
	case StStartDev: case StStartStream:            /* or the other way round */
		sg = (m->step == StStartStream) != last ? WAR_SG_CAPTURE : WAR_SG_MIC;
		op = WAR_OP_GRAPH_START;
		break;
	case StStopStream: sg = WAR_SG_CAPTURE; __attribute__((fallthrough));
	case StStopDev: op = m->held & HasGraph ? WAR_OP_GRAPH_STOP : 0; break;
	case StCloseStream: sg = WAR_SG_CAPTURE; __attribute__((fallthrough));
	case StCloseDev: op = WAR_OP_GRAPH_CLOSE; break;
	case StUnclkRxTx: case StUnclkVa: case StUnclkTx:
		return wuji_ar_prm_clock(b, n, WAR_PRM_IID, token, kClk[StUnclkTx - m->step], 0, 0);
	case StUnDcodec: return wuji_ar_prm_vote(b, n, WAR_PRM_IID, token, WAR_HW_DCODEC, 0);
	case StUnMacro: return wuji_ar_prm_vote(b, n, WAR_PRM_IID, token, WAR_HW_MACRO, 0);
	}
	return op ? wuji_ar_graph_command(b, n, MIC_PORT, token, op, sg) : 0;
}

static void
go(struct mic *m, unsigned step)
{
	m->step = step;
	m->trying = m->sent = m->answered = false;
	m->attempt = 0;
}

/* The step's command has gone out: from now on the DSP may have done it. */
static void
holds(struct mic *m)
{
	switch (m->step) {
	case StPrepDev: m->held |= HasGraph; break;
	case StStopDev: m->held &= ~(uint32_t)HasGraph; break;
	default:
		if (m->step < StRun) {
			m->held |= held_bit(m->step);
		} else {
			m->held &= ~held_bit(m->step);
		}
	}
}

/* The step's command has its answer, or has waited for one (or for room to be sent) long enough. */
static void
command_over(struct mic *m)
{
	const uint32_t bit = held_bit(m->step), status = m->answered ? m->status : ~0u;
	const unsigned vote = m->step - StMacro;

	if (vote < COUNT(m->said)) {
		m->said[vote] = status;
	}
	if (!m->answered) {
		m->lost++;
		m->locked = m->lost >= MIC_LOST;
		WUJI_LOG("audio: mic step %u: no answer (%u this boot)%s\n", m->step, m->lost, m->locked ? ": locked" : "");
	} else if (status) {
		m->refused++;
		WUJI_LOG("audio: mic step %u: refused, status %#x\n", m->step, status);
		if (m->step < StRun) {
			m->held &= ~bit;
		}
	}
	if (m->step > StRun) {
		m->leak |= status && bit;       /* asked for only while held (a STOP may be refused, nothing ran yet: its CLOSE follows) */
		go(m, m->step + 1);
	} else if (!status) {
		if (m->step >= StClkTx && m->step <= StClkRxTx) {
			m->took[m->step - StClkTx] = m->attempt + 1;
		}
		go(m, m->step + 1);
	} else if (m->answered && m->step >= StClkTx && m->step <= StClkRxTx && m->attempt + 1 < COUNT(kRate)) {
		m->attempt++;
		m->trying = m->sent = m->answered = false;
	} else {
		m->error = m->answered ? EIO : ETIMEDOUT;
	}
}

/* ---- one recording ---- */

static void
begin(struct mic *m, unsigned test, uint32_t gen)
{
	m->test = test;
	m->how = test >= TestRecord ? test - TestRecord : __atomic_load_n(&m->pick, __ATOMIC_ACQUIRE);
	m->gen = gen;
	m->error = 0;
	m->held = m->refused = 0;
	m->regs = m->wrong = 0;
	m->stale = m->shorts = m->bad = 0;
	m->blocks = m->samples = 0;
	memset(m->said, 0, sizeof(m->said));
	memset(m->took, 0, sizeof(m->took));
	go(m, StMacro);
}

static void
end(struct mic *m)
{
	const bool ran = m->blocks != 0;

	if (m->test == TestVotes || m->error) {
		WUJI_LOG("audio: mic votes macro %#x dcodec %#x, clocks %#x %#x %#x (taken as %u %u %u)\n", m->said[0], m->said[1], m->said[2],
		    m->said[3], m->said[4], m->took[0], m->took[1], m->took[2]);
	}
	if (!m->error && m->wrong && m->test == TestRegs) {
		m->error = EIO;
	}
	if (m->leak) {                  /* what the DSP holds now is not known: no second recording on top of it */
		m->locked = true;
		m->error = m->error ? m->error : EIO;
	}
	WUJI_LOG("audio: mic %s %u: microphone %u through %s, how %#x: result %d, registers wrong %u, blocks %u, peak %d, mean %u, nonzero %u of %u, "
	    "range %d..%d, short %u bad %u stale %u, lag %d resyncs %u, refused %u lost %u%s\n", m->test ? kTest : kRecording, m->test,
	    m->how & PickMic, m->how & PickVa ? kVa : kTx3, m->how, m->error, m->wrong, m->blocks,
	    ran ? MAX(m->high, -m->low) : 0, ran ? (uint32_t)(m->sum / m->samples) : 0, ran ? m->nonzero : 0, m->samples, ran ? m->low : 0,
	    ran ? m->high : 0, m->shorts, m->bad, m->stale, ran ? (int)m->base : 0, ran ? m->resyncs : 0, m->refused, m->lost,
	    m->locked ? ", LOCKED for this boot" : "");
	if (m->test) {
		__atomic_store_n(&m->result, m->error, __ATOMIC_RELEASE);
	} else {
		m->failed = m->error != 0;
		m->failed_gen = m->gen;
	}
	go(m, StIdle);
}

void
wuji_mic_turn(int want, uint32_t gen, int quiet, int gone)
{
	struct mic *m = mic;
	const uint64_t now = now_ms();
	const uint32_t ask = __atomic_load_n(&m->ask, __ATOMIC_ACQUIRE);

	if (gone && !m->locked) {
		m->locked = true;               /* its clocks may be off: no register, no command */
		WUJI_LOG("audio: mic: the DSP is gone\n");
		if (m->step != StIdle) {
			m->error = ENXIO;
			run_end(m);
			go(m, StEnd);
		}
	}
	if (ask) {
		__atomic_store_n(&m->ask, 0, __ATOMIC_RELAXED);
		if (m->step != StIdle || m->locked) {
			__atomic_store_n(&m->result, m->locked ? ENXIO : EBUSY, __ATOMIC_RELEASE);
		} else {
			begin(m, ask, gen);
		}
	}
	if (m->step == StIdle) {
		if (!want || m->locked || (m->failed && m->failed_gen == gen) || __atomic_load_n(&m->power, __ATOMIC_ACQUIRE)) {
			return;
		}
		begin(m, 0, gen);
	}
	if (m->sent) {
		if (!m->answered && now - m->since < MIC_ANSWER_MS) {
			return;
		}
		command_over(m);
	}
	for (;;) {
		if (m->step <= StRun && (m->error || m->done || (!m->test && !want) || (m->step == StRegs && m->test == TestVotes) ||
		    (m->step == StOpenDev && m->test == TestRegs))) {
			m->done = false;
			run_end(m);
			go(m, StStopStream);
		}
		switch (m->step) {
		case StRegs:
			regs_on(m);
			m->regs_at = now;
			go(m, m->step + 1);
			continue;
		case StStartStream:             /* PickLast: the stream has started; the device does once the DSP has the buffers */
			if (!(m->how & PickLast) || m->sent) {
				break;
			}
			if (!m->running) {
				run_begin(m, now);
			}
			const uint32_t given = m->next;
			give(m);
			if (m->error) {
				continue;
			}
			if (m->next != given || (m->next < m->reads && now - m->data_at < MIC_ANSWER_MS)) {
				return;
			}
			break;
		case StRun:
			run(m, now);
			if (m->error) {
				continue;
			}
			return;
		case StDrain:                   /* STOP may keep what the DSP still had: it is given up then */
			if (!m->trying) {
				m->trying = true;
				m->since = now;
			}
			if (m->out && !m->locked && now - m->since < MIC_DRAIN_MS) {
				return;
			}
			m->out = 0;
			go(m, m->step + 1);
			continue;
		case StRegsOff:
			if (!m->locked) {
				regs_off(m);
			}
			go(m, m->step + 1);
			continue;
		case StEnd:
			end(m);
			return;
		}
		/* A command, if this step needs one. The DSP that left MIC_LOST of them unanswered gets no more. */
		uint8_t b[WGPR_MAX_PACKET];
		const uint32_t token = MIC_TOKEN | (++m->serial & ~MIC_TOKEN), length = m->locked ? 0 : build(m, b, token);
		if (!length) {
			go(m, m->step + 1);
			continue;
		}
		if (quiet) {
			return;
		}
		if (!m->trying) {
			m->trying = true;
			m->since = now;
		}
		m->token = token;
		const int sent = wuji_audio_try_send(b, length);
		if (sent > 0) {
			m->sent = true;
			m->since = now;
			holds(m);
			return;
		}
		if (sent == 0 && now - m->since < MIC_ANSWER_MS) {
			return;
		}
		command_over(m);
	}
}

int
wuji_mic_answer(const WarAnswer *a)
{
	struct mic *m = mic;
	const bool basic = a->opcode == WGPR_OP_BASIC_RESULT;
	const uint32_t op = basic ? a->result_opcode : a->opcode;

	if (!m->attached) {
		return 0;
	}
	if (op == WAR_OP_READ_DONE) {
		captured(m, a);
		return 1;
	}
	if (op == WAR_OP_READ) {
		if (a->status && m->running) {
			m->read_refused = a->status;
			WUJI_LOG("audio: mic buffer refused, status %#x\n", a->status);
		}
		return 1;
	}
	/* While the speaker serves, only we talk to the PRM. Its "done" is the grant; a basic result of 0 only says that the request came. */
	const bool prm = op == WAR_OP_PRM_REQUEST || op == WAR_OP_PRM_RELEASE || op == WAR_OP_PRM_REQUEST_DONE || op == WAR_OP_PRM_RELEASE_DONE;
	if (!prm && !(a->token & MIC_TOKEN)) {
		return 0;
	}
	if (m->sent && !m->answered && a->token == m->token && !(prm && basic && !a->status)) {
		m->answered = true;
		m->status = a->status;
	}
	return 1;                               /* or it came too late */
}

uint32_t
wuji_mic_idle_ms(uint32_t ms)
{
	return mic->step == StIdle ? ms : MIN(ms, mic->step == StRun ? 10u : 2u);
}

/* ---- the askers' threads ---- */

int
wuji_mic_prepare(void)
{
	struct mic *m = mic;

	lck_mtx_lock(&mic_power_lock);
	int err = m->power;
	if (err) {
		/* On, never off (WujiAudioAmp.c's rule). L11B is also a panel's that this tablet does not have; the one in use has others. */
		err = wuji_rpmh_vrm_on(kAvdd, 1800, 7);
		if (!err) {
			err = wuji_rpmh_vrm_on(kDvdd, 1200, 7);
		}
		m->va = m->va ? m->va : ml_io_map(MIC_VA_PA, 0x1000);
		m->tx = m->tx ? m->tx : ml_io_map(MIC_TX_PA, 0x1000);
		m->lpi = m->lpi ? m->lpi : ml_io_map(MIC_LPI_PA, 0x2000);
		if (!err && (!m->va || !m->tx || !m->lpi)) {
			err = ENOMEM;
		}
		WUJI_LOG("audio: mic supplies %s 1800 mV, %s 1200 mV -> %d\n", kAvdd, kDvdd, err);
		__atomic_store_n(&m->power, err, __ATOMIC_RELEASE);
	}
	lck_mtx_unlock(&mic_power_lock);
	return err;
}

static int
mic_command(int value)
{
	struct mic *m = mic;
	const int how = value & PickTest, what = value & ~PickTest;

	if (value != TestVotes && value != TestRegs && what != TestRecord && (what != Pick || (how & ~PickAlways))) {
		return EINVAL;
	}
	if (what == Pick) {
		__atomic_store_n(&m->pick, (uint32_t)how, __ATOMIC_RELEASE);
		WUJI_LOG("audio: mic: recordings take microphone %d through %s, how %#x\n", how & PickMic, how & PickVa ? kVa : kTx3, how);
		return 0;
	}
	if (!__atomic_load_n(&m->attached, __ATOMIC_ACQUIRE)) {
		return EAGAIN;
	}
	int err = wuji_mic_prepare();
	if (err) {
		return err;
	}
	if (!lck_mtx_try_lock(&mic_test_lock)) {
		return EBUSY;
	}
	__atomic_store_n(&m->result, -1, __ATOMIC_RELAXED);
	__atomic_store_n(&m->ask, (uint32_t)value, __ATOMIC_RELEASE);
	wuji_audio_wake();
	err = -1;
	for (unsigned t = 0; t < 1000 && err == -1; t++) {      /* 20 s: more than three lost commands and the 2 s of sound */
		IOSleep(20);
		err = __atomic_load_n(&m->result, __ATOMIC_ACQUIRE);
	}
	__atomic_store_n(&m->ask, 0, __ATOMIC_RELEASE);
	lck_mtx_unlock(&mic_test_lock);
	return err == -1 ? ETIMEDOUT : err;
}

static int
mic_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int value = 0;
	if (!req->newptr) {
		return EPERM;
	}
	const int err = SYSCTL_IN(req, &value, sizeof(value));
	return err ? err : mic_command(value);
}

SYSCTL_DECL(_kern);
static struct sysctl_oid mic_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_INT | CTLFLAG_WR | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = kOidName,
	.oid_handler = mic_sysctl,
	.oid_fmt = kOidFmt,
	.oid_descr = kEmpty,
	.oid_version = SYSCTL_OID_VERSION,
};

int
wuji_mic_init(void)
{
	uint32_t on = 0;

	if (!PE_parse_boot_argn(kBootArg, &on, sizeof(on)) || on != 1) {
		return 0;
	}
	struct mic *m = (struct mic *)IOMallocZero(sizeof(*m));
	if (!m) {
		return 0;
	}
	m->power = -1;
	m->bytes = MIC_BYTES;
	m->reads = MIC_READS;
	mic = m;
	sysctl_register_oid(&mic_oid);
	WUJI_LOG("audio: kern.wuji_mic is there\n");
	return 1;
}

void
wuji_mic_attach(const WujiMicLink *link)
{
	mic->link = *link;
	__atomic_store_n(&mic->attached, 1, __ATOMIC_RELEASE);
}
