/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * wuji's video core, step 2: does it decode? kern.wuji_video=31, 32, 33 run a real session of the OPPO port's iris code (qcom_iris/,
 * GPL-2.0-only, hence this file's licence) on a test clip from the data volume, and compare every picture with the checksum an
 * independent decoder left in the file. No service, one session, no interrupt: the caller's thread sends, polls and compares.
 *
 * The clip (work/t84/clips/make.py), little-endian words: the magic, the file's bytes, the CRC of all that follows the 12th word, codec
 * (0 H.264, 1 HEVC), width, height, bits a sample, access units, 4 reserved; then for each unit in decode order its offset in the file,
 * its bytes, its picture's CRC, its place in display order; then the units (Annex B). A picture's CRC is crc32() over its visible rows
 * without padding, luma, then the interleaved chroma; two bytes a sample above 8 bits (P010).
 *
 * The end of a session decides about its memory. The firmware answers CLOSE with success: everything goes back to the system and the
 * next clip may run. It does not, or it reports a system error, or the SMMU a fault: nothing is freed and kern.wuji_video refuses until
 * the reboot, because the core may still write there.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <libkern/crc.h>
#undef ALIGN                                    /* of the BSD headers; the shim below them has Linux's */
#include <IOKit/IOLib.h>   // before the iris headers: their linux/types.h defines min and max only if nobody has
#include "QcomIrisSession.h"
#include "WujiAudio.h"
#include "WujiVideo.h"

#define VD_CONST __attribute__((section("__DATA_CONST,__const")))
static const char kDir[] VD_CONST = "../video-test";    /* below wuji_audio_file's /private/var/ngpu/firmware */
static const char kClips[3][24] VD_CONST = {"h264-720p.wvt", "hevc-1080p.wvt", "hevc-2160p10.wvt"};

#define VD_MAGIC        0x31545657u     /* "WVT1" */
#define VD_HEAD         12u             /* words */
#define VD_UNITS        64u
#define VD_INPUTS       4u              /* Linux's MIN_BUFFERS */
#define VD_OUTPUTS      32u
#define VD_PIPES        2u
#define VD_QUIET_MS     3000u           /* nothing at all from the firmware for so long: over */
#define VD_TOTAL_MS     30000u
#define VD_ANSWERS      60u             /* log lines a clip about the firmware's answers */
#define VD_FW_ERRORS    80u             /* lines of the firmware's own log a clip, errors and the rest apart */
#define VD_FW_REST      40u
#define VD_SENT         128u

struct unit {
	uint32_t offset, bytes, crc, display;
};
struct clip {
	const uint8_t *file;
	enum qcom_iris_codec codec;
	uint32_t width, height, bits, units;
	struct unit unit[VD_UNITS];
};
enum turn {Ours, Theirs, Arrived};      /* whose turn a buffer is; Arrived: ours, not looked at yet */

/* One run at a time (kern.wuji_video's own lock), and no stack has room for this. */
static struct {
	struct clip c;
	struct qcom_iris_session s;
	uint32_t header_id, packet_id;
	struct wuji_video_buffer *in[VD_INPUTS], *out[VD_OUTPUTS];
	enum turn in_turn[VD_INPUTS], out_turn[VD_OUTPUTS];
	uint32_t outs;
	struct qcom_iris_frame frame[VD_OUTPUTS];
	uint8_t arrived[VD_OUTPUTS];            /* the arrived ones, oldest first */
	uint32_t arrivals;
	struct qcom_iris_stream_info info;
	bool changed, streaming, last, closing;
	int err;                                /* the first thing that went wrong */
	uint64_t seen;                          /* units whose picture came */
	uint32_t pictures, right;
	bool decode_order, display_order;
	uint32_t made, returned;                /* buffers */
	uint64_t made_bytes, compare_ns;
	uint32_t answers, fw_errors, fw_rest;
	struct {uint32_t id, type, port, what;} sent[VD_SENT];
} t;

/* ---- names for the log ---- */
struct name {
	uint32_t id;
	char text[28];
};
static const struct name kNames[] VD_CONST = {
	{HFI_CMD_OPEN, "OPEN"}, {HFI_CMD_CLOSE, "CLOSE"}, {HFI_CMD_START, "START"}, {HFI_CMD_STOP, "STOP"}, {HFI_CMD_DRAIN, "DRAIN"},
	{HFI_CMD_RESUME, "RESUME"}, {HFI_CMD_BUFFER, "BUFFER"}, {HFI_CMD_SUBSCRIBE_MODE, "SUBSCRIBE"},
	{HFI_CMD_SETTINGS_CHANGE, "SETTINGS_CHANGE"}, {HFI_CMD_PAUSE, "PAUSE"},
	{HFI_PROP_CODEC, "codec"}, {HFI_PROP_DEC_DEFAULT_HEADER, "default header"}, {HFI_PROP_BITSTREAM_RESOLUTION, "bitstream resolution"},
	{HFI_PROP_CROP_OFFSETS, "crop offsets"}, {HFI_PROP_LUMA_CHROMA_BIT_DEPTH, "bit depth"}, {HFI_PROP_CODED_FRAMES, "coded frames"},
	{HFI_PROP_BUFFER_FW_MIN_OUTPUT_COUNT, "min output count"}, {HFI_PROP_PIC_ORDER_CNT_TYPE, "POC type"}, {HFI_PROP_PROFILE, "profile"},
	{HFI_PROP_LEVEL, "level"}, {HFI_PROP_TIER, "tier"}, {HFI_PROP_SIGNAL_COLOR_INFO, "color info"}, {HFI_PROP_STAGE, "stage"},
	{HFI_PROP_PIPE, "pipe"}, {HFI_PROP_BUFFER_HOST_MAX_COUNT, "host max count"}, {HFI_PROP_DEC_START_FROM_RAP_FRAME, "start from RAP"},
	{0x0300015b, "decode order output"}, {HFI_PROP_COMV_BUFFER_COUNT, "comv count"}, {HFI_PROP_OPB_ENABLE, "OPB enable"},
	{HFI_PROP_COLOR_FORMAT, "color format"}, {HFI_PROP_LINEAR_STRIDE_SCANLINE, "stride and scanlines"},
	{HFI_PROP_INTRA_FRAME_POWER_COLLAPSE, "power collapse"}, {0x0300000a, "debug config"}, {0x0300000b, "debug level"},
	{HFI_ERROR_UNKNOWN_SESSION, "unknown session"}, {HFI_ERROR_MAX_SESSIONS, "too many sessions"}, {HFI_ERROR_FATAL, "fatal"},
	{HFI_ERROR_INVALID_STATE, "invalid state"}, {HFI_ERROR_INSUFFICIENT_RESOURCES, "insufficient resources"},
	{HFI_ERROR_BUFFER_NOT_SET, "buffer not set"}, {HFI_ERROR_STREAM_UNSUPPORTED, "stream unsupported"},
	{HFI_SYS_ERROR_WD_TIMEOUT, "watchdog"}, {HFI_INFO_UNSUPPORTED, "not supported"}, {HFI_INFO_DATA_CORRUPT, "data corrupt"},
	{HFI_INFO_BUFFER_OVERFLOW, "buffer overflow"}, {HFI_INFO_HFI_FLAG_DRAIN_LAST, "last of the drain"},
	{HFI_INFO_HFI_FLAG_PSC_LAST, "last before the change"}, {0, "?"},
};
const char *
wuji_video_name(uint32_t id)
{
	const struct name *n = kNames;
	while (n->id && n->id != id) {
		n++;
	}
	return n->text;
}
static const char kKinds[QcomIrisBufTypeMax][10] VD_CONST = {"?", "input", "output", "bin", "arp", "comv", "non-comv", "line", "dpb", "persist",
	"scratch1", "scratch2", "vpss", "partial"};

static void
failed(int err)
{
	if (!t.err) {
		t.err = err;
	}
}

/* ---- the session's plumbing (struct qcom_iris_session_ops) ---- */
static void
buffer_free(struct wuji_video_buffer *b)
{
	wuji_video_release(b);
	t.returned += !wuji_video_is_lost();
}

static int
op_send(__unused void *context, const void *message, uint32_t size)
{
	const struct qcom_iris_hfi_packet *p = qcom_iris_hfi_next(message, NULL);
	const uint32_t slot = p->packet_id % VD_SENT;
	t.sent[slot].id = p->packet_id;
	t.sent[slot].type = p->type;
	t.sent[slot].port = p->port;
	t.sent[slot].what = p->size > sizeof(*p) ? p->payload[0] : 0;
	if (wuji_video_is_lost() || wuji_video_send(message, size)) {
		if (!wuji_video_is_lost()) {
			VLOG("the command queue takes nothing more: %s", wuji_video_name(p->type));
			wuji_video_lost();
		}
		return -EIO;
	}
	return 0;
}

static int
op_allocate(__unused void *context, uint32_t bytes, uint64_t *address, void **handle)
{
	struct wuji_video_buffer *b;
	const int err = wuji_video_allocate(WUJI_VIDEO_SESSIONS, bytes, 0, &b);
	if (err) {
		return -err;
	}
	t.made++;
	t.made_bytes += b->bytes;
	*address = b->iova;
	*handle = b;
	return 0;
}
static void op_release(__unused void *context, void *handle) {buffer_free(handle);}

static uint64_t now_ns(void);
static bool pump(void);
static bool
op_wait(__unused void *context, struct qcom_iris_session *s, unsigned milliseconds)
{
	const uint64_t until = now_ns() + milliseconds * 1000000ull;

	while (!wuji_video_is_lost()) {
		(void)pump();
		if (s->responded) {
			break;
		}
		if (now_ns() >= until) {
			VLOG("NO ANSWER to %s in %u ms", t.closing ? wuji_video_name(HFI_CMD_CLOSE) : wuji_video_name(HFI_CMD_STOP), milliseconds);
			if (t.closing) {
				wuji_video_autopsy();
				wuji_video_lost();
			}
			return false;
		}
		IOSleep(1);
	}
	return s->responded && !wuji_video_is_lost();
}

static void
nonsense(const char *what, const struct qcom_iris_frame *f)
{
	VLOG("the firmware returns %s %u at %#llx, %u + %u bytes: not one it has", what, f->index, f->device_addr, f->data_offset, f->data_size);
	failed(EIO);
}

/* The error flag is not looked at (Linux iris 0279: with the last picture's, every input comes back flagged). */
static void
op_input_done(__unused void *context, __unused struct qcom_iris_session *s, const struct qcom_iris_frame *f)
{
	if (f->index >= VD_INPUTS || !t.in[f->index] || t.in_turn[f->index] != Theirs || f->device_addr != t.in[f->index]->iova) {
		nonsense("input", f);
		return;
	}
	t.in_turn[f->index] = Ours;
}

static void
op_output_done(__unused void *context, __unused struct qcom_iris_session *s, const struct qcom_iris_frame *f)
{
	if (f->index >= t.outs || t.out_turn[f->index] != Theirs || f->device_addr != t.out[f->index]->iova ||
	    f->data_size > t.info.output_size || f->data_offset) {
		nonsense("output", f);
		return;
	}
	t.out_turn[f->index] = Arrived;
	t.frame[f->index] = *f;
	t.arrived[t.arrivals++] = (uint8_t)f->index;    /* each buffer once at most: it fits */
	t.last |= (f->hfi_flags & HFI_BUF_FW_FLAG_LAST) != 0;   /* not f->last: that is a settings change's last one too (Linux iris 0291) */
}

static void
op_settings_change(__unused void *context, __unused struct qcom_iris_session *s, const struct qcom_iris_stream_info *info)
{
	if (t.changed) {
		VLOG("the stream changes once more: %ux%u", info->crop_width, info->crop_height);
		failed(EIO);
		return;
	}
	t.changed = true;
	t.info = *info;
}

static void
op_failed(__unused void *context, __unused struct qcom_iris_session *s, uint32_t error)
{
	VLOG("SESSION FAILED: %#x %s", error, wuji_video_name(error));
	failed(EIO);
}

static const struct qcom_iris_session_ops kOps VD_CONST = {
	NULL, op_send, op_allocate, op_release, op_wait, NULL, op_input_done, op_output_done, op_settings_change, op_failed,
};

/* ---- what the firmware says ---- */
void
wuji_video_fw_text(const uint32_t *w, int n, char *text, uint32_t size)
{
	const char *from = (const char *)(w + 4);
	uint32_t to = 0;
	for (uint32_t i = 0; n > 4 && i < 4 * ((uint32_t)n - 4) && to < size - 1; i++) {
		if (from[i] >= ' ' && from[i] < 0x7f) {
			text[to++] = from[i];
		}
	}
	text[to] = 0;
}

static void
firmware_log(void)
{
	const uint32_t *w;
	int n;
	for (unsigned k = 0; k < 64 && (n = wuji_video_receive(true, &w)) != 0; k++) {
		if (n < 0) {
			break;                  /* its log is not worth a session */
		}
		/* struct hfi_debug_header: size, level, two reserved; levels 1 and 2 are errors and fatal ones */
		uint32_t *lines = w[1] & 3 ? &t.fw_errors : &t.fw_rest;
		if ((*lines)++ >= (w[1] & 3 ? VD_FW_ERRORS : VD_FW_REST)) {
			continue;
		}
		static char text[200];
		wuji_video_fw_text(w, n, text, sizeof(text));
		VLOG("fw %#x: %s", w[1], text);
	}
}

/* What a packet's answer was to, if it still can be told. */
static void
answer(const struct qcom_iris_hfi_packet *p)
{
	const uint32_t slot = p->packet_id % VD_SENT, bad = HFI_FW_FLAGS_SESSION_ERROR | HFI_FW_FLAGS_SYSTEM_ERROR;
	const bool error = p->flags & (bad | HFI_FW_FLAGS_INFORMATION) || p->type > HFI_SESSION_ERROR_BEGIN;
	const bool drained = p->type == HFI_INFO_HFI_FLAG_DRAIN_LAST || p->type == HFI_INFO_HFI_FLAG_PSC_LAST;
	if (!error && (p->type < HFI_CMD_BEGIN || p->type > HFI_CMD_END || p->type == HFI_CMD_BUFFER)) {
		return;                         /* a buffer coming back, a property of a picture */
	}
	if (t.answers++ >= VD_ANSWERS) {
		return;
	}
	if (!error || drained) {
		VLOG("answer: %s port %u flags %#x", wuji_video_name(p->type), p->port, p->flags);
	} else if (t.sent[slot].id == p->packet_id && t.sent[slot].type) {
		VLOG("FIRMWARE REPORTS %#x %s, port %u flags %#x, packet %u: %s (%#x) port %u, first word %#x", p->type, wuji_video_name(p->type), p->port,
		    p->flags, p->packet_id, wuji_video_name(t.sent[slot].type), t.sent[slot].type, t.sent[slot].port, t.sent[slot].what);
	} else {
		VLOG("FIRMWARE REPORTS %#x %s, port %u flags %#x, packet %u", p->type, wuji_video_name(p->type), p->port, p->flags, p->packet_id);
	}
}

static void
lost(uint32_t error)
{
	wuji_video_autopsy();
	wuji_video_lost();
	qcom_iris_session_fail(&t.s, error);
}

/* Everything the firmware has said so far. false: nothing. */
static bool
pump(void)
{
	const uint32_t *w;
	int n;
	bool any = false;

	for (unsigned k = 0; k < 64 && !wuji_video_is_lost() && (n = wuji_video_receive(false, &w)) != 0; k++) {
		any = true;
		if (n < 0) {
			VLOG("the message queue makes no sense");
			lost(HFI_SYSTEM_ERROR_BEGIN);
			break;
		}
		if (!qcom_iris_hfi_valid(w, 4 * (uint32_t)n)) {
			VLOG("a message of %d words, %#x bytes by its header: not understood", n, w[0]);
			failed(EIO);
			continue;
		}
		const struct qcom_iris_hfi_header *h = (const void *)w;
		uint32_t system = 0;
		for (const struct qcom_iris_hfi_packet *p = qcom_iris_hfi_next(w, NULL); p; p = qcom_iris_hfi_next(w, p)) {
			answer(p);
			if (p->flags & HFI_FW_FLAGS_SYSTEM_ERROR || (p->type > HFI_SYSTEM_ERROR_BEGIN && p->type < HFI_SYSTEM_ERROR_END)) {
				system = p->type;
			}
			/* A second CLOSE follows a STOP without an answer; what is said to that one does not matter. */
			if (h->session_id == t.s.session_id && p->type == HFI_CMD_CLOSE && !(p->flags & HFI_FW_FLAGS_SUCCESS) && !t.s.responded) {
				VLOG("CLOSE REFUSED");
				wuji_video_lost();
			}
		}
		if (system) {
			firmware_log();
			lost(system);
		} else if (h->session_id == t.s.session_id) {
			qcom_iris_session_handle(&t.s, w);
		}
	}
	firmware_log();
	if (!wuji_video_is_lost() && wuji_video_faulted()) {
		lost(HFI_SYSTEM_ERROR_BEGIN);
	}
	return any;
}

/* ---- the clip ---- */
/* 0, or a negative number naming what is wrong with the file. Whatever passes is read inside it. */
static int
clip_read(struct clip *c, const uint8_t *file, size_t size)
{
	uint32_t w[VD_HEAD];
	uint64_t shown = 0;

	if (size < sizeof(w)) {
		return -1;
	}
	memcpy(w, file, sizeof(w));
	if (w[0] != VD_MAGIC || w[1] != size || crc32(0, file + sizeof(w), size - sizeof(w)) != w[2]) {
		return -2;                      /* not one, cut short, or damaged on the way */
	}
	c->file = file;
	c->codec = (enum qcom_iris_codec)w[3];
	c->width = w[4];
	c->height = w[5];
	c->bits = w[6];
	c->units = w[7];
	if (w[3] > QcomIrisCodecHevc || !c->width || !c->height || (c->width | c->height) & 1 || c->width > 4096 || c->height > 2304 ||
	    (c->bits != 8 && c->bits != 10) || !c->units || c->units > VD_UNITS) {
		return -3;
	}
	const size_t head = sizeof(w) + c->units * sizeof(struct unit);
	if (size < head) {
		return -4;
	}
	memcpy(c->unit, file + sizeof(w), c->units * sizeof(struct unit));
	for (uint32_t i = 0; i < c->units; i++) {
		const struct unit *u = &c->unit[i];
		if (u->offset < head || !u->bytes || (uint64_t)u->offset + u->bytes > size || u->display >= c->units || shown >> u->display & 1) {
			return -5;
		}
		shown |= 1ull << u->display;
	}
	return 0;
}

static uint32_t stride_of(void) {return t.c.bits > 8 ? (t.info.output_width * 2 + 255) & ~255u : (t.info.output_width + 127) & ~127u;}

static uint32_t
picture_crc(const struct wuji_video_buffer *b)
{
	const uint32_t stride = stride_of(), row = t.c.width * (t.c.bits > 8 ? 2 : 1);
	uint32_t crc = 0;
	wuji_video_flush(b, 0, t.info.output_size);
	for (uint32_t y = 0; y < t.c.height; y++) {
		crc = crc32(crc, b->cpu + (size_t)y * stride, row);
	}
	for (uint32_t y = 0; y < t.c.height / 2; y++) {
		crc = crc32(crc, b->cpu + (size_t)(t.info.output_height + y) * stride, row);
	}
	return crc;
}

static uint64_t
now_ns(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}

/* ---- a session ---- */
/* What was handed over, one line a kind: the sizes are the first suspects. */
static void
buffers_log(void)
{
	for (uint32_t kind = 1; kind < QcomIrisBufTypeMax; kind++) {
		uint32_t n = 0, size = 0, at = 0;
		for (unsigned i = 0; i < QcomIrisInternalMax; i++) {
			const struct qcom_iris_internal *b = &t.s.internal[i];
			if (b->type == kind && !b->pending_release) {
				((struct wuji_video_buffer *)b->handle)->kind = kind;   /* for wuji_video_faulted */
				at = n++ ? at : (uint32_t)b->device_addr;
				size = b->size;
			}
		}
		if (n) {
			VLOG("  %s (kind %u): %u of %u bytes (%#x), the first at %#x", kKinds[kind], kind, n, size, size, at);
		}
	}
}

static int
buffers_make(struct wuji_video_buffer **b, uint32_t n, uint32_t bytes, uint32_t kind)
{
	for (uint32_t i = 0; i < n; i++) {
		const int err = wuji_video_allocate(WUJI_VIDEO_SESSIONS, bytes, kind, &b[i]);
		if (err) {
			return err;
		}
		t.made++;
		t.made_bytes += b[i]->bytes;
	}
	VLOG("  %s (kind %u): %u of %u bytes (%#x), the first at %#x", kKinds[kind], kind, n, bytes, bytes, b[0]->iova);
	return 0;
}

/* Debug output and the power collapse between pictures: the firmware's own switches, no answer expected. Linux sends the second. */
static int
system_properties(void)
{
	static const uint32_t property[3][3] VD_CONST = {
		{0x0300000a, HFI_PAYLOAD_U32_ENUM, 0},          /* HFI_PROP_DEBUG_CONFIG: into the queue, no interrupt */
		{0x0300000b, HFI_PAYLOAD_U32_ENUM, 1 | 2 | 8},  /* HFI_PROP_DEBUG_LOG_LEVEL: error, fatal, high */
		{HFI_PROP_INTRA_FRAME_POWER_COLLAPSE, HFI_PAYLOAD_U32, 1},
	};
	for (unsigned i = 0; i < 3; i++) {
		struct qcom_iris_hfi_writer w;
		qcom_iris_hfi_begin(&w, t.s.packet, sizeof(t.s.packet), 0, t.header_id++);
		qcom_iris_hfi_add(&w, property[i][0], HFI_HOST_FLAGS_NONE, property[i][1], HFI_PORT_NONE, t.packet_id++, &property[i][2], 4);
		if (op_send(NULL, t.s.packet, qcom_iris_hfi_size(&w))) {
			return EIO;
		}
	}
	return 0;
}

/* The bitstream side: properties, internal buffers, START. */
static int
start(void)
{
	struct clip *c = &t.c;
	const struct qcom_iris_buffer_query q = {.codec = c->codec, .src_width = c->width, .src_height = c->height, .num_vpp_pipe = VD_PIPES,
		.max_mbpf = 8192 * 4352 / 256};
	int r;

	NEXT("debug and power properties, session %u: OPEN", t.s.session_id);
	if ((r = system_properties()) || (r = qcom_iris_session_open(&t.s)) ||
	    /* pictures out as decoded, as VideoToolbox will want them (Linux iris 0293); the comparison takes either order */
	    (r = qcom_iris_session_set_cap(&t.s, QcomIrisCapOutputOrder, 1)) || (r = qcom_iris_decoder_set_format(&t.s, c->width, c->height)) ||
	    (r = buffers_make(t.in, VD_INPUTS, qcom_iris_buffer_size(&q, QcomIrisBufInput), QcomIrisBufInput))) {
		return r;
	}
	NEXT("the bitstream port: properties, internal buffers, START");
	if ((r = qcom_iris_decoder_start_input(&t.s))) {
		return r;
	}
	buffers_log();
	return 0;
}

/* The firmware has read the stream's headers: the picture side. */
static int
start_output(void)
{
	const struct qcom_iris_stream_info *i = &t.info;
	const uint32_t depth = t.c.bits << 16 | t.c.bits;
	int r;

	VLOG("the stream: coded %ux%u, crop %u,%u %ux%u, depth %#x, profile %u level %u, output %ux%u, at least %u of %u bytes", i->coded_width,
	    i->coded_height, i->crop_left, i->crop_top, i->crop_width, i->crop_height, i->bit_depth, i->profile, i->level, i->output_width,
	    i->output_height, i->output_min_count, i->output_size);
	if (!i->supported || i->crop_left || i->crop_top || i->crop_width != t.c.width || i->crop_height != t.c.height || i->bit_depth != depth ||
	    i->output_width < t.c.width || i->output_height < t.c.height || !i->output_min_count || i->output_min_count > VD_OUTPUTS ||
	    (uint64_t)stride_of() * i->output_height * 3 / 2 > i->output_size) {
		VLOG("not the clip's %ux%u of %u bits, or not a sane number of buffers", t.c.width, t.c.height, t.c.bits);
		return EIO;
	}
	NEXT("the picture port: properties, internal buffers at the stream's size, START");
	if ((r = buffers_make(t.out, i->output_min_count, i->output_size, QcomIrisBufOutput))) {
		return r;
	}
	t.outs = i->output_min_count;
	if ((r = qcom_iris_decoder_start_output(&t.s, i->output_width, i->output_height))) {
		return r;
	}
	buffers_log();
	NEXT("%u output buffers", t.outs);
	t.streaming = true;
	return 0;
}

/* The next arrived picture compared; its buffer goes back at the caller's next look. */
static void
compare(void)
{
	const uint32_t index = t.arrived[0];
	const struct qcom_iris_frame *f = &t.frame[index];
	const struct clip *c = &t.c;

	t.arrivals--;
	memmove(t.arrived, t.arrived + 1, t.arrivals);
	t.out_turn[index] = Ours;
	if (!f->data_size) {
		VLOG("an empty output buffer, flags %#x", f->hfi_flags);
		return;
	}
	const uint64_t begin = now_ns();
	const uint32_t crc = picture_crc(t.out[index]), place = t.pictures++;
	t.compare_ns += now_ns() - begin;
	if (f->timestamp >= c->units || t.seen >> f->timestamp & 1) {
		VLOG("picture %u: WRONG: unit %llu does not exist or came before", place, f->timestamp);
		failed(EIO);
		return;
	}
	const struct unit *u = &c->unit[f->timestamp];
	t.seen |= 1ull << f->timestamp;
	t.decode_order &= f->timestamp == place;
	t.display_order &= u->display == place;
	if (crc == u->crc) {
		t.right++;
		VLOG("picture %u: unit %llu, type %#x, crc %#010x right", place, f->timestamp, f->picture_type, crc);
		return;
	}
	uint32_t other = 0;
	while (other < c->units && c->unit[other].crc != crc) {
		other++;
	}
	if (other < c->units) {
		VLOG("picture %u: unit %llu, type %#x, crc %#010x WRONG, it is unit %u's", place, f->timestamp, f->picture_type, crc, other);
	} else {
		VLOG("picture %u: unit %llu, type %#x, flags %#x, crc %#010x WRONG, expected %#010x%s", place, f->timestamp, f->picture_type,
		    f->hfi_flags, crc, u->crc, f->error ? ", reported as damaged" : "");
	}
}

static int
decode(void)
{
	const struct clip *c = &t.c;
	const uint64_t begin = now_ns();
	uint32_t given = 0, quiet = 0;
	bool drained = false;
	int r = 0;

	NEXT("%u access units", c->units);
	while (!r && !t.err) {
		const bool any = pump();
		if (t.err || (t.last && !t.arrivals)) {
			break;
		}
		if (t.changed && !t.streaming) {
			r = start_output();
		}
		while (t.arrivals) {
			compare();
		}
		for (uint32_t i = 0; !r && !t.last && t.streaming && i < t.outs; i++) {
			if (t.out_turn[i] == Ours) {
				t.out_turn[i] = Theirs;
				r = qcom_iris_session_queue_output(&t.s, i, t.out[i]->iova, t.info.output_size);
			}
		}
		for (uint32_t i = 0; !r && given < c->units && i < VD_INPUTS; i++) {
			if (t.in_turn[i] == Ours) {
				const struct unit *u = &c->unit[given];
				if (u->bytes > t.in[i]->bytes) {
					VLOG("unit %u is larger than an input buffer", given);
					r = EFBIG;
					break;
				}
				memcpy(t.in[i]->cpu, c->file + u->offset, u->bytes);
				wuji_video_flush(t.in[i], 0, u->bytes);
				t.in_turn[i] = Theirs;
				r = qcom_iris_session_queue_input(&t.s, i, t.in[i]->iova, t.in[i]->bytes, 0, u->bytes, given++, 0);
			}
		}
		if (!r && given == c->units && t.streaming && !drained) {
			drained = true;
			NEXT("DRAIN");
			r = qcom_iris_decoder_drain(&t.s);
		}
		quiet = any ? 0 : quiet + 1;
		if (!r && (quiet >= VD_QUIET_MS || now_ns() - begin > VD_TOTAL_MS * 1000000ull)) {
			uint32_t in = 0, out = 0;
			for (uint32_t i = 0; i < VD_INPUTS; i++) {
				in += t.in_turn[i] == Theirs;
			}
			for (uint32_t i = 0; i < t.outs; i++) {
				out += t.out_turn[i] == Theirs;
			}
			VLOG("TIMEOUT: %u of %u units given, %s, the firmware holds %u inputs and %u outputs, %u pictures came", given, c->units,
			    !t.changed ? "no settings change" : t.last ? "last seen" : drained ? "drain asked for" : "streaming", in, out, t.pictures);
			wuji_video_autopsy();
			r = ETIMEDOUT;
		}
		if (!any) {
			IOSleep(1);
		}
	}
	return r;
}

/* Everything given back, whatever happened before: STOP on both ports where they run, CLOSE, the memory. */
static void
end(void)
{
	NEXT("STOP and CLOSE");
	if ((t.s.state == QcomIrisStreaming && qcom_iris_session_stop(&t.s, false)) ||
	    (t.s.state == QcomIrisInputStreaming && qcom_iris_session_stop(&t.s, true))) {
		failed(EIO);
	}
	t.closing = true;
	if (qcom_iris_session_close(&t.s)) {
		failed(EIO);
	}
	for (uint32_t i = 0; i < VD_OUTPUTS; i++) {
		if (t.out[i]) {
			buffer_free(t.out[i]);
		}
	}
	for (uint32_t i = 0; i < VD_INPUTS; i++) {
		if (t.in[i]) {
			buffer_free(t.in[i]);
		}
	}
	VLOG("memory: %u buffers, %llu KB; %u returned%s", t.made, t.made_bytes >> 10, t.returned,
	    t.made == t.returned ? "" : ", THE REST STAYS UNTIL THE REBOOT");
	if (t.made != t.returned) {
		wuji_video_lost();
		failed(EIO);
	}
}

int
wuji_video_decode(unsigned number)
{
	uint8_t *file = NULL;
	size_t size = 0;

	memset(&t, 0, sizeof(t));
	t.packet_id = 1;                        /* what the firmware says of its own accord has 0 */
	t.decode_order = t.display_order = true;
	int r = wuji_audio_file(kDir, kClips[number - 1], &file, &size);
	if (r) {
		VLOG("clip %u, %s: %d", number, kClips[number - 1], r);
		return r;
	}
	r = clip_read(&t.c, file, size);
	VLOG("CLIP %u, %s: %lu bytes, check %d, %ux%u, %u bits, %u units", number, kClips[number - 1], (unsigned long)size, r, t.c.width,
	    t.c.height, t.c.bits, t.c.units);
	if (r) {
		wuji_audio_file_free(file, size);
		return EINVAL;
	}
	const uint64_t begin = now_ns();
	qcom_iris_session_init(&t.s, &kOps, &t.header_id, &t.packet_id, wuji_video_session_id(), false, t.c.codec, VD_PIPES);
	r = start();
	if (!r) {
		r = decode();
	}
	const uint64_t ms = (now_ns() - begin) / 1000000;
	if (r) {
		failed(r < 0 ? -r : r);
	}
	if (!t.err && t.right != t.c.units) {
		failed(EIO);
	}
	end();
	wuji_audio_file_free(file, size);
	VLOG("CLIP %u: %u of %u pictures right, %u came, in %s order; %llu ms, %llu of them comparing: %s", number, t.right, t.c.units, t.pictures,
	    t.decode_order ? "decode" : t.display_order ? "display" : "NEITHER", ms, t.compare_ns / 1000000, t.err ? "FAILED" : "GOOD");
	return t.err;
}
