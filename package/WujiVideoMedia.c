/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * wuji's video core, step 3: decoding sessions for VideoToolbox's channel (WujiVideoMedia.h), on the OPPO port's iris code (qcom_iris/,
 * GPL-2.0-only, hence this file's licence) and WujiVideo.c's core. It stands where that port has IrisMedia.cpp, without its V4L2 shape:
 * there is one user, and he wants access units in and pictures out.
 *
 * The locks: WujiVideo.h. Two threads: the session's own, which makes all the calls, and the listener, which reads what the firmware says
 * and is there only as long as a session is. It looks every millisecond while something is awaited, every 10 while nothing is. A look
 * that finds nothing is some 8 reads of uncached memory and one of the SMMU, a sleep and a wake-up: 10 us at a guess, 1 % of one core
 * at a film's 60 pictures a second, whose own messages (2 a picture) add next to nothing.
 *
 * The end decides about the memory, as in the self test, but stricter: the picture port's STOP, the bitstream port's STOP and CLOSE have
 * to be answered, each within a second, and the SMMU has to let go of every page. Then it all goes back to the system. If one of them
 * fails, or the firmware reports a system error, or the SMMU a fault, the core is lost: nothing is returned, and nothing runs on it until
 * the reboot. A session the firmware itself has given up (a stream it does not take, a STOP it refuses) has no ports to stop: CLOSE alone decides then.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#undef ALIGN                                    /* of the BSD headers; the shim below them has Linux's */
#include <IOKit/IOLib.h>   // before the iris headers: their linux/types.h defines min and max only if nobody has
#include "QcomIrisSession.h"
#include "WujiVideo.h"
#include "WujiVideoMedia.h"

extern kern_return_t thread_terminate(thread_t);

#define VM_CONST __attribute__((section("__DATA_CONST,__const")))
#define VM_SESSIONS     1u              /* shortcut: one at a time, as wuji_video_claim() lends the core; more need a count there */
#define VM_INPUTS       4u              /* Linux's MIN_BUFFERS */
#define VM_OUTPUTS      32u
#define VM_PIPES        2u
#define VM_START_MS     1000u
#define VM_MBPF         (8192 * 4352 / 256)

enum turn {Ours, Theirs, Arrived, Taken};       /* a buffer is: free, the firmware's, back with something, looked at by the caller */
struct wuji_media {
	bool used, listening, quit;
	struct qcom_iris_session_ops ops;
	struct qcom_iris_session s;
	void (*wake)(void *);
	void *context;
	bool event;                             /* wake is due */
	bool started, changed, streaming, change_last, draining, last, closing;
	int err;                                /* the first thing that went wrong */
	uint32_t bits;
	struct wuji_video_buffer *in[VM_INPUTS], *out[VM_OUTPUTS];
	enum turn in_turn[VM_INPUTS], out_turn[VM_OUTPUTS];
	uint32_t outs;
	struct qcom_iris_frame frame[VM_OUTPUTS];
	uint8_t arrived[VM_OUTPUTS];            /* the arrived ones, oldest first */
	uint32_t arrivals;
	struct qcom_iris_stream_info info, next;        /* of the buffers there are, of the last change */
	uint64_t heard;                         /* when something went either way */
	uint32_t errors;                        /* log lines about them */
	uint32_t buffers, returned;             /* the system's memory it had, and how much of it went back */
	uint64_t bytes, returned_bytes;
};
static struct wuji_media media[VM_SESSIONS];
static uint32_t header_id, packet_id = 1;       /* the core's counters; what the firmware says of its own accord has 0 */
static bool leaving;                            /* the one who has the core is on the way out */

static uint64_t
now_ns(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}

static void
failed(struct wuji_media *m, int err)
{
	if (!m->err) {
		m->err = err;
	}
	m->event = true;
}

static void
lost(struct wuji_media *m, uint32_t error)
{
	wuji_video_autopsy();
	wuji_video_lost();
	qcom_iris_session_fail(&m->s, error);
	failed(m, EIO);
}

/* ---- the session's plumbing (struct qcom_iris_session_ops), with the core lock held ---- */
static int
buffer_make(struct wuji_media *m, uint32_t bytes, uint32_t kind, struct wuji_video_buffer **b)
{
	const int err = wuji_video_allocate(bytes, kind, b);
	if (!err) {
		m->buffers++;
		m->bytes += (*b)->bytes;
	}
	return err;
}

static void
buffer_free(struct wuji_media *m, struct wuji_video_buffer *b)
{
	const uint32_t bytes = b->bytes;
	wuji_video_release(b);
	if (!wuji_video_is_lost()) {
		m->returned++;
		m->returned_bytes += bytes;
	}
}

static int
op_send(__unused void *context, const void *message, uint32_t size)
{
	if (wuji_video_is_lost()) {
		return -EIO;
	}
	if (wuji_video_send(message, size)) {
		VLOG("the command queue takes nothing more: %s", wuji_video_name(qcom_iris_hfi_next(message, NULL)->type));
		wuji_video_lost();
		return -EIO;
	}
	return 0;
}

static int
op_allocate(void *context, uint32_t bytes, uint64_t *address, void **handle)
{
	struct wuji_video_buffer *b;
	const int err = buffer_make(context, bytes, 0, &b);
	if (err) {
		return -err;
	}
	*address = b->iova;
	*handle = b;
	return 0;
}
static void op_release(void *context, void *handle) {buffer_free(context, handle);}

/* The listener reads the answer: it gets the lock while this sleeps. Only STOP and CLOSE are waited for. If none comes the core is lost
 * here, not in the caller: qcom_iris_session_close() gives the internal buffers back whatever the answer. */
static bool
op_wait(void *context, struct qcom_iris_session *s, unsigned milliseconds)
{
	const uint64_t until = now_ns() + milliseconds * 1000000ull;
	while (!s->responded && !wuji_video_is_lost() && now_ns() < until) {
		wuji_video_unlock();
		IOSleep(1);
		wuji_video_lock();
	}
	if (!s->responded && !wuji_video_is_lost()) {
		VLOG("NO ANSWER to %s", wuji_video_name(s->awaited));
		lost(context, HFI_SYSTEM_ERROR_BEGIN);
	}
	return s->responded && !wuji_video_is_lost();
}

static void
nonsense(struct wuji_media *m, const char *what, const struct qcom_iris_frame *f)
{
	VLOG("the firmware returns %s %u at %#llx, %u + %u bytes: not one it has", what, f->index, f->device_addr, f->data_offset, f->data_size);
	failed(m, EIO);
}

/* The error flag is not looked at (Linux iris 0279: with the last picture's, every input comes back flagged). */
static void
op_input_done(void *context, __unused struct qcom_iris_session *s, const struct qcom_iris_frame *f)
{
	struct wuji_media *m = context;
	if (f->index >= VM_INPUTS || !m->in[f->index] || m->in_turn[f->index] != Theirs || f->device_addr != m->in[f->index]->iova) {
		nonsense(m, "input", f);
		return;
	}
	m->in_turn[f->index] = Ours;
	m->event = true;
}

static void
op_output_done(void *context, __unused struct qcom_iris_session *s, const struct qcom_iris_frame *f)
{
	struct wuji_media *m = context;
	if (f->index >= m->outs || m->out_turn[f->index] != Theirs || f->device_addr != m->out[f->index]->iova || f->data_offset ||
	    (f->data_size && f->data_size != m->info.output_size)) {
		nonsense(m, "output", f);
		return;
	}
	m->out_turn[f->index] = Arrived;
	m->frame[f->index] = *f;
	m->arrived[m->arrivals++] = (uint8_t)f->index;  /* each buffer once at most: it fits */
	m->last |= (f->hfi_flags & HFI_BUF_FW_FLAG_LAST) != 0;
	m->change_last |= (f->hfi_flags & HFI_BUF_FW_FLAG_PSC_LAST) != 0;
	m->event = true;
}

static void
op_settings_change(void *context, __unused struct qcom_iris_session *s, const struct qcom_iris_stream_info *info)
{
	struct wuji_media *m = context;
	m->next = *info;
	m->changed = true;
	m->change_last = false;                 /* the last picture before this change is still to come */
	m->event = true;
}

static void
op_failed(void *context, __unused struct qcom_iris_session *s, uint32_t error)
{
	VLOG("session %u FAILED: %#x %s", s->session_id, error, wuji_video_name(error));
	failed(context, EIO);
}

/* ---- the listener ---- */
static void
firmware_log(struct wuji_media *m)
{
	const uint32_t *w;
	int n;
	for (unsigned k = 0; k < 64 && (n = wuji_video_receive(true, &w)) > 0; k++) {
		if (w[1] & 3 && m->errors++ < 20) {     /* levels 1 and 2: errors and fatal ones */
			char text[120];
			wuji_video_fw_text(w, n, text, sizeof(text));
			VLOG("fw %#x: %s", w[1], text);
		}
	}
}

/* One message, to the session it names. */
static void
hear(struct wuji_media *m, const uint32_t *w)
{
	const struct qcom_iris_hfi_header *h = (const void *)w;
	uint32_t system = 0;
	for (const struct qcom_iris_hfi_packet *p = qcom_iris_hfi_next(w, NULL); p; p = qcom_iris_hfi_next(w, p)) {
		if (p->flags & HFI_FW_FLAGS_SYSTEM_ERROR || (p->type > HFI_SYSTEM_ERROR_BEGIN && p->type < HFI_SYSTEM_ERROR_END)) {
			system = p->type;
		}
		if (h->session_id != m->s.session_id) {
			continue;
		}
		if (p->flags & HFI_FW_FLAGS_SESSION_ERROR && m->errors++ < 20) {
			VLOG("the firmware reports %#x %s, port %u, packet %u", p->type, wuji_video_name(p->type), p->port, p->packet_id);
		}
		m->started |= p->type == HFI_CMD_START && p->port == HFI_PORT_BITSTREAM && p->flags & HFI_FW_FLAGS_SUCCESS;
		if (p->type == HFI_CMD_CLOSE && !(p->flags & HFI_FW_FLAGS_SUCCESS) && !m->s.responded) {
			VLOG("CLOSE REFUSED");
			wuji_video_lost();
		}
	}
	if (system) {
		VLOG("the firmware reports the system error %#x %s", system, wuji_video_name(system));
		firmware_log(m);
		lost(m, system);
	} else if (h->session_id == m->s.session_id) {
		m->heard = now_ns();
		qcom_iris_session_handle(&m->s, w);
	}
}

static void
pump(struct wuji_media *m)
{
	const uint32_t *w;
	int n;
	for (unsigned k = 0; k < 64 && !wuji_video_is_lost() && (n = wuji_video_receive(false, &w)) != 0; k++) {
		if (n < 0) {
			VLOG("the message queue makes no sense");
			lost(m, HFI_SYSTEM_ERROR_BEGIN);
		} else if (!qcom_iris_hfi_valid(w, 4 * (uint32_t)n)) {
			VLOG("a message of %d words, %#x bytes by its header: not understood", n, w[0]);
			failed(m, EIO);
		} else {
			hear(m, w);
		}
	}
	if (!wuji_video_is_lost()) {
		firmware_log(m);
		if (wuji_video_faulted()) {
			lost(m, HFI_SYSTEM_ERROR_BEGIN);
		}
	}
}

static void
listener(void *parameter, __unused wait_result_t result)
{
	struct wuji_media *m = parameter;
	for (;;) {
		wuji_video_lock();
		if (m->quit) {
			break;
		}
		pump(m);
		const bool event = m->event;
		bool awaited = !m->started || m->draining || m->closing;
		for (uint32_t i = 0; i < VM_INPUTS; i++) {
			awaited |= m->in_turn[i] == Theirs;
		}
		m->event = false;
		wuji_video_unlock();
		if (event) {
			m->wake(m->context);
		}
		IOSleep(awaited ? 1 : 10);
	}
	m->listening = false;
	wuji_video_unlock();
	(void)thread_terminate(current_thread());
}

/* ---- the session's own thread ---- */
/* Debug output and the power collapse between pictures: the firmware's own switches, no answer expected. Linux sends the second. */
static int
system_properties(struct wuji_media *m)
{
	static const uint32_t property[3][3] VM_CONST = {
		{0x0300000a, HFI_PAYLOAD_U32_ENUM, 0},          /* HFI_PROP_DEBUG_CONFIG: into the queue, no interrupt */
		{0x0300000b, HFI_PAYLOAD_U32_ENUM, 1 | 2},      /* HFI_PROP_DEBUG_LOG_LEVEL: error, fatal */
		{HFI_PROP_INTRA_FRAME_POWER_COLLAPSE, HFI_PAYLOAD_U32, 1},
	};
	for (unsigned i = 0; i < 3; i++) {
		struct qcom_iris_hfi_writer w;
		qcom_iris_hfi_begin(&w, m->s.packet, sizeof(m->s.packet), 0, header_id++);
		qcom_iris_hfi_add(&w, property[i][0], HFI_HOST_FLAGS_NONE, property[i][1], HFI_PORT_NONE, packet_id++, &property[i][2], 4);
		if (op_send(NULL, m->s.packet, qcom_iris_hfi_size(&w))) {
			return EIO;
		}
	}
	return 0;
}

static int
start(struct wuji_media *m, const struct wuji_media_format *f)
{
	const struct qcom_iris_buffer_query q = {.codec = m->s.codec, .src_width = f->width, .src_height = f->height,
		.dst_width = (f->width + 127) & ~127u, .dst_height = (f->height + 31) & ~31u, .ten_bit = f->bits > 8, .num_vpp_pipe = VM_PIPES,
		.max_mbpf = VM_MBPF};
	int r;

	/* The pictures' memory is only asked for when the stream's headers are read, too late for the program to decode it another way. So a
	 * look now, at what 4K took on the tablet: 7 pictures out and 7 kept, and half as much for the rest. */
	if (!wuji_video_room(21ull * qcom_iris_buffer_size(&q, QcomIrisBufOutput))) {
		VLOG("no memory for %ux%u of %u bits", f->width, f->height, f->bits);
		return ENOMEM;
	}
	NEXT("session %u: OPEN", m->s.session_id);
	if ((r = system_properties(m)) || (r = qcom_iris_session_open(&m->s)) ||
	    (r = qcom_iris_session_set_cap(&m->s, QcomIrisCapOutputOrder, 1)) ||        /* as decoded: VideoToolbox puts them in order */
	    (r = qcom_iris_decoder_set_format(&m->s, f->width, f->height))) {
		return r;
	}
	for (uint32_t i = 0; i < VM_INPUTS; i++) {
		if ((r = buffer_make(m, qcom_iris_buffer_size(&q, QcomIrisBufInput), QcomIrisBufInput, &m->in[i]))) {
			return r;
		}
	}
	NEXT("session %u: the bitstream port's START", m->s.session_id);
	return qcom_iris_decoder_start_input(&m->s);
}

int
wuji_media_open(const struct wuji_media_format *f, uint64_t deadline, void (*wake)(void *), void *context, struct wuji_media **out)
{
	struct wuji_media *m = media;
	thread_t thread;
	bool wait;
	int r;

	*out = NULL;
	while (wait = __atomic_load_n(&leaving, __ATOMIC_ACQUIRE), (r = wuji_video_claim()) == EBUSY && wait && now_ns() < deadline) {
		IOSleep(2);
	}
	if (r) {
		return r;
	}
	wuji_video_lock();
	memset(m, 0, sizeof(*m));
	m->used = m->listening = true;
	m->wake = wake;
	m->context = context;
	m->bits = f->bits;
	m->ops = (struct qcom_iris_session_ops){m, op_send, op_allocate, op_release, op_wait, NULL, op_input_done, op_output_done,
		op_settings_change, op_failed};
	qcom_iris_session_init(&m->s, &m->ops, &header_id, &packet_id, wuji_video_session_id(), false,
	    f->hevc ? QcomIrisCodecHevc : QcomIrisCodecH264, VM_PIPES);
	if (kernel_thread_start(listener, m, &thread) != KERN_SUCCESS) {
		m->used = m->listening = false;
		wuji_video_unlock();
		wuji_video_unclaim();
		return ENOMEM;
	}
	thread_deallocate(thread);
	r = start(m, f);
	const uint64_t until = MIN(deadline, now_ns() + VM_START_MS * 1000000ull);
	while (!r && !(r = m->err) && !m->started) {
		if (now_ns() >= until) {
			VLOG("NO ANSWER to START");
			r = ETIMEDOUT;
			break;
		}
		wuji_video_unlock();
		IOSleep(1);
		wuji_video_lock();
	}
	wuji_video_unlock();
	if (r) {
		wuji_media_close(m);
		return r < 0 ? -r : r;
	}
	*out = m;
	return 0;
}

void
wuji_media_leave(__unused struct wuji_media *m)
{
	__atomic_store_n(&leaving, true, __ATOMIC_RELEASE);
}

/* STOP on both ports where they run, CLOSE, and the memory: the order decides who may still write where. */
void
wuji_media_close(struct wuji_media *m)
{
	wuji_media_leave(m);
	wuji_video_lock();
	m->closing = true;
	if (!wuji_video_is_lost() && m->s.state != QcomIrisDeinit) {
		NEXT("session %u: STOP and CLOSE", m->s.session_id);
	}
	for (unsigned input = 0; input < 2; input++) {
		if (!wuji_video_is_lost() && m->s.state == (input ? QcomIrisInputStreaming : QcomIrisStreaming)) {
			(void)qcom_iris_session_stop(&m->s, input);     /* refused: CLOSE decides about all of it */
		}
	}
	if (qcom_iris_session_close(&m->s) && !wuji_video_is_lost()) {
		lost(m, HFI_SYSTEM_ERROR_BEGIN);
	}
	for (uint32_t i = 0; i < VM_OUTPUTS; i++) {
		if (m->out[i]) {
			buffer_free(m, m->out[i]);
		}
	}
	for (uint32_t i = 0; i < VM_INPUTS; i++) {
		if (m->in[i]) {
			buffer_free(m, m->in[i]);
		}
	}
	/* The listener reads registers: it is gone before the core may be switched off. It never waits for more than the lock. */
	m->quit = true;
	while (m->listening) {
		wuji_video_unlock();
		IOSleep(1);
		wuji_video_lock();
	}
	m->used = false;
	VLOG("session %u: memory: %u buffers of %llu KB; RETURNED %u of %llu KB; SEALED %u of %llu KB%s", m->s.session_id, m->buffers,
	    m->bytes >> 10, m->returned, m->returned_bytes >> 10, m->buffers - m->returned, (m->bytes - m->returned_bytes) >> 10,
	    wuji_video_is_lost() ? ": THE CORE IS LOST until the reboot" : "");
	wuji_video_unlock();
	wuji_video_unclaim();
	__atomic_store_n(&leaving, false, __ATOMIC_RELEASE);
}

/* Every free buffer to the firmware, unless it has said that no more pictures come before something else happens. */
static int
outputs_give(struct wuji_media *m)
{
	int r = 0;
	for (uint32_t i = 0; !r && m->streaming && !m->last && !(m->changed && m->change_last) && i < m->outs; i++) {
		if (m->out_turn[i] == Ours) {
			m->out_turn[i] = Theirs;
			r = qcom_iris_session_queue_output(&m->s, i, m->out[i]->iova, m->info.output_size);
		}
	}
	return r;
}

static uint32_t stride_of(const struct wuji_media *m) {return m->bits > 8 ? (m->info.output_width * 2 + 255) & ~255u : (m->info.output_width + 127) & ~127u;}

/* The picture side as the stream's headers want it; what there was for the headers before goes first. */
static int
picture_side(struct wuji_media *m)
{
	const uint32_t depth = m->bits << 16 | m->bits;
	int r;

	if (m->streaming) {
		NEXT("session %u: the stream changes: the picture port's STOP", m->s.session_id);
		if (qcom_iris_session_stop(&m->s, false)) {
			return EIO;                     /* no answer: the core is lost by now; refused: the firmware may have the buffers until CLOSE */
		}
		m->streaming = false;
		m->arrivals = 0;
		for (uint32_t i = 0; i < m->outs; i++) {
			buffer_free(m, m->out[i]);
			m->out[i] = NULL;
			m->out_turn[i] = Ours;
		}
		m->outs = 0;
	}
	m->changed = m->change_last = false;
	m->info = m->next;
	const struct qcom_iris_stream_info *i = &m->info;
	VLOG("session %u: %ux%u in %ux%u, depth %#x, %u buffers of %u bytes", m->s.session_id, i->crop_width, i->crop_height, i->output_width,
	    i->output_height, i->bit_depth, i->output_min_count, i->output_size);
	if (!i->supported || i->bit_depth != depth || !i->crop_width || !i->crop_height || i->output_width > 8192 || i->output_height > 8192 ||
	    (uint64_t)i->crop_left + i->crop_width > i->output_width || (uint64_t)i->crop_top + i->crop_height > i->output_height ||
	    !i->output_min_count || i->output_min_count > VM_OUTPUTS || (uint64_t)stride_of(m) * i->output_height * 3 / 2 > i->output_size) {
		VLOG("not what was asked for, or not a sane number of buffers");
		return ENOTSUP;
	}
	for (uint32_t n = 0; n < i->output_min_count; n++) {
		if ((r = buffer_make(m, i->output_size, QcomIrisBufOutput, &m->out[n]))) {
			return r;
		}
	}
	m->outs = i->output_min_count;
	NEXT("session %u: the picture port's START", m->s.session_id);
	if ((r = qcom_iris_decoder_start_output(&m->s, i->output_width, i->output_height))) {
		return r;
	}
	m->streaming = true;
	return outputs_give(m);
}

int
wuji_media_step(struct wuji_media *m, uint32_t *news, struct wuji_media_format *f)
{
	*news = 0;
	wuji_video_lock();
	int r = wuji_video_is_lost() ? EIO : m->err;
	if (!r && !m->arrivals) {
		if (m->changed && (!m->streaming || m->change_last)) {
			r = picture_side(m);
			*news = WujiMediaResized;
			m->heard = now_ns();
		} else if (m->last) {
			m->last = m->draining = false;
			*news = WujiMediaDrained;
			if (!(r = qcom_iris_decoder_resume(&m->s))) {
				r = outputs_give(m);
			}
		}
	}
	if (r) {
		r = r < 0 ? -r : r;
		failed(m, r);
	}
	*f = (struct wuji_media_format){m->s.codec == QcomIrisCodecHevc, m->info.crop_width, m->info.crop_height, m->bits};
	wuji_video_unlock();
	return r;
}

bool
wuji_media_picture(struct wuji_media *m, struct wuji_media_picture *p)
{
	wuji_video_lock();
	if (!m->arrivals || m->err || wuji_video_is_lost()) {
		wuji_video_unlock();
		return false;
	}
	const uint32_t index = m->arrived[0];
	m->arrivals--;
	memmove(m->arrived, m->arrived + 1, m->arrivals);
	m->out_turn[index] = Taken;
	const struct qcom_iris_frame f = m->frame[index];
	const struct wuji_video_buffer *b = m->out[index];
	const struct qcom_iris_stream_info *i = &m->info;
	const uint32_t stride = stride_of(m), sample = m->bits > 8 ? 2 : 1, size = i->output_size;
	const uint64_t luma = (uint64_t)i->crop_top * stride + (uint64_t)i->crop_left * sample;
	const uint64_t chroma = ((uint64_t)i->output_height + i->crop_top / 2) * stride + (uint64_t)(i->crop_left & ~1u) * sample;
	wuji_video_unlock();

	*p = (struct wuji_media_picture){f.timestamp, NULL, NULL, stride, index, f.error};
	if (f.data_size) {
		wuji_video_flush(b, 0, size);   /* what the caches still have of the buffer's last picture */
		p->luma = b->cpu + luma;
		p->chroma = b->cpu + chroma;
	}
	return true;
}

void
wuji_media_picture_done(struct wuji_media *m, uint32_t index)
{
	wuji_video_lock();
	m->out_turn[index] = Ours;
	if (!m->err && !wuji_video_is_lost() && outputs_give(m)) {
		failed(m, EIO);
	}
	wuji_video_unlock();
}

int
wuji_media_input_space(struct wuji_media *m, uint8_t **cpu, uint32_t *capacity)
{
	int index = -1;
	wuji_video_lock();
	for (uint32_t i = 0; index < 0 && !m->err && !wuji_video_is_lost() && !m->draining && i < VM_INPUTS; i++) {
		if (m->in_turn[i] == Ours) {
			index = (int)i;
			*cpu = m->in[i]->cpu;
			*capacity = m->in[i]->bytes;
		}
	}
	wuji_video_unlock();
	return index;
}

int
wuji_media_input(struct wuji_media *m, uint32_t index, uint32_t bytes, uint64_t tag)
{
	wuji_video_flush(m->in[index], 0, bytes);
	wuji_video_lock();
	int r = wuji_video_is_lost() ? EIO : m->err;
	if (!r) {
		m->in_turn[index] = Theirs;
		m->heard = now_ns();
		r = qcom_iris_session_queue_input(&m->s, index, m->in[index]->iova, m->in[index]->bytes, 0, bytes, tag, 0);
	}
	if (r) {
		r = r < 0 ? -r : r;
		failed(m, r);
	}
	wuji_video_unlock();
	return r;
}

int
wuji_media_drain(struct wuji_media *m)
{
	wuji_video_lock();
	int r = wuji_video_is_lost() ? EIO : m->err;
	if (!r && (!m->streaming || m->changed || m->draining)) {
		r = EAGAIN;
	}
	if (!r) {
		m->draining = true;
		m->heard = now_ns();
		if ((r = -qcom_iris_decoder_drain(&m->s))) {
			failed(m, r);
		}
	}
	wuji_video_unlock();
	return r;
}

uint64_t
wuji_media_quiet(struct wuji_media *m)
{
	wuji_video_lock();
	const uint64_t heard = m->heard;
	wuji_video_unlock();
	return (now_ns() - heard) / 1000000;
}
