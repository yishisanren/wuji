/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * wuji's video core, step 3: decoding sessions for VideoToolbox's channel (WujiVideoMedia.h), on the OPPO port's iris code (qcom_iris/,
 * GPL-2.0-only, hence this file's licence) and WujiVideo.c's core. It stands where that port has IrisMedia.cpp, without its V4L2 shape:
 * its users want access units in and pictures out. Up to WUJI_VIDEO_SESSIONS of them at once, and none sees anything of the others.
 *
 * The locks: WujiVideo.h. Each session has a thread of its own, which makes all its calls. The firmware has one queue of messages for
 * all, so one receiver reads it, gives each to the session it names and wakes that; it is there only as long as a session is, and none
 * leaves the core before it has gone. It looks every millisecond while something is awaited, every 10 while nothing is. A look that finds
 * nothing is some 8 reads of uncached memory and one of the SMMU, a sleep and a wake-up: 10 us at a guess, 1 % of one core at a film's 60
 * pictures a second, whose own messages (2 a picture) add next to nothing.
 *
 * The end decides about the memory, as in the self test, but stricter: the picture port's STOP, the bitstream port's STOP and CLOSE have
 * to be answered, each within a second, and the SMMU has to let go of every page. Then it all goes back to the system. A session the
 * firmware itself has given up (a stream it does not take, a STOP it refuses) has no ports to stop: CLOSE alone decides then.
 *
 * What goes wrong with one session ends that session. If the firmware does not answer its STOP or CLOSE its memory is sealed: it may still
 * be written to, so it stays where it is; the others decode on, no new one begins, and when the last is gone the core is lost. A system
 * error, a fault of the SMMU, a queue that makes no sense or takes nothing more, a page the SMMU does not let go of: the core is lost at
 * once, for all of them. Lost: nothing is returned, and nothing runs on it until the reboot. A message that names nobody who is there is
 * counted and dropped, whatever is in it.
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
#define VM_SESSIONS     WUJI_VIDEO_SESSIONS
#define VM_INPUTS       4u              /* Linux's MIN_BUFFERS */
#define VM_OUTPUTS      32u
#define VM_PIPES        2u
#define VM_START_MS     1000u
#define VM_MBPF         (8192 * 4352 / 256)
#define VM_MOST         18u             /* pictures: the 16 either standard keeps at most, and 2 more, as the firmware asks for (4K: 8 for 6) */
#define VM_TELL_NS      (60 * NSEC_PER_SEC)     /* so often several sessions say how much they decode, */
#define VM_TELLS        60u             /* and no more than that: the log has only so many lines */

/* As NEXT(), but the other sessions go on meanwhile. */
#define PAUSE(format, ...) do { \
	NEXT_LINE(format, ##__VA_ARGS__); \
	if (wuji_video_runs <= VI_SLOW_RUNS) { \
		wuji_video_unlock(); \
		IOSleep(50); \
		wuji_video_lock(); \
	} \
} while (0)

enum turn {Ours, Theirs, Arrived, Taken};       /* a buffer is: free, the firmware's, back with something, looked at by the caller */
struct wuji_media {
	bool used;
	bool leaving;                           /* on the way out: it still decodes a little, but counts no more */
	bool waking;                            /* the receiver is in wake(), without the lock */
	bool sealed;                            /* the firmware did not let go of the memory: it stays, and nothing more is said to it */
	struct qcom_iris_session_ops ops;
	struct qcom_iris_session s;
	void (*wake)(void *);
	void *context;
	const bool *cancel;                     /* its user wants no more of it */
	bool event;                             /* wake is due */
	bool started, changed, streaming, change_last, draining, last;
	int err;                                /* the first thing that went wrong */
	uint32_t bits, pixels;                  /* of a sample; of a picture, as it is coded */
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
/* All under the core lock. A session's place here is that of its claim. */
static struct wuji_media media[VM_SESSIONS];
static uint32_t header_id, packet_id = 1;       /* the core's counters; what the firmware says of its own accord has 0 */
static uint32_t leaving;                        /* so many are on the way out */
static bool listening;                          /* there is a receiver */
static bool prepared;                           /* the firmware has its system_properties() */
static bool several;                            /* there were two or more, or would have been, and somebody is still there: the log tells */
static uint32_t strays, firmware_lines;         /* messages for nobody; lines of the firmware's log */
static struct {uint64_t slot, pixels[8], most, told; uint32_t tells;} rate;     /* what was decoded in the last second, by eighths of one */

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

static bool gone(const struct wuji_media *m) {return m->sealed || wuji_video_is_lost();}
/* Why it may not go on with the buffers it is making; to be asked again whenever the lock was free. EAGAIN: the stream has changed. */
static int
over(const struct wuji_media *m)
{
	return gone(m) ? EIO : m->err ? m->err : __atomic_load_n(m->cancel, __ATOMIC_ACQUIRE) ? ECANCELED : m->changed ? EAGAIN : 0;
}

/* The core, for all of them. */
static void
lost(uint32_t error)
{
	wuji_video_autopsy();
	wuji_video_lost();
	for (unsigned i = 0; i < VM_SESSIONS; i++) {
		if (media[i].used) {
			qcom_iris_session_fail(&media[i].s, error);
			failed(&media[i], EIO);
		}
	}
}

/* The firmware does not answer for one session: that one's memory. */
static void
seal(struct wuji_media *m)
{
	wuji_video_autopsy();
	m->sealed = true;
	wuji_video_seal();
	qcom_iris_session_fail(&m->s, HFI_SYSTEM_ERROR_BEGIN);
	failed(m, EIO);
}

/* Those that decode or are about to. */
static unsigned
sessions(void)
{
	unsigned n = 0;
	for (unsigned i = 0; i < VM_SESSIONS; i++) {
		n += media[i].used && !media[i].leaving;
	}
	return n;
}

/* The clock and the way to memory for the sessions there are: WUJI_VIDEO_RATE pictures a second of each are written, read as references
 * and copied, 6 bytes a pixel, 10 of 10 bits. Nobody says how many it will be; what they are is logged. Not 0: there is no more to be had,
 * and whoever asked for it has to go. What does not come down is asked for three times, and again with the next change. */
static int
balance(void)
{
	several |= sessions() > 1;
#if WUJI_VIDEO_FAST
	for (unsigned told = 0, failures = 0; failures < 3;) {
		uint64_t pixels = 0, traffic = 0;
		for (unsigned i = 0; i < VM_SESSIONS; i++) {
			if (media[i].used && !media[i].leaving && sessions() > 1) {
				pixels += media[i].pixels * (uint64_t)WUJI_VIDEO_RATE;
				traffic += media[i].pixels * (uint64_t)WUJI_VIDEO_RATE * (media[i].bits > 8 ? 10 : 6);
			}
		}
		if (!wuji_video_load_due(pixels / 256, traffic)) {
			break;
		}
		if (!told++) {
			PAUSE("the load of %u sessions", sessions());   /* and look again */
			continue;
		}
		const int r = wuji_video_load(pixels / 256, traffic);
		if (r && r != EAGAIN) {
			return r;
		}
		failures += r != 0;
		wuji_video_unlock();
		IOSleep(r ? 20 : 1);
		wuji_video_lock();
	}
#endif
	return 0;
}

static uint64_t
rate_add(uint64_t pixels)
{
	const uint64_t slot = now_ns() / (NSEC_PER_SEC / 8);
	uint64_t sum = 0;
	for (uint64_t k = MIN(slot - rate.slot, 8); k; k--) {
		rate.pixels[(slot - k + 1) % 8] = 0;
	}
	rate.slot = slot;
	rate.pixels[slot % 8] += pixels;
	for (unsigned i = 0; i < 8; i++) {
		sum += rate.pixels[i];
	}
	rate.most = MAX(rate.most, sum);
	return sum;
}

static void
rate_tell(void)
{
	const uint64_t sum = rate_add(0);
	VLOG("load: %u sessions, %llu million pixels in the last second, %llu at most", sessions() + leaving, sum / 1000000, rate.most / 1000000);
	rate.most = 0;
	rate.told = now_ns();
}

/* ---- the session's plumbing (struct qcom_iris_session_ops), with the core lock held ---- */
static int
buffer_make(struct wuji_media *m, uint32_t bytes, uint32_t kind, struct wuji_video_buffer **b)
{
	int err = over(m);                      /* of the last time that the lock was free: this one lets go of it, too */
	if (!err && !(err = wuji_video_allocate((unsigned)(m - media), bytes, kind, b))) {
		m->buffers++;
		m->bytes += (*b)->bytes;
	}
	return err;
}

static void
buffer_free(struct wuji_media *m, struct wuji_video_buffer *b)
{
	const uint32_t bytes = b->bytes;
	if (m->sealed) {
		return;
	}
	wuji_video_release(b);
	if (!wuji_video_is_lost()) {
		m->returned++;
		m->returned_bytes += bytes;
	}
}

static void
outputs_free(struct wuji_media *m)
{
	for (uint32_t i = 0; i < VM_OUTPUTS; i++) {
		if (m->out[i]) {
			buffer_free(m, m->out[i]);
			m->out[i] = NULL;
			m->out_turn[i] = Ours;
		}
	}
	m->outs = 0;
}

static int
op_send(void *context, const void *message, uint32_t size)
{
	const struct wuji_media *m = context;
	const uint32_t type = qcom_iris_hfi_next(message, NULL)->type;
	/* One that has failed only stops and closes, whenever the lock was free for that to be read. */
	if (gone(m) || (m->err && type != HFI_CMD_STOP && type != HFI_CMD_CLOSE)) {
		return -EIO;
	}
	if (wuji_video_send(message, size)) {
		VLOG("the command queue takes nothing more: %s", wuji_video_name(type));
		wuji_video_lost();
		return -EIO;
	}
	return 0;
}

static void pump(void);
static int
op_allocate(void *context, uint32_t bytes, uint64_t *address, void **handle)
{
	struct wuji_video_buffer *b;
	const int err = buffer_make(context, bytes, 0, &b);
	if (err) {
		return -err;
	}
	pump();                                 /* the settings it is for may have changed meanwhile, and nobody has read it */
	*address = b->iova;
	*handle = b;
	return 0;
}
static void op_release(void *context, void *handle) {buffer_free(context, handle);}

/* The receiver reads the answer: it gets the lock while this sleeps. Only STOP and CLOSE are waited for. If none comes the session is
 * sealed here, not in the caller: qcom_iris_session_close() gives the internal buffers back whatever the answer. */
static bool
op_wait(void *context, struct qcom_iris_session *s, unsigned milliseconds)
{
	const uint64_t until = now_ns() + milliseconds * 1000000ull;
	while (!s->responded && !gone(context) && now_ns() < until) {
		wuji_video_unlock();
		IOSleep(1);
		wuji_video_lock();
	}
	if (!s->responded && !gone(context)) {
		VLOG("NO ANSWER to %s", wuji_video_name(s->awaited));
		seal(context);
	}
	return s->responded && !gone(context);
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
	if (f->data_size) {
		(void)rate_add(m->pixels);
	}
	m->last |= (f->hfi_flags & HFI_BUF_FW_FLAG_LAST) != 0;
	m->change_last |= (f->hfi_flags & HFI_BUF_FW_FLAG_PSC_LAST) != 0;
	m->event = true;
}

static void
op_settings_change(void *context, __unused struct qcom_iris_session *s, const struct qcom_iris_stream_info *info)
{
	struct wuji_media *m = context;
	m->next = *info;
	m->change_last &= m->changed;           /* the last picture before this change is still to come, or was the last one's before, too */
	m->changed = true;
	m->event = true;
}

static void
op_failed(void *context, __unused struct qcom_iris_session *s, uint32_t error)
{
	VLOG("session %u FAILED: %#x %s", s->session_id, error, wuji_video_name(error));
	failed(context, EIO);
}

/* ---- the receiver ---- */
static void
firmware_log(void)
{
	const uint32_t *w;
	int n;
	for (unsigned k = 0; k < 64 && (n = wuji_video_receive(true, &w)) > 0; k++) {
		if (w[1] & 3 && firmware_lines++ < 20) {        /* levels 1 and 2: errors and fatal ones */
			char text[120];
			wuji_video_fw_text(w, n, text, sizeof(text));
			VLOG("fw %#x: %s", w[1], text);
		}
	}
}

/* Whom the firmware means. */
static struct wuji_media *
named(uint32_t id)
{
	for (unsigned i = 0; i < VM_SESSIONS; i++) {
		if (media[i].used && media[i].s.session_id == id) {
			return &media[i];
		}
	}
	return NULL;
}

/* One message, to the session it names. */
static void
hear(const uint32_t *w)
{
	const struct qcom_iris_hfi_header *h = (const void *)w;
	struct wuji_media *m = named(h->session_id);
	uint32_t system = 0;
	for (const struct qcom_iris_hfi_packet *p = qcom_iris_hfi_next(w, NULL); p; p = qcom_iris_hfi_next(w, p)) {
		if (p->flags & HFI_FW_FLAGS_SYSTEM_ERROR || (p->type > HFI_SYSTEM_ERROR_BEGIN && p->type < HFI_SYSTEM_ERROR_END)) {
			system = p->type;
		}
		if (!m) {
			continue;
		}
		if (p->flags & HFI_FW_FLAGS_SESSION_ERROR && m->errors++ < 20) {
			VLOG("the firmware reports %#x %s, port %u, packet %u", p->type, wuji_video_name(p->type), p->port, p->packet_id);
		}
		m->started |= p->type == HFI_CMD_START && p->port == HFI_PORT_BITSTREAM && p->flags & HFI_FW_FLAGS_SUCCESS;
		if (p->type == HFI_CMD_CLOSE && !(p->flags & HFI_FW_FLAGS_SUCCESS) && !m->s.responded) {
			VLOG("CLOSE REFUSED");
			m->sealed = true;
			wuji_video_seal();
		}
	}
	if (system) {
		VLOG("the firmware reports the system error %#x %s", system, wuji_video_name(system));
		firmware_log();
		lost(system);
	} else if (m) {
		m->heard = now_ns();
		qcom_iris_session_handle(&m->s, w);
	} else if (h->session_id) {
		strays++;                       /* late, for a session that is closed; 0 is the firmware's own */
	}
}

static void
pump(void)
{
	const uint32_t *w;
	int n;
	for (unsigned k = 0; k < 64 && !wuji_video_is_lost() && (n = wuji_video_receive(false, &w)) != 0; k++) {
		if (n < 0) {
			VLOG("the message queue makes no sense");
			lost(HFI_SYSTEM_ERROR_BEGIN);
		} else if (!qcom_iris_hfi_valid(w, 4 * (uint32_t)n)) {
			/* Whose it was: his whom it names. If it names nobody who is there it is nobody's, even when there is only one: that one's
			 * own would have his name, and if it was his after all he waits for it and times out. */
			struct wuji_media *m = n > 1 ? named(w[1]) : NULL;
			if (m || strays < 20) {
				VLOG("a message of %d words, %#x bytes by its header, for session %u: not understood%s", n, w[0], n > 1 ? w[1] : 0,
				    m ? "" : ", dropped");
			}
			if (m) {
				failed(m, EIO);
			} else {
				strays++;
			}
		} else {
			hear(w);
		}
	}
	if (!wuji_video_is_lost()) {
		firmware_log();
		if (wuji_video_faulted()) {
			lost(HFI_SYSTEM_ERROR_BEGIN);
		}
	}
}

/* Started by the first session, gone after the last. Whoever finds nobody there says so with the lock held and touches nothing after it:
 * a session that comes then starts another. */
static void
receiver(__unused void *parameter, __unused wait_result_t result)
{
	wuji_video_lock();
	for (;;) {
		bool awaited = false, any = false;
		pump();
		if (sessions() > 1 && rate.tells < VM_TELLS && now_ns() - rate.told >= VM_TELL_NS) {
			rate.tells++;
			rate_tell();
		}
		for (unsigned k = 0; k < VM_SESSIONS; k++) {
			struct wuji_media *m = &media[k];
			if (!m->used) {
				continue;
			}
			any = true;
			if (wuji_video_is_lost() && !m->err) {
				failed(m, EIO);         /* one of the others found out */
			}
			awaited |= !m->started || m->draining || m->leaving;
			for (uint32_t i = 0; i < VM_INPUTS; i++) {
				awaited |= m->in_turn[i] == Theirs;
			}
			if (m->event) {
				m->event = false;
				m->waking = true;       /* close waits for this: `context` is good until it returns */
				wuji_video_unlock();
				m->wake(m->context);
				wuji_video_lock();
				m->waking = false;
			}
		}
		if (!any) {
			break;                          /* no lock was dropped since the first of them was looked at */
		}
		wuji_video_unlock();
		IOSleep(awaited ? 1 : 10);
		wuji_video_lock();
	}
	if (strays) {
		VLOG("%u messages for sessions that were over", strays);
	}
	listening = false;
	wuji_video_unlock();
	(void)thread_terminate(current_thread());
}

/* ---- the session's own thread ---- */
/* Debug output and the power collapse between pictures: the firmware's own switches, no answer expected. Linux sends the second. */
static int
system_properties(struct wuji_media *m)
{
	if (prepared) {
		return 0;                       /* they are the whole firmware's: not while others decode */
	}
	static const uint32_t property[3][3] VM_CONST = {
		{0x0300000a, HFI_PAYLOAD_U32_ENUM, 0},          /* HFI_PROP_DEBUG_CONFIG: into the queue, no interrupt */
		{0x0300000b, HFI_PAYLOAD_U32_ENUM, 1 | 2},      /* HFI_PROP_DEBUG_LOG_LEVEL: error, fatal */
		{HFI_PROP_INTRA_FRAME_POWER_COLLAPSE, HFI_PAYLOAD_U32, 1},
	};
	for (unsigned i = 0; i < 3; i++) {
		struct qcom_iris_hfi_writer w;
		qcom_iris_hfi_begin(&w, m->s.packet, sizeof(m->s.packet), 0, header_id++);
		qcom_iris_hfi_add(&w, property[i][0], HFI_HOST_FLAGS_NONE, property[i][1], HFI_PORT_NONE, packet_id++, &property[i][2], 4);
		if (op_send(m, m->s.packet, qcom_iris_hfi_size(&w))) {
			return EIO;
		}
	}
	prepared = true;
	return 0;
}

static void
want(struct wuji_video_need *n, const struct qcom_iris_buffer_query *q, enum qcom_iris_buffer type, uint32_t count)
{
	const uint64_t bytes = (qcom_iris_buffer_size(q, type) + (uint64_t)PAGE_MASK) & ~(uint64_t)PAGE_MASK;
	if (bytes) {
		n->bytes += count * bytes;
		n->buffers += count;
	}
}

/* What a stream of that size and so many pictures takes from its settings change on. first: from the start on, too: the inputs, whose size
 * goes by the query given there (wuji_media_open), and the internal buffers before the headers are read, which the firmware still has when
 * it gets the others. */
static struct wuji_video_need
need(struct qcom_iris_buffer_query q, uint32_t pictures, const struct qcom_iris_buffer_query *first)
{
	static const uint8_t inner[] VM_CONST = {QcomIrisBufBin, QcomIrisBufComv, QcomIrisBufNonComv, QcomIrisBufLine};
	struct wuji_video_need n = {0, 0};
	if (first) {
		q.output_min_count = 4;         /* as qcom_iris_session_init() has it */
		want(&n, first, QcomIrisBufInput, VM_INPUTS);
		want(&n, &q, QcomIrisBufPersist, 1);
	}
	for (unsigned round = first ? 0 : 1; round < 2; round++) {
		if (round) {
			q.fw_min_count = q.output_min_count = pictures;
		}
		for (unsigned i = 0; i < sizeof(inner); i++) {
			want(&n, &q, inner[i], qcom_iris_buffer_count(&q, inner[i]));
		}
	}
	want(&n, &q, QcomIrisBufOutput, pictures);
	want(&n, &q, QcomIrisBufDpb, qcom_iris_buffer_count(&q, QcomIrisBufDpb));
	return n;
}

static int
start(struct wuji_media *m, const struct wuji_media_format *f, const struct qcom_iris_buffer_query *q)
{
	int r = balance();

	if (r) {
		return r;
	}
	PAUSE("session %u: OPEN", m->s.session_id);
	if ((r = system_properties(m)) || (r = qcom_iris_session_open(&m->s)) ||
	    (r = qcom_iris_session_set_cap(&m->s, QcomIrisCapOutputOrder, 1)) ||        /* as decoded: VideoToolbox puts them in order */
	    (r = qcom_iris_decoder_set_format(&m->s, f->width, f->height))) {
		return r;
	}
	for (uint32_t i = 0; i < VM_INPUTS; i++) {
		if ((r = buffer_make(m, qcom_iris_buffer_size(q, QcomIrisBufInput), QcomIrisBufInput, &m->in[i]))) {
			return r;
		}
	}
	PAUSE("session %u: the bitstream port's START", m->s.session_id);
	return qcom_iris_decoder_start_input(&m->s);
}

int
wuji_media_open(const struct wuji_media_format *f, uint64_t deadline, void (*wake)(void *), void *context, const bool *cancel,
    struct wuji_media **out)
{
	const uint32_t align = f->hevc ? 31 : 15;
	/* The inputs go by the size that is seen, as when there was one session (3840x2448 as it is coded would need nearly twice as much);
	 * the firmware's own buffers by the size it is told, the coded one (IrisSession.c). */
	const struct qcom_iris_buffer_query seen = {.codec = f->hevc ? QcomIrisCodecHevc : QcomIrisCodecH264, .src_width = f->width, .src_height = f->height,
		.dst_width = (f->width + 127) & ~127u, .dst_height = (f->height + 31) & ~31u, .ten_bit = f->bits > 8, .num_vpp_pipe = VM_PIPES,
		.max_mbpf = VM_MBPF, .stage = 2};
	struct qcom_iris_buffer_query q = seen;
	q.src_width = (f->width + align) & ~align;
	q.src_height = (f->height + align) & ~align;
	struct wuji_media *m;
	thread_t thread;
	unsigned slot;
	uint32_t id;
	int r;

	*out = NULL;
	wuji_video_lock();
	for (;;) {
		const bool wait = leaving;
		/* The pictures' memory is only asked for when the stream's headers are read, too late for the program to decode it another way. So
		 * a look now: beside others at the most it can take, and in any case at what 4K took on the tablet: 7 pictures out and 7 kept, and
		 * half as much for the rest. Not before the claim: IrisBuffers.c works in static memory, and the self test calls it without the lock.
		 * With nobody there but one on the way out this one comes after it, as when there was room for one only. */
		r = wait && !sessions() ? EBUSY : wuji_video_claim(&slot);
		if (!r && ((r = wuji_video_admit(slot, q.src_width * q.src_height / 256)) || (r = wuji_video_promise(slot, need(q, VM_MOST, &seen))) ||
		    (r = wuji_video_room(21ull * qcom_iris_buffer_size(&q, QcomIrisBufOutput)) ? 0 : ENOMEM))) {
			wuji_video_unclaim(slot);
		}
		if ((r != EBUSY && r != ENOMEM && r != ENOSPC) || !wait || now_ns() >= deadline) {
			break;
		}
		wuji_video_unlock();
		IOSleep(2);
		wuji_video_lock();
	}
	if (r) {
		if (r == ENOMEM || r == ENOSPC) {
			VLOG("no %s for %ux%u of %u bits", r == ENOMEM ? "memory" : "time", f->width, f->height, f->bits);
		}
		if (sessions()) {
			wuji_video_account("one refused");
			several = true;
		}
		wuji_video_unlock();
		return r;
	}
	m = &media[slot];
	memset(m, 0, sizeof(*m));
	do {
		id = wuji_video_session_id();
	} while (named(id));
	m->used = true;
	m->wake = wake;
	m->context = context;
	m->cancel = cancel;
	m->bits = f->bits;
	m->pixels = q.src_width * q.src_height;
	m->ops = (struct qcom_iris_session_ops){m, op_send, op_allocate, op_release, op_wait, NULL, op_input_done, op_output_done,
		op_settings_change, op_failed};
	qcom_iris_session_init(&m->s, &m->ops, &header_id, &packet_id, id, false, q.codec, VM_PIPES);
	firmware_lines = 0;
	if (sessions() < 3) {
		rate.told = now_ns();
		rate.most = 0;
	}
	if (!listening) {
		listening = true;
		prepared = false;
		strays = 0;
		if (kernel_thread_start(receiver, NULL, &thread) != KERN_SUCCESS) {
			m->used = listening = false;
			wuji_video_unclaim(slot);
			wuji_video_unlock();
			return ENOMEM;
		}
		thread_deallocate(thread);
	}
	r = start(m, f, &seen);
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
	if (!r && sessions() > 1) {
		wuji_video_account("one more");
	}
	wuji_video_unlock();
	if (r) {
		wuji_media_close(m);
		return r < 0 ? -r : r;
	}
	*out = m;
	return 0;
}

static void
leave(struct wuji_media *m)
{
	leaving += !m->leaving;
	m->leaving = true;
}

void
wuji_media_leave(struct wuji_media *m)
{
	wuji_video_lock();
	leave(m);
	wuji_video_unlock();
}

/* STOP on both ports where they run, CLOSE, and the memory: the order decides who may still write where. */
void
wuji_media_close(struct wuji_media *m)
{
	wuji_video_lock();
	leave(m);
	if (several) {
		rate_tell();
	}
	if (!gone(m) && m->s.state != QcomIrisDeinit) {
		PAUSE("session %u: STOP and CLOSE", m->s.session_id);
	}
	for (unsigned input = 0; input < 2; input++) {
		if (!gone(m) && m->s.state == (input ? QcomIrisInputStreaming : QcomIrisStreaming)) {
			(void)qcom_iris_session_stop(&m->s, input);     /* refused: CLOSE decides about all of it */
		}
	}
	if (qcom_iris_session_close(&m->s) && !gone(m)) {
		seal(m);
	}
	outputs_free(m);
	for (uint32_t i = 0; i < VM_INPUTS; i++) {
		if (m->in[i]) {
			buffer_free(m, m->in[i]);
		}
	}
	while (m->waking) {
		wuji_video_unlock();
		IOSleep(1);
		wuji_video_lock();
	}
	VLOG("session %u: memory: %u buffers of %llu KB; RETURNED %u of %llu KB; SEALED %u of %llu KB%s", m->s.session_id, m->buffers,
	    m->bytes >> 10, m->returned, m->returned_bytes >> 10, m->buffers - m->returned, (m->bytes - m->returned_bytes) >> 10,
	    wuji_video_is_lost() ? ": THE CORE IS LOST until the reboot" : m->sealed ? ": NO NEW SESSION until the reboot" : "");
	const unsigned slot = (unsigned)(m - media);
	m->used = false;
	/* The receiver reads registers: it is gone, or there for somebody else, before the core may be switched off. It only waits for the lock. */
	for (;;) {
		bool any = false;
		for (unsigned i = 0; i < VM_SESSIONS; i++) {
			any |= media[i].used;
		}
		if (any || !listening) {
			break;
		}
		wuji_video_unlock();
		IOSleep(1);
		wuji_video_lock();
	}
	(void)balance();
	wuji_video_unclaim(slot);
	leaving--;
	if (several) {
		wuji_video_account("one less");
		several = sessions() + leaving;
	}
	wuji_video_unlock();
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
		PAUSE("session %u: the stream changes: the picture port's STOP", m->s.session_id);
		if (qcom_iris_session_stop(&m->s, false)) {
			return EIO;                     /* no answer: it is sealed by now; refused: the firmware may have the buffers until CLOSE */
		}
		m->streaming = false;
		m->arrivals = 0;
	}
	outputs_free(m);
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
	/* Now it is known how many: that much is kept for it, and no more. The buffers from before the change are still counted, for those the
	 * firmware has not returned; with a larger picture it may not fit beside the others any more. */
	const struct qcom_iris_buffer_query q = {.codec = m->s.codec, .src_width = i->coded_width, .src_height = i->coded_height,
		.dst_width = i->output_width, .dst_height = i->output_height, .ten_bit = m->bits > 8, .num_vpp_pipe = VM_PIPES, .max_mbpf = VM_MBPF,
		.stage = 2};
	if ((r = wuji_video_admit((unsigned)(m - media), i->coded_width * i->coded_height / 256)) ||
	    (r = wuji_video_promise((unsigned)(m - media), need(q, i->output_min_count, NULL)))) {
		VLOG("no %s for %ux%u of %u bits", r == ENOMEM ? "memory" : "time", i->crop_width, i->crop_height, m->bits);
		wuji_video_account("one ended");
		return r;
	}
	m->pixels = i->coded_width * i->coded_height;
	if ((r = balance())) {
		return r;
	}
	for (uint32_t n = 0; n < i->output_min_count; n++) {
		if ((r = buffer_make(m, i->output_size, QcomIrisBufOutput, &m->out[n]))) {
			return r;
		}
	}
	PAUSE("session %u: the picture port's START", m->s.session_id);
	if ((r = over(m))) {
		return r;
	}
	m->outs = i->output_min_count;
	if ((r = qcom_iris_decoder_start_output(&m->s, i->output_width, i->output_height))) {
		const int why = over(m);
		return why ? why : r;
	}
	m->streaming = true;
	return outputs_give(m);
}

int
wuji_media_step(struct wuji_media *m, uint32_t *news, struct wuji_media_format *f)
{
	*news = 0;
	wuji_video_lock();
	int r = gone(m) ? EIO : m->err;
	if (!r && !m->arrivals) {
		if (m->changed && (!m->streaming || m->change_last)) {
			r = picture_side(m);
			if (r == EAGAIN || r == ECANCELED) {
				r = 0;          /* these buffers are not for the stream as it is now, the next step begins anew; or there is none */
			} else {
				*news = WujiMediaResized;
			}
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
	if (!m->arrivals || m->err || gone(m)) {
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
	if (!m->err && !gone(m) && outputs_give(m)) {
		failed(m, EIO);
	}
	wuji_video_unlock();
}

int
wuji_media_input_space(struct wuji_media *m, uint8_t **cpu, uint32_t *capacity)
{
	int index = -1;
	wuji_video_lock();
	for (uint32_t i = 0; index < 0 && !m->err && !gone(m) && !m->draining && i < VM_INPUTS; i++) {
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
	int r = gone(m) ? EIO : m->err;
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
	int r = gone(m) ? EIO : m->err;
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
