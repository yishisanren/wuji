/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji front camera, step 3: the stream. Four buffers go round between the write master and whoever watches; WujiCameraService.cpp is the
 * door for programs, WujiCameraProto.h what they see.
 *
 * One thread for each stream takes cam_lock, brings the camera up (WujiCamera.c, WujiCameraIsp.c), looks at the status registers every
 * millisecond, and takes the camera down again: nobody else does. Everybody else only leaves a reason to stop, which the thread sees
 * at its next look, or the way up at its next step. A way back that fails is tried again by kern.wuji_cam=0 alone.
 *
 * Two buffers are always queued. The write master takes the next address at a frame's start, 0.7 ms after the last one's end, so a look
 * that comes late by less than a frame costs nothing. Later than that, both have been written and nobody knows what it did with the
 * frames after them: the second one may be written once more, and is not shown. The buffer shown last is never queued next.
 *
 * Sources: the polled ring, its catching up and its 120 ms are UniXNU-OPPO 0.5.1 Opd2515Camera.cpp's.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include "WujiLog.h"
#include "WujiSleep.h"
#include "WujiCameraIsp.h"
#include "WujiCameraProto.h"

extern kern_return_t thread_terminate(thread_t);

#define SLOTS     WUJI_CAM_SLOTS
#define FRAME_NS  33333333ull
#define STILL_NS  120000000ull       /* nothing finished for this long: look at the queue */
#define REARMS    3u                 /* that often in a row, then it is over */
#define BAD_RUN   30u                /* frames with receiver errors in a row */
#define LATENCY   2u                 /* an exposure written during frame n shows in frame n + 2 (not measured on the tablet) */
#define STOP_MS   1000u
#define NONE      SLOTS

enum { Idle, Starting, Running, Stopping, Stuck };

LCK_GRP_DECLARE(stream_grp, "wuji_cam_stream");
LCK_MTX_DECLARE(stream_lock, &stream_grp);      /* what is in "s"; held for a few instructions, and never by the screen */
static struct {
	unsigned state;
	uint32_t run;                           /* counts streams, for those who wait for the end of one */
	struct wuji_cam_client *who;
	int error, back;                        /* why the last start failed; how the last way back went */
	uint64_t newest, time_ns;               /* the last frame shown */
	unsigned slot;
	uint64_t frames, lost, late, refused;
	uint32_t want_lines, want_gain;         /* 0 lines: nothing asked for */
} s;
static uint32_t why;                            /* enum wuji_cam_end of this stream; the first reason stays */
static bool dark;

/* The thread's own. */
static struct {
	struct wuji_cam_shared *shared;
	unsigned queued[2], shown;              /* the write master's two; the last one shown */
	uint64_t used[SLOTS];                   /* the frame it held last */
	uint64_t number, done_ns;               /* frames so far; when the last one was finished */
	bool unsure;                            /* the queue ran dry: only the clock knows how many frames went by */
	uint32_t bad, bad_run, rearms;
	struct {
		uint32_t lines, gain;
	} exposure[LATENCY + 1];                /* of the frame being taken, and of the ones after it */
} t;

static uint64_t
now_ns(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}

static void
end(uint32_t reason)
{
	uint32_t none = WujiCamRunning;
	(void)__atomic_compare_exchange_n(&why, &none, reason, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

int
wuji_cam_stream_go_on(void)
{
	if (wuji_cam_off_asked()) {
		end(WujiCamSysctl);
	}
	if (__atomic_load_n(&dark, __ATOMIC_ACQUIRE)) {
		end(WujiCamScreenOff);
	}
	return __atomic_load_n(&why, __ATOMIC_ACQUIRE) ? ECANCELED : 0;
}

void
wuji_cam_stream_dark(bool now)
{
	__atomic_store_n(&dark, now, __ATOMIC_RELEASE);
}

/* ---- the ring ---- */
/* From here on a reader of this slot finds its number changed, before the first byte does. */
static void
queue(unsigned slot)
{
	__atomic_store_n(&t.shared->slot[slot].sequence, 0, __ATOMIC_RELEASE);
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	wuji_cam_ring_mark(slot);
	wuji_cam_ring_queue(slot);
}

/* The buffer that has rested longest: a slow reader has the most time, and one that may be written once more never comes next. */
static unsigned
oldest(void)
{
	unsigned best = NONE;
	for (unsigned i = 0; i < SLOTS; i++) {
		if (i != t.queued[0] && i != t.queued[1] && i != t.shown && (best == NONE || t.used[i] < t.used[best])) {
			best = i;
		}
	}
	return best;
}

static void
fill(void)
{
	for (unsigned i = 0; i < 2; i++) {
		if (t.queued[i] == NONE) {
			const unsigned slot = oldest();
			t.queued[i] = slot;             /* there always is one: at most two rest */
			queue(slot);
		}
	}
}

static void
show(unsigned slot, uint64_t number, uint64_t at_ns)
{
	struct wuji_cam_slot *p = &t.shared->slot[slot];
	wuji_cam_ring_fresh(slot);
	p->time_ns = at_ns;
	p->lines = t.exposure[0].lines;
	p->gain = t.exposure[0].gain;
	__atomic_store_n(&p->sequence, number, __ATOMIC_RELEASE);
	t.shown = slot;
	lck_mtx_lock(&stream_lock);
	s.newest = number;
	s.time_ns = at_ns;
	s.slot = slot;
	s.frames++;
	s.lost = number - s.frames;
	thread_wakeup(&s);
	lck_mtx_unlock(&stream_lock);
}

static void
exposures_pass(uint64_t frames)
{
	for (; frames; frames = MIN(frames - 1, LATENCY)) {
		memmove(&t.exposure[0], &t.exposure[1], LATENCY * sizeof(t.exposure[0]));
	}
}

/* The write master says it finished something (or has said nothing for long): what, by the marks at the buffers' ends. prompt: the look
 * before was not long ago, so it was finished just now. */
static bool
finished(uint64_t ns, bool prompt)
{
	const bool first = wuji_cam_ring_written(t.queued[0]), second = wuji_cam_ring_written(t.queued[1]);
	const unsigned n = second ? 2 : first;          /* they are written in order: the second one ends the first, whole or not */
	if (!n) {
		return false;                           /* an edge from before */
	}
	const uint32_t bad = t.bad;
	const unsigned slot[2] = {t.queued[0], t.queued[1]};
	uint64_t passed = n;
	if (t.number && (n == 2 || t.unsure)) {
		passed = MAX(n, (ns - t.done_ns + (prompt ? FRAME_NS / 4 : 0)) / FRAME_NS);
	}
	const uint64_t number = t.number + (n == 1 ? passed : 1), last_ns = t.done_ns;
	const bool known = !t.unsure || n == 1;         /* which frame it is: the last one by now */
	t.bad = 0;
	t.bad_run = bad ? t.bad_run + 1 : 0;
	t.rearms = 0;
	t.done_ns = prompt ? ns : last_ns + passed * FRAME_NS;
	t.unsure = n == 2;
	for (unsigned i = 0; i < n; i++) {
		t.used[slot[i]] = number + i;
	}
	exposures_pass(number - t.number - 1);
	if (first && !bad && known) {
		show(slot[0], number, prompt ? ns : last_ns + (number - t.number) * FRAME_NS);
	}
	t.queued[0] = n == 2 ? NONE : slot[1];
	t.queued[1] = NONE;
	fill();
	exposures_pass(t.number + passed - number + 1);
	t.number += passed;
	lck_mtx_lock(&stream_lock);
	s.late += n - 1;
	s.lost = t.number - s.frames;
	lck_mtx_unlock(&stream_lock);
	if (bad && t.bad_run <= 3) {
		WUJI_LOG("wuji cam: frame %llu thrown away: receiver errors %#x\n", number, bad);
	}
	return true;
}

/* At a frame's start: all of it is written before the next one's, so the sensor takes exposure and gain at the same time. The factory's
 * own group hold is not used: Android writes 0 to its register (0x301f) before and after, which holds nothing. */
static void
expose(void)
{
	lck_mtx_lock(&stream_lock);
	const uint32_t lines = s.want_lines, gain = s.want_gain;
	s.want_lines = 0;
	lck_mtx_unlock(&stream_lock);
	if (!lines) {
		return;
	}
	const int err = wuji_cam_exposure_write(lines, gain);
	if (!err) {
		t.exposure[LATENCY].lines = lines;
		t.exposure[LATENCY].gain = gain;
		return;
	}
	lck_mtx_lock(&stream_lock);
	s.refused++;
	if (!s.want_lines) {                            /* again at the next frame, unless there is a newer wish */
		s.want_lines = lines;
		s.want_gain = gain;
	}
	lck_mtx_unlock(&stream_lock);
}

static void
stream(void)
{
	uint64_t still = now_ns(), looked = still;
	t.done_ns = still;
	while (!wuji_cam_stream_go_on()) {
		struct wuji_cam_look look;
		wuji_cam_ring_poll(&look);
		const uint64_t ns = now_ns();
		const bool quiet = ns - still >= STILL_NS, prompt = ns - looked < FRAME_NS / 4;
		looked = ns;
		t.bad |= look.bad;
		if ((look.written || quiet) && finished(ns, prompt)) {
			still = ns;
			if (wuji_cam_ring_fault() || t.bad_run >= BAD_RUN) {
				wuji_cam_ring_tell();
				end(WujiCamFault);
			}
		} else if (quiet) {
			if (wuji_cam_ring_fault() || t.rearms == REARMS) {
				wuji_cam_ring_tell();
				end(wuji_cam_ring_fault() ? WujiCamFault : WujiCamNoFrames);
				continue;
			}
			/* The same two, in the same order, and only into an empty queue: it holds no more than two. */
			const uint32_t left = wuji_cam_ring_left();
			WUJI_LOG("wuji cam: nothing for 120 ms after frame %llu, queue %#x%s\n", t.number, left,
			    left ? "" : ": the buffers are queued again");
			t.rearms++;
			t.unsure = true;
			still = ns;
			if (!left) {
				queue(t.queued[0]);
				queue(t.queued[1]);
			}
		}
		if (look.start && prompt && !t.unsure) {        /* else the frame may be nearly over, or not the one we think */
			expose();
		}
		IOSleep(1);
	}
}

static void
stream_thread(void *memory, __unused wait_result_t w)
{
	bool left = false;
	int back = 0;
	int err = wuji_cam_stream_begin();
	const bool begun = !err;
	if (begun) {
		err = wuji_cam_stream_up(memory);
	}
	if (!err) {
		lck_mtx_lock(&stream_lock);
		s.state = Running;
		__atomic_store_n(&t.shared->streaming, 1, __ATOMIC_RELEASE);
		thread_wakeup(&s);
		lck_mtx_unlock(&stream_lock);
		WUJI_LOG("wuji cam: STREAM RUNS, queue %#x\n", wuji_cam_ring_left());
		stream();
	}
	end(WujiCamNoStart);                            /* unless there was a reason before */
	lck_mtx_lock(&stream_lock);
	const uint32_t reason = __atomic_load_n(&why, __ATOMIC_ACQUIRE);
	s.state = Stopping;
	s.error = begun && err != ECANCELED && err != ENOMEM ? EIO : err;     /* EBUSY and ENXIO tell a program who has the camera */
	__atomic_store_n(&t.shared->streaming, 0, __ATOMIC_RELEASE);
	for (unsigned i = 0; i < SLOTS; i++) {
		__atomic_store_n(&t.shared->slot[i].sequence, 0, __ATOMIC_RELEASE);
	}
	thread_wakeup(&s);                              /* nobody waits for a frame any more */
	lck_mtx_unlock(&stream_lock);
	if (begun) {
		WUJI_LOG("wuji cam: STREAM ENDS: reason %u, error %d; frames %llu, lost %llu, late %llu, exposures refused %llu\n", reason, err,
		    s.frames, s.lost, s.late, s.refused);     /* only this thread changes them */
		back = wuji_cam_stream_end(&left);
	}
	wuji_cam_memory_put(memory);                    /* the camera has its own hold on it, until nothing can write there */

	lck_mtx_lock(&stream_lock);
	s.back = back;
	s.state = left ? Stuck : Idle;
	s.who = NULL;
	s.run++;
	thread_wakeup(&s);
	lck_mtx_unlock(&stream_lock);
	thread_terminate(current_thread());
}

void
wuji_cam_stream_unstuck(void)
{
	lck_mtx_lock(&stream_lock);
	if (s.state == Stuck) {
		s.state = Idle;
		s.back = 0;
	}
	lck_mtx_unlock(&stream_lock);
}

/* ---- for WujiCameraService.cpp, in the program's threads ---- */
static uint64_t
deadline(uint32_t ms)
{
	uint64_t t_;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &t_);
	return t_;
}

static int
refused(const struct wuji_cam_client *who)
{
	return who->closed ? ECANCELED : s.state == Stuck || __atomic_load_n(&dark, __ATOMIC_ACQUIRE) ? ENXIO : s.state != Idle || wuji_sleep_holds() ? EBUSY : 0;
}

int
wuji_cam_stream_start(struct wuji_cam_client *who, void **memory)
{
	thread_t thread;
	lck_mtx_lock(&stream_lock);
	int err = refused(who);
	lck_mtx_unlock(&stream_lock);
	if (err) {
		return err;
	}
	void *m = wuji_cam_memory_new();                /* not under the lock, as it takes a while */
	if (!m) {
		return ENOMEM;
	}
	struct wuji_cam_shared *shared = (struct wuji_cam_shared *)wuji_cam_memory_at(m);
	*shared = (struct wuji_cam_shared){
		.magic = WUJI_CAM_MAGIC, .version = WUJI_CAM_VERSION, .width = WUJI_CAM_WIDTH, .height = WUJI_CAM_HEIGHT,
		.stride = WUJI_CAM_STRIDE, .black = WUJI_CAM_BLACK, .slots = SLOTS, .slot_bytes = WUJI_CAM_SLOT_BYTES,
		.data_offset = WUJI_CAM_DATA, .line_ns = 13333, .lines_min = WUJI_CAM_LINES_MIN, .lines_max = WUJI_CAM_LINES_MAX,
		.gain_min = WUJI_CAM_GAIN_MIN, .gain_max = WUJI_CAM_GAIN_MAX,
	};

	lck_mtx_lock(&stream_lock);
	err = refused(who);                             /* once more */
	if (!err) {
		const uint32_t run = s.run;
		s = (__typeof__(s)){.state = Starting, .run = run, .who = who};
		__atomic_store_n(&why, WujiCamRunning, __ATOMIC_RELEASE);
		bzero(&t, sizeof(t));
		t.shared = shared;
		t.queued[1] = 1;
		t.shown = NONE;
		for (unsigned i = 0; i <= LATENCY; i++) {
			t.exposure[i].lines = WUJI_CAM_LINES_MAX;
			t.exposure[i].gain = WUJI_CAM_GAIN_MIN;
		}
		wuji_cam_memory_get(m);                 /* the thread's; the first one is the caller's */
		if (kernel_thread_start(stream_thread, m, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
			while (!err && s.run == run && s.state != Running) {
				if (lck_mtx_sleep(&stream_lock, LCK_SLEEP_DEFAULT, &s, THREAD_ABORTSAFE) != THREAD_AWAKENED && s.run == run) {
					end(WujiCamClosed);     /* the program is being killed: the way up ends at its next step */
					err = ECANCELED;
				}
			}
			if (!err && s.run != run) {     /* over again already */
				err = s.error ? s.error : EIO;
			}
		} else {
			wuji_cam_memory_put(m);
			s.state = Idle;
			s.who = NULL;
			end(WujiCamNoStart);
			err = ENOMEM;
		}
	}
	lck_mtx_unlock(&stream_lock);
	if (err) {
		wuji_cam_memory_put(m);
	} else {
		*memory = m;
	}
	return err;
}

int
wuji_cam_stream_stop(struct wuji_cam_client *who)
{
	const uint64_t until = deadline(STOP_MS);
	int err = 0;
	lck_mtx_lock(&stream_lock);
	const uint32_t run = s.run;
	if (s.who == who) {
		end(WujiCamAsked);
		thread_wakeup(&s);
		while (!err && s.run == run) {
			if (lck_mtx_sleep_deadline(&stream_lock, LCK_SLEEP_DEFAULT, &s, THREAD_ABORTSAFE, until) != THREAD_AWAKENED && s.run == run) {
				err = ETIMEDOUT;
			}
		}
		if (!err && s.state == Stuck) {
			err = EIO;
		}
	}
	lck_mtx_unlock(&stream_lock);
	return err;
}

/* The program closed it, or died. */
void
wuji_cam_stream_close(struct wuji_cam_client *who)
{
	lck_mtx_lock(&stream_lock);
	who->closed = true;
	if (s.who == who) {
		s.who = NULL;                           /* its address may be the next client's */
		end(WujiCamClosed);
		thread_wakeup(&s);
	}
	lck_mtx_unlock(&stream_lock);
}

int
wuji_cam_stream_wait(struct wuji_cam_client *who, uint64_t last, uint32_t ms, uint64_t out[4])
{
	const uint64_t until = deadline(ms);
	int err = 0;
	bool late = false;
	lck_mtx_lock(&stream_lock);
	while (!err) {
		if (s.who != who || s.state != Running || __atomic_load_n(&why, __ATOMIC_ACQUIRE)) {
			err = ENXIO;
		} else if (s.newest > last) {
			out[0] = s.newest;
			out[1] = s.slot;
			out[2] = s.time_ns;
			out[3] = s.lost;
			break;
		} else if (late) {
			err = ETIMEDOUT;
		} else {
			late = lck_mtx_sleep_deadline(&stream_lock, LCK_SLEEP_DEFAULT, &s, THREAD_ABORTSAFE, until) != THREAD_AWAKENED;
		}
	}
	lck_mtx_unlock(&stream_lock);
	return err;
}

/* Left for the thread, which writes it between two frames. */
int
wuji_cam_stream_expose(struct wuji_cam_client *who, uint32_t *lines, uint32_t *gain)
{
	wuji_cam_exposure_clamp(lines, gain);
	lck_mtx_lock(&stream_lock);
	const int err = s.who != who || s.state != Running || __atomic_load_n(&why, __ATOMIC_ACQUIRE) ? ENXIO : 0;
	if (!err) {
		s.want_lines = *lines;
		s.want_gain = *gain;
	}
	lck_mtx_unlock(&stream_lock);
	return err;
}

bool
wuji_cam_stream_busy(void)
{
	lck_mtx_lock(&stream_lock);
	const bool busy = s.state != Idle && s.state != Stuck;
	lck_mtx_unlock(&stream_lock);
	return busy;
}

/* The machine's sleep (WujiSleep.cpp): a stream, a run of kern.wuji_cam, or something of the camera that was left on. */
bool wuji_cam_busy(void);
bool
wuji_cam_busy(void)
{
	lck_mtx_lock(&stream_lock);
	const bool busy = s.state != Idle;
	lck_mtx_unlock(&stream_lock);
	return busy || !wuji_cam_all_off();
}

void
wuji_cam_stream_stats(uint64_t out[6])
{
	lck_mtx_lock(&stream_lock);
	out[0] = s.frames;
	out[1] = s.lost;
	out[2] = s.late;
	out[3] = __atomic_load_n(&why, __ATOMIC_ACQUIRE);
	out[4] = (uint64_t)s.back;
	out[5] = s.refused;
	lck_mtx_unlock(&stream_lock);
}
