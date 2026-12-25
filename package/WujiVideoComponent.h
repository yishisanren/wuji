/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* What WujiVideo.c and WujiVtHost.cpp use of the decoder, and it of them. Its six files (WujiVideoDecode.c, WujiVideoMedia.c, qcom_iris/) are
 * GPL-2.0-only: on macOS they are the component wuji.component.video (WujiComponent.h), on iPadOS part of a kernel built with WUJI_VIDEO=1. */
#ifndef WUJI_VIDEO_COMPONENT_H
#define WUJI_VIDEO_COMPONENT_H
#include "WujiAudio.h"
#include "WujiVideo.h"
#include "WujiVideoMedia.h"
#include "WujiComponent.h"
#define WUJI_VIDEO_STRUCTURES(S) S(struct wuji_media_format) S(struct wuji_media_picture) S(struct wuji_video_need) S(struct wuji_video_buffer)
#define WUJI_VIDEO_FUNCTIONS(F) \
    F(int, wuji_media_open, (const struct wuji_media_format *f, uint64_t deadline, void (*wake)(void *), void *context, const bool *cancel, \
        struct wuji_media **m), (f, deadline, wake, context, cancel, m), ENOTSUP) \
    F(void, wuji_media_leave, (struct wuji_media *m), (m), ) \
    F(void, wuji_media_close, (struct wuji_media *m), (m), ) \
    F(int, wuji_media_step, (struct wuji_media *m, uint32_t *news, struct wuji_media_format *f), (m, news, f), ENOTSUP) \
    F(bool, wuji_media_picture, (struct wuji_media *m, struct wuji_media_picture *p), (m, p), false) \
    F(void, wuji_media_picture_done, (struct wuji_media *m, uint32_t index), (m, index), ) \
    F(int, wuji_media_input_space, (struct wuji_media *m, uint8_t **cpu, uint32_t *capacity), (m, cpu, capacity), -1) \
    F(int, wuji_media_input, (struct wuji_media *m, uint32_t index, uint32_t bytes, uint64_t tag), (m, index, bytes, tag), ENOTSUP) \
    F(int, wuji_media_drain, (struct wuji_media *m), (m), ENOTSUP) \
    F(uint64_t, wuji_media_quiet, (struct wuji_media *m), (m), 0) \
    F(int, wuji_video_decode, (unsigned clip), (clip), ENOTSUP)
WUJI_TABLE(video, WUJI_VIDEO_FUNCTIONS, WUJI_VIDEO_STRUCTURES);
#endif
