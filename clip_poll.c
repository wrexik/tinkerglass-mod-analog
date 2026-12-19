/*
 * clip_poll — DJI's question for the last background clip (Goggles 3, fw 01.00.1600).
 *
 * In flight with O4 the goggles record the last seconds in the background. While that recorder is idle,
 * RecordManager::bgRecTask asks dji_media_server for its last clip, waits a second and asks again. The server
 * keeps no answer: it opens every clip of /mnt/media_rw/emulated and decodes some of it for its length, about
 * a second of CPU each time (simpleperf, 2026-12-12: avformat_find_stream_info). With analog the recorder never
 * runs, so this went on for the whole flight, 5 to 7 % of all four cores, at the UI's own priority. The clips do
 * not change meanwhile: the first answer is kept while analog runs.
 *
 * media_recorder_get_param is exported by libMediaRecorderClient.so and called through libapp_util.so's PLT, so
 * this definition is found first. Every other question passes.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <pthread.h>
#include <stdint.h>
#include <string.h>
#include <time.h>

#include "clip_poll.h"
#include "stock_ui.h"
#include "tg_sym.h"

#define CLIP_PARAM 600                  /* media_rec_param (record.c): mask, id, then what the server fills in */
#define CLIP_MASK 0x10u                 /* the clip's path and that it can be played */
#define CLIP_RECORDER 1u                /* media_rec_record_id_e: the background recorder */
/* DJI asks every second, and not at all while that recorder runs: after a pause the clips may be others */
#define CLIP_GAP_MS 10000

typedef int (*clip_get_t)(void *, void *);

static const tg_host *g_clip_host;       /* set by the worker, read by whichever thread asks */
static struct {
    pthread_mutex_t mu;
    int known;
    void *handle;
    int64_t last;                       /* when it was asked last */
    uint8_t answer[CLIP_PARAM];
} K = { .mu = PTHREAD_MUTEX_INITIALIZER };

static int clip_ask(clip_get_t real, void *handle, void *param, int64_t now)
{
    uint32_t head[2];
    const tg_host *H = __atomic_load_n(&g_clip_host, __ATOMIC_ACQUIRE);
    if (!H || !param) return real(handle, param);
    memcpy(head, param, sizeof head);
    if (head[0] != CLIP_MASK || head[1] != CLIP_RECORDER) return real(handle, param);

    const int analog = stock_ui_analog();
    pthread_mutex_lock(&K.mu);
    const int kept = analog && K.known && K.handle == handle && now - K.last <= CLIP_GAP_MS;
    if (kept) { memcpy(param, K.answer, sizeof K.answer); K.last = now; }
    else K.known = 0;
    pthread_mutex_unlock(&K.mu);
    if (kept) return 0;

    const int r = real(handle, param);
    if (r || !analog) return r;
    pthread_mutex_lock(&K.mu);
    memcpy(K.answer, param, sizeof K.answer);
    K.handle = handle; K.last = now; K.known = 1;
    pthread_mutex_unlock(&K.mu);
    TG_LOG(H, TG_INFO, "the last background clip: asked once, the answer kept while analog");
    return 0;
}

__attribute__((visibility("default")))
int media_recorder_get_param(void *handle, void *param)
{
    static clip_get_t found;            /* at the first call: dji_glasses' children have this preloaded too */
    clip_get_t real = __atomic_load_n(&found, __ATOMIC_ACQUIRE);
    struct timespec t;
    if (!real) {                        /* two threads at once find the same */
        real = (clip_get_t)tg_sym_next("media_recorder_get_param", NULL);
        if (!real) return -1;
        __atomic_store_n(&found, real, __ATOMIC_RELEASE);
    }
    clock_gettime(CLOCK_MONOTONIC, &t);
    return clip_ask(real, handle, param, (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000);
}

void clip_poll_start(const tg_host *host) { __atomic_store_n(&g_clip_host, host, __ATOMIC_RELEASE); }
