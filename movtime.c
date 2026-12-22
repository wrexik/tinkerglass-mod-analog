/*
 * movtime — the frame times of a finished MOV, rewritten in place.
 *
 * DJI's muxer puts each frame on a grid of the recorder's frame rate by its gap to the one before, so the jitter of
 * their arrival stays in the file as gaps of a slot more or less (record.c). Only the times are wrong, so only they
 * are written: the deltas in `stts`, sample counts kept, and the durations in mdhd, tkhd, elst and mvhd. No box changes
 * its size and nothing moves; on an I/O error we try to restore the previous timing bytes.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "movtime.h"

#define STTS_MAX (1u << 22)             /* entries: more than a day at 30 fps */

typedef struct { uint64_t at, end; } box_t;   /* at: the payload, after the header */

static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }
static int rd(int fd, uint64_t at, void *b, size_t n) { return pread(fd, b, n, (off_t)at) == (ssize_t)n ? 0 : -1; }
static int write_all(int fd, uint64_t at, const uint8_t *data, size_t size)
{
    while (size) {
        ssize_t n = pwrite(fd, data, size, (off_t)at);
        if (n < 0 && errno == EINTR) continue;
        if (!n) errno = EIO;
        if (n <= 0) return -1;
        data += n;
        at += (size_t)n;
        size -= (size_t)n;
    }
    return 0;
}

/* The boxes `type` among [at, end): the first in `out`, how many there are returned; -1 for a broken level */
static int find(int fd, uint64_t at, uint64_t end, const char *type, box_t *out)
{
    int n = 0;
    while (at + 8 <= end) {
        uint8_t h[16];
        if (rd(fd, at, h, 8)) return -1;
        uint64_t size = be32(h), hdr = 8;
        if (size == 1) {
            if (rd(fd, at + 8, h + 8, 8)) return -1;
            size = (uint64_t)be32(h + 8) << 32 | be32(h + 12); hdr = 16;
        } else if (size == 0) size = end - at;
        if (size < hdr || size > end - at) return -1;
        if (!memcmp(h + 4, type, 4) && n++ == 0) *out = (box_t){ at + hdr, at + size };
        at += size;
    }
    return n;
}

static int one(int fd, box_t in, const char *type, box_t *out) { return find(fd, in.at, in.end, type, out) == 1 ? 0 : -1; }

typedef struct {
    uint64_t mvhd, tkhd, elst, mdhd, stts;      /* payloads */
    uint32_t movie_scale, scale, entries, frames;
    double seconds;
} mov_t;

/* Version 0 everywhere (32-bit durations), one video track, one edit: what DJI writes */
static int parse(int fd, mov_t *m)
{
    off_t size = lseek(fd, 0, SEEK_END);
    box_t file = { 0, size > 0 ? (uint64_t)size : 0 }, moov, mvhd, trak, tkhd, edts, elst, mdia, mdhd, hdlr, minf, stbl, stts, stsz;
    uint8_t b[24];
    if (one(fd, file, "moov", &moov) || one(fd, moov, "mvhd", &mvhd) || one(fd, moov, "trak", &trak) ||
        one(fd, trak, "tkhd", &tkhd) || one(fd, trak, "edts", &edts) || one(fd, edts, "elst", &elst) ||
        one(fd, trak, "mdia", &mdia) || one(fd, mdia, "mdhd", &mdhd) || one(fd, mdia, "hdlr", &hdlr) ||
        one(fd, mdia, "minf", &minf) || one(fd, minf, "stbl", &stbl) || one(fd, stbl, "stts", &stts) ||
        one(fd, stbl, "stsz", &stsz)) return -1;
    if (mvhd.end - mvhd.at < 20 || rd(fd, mvhd.at, b, 20) || b[0]) return -1;
    m->movie_scale = be32(b + 12);
    if (tkhd.end - tkhd.at < 24 || rd(fd, tkhd.at, b, 1) || b[0]) return -1;
    if (elst.end - elst.at < 20 || rd(fd, elst.at, b, 8) || b[0] || be32(b + 4) != 1) return -1;
    if (mdhd.end - mdhd.at < 20 || rd(fd, mdhd.at, b, 20) || b[0]) return -1;
    m->scale = be32(b + 12);
    if (hdlr.end - hdlr.at < 12 || rd(fd, hdlr.at, b, 12) || memcmp(b + 8, "vide", 4)) return -1;
    if (stsz.end - stsz.at < 12 || rd(fd, stsz.at, b, 12)) return -1;
    const uint32_t samples = be32(b + 8);
    if (stts.end - stts.at < 8 || rd(fd, stts.at, b, 8) || b[0]) return -1;
    m->entries = be32(b + 4);
    if (!m->scale || !m->movie_scale || !m->entries || m->entries > STTS_MAX || stts.end - stts.at < 8 + 8ull * m->entries) return -1;
    m->mvhd = mvhd.at; m->tkhd = tkhd.at; m->elst = elst.at; m->mdhd = mdhd.at; m->stts = stts.at;
    uint8_t *e = malloc(8ull * m->entries);
    if (!e || rd(fd, stts.at + 8, e, 8ull * m->entries)) { free(e); return -1; }
    uint64_t frames = 0, ticks = 0;
    for (uint32_t i = 0; i < m->entries; i++) { frames += be32(e + 8 * i); ticks += (uint64_t)be32(e + 8 * i) * be32(e + 8 * i + 4); }
    free(e);
    if (frames != samples || frames > UINT32_MAX) return -1;
    m->frames = (uint32_t)frames;
    m->seconds = (double)ticks / m->scale;
    return 0;
}

int movtime_read(int fd, movtime_t *out)
{
    mov_t m;
    if (parse(fd, &m)) return -1;
    *out = (movtime_t){ m.frames, m.seconds };
    return 0;
}

int movtime_retime(int fd, double period, movtime_t *out)
{
    mov_t m;
    if (parse(fd, &m) || !(period > 0) || period * m.scale < 1) return -1;
    const double total = period * m.scale * m.frames;
    if (total + period * m.scale > UINT32_MAX || (total + period * m.scale) * m.movie_scale / m.scale > UINT32_MAX) return -1;
    uint8_t *e = malloc(8ull * m.entries);
    if (!e || rd(fd, m.stts + 8, e, 8ull * m.entries)) { free(e); return -1; }
    /* an entry's samples share one delta: the one that ends them nearest to where they belong. A long entry may not get
     * there within half a frame: then the file is left as it is */
    const double per = period * m.scale;
    uint64_t k = 0, t = 0;
    for (uint32_t i = 0; i < m.entries; i++) {
        const uint32_t c = be32(e + 8 * i);
        k += c;
        if (!c) continue;
        const double want = ((double)llround((double)k * per) - (double)t) / c;
        const uint32_t d = want < 1 ? 1 : (uint32_t)llround(want);
        put32(e + 8 * i + 4, d);
        t += (uint64_t)c * d;
        if (fabs((double)t - (double)k * per) > per / 2 || t > UINT32_MAX) { free(e); return -1; }
    }
    const uint32_t media = (uint32_t)t, movie = (uint32_t)llround((double)t * m.movie_scale / m.scale);
    const size_t bytes = 8ull * m.entries;
    const uint64_t offsets[] = { m.mdhd + 16, m.tkhd + 20, m.elst + 8, m.mvhd + 16 };
    const size_t count = sizeof offsets / sizeof offsets[0];
    uint8_t durations[sizeof offsets / sizeof offsets[0]][4], next[4];
    uint8_t *original = malloc(bytes);
    if (!original || rd(fd, m.stts + 8, original, bytes)) goto failed;
    for (size_t i = 0; i < count; i++)
        if (rd(fd, offsets[i], durations[i], 4)) goto failed;

    size_t touched = 0;
    if (write_all(fd, m.stts + 8, e, bytes)) goto restore;
    while (touched < count) {
        size_t i = touched++;
        put32(next, i ? movie : media);
        if (write_all(fd, offsets[i], next, 4)) goto restore;
    }
    if (fsync(fd)) goto restore;
    free(original);
    free(e);
    if (out) *out = (movtime_t){ m.frames, (double)t / m.scale };
    return 0;

restore: {
        /* Include the failed field: a short write can precede the error.
         * Try every restore even if the storage fault persists. */
        int saved = errno;
        while (touched) {
            size_t i = --touched;
            write_all(fd, offsets[i], durations[i], 4);
        }
        write_all(fd, m.stts + 8, original, bytes);
        fsync(fd);
        errno = saved;
    }
failed:
    free(original);
    free(e);
    return -1;
}
