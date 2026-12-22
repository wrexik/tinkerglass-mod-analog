/*
 * Host test for movtime.c: a MOV laid out as DJI's recorder writes one (ftyp, mdat, then moov with one video track),
 * its times rewritten in place.
 */
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include <errno.h>

static int fail_at, partial, transient, writes;
static ssize_t test_write(int fd, const void *buf, size_t n, off_t at)
{
    writes++;
    if (transient == 2) { transient--; errno = EINTR; return -1; }
    if (transient == 1) { transient--; return pwrite(fd, buf, n / 2, at); }
    if (fail_at && --fail_at == 0) {
        if (partial) {
            partial = 0;
            fail_at = 1;
            return pwrite(fd, buf, n / 2, at);
        }
        errno = EIO;
        return -1;
    }
    return pwrite(fd, buf, n, at);
}

static int test_sync(int fd)
{
    if (fail_at && --fail_at == 0) { errno = EIO; return -1; }
    return fsync(fd);
}

#define pwrite test_write
#define fsync test_sync
#include "../movtime.c"
#undef fsync
#undef pwrite

static int fails;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, msg); fails++; } } while (0)

typedef struct { uint8_t b[1 << 16]; size_t n; } buf_t;
static void u32(buf_t *o, uint32_t v) { put32(o->b + o->n, v); o->n += 4; }
static void raw(buf_t *o, const void *p, size_t n) { memcpy(o->b + o->n, p, n); o->n += n; }
static size_t open_box(buf_t *o, const char *type) { size_t at = o->n; u32(o, 0); raw(o, type, 4); return at; }
static void close_box(buf_t *o, size_t at) { put32(o->b + at, (uint32_t)(o->n - at)); }
static void zeros(buf_t *o, size_t n) { memset(o->b + o->n, 0, n); o->n += n; }

typedef struct { int tracks, mdhd_version; const char *handler; uint32_t scale; } shape_t;

static void trak(buf_t *o, const shape_t *s, const uint32_t *counts, const uint32_t *deltas, int entries, uint32_t total)
{
    size_t t = open_box(o, "trak");
    size_t k = open_box(o, "tkhd"); u32(o, 0); u32(o, 0); u32(o, 0); u32(o, 1); u32(o, 0); u32(o, total); zeros(o, 60); close_box(o, k);
    size_t e = open_box(o, "edts"), l = open_box(o, "elst"); u32(o, 0); u32(o, 1); u32(o, total); u32(o, 0); u32(o, 0x10000);
    close_box(o, l); close_box(o, e);
    size_t m = open_box(o, "mdia");
    size_t h = open_box(o, "mdhd");
    if (s->mdhd_version) { u32(o, 1u << 24); zeros(o, 16); u32(o, s->scale); u32(o, 0); u32(o, total); u32(o, 0); }
    else { u32(o, 0); u32(o, 0); u32(o, 0); u32(o, s->scale); u32(o, total); u32(o, 0); }
    close_box(o, h);
    size_t r = open_box(o, "hdlr"); u32(o, 0); u32(o, 0); raw(o, s->handler, 4); zeros(o, 13); close_box(o, r);
    size_t i = open_box(o, "minf"), b = open_box(o, "stbl");
    size_t d = open_box(o, "stsd"); u32(o, 0); u32(o, 0); close_box(o, d);
    size_t st = open_box(o, "stts"); u32(o, 0); u32(o, (uint32_t)entries);
    uint32_t frames = 0;
    for (int j = 0; j < entries; j++) { u32(o, counts[j]); u32(o, deltas[j]); frames += counts[j]; }
    close_box(o, st);
    size_t z = open_box(o, "stsz"); u32(o, 0); u32(o, 1000); u32(o, frames); close_box(o, z);
    close_box(o, b); close_box(o, i); close_box(o, m); close_box(o, t);
}

static int make(const char *path, const shape_t *s, const uint32_t *counts, const uint32_t *deltas, int entries)
{
    static buf_t o;
    uint64_t ticks = 0;
    for (int j = 0; j < entries; j++) ticks += (uint64_t)counts[j] * deltas[j];
    o.n = 0;
    size_t f = open_box(&o, "ftyp"); raw(&o, "qt  ", 4); u32(&o, 0); close_box(&o, f);
    size_t d = open_box(&o, "mdat"); zeros(&o, 4000); close_box(&o, d);
    size_t m = open_box(&o, "moov");
    size_t v = open_box(&o, "mvhd"); u32(&o, 0); u32(&o, 0); u32(&o, 0); u32(&o, s->scale); u32(&o, (uint32_t)ticks); zeros(&o, 80); close_box(&o, v);
    for (int t = 0; t < s->tracks; t++) trak(&o, s, counts, deltas, entries, (uint32_t)ticks);
    size_t u = open_box(&o, "udta"); zeros(&o, 64); close_box(&o, u);
    close_box(&o, m);
    int fd = open(path, O_RDWR | O_CREAT | O_TRUNC, 0600);
    if (fd < 0 || write(fd, o.b, o.n) != (ssize_t)o.n) return -1;
    return fd;
}

/* a duration, or the delta of stts entry `field` */
static uint32_t at32(int fd, const char *type, int field)
{
    mov_t m;
    uint8_t b[4];
    if (parse(fd, &m, NULL)) return 0;
    uint64_t base = !strcmp(type, "mvhd") ? m.mvhd + 16 : !strcmp(type, "tkhd") ? m.tkhd + 20 : !strcmp(type, "elst") ? m.elst + 8 : m.mdhd + 16;
    if (!strcmp(type, "stts")) base = m.stts + 8 + 8 * (uint64_t)field + 4;
    return rd(fd, base, b, 4) ? 0 : be32(b);
}

int main(void)
{
    char path[] = "/tmp/movtime-XXXXXX";
    int tmp = mkstemp(path);
    close(tmp);
    const shape_t dji = { 1, 0, "vide", 50000 };

    /* ---- DJI's pattern: 20 and 40 ms on a grid of 50000, two refreshes of 59.94 Hz a frame really ---- */
    enum { E = 600 };
    uint32_t counts[E], deltas[E], frames = 0;
    for (int j = 0; j < E; j++) { counts[j] = 1 + (uint32_t)(j * 7 % 5); deltas[j] = j % 3 ? 2000 : 1000; frames += counts[j]; }
    int fd = make(path, &dji, counts, deltas, E);
    CHECK(fd >= 0, "the file is written");
    struct stat st0, st1;
    fstat(fd, &st0);
    movtime_t m, after;
    CHECK(movtime_read(fd, &m) == 0 && m.frames == frames, "read: the frames");
    const double period = 2 * 1001 / 60000.0;
    CHECK(movtime_retime(fd, period, &after) == 0, "retime");
    CHECK(after.frames == frames && fabs(after.seconds - frames * period) < 1 / 50000.0, "the file lasts frames x period");
    fstat(fd, &st1);
    CHECK(st0.st_size == st1.st_size, "no byte more or less");
    const uint32_t total = (uint32_t)llround(frames * period * 50000);
    CHECK(at32(fd, "mdhd", 0) == total && at32(fd, "mvhd", 0) == total && at32(fd, "tkhd", 0) == total && at32(fd, "elst", 0) == total,
          "the durations in mdhd, mvhd, tkhd and elst");
    /* every frame where it belongs, within an entry's rounding */
    {
        uint64_t t = 0, k = 0;
        double worst = 0;
        for (int j = 0; j < E; j++) {
            const uint32_t d = at32(fd, "stts", j);
            CHECK(d == 1668 || d == 1669 || d == 1667, "a delta near 33.37 ms");
            t += (uint64_t)counts[j] * d; k += counts[j];
            worst = fmax(worst, fabs((double)t / 50000 - k * period));
        }
        CHECK(worst < 0.001, "no frame more than a ms off");
    }
    CHECK(movtime_retime(fd, period, &after) == 0 && at32(fd, "mdhd", 0) == total, "twice: the same");
    close(fd);

    /* ---- long entries: exact where the grid fits, refused where an entry cannot land within half a frame ---- */
    {
        static uint8_t before[1 << 16], now[1 << 16];
        const shape_t g60 = { 1, 0, "vide", 60000 };
        uint32_t c2[3] = { 9000, 1, 40 }, d2[3] = { 2002, 3003, 1001 };
        fd = make(path, &g60, c2, d2, 3);
        CHECK(movtime_retime(fd, 2 * 1001 / 60000.0, &after) == 0 && after.frames == 9041 && at32(fd, "stts", 0) == 2002 &&
              at32(fd, "stts", 1) == 2002 && at32(fd, "stts", 2) == 2002 && at32(fd, "mdhd", 0) == 9041u * 2002,
              "the grid of 59.94: every delta two fields");
        close(fd);
        uint32_t c3[2] = { 6000, 1 }, d3[2] = { 2000, 1000 };
        fd = make(path, &dji, c3, d3, 2);
        const ssize_t n = pread(fd, before, sizeof before, 0);
        CHECK(movtime_retime(fd, 3 * 1001 / 60000.0, NULL) == -1, "three fields on a grid of 20 ms, one long entry: refused");
        CHECK(pread(fd, now, sizeof now, 0) == n && !memcmp(before, now, (size_t)n), "refused: nothing written");
        close(fd);
    }

    /* ---- what is not DJI's layout is left alone ---- */
    const shape_t two = { 2, 0, "vide", 50000 }, v1 = { 1, 1, "vide", 50000 }, audio = { 1, 0, "soun", 48000 };
    const shape_t *refused[] = { &two, &v1, &audio };
    const char *why[] = { "two tracks", "mdhd version 1", "not video" };
    for (int i = 0; i < 3; i++) {
        static uint8_t before[1 << 16], now[1 << 16];
        fd = make(path, refused[i], counts, deltas, E);
        const ssize_t n = pread(fd, before, sizeof before, 0);
        CHECK(movtime_retime(fd, period, NULL) == -1, why[i]);
        CHECK(pread(fd, now, sizeof now, 0) == n && !memcmp(before, now, (size_t)n), why[i]);
        close(fd);
    }
    fd = open(path, O_RDWR | O_TRUNC);
    CHECK(write(fd, "\0\0\0\x10mdat0123456789", 16) == 16 && movtime_read(fd, &m) == -1, "no moov (still being written)");
    CHECK(movtime_retime(fd, period, NULL) == -1, "no moov: refused");
    close(fd);
    fd = make(path, &dji, counts, deltas, E);
    CHECK(movtime_retime(fd, 0, NULL) == -1 && movtime_retime(fd, 1e9, NULL) == -1, "a period of nothing, or too long for 32 bits");
    close(fd);
    fd = make(path, &dji, counts, deltas, E);
    transient = 2;
    CHECK(movtime_retime(fd, period, &after) == 0 && !transient && at32(fd, "mdhd", 0) == total,
          "finish a timing block after EINTR and a short write");
    close(fd);

    /* A long final run cannot round to the requested grid. The first block must stay untouched. */
    uint32_t last = counts[E - 1];
    counts[E - 1] = 10000;
    fd = make(path, &dji, counts, deltas, E);
    writes = 0;
    CHECK(movtime_retime(fd, period, NULL) == -1 && !writes, "validate the final run before writing");
    close(fd);
    counts[E - 1] = last;

    /* Both full and partial timing blocks, four duration fields and the final sync. */
    const int sync_step = (E + BLOCK_ENTRIES - 1) / BLOCK_ENTRIES + 4 + 1;
    for (int step = 1; step <= sync_step; step++) {
        for (int split = 0; split <= (step < sync_step); split++) {
            static uint8_t original[1 << 16], restored[1 << 16];
            fd = make(path, &dji, counts, deltas, E);
            ssize_t n = pread(fd, original, sizeof original, 0);
            CHECK(n > 0, "read the original");
            partial = split;
            fail_at = step;
            CHECK(movtime_retime(fd, period, NULL) == -1, "report the failed edit");
            CHECK(!fail_at, "injected failure reached");
            CHECK(n > 0 && pread(fd, restored, sizeof restored, 0) == n &&
                  !memcmp(original, restored, (size_t)n), "restore the original MOV after a failed edit");
            close(fd);
        }
    }
    unlink(path);
    if (!fails) printf("movtime: all passed\n");
    return fails != 0;
}
