/*
 * record — the goggles' recorder while the radio is analog (Goggles 3, fw 01.00.1600).
 *
 * DJI's media service encodes what the display shows (the display controller's write-back, 1080p, for a recording of
 * ours every field: capture.c) and writes the usual DJI_nnnn.MOV; it asks for no aircraft. Only the ways to it do: the
 * shortcut bar's Record (stock_ui.c) and the handler of the buttons, "sdr state is disconnected, override
 * this trigger". While analog, both lead here. The UI shows DJI's own REC sign with the time.
 *
 * By itself DJI takes every second refresh of the panel, none lost (stopwatch over 7 min, a frame every 2.0000 refreshes).
 * The muxer puts each on a grid of the recorder's frame rate (50 a second in this measurement), by its gap to
 * the one before; at the camera's 59.94 Hz the gaps of 33.4 ms round up more often than down and the file runs 4 to 6 %
 * slow (measured). So a recording of ours with NTSC starts with the recorder set to 59.94, through the client DJI's own
 * RecordManager uses, and the worker gives its rate back once the recorder is idle again. DJI sets its own only when the
 * rate of the O4 stream changes, so one of ours left there makes the next O4 recordings slow or fast: what DJI had is
 * written down meanwhile (g_note), for the session after one that ended during such a recording. The file and the Album are then within 0.1 % at every
 * second field, DJI's own file 1.3 % slow at every field (measured).
 * PAL gets a grid of 50 the same way: DJI's is 48, 50 or 60, by the last O4 stream. A recording whose grid is
 * not the camera's stays at every second refresh. What is left goes when a recording of ours is over: its files get one
 * frame every so many fields, as many as the time it took says (movtime.c).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <stdint.h>
#include <time.h>
#include <unistd.h>

#include "capture.h"
#include "files_lock.h"
#include "movtime.h"
#include "record.h"
#include "stock_ui.h"
#include "tg_analog_contract.h"
#include "tg_sym.h"

#if !TG_CAPS_RECORD
/* Goggles N3 (contract caps.record = 0): DJI's recorder and its hooks are Goggles 3 only */
void record_start(const tg_host *host) { (void)host; }
int record_runs(void) { return 0; }
int record_press(int trigger, int long_press) { (void)trigger; (void)long_press; return 0; }
void record_step(int analog, const char *status) { (void)analog; (void)status; }
int record_wanted(int trigger, int long_press, int running) { (void)trigger; (void)long_press; (void)running; return -1; }
int record_rate(int start, int standard, int idle, int pending, uint32_t num, uint32_t den, uint32_t *to_num, uint32_t *to_den)
{
    (void)start; (void)standard; (void)idle; (void)pending; (void)num; (void)den; (void)to_num; (void)to_den;
    return 0;
}
#else

enum { BY_QUICK_BAR = RECORD_BY_QUICK_BAR, BY_TOOL_BAR, BY_DEBUG_UI, BY_RC, BY_MOTOR_UP, BY_MOTOR_OFF };
enum { IDLE = 1, STARTING, RECORDING, STOPPING };       /* media_rec_record_status_e */

#define F_GET(x) __atomic_load_n(&(x), __ATOMIC_ACQUIRE)
#define F_SET(x, v) __atomic_store_n(&(x), (v), __ATOMIC_RELEASE)

static const tg_host *H;
static struct { void *(*get)(void); int (*start)(void *), (*stop)(void *), (*state)(void *); void **instance; } R;

/* The worker never makes DJI's RecordManager: it uses the one DJI made, or none */
static void *manager(void) { return R.instance ? *R.instance : NULL; }
static int state_of(void *rm) { return rm && R.state ? R.state(rm) : IDLE; }

/* media_rec_param as libMediaRecorderClient sends it (600 bytes); the server reads `mask` and the fields it names
 * (MediaRecorderObj::setParameter, fw 01.00.1600) */
typedef struct {
    uint32_t mask, id;
    uint8_t pad0[0x28];
    uint32_t fps_num, fps_den;          /* 0x30 */
    uint8_t pad1[600 - 0x38];
} rec_param_t;
#define REC_PARAM_FPS (1u << 6)
enum { RM_HANDLE = 0x18, RM_ID = 0x2c };        /* RecordManager: its media_recorder handle and record id */
#define RATE_TRIES 3
#define RATE_PAUSE 40                   /* rounds (10 s) between tries after that many failed */

/* Under g_rate: a start's thread sets the rate, the worker gives it back */
static pthread_mutex_t g_rate = PTHREAD_MUTEX_INITIALIZER;
static struct {
    int (*get)(void *, rec_param_t *), (*set)(void *, rec_param_t *);
    uint32_t num, den, dji_num, dji_den;        /* the recorder's rate when known; DJI's as read before we changed it */
    int known, lent;                            /* lent: the rate is one of ours, not yet given back */
    int asked;                                  /* the note of a session before this one was looked for */
    int fails, pause;                           /* the worker's */
} P;

static int rate(void *rm, int set, uint32_t *num, uint32_t *den)
{
    void *handle = rm ? *(void **)((uint8_t *)rm + RM_HANDLE) : NULL;
    if (!handle || !P.get || !P.set) return -1;
    rec_param_t p;
    memset(&p, 0, sizeof p);
    p.mask = REC_PARAM_FPS; p.id = *(uint32_t *)((uint8_t *)rm + RM_ID);
    if (set) { p.fps_num = *num; p.fps_den = *den; }
    const int r = set ? P.set(handle, &p) : P.get(handle, &p);
    if (!set && !r) { *num = p.fps_num; *den = p.fps_den; }
    return r;
}

/* DJI's rate while ours is set: "num den boot-id". The folder outlives a session, the recorder's rate not a boot */
static const char *g_note = TG_PATH_ANALOG_DIR "/recorder.rate";

static void boot_id(char *b, size_t n)
{
    FILE *f = fopen("/proc/sys/kernel/random/boot_id", "re");
    if (!f || !fgets(b, (int)n, f)) snprintf(b, n, "?");
    if (f) fclose(f);
    b[strcspn(b, "\n")] = 0;
}

static int note_write(uint32_t num, uint32_t den)
{
    char boot[64], line[96];
    boot_id(boot, sizeof boot);
    return files_replace(g_note, line, (size_t)snprintf(line, sizeof line, "%u %u %s\n", num, den, boot));
}

static int note_read(uint32_t *num, uint32_t *den)
{
    char boot[64], was[64];
    uint32_t n, d;
    FILE *f = fopen(g_note, "re");
    if (!f) return 0;
    const int ok = fscanf(f, "%u %u %63s", &n, &d, was) == 3 && n && d;
    fclose(f);
    boot_id(boot, sizeof boot);
    if (!ok || boot[0] == '?' || strcmp(was, boot)) return 0;
    *num = n; *den = d;
    return 1;
}

static int is_ntsc(uint32_t num, uint32_t den) { return num == TG_RECORD_NTSC_FPS_NUM && den == TG_RECORD_NTSC_FPS_DEN; }
static int is_fps(uint32_t num, uint32_t den, uint32_t to_num, uint32_t to_den) { return den && (uint64_t)num * to_den == (uint64_t)to_num * den; }

/* DJI writes its rates over 65536, its 50 too: these are only ever ours */
static int is_ours(uint32_t num, uint32_t den) { return is_ntsc(num, den) || (num == TG_RECORD_PAL_FPS_NUM && den == TG_RECORD_PAL_FPS_DEN); }

int record_rate(int start, int standard, int idle, int pending, uint32_t num, uint32_t den, uint32_t *to_num, uint32_t *to_den)
{
    if (!den || (start ? !standard : !idle || pending || !is_ours(num, den))) return 0;
    *to_num = !start ? TG_RECORD_DJI_FPS_NUM : standard == RECORD_NTSC ? TG_RECORD_NTSC_FPS_NUM : TG_RECORD_PAL_FPS_NUM;
    *to_den = !start ? TG_RECORD_DJI_FPS_DEN : standard == RECORD_NTSC ? TG_RECORD_NTSC_FPS_DEN : TG_RECORD_PAL_FPS_DEN;
    return !start || !is_fps(num, den, *to_num, *to_den);
}

/* Under g_rate: the rate read if not known; 0 when known */
static int rate_known(void *rm)
{
    if (P.known) return 0;
    if (rate(rm, 0, &P.num, &P.den)) return -1;         /* no recorder yet: no call made */
    P.known = 1;
    if (!P.asked) { P.asked = 1; note_read(&P.dji_num, &P.dji_den); }
    P.lent = is_ours(P.num, P.den);
    if (P.den && !P.lent) {
        P.dji_num = P.num; P.dji_den = P.den;   /* DJI set it, meanwhile too */
        unlink(g_note);
    }
    return 0;
}

/* Under g_rate: sets the rate record_rate wants, or gives DJI's own back as read, 60 when never read; 1: a call made */
static int rate_change(void *rm, int start, int standard, int idle, int pending)
{
    uint32_t n, d;
    if (!start && P.lent && idle && !pending) P.known = 0;      /* an O4 stream may have set its own meanwhile */
    if (rate_known(rm) || !record_rate(start, standard, idle, pending, P.num, P.den, &n, &d)) return 0;
    if (!start && P.dji_den) { n = P.dji_num; d = P.dji_den; }
    if (start && P.dji_den && note_write(P.dji_num, P.dji_den))         /* still known as ours by a later session */
        TG_LOG(H, TG_WARN, "recording: DJI's frame rate is not written down: 60 if this session ends before it is given back");
    const int r = rate(rm, 1, &n, &d);
    if (!r) P.lent = start;
    if (!P.lent) unlink(g_note);
    TG_LOG(H, r ? TG_WARN : TG_INFO, "recording: frame rate %u/%u, was %u/%u: %d", n, d, P.num, P.den, r);
    P.known = 0;                        /* read back next time */
    return 1;
}

/* Under g_rate: 1 while the capture may take every refresh, at first too: a session that ended during a recording left
 * it so */
static int g_full = 1;
static int g_full_pause;                /* rounds until the next try to give it back */

/* Under g_rate, at a start of ours, after its rate was set */
static void capture_start(void *rm, int standard)
{
    if (!standard || rate_known(rm)) return;
    if (standard == RECORD_NTSC ? !is_ntsc(P.num, P.den) : !is_fps(P.num, P.den, TG_RECORD_PAL_FPS_NUM, TG_RECORD_PAL_FPS_DEN)) return;
    const int r = capture_full(1);
    F_SET(g_full, 1);
    g_full_pause = 0;
    if (r < 0) TG_LOG(H, TG_WARN, "recording: every second field, DJI's capture is not changed: %d", r);
    else TG_LOG(H, TG_INFO, "recording: every field");
}

static volatile int g_ours;             /* started while analog */

#define REC_FIELD_NTSC (1001 / 60000.0)
#define REC_FIELD_PAL  (1 / 50.0)
#define REC_FILES_MAX  8
#define REC_LOOK       20               /* rounds (5 s) */
/* Written by the thread of a press and the worker: one word each */
static struct {
    int armed;                          /* a recording of ours whose files are to be retimed */
    int seen;                           /* it was RECORDING */
    int again;                          /* another start of ours came before its files were */
    int64_t t0, t1, real0;              /* monotonic start and stop in ns, t1 0: not stopped by us; start in s */
    int64_t pending;                    /* a start of ours not yet seen by the worker: when (monotonic ns), 0 none */
    int standard;                       /* RECORD_NTSC, RECORD_PAL or 0, from the worker */
} F;
static double g_field;                  /* worker only */
static char g_last[64];                 /* worker only: the last file that is not the next recording's */
static const char *g_dcim = TG_RECORD_DCIM;

static int64_t now_ns(clockid_t c) { struct timespec t; clock_gettime(c, &t); return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec; }

double record_period(double wall, unsigned frames, double field)
{
    if (frames < TG_RECORD_MIN_FRAMES || !(field > 0) || !(wall > 0)) return 0;
    for (int k = 1; k <= 4; k++)        /* min_frames keeps two whole numbers further apart than the slack */
        if (fabs(wall - frames * k * field) * 1e3 <= TG_RECORD_SLACK_MS) return k * field;
    return 0;
}

int record_wanted(int trigger, int long_press, int running)
{
    if (long_press) return -1;          /* photo or video: there is only video */
    if (trigger == BY_MOTOR_UP || trigger == BY_MOTOR_OFF) return -1;   /* of no aircraft of ours */
    return !running;
}

static int state(void) { return R.get ? R.state(R.get()) : IDLE; }
int record_runs(void) { int s = state(); return s == STARTING || s == RECORDING; }

/* The worker gives DJI's rate back while the recorder is idle and no start of ours waits; the press thread sets the
 * camera's before its start, so a session ended outside a recording of ours leaves O4 its own rate */
static void rate_step(void *rm)
{
    if (P.pause > 0) { P.pause--; return; }
    /* in this order and before the lock: a state seen before a press, or an IDLE seen early, never clears its pending */
    const int64_t before = F_GET(F.pending);
    const int s = state_of(rm);
    pthread_mutex_lock(&g_rate);
    const int64_t pending = F_GET(F.pending);
    if (pending && pending == before && (s != IDLE || now_ns(CLOCK_MONOTONIC) - pending > TG_RECORD_SETTLE_MS * 1000000LL)) F_SET(F.pending, 0);
    if (!rate_change(rm, 0, 0, s == IDLE, F_GET(F.pending) != 0)) P.fails = 0;
    else if (++P.fails >= RATE_TRIES) {         /* each call is read back first: one that did not take counts */
        TG_LOG(H, TG_WARN, "recording: the frame rate does not change; again in %d s", RATE_PAUSE / 4);
        P.fails = 0; P.pause = RATE_PAUSE;
    }
    pthread_mutex_unlock(&g_rate);
}

/* DJI's every second refresh back: once the recorder is idle, or at once when analog is off, whatever it records then.
 * Before record_start too, H is NULL there */
static void capture_step(void *rm, int analog)
{
    if (!F_GET(g_full)) return;
    const int s = state_of(rm);         /* before the lock, as in rate_step */
    pthread_mutex_lock(&g_rate);
    if (g_full_pause > 0) g_full_pause--;
    else if (g_full && (!analog || (s == IDLE && !F_GET(F.pending)))) {
        const int r = capture_full(0);
        if (r == CAPTURE_LATER) g_full_pause = RATE_PAUSE;
        else F_SET(g_full, 0);
        if (H && r == CAPTURE_CHANGED) TG_LOG(H, TG_INFO, "recording: DJI's every second refresh again");
        if (H && r == CAPTURE_UNKNOWN) TG_LOG(H, TG_WARN, "recording: DJI's capture is not the one we know: every second field");
    }
    pthread_mutex_unlock(&g_rate);
}

int record_press(int trigger, int long_press)
{
    if (!R.get || !stock_ui_analog()) return 0;
    int s = state(), want = s == STOPPING ? -1 : record_wanted(trigger, long_press, record_runs());
    if (want < 0) return 1;
    if (want) {
        pthread_mutex_lock(&g_rate);
        F_SET(F.pending, now_ns(CLOCK_MONOTONIC));
        const int standard = F_GET(F.standard);
        P.known = 0;                    /* DJI's changes with the O4 stream */
        rate_change(R.get(), 1, standard, 1, 1);
        capture_start(R.get(), standard);
        pthread_mutex_unlock(&g_rate);
    }
    int r = want ? R.start(R.get()) : R.stop(R.get());
    if (r && want) F_SET(F.pending, 0);
    if (r == 0) g_ours = want;
    /* a start that never began recording is replaced; one whose files wait for their times is not */
    if (r == 0 && want && (!F_GET(F.armed) || (!F_GET(F.seen) && !F_GET(F.t1)))) {
        F_SET(F.again, 0); F_SET(F.seen, 0); F_SET(F.t1, 0); F_SET(F.t0, now_ns(CLOCK_MONOTONIC)); F_SET(F.real0, now_ns(CLOCK_REALTIME) / 1000000000);
        F_SET(F.armed, 1);
    } else if (r == 0 && want) F_SET(F.again, 1);
    else if (r == 0) F_SET(F.t1, now_ns(CLOCK_MONOTONIC));
    TG_LOG(H, r ? TG_WARN : TG_INFO, "recording: %s (trigger %d, was %d): %d", want ? "start" : "stop", trigger, s, r);
    return 1;
}

/* GlassCoolie::handleRecordCaptureKeyEvent(bool, unsigned char) */
__attribute__((visibility("default")))
void _ZN11GlassCoolie27handleRecordCaptureKeyEventEbh(void *self, _Bool long_press, unsigned char trigger)
{
    static void (*real)(void *, _Bool, unsigned char);
    if (!real) real = (void (*)(void *, _Bool, unsigned char))tg_sym_next("_ZN11GlassCoolie27handleRecordCaptureKeyEventEbh", NULL);
    if (!record_press(trigger, long_press) && real) real(self, long_press, trigger);
}

static int is_file(const char *dir, const char *name)
{
    const size_t l = strlen(name), lp = strlen(TG_RECORD_PREFIX), ls = strlen(TG_RECORD_SUFFIX);
    return l > lp + ls && l <= 39 && strlen(dir) <= 23 && !strncmp(name, TG_RECORD_PREFIX, lp) && !strcmp(name + l - ls, TG_RECORD_SUFFIX);
}

/* The last file on the card by name, while nothing records: what comes after it is the next recording's. Not by the
 * time: the goggles' clock goes back when they are switched on (seen: by 27 min), and the files of the time before are
 * then newer than those of now */
static void newest(char last[64])
{
    DIR *top = opendir(g_dcim);
    struct dirent *d, *e;
    while (top && (d = readdir(top))) {
        if (d->d_name[0] == '.') continue;
        char dir[288], name[64];
        snprintf(dir, sizeof dir, "%.200s/%.80s", g_dcim, d->d_name);
        DIR *sub = opendir(dir);
        while (sub && (e = readdir(sub))) {
            if (!is_file(d->d_name, e->d_name)) continue;
            snprintf(name, sizeof name, "%.23s/%.39s", d->d_name, e->d_name);
            if (strcmp(name, last) > 0) memcpy(last, name, sizeof name);
        }
        if (sub) closedir(sub);
    }
    if (top) closedir(top);
}

static int quiet(void *rm) { return !F_GET(F.armed) && !F_GET(F.pending) && state_of(rm) == IDLE; }
static void newest_step(void *rm, int analog)
{
    static int wait;                    /* now and then: the card may be another one */
    if (!analog || !quiet(rm)) { wait = 0; return; }
    if (wait-- > 0) return;
    wait = REC_LOOK;
    char last[64] = "";
    newest(last);
    if (last[0] && quiet(rm)) memcpy(g_last, last, sizeof g_last);      /* else a press came meanwhile: it may be in it */
}

/* DJI's files of this recording: named after the last one before it (newest_step); where that is not known, written since
 * it began (mtime a second early: the file system's grain). -1: more than we take */
static int ours(char paths[][560], char names[][64], time_t from)
{
    int n = 0;
    DIR *top = opendir(g_dcim);
    struct dirent *d, *e;
    while (top && n >= 0 && (d = readdir(top))) {
        if (d->d_name[0] == '.') continue;
        char dir[288];
        snprintf(dir, sizeof dir, "%.200s/%.80s", g_dcim, d->d_name);
        DIR *sub = opendir(dir);
        while (sub && n >= 0 && (e = readdir(sub))) {
            char path[560], name[64];
            struct stat st;
            if (!is_file(d->d_name, e->d_name)) continue;
            snprintf(name, sizeof name, "%.23s/%.39s", d->d_name, e->d_name);
            snprintf(path, sizeof path, "%s/%s", dir, e->d_name);
            if (stat(path, &st) || !S_ISREG(st.st_mode) || (g_last[0] ? strcmp(name, g_last) <= 0 : st.st_mtime < from - 1)) continue;
            if (n == REC_FILES_MAX) { n = -1; break; }
            memcpy(paths[n], path, sizeof path); memcpy(names[n], name, sizeof name); n++;
        }
        if (sub) closedir(sub);
    }
    if (top) closedir(top);
    return n;
}

/* 1: done with them (retimed or left as they are), 0: not yet readable */
static int retime(double wall)
{
    char paths[REC_FILES_MAX][560], names[REC_FILES_MAX][64];
    int fd[REC_FILES_MAX], n = ours(paths, names, (time_t)F_GET(F.real0)), ok = n > 0;
    unsigned frames = 0;
    if (n < 0) { TG_LOG(H, TG_WARN, "recording: more than %d files: times left as they are", REC_FILES_MAX); return 1; }
    for (int i = 0; i < n; i++) {
        movtime_t m;
        fd[i] = open(paths[i], O_RDWR | O_CLOEXEC);
        if (fd[i] < 0 || movtime_read(fd[i], &m)) ok = 0;
        else frames += m.frames;
    }
    const double period = ok ? record_period(wall, frames, g_field) : 0;
    if (ok && !period) TG_LOG(H, TG_INFO, "recording: %u frames in %.1f s, no whole number of fields: times left as they are", frames, wall);
    for (int i = 0; i < n && period; i++) {
        movtime_t was, is;
        if (movtime_read(fd[i], &was) || movtime_retime(fd[i], period, &is))
            TG_LOG(H, TG_WARN, "recording: %s not retimed", paths[i]);
        else TG_LOG(H, TG_INFO, "recording: %s, %u frames: %.2f s, was %.2f (%.2f ms a frame)", paths[i], is.frames, is.seconds, was.seconds, period * 1e3);
    }
    for (int i = 0; i < n; i++) {
        if (fd[i] >= 0) close(fd[i]);
        if (ok && strcmp(names[i], g_last) > 0) memcpy(g_last, names[i], sizeof g_last);
    }
    return ok;
}

static void retime_step(void *rm)
{
    const int64_t t0 = F_GET(F.t0), t1 = F_GET(F.t1);    /* before the state: a stop may come in between */
    const int s = state_of(rm);
    const int64_t t = now_ns(CLOCK_MONOTONIC);
    /* another began before these got their times: theirs are mixed, leave both. One of ours says so; one of DJI's own, after
     * analog, is what still records a second after our stop */
    if (s == RECORDING && (F_GET(F.again) || (t1 && t - t1 > 1000000000LL))) {
        TG_LOG(H, TG_INFO, "recording: a new one began first: times left as they are");
        F_SET(F.armed, 0);
        return;
    }
    if (s == RECORDING) F_SET(F.seen, 1);
    if (s != IDLE) return;
    if (!F_GET(F.seen)) { if (t - t0 > TG_RECORD_SETTLE_MS * 1000000LL) F_SET(F.armed, 0); return; }   /* it never began */
    if (!t1) F_SET(F.t1, t);            /* DJI stopped it: a full card */
    const int64_t end = F_GET(F.t1);
    if (retime((double)(end - t0) / 1e9)) F_SET(F.armed, 0);
    else if (t - end > TG_RECORD_SETTLE_MS * 1000000LL) {
        TG_LOG(H, TG_WARN, "recording: no file of it to read in %d s: times left as they are", TG_RECORD_SETTLE_MS / 1000);
        F_SET(F.armed, 0);
    }
}

void record_step(int analog, const char *status)
{
    void *rm = manager();
    const char *standard = status ? strstr(status, "\nstandard=") : NULL;
    const int pal = standard && !strncmp(standard, "\nstandard=PAL\n", 14);
    if (standard) g_field = pal ? REC_FIELD_PAL : REC_FIELD_NTSC;
    if (!g_field) g_field = REC_FIELD_NTSC;
    F_SET(F.standard, analog && standard ? (pal ? RECORD_PAL : RECORD_NTSC) : 0);
    if (rm) rate_step(rm);
    capture_step(rm, analog);
    if (rm && F_GET(F.armed)) retime_step(rm);
    newest_step(rm, analog);
    if (analog || !g_ours) return;
    g_ours = 0;
    if (!record_runs()) return;
    const int r = R.stop(R.get());
    if (r == 0) F_SET(F.t1, now_ns(CLOCK_MONOTONIC));
    TG_LOG(H, TG_INFO, "recording: stopped with analog: %d", r);
}

void record_start(const tg_host *host)
{
    H = host;
    void *get = tg_sym("_ZN13RecordManager11getInstanceEv");
    *(void **)&R.start = tg_sym("_ZN13RecordManager11startRecordEv");
    *(void **)&R.stop = tg_sym("_ZN13RecordManager10stopRecordEv");
    *(void **)&R.state = tg_sym("_ZN13RecordManager11getRecStateEv");
    R.instance = tg_sym("_ZN13RecordManager9mInstanceE");
    *(void **)&P.get = tg_sym("media_recorder_get_param");
    *(void **)&P.set = tg_sym("media_recorder_set_param");
    if (get && R.start && R.stop && R.state) *(void **)&R.get = get;
    else TG_LOG(H, TG_WARN, "no recording while analog: missing symbols");
    if (!R.instance || !P.get || !P.set) {
        P.get = P.set = NULL;           /* without the manager the worker would give nothing back */
        TG_LOG(H, TG_WARN, "recording: the frame rate and times of DJI's files stay as DJI has them: missing symbols");
    }
}

#endif /* TG_CAPS_RECORD */
