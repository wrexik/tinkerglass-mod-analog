/*
 * playback — a video from the Album while the radio is analog (Goggles 3, fw 01.00.1600).
 *
 * For the time of a video the UI tells the system "start_play", and the radio's stock service then cuts
 * the radio's power. The picture would die with it, and until then keep the video plane from the
 * player ("unknown error"). So while analog the system does not hear of it; the picture is paused
 * instead, as for the channel list, and the player gets the plane. The lock goes away with this process.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <unistd.h>

#include "playback.h"
#include "stock_ui.h"
#include "tg_sym.h"

#define SCENE_PLAY 3                    /* gs_sysmode_scene_e */
#define EVENT_BEGIN 1                   /* 2: end */
#define PLANE_WAIT_MS 1500              /* the picture needs about 200 */

static const tg_host *H;
static char g_pause_lock[128], g_picture_status[128];
static int g_fd = -1, g_held;

int playback_decide(int scene, int event, int analog, int *held)
{
    if (scene != SCENE_PLAY) return 1;
    if (event == EVENT_BEGIN) {
        if (analog) *held = 1;
        return !analog;
    }
    int ours = *held;                   /* its begin was not heard either, whatever the radio is now */
    *held = 0;
    return !ours;
}

static int showing(void)
{
    char s[16] = "";
    int fd = open(g_picture_status, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 0;
    ssize_t n = read(fd, s, sizeof s - 1);
    close(fd);
    return n > 0 && !strncmp(s, "state=viewing", 13);
}

static void hold(int on)
{
    if (!on) {
        if (g_fd >= 0) close(g_fd);
        g_fd = -1;
        TG_LOG(H, TG_INFO, "the video is over: the picture goes on");
        return;
    }
    if (g_fd < 0) g_fd = open(g_pause_lock, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    int r = -1, ms = 0;
    for (; g_fd >= 0 && (r = flock(g_fd, LOCK_EX | LOCK_NB)) != 0 && ms < 200; ms += 10) usleep(10000);
    for (ms = 0; r == 0 && showing() && ms < PLANE_WAIT_MS; ms += 20) usleep(20000);
    TG_LOG(H, r || ms >= PLANE_WAIT_MS ? TG_WARN : TG_INFO, "a video plays: the picture is paused (%d, %d ms)", r, ms);
}

/* SysmodeManager::setSysmodeSceneMigrationInfo(int, unsigned char), on a thread of its own */
__attribute__((visibility("default")))
int _ZN14SysmodeManager28setSysmodeSceneMigrationInfoEih(void *self, int scene, unsigned char event)
{
    static int (*real)(void *, int, unsigned char);
    if (!real) real = (int (*)(void *, int, unsigned char))tg_sym_next("_ZN14SysmodeManager28setSysmodeSceneMigrationInfoEih", NULL);
    if (H) {
        const int before = g_held, tell = playback_decide(scene, event, stock_ui_analog(), &g_held);
        if (g_held && !before) hold(1);
        else if (before && !g_held) hold(0);
        if (!tell) return 0;
    }
    return real ? real(self, scene, event) : -1;
}

void playback_start(const tg_host *host, const char *dir)
{
    snprintf(g_pause_lock, sizeof g_pause_lock, "%s/list.lock", dir);
    snprintf(g_picture_status, sizeof g_picture_status, "%s/analog.status", dir);
    H = host;
}
