/*
 * see_through — DJI's camera view and analog (Goggles 3, fw 01.00.1600).
 *
 * A double tap on the goggles (UserInputManager::handleUserInput, event 0xa) toggles DJI's see-through view:
 * the goggles' cameras in the middle, the aircraft's video in a corner (vst type 1, "virtual liveview"), or
 * the cameras alone (type 0). With analog_view on the video plane DJI's pipeline gets no picture: the
 * corner stays grey, and switching it off fails (VirtualBackVST::stop, "rmlsync channel attr is not
 * enabled"). dji_media_server aborts, and every restart aborts again while the plane is ours (2026-12-09,
 * twice). So while analog the tap does nothing.
 *
 * The other way round, analog asked for while the view is on: DJI's pipeline has the GUI's planes, so
 * core.display cannot acknowledge analog_view's lease and the picture never starts (2026-12-09). So before
 * the service starts, the view is turned off with the tap's own toggle, and analog waits until VstManager
 * tells the UI that it is off. A view that stays on refuses analog.
 *
 * The state is what VstManager pushes to the UI: pushVstStateToEW's state, 0 = OFF (its log line prints the
 * number after "set vst state to OFF"). VstManager pushes OFF when dji_glasses starts, so this sees every
 * change. The type (pushVstTypeToEW, 1 = VIRTUAL_LV in the same logs) picks the toggle.
 *
 * All are exported by libapp_util.so and called through its PLT. The pushes' return types are unknown: the
 * observers pass x0 through as a long, right for void, int and bool alike.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <stdint.h>
#include <time.h>

#include "see_through.h"
#include "stock_ui.h"
#include "tg_sym.h"

#define VLV_TOGGLE "_ZN16VirtualLvManager32triggerVirtualToggleRequestByIMUEv"
#define VST_TOGGLE "_ZN10VstManager29triggerNormalVstToggleRequestEv"
#define VLV_INSTANCE "_ZN16VirtualLvManager11getInstanceEv"
#define TYPE_VIRTUAL_LV 1               /* LIVEVIEW_VST_TYPE_t */

static const tg_host *H;

/* ---- the gate, over the observed state (host-tested) ---- */

#define OFF_WAIT_MS 8000                /* turning it on took 1.5 s (dmesg, 2026-12-09) */
#define SETTLE_MS 1500                  /* after OFF: the GUI's compositor takes its planes back */
#define HOLD_MS 5000                    /* after the go: until the service holds its lock */
#define GAP_MS 1000                     /* the entry worker asks every 250 ms while it waits */

typedef struct { int asked; int64_t deadline, hold_until, last; } gate_t;

/* on: the view is not off. off_at: when it last went off. *toggle: call the view's toggle now */
static int gate_step(gate_t *g, int on, int64_t off_at, int64_t now, int *toggle)
{
    *toggle = 0;
    if (now - g->last > GAP_MS) g->asked = 0;          /* a new request */
    g->last = now;
    if (!on) {
        if (now - off_at < SETTLE_MS) return SEE_THROUGH_WAIT;
        g->asked = 0;
        g->hold_until = now + HOLD_MS;
        return SEE_THROUGH_GO;
    }
    if (!g->asked) {
        g->asked = 1;
        g->deadline = now + OFF_WAIT_MS;
        *toggle = 1;
        return SEE_THROUGH_WAIT;
    }
    if (now < g->deadline) return SEE_THROUGH_WAIT;
    g->asked = 0;
    return SEE_THROUGH_REFUSE;
}

/* a tap now would undo the gate's work */
static int gate_busy(const gate_t *g, int64_t now)
{
    return (g->asked && now < g->deadline) || now < g->hold_until;
}

/* ---- what DJI's code tells ---- */

static int64_t mono_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static int g_state, g_type = -1;        /* as last pushed; -1: not yet */
static int64_t g_off_at;
static void *g_vst, *g_vlv;             /* the managers, from their own calls */
static gate_t g_gate;                   /* entry worker */

/* decides: pushVstStateToEW; the other two only go to the log, their numbers are not known */
static void pushed_state(void *self, int state, int result, const char *what, int decides)
{
    if (self) __atomic_store_n(&g_vst, self, __ATOMIC_RELAXED);
    if (H) TG_LOG(H, TG_INFO, "DJI's camera view: %s state %d, result %d (type %d)", what, state, result,
                  __atomic_load_n(&g_type, __ATOMIC_RELAXED));
    if (!decides) return;
    const int was = __atomic_exchange_n(&g_state, state, __ATOMIC_RELAXED);
    if (!state && was) __atomic_store_n(&g_off_at, mono_ms(), __ATOMIC_RELAXED);
}

/* VstManager::pushVstStateToEW(LIVEVIEW_VST_STATE_t, VST_SWITCH_RESULT_E) */
__attribute__((visibility("default")))
long _ZN10VstManager16pushVstStateToEWE20LIVEVIEW_VST_STATE_t19VST_SWITCH_RESULT_E(void *self, int state, int result)
{
    static long (*real)(void *, int, int);
    if (!real) real = (long (*)(void *, int, int))tg_sym_next("_ZN10VstManager16pushVstStateToEWE20LIVEVIEW_VST_STATE_t19VST_SWITCH_RESULT_E", NULL);
    pushed_state(self, state, result, "vst", 1);
    return real ? real(self, state, result) : 0;
}

/* VstManager::pushVirtualLvStateToEW(LIVEVIEW_VST_STATE_t, VST_SWITCH_RESULT_E) */
__attribute__((visibility("default")))
long _ZN10VstManager22pushVirtualLvStateToEWE20LIVEVIEW_VST_STATE_t19VST_SWITCH_RESULT_E(void *self, int state, int result)
{
    static long (*real)(void *, int, int);
    if (!real) real = (long (*)(void *, int, int))tg_sym_next("_ZN10VstManager22pushVirtualLvStateToEWE20LIVEVIEW_VST_STATE_t19VST_SWITCH_RESULT_E", NULL);
    pushed_state(self, state, result, "virtual lv", 0);
    return real ? real(self, state, result) : 0;
}

/* VstManager::pushNormalVstStateToEW(LIVEVIEW_VST_STATE_t, VST_SWITCH_RESULT_E) */
__attribute__((visibility("default")))
long _ZN10VstManager22pushNormalVstStateToEWE20LIVEVIEW_VST_STATE_t19VST_SWITCH_RESULT_E(void *self, int state, int result)
{
    static long (*real)(void *, int, int);
    if (!real) real = (long (*)(void *, int, int))tg_sym_next("_ZN10VstManager22pushNormalVstStateToEWE20LIVEVIEW_VST_STATE_t19VST_SWITCH_RESULT_E", NULL);
    pushed_state(self, state, result, "normal vst", 0);
    return real ? real(self, state, result) : 0;
}

/* VstManager::pushVstTypeToEW(LIVEVIEW_VST_TYPE_t) */
__attribute__((visibility("default")))
long _ZN10VstManager15pushVstTypeToEWE19LIVEVIEW_VST_TYPE_t(void *self, int type)
{
    static long (*real)(void *, int);
    if (!real) real = (long (*)(void *, int))tg_sym_next("_ZN10VstManager15pushVstTypeToEWE19LIVEVIEW_VST_TYPE_t", NULL);
    if (self) __atomic_store_n(&g_vst, self, __ATOMIC_RELAXED);
    __atomic_store_n(&g_type, type, __ATOMIC_RELAXED);
    return real ? real(self, type) : 0;
}

/* ---- the tap ---- */

static int dropped(const char *what)
{
    if (!H) return 0;
    const int analog = stock_ui_analog();
    if (!analog && !gate_busy(&g_gate, mono_ms())) return 0;
    TG_LOG(H, TG_INFO, "a tap for DJI's %s ignored: %s", what, analog ? "analog has the video plane" : "analog is starting");
    return 1;
}

static void (*g_toggle[2])(void *);    /* the real ones; host tests put theirs */

__attribute__((visibility("default"))) void _ZN16VirtualLvManager32triggerVirtualToggleRequestByIMUEv(void *self);
__attribute__((visibility("default"))) void _ZN10VstManager29triggerNormalVstToggleRequestEv(void *self);

static void (*real_toggle(int vlv))(void *)
{
    if (!g_toggle[vlv])
        g_toggle[vlv] = (void (*)(void *))tg_sym_next(vlv ? VLV_TOGGLE : VST_TOGGLE, NULL);
    return g_toggle[vlv];
}

/* VirtualLvManager::triggerVirtualToggleRequestByIMU() */
__attribute__((visibility("default")))
void _ZN16VirtualLvManager32triggerVirtualToggleRequestByIMUEv(void *self)
{
    if (self) __atomic_store_n(&g_vlv, self, __ATOMIC_RELAXED);
    if (dropped("camera view with the video in a corner")) return;
    void (*real)(void *) = real_toggle(1);
    if (real) real(self);
}

/* VstManager::triggerNormalVstToggleRequest() */
__attribute__((visibility("default")))
void _ZN10VstManager29triggerNormalVstToggleRequestEv(void *self)
{
    if (self) __atomic_store_n(&g_vst, self, __ATOMIC_RELAXED);
    if (dropped("camera view")) return;
    void (*real)(void *) = real_toggle(0);
    if (real) real(self);
}

/* ---- the entry worker ---- */

/* As a tap would: the toggle of the view's type, on its manager */
static int turn_off(int state)
{
    const int type = __atomic_load_n(&g_type, __ATOMIC_RELAXED), vlv = type == TYPE_VIRTUAL_LV;
    void *self = __atomic_load_n(vlv ? &g_vlv : &g_vst, __ATOMIC_RELAXED);
    if (!self && vlv) {         /* turned on by other means than a tap */
        void *(*instance)(void) = (void *(*)(void))tg_sym(VLV_INSTANCE);
        if (instance) self = instance();
    }
    void (*toggle)(void *) = real_toggle(vlv);
    if (type < 0 || !self || !toggle) {
        if (H) TG_LOG(H, TG_WARN, "DJI's camera view is on (state %d), but there is no way to turn it off (type %d, %s)", state, type,
                      self ? "no toggle" : "no manager");
        return 0;
    }
    if (H) TG_LOG(H, TG_INFO, "DJI's camera view is on (state %d, type %d): turning it off for analog", state, type);
    toggle(self);
    return 1;
}

int see_through_clear(void)
{
    const int64_t now = mono_ms(), off_at = __atomic_load_n(&g_off_at, __ATOMIC_RELAXED);
    const int state = __atomic_load_n(&g_state, __ATOMIC_RELAXED);
    int toggle, r = gate_step(&g_gate, state != 0, off_at, now, &toggle);
    if (toggle && !turn_off(state)) {
        g_gate.asked = 0;
        r = SEE_THROUGH_REFUSE;
    } else if (r == SEE_THROUGH_REFUSE && H) {
        TG_LOG(H, TG_WARN, "DJI's camera view is still on after %d s (state %d): analog refused", OFF_WAIT_MS / 1000, state);
    } else if (r == SEE_THROUGH_GO && now - off_at < SETTLE_MS + 1000 && H) {
        TG_LOG(H, TG_INFO, "DJI's camera view is off: analog starts");
    }
    return r;
}

void see_through_start(const tg_host *host) { H = host; }
