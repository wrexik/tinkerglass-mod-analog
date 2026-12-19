/*
 * stock_ui — DJI's UI while the radio is analog (Goggles 3, fw 01.00.1600).
 *
 * The UI only knows O4. Without it, it says that it connects and that this
 * failed, shows an aircraft battery of 0.0V and an empty link, and keeps the
 * last aircraft's name. While the analog service has the radio:
 *
 *   two notifications   dropped, by their number (the same in every language),
 *                       the second one's box tells when there is no signal;
 *                       all others pass: overheating, the goggles' battery …
 *   the OSD but the     drawn with opacity 0, as core.display does with the
 *   goggles' own parts, background (their visibility is the UI's own state):
 *   the aircraft card   link, aircraft battery, telemetry, obstacle layer
 *   the goggles'        hidden too, but only while our HUD shows it
 *   battery
 *   sleep, screensaver  are put off, as with a connected aircraft
 *   the Status menu     is titled ANALOG, and its "Aircraft and remote
 *                       controller disconnected" says where the channels are;
 *                       OK on it opens them
 *   Select Aircraft     has ANALOG selected: a press on the selected tile does
 *                       nothing, so the aircraft's own tile would not lead back
 *   another aircraft    once confirmed, the radio goes digital first and the
 *                       stock switch, which talks to it, follows
 *
 * The functions below are exported by libew_gls.so and called through its PLT
 * or GOT, so these definitions are found first; each calls the stock one.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "../../device/core/display/bgsupp.h"
#include "record.h"
#include "stock_ui.h"
#include "tg_request.h"
#include "tg_sym.h"

#define EXPORT __attribute__((visibility("default")))
/* The children of dji_glasses have these preloaded too, so the real one is looked up at the first call */
/* NULL: search after this library. &fn is not ours when a mod loaded before hooks it too (core.display hooks
 * CoreRoot__DoesNeedUpdate); searching after that one finds our own hook, which then calls itself */
#define REAL(ret, fn, ...) \
    static ret (*real)(__VA_ARGS__); \
    if (!real) real = (ret (*)(__VA_ARGS__))tg_sym_next(#fn, NULL)

/* MxNotificationNotification */
#define LINE_CAPTION 0x48        /* for the line */
#define NOTE_CAPTION 0x58       /* for the message box */
#define NOTE_LEVEL 0x78
#define NOTE_KIND 0x80
#define NOTE_CODE 0x84
static int is_note(const void *n, int kind, int code)
{
    return n && *(const int32_t *)((const char *)n + NOTE_KIND) == kind &&
           *(const int32_t *)((const char *)n + NOTE_CODE) == code;
}
/* "Connecting to DJI O4 Air Unit"; in Status "Aircraft and remote controller disconnected" */
#define CONNECTING(n)     is_note(n, 6, 16)
#define CONNECT_FAILED(n) is_note(n, 8, 12)     /* "Connection failed. Try to link …" (DuPairingPairing) */

static const tg_host *H;
static const tg_display_api *g_display, *g_overlay;    /* g_overlay: with overlay_shown, NULL with an older core */
static volatile int g_on, g_pending;
static void *volatile g_root;
static int g_row = -1;

int stock_ui_analog(void) { return __atomic_load_n(&g_on, __ATOMIC_RELAXED); }
void stock_ui_row(int row) { g_row = row; }

/* ---- what the UI calls ---------------------------------------------------- */

static void (*g_set_visible)(void *, unsigned char);
static void *(*g_new_str)(const char *);
/* UI thread; the _next ones for apply(), written while none is pending */
static int g_connecting, g_connecting_next;
static char g_message[STOCK_UI_MESSAGE], g_message_next[STOCK_UI_MESSAGE];

EXPORT void DuNotificationViewCapsule_UpdateCaption(void *self, void *note)
{
    REAL(void, DuNotificationViewCapsule_UpdateCaption, void *, void *);
    void *ours[0x100 / sizeof(void *)] = { 0 };
    if (stock_ui_analog() && g_set_visible && CONNECTING(note)) {
        void *s = g_connecting && g_new_str ? g_new_str("Connecting to Analog") : NULL;
        if (!s) { g_set_visible(self, 0); return; }
        ours[LINE_CAPTION / sizeof(void *)] = s;        /* all it reads: the caption and the level */
        memcpy((char *)ours + NOTE_LEVEL, (char *)note + NOTE_LEVEL, 4);
        note = ours;
    }
    if (real) real(self, note);
}

/* The same box says that there is no signal, unless the UI has something of its own to say. Of a
 * notification it reads the caption and, at 0x90 and 0xa0, the classes of two optional extras. */
static void *g_toast_class;
static int64_t g_refused;               /* UI thread: until when the refusal is shown, 0: none */
#define ARMED "Disarm the aircraft before switching to Analog"
static const char *g_why = ARMED;       /* UI thread: what the refusal says */
static const char *volatile g_why_next; /* for refuse_now() */

EXPORT void DuNotificationViewToast_PopUpWithNotification(void *self, void *note)
{
    REAL(void, DuNotificationViewToast_PopUpWithNotification, void *, void *);
    void *ours[0x100 / sizeof(void *)] = { 0 };
    if (g_refused && *(void **)self == g_toast_class && !stock_ui_analog()) {       /* the answer to a press goes first */
        if (g_new_str && (ours[NOTE_CAPTION / sizeof(void *)] = g_new_str(g_why))) note = ours;
    } else if (stock_ui_analog() && (CONNECT_FAILED(note) || (!note && *(void **)self == g_toast_class))) {
        note = NULL;            /* none */
        if (g_message[0] && g_new_str && (ours[NOTE_CAPTION / sizeof(void *)] = g_new_str(g_message))) note = ours;
    }
    if (real) real(self, note);
}

static __thread int t_title;

EXPORT void DuStatusMenuStatusMenuDataSource_onUavType(void *self, void *sender)
{
    REAL(void, DuStatusMenuStatusMenuDataSource_onUavType, void *, void *);
    t_title = stock_ui_analog();
    if (real) real(self, sender);
    t_title = 0;
}

EXPORT void *DuUAVUAV__GetName(void *self)
{
    REAL(void *, DuUAVUAV__GetName, void *);
    void *s = t_title && g_new_str ? g_new_str("ANALOG") : NULL;
    return s ? s : real ? real(self) : NULL;
}

/* The Status menu's rows are made from a list of notifications; which one a row is from is seen when
 * the stock function takes it out of the list. */
#define ITEM_VALUE 0x20         /* MxBindableMenuItemData */
#define ITEM_TITLE 0x80
static __thread int t_row;
static __thread void *t_note;
static void *(*g_share_str)(void *);
static void (*g_set_frame)(void *value, const void *ref);
static void *g_channel_row;     /* UI thread: the data of the row that names the channel list */

EXPORT void *MxContainerObjectList_At(void *list, int i)
{
    REAL(void *, MxContainerObjectList_At, void *, int);
    void *o = real ? real(list, i) : NULL;
    if (t_row) t_note = o;
    return o;
}

EXPORT void *DuStatusMenuStatusMenuDataSource_At(void *self, int i)
{
    REAL(void *, DuStatusMenuStatusMenuDataSource_At, void *, int);
    static const void *const none[3];           /* a null ref: the picture's first frame, not the warning */
    t_note = NULL;
    t_row = stock_ui_analog();
    char *item = real ? real(self, i) : NULL;
    const int ours = t_row && item && g_share_str && g_set_frame && CONNECTING(t_note);
    t_row = 0;
    void *s = ours ? g_new_str("Select the channel in More > tinkerglass > Mods > Analog FPV") : NULL;
    if (s) {
        *(void **)(item + ITEM_TITLE) = g_share_str(s);
        if (*(void **)(item + ITEM_VALUE)) g_set_frame(*(void **)(item + ITEM_VALUE), none);
        g_channel_row = item;
    } else if (item == g_channel_row) g_channel_row = NULL;
    return item;
}

/* OK on that row opens the channel list, by a launch request as `tg dev open analog` does. A row without an
 * action (only an image, as this notification's) is an IndexedImageListItem, which leaves its activate slot
 * empty; ours gets one, and a reused item has it taken away again. EwSignal calls a slot as fn(obj, sender)
 * when obj is set. */
#define LIST_ITEM_ACTIVATE 0x248        /* MxBindableListItem: what OK on it signals */
typedef struct { void *obj, *fn; } ew_slot;

static void open_channels(void *item, void *sender)
{
    (void)item; (void)sender;
    char prefix[300], path[TG_REQUEST_PATH];
    snprintf(prefix, sizeof prefix, "%s/%s", TG_PATH_RUN, TG_FILE_LAUNCH);
    /* the manifest's first menu entry: the channel list */
    if (tg_request_put(prefix, "analog", "analog.0\n", 9, path, sizeof path) < 0)
        TG_LOG(H, TG_WARN, "Status: cannot open the channel list: %s", strerror(errno));
    else TG_LOG(H, TG_INFO, "Status: channel list requested");
}

EXPORT void MxBindableIndexedImageListItem_InitializeWithData(void *self, void *data)
{
    REAL(void, MxBindableIndexedImageListItem_InitializeWithData, void *, void *);
    if (real) real(self, data);
    ew_slot *slot = (ew_slot *)((char *)self + LIST_ITEM_ACTIVATE);
    const int mine = slot->fn == (void *)open_channels;
    if (data && data == g_channel_row && stock_ui_analog()) { if (!slot->obj || mine) *slot = (ew_slot){ self, (void *)open_channels }; }
    else if (mine) *slot = (ew_slot){ NULL, NULL };
}

EXPORT int DuStatusMenuUavSwitchDataSource_OnGetToSetUavType(void *self)
{
    REAL(int, DuStatusMenuUavSwitchDataSource_OnGetToSetUavType, void *);
    if (stock_ui_analog() && g_row >= 0) return g_row;
    return real ? real(self) : -1;
}

/* The confirmed switch hands the new type to the radio's stock service, which has no radio yet. The UI
 * says that it is switching meanwhile. */
#define RADIO_SETTLE 12         /* rounds of the entry worker (250 ms) after the service has left */
static __thread int t_commit;
static volatile int g_type_waits;
static int g_type;
static void *(*g_auto_object)(void *, void *);
static void *g_product, *g_product_class;

EXPORT void DeviceMiscProductType_OnSetValue(void *self, int type)
{
    REAL(void, DeviceMiscProductType_OnSetValue, void *, int);
    if (t_commit && stock_ui_analog() && g_auto_object && request_digital()) {
        g_type = type;
        __atomic_store_n(&g_type_waits, 1, __ATOMIC_RELEASE);
        return;
    }
    if (real) real(self, type);
}

EXPORT void DuStatusMenuUavSwitchDataSource_onCommit(void *self, void *box)
{
    REAL(void, DuStatusMenuUavSwitchDataSource_onCommit, void *, void *);
    t_commit = 1;
    if (real) real(self, box);
    t_commit = 0;
}

static void set_type(void *arg)
{
    (void)arg;
    TG_LOG(H, TG_INFO, "the radio is back: switching to aircraft type %d", g_type);
    DeviceMiscProductType_OnSetValue(g_auto_object(g_product, g_product_class), g_type);
}

static void watch_aircraft(void *root);
EXPORT int CoreRoot__DoesNeedUpdate(void *root)     /* every round of the UI's loop; core.display does the same */
{
    REAL(int, CoreRoot__DoesNeedUpdate, void *);
    __atomic_store_n(&g_root, root, __ATOMIC_RELAXED);
    watch_aircraft(root);
    return real ? real(root) : 0;
}

/* Without an aircraft the UI hides its REC sign again and again */
static int g_rec;                       /* UI thread: the sign is ours */

EXPORT void DuOSDRecordIndicators_hideBothRec(void *self)
{
    REAL(void, DuOSDRecordIndicators_hideBothRec, void *);
    if (real && !g_rec) real(self);
}

/* Record in the shortcut bar: grey and dead without an aircraft */
EXPORT int DuQuickBarRecordCaptureItem_configFrameNumber(void *self)
{
    REAL(int, DuQuickBarRecordCaptureItem_configFrameNumber, void *);
    return stock_ui_analog() || !real ? 0 : real(self);         /* 0: white */
}

EXPORT void DuQuickBarRecordCaptureItem_OnSetActive(void *self, unsigned char active)
{
    REAL(void, DuQuickBarRecordCaptureItem_OnSetActive, void *, unsigned char);
    if (real) real(self, stock_ui_analog() ? (unsigned char)record_runs() : active);
}

EXPORT void DuQuickBarRecordCaptureItem_onTap(void *self, void *sender)
{
    REAL(void, DuQuickBarRecordCaptureItem_onTap, void *, void *);
    if (record_press(RECORD_BY_QUICK_BAR, 0)) DuQuickBarRecordCaptureItem_OnSetActive(self, 0);
    else if (real) real(self, sender);
}

/* ---- the OSD (UI thread) -------------------------------------------------- */

static struct {
    int (*count)(void *);
    void *(*at)(void *, int);
    int (*get_opacity)(void *);
    void (*set_opacity)(void *, int);
    void (*capsule_event)(void *, void *), (*toast_event)(void *, void *);
    void *osd, *record, *indicators, *notes, *capsule, *toast, *sd, *batt;
    void *(*create_bmp)(int, uint64_t, uint64_t, int);
    void *(*lock_bmp)(void *, int, uint64_t, uint64_t, int, int);
    void (*unlock_bmp)(void *);
    void *(*new_obj)(const void *, long);
    void *res_bmp;
    void (*rec_flicker)(void *, void *, unsigned char);
    void *(*load_str)(const void *), *rec_literals;
    void *idle, *idle_class;
    void (*become_busy)(void *), (*leave_busy)(void *);
    int (*idle_state)(void *), (*has_reason)(void *);
} U;

/* While analog the OSD keeps only what is the goggles' own: the last aircraft's type decides what else it has
 * (an Avata 2 adds height, distance, speeds and its flight mode), and none of it is about analog. The rest is
 * drawn with opacity 0, the obstacle layer's too. ViewsImage is the centre cross, by its exact class: the
 * flight mode is a subclass of it. */
static const char *const KEEP[] = {
    "__vmt_DuOSDGlassBatteryIndicator", "__vmt_DuOSDRecordAndCapture", "__vmt_DuOSDScreenRecordIcon",
    "__vmt_DuSafetyFrameSafetyFrameView", "__vmt_ViewsImage", "__vmt_DuOSDAuxiliaryLineView",
};
#define NKEEP ((int)(sizeof KEEP / sizeof KEEP[0]))
#define ANCESTOR 0x10           /* in a class's vmt, its ancestor's (libew_gls.so of fw 01.00.1600) */
#define IMAGE_OPACITY 0x8c      /* ViewsImage's opacity, as ViewsImage_OnSetOpacity stores it */
static void *g_keep[NKEEP], *g_group_class, *g_image_class, *g_oa_layer;
static void (*g_image_opacity)(void *, int);
#define GONE_MAX 96
static struct { void *view; int image; bg_supp s; } g_gone[GONE_MAX];
static int g_ngone;
static bg_view g_cards[2];      /* the goggles' SD card, then the aircraft's */
static bg_view g_batt;          /* the goggles' battery */

/* What the UI shows when only the goggles record: the REC sign with the time, in place of the cards.
 * Which time is chosen by a name, one of the UI's string literals. */
#define REC_OF_GOGGLES 0x5e0            /* after __vmt_DuOSDRecStateGroup */
static void show_rec(void *indicators, int rec)
{
    if (!indicators || rec == g_rec || !U.rec_flicker) return;
    g_rec = rec;
    if (rec) U.rec_flicker(indicators, U.load_str((char *)U.rec_literals + REC_OF_GOGGLES), 0);
    else DuOSDRecordIndicators_hideBothRec(indicators);
}

static void *vmt_of(void *o) { return o ? *(void **)o : NULL; }

static void *child(void *group, void *vmt, int nth)     /* the nth of a class; -1: the last of several */
{
    void *found = NULL;
    int k = 0;
    for (int i = 0, n = group ? U.count(group) : 0; i < n; i++) {
        void *v = U.at(group, i);
        if (vmt_of(v) != vmt) continue;
        if (nth < 0) { if (k++) found = v; }
        else if (k++ == nth) return v;
    }
    return found;
}

static int is_a(void *o, void *cls)
{
    for (void *v = vmt_of(o); v; v = *(void **)((char *)v + ANCESTOR)) if (v == cls) return 1;
    return 0;
}
static int image_opacity(void *v) { return *(int32_t *)((char *)v + IMAGE_OPACITY); }

/* One child of the OSD or its obstacle layer: hidden while analog unless it is the goggles' own */
static void gone_tick(void *v, int on, int seen[GONE_MAX])
{
    void *cls = vmt_of(v);
    for (int k = 0; k < NKEEP; k++) if (cls == g_keep[k]) return;
    const int image = is_a(v, g_image_class);
    if (image ? !g_image_opacity : !is_a(v, g_group_class)) return;     /* gestures, accessibility: nothing drawn */
    int i = 0;
    while (i < g_ngone && g_gone[i].view != v) i++;
    if (i == g_ngone) {
        if (!on || i == GONE_MAX) return;
        g_gone[g_ngone++] = (typeof(g_gone[0])){ v, image, { 0, 0 } };
    } else if (g_gone[i].image != image) g_gone[i] = (typeof(g_gone[0])){ v, image, { 0, 0 } };   /* its memory reused */
    seen[i] = 1;
    if (image) bgsupp_tick(&g_gone[i].s, on, v, image_opacity, g_image_opacity);
    else bgsupp_tick(&g_gone[i].s, on, v, U.get_opacity, U.set_opacity);
}

static void gone_apply(void *root, void *osd, int on)
{
    if (!on && !g_ngone) return;
    /* Leaving too walks the children: rounds are 250 ms apart, and a view the UI dropped meanwhile may be freed */
    int seen[GONE_MAX] = { 0 };
    void *oa = child(root, g_oa_layer, 0);
    for (int i = 0, n = U.count(osd); i < n; i++) gone_tick(U.at(osd, i), on, seen);
    for (int i = 0, n = oa ? U.count(oa) : 0; i < n; i++) gone_tick(U.at(oa, i), on, seen);
    if (!on) { g_ngone = 0; return; }
    for (int i = 0; i < g_ngone;)       /* a view the UI took away is not touched again */
        if (seen[i]) i++;
        else { g_gone[i] = g_gone[--g_ngone]; seen[i] = seen[g_ngone]; }
}

/* A connected aircraft keeps the goggles from going to sleep. So does analog, with a picture or without: the
 * screensaver would cover the noise of a weak signal, and the picture when the transmitter is switched on.
 * Only the state, again whenever it is lost, and no reason of our own (EnterBusy): DJI's UI takes a reason it does not
 * know for a liveview and starts its own, which then keeps the video plane. */
enum { ACTIVE = 0, SCREENSAVER = 1, BUSY = 3, AWAY = 4 };       /* MxPowerManagement::IdleManager's */
static void stay_awake(int on)
{
    static int held;
    if ((!on && !held) || !U.become_busy || !g_auto_object) return;
    void *idle = g_auto_object(U.idle, U.idle_class);
    if (!idle) return;
    const int state = U.idle_state(idle);
    if (on && (state == ACTIVE || state == SCREENSAVER || state == AWAY)) {
        if (state == SCREENSAVER) TG_LOG(H, TG_INFO, "screensaver closed");
        U.become_busy(idle);
    }
    if (!on && state == BUSY && !(U.has_reason(idle) & 0xff)) U.leave_busy(idle);
    held = on;
}

/* ---- is an O4 aircraft flying? (UI thread, 4 times a second) --------------
 * DJI's own summary for the OSD. Seen with an O4 Pro: it follows arming and disarming within half a second. */
static int g_flying;
static struct { void *status, *status_class; int (*connected)(void *), (*motors)(void *); } A;

static int64_t mono_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static void toast_again(void *root)
{
    void *t = child(child(root, U.notes, 0), U.toast, 0);
    if (t) U.toast_event(t, t);
}

static void watch_aircraft(void *root)
{
    static int64_t next, until;
    const int64_t now = mono_ms();
    if (now < next || !A.motors || !g_auto_object || !root || !child(root, U.osd, 0)) return;
    next = now + 250;
    if (g_refused && now >= g_refused) { g_refused = 0; toast_again(root); }
    void *s = g_auto_object(A.status, A.status_class);      /* with analog on there is no aircraft, unless that failed */
    __atomic_store_n(&g_flying, s ? stock_ui_is_flying(A.connected(s) & 0xff, A.motors(s) & 0xff, now, &until) : 0, __ATOMIC_RELAXED);
}

int stock_ui_flying(void) { return __atomic_load_n(&g_flying, __ATOMIC_RELAXED); }

static void refuse_with(const char *why)
{
    void *root = __atomic_load_n(&g_root, __ATOMIC_RELAXED);
    g_why = why;
    g_refused = mono_ms() + 6000;
    if (root && U.toast_event) toast_again(root);
}

void stock_ui_refuse(void) { refuse_with(ARMED); }

static void refuse_now(void *arg)
{
    (void)arg;
    refuse_with(__atomic_load_n(&g_why_next, __ATOMIC_ACQUIRE));
}

void stock_ui_refuse_later(const char *why)
{
    __atomic_store_n(&g_why_next, why, __ATOMIC_RELEASE);
    if (g_display) g_display->ui_post(refuse_now, NULL);
}

static int g_hud_battery;           /* our HUD has a value for the goggles' battery; as g_connecting_next */
static int g_settled = 1;           /* atomic: digital, and everything hidden is back */

static void apply(void *arg)
{
    static int was;
    void *root = __atomic_load_n(&g_root, __ATOMIC_RELAXED);
    const int on = stock_ui_analog();
    (void)arg;
    void *osd = root ? child(root, U.osd, 0) : NULL;
    stay_awake(on);
    if (osd) {
        void *indicators = child(child(osd, U.record, 0), U.indicators, 0);
        const int rec = on && U.rec_flicker && record_runs();
        if (g_group_class) gone_apply(root, osd, on);
        /* DJI's battery goes only while ours is on the screen with a value: a pilot never has none */
        if (U.batt) bgview_tick(&g_batt, on && g_hud_battery && g_overlay && g_overlay->overlay_shown(),
                                child(osd, U.batt, 0), U.get_opacity, U.set_opacity);
        for (int i = 0; i < 2; i++) {
            bgview_tick(&g_cards[i], i ? on : rec, child(indicators, U.sd, i ? -1 : 0), U.get_opacity, U.set_opacity);
        }
        show_rec(indicators, rec);
        const int said = strcmp(g_message, g_message_next) != 0;
        if (said) memcpy(g_message, g_message_next, sizeof g_message);
        const int line = on != was || g_connecting != g_connecting_next;
        g_connecting = g_connecting_next;
        if (line || said) {        /* those that are shown now came in before: let them look again */
            void *notes = child(root, U.notes, 0), *c = child(notes, U.capsule, 0), *t = child(notes, U.toast, 0);
            if (c && line) U.capsule_event(c, c);
            if (t) U.toast_event(t, t);
            if (on != was) TG_LOG(H, TG_INFO, "the stock UI's O4 parts are %s", on ? "hidden" : "back");
            was = on;
        }
        if (!on && !g_batt.s.suppressed) __atomic_store_n(&g_settled, 1, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&g_pending, 0, __ATOMIC_RELEASE);
}

void stock_ui_set(int analog, int connecting, int hud_battery, const char *message)
{
    static int digital;
    if (!g_display) return;
    digital = analog ? 0 : digital + 1;
    if (digital >= RADIO_SETTLE && __atomic_load_n(&g_type_waits, __ATOMIC_ACQUIRE) && g_display->ui_post(set_type, NULL) == 0)
        __atomic_store_n(&g_type_waits, 0, __ATOMIC_RELAXED);
    if (analog != g_on) { __atomic_store_n(&g_on, analog, __ATOMIC_RELAXED); __atomic_store_n(&g_settled, 0, __ATOMIC_RELAXED); }
    /* while analog always again: the UI builds and changes its views as it likes */
    if ((!analog && __atomic_load_n(&g_settled, __ATOMIC_RELAXED)) || __atomic_load_n(&g_pending, __ATOMIC_ACQUIRE)) return;
    g_connecting_next = analog && connecting;
    g_hud_battery = analog && hud_battery;
    snprintf(g_message_next, sizeof g_message_next, "%s", analog ? message : "");
    __atomic_store_n(&g_pending, 1, __ATOMIC_RELAXED);
    if (g_display->ui_post(apply, NULL) < 0) __atomic_store_n(&g_pending, 0, __ATOMIC_RELAXED);
}

/* ---- the tile's picture --------------------------------------------------- */

#define TILE_W 200      /* of DuStatusMenuUavSwitchIndexedImageMenuItem's image */
#define TILE_H 120
static unsigned char g_icon[TILE_W * TILE_H * 4];
static int g_icon_ok;
static uint64_t xy(int x, int y) { return (uint32_t)x | (uint64_t)(uint32_t)y << 32; }

static void icon_load(void)     /* NC01: size, RGBA; into the middle, as the UI's premultiplied BGRA */
{
    static unsigned char line[256 * 4];
    unsigned char h[12];
    char p[256];
    H->path(TG_PATH_KIND_FILES, NULL, p, (int)sizeof p - 24);
    strcat(p, "/assets/tile.rgba");
    int fd = open(p, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return;
    if (read(fd, h, 12) == 12 && !memcmp(h, "NC01", 4)) {
        const int w = h[4] | h[5] << 8, n = h[8] | h[9] << 8, x0 = (TILE_W - w) / 2, y0 = (TILE_H - n) / 2;
        g_icon_ok = w > 0 && n > 0 && w <= TILE_W && n <= TILE_H;
        for (int y = 0; g_icon_ok && y < n; y++) {
            if (read(fd, line, (size_t)w * 4) != w * 4) { g_icon_ok = 0; break; }
            for (int x = 0; x < w; x++) {
                unsigned char *d = g_icon + ((y0 + y) * TILE_W + x0 + x) * 4;
                const unsigned a = line[4 * x + 3];
                for (int c = 0; c < 3; c++) d[c] = (unsigned char)((line[4 * x + 2 - c] * a + 127) / 255);
                d[3] = (unsigned char)a;
            }
        }
    }
    close(fd);
}

void *stock_ui_icon(void)
{
    if (!g_icon_ok) return NULL;
    unsigned char *raw = U.create_bmp(0, xy(TILE_W, TILE_H), 0, 1);
    unsigned char *lk = raw ? U.lock_bmp(raw, 0, 0, xy(TILE_W, TILE_H), 0, 1) : NULL;
    if (!lk) return NULL;
    unsigned char *px = *(unsigned char **)lk;
    const int dx = *(int *)(lk + 8), dy = *(int *)(lk + 12), ok = px && dx == 4 && dy >= TILE_W * 4;
    for (int y = 0; ok && y < TILE_H; y++) memcpy(px + (long)y * dy, g_icon + y * TILE_W * 4, TILE_W * 4);
    U.unlock_bmp(lk);
    unsigned char *o = ok ? U.new_obj(U.res_bmp, 0) : NULL;
    if (!o) return NULL;
    *(void **)(o + 40) = raw;           /* a ResourcesBitmap around it, as core.menu does for its icons */
    memcpy(o + 48, raw + 12, 4);
    memcpy(o + 52, raw + 20, 4);
    memcpy(o + 56, raw + 4, 8);
    o[65] = 1;
    return o;
}

/* ---- */

/* From the entry worker, when libew_gls.so is loaded */
void stock_ui_start(const tg_host *host)
{
    H = host;
    int ok = 1;
#define S(f, n) (ok &= (*(void **)&(f) = tg_sym(n)) != NULL)
    S(U.count, "CoreGroup_CountViews"); S(U.at, "CoreGroup_GetViewAtIndex");
    S(U.get_opacity, "CoreGroup_OnGetOpacity"); S(U.set_opacity, "CoreGroup__OnSetOpacity");
    S(U.capsule_event, "DuNotificationViewCapsule_onEvent"); S(U.toast_event, "DuNotificationViewToast_onEvent");
    S(U.toast, "__vmt_DuNotificationViewToast");
    S(U.osd, "__vmt_DuOSDView"); S(U.record, "__vmt_DuOSDRecordAndCapture"); S(U.indicators, "__vmt_DuOSDRecordIndicators");
    S(U.sd, "__vmt_DuOSDSDStateGroup"); S(U.notes, "__vmt_DuNotificationViewView"); S(U.capsule, "__vmt_DuNotificationViewCapsule");
    U.batt = tg_sym("__vmt_DuOSDGlassBatteryIndicator");
    S(U.create_bmp, "EwCreateBitmap"); S(U.lock_bmp, "EwLockBitmap"); S(U.unlock_bmp, "EwUnlockBitmap");
    S(U.new_obj, "EwNewObjectIndirect"); S(U.res_bmp, "__vmt_ResourcesBitmap");
    S(g_set_visible, "CoreGroup__OnSetVisible"); S(g_new_str, "EwNewStringAnsi");
    S(g_share_str, "EwShareString"); S(g_set_frame, "MxBindableMenuItemIndexedImageValue_OnSetValueRef");
#undef S
    if (tg_sym("DeviceMiscgProductType") && tg_sym("__vmt_DeviceMiscProductType")) {
        g_product = tg_sym("DeviceMiscgProductType");
        g_product_class = tg_sym("__vmt_DeviceMiscProductType");
        *(void **)&g_auto_object = tg_sym("EwGetAutoObject");
    }
    A.status = tg_sym("DuOSDgCommonStatus");
    A.status_class = tg_sym("__vmt_DuOSDCommonStatus");
    *(void **)&A.connected = tg_sym("DuOSDCommonStatus_OnGetIsUavConnectedProp");
    if (A.status && A.status_class && A.connected) *(void **)&A.motors = tg_sym("DuOSDCommonStatus_OnGetIsMotorUpProp");
    if (!A.motors) TG_LOG(H, TG_WARN, "this UI does not tell whether an aircraft is armed");
    U.idle = tg_sym("DuPowerManagementgIdleManager");
    U.idle_class = tg_sym("__vmt_DuPowerManagementIdleManager");
    *(void **)&U.idle_state = tg_sym("MxPowerManagementIdleManager_OnGetState");
    *(void **)&U.has_reason = tg_sym("MxPowerManagementIdleManager_Busy");
    *(void **)&U.leave_busy = tg_sym("MxPowerManagementIdleManager_onLeaveBusy");
    if (U.idle && U.idle_class && U.idle_state && U.has_reason && U.leave_busy)
        *(void **)&U.become_busy = tg_sym("MxPowerManagementIdleManager_onBecomeBusy");
    *(void **)&U.load_str = tg_sym("EwLoadString");
    U.rec_literals = tg_sym("__vmt_DuOSDRecStateGroup");
    if (U.load_str && U.rec_literals) *(void **)&U.rec_flicker = tg_sym("DuOSDRecordIndicators_flickerTopRec");
    for (int i = 0; i < NKEEP; i++) g_keep[i] = tg_sym(KEEP[i]);
    g_group_class = tg_sym("__vmt_CoreGroup");
    g_image_class = tg_sym("__vmt_ViewsImage");
    g_oa_layer = tg_sym("__vmt_DuOSDOALayer");
    if (g_image_class) *(void **)&g_image_opacity = tg_sym("ViewsImage_OnSetOpacity");
    if (!g_group_class || !g_image_opacity) TG_LOG(H, TG_WARN, "the OSD keeps some of the last aircraft's parts in analog: missing symbols");
    const tg_display_api *d = host->service_get(TG_SERVICE_DISPLAY, 2);
    if (!ok || !d) { TG_LOG(H, TG_WARN, "the stock UI keeps its O4 parts: missing %s", d ? "symbols" : "core.display"); return; }
    g_toast_class = U.toast;
    icon_load();
    g_display = d;
    g_overlay = host->service_get(TG_SERVICE_DISPLAY, 3);
}
