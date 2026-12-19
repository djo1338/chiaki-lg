#include "input.h"
#include "app_log.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <fcntl.h>
#include <unistd.h>
#include <dirent.h>
#include <pthread.h>
#include <errno.h>

#include <sys/ioctl.h>
#include <sys/select.h>
#include <time.h>
#include <linux/input.h>

// ── Fallback defines for old kernel headers (pre-3.16 webOS sysroot) ──────────
// These gamepad layout aliases were added in Linux 3.16.
// The webOS toolchain sysroot ships with older headers that only have BTN_A/B/X/Y.
#ifndef BTN_SOUTH
#define BTN_SOUTH    0x130   /* BTN_A  — Cross / A  */
#endif
#ifndef BTN_EAST
#define BTN_EAST     0x131   /* BTN_B  — Circle / B */
#endif
#ifndef BTN_NORTH
#define BTN_NORTH    0x133   /* BTN_X  — Square / X     (confusingly, kernel maps Xbox-X to NORTH) */
#endif
#ifndef BTN_WEST
#define BTN_WEST     0x134   /* BTN_Y  — Triangle / Y   (confusingly, kernel maps Xbox-Y to WEST)  */
#endif
#ifndef BTN_DPAD_UP
#define BTN_DPAD_UP    0x220
#define BTN_DPAD_DOWN  0x221
#define BTN_DPAD_LEFT  0x222
#define BTN_DPAD_RIGHT 0x223
#endif
#ifndef BUS_VIRTUAL
#define BUS_VIRTUAL    0x06
#endif
#ifndef BTN_RECORD
#define BTN_RECORD     0x167   /* Xbox Series X|S capture/share button */
#endif

#include <chiaki/controller.h>

// ── webOS magic key codes (TV remote via SDL_KEYDOWN) ─────────────────────────
#define WEBOS_KEY_UP        1073741906
#define WEBOS_KEY_DOWN      1073741905
#define WEBOS_KEY_LEFT      1073741904
#define WEBOS_KEY_RIGHT     1073741903
#define WEBOS_KEY_OK        13
#define WEBOS_KEY_BACK      1073742094
#define WEBOS_KEY_RED       403
#define WEBOS_KEY_GREEN     404
#define WEBOS_KEY_YELLOW    405
#define WEBOS_KEY_BLUE      406

// ── Evdev bit-test helper ──────────────────────────────────────────────────────
#define EVDEV_BITS_TEST(arr, bit) \
    (((arr)[(bit) / 8]) & (1 << ((bit) % 8)))

// ── Per-device state ───────────────────────────────────────────────────────────
#define MAX_GAMEPADS 4

// ── Touchpad chord: Select+Start → Touchpad (for Xbox controllers) ──────────
// When Select or Start is pressed alone, we defer emitting SHARE/OPTIONS for
// up to CHORD_WINDOW_MS to see if the other button follows.  If both arrive
// within the window → emit TOUCHPAD instead.  BTN_RECORD (Xbox Series capture
// button) maps directly to TOUCHPAD with no deferral.
#define CHORD_WINDOW_MS 100

typedef struct {
    bool            select_held;    // physical Select is currently down
    bool            start_held;     // physical Start is currently down
    bool            chord_active;   // chord detected → TOUCHPAD is pressed
    uint16_t        pending_btn;    // BTN_SELECT or BTN_START (0 = none)
    struct timespec pending_ts;     // when the pending button was pressed
    uint32_t        tap_pending;    // chiaki button bit needing immediate release after tap
} ChordState;

typedef struct {
    int  fd;
    char path[64];
    int  abs_min[ABS_CNT];
    int  abs_max[ABS_CNT];
    ChordState chord;
    bool    ff_ok;   // FF_RUMBLE supported and the node is open read-write
    int16_t ff_id;   // uploaded rumble effect id, -1 if none yet
    bool is_ps;      // Sony pad (DualShock 4 / DualSense): face buttons are physically labelled
    int  ps_layout;  // 0 = legacy (unknown), 1 = triggers on ABS_RX/RY, 2 = triggers on ABS_Z/RZ
} GamepadDev;

// ── DualShock 4 / DualSense touchpad (separate evdev node) ──────────────────
// The pad's touchpad is exposed as its own device ("... Touchpad") with
// multitouch slots and BTN_LEFT for the physical click. We forward the finger
// positions together with the TOUCHPAD button, exactly like a real pad does, so
// the console can tell left-click from right-click (PS2 classics use the left
// half as Select and the right half as Start).
#define TP_SLOTS 2
#define CHIAKI_TP_W 1920
#define CHIAKI_TP_H 942          // DualShock 4 touchpad height
#define CHIAKI_TP_H_DUALSENSE 1080  // as chiaki-ng (0..1079) when a DualSense is announced

typedef struct {
    int  fd;
    int  min_x, max_x, min_y, max_y;
    int  out_h;                // chiaki touch Y range: CHIAKI_TP_H or CHIAKI_TP_H_DUALSENSE
    int  slot;                 // current MT slot (-1 = ignore)
    struct {
        bool active, has_x, has_y;
        int  x, y;
        int  cid;              // chiaki touch id (-1 = not started)
    } s[TP_SLOTS];
} TouchpadDev;

struct InputContext {
    TouchpadDev   tp;
    ChiakiControllerState state;
    pthread_mutex_t       state_mutex;

    GamepadDev    pads[MAX_GAMEPADS];
    int           num_pads;

    pthread_mutex_t ff_mutex;   // guards pad fds against close while rumbling, and the fields below
    unsigned        rumble_events;   // console rumble events this session
    unsigned        rumble_errors;
    int             rumble_percent;  // PS5 vibration intensity: 100/50/33, -1 = Off

    // DualSense haptics stream turned into rumble (see input_haptics_frame)
    unsigned        haptic_frames;         // frames received this session
    unsigned        haptic_frames_active;  // frames above the noise floor
    unsigned        haptic_frames_invalid;
    unsigned        haptic_updates;        // rumble updates sent from haptics
    uint32_t        haptic_sum;            // strengths of the current window
    unsigned        haptic_count;          // frames in the current window
    bool            haptic_on;             // last haptic rumble update was non-zero

    pthread_t     reader_thread;
    volatile bool running;

    ChiakiSession *session;
};

// ── Normalize evdev ABS value → int16 ─────────────────────────────────────────
static int16_t normalize_axis(int val, int min, int max)
{
    if (max == min) return 0;
    int32_t scaled = (int32_t)(((int64_t)(val - min) * 65534) / (max - min)) - 32767;
    if (scaled >  32767) scaled =  32767;
    if (scaled < -32768) scaled = -32768;
    return (int16_t)scaled;
}

// ── Monotonic clock helper ─────────────────────────────────────────────────────
static void get_monotonic(struct timespec *ts)
{
    clock_gettime(CLOCK_MONOTONIC, ts);
}

static long ms_elapsed(const struct timespec *from)
{
    struct timespec now;
    get_monotonic(&now);
    return (now.tv_sec - from->tv_sec) * 1000L +
           (now.tv_nsec - from->tv_nsec) / 1000000L;
}

// ── Flush a deferred chord-pending button as its normal mapping ───────────────
static void chord_flush_pending(ChiakiControllerState *st, ChordState *ch)
{
    if (ch->pending_btn == BTN_SELECT) {
        st->buttons |= CHIAKI_CONTROLLER_BUTTON_SHARE;
        app_log("[INPUT] Chord timeout — flushing Select as Share\n");
    } else if (ch->pending_btn == BTN_START) {
        st->buttons |= CHIAKI_CONTROLLER_BUTTON_OPTIONS;
        app_log("[INPUT] Chord timeout — flushing Start as Options\n");
    }
    ch->pending_btn = 0;
}

// ── Map evdev EV_KEY → chiaki button (with Select+Start chord detection) ─────
// Returns true if state was modified, false otherwise.
static bool apply_key_event(ChiakiControllerState *st, GamepadDev *pad,
                            uint16_t code, int32_t val)
{
    bool pressed = (val != 0);
    ChordState *ch = &pad->chord;

    // ── BTN_RECORD: Xbox Series capture button → Touchpad (direct, no chord) ─
    if (code == BTN_RECORD) {
        if (pressed) st->buttons |= CHIAKI_CONTROLLER_BUTTON_TOUCHPAD;
        else         st->buttons &= ~CHIAKI_CONTROLLER_BUTTON_TOUCHPAD;
        return true;
    }

    // ── Select / Start: chord detection for Touchpad ─────────────────────────
    if (code == BTN_SELECT || code == BTN_START) {
        bool is_select = (code == BTN_SELECT);

        if (pressed) {
            if (is_select) ch->select_held = true;
            else           ch->start_held  = true;

            // Check if the other button is already pending → chord!
            bool other_pending = (is_select && ch->pending_btn == BTN_START) ||
                                 (!is_select && ch->pending_btn == BTN_SELECT);
            bool other_held    = is_select ? ch->start_held : ch->select_held;

            if (other_pending || (other_held && ch->chord_active)) {
                // Chord detected — clear any individual presses, set touchpad
                st->buttons &= ~(CHIAKI_CONTROLLER_BUTTON_SHARE |
                                 CHIAKI_CONTROLLER_BUTTON_OPTIONS);
                st->buttons |= CHIAKI_CONTROLLER_BUTTON_TOUCHPAD;
                ch->chord_active = true;
                ch->pending_btn  = 0;
                app_log("[INPUT] Chord detected: Select+Start → Touchpad\n");
                return true;
            }

            // No chord yet — defer this button
            ch->pending_btn = code;
            get_monotonic(&ch->pending_ts);
            return false;  // don't send state yet; wait for chord window
        }
        else {
            // Release
            if (is_select) ch->select_held = false;
            else           ch->start_held  = false;

            if (ch->chord_active) {
                // Releasing one of the chord buttons → clear touchpad
                if (!ch->select_held && !ch->start_held) {
                    st->buttons &= ~CHIAKI_CONTROLLER_BUTTON_TOUCHPAD;
                    ch->chord_active = false;
                    app_log("[INPUT] Chord released: Touchpad cleared\n");
                }
                return true;
            }

            // If this button was still pending (quick tap+release before window),
            // flush it as a press; caller will send an immediate release via tap_pending.
            if (ch->pending_btn == code) {
                uint32_t btn_bit = is_select ? CHIAKI_CONTROLLER_BUTTON_SHARE
                                             : CHIAKI_CONTROLLER_BUTTON_OPTIONS;
                st->buttons |= btn_bit;
                ch->pending_btn  = 0;
                ch->tap_pending  = btn_bit;  // signal immediate release needed
                return true;
            }

            // Normal release (was already flushed as individual button)
            if (is_select) st->buttons &= ~CHIAKI_CONTROLLER_BUTTON_SHARE;
            else           st->buttons &= ~CHIAKI_CONTROLLER_BUTTON_OPTIONS;
            return true;
        }
    }

    // ── All other buttons: direct mapping ────────────────────────────────────
    uint32_t btn = 0;
    switch (code) {
    case BTN_SOUTH:      btn = CHIAKI_CONTROLLER_BUTTON_CROSS;    break;
    case BTN_EAST:       btn = CHIAKI_CONTROLLER_BUTTON_MOON;     break;
    // Xbox pads report their labels (X=NORTH, Y=WEST); Sony pads report physical
    // positions (Triangle=NORTH, Square=WEST), so Square/Triangle swap.
    case BTN_NORTH:      btn = pad->is_ps ? CHIAKI_CONTROLLER_BUTTON_PYRAMID : CHIAKI_CONTROLLER_BUTTON_BOX;     break;
    case BTN_WEST:       btn = pad->is_ps ? CHIAKI_CONTROLLER_BUTTON_BOX     : CHIAKI_CONTROLLER_BUTTON_PYRAMID; break;
    case BTN_TL:         btn = CHIAKI_CONTROLLER_BUTTON_L1;       break;
    case BTN_TR:         btn = CHIAKI_CONTROLLER_BUTTON_R1;       break;
    case BTN_TL2: /* fall-through */ case BTN_TR2: return false;
    case BTN_MODE:       btn = CHIAKI_CONTROLLER_BUTTON_PS;       break;
    case BTN_THUMBL:     btn = CHIAKI_CONTROLLER_BUTTON_L3;       break;
    case BTN_THUMBR:     btn = CHIAKI_CONTROLLER_BUTTON_R3;       break;
    case BTN_DPAD_UP:    btn = CHIAKI_CONTROLLER_BUTTON_DPAD_UP;    break;
    case BTN_DPAD_DOWN:  btn = CHIAKI_CONTROLLER_BUTTON_DPAD_DOWN;  break;
    case BTN_DPAD_LEFT:  btn = CHIAKI_CONTROLLER_BUTTON_DPAD_LEFT;  break;
    case BTN_DPAD_RIGHT: btn = CHIAKI_CONTROLLER_BUTTON_DPAD_RIGHT; break;
    default: return false;
    }

    if (pressed) st->buttons |= btn;
    else         st->buttons &= ~btn;
    return true;
}

// ── Map evdev EV_ABS → chiaki sticks/triggers/dpad ────────────────────────────
static void apply_abs_event(ChiakiControllerState *st, GamepadDev *pad,
                             uint16_t code, int32_t val)
{
    int min = pad->abs_min[code];
    int max = pad->abs_max[code];

    // Sony pads: the kernel driver decides which axis pair is the right stick and
    // which pair is L2/R2 (hid-sony: sticks Z/RZ, triggers RX/RY; hid-playstation:
    // sticks RX/RY, triggers Z/RZ). The layout was detected at open time.
    if (pad->ps_layout) {
        bool trig_on_rx = (pad->ps_layout == 1);
        bool is_trig_l = trig_on_rx ? (code == ABS_RX) : (code == ABS_Z);
        bool is_trig_r = trig_on_rx ? (code == ABS_RY) : (code == ABS_RZ);
        bool is_stick_x = trig_on_rx ? (code == ABS_Z)  : (code == ABS_RX);
        bool is_stick_y = trig_on_rx ? (code == ABS_RZ) : (code == ABS_RY);
        if (is_trig_l || is_trig_r) {
            uint8_t v = (max > min) ? (uint8_t)(((int64_t)(val - min) * 255) / (max - min)) : 0;
            if (is_trig_l) st->l2_state = v; else st->r2_state = v;
            return;
        }
        if (is_stick_x) { st->right_x = normalize_axis(val, min, max); return; }
        if (is_stick_y) { st->right_y = normalize_axis(val, min, max); return; }
    }

    // Xbox Wireless Controller on webOS HID driver maps axes differently from
    // standard xpad. Confirmed via diagnostic logging:
    //   ABS_X  (0) = left stick X,  range 0-65535
    //   ABS_Y  (1) = left stick Y,  range 0-65535
    //   ABS_Z  (2) = right stick X, range 0-65535  (NOT L2!)
    //   ABS_RZ (5) = right stick Y, range 0-65535  (NOT R2!)
    //   ABS_GAS   (9)  = L2 trigger, range 0-1023
    //   ABS_BRAKE (10) = R2 trigger, range 0-1023
    //   ABS_RX (3) and ABS_RY (4) are not used by this driver.
    switch (code) {
    case ABS_X:    st->left_x  = normalize_axis(val, min, max); break;
    case ABS_Y:    st->left_y  = normalize_axis(val, min, max); break;
    // Right stick — standard mapping (DualSense / DualShock via hid-sony)
    case ABS_RX:   st->right_x = normalize_axis(val, min, max); break;
    case ABS_RY:   st->right_y = normalize_axis(val, min, max); break;
    // Right stick — Xbox Wireless via webOS HID driver uses ABS_Z/ABS_RZ for sticks
    case ABS_Z:    st->right_x = normalize_axis(val, min, max); break;
    case ABS_RZ:   st->right_y = normalize_axis(val, min, max); break;
    // Triggers — Xbox Wireless via webOS HID uses ABS_GAS/ABS_BRAKE (range 0-1023)
    case 9:  /* ABS_GAS   — R2 (swapped on webOS HID driver) */
        if (max > min)
            st->r2_state = (uint8_t)(((int64_t)(val - min) * 255) / (max - min));
        break;
    case 10: /* ABS_BRAKE — L2 (swapped on webOS HID driver) */
        if (max > min)
            st->l2_state = (uint8_t)(((int64_t)(val - min) * 255) / (max - min));
        break;
    case ABS_HAT0X:
        st->buttons &= ~(CHIAKI_CONTROLLER_BUTTON_DPAD_LEFT |
                         CHIAKI_CONTROLLER_BUTTON_DPAD_RIGHT);
        if (val < 0) st->buttons |= CHIAKI_CONTROLLER_BUTTON_DPAD_LEFT;
        if (val > 0) st->buttons |= CHIAKI_CONTROLLER_BUTTON_DPAD_RIGHT;
        break;
    case ABS_HAT0Y:
        st->buttons &= ~(CHIAKI_CONTROLLER_BUTTON_DPAD_UP |
                         CHIAKI_CONTROLLER_BUTTON_DPAD_DOWN);
        if (val < 0) st->buttons |= CHIAKI_CONTROLLER_BUTTON_DPAD_UP;
        if (val > 0) st->buttons |= CHIAKI_CONTROLLER_BUTTON_DPAD_DOWN;
        break;
    default: break;
    }
}

static uint16_t tp_scale(int v, int min, int max, int out_max)
{
    if (max <= min) return 0;
    if (v < min) v = min;
    if (v > max) v = max;
    return (uint16_t)(((int64_t)(v - min) * (out_max - 1)) / (max - min));
}

// ── Touchpad events → chiaki touches + TOUCHPAD button ───────────────────────
// Returns true if the controller state changed.
static bool apply_touchpad_event(ChiakiControllerState *st, TouchpadDev *tp,
                                 const struct input_event *ev)
{
    if (ev->type == EV_KEY && ev->code == BTN_LEFT) {
        if (ev->value) st->buttons |= CHIAKI_CONTROLLER_BUTTON_TOUCHPAD;
        else           st->buttons &= ~CHIAKI_CONTROLLER_BUTTON_TOUCHPAD;
        return true;
    }
    if (ev->type == EV_ABS) {
        switch (ev->code) {
        case ABS_MT_SLOT:
            tp->slot = (ev->value >= 0 && ev->value < TP_SLOTS) ? ev->value : -1;
            break;
        case ABS_MT_TRACKING_ID:
            if (tp->slot < 0) break;
            tp->s[tp->slot].active = (ev->value >= 0);
            tp->s[tp->slot].has_x = tp->s[tp->slot].has_y = false;
            break;
        case ABS_MT_POSITION_X:
            if (tp->slot < 0) break;
            tp->s[tp->slot].x = ev->value; tp->s[tp->slot].has_x = true;
            break;
        case ABS_MT_POSITION_Y:
            if (tp->slot < 0) break;
            tp->s[tp->slot].y = ev->value; tp->s[tp->slot].has_y = true;
            break;
        default: break;
        }
        return false;
    }
    if (ev->type == EV_SYN && ev->code == SYN_REPORT) {
        bool changed = false;
        for (int i = 0; i < TP_SLOTS; i++) {
            if (!tp->s[i].active) {
                if (tp->s[i].cid >= 0) {
                    chiaki_controller_state_stop_touch(st, (uint8_t)tp->s[i].cid);
                    tp->s[i].cid = -1;
                    changed = true;
                }
                continue;
            }
            if (!tp->s[i].has_x || !tp->s[i].has_y) continue;
            uint16_t x = tp_scale(tp->s[i].x, tp->min_x, tp->max_x, CHIAKI_TP_W);
            uint16_t y = tp_scale(tp->s[i].y, tp->min_y, tp->max_y, tp->out_h);
            if (tp->s[i].cid < 0) tp->s[i].cid = chiaki_controller_state_start_touch(st, x, y);
            else                  chiaki_controller_state_set_touch_pos(st, (uint8_t)tp->s[i].cid, x, y);
            changed = true;
        }
        return changed;
    }
    return false;
}

// ── Evdev reader thread ────────────────────────────────────────────────────────
static void *evdev_reader(void *arg)
{
    InputContext *ctx = (InputContext *)arg;

    while (ctx->running) {
        fd_set rfds;
        FD_ZERO(&rfds);
        int maxfd = -1;

        for (int i = 0; i < ctx->num_pads; i++) {
            if (ctx->pads[i].fd >= 0) {
                FD_SET(ctx->pads[i].fd, &rfds);
                if (ctx->pads[i].fd > maxfd)
                    maxfd = ctx->pads[i].fd;
            }
        }

        if (ctx->tp.fd >= 0) {
            FD_SET(ctx->tp.fd, &rfds);
            if (ctx->tp.fd > maxfd) maxfd = ctx->tp.fd;
        }

        if (maxfd < 0) { usleep(50000); continue; }

        struct timeval tv = { .tv_sec = 0, .tv_usec = 20000 }; // 20ms for chord responsiveness
        int sel = select(maxfd + 1, &rfds, NULL, NULL, &tv);

        // ── Check chord timeouts on every iteration (even if no events) ──────
        for (int i = 0; i < ctx->num_pads; i++) {
            ChordState *ch = &ctx->pads[i].chord;
            if (ch->pending_btn && ms_elapsed(&ch->pending_ts) >= CHORD_WINDOW_MS) {
                pthread_mutex_lock(&ctx->state_mutex);
                chord_flush_pending(&ctx->state, ch);
                ChiakiControllerState snap = ctx->state;
                pthread_mutex_unlock(&ctx->state_mutex);
                if (ctx->session)
                    chiaki_session_set_controller_state(ctx->session, &snap);
            }
        }

        if (sel <= 0) continue;

        if (ctx->tp.fd >= 0 && FD_ISSET(ctx->tp.fd, &rfds)) {
            struct input_event tev;
            bool tchanged = false;
            for (int k = 0; k < 64; k++) {
                ssize_t tn = read(ctx->tp.fd, &tev, sizeof(tev));
                if (tn < 0) {
                    if (errno == EAGAIN || errno == EINTR) break;
                    app_log("[INPUT] Touchpad disconnected\n");
                    close(ctx->tp.fd);
                    ctx->tp.fd = -1;
                    break;
                }
                if (tn != sizeof(tev)) break;
                pthread_mutex_lock(&ctx->state_mutex);
                if (apply_touchpad_event(&ctx->state, &ctx->tp, &tev)) tchanged = true;
                if (tev.type == EV_SYN && tev.code == SYN_REPORT && tchanged && ctx->session) {
                    ChiakiControllerState tsnap = ctx->state;
                    pthread_mutex_unlock(&ctx->state_mutex);
                    chiaki_session_set_controller_state(ctx->session, &tsnap);
                    tchanged = false;
                    continue;
                }
                pthread_mutex_unlock(&ctx->state_mutex);
            }
            // Click (BTN_LEFT) arrives before SYN_REPORT; flush any leftover change.
            if (tchanged && ctx->session) {
                pthread_mutex_lock(&ctx->state_mutex);
                ChiakiControllerState tsnap = ctx->state;
                pthread_mutex_unlock(&ctx->state_mutex);
                chiaki_session_set_controller_state(ctx->session, &tsnap);
            }
        }

        for (int i = 0; i < ctx->num_pads; i++) {
            if (ctx->pads[i].fd < 0) continue;
            if (!FD_ISSET(ctx->pads[i].fd, &rfds)) continue;

            struct input_event ev;
            ssize_t n = read(ctx->pads[i].fd, &ev, sizeof(ev));
            if (n < 0) {
                if (errno == EAGAIN || errno == EINTR) continue;
                app_log("[INPUT] Gamepad %s disconnected\n", ctx->pads[i].path);
                pthread_mutex_lock(&ctx->ff_mutex);
                close(ctx->pads[i].fd);
                ctx->pads[i].fd = -1;
                ctx->pads[i].ff_ok = false;
                pthread_mutex_unlock(&ctx->ff_mutex);
                continue;
            }
            if (n != sizeof(ev)) continue;

            bool changed = false;
            pthread_mutex_lock(&ctx->state_mutex);

            if      (ev.type == EV_KEY) { changed = apply_key_event(&ctx->state, &ctx->pads[i], ev.code, ev.value); }
            else if (ev.type == EV_ABS) { apply_abs_event(&ctx->state, &ctx->pads[i], ev.code, ev.value); changed = true; }

            ChiakiControllerState snap = ctx->state;
            pthread_mutex_unlock(&ctx->state_mutex);

            if (changed && ctx->session)
                chiaki_session_set_controller_state(ctx->session, &snap);

            // Handle deferred tap release: button was tapped+released while
            // still pending — we sent the press above, now immediately release.
            if (ctx->pads[i].chord.tap_pending) {
                pthread_mutex_lock(&ctx->state_mutex);
                ctx->state.buttons &= ~ctx->pads[i].chord.tap_pending;
                ctx->pads[i].chord.tap_pending = 0;
                ChiakiControllerState snap2 = ctx->state;
                pthread_mutex_unlock(&ctx->state_mutex);
                if (ctx->session)
                    chiaki_session_set_controller_state(ctx->session, &snap2);
            }
        }
    }

    return NULL;
}

// ── Check if evdev node is a physical gamepad ──────────────────────────────────
static bool is_gamepad(int fd, const char *name)
{
    // Skip the virtual LGE/LG mirrored devices that webOS hidd creates.
    // These are system-managed views of the physical controller; hidd still
    // intercepts B→Back / A→OK at the protocol level for these nodes.
    // The physical evdev node (e.g., "Sony DualSense") is what we want.
    if (strncmp(name, "LGE", 3) == 0 || strncmp(name, "LG ", 3) == 0) {
        app_log("[INPUT] Ignoring virtual LG device: \"%s\"\n", name);
        return false;
    }

    // Skip software devices (BUS_VIRTUAL), such as webOS 11's "Smart Remote RCU
    // Input": it claims every key and ABS_X/Y, so it passed the checks below and
    // was grabbed and read as a gamepad. Real pads come over USB or Bluetooth.
    struct input_id id;
    if (ioctl(fd, EVIOCGID, &id) == 0 && id.bustype == BUS_VIRTUAL) {
        app_log("[INPUT] Skipping virtual device: \"%s\"\n", name);
        return false;
    }

    uint8_t keybits[(KEY_MAX + 7) / 8];
    memset(keybits, 0, sizeof(keybits));
    ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(keybits)), keybits);

    // Must have BTN_SOUTH (A/Cross) AND analog sticks (ABS_X+ABS_Y) to be a gamepad.
    // Checking BTN_SOUTH alone lets through TV peripheral devices (IoT keypads,
    // Bluetooth audio sources, etc.) that happen to have 0x130 set.
    if (!EVDEV_BITS_TEST(keybits, BTN_SOUTH))
        return false;

    uint8_t absbits[(ABS_MAX + 7) / 8];
    memset(absbits, 0, sizeof(absbits));
    ioctl(fd, EVIOCGBIT(EV_ABS, sizeof(absbits)), absbits);

    bool has_sticks = EVDEV_BITS_TEST(absbits, ABS_X) && EVDEV_BITS_TEST(absbits, ABS_Y);
    if (!has_sticks) {
        app_log("[INPUT] Skipping \"%s\" - no analog sticks (ABS_X/Y)\n", name);
        return false;
    }
    return true;
}

// ── Open and exclusively grab all physical gamepads ───────────────────────────
static void open_gamepads(InputContext *ctx)
{
    ctx->num_pads = 0;
    ctx->tp.fd = -1;
    for (int i = 0; i < MAX_GAMEPADS; i++) {
        ctx->pads[i].fd = -1;
        ctx->pads[i].path[0] = '\0';
        memset(&ctx->pads[i].chord, 0, sizeof(ChordState));
    }

    DIR *dir = opendir("/dev/input");
    if (!dir) {
        app_log("[INPUT] opendir(/dev/input) failed: %s\n", strerror(errno));
        return;
    }

    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL && ctx->num_pads < MAX_GAMEPADS) {
        if (strncmp(ent->d_name, "event", 5) != 0) continue;

        char path[64];
        snprintf(path, sizeof(path), "/dev/input/%s", ent->d_name);

        // Read-write so force feedback (rumble) can be written; read-only otherwise.
        bool rw = true;
        int fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) { rw = false; fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC); }
        if (fd < 0) continue;

        char devname[256] = {0};
        ioctl(fd, EVIOCGNAME(sizeof(devname) - 1), devname);

        if (!is_gamepad(fd, devname)) { close(fd); continue; }

        GamepadDev *pad = &ctx->pads[ctx->num_pads];

        // Read axis ranges for proper normalization
        for (int axis = 0; axis < ABS_CNT; axis++) {
            struct input_absinfo info;
            if (ioctl(fd, EVIOCGABS(axis), &info) == 0) {
                pad->abs_min[axis] = info.minimum;
                pad->abs_max[axis] = info.maximum;
            }
        }

        // Detect Sony pads (vendor 0x054c) and which axis pair carries L2/R2.
        // A trigger rests at its minimum, a stick rests near the middle.
        pad->is_ps = false;
        pad->ps_layout = 0;
        struct input_id devid;
        if (ioctl(fd, EVIOCGID, &devid) == 0 && devid.vendor == 0x054c) {
            pad->is_ps = true;
            struct input_absinfo ax[4];
            int axes[4] = { ABS_RX, ABS_RY, ABS_Z, ABS_RZ };
            bool ok = true;
            for (int k = 0; k < 4; k++)
                if (ioctl(fd, EVIOCGABS(axes[k]), &ax[k]) < 0) ok = false;
            if (ok) {
                #define AT_MIN(a) (((a).maximum > (a).minimum) && \
                    ((int64_t)((a).value - (a).minimum) * 10 <= (int64_t)((a).maximum - (a).minimum)))
                bool rx_rest_min = AT_MIN(ax[0]) && AT_MIN(ax[1]);
                bool z_rest_min  = AT_MIN(ax[2]) && AT_MIN(ax[3]);
                #undef AT_MIN
                if (rx_rest_min && !z_rest_min)      pad->ps_layout = 1;
                else if (z_rest_min && !rx_rest_min) pad->ps_layout = 2;
            }
            // Undecided (a trigger held at launch, or no report yet): use the
            // hid-playstation layout of current kernels (webOS 11: Linux 6.12).
            if (pad->ps_layout == 0) pad->ps_layout = 2;
            app_log_always("[INPUT] Sony pad \"%s\": face buttons physical, trigger layout=%d "
                           "(1=RX/RY, 2=Z/RZ)\n", devname, pad->ps_layout);
        }

        // EVIOCGRAB: take exclusive ownership.
        // Once grabbed, webOS's hidd daemon and Wayland compositor can no longer
        // see events from this device — B→Back, A→OK, Guide→Home system
        // interceptions are all suppressed.  Only our process receives events.
        //
        // Because SDL also opens /dev/input/event* for its joystick subsystem,
        // SDL's fd will stop receiving events after our grab. That is intentional:
        // we read and route events ourselves in evdev_reader(), completely
        // bypassing SDL's SDL_CONTROLLERBUTTON path.
        if (ioctl(fd, EVIOCGRAB, 1) < 0) {
            app_log("[INPUT] EVIOCGRAB FAILED for \"%s\" %s: %s\n",
                    devname, path, strerror(errno));
            app_log("[INPUT] System button intercept (B=Back, A=OK) may still occur\n");
        } else {
            app_log("[INPUT] EVIOCGRAB OK — exclusive control of \"%s\" (%s)\n",
                    devname, path);
        }

        // Rumble: kernel force feedback (hid-playstation, xpad, ...) on the pad node.
        uint8_t ffbits[(FF_MAX + 7) / 8];
        memset(ffbits, 0, sizeof(ffbits));
        bool has_rumble = ioctl(fd, EVIOCGBIT(EV_FF, sizeof(ffbits)), ffbits) >= 0 &&
                          EVDEV_BITS_TEST(ffbits, FF_RUMBLE);
        pad->ff_ok = has_rumble && rw;
        pad->ff_id = -1;
        app_log_always("[INPUT] Rumble on \"%s\": %s\n", devname,
                       pad->ff_ok ? "kernel force feedback" :
                       !has_rumble ? "unavailable (no FF_RUMBLE)" :
                                     "unavailable (node not writable)");

        snprintf(pad->path, sizeof(pad->path), "%s", path);
        pad->fd = fd;
        ctx->num_pads++;
        app_log("[INPUT] Opened gamepad: \"%s\" @ %s\n", devname, path);
    }
    closedir(dir);

    // ── Sony touchpad node (separate evdev device) ──────────────────────────
    if (ctx->num_pads > 0 && ctx->tp.fd < 0) {
        DIR *d2 = opendir("/dev/input");
        struct dirent *e2;
        while (d2 && (e2 = readdir(d2)) != NULL) {
            if (strncmp(e2->d_name, "event", 5) != 0) continue;
            char tpath[64];
            snprintf(tpath, sizeof(tpath), "/dev/input/%s", e2->d_name);
            int tfd = open(tpath, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
            if (tfd < 0) continue;

            struct input_id tid;
            char tname[256] = {0};
            ioctl(tfd, EVIOCGNAME(sizeof(tname) - 1), tname);
            uint8_t tabs[(ABS_MAX + 7) / 8];
            memset(tabs, 0, sizeof(tabs));
            ioctl(tfd, EVIOCGBIT(EV_ABS, sizeof(tabs)), tabs);
            struct input_absinfo ax, ay;
            if (ioctl(tfd, EVIOCGID, &tid) != 0 || tid.vendor != 0x054c ||
                !strstr(tname, "Touchpad") ||
                !EVDEV_BITS_TEST(tabs, ABS_MT_POSITION_X) ||
                ioctl(tfd, EVIOCGABS(ABS_MT_POSITION_X), &ax) < 0 ||
                ioctl(tfd, EVIOCGABS(ABS_MT_POSITION_Y), &ay) < 0) {
                close(tfd);
                continue;
            }
            ctx->tp.min_x = ax.minimum; ctx->tp.max_x = ax.maximum;
            ctx->tp.min_y = ay.minimum; ctx->tp.max_y = ay.maximum;
            ctx->tp.slot = 0;
            for (int s = 0; s < TP_SLOTS; s++) {
                memset(&ctx->tp.s[s], 0, sizeof(ctx->tp.s[s]));
                ctx->tp.s[s].cid = -1;
            }
            if (ioctl(tfd, EVIOCGRAB, 1) < 0)
                app_log("[INPUT] EVIOCGRAB FAILED for touchpad %s: %s\n", tpath, strerror(errno));
            ctx->tp.fd = tfd;
            app_log_always("[INPUT] Touchpad: \"%s\" @ %s  X %d..%d  Y %d..%d (click + position forwarded)\n",
                           tname, tpath, ax.minimum, ax.maximum, ay.minimum, ay.maximum);
            break;
        }
        if (d2) closedir(d2);
    }

    if (ctx->num_pads == 0)
        app_log("[INPUT] No physical gamepads found — TV remote only\n");
    else {
        app_log("[INPUT] %d gamepad(s) grabbed exclusively\n", ctx->num_pads);
        app_log("[INPUT] Touchpad: Select+Start chord (%dms window) + BTN_RECORD direct\n",
                CHORD_WINDOW_MS);
    }
}

// ── Public API ─────────────────────────────────────────────────────────────────

InputContext *input_init(void)
{
    InputContext *ctx = calloc(1, sizeof(*ctx));
    if (!ctx) return NULL;

    chiaki_controller_state_set_idle(&ctx->state);
    pthread_mutex_init(&ctx->state_mutex, NULL);
    pthread_mutex_init(&ctx->ff_mutex, NULL);
    ctx->rumble_percent = 100;
    ctx->tp.out_h = CHIAKI_TP_H;
    ctx->running = true;
    ctx->session = NULL;

    open_gamepads(ctx);

    pthread_create(&ctx->reader_thread, NULL, evdev_reader, ctx);
    return ctx;
}

// Play (or update) the rumble effect on one pad. Magnitudes are 0-65535;
// length_ms stops the motors if no update arrives. Caller holds ff_mutex.
static bool pad_rumble(GamepadDev *pad, uint16_t strong, uint16_t weak, uint16_t length_ms)
{
    if (!strong && !weak) {
        if (pad->ff_id < 0) return true;
        struct input_event stop = { .type = EV_FF, .code = (uint16_t)pad->ff_id, .value = 0 };
        return write(pad->fd, &stop, sizeof(stop)) == (ssize_t)sizeof(stop);
    }
    struct ff_effect eff;
    memset(&eff, 0, sizeof(eff));
    eff.type = FF_RUMBLE;
    eff.id = pad->ff_id;                         // -1: new effect, else update
    eff.u.rumble.strong_magnitude = strong;      // low-frequency motor
    eff.u.rumble.weak_magnitude   = weak;        // high-frequency motor
    eff.replay.length = length_ms;
    if (ioctl(pad->fd, EVIOCSFF, &eff) < 0) return false;
    pad->ff_id = eff.id;
    struct input_event play = { .type = EV_FF, .code = (uint16_t)pad->ff_id, .value = 1 };
    return write(pad->fd, &play, sizeof(play)) == (ssize_t)sizeof(play);
}

// Send one rumble value to every pad with force feedback. Caller holds ff_mutex.
static void rumble_all(InputContext *ctx, uint16_t strong, uint16_t weak, uint16_t length_ms)
{
    for (int i = 0; i < ctx->num_pads; i++) {
        GamepadDev *pad = &ctx->pads[i];
        if (pad->fd < 0 || !pad->ff_ok) continue;
        if (!pad_rumble(pad, strong, weak, length_ms) && ++ctx->rumble_errors <= 5)
            app_log_always("[INPUT] Rumble write failed on %s: %s\n", pad->path, strerror(errno));
    }
}

void input_rumble(InputContext *ctx, uint8_t left, uint8_t right)
{
    if (!ctx) return;
    pthread_mutex_lock(&ctx->ff_mutex);
    unsigned n = ++ctx->rumble_events;
    int percent = ctx->rumble_percent;
    if (percent >= 0) {
        // As chiaki-ng for non-DualSense pads: scale by the PS5 intensity,
        // 5 s safety stop (the console sends 0/0 to stop).
        uint16_t strong = (uint16_t)((left  * percent / 100) * 257);
        uint16_t weak   = (uint16_t)((right * percent / 100) * 257);
        rumble_all(ctx, strong, weak, 5000);
    }
    pthread_mutex_unlock(&ctx->ff_mutex);
    if (n <= 3)
        app_log("[INPUT] Rumble event #%u: left=%u right=%u%s\n", n, left, right,
                percent < 0 ? " (ignored: PS5 vibration intensity is Off)" : "");
}

void input_rumble_stop(InputContext *ctx)
{
    if (!ctx) return;
    pthread_mutex_lock(&ctx->ff_mutex);
    rumble_all(ctx, 0, 0, 0);
    ctx->haptic_on = false;
    pthread_mutex_unlock(&ctx->ff_mutex);
}

void input_set_rumble_intensity(InputContext *ctx, ChiakiDualSenseEffectIntensity intensity)
{
    if (!ctx) return;
    int percent;
    switch (intensity) {
    case Off:    percent = -1;  break;
    case Weak:   percent = 33;  break;
    case Medium: percent = 50;  break;
    default:     percent = 100; break;   // Strong
    }
    pthread_mutex_lock(&ctx->ff_mutex);
    ctx->rumble_percent = percent;
    pthread_mutex_unlock(&ctx->ff_mutex);
    app_log_always("[INPUT] PS5 vibration intensity: %s\n",
                   percent < 0 ? "off" : percent == 33 ? "weak" : percent == 50 ? "medium" : "strong");
}

// ── DualSense haptics stream → rumble ────────────────────────────────────────
// With DualSense features on, PS5 games send their vibration as a haptic audio
// stream (16-bit stereo PCM at 3000 Hz, 10 ms per frame) instead of rumble
// events. A DualShock 4 has no voice-coil actuators, so we turn the stream into
// rumble the way chiaki-ng does for pads that are not DualSense
// (StreamSession::PushHapticsFrame and ConnectRumbleHaptics, "Normal"
// intensity): mean absolute amplitude x2 per frame, noise floor 100, at least
// 512 once on, averaged over 3 frames (30 ms), same value on both motors.
#define HAPTIC_RUMBLE_NOISE_FLOOR  100
#define HAPTIC_RUMBLE_MIN          (1 << 9)
#define HAPTIC_FRAMES_PER_RUMBLE   3
#define HAPTIC_RUMBLE_LENGTH_MS    200   // motors stop by themselves if the stream goes quiet

static uint16_t haptic_frame_strength(const uint8_t *buf, size_t buf_size)
{
    size_t n = buf_size / 4;
    uint64_t suml = 0, sumr = 0;
    for (size_t i = 0; i < n; i++) {
        int16_t l, r;
        memcpy(&l, buf + i * 4, sizeof(l));
        memcpy(&r, buf + i * 4 + 2, sizeof(r));
        suml += (uint64_t)abs(l) * 2;
        sumr += (uint64_t)abs(r) * 2;
    }
    uint64_t left = suml / n, right = sumr / n;
    if (left  <= HAPTIC_RUMBLE_NOISE_FLOOR) left  = 0;
    if (right <= HAPTIC_RUMBLE_NOISE_FLOOR) right = 0;
    uint64_t s = left > right ? left : right;
    if (!s) return 0;
    if (s < HAPTIC_RUMBLE_MIN) s = HAPTIC_RUMBLE_MIN;
    return s > 65535 ? 65535 : (uint16_t)s;
}

void input_haptics_frame(uint8_t *buf, size_t buf_size, void *user)
{
    InputContext *ctx = user;
    if (!ctx) return;
    bool valid = buf && buf_size >= 4 && buf_size % 4 == 0;
    uint16_t s = valid ? haptic_frame_strength(buf, buf_size) : 0;

    pthread_mutex_lock(&ctx->ff_mutex);
    bool first = ctx->haptic_frames++ == 0;
    if (!valid) {
        ctx->haptic_frames_invalid++;
        pthread_mutex_unlock(&ctx->ff_mutex);
        if (first) app_log_always("[INPUT] Haptics: first frame has an invalid size (%zu bytes)\n", buf_size);
        return;
    }
    if (s) ctx->haptic_frames_active++;
    ctx->haptic_sum += s;
    if (++ctx->haptic_count >= HAPTIC_FRAMES_PER_RUMBLE) {
        uint16_t strength = (uint16_t)(ctx->haptic_sum / HAPTIC_FRAMES_PER_RUMBLE);
        ctx->haptic_sum = 0;
        ctx->haptic_count = 0;
        if (strength || ctx->haptic_on) {
            rumble_all(ctx, strength, strength, HAPTIC_RUMBLE_LENGTH_MS);
            ctx->haptic_updates++;
        }
        ctx->haptic_on = strength > 0;
    }
    pthread_mutex_unlock(&ctx->ff_mutex);
    if (first)
        app_log_always("[INPUT] Haptics: stream started (%zu-byte frames)\n", buf_size);
}

void input_set_dualsense(InputContext *ctx, bool dualsense)
{
    if (!ctx) return;
    ctx->tp.out_h = dualsense ? CHIAKI_TP_H_DUALSENSE : CHIAKI_TP_H;
}

void input_set_session(InputContext *ctx, ChiakiSession *session)
{
    if (!ctx) return;
    ctx->session = session;
    if (session) return;
    input_rumble_stop(ctx);   // never leave a pad vibrating

    // One line per session, to tell from run.log what the console sent.
    pthread_mutex_lock(&ctx->ff_mutex);
    app_log_always("[INPUT] Vibration this session: %u rumble events, %u haptic frames "
                   "(%u above noise, %u invalid) -> %u haptic rumble updates; "
                   "%u write errors since launch\n",
                   ctx->rumble_events, ctx->haptic_frames, ctx->haptic_frames_active,
                   ctx->haptic_frames_invalid, ctx->haptic_updates, ctx->rumble_errors);
    ctx->rumble_events = 0;
    // A new stream connection starts at Strong and only reports changes.
    ctx->rumble_percent = 100;
    ctx->haptic_frames = ctx->haptic_frames_active = ctx->haptic_frames_invalid = 0;
    ctx->haptic_updates = 0;
    ctx->haptic_sum = 0;
    ctx->haptic_count = 0;
    pthread_mutex_unlock(&ctx->ff_mutex);
}

void input_fini(InputContext *ctx)
{
    if (!ctx) return;
    ctx->running = false;
    pthread_join(ctx->reader_thread, NULL);
    input_rumble_stop(ctx);
    if (ctx->tp.fd >= 0) {
        ioctl(ctx->tp.fd, EVIOCGRAB, 0);
        close(ctx->tp.fd);
    }
    for (int i = 0; i < ctx->num_pads; i++) {
        if (ctx->pads[i].fd >= 0) {
            ioctl(ctx->pads[i].fd, EVIOCGRAB, 0);
            close(ctx->pads[i].fd);
        }
    }
    pthread_mutex_destroy(&ctx->state_mutex);
    pthread_mutex_destroy(&ctx->ff_mutex);
    free(ctx);
}

// ── TV remote handler (SDL keyboard events only) ───────────────────────────────
// Gamepad events are handled entirely in evdev_reader() above.
// This function only processes SDL_KEYDOWN/KEYUP from the TV remote.
// WEBOS_KEY_BACK is intentionally absent — it exits the app (handled in main.c).
void input_handle_event(SDL_Event *ev, InputContext *ctx, ChiakiSession *session)
{
    if (!ctx) return;
    if (ev->type != SDL_KEYDOWN && ev->type != SDL_KEYUP) return;

    bool pressed = (ev->type == SDL_KEYDOWN);
    uint32_t btn = 0;
    SDL_Keycode key = ev->key.keysym.sym;

    if      (key == SDLK_UP    || (int)key == WEBOS_KEY_UP)    btn = CHIAKI_CONTROLLER_BUTTON_DPAD_UP;
    else if (key == SDLK_DOWN  || (int)key == WEBOS_KEY_DOWN)  btn = CHIAKI_CONTROLLER_BUTTON_DPAD_DOWN;
    else if (key == SDLK_LEFT  || (int)key == WEBOS_KEY_LEFT)  btn = CHIAKI_CONTROLLER_BUTTON_DPAD_LEFT;
    else if (key == SDLK_RIGHT || (int)key == WEBOS_KEY_RIGHT) btn = CHIAKI_CONTROLLER_BUTTON_DPAD_RIGHT;
    else if (key == SDLK_RETURN|| (int)key == WEBOS_KEY_OK)    btn = CHIAKI_CONTROLLER_BUTTON_CROSS;
    else if ((int)key == WEBOS_KEY_RED)                        btn = CHIAKI_CONTROLLER_BUTTON_BOX;
    else if ((int)key == WEBOS_KEY_GREEN)                      btn = CHIAKI_CONTROLLER_BUTTON_CROSS;
    else if ((int)key == WEBOS_KEY_BLUE)                       btn = CHIAKI_CONTROLLER_BUTTON_OPTIONS;
    else if ((int)key == WEBOS_KEY_YELLOW)                     btn = CHIAKI_CONTROLLER_BUTTON_PYRAMID;
    else return;

    pthread_mutex_lock(&ctx->state_mutex);
    if (pressed) ctx->state.buttons |= btn;
    else         ctx->state.buttons &= ~btn;
    ChiakiControllerState snap = ctx->state;
    pthread_mutex_unlock(&ctx->state_mutex);

    chiaki_session_set_controller_state(session, &snap);
}
