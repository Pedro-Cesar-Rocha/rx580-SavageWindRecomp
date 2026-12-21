// A PlayStation controller's extras, from SDL's events (by cable or Bluetooth): a DualSense's or DualShock 4's touchpad
// as the Sheikah Slate's screen (Controls > Touchpad gestures) and its Share button as the console's capture button
// (Controls > Share: pictures and clips).
// - In play, one finger: swiped down, Link whistles (d-pad down). Swiped sideways, the item next to the one in hand is
//   taken at once (right: the next, left: the one before): from the upper half of the touchpad the weapons (the bows
//   with R2 held, as on the console), from the lower half the shields (the arrows with R2 held). Swiped up, the rune
//   beside it (from the right half the next, from the left half the one before). Each swipe is one item; swiped again
//   meanwhile, one more. Done as a player does it: the quick menu's d-pad button held, the right stick flicked once an
//   item, the button let go (the game's quick menus don't wrap round: at either end the swipe that way does nothing).
// - In the game's menus: swiped left, the tab on the left (L); right, the one on the right (R).
// - On the map, one finger is a joystick for its cursor (the left stick: tilted as far as the finger is from where it
//   came down, the map scrolling as the cursor reaches its edge); two fingers pinched zoom (apart: in, together: out;
//   the right stick); a quick flick sideways is still the tab beside (the album on the left).
// - The touchpad's click opens the map: it takes the place of the button Minus is bound to (Share by default).
// - Share, with its option: tapped once, a picture (runtime/hle/photo.c, as Print Screen); twice, the last 30 seconds
//   saved as a video by the Windows Game Bar's background recording ("Record that": Win+Alt+G).
// Each gesture is felt: a light tap on the haptics, on its side (runtime/hle/dualsense_fx.c).
// SAVAGEWIND_TOUCH_LOG=1 logs each gesture.
#include <SDL3/SDL.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#endif

#include "../hle.h"
#include "../platform.h"
#include "../framepace.h"
#include "../settings.h"
#include "../dualsense.h"
#include "../input_bind.h"
#include "../touchpad.h"

extern bool menu_input_captured(void);  // runtime/ui/menu.mm: the overlay menu or name entry is up
extern bool freecam_active(void);       // runtime/hle/freecam.c
extern void photo_take(void);           // runtime/hle/photo.c
extern uint64_t renderer_present_count(void);  // frames shown (the backend)

// The touchpad is about twice as wide as tall: positions in its heights (SDL's x and y are 0..1 each)
#define ASPECT 2.0f
#define SWIPE 0.30f            // a swipe: this far (heights) ...
#define SWIPE_NS 600000000ull  // ... in this long, mostly one way
#define TAP_NS 100000000ull    // a button pressed for a gesture: this long
// A swap, timed against the game (30 updates a second): its quick menu open after the d-pad button is held this long,
// the right stick tilted this long an item, back in the middle this long between two (closer, the game sees one), and
// the button let go this long after the last - and each step at least STEP_FRAMES frames shown too (the opening
// OPEN_FRAMES: the game may show a few before it starts on the menu), as a hitch (the quick menu's first opening can
// take 750 ms) would see none of it
#define OPEN_NS 160000000ull
#define FLICK_NS 80000000ull
#define GAP_NS 100000000ull
#define SETTLE_NS 120000000ull
#define STEP_FRAMES 3
#define OPEN_FRAMES 8
#define STICK_HOLD_NS 2000000000ull  // (the stick's tilt, taken back by the swap itself: at most this, should it stop)
#define DOUBLE_NS 400000000ull // Share tapped twice: within this
// The map: the joystick's dead middle and full tilt (heights from where the finger came down), the pinch's (its
// fingers' spread over the spread they came down at, either way), a flick (this far sideways, lifted this soon)
#define MAP_DEAD 0.03f
#define MAP_FULL 0.35f
#define PINCH_DEAD 0.08f
#define PINCH_FULL 0.45f
#define FLICK_LIFT_NS 300000000ull
#define MAP_HOLD_NS 150000000ull  // (the sticks' tilt, renewed each loop while the fingers are down)

typedef struct { bool down; float x0, y0, x, y; } Finger;
static Finger fing[2];
static bool fired;             // this touch made its gesture
static uint64_t touch_t0;
// The swap under way: the quick menu's d-pad button held (-1: none), the way (+1 the next, -1 the one before), the
// flicks still to come, its step (opening, the stick tilted, back in the middle) and when it may end: a time and a
// frame count
enum { SWAP_OPEN, SWAP_TILT, SWAP_REST };
static int swap_btn = -1, swap_dir, swap_steps, swap_phase;
// The map: a touch moving its cursor or pinching its zoom (then not the cursor again until every finger is up), the
// pinch's first spread
static bool map_touch, map_pinched;
static float pinch_d0;
static uint64_t swap_until, swap_frame;

static void swap_wait(uint64_t now, uint64_t ns, int frames) {
    swap_until = now + ns, swap_frame = renderer_present_count() + (uint64_t)frames;
}

static bool logging(void) {
    const char *v = ENV("SAVAGEWIND_TOUCH_LOG");
    return v && atoi(v);
}

static bool on(void) { return g_settings.touch_gestures && !menu_input_captured() && !freecam_active(); }
static bool menu_mode(void) { return framepace_menu_ui() || framepace_title_ui(); }

static void felt(int side) { dualsense_fx_impact(.32f, side, 210, 9); }

static void press(int btn, const char *what, int side) {
    input_pulse(btn, TAP_NS);
    felt(side);
    if (logging()) LOG("[touchpad] %s\n", what);
}

static int fingers_down(void) { return fing[0].down + fing[1].down; }

static void swap_end(void) {
    if (swap_btn < 0) return;
    if (swap_phase == SWAP_TILT) input_stick_pulse(0, 0, 0);
    input_hold(swap_btn, false);
    swap_btn = -1, swap_steps = 0;
}

static void swap(int btn, int dir) {
    if (swap_btn >= 0 && (btn != swap_btn || dir != swap_dir)) return;  // (another swap under way: this one waits for none)
    if (swap_btn < 0) {
        swap_btn = btn, swap_dir = dir, swap_steps = 0;
        input_hold(btn, true);
        swap_phase = SWAP_OPEN;
        swap_wait(plat_now_ns(), OPEN_NS, OPEN_FRAMES);
    }
    swap_steps++;
    felt(dir > 0 ? 2 : 1);
    if (logging())
        LOG("[touchpad] swipe: the %s %s\n", dir > 0 ? "next" : "previous",
            btn == BIND_UP ? "rune" : btn == BIND_RIGHT ? "weapon (bow with R2)" : "shield (arrows with R2)");
}

static void swipe(float dx, float dy, float x0, float y0) {
    bool sideways = fabsf(dx) > fabsf(dy);
    fired = true;
    if (swap_btn >= 0 || !menu_mode()) {  // (a quick menu of the swap's own may count as a menu: still play)
        if (!sideways && dy > 0) press(BIND_DOWN, "swipe down: whistle", 0);
        else if (!sideways) swap(BIND_UP, x0 >= ASPECT / 2 ? 1 : -1);
        else swap(y0 < .5f ? BIND_RIGHT : BIND_LEFT, dx > 0 ? 1 : -1);
        return;
    }
    if (!sideways) return;
    if (dx < 0) press(BIND_L, "swipe left: the tab on the left", 1);
    else press(BIND_R, "swipe right: the tab on the right", 2);
}

static float spread(void) { return hypotf(fing[0].x - fing[1].x, fing[0].y - fing[1].y); }

static void map_sticks_off(void) {
    input_lstick_pulse(0, 0, 0);
    input_stick_pulse(0, 0, 0);
}

static void touch_down(int f, float x, float y) {
    if (!fingers_down()) {
        fired = map_pinched = false, touch_t0 = plat_now_ns();
        map_touch = framepace_map_ui() && swap_btn < 0;
    }
    fing[f] = (Finger){true, x, y, x, y};
    if (map_touch && fingers_down() == 2) {
        map_pinched = true, pinch_d0 = fmaxf(spread(), .05f);
        input_lstick_pulse(0, 0, 0);
    }
}

static void touch_motion(int f, float x, float y) {
    Finger *p = &fing[f];
    if (!p->down) return;
    p->x = x, p->y = y;
    if (map_touch || fired || fingers_down() != 1) return;  // (the map's: each loop, and the flick as it lifts)
    float sx = x - p->x0, sy = y - p->y0;
    bool clear = fabsf(sx) > 1.6f * fabsf(sy) || fabsf(sy) > 1.6f * fabsf(sx);
    if (hypotf(sx, sy) > SWIPE && clear && plat_now_ns() - touch_t0 < SWIPE_NS) swipe(sx, sy, p->x0, p->y0);
}

static void touch_up(int f) {
    const Finger p = fing[f];
    fing[f].down = false;
    if (!map_touch || fingers_down()) return;
    map_sticks_off();
    float sx = p.x - p.x0, sy = p.y - p.y0;
    if (!map_pinched && plat_now_ns() - touch_t0 < FLICK_LIFT_NS && fabsf(sx) > SWIPE && fabsf(sx) > 1.6f * fabsf(sy)) {
        if (sx < 0) press(BIND_L, "flick left on the map: the tab on the left", 1);
        else press(BIND_R, "flick right on the map: the tab on the right", 2);
    }
    map_touch = false;
}

// The map, each loop while its touch lasts: the cursor's joystick or the pinch's zoom
static void map_tick(void) {
    if (map_pinched) {
        if (fingers_down() < 2) return;
        float r = spread() / pinch_d0, z = r >= 1 ? r - 1 : 1 - 1 / r, t = (fabsf(z) - PINCH_DEAD) / (PINCH_FULL - PINCH_DEAD);
        t = t < 0 ? 0 : t > 1 ? 1 : t;
        input_stick_pulse(0, (int32_t)((z > 0 ? 1 : -1) * t * 32767), MAP_HOLD_NS);  // (up: in)
        return;
    }
    const Finger *p = fing[0].down ? &fing[0] : &fing[1];
    float dx = p->x - p->x0, dy = p->y - p->y0, d = hypotf(dx, dy), t = (d - MAP_DEAD) / (MAP_FULL - MAP_DEAD);
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    if (t <= 0) input_lstick_pulse(0, 0, MAP_HOLD_NS);
    else input_lstick_pulse((int32_t)(dx / d * t * 32767), (int32_t)(-dy / d * t * 32767), MAP_HOLD_NS);
}

// ------------------------------------------------------------------ Share: pictures and clips
static bool share_was, share_waiting;
static uint64_t share_tap_ns;

static void clip_save(void) {
#if defined(_WIN32) && !defined(TOUCHPAD_NO_KEYS)  // (tools/test_touchpad.c: no keys sent)
    // The Game Bar's "Record that" (its background recording keeps the last 30 seconds: Windows' Settings > Gaming >
    // Captures)
    static const WORD keys[] = {VK_LWIN, VK_MENU, 'G'};
    INPUT in[6];
    memset(in, 0, sizeof in);
    for (int i = 0; i < 3; i++) {
        in[i].type = in[5 - i].type = INPUT_KEYBOARD;
        in[i].ki.wVk = in[5 - i].ki.wVk = keys[i];
        in[5 - i].ki.dwFlags = KEYEVENTF_KEYUP;
    }
    UINT sent = SendInput(6, in, sizeof(INPUT));
    LOG("[touchpad] Share tapped twice: the last 30 seconds saved by the Game Bar%s\n", sent == 6 ? "" : " (not sent)");
#else
    LOG("[touchpad] Share tapped twice: clips are the Windows Game Bar's\n");
#endif
    dualsense_fx_impact(.6f, 0, 160, 22);  // (a firmer tap than a picture's)
}

static void share_tick(uint64_t now) {
    if (share_waiting && now - share_tap_ns >= DOUBLE_NS) {  // (tapped once: a picture)
        share_waiting = false;
        photo_take();
        felt(0);
    }
}

uint32_t touchpad_buttons(SDL_Gamepad *pad, uint32_t host) {
    SDL_GamepadType t = pad ? SDL_GetGamepadType(pad) : SDL_GAMEPAD_TYPE_UNKNOWN;
    if (t != SDL_GAMEPAD_TYPE_PS4 && t != SDL_GAMEPAD_TYPE_PS5) return host;
    if (g_settings.ps_share) {
        bool down = host >> SDL_GAMEPAD_BUTTON_BACK & 1;
        if (down && !share_was && !menu_input_captured()) {
            uint64_t now = plat_now_ns();
            if (share_waiting && now - share_tap_ns < DOUBLE_NS) share_waiting = false, clip_save();
            else share_waiting = true, share_tap_ns = now;
        }
        share_was = down;
        host &= ~(1u << SDL_GAMEPAD_BUTTON_BACK);
    }
    if (g_settings.ps_share || g_settings.touch_gestures) {  // (the touchpad's click: the map, in Share's place)
        bool click = host >> SDL_GAMEPAD_BUTTON_TOUCHPAD & 1;
        host &= ~(1u << SDL_GAMEPAD_BUTTON_TOUCHPAD);
        int minus = g_bind_pad[BIND_MINUS];
        if (click && minus >= 0 && minus < 32) host |= 1u << minus;
    }
    return host;
}

// ------------------------------------------------------------------ each loop
void touchpad_window(SDL_Window *w) {
    (void)w;
    uint64_t now = plat_now_ns();
    share_tick(now);
    if (map_touch) {
        if (!on() || !framepace_map_ui()) {  // (turned off, the overlay up, or the map closed under the finger)
            map_sticks_off();
            map_touch = false;
        } else if (fingers_down()) {
            map_tick();
        }
    }
    if (swap_btn < 0) return;
    if (!g_settings.touch_gestures || menu_input_captured() || freecam_active()) {  // (turned off, or the overlay came up)
        swap_end();
        return;
    }
    if (now < swap_until || renderer_present_count() < swap_frame) return;
    if (swap_phase == SWAP_TILT) {  // (back in the middle: the item moved to)
        input_stick_pulse(0, 0, 0);
        swap_steps--;
        swap_phase = SWAP_REST;
        swap_wait(now, swap_steps ? GAP_NS : SETTLE_NS, STEP_FRAMES);
    } else if (swap_steps) {        // (the menu open, or the last item come to: the next)
        input_stick_pulse(swap_dir * 32767, 0, STICK_HOLD_NS);
        swap_phase = SWAP_TILT;
        swap_wait(now, FLICK_NS, STEP_FRAMES);
    } else {                        // (let go: the game takes the item)
        swap_end();
        if (logging()) LOG("[touchpad] swap done\n");
    }
}

bool touchpad_event(const SDL_Event *e) {
    switch (e->type) {
    case SDL_EVENT_GAMEPAD_TOUCHPAD_DOWN: case SDL_EVENT_GAMEPAD_TOUCHPAD_MOTION: case SDL_EVENT_GAMEPAD_TOUCHPAD_UP: {
        int f = e->gtouchpad.finger;
        if (e->gtouchpad.touchpad != 0 || f < 0 || f > 1) return true;
        float x = e->gtouchpad.x * ASPECT, y = e->gtouchpad.y;
        if (!on()) {
            fing[0].down = fing[1].down = false;
            if (map_touch) map_sticks_off(), map_touch = false;
        }
        else if (e->type == SDL_EVENT_GAMEPAD_TOUCHPAD_UP) touch_up(f);
        else if (e->type == SDL_EVENT_GAMEPAD_TOUCHPAD_DOWN || !fing[f].down) touch_down(f, x, y);
        else touch_motion(f, x, y);
        return true;
    }
    }
    return false;
}
