// A PlayStation controller's extras (runtime/hle/touchpad.c), from made-up SDL touchpad events on a made-up clock: in
// play the whistle and the swaps (weapons, shields, runes; one item a swipe, two swipes two, another kind meanwhile
// left alone, the overlay letting go), in the menus the tabs, a slow drag that is no swipe, on the map its cursor,
// zoom and tabs; Share tapped once and twice, the touchpad's click as the map's; the options off, the overlay up. No
// controller or window. make test-touchpad
#define TOUCHPAD_NO_KEYS
#include <SDL3/SDL.h>
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static SDL_GamepadType pad_type = SDL_GAMEPAD_TYPE_PS5;
static SDL_GamepadType fake_type(SDL_Gamepad *p) { (void)p; return pad_type; }
#define SDL_GetGamepadType fake_type
#include "../runtime/hle/touchpad.c"

Settings g_settings;
int16_t g_bind_pad[BIND_KEY_COUNT];
static uint64_t now_ns = 1000000000ull;
uint64_t plat_now_ns(void) { return now_ns; }
uint64_t rt_log_bytes;  // (rt.h's LOG: runtime/dispatch.c)
void rt_log_capped(void) {}
static uint64_t pulse_until[BIND_PAD_COUNT], holding;
void input_pulse(int input, uint64_t ns) { pulse_until[input] = now_ns + ns; }
void input_hold(int input, bool down) { holding = down ? holding | 1ull << input : holding & ~(1ull << input); }
static int flicks_right, flicks_left, tilted;
static int32_t ry, lx, ly;  // (the sticks as the touchpad leaves them, 0 when let go)
void input_stick_pulse(int32_t x, int32_t y, uint64_t ns) {
    if (x > 0) flicks_right++;
    if (x < 0) flicks_left++;
    tilted = ns > 0 && x != 0;
    ry = ns ? y : 0;
}
void input_lstick_pulse(int32_t x, int32_t y, uint64_t ns) { lx = ns ? x : 0, ly = ns ? y : 0; }
static uint64_t frames, frozen_until;  // (a frame shown every 8 ms, none while the game hitches)
uint64_t renderer_present_count(void) { return frames; }
static uint64_t pressed(void) {
    uint64_t b = holding;
    for (int i = 0; i < BIND_PAD_COUNT; i++)
        if (now_ns < pulse_until[i]) b |= 1ull << i;
    return b;
}
static bool in_menu, in_map, captured, freecam;
bool framepace_menu_ui(void) { return in_menu; }
bool framepace_map_ui(void) { return in_map; }
bool framepace_title_ui(void) { return false; }
bool menu_input_captured(void) { return captured; }
bool freecam_active(void) { return freecam; }
static int photos, felts, clips;
void photo_take(void) { photos++; }
void dualsense_fx_impact(float amp, int side, float tone, float tau_ms) {
    (void)side, (void)tone, (void)tau_ms;
    felts++;
    if (amp > .5f) clips++;
}

static void touch(Uint32 type, int finger, float x, float y) {
    SDL_Event e;
    memset(&e, 0, sizeof e);
    e.type = type, e.gtouchpad.finger = finger, e.gtouchpad.x = x, e.gtouchpad.y = y, e.gtouchpad.pressure = 1;
    assert(touchpad_event(&e));
}
static void wait_ms(int ms) {  // (the window's loop ticking every 5 ms meanwhile)
    for (int i = 0; i < ms; i += 5) {
        now_ns += 5000000ull;
        if (now_ns >= frozen_until && now_ns / 8000000ull != (now_ns - 5000000ull) / 8000000ull) frames++;
        touchpad_window(NULL);
    }
}
// One finger from (x0, y0) to (x1, y1) in `steps` moves `ms` apart; lifted unless keep
static void stroke(float x0, float y0, float x1, float y1, int steps, int ms, bool keep) {
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_DOWN, 0, x0, y0);
    for (int i = 1; i <= steps; i++) {
        wait_ms(ms);
        touch(SDL_EVENT_GAMEPAD_TOUCHPAD_MOTION, 0, x0 + (x1 - x0) * i / steps, y0 + (y1 - y0) * i / steps);
    }
    if (!keep) touch(SDL_EVENT_GAMEPAD_TOUCHPAD_UP, 0, x1, y1);
}
static uint64_t pressed_then_gone(void) {
    uint64_t b = pressed();
    wait_ms(150);
    assert(pressed() == 0);
    return b;
}

int main(void) {
    g_settings.touch_gestures = true;
    g_bind_pad[BIND_MINUS] = SDL_GAMEPAD_BUTTON_BACK;

    // play: down whistles
    stroke(.5f, .2f, .5f, .8f, 6, 15, false);
    assert(pressed_then_gone() == 1ull << BIND_DOWN);
    // right on the upper half: the next weapon - d-pad right held, one flick right once its menu is open, let go
    stroke(.3f, .3f, .7f, .3f, 4, 15, false);
    assert(pressed() == 1ull << BIND_RIGHT && !flicks_right);
    wait_ms(200);
    assert(flicks_right == 1 && pressed() == 1ull << BIND_RIGHT);
    wait_ms(200);
    assert(pressed() == 0 && flicks_right == 1 && !flicks_left);
    // left on the lower half twice: two shields back, the flicks apart
    stroke(.7f, .8f, .3f, .8f, 4, 15, false);
    stroke(.7f, .8f, .3f, .8f, 4, 15, false);
    assert(pressed() == 1ull << BIND_LEFT);
    wait_ms(600);
    assert(flicks_left == 2 && flicks_right == 1 && pressed() == 0);
    // up on the left half: the rune before
    flicks_right = flicks_left = 0;
    stroke(.2f, .9f, .2f, .3f, 4, 15, false);
    assert(pressed() == 1ull << BIND_UP);
    wait_ms(500);
    assert(flicks_left == 1 && !flicks_right && pressed() == 0);
    // another kind of swipe while one is under way: left alone
    flicks_left = 0;
    stroke(.3f, .3f, .7f, .3f, 4, 15, false);
    stroke(.7f, .8f, .3f, .8f, 4, 15, false);
    wait_ms(500);
    assert(flicks_right == 1 && !flicks_left && pressed() == 0);
    // a hitch as the menu opens (no frames for 750 ms): the flick waits for it, then plays out
    flicks_right = 0;
    stroke(.3f, .3f, .7f, .3f, 4, 15, false);
    frozen_until = now_ns + 750000000ull;
    wait_ms(700);
    assert(!flicks_right && pressed() == 1ull << BIND_RIGHT);
    wait_ms(400);
    assert(flicks_right == 1 && !tilted && pressed() == 0);
    // the overlay coming up in the middle of one: let go
    stroke(.3f, .3f, .7f, .3f, 4, 15, false);
    assert(holding);
    wait_ms(200);
    assert(tilted);
    captured = true;
    wait_ms(10);
    assert(pressed() == 0 && !tilted);
    captured = false;
    stroke(.5f, .8f, .5f, .2f, 20, 60, false);  // (a slow drag, 1.2 s: nothing)
    assert(pressed_then_gone() == 0);

    // the menus and the map: the tab on the side swiped to
    in_menu = true;
    stroke(.8f, .5f, .2f, .5f, 6, 15, false);
    assert(pressed_then_gone() == 1ull << BIND_L);
    stroke(.2f, .5f, .8f, .5f, 6, 15, false);
    assert(pressed_then_gone() == 1ull << BIND_R);
    stroke(.5f, .2f, .5f, .8f, 6, 15, false);
    assert(pressed_then_gone() == 0);

    // the map: one finger a joystick for its cursor (no tab for a slow one), two pinched its zoom, a flick the tab
    in_map = true;
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_DOWN, 0, .5f, .5f);
    wait_ms(20);
    assert(!lx && !ly);
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_MOTION, 0, .6f, .5f);  // (.2 heights right: part way)
    wait_ms(20);
    assert(lx > 10000 && lx < 32767 && !ly && !ry);
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_MOTION, 0, .5f, .1f);  // (.4 up: all the way)
    wait_ms(400);
    assert(ly == 32767 && abs(lx) < 100);
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_UP, 0, .5f, .1f);
    assert(!lx && !ly && pressed_then_gone() == 0);
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_DOWN, 0, .4f, .5f);
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_DOWN, 1, .6f, .5f);
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_MOTION, 0, .3f, .5f);  // (spread twice as far: in, all the way)
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_MOTION, 1, .7f, .5f);
    wait_ms(20);
    assert(ry == 32767 && !lx && !ly);
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_MOTION, 0, .45f, .5f);  // (half as far: out)
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_MOTION, 1, .55f, .5f);
    wait_ms(20);
    assert(ry == -32767);
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_UP, 1, .55f, .5f);  // (one finger left: no cursor until both are up)
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_MOTION, 0, .2f, .5f);
    wait_ms(20);
    assert(!lx);
    touch(SDL_EVENT_GAMEPAD_TOUCHPAD_UP, 0, .2f, .5f);
    assert(!ry && !lx && pressed_then_gone() == 0);
    stroke(.3f, .5f, .7f, .5f, 4, 15, false);
    assert(pressed_then_gone() == 1ull << BIND_R);
    in_map = in_menu = false;

    // Share: off, it keeps its binding (the map); on, tapped once a picture, twice a clip; the touchpad's click the map
    uint32_t share = 1u << SDL_GAMEPAD_BUTTON_BACK, click = 1u << SDL_GAMEPAD_BUTTON_TOUCHPAD;
    SDL_Gamepad *pad = (SDL_Gamepad *)&g_settings;  // (any non-null pad: the fake type takes it)
    assert(touchpad_buttons(pad, share) == share);
    assert(touchpad_buttons(pad, click) == share);  // (touchpad gestures on: its click is the map's)
    g_settings.ps_share = true;
    assert(touchpad_buttons(pad, share) == 0), touchpad_buttons(pad, 0);
    wait_ms(300);
    assert(photos == 0);
    wait_ms(200);
    assert(photos == 1 && clips == 0);
    touchpad_buttons(pad, share), touchpad_buttons(pad, 0);
    wait_ms(150);
    touchpad_buttons(pad, share), touchpad_buttons(pad, 0);
    wait_ms(600);
    assert(photos == 1 && clips == 1);
    assert(touchpad_buttons(pad, click) == share);
    pad_type = SDL_GAMEPAD_TYPE_XBOXONE;             // (another controller: as it is)
    assert(touchpad_buttons(pad, share | click) == (share | click));
    pad_type = SDL_GAMEPAD_TYPE_PS5;

    // off, the overlay up or the free camera on: nothing
    g_settings.touch_gestures = false;
    stroke(.5f, .2f, .5f, .8f, 6, 15, false);
    assert(pressed_then_gone() == 0);
    g_settings.touch_gestures = true, captured = true;
    stroke(.5f, .2f, .5f, .8f, 6, 15, false);
    assert(pressed_then_gone() == 0);
    captured = false, freecam = true;
    stroke(.5f, .2f, .5f, .8f, 6, 15, false);
    assert(pressed_then_gone() == 0);
    printf("touchpad: whistle, swaps a swipe, tabs, Share's picture and clip, the click as the map "
           "passed (%d felt)\n", felts);
    return 0;
}
