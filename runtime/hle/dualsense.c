// DualSense HD haptics and adaptive triggers (Controls > DualSense haptics, haptic effects, adaptive triggers).
//
// HD haptics. The game's vibration is HD Rumble: per Joy-Con a low band and a high band, each a sine wave with its own
// amplitude and frequency (nn::hid VibrationValue; runtime/hle/vibration.c keeps the last values sent to the left and
// the right one). SDL's two-motor rumble keeps only how strong they are. A DualSense has two voice coil actuators
// played like speakers: the game's values play on them as those very waves, at the Switch's frequencies, the left
// Joy-Con's on the left actuator and the right one's on the right, and SDL's rumble stays off. The haptic effects made
// from the game's sounds (runtime/hle/dualsense_fx.c) are mixed in.
// - By cable: the rear pair of its USB audio device's four channels (the front pair is its speaker and headset jack),
//   at 48 kHz.
// - Over Bluetooth there is no audio device: the haptics go in HID output reports 0x32, each 32 stereo frames of
//   signed 8-bit samples at 3 kHz, one every 10.67 ms (142 bytes: a control packet 0x11, the samples' packet 0x12,
//   and a CRC32 seeded with the Bluetooth output header 0xA2), written on a HID handle of our own beside SDL's. The
//   format is SAxense's research (egormanga/SAxense); the control packet is the one the Windows bridge ds5-bt-haptics
//   sends (SAVAGEWIND_DS_BT_FORMAT=saxense: SAxense's own). Nothing is sent after half a second of silence.
//
// Adaptive triggers (SDL_SendGamepadEffect, cable or Bluetooth): chosen from what Link does (the bow drawn, the shield
// raised or struck, riding, surfing, climbing, swimming, the runes, gliding, hurt, shocked: see trig_choose below),
// slack in menus and with the window in the background, and let go as the game exits. In play ZL and ZR go down where
// the triggers give (dualsense_trigger_pulled): pulling the bowstring is what draws the bow.
// The light bar (SDL_SetGamepadLED): what Link goes through, in colour (light_choose below).
// Blows: Link hurt (both actuators, as hard as the blow) and a blow he lands (the weapon's hand), from the game's own
// damage handling (runtime/assists.c).
//
// SAVAGEWIND_DS_LOG=1 logs the devices looked at and each trigger change (2: each effect too).
#include <SDL3/SDL.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "../hle.h"
#include "../framepace.h"
#include "../platform.h"
#include "../settings.h"
#include "../vibration.h"
#include "../dualsense.h"

extern bool menu_input_captured(void);  // runtime/ui/menu.mm: the overlay menu or name entry is up

#define TAU 6.283185307179586

static bool ds_log(void) {
    const char *v = ENV("SAVAGEWIND_DS_LOG");
    return v && atoi(v);
}

static bool is_dualsense(SDL_Gamepad *pad) { return pad && SDL_GetGamepadType(pad) == SDL_GAMEPAD_TYPE_PS5; }

// ------------------------------------------------------------------ the waves (the haptics' thread)
typedef struct {
    double phase[2];         // [0] the low band, [1] the high one
    float amp[2], freq[2];   // where they are now, following the game's values
} Actuator;
static Actuator act[2];      // left, right
static _Atomic bool hd_live;           // a transport plays (main thread)
static _Atomic bool hd_focus;          // the game has the focus
static _Atomic uint64_t alive_ns;      // the main thread's last update: a stalled window loop fades the haptics out

// n frames at rate into l and r: the game's HD Rumble, the effects
static void synth(float *l, float *r, int n, double rate) {
    VibrationValue v[2];
    vibration_values(v);
    bool live = hd_live && hd_focus && plat_now_ns() - alive_ns < 200000000ull;
    float gain = live ? (float)g_settings.rumble_strength / 100.0f : 0.0f, top = (float)rate * .45f;
    float amp[2][2], freq[2][2];
    for (int s = 0; s < 2; s++) {
        amp[s][0] = gain * v[s].low_amplitude, amp[s][1] = gain * v[s].high_amplitude;
        float lo = v[s].low_frequency, hi = v[s].high_frequency;
        freq[s][0] = isfinite(lo) && lo > 0 ? fminf(fmaxf(lo, 20), fminf(1300, top)) : 160;
        freq[s][1] = isfinite(hi) && hi > 0 ? fminf(fmaxf(hi, 20), fminf(1300, top)) : 320;
    }
    // Followed sample by sample: amplitudes in 2 ms (the game changes them every few ms: no clicks, sharp hits stay
    // sharp), frequencies in 1 ms (and at once from silence)
    const float ka = 1.0f - expf(-1.0f / (float)(rate * .002)), kf = 1.0f - expf(-1.0f / (float)(rate * .001));
    for (int i = 0; i < n; i++) {
        for (int s = 0; s < 2; s++) {
            Actuator *a = &act[s];
            float sum = 0, amps = 0;
            for (int b = 0; b < 2; b++) {
                a->amp[b] += (amp[s][b] - a->amp[b]) * ka;
                a->freq[b] = a->amp[b] < 1e-4f ? freq[s][b] : a->freq[b] + (freq[s][b] - a->freq[b]) * kf;
                a->phase[b] += TAU * a->freq[b] / rate;
                if (a->phase[b] >= TAU) a->phase[b] -= TAU;
                sum += a->amp[b] * (float)sin(a->phase[b]);
                amps += a->amp[b];
            }
            if (amps > 1) sum /= amps;  // (both bands at full: as strong as one, as on a Joy-Con)
            (s ? r : l)[i] = sum;
        }
    }
    dualsense_fx_render(l, r, n, rate, gain);
    for (int i = 0; i < n; i++) {
        l[i] = l[i] > 1 ? 1 : l[i] < -1 ? -1 : l[i];
        r[i] = r[i] > 1 ? 1 : r[i] < -1 ? -1 : r[i];
    }
}

// ------------------------------------------------------------------ by cable: the controller's audio device
#define USB_RATE 48000
#define USB_CHANNELS 4
#define HAPTIC_L 2  // (the rear pair: the left and the right actuator)
#define HAPTIC_R 3

static void SDLCALL usb_feed(void *userdata, SDL_AudioStream *st, int additional, int total) {
    (void)userdata; (void)total;
    enum { CHUNK = 240 };
    float l[CHUNK], r[CHUNK], buf[CHUNK * USB_CHANNELS];
    int frames = additional / (int)(USB_CHANNELS * sizeof(float));
    while (frames > 0) {
        int n = frames < CHUNK ? frames : CHUNK;
        synth(l, r, n, USB_RATE);
        memset(buf, 0, sizeof(float) * USB_CHANNELS * (size_t)n);
        for (int i = 0; i < n; i++) buf[i * USB_CHANNELS + HAPTIC_L] = l[i], buf[i * USB_CHANNELS + HAPTIC_R] = r[i];
        SDL_PutAudioStreamData(st, buf, (int)(sizeof(float) * USB_CHANNELS * (size_t)n));
        frames -= n;
    }
}

static SDL_AudioStream *usb_stream;
static SDL_AudioDeviceID usb_device;  // the controller's audio device
static SDL_Gamepad *usb_pad;          // the controller it belongs to
static uint64_t usb_next_scan_ns, usb_next_check_ns;
static bool usb_warned;

static bool device_listed(SDL_AudioDeviceID dev) {
    int n = 0;
    bool found = false;
    SDL_AudioDeviceID *ids = SDL_GetAudioPlaybackDevices(&n);
    for (int i = 0; ids && i < n; i++) found |= ids[i] == dev;
    SDL_free(ids);
    return found;
}

// The DualSense's own audio device, by its name (Windows: "Speakers (DualSense Wireless Controller)" in the system's
// language; the DualSense Edge's has "DualSense" too) and its four channels: front its speaker, rear the actuators
static SDL_AudioDeviceID find_device(void) {
    int n = 0;
    SDL_AudioDeviceID found = 0, *ids = SDL_GetAudioPlaybackDevices(&n);
    for (int i = 0; ids && i < n && !found; i++) {
        const char *name = SDL_GetAudioDeviceName(ids[i]);
        if (!name || !SDL_strcasestr(name, "DualSense")) continue;
        SDL_AudioSpec spec;
        int frames = 0;
        if (!SDL_GetAudioDeviceFormat(ids[i], &spec, &frames)) continue;
        if (ds_log()) LOG("[dualsense] audio device '%s': %d channels, %d Hz\n", name, spec.channels, spec.freq);
        if (spec.channels == USB_CHANNELS) found = ids[i];
        else if (!usb_warned) {
            usb_warned = true;
            LOG("[dualsense] '%s' has %d audio channels, not 4: no HD haptics by cable (Windows: Sound settings, that "
                "device, Speaker setup: Quadraphonic)\n", name, spec.channels);
        }
    }
    SDL_free(ids);
    return found;
}

static void usb_close(void) {
    if (!usb_stream) return;
    SDL_DestroyAudioStream(usb_stream);  // (closes its device; waits for the callback)
    usb_stream = NULL, usb_device = 0, usb_pad = NULL;
    LOG("[dualsense] HD haptics by cable off\n");
}

static void usb_open(SDL_Gamepad *pad, SDL_AudioDeviceID dev) {
    SDL_AudioSpec spec = {SDL_AUDIO_F32, USB_CHANNELS, USB_RATE};
    // A short device buffer, so that a hit's thump lands with its picture (read as the device opens; then put back
    // for the game's own audio devices)
    const char *h = SDL_GetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES);
    char prev[32] = "";
    bool had = h != NULL;
    if (had) SDL_strlcpy(prev, h, sizeof prev);
    SDL_SetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES, "256");
    SDL_AudioStream *st = SDL_OpenAudioDeviceStream(dev, &spec, usb_feed, NULL);
    if (had) SDL_SetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES, prev);
    else SDL_ResetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES);
    if (!st) {
        LOG("[dualsense] the controller's audio device didn't open: %s\n", SDL_GetError());
        return;
    }
    memset(act, 0, sizeof act);
    usb_stream = st, usb_device = dev, usb_pad = pad;
    SDL_ResumeAudioStreamDevice(st);
    LOG("[dualsense] HD haptics by cable on '%s'\n", SDL_GetAudioDeviceName(dev));
}

static bool usb_update(SDL_Gamepad *pad, bool want, uint64_t now) {
    want = want && SDL_WasInit(SDL_INIT_AUDIO);  // (the game's audio starts SDL's audio: the haptics wait for it)
    if (usb_stream && (!want || pad != usb_pad)) usb_close();
    if (usb_stream && now >= usb_next_check_ns) {  // (the cable pulled out: its audio device goes away)
        usb_next_check_ns = now + 1000000000ull;
        if (!device_listed(usb_device)) usb_close();
    }
    if (!usb_stream && want && now >= usb_next_scan_ns) {  // (a cable plugged in: its audio device comes a moment later)
        usb_next_scan_ns = now + 2000000000ull;
        SDL_AudioDeviceID dev = find_device();
        if (dev) usb_open(pad, dev);
        usb_next_check_ns = now + 1000000000ull;
    }
    return usb_stream != NULL;
}

// ------------------------------------------------------------------ over Bluetooth: haptics reports
#define BT_RATE 3000
#define BT_FRAMES 32
#define BT_REPORT 142
#define BT_PERIOD_NS 10666667ull  // (32 frames at 3 kHz)

static uint32_t crc_table[256];

static uint32_t crc_step(uint32_t c, const uint8_t *p, size_t n) {
    if (!crc_table[1])
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t x = i;
            for (int k = 0; k < 8; k++) x = x & 1 ? 0xEDB88320u ^ (x >> 1) : x >> 1;
            crc_table[i] = x;
        }
    for (size_t i = 0; i < n; i++) c = crc_table[(c ^ p[i]) & 0xff] ^ (c >> 8);
    return c;
}

// A sample in 8 bits, with a least step's triangular dither: the fine grains of a texture stay grains, not steps
static int8_t s8(float v) {
    static uint32_t d = 0x6b43a9b5u;
    d = d * 1664525u + 1013904223u;
    float a = (float)(d >> 16 & 0xff) / 256.0f, b = (float)(d >> 24) / 256.0f;
    int x = v == 0 ? 0 : (int)lrintf(v * 127 + (a - b));
    return (int8_t)(x > 127 ? 127 : x < -128 ? -128 : x);
}

static void bt_report(uint8_t *rep, const float *l, const float *r, unsigned seq, unsigned counter, bool saxense) {
    memset(rep, 0, BT_REPORT);
    rep[0] = 0x32, rep[1] = (uint8_t)((seq & 15) << 4);
    uint8_t *smp;
    if (saxense) {  // packet 0x11 (7 bytes), packet 0x12 (the samples)
        rep[2] = 0x91, rep[3] = 7, rep[4] = 0xFE, rep[9] = 0xFF, rep[10] = (uint8_t)counter;
        rep[11] = 0x92, rep[12] = BT_FRAMES * 2;
        smp = rep + 13;
    } else {        // packet 0x11 (4 bytes: flags, the buffer's length twice, a counter), packet 0x12
        rep[2] = 0x91, rep[3] = 4, rep[4] = 0x66, rep[5] = 48, rep[6] = 48, rep[7] = (uint8_t)counter;
        rep[8] = 0x92, rep[9] = BT_FRAMES * 2;
        smp = rep + 10;
    }
    for (int i = 0; i < BT_FRAMES; i++) smp[2 * i] = (uint8_t)s8(l[i]), smp[2 * i + 1] = (uint8_t)s8(r[i]);
    static const uint8_t header = 0xA2;  // (Bluetooth HID's output header: part of the CRC, not sent)
    uint32_t crc = ~crc_step(crc_step(0xFFFFFFFFu, &header, 1), rep, BT_REPORT - 4);
    rep[BT_REPORT - 4] = (uint8_t)crc, rep[BT_REPORT - 3] = (uint8_t)(crc >> 8);
    rep[BT_REPORT - 2] = (uint8_t)(crc >> 16), rep[BT_REPORT - 1] = (uint8_t)(crc >> 24);
}

static SDL_hid_device *bt_dev;
static SDL_Gamepad *bt_pad;
static pthread_t bt_thread;
static _Atomic bool bt_run;
static uint64_t bt_next_try_ns;

static void *bt_sender(void *arg) {
    SDL_hid_device *dev = arg;
    const char *f = getenv("SAVAGEWIND_DS_BT_FORMAT");
    bool saxense = f && !strcmp(f, "saxense");
    uint8_t rep[BT_REPORT];
    float l[BT_FRAMES], r[BT_FRAMES];
    unsigned seq = 0, counter = 0, quiet = 0, fails = 0;
    uint64_t next = plat_now_ns();
    while (bt_run) {
        synth(l, r, BT_FRAMES, BT_RATE);
        bool silent = true;
        for (int i = 0; i < BT_FRAMES && silent; i++) silent = fabsf(l[i]) < 1.0f / 256 && fabsf(r[i]) < 1.0f / 256;
        quiet = silent ? quiet + 1 : 0;
        if (quiet < 48) {  // (after half a second of silence nothing is sent until something plays)
            bt_report(rep, l, r, seq++, counter++, saxense);
            if (SDL_hid_write(dev, rep, sizeof rep) < 0) {
                if (!fails++) LOG("[dualsense] Bluetooth haptics report not sent: %s\n", SDL_GetError());
            } else if (fails) {
                fails = 0;
            }
        }
        next += BT_PERIOD_NS;
        uint64_t now = plat_now_ns();
        if (now > next + 50000000ull) next = now;  // (a write that hung: no catching up)
        else plat_wait_until_ns(next);
    }
    return NULL;
}

// A HID handle of our own on the controller (SDL keeps its own for input, lights and triggers): SDL's path for the
// gamepad, or the first DualSense (Edge) over Bluetooth
static SDL_hid_device *bt_device(SDL_Gamepad *pad) {
    SDL_hid_init();
    const char *path = SDL_GetGamepadPath(pad);
    SDL_hid_device *d = path ? SDL_hid_open_path(path) : NULL;
    if (d) return d;
    static const unsigned short pids[] = {0x0ce6, 0x0df2};
    for (size_t k = 0; k < sizeof pids / sizeof *pids && !d; k++) {
        SDL_hid_device_info *all = SDL_hid_enumerate(0x054c, pids[k]);
        for (SDL_hid_device_info *i = all; i && !d; i = i->next)
            if (i->bus_type == SDL_HID_API_BUS_BLUETOOTH && i->path) d = SDL_hid_open_path(i->path);
        SDL_hid_free_enumeration(all);
    }
    return d;
}

static void bt_close(void) {
    if (!bt_dev) return;
    bt_run = false;
    pthread_join(bt_thread, NULL);
    SDL_hid_close(bt_dev);
    bt_dev = NULL, bt_pad = NULL;
    LOG("[dualsense] HD haptics over Bluetooth off\n");
}

static bool bt_update(SDL_Gamepad *pad, bool want, uint64_t now) {
    if (bt_dev && (!want || pad != bt_pad)) bt_close();
    if (!bt_dev && want && now >= bt_next_try_ns) {
        bt_next_try_ns = now + 5000000000ull;
        SDL_hid_device *d = bt_device(pad);
        if (!d) {
            LOG("[dualsense] no HID handle on the controller over Bluetooth: %s\n", SDL_GetError());
            return false;
        }
        memset(act, 0, sizeof act);
        bt_dev = d, bt_pad = pad, bt_run = true;
        if (pthread_create(&bt_thread, NULL, bt_sender, d) != 0) {
            SDL_hid_close(d);
            bt_dev = NULL, bt_pad = NULL, bt_run = false;
            return false;
        }
        LOG("[dualsense] HD haptics over Bluetooth on (haptics reports, 3 kHz)\n");
    }
    return bt_dev != NULL;
}

static bool hd_update(SDL_Gamepad *pad, uint64_t now) {
    bool want = g_settings.ds_haptics && g_settings.rumble && is_dualsense(pad);
    bool wireless = want && SDL_GetGamepadConnectionState(pad) == SDL_JOYSTICK_CONNECTION_WIRELESS;
    bool usb = usb_update(pad, want && !wireless, now);
    bool bt = bt_update(pad, wireless, now);
    return usb || bt;
}

// ------------------------------------------------------------------ adaptive triggers
// Each trigger's effect is chosen from what Link does, every few milliseconds (trig_choose), and sent when it changes.
// The effects are the DualSense's own modes (as SDL's testcontroller.c and the community's references lay them out),
// 11 bytes each, with ten zones along the pull.
// The game's ZL and ZR are buttons: a touch past the usual halfway point and Link draws the bow all the way. So in play
// a trigger counts as pulled where its effect gives (dualsense_trigger_pulled; runtime/hle/input.c asks):
//   R2 (ZR, the bow)    - a bowstring: free for the first tenth, then a string that tightens to the full draw at 60%
//                         of the pull. ZR goes down only past it (65%): pulling the string is what draws the bow. Held
//                         there, the string pulls back, harder as Link's draw comes to full (heavy in slow motion), and
//                         the shot goes as the trigger comes back past 40% - letting the string go - with the
//                         string's recoil in the finger.
//   L2 (ZL, the shield) - a click at 40% of the pull (Weapon mode): ZL goes down at it (45%), the shield coming up.
//                         Held, the shield's weight; a blow on it kicks back as hard as the blow; it is lowered once the
//                         trigger is back past 25%. Shield surfing: the ground runs under the finger (fine on stone,
//                         coarse on sand).
//   both                - riding: the horse's gait in L2 (Galloping mode, as fast as the hooves); climbing, each hand's
//                         grip in its own trigger; swimming, the strokes; Magnesis: a throbbing pull (Machine mode);
//                         Stasis: each tick in turn; an explosion or a Guardian's laser close by, a kick or a tremble
//                         as close as it is; gliding: the wind; a jolt when Link is hurt (as hard as the blow), buzzing
//                         with an electric shock. Slack in menus, on the start and loading screens, in message boxes and
//                         with the window in the background (the triggers then count as pulled halfway, as before).
// press / hold: where along the pull (0..32767) a trigger goes down and where it comes back up, 0: the usual halfway.
typedef struct { uint8_t r[11], l[11]; uint16_t press[2], hold[2]; } Triggers;
#define PULL(tenths) ((uint16_t)((tenths) * 3276.7f))  // (the pull at a tenth of the travel: a zone's start)

// The start of SDL's DS5EffectsState_t (as SDL's testcontroller.c sends it): what to change, then each trigger's effect
typedef struct {
    uint8_t enable1, enable2, rumble_right, rumble_left, headphone_volume, speaker_volume, mic_volume, audio_enable,
            mic_light, audio_mute, right[11], left[11];
} TriggerEffects;

static void trig_off(uint8_t *e) {
    memset(e, 0, 11);
    e[0] = 0x05;
}

// Bow (0x22): resistance from zone `start` that gives at zone `end` (zones 0..9 along the pull), and a force that
// snaps the trigger back as it is let go
static void trig_bow(uint8_t *e, int start, int end, int strength, int snap) {
    unsigned zones = (1u << start) | (1u << end), force = ((strength - 1) & 7) | (((snap - 1) & 7) << 3);
    memset(e, 0, 11);
    e[0] = 0x22, e[1] = zones & 0xff, e[2] = zones >> 8 & 0xff, e[3] = force & 0xff, e[4] = force >> 8 & 0xff;
}

// Feedback (0x21), zone by zone: resistance s0 (1..8) at zone `from`, going to s1 by the end of the pull
static void trig_slope(uint8_t *e, int from, int s0, int s1) {
    unsigned zones = 0;
    uint32_t force = 0;
    for (int i = from; i < 10; i++) {
        int s = s0 + (int)lroundf((float)(s1 - s0) * (float)(i - from) / (float)(9 - from > 0 ? 9 - from : 1));
        s = s < 1 ? 1 : s > 8 ? 8 : s;
        zones |= 1u << i, force |= (uint32_t)((s - 1) & 7) << (3 * i);
    }
    memset(e, 0, 11);
    e[0] = 0x21, e[1] = zones & 0xff, e[2] = zones >> 8 & 0xff;
    e[3] = force & 0xff, e[4] = force >> 8 & 0xff, e[5] = force >> 16 & 0xff, e[6] = force >> 24 & 0xff;
}

// Vibration (0x26): the trigger shakes from zone `start` on, at amplitude 1..8 and freq Hz
static void trig_vibration(uint8_t *e, int start, int amplitude, int freq) {
    unsigned zones = 0;
    uint32_t amps = 0;
    amplitude = amplitude < 1 ? 1 : amplitude > 8 ? 8 : amplitude;
    for (int i = start; i < 10; i++) zones |= 1u << i, amps |= (uint32_t)((amplitude - 1) & 7) << (3 * i);
    memset(e, 0, 11);
    e[0] = 0x26, e[1] = zones & 0xff, e[2] = zones >> 8 & 0xff;
    e[3] = amps & 0xff, e[4] = amps >> 8 & 0xff, e[5] = amps >> 16 & 0xff, e[6] = amps >> 24 & 0xff;
    e[9] = (uint8_t)(freq < 1 ? 1 : freq > 255 ? 255 : freq);
}

// Weapon (0x25): resistance from zone `start` (2..7) that gives all at once at `end` (start+1..8), like a gun's trigger
static void trig_weapon(uint8_t *e, int start, int end, int strength) {
    unsigned zones = (1u << start) | (1u << end);
    memset(e, 0, 11);
    e[0] = 0x25, e[1] = zones & 0xff, e[2] = zones >> 8 & 0xff, e[3] = (uint8_t)((strength - 1) & 7);
}

// Galloping (0x23): the trigger pushes back in a gallop's beat, two feet a stride (positions 0..7 of the stride), freq
// strides a second, from zone `start` to `end`
static void trig_gallop(uint8_t *e, int start, int end, int first, int second, int freq) {
    unsigned zones = (1u << start) | (1u << end);
    memset(e, 0, 11);
    e[0] = 0x23, e[1] = zones & 0xff, e[2] = zones >> 8 & 0xff;
    e[3] = (uint8_t)((second & 7) | (first & 7) << 3), e[4] = (uint8_t)freq;
}

// Machine (0x27): a vibration at freq Hz swinging between strengths a and b (0..7) every period tenths of a second
static void trig_machine(uint8_t *e, int start, int end, int a, int b, int freq, int period) {
    unsigned zones = (1u << start) | (1u << end);
    memset(e, 0, 11);
    e[0] = 0x27, e[1] = zones & 0xff, e[2] = zones >> 8 & 0xff;
    e[3] = (uint8_t)((a & 7) | (b & 7) << 3), e[4] = (uint8_t)freq, e[5] = (uint8_t)period;
}

static void send_triggers(SDL_Gamepad *pad, const Triggers *t) {
    TriggerEffects r;
    memset(&r, 0, sizeof r);
    r.enable1 = 0x04 | 0x08;  // (the right and the left trigger's effects; rumble, audio and lights stay as they are)
    memcpy(r.right, t->r, 11), memcpy(r.left, t->l, 11);
    if (!SDL_SendGamepadEffect(pad, &r, sizeof r) && ds_log()) LOG("[dualsense] trigger effect not sent: %s\n", SDL_GetError());
}

// What happened, when (dualsense_trigger_event, any thread), and how many times (a climb's hands take turns)
static _Atomic uint64_t te_ns[DS_TE_COUNT];
static _Atomic int te_arg[DS_TE_COUNT];
static _Atomic unsigned te_count[DS_TE_COUNT];
#define MS(x) ((uint64_t)(x) * 1000000ull)

void dualsense_trigger_event(int ev, int arg) {
    if (ev <= DS_TE_NONE || ev >= DS_TE_COUNT) return;
    te_arg[ev] = arg;
    te_count[ev]++;
    te_ns[ev] = plat_now_ns();
}

static uint64_t since(int ev, uint64_t now) {
    uint64_t t = te_ns[ev];
    return t && now >= t ? now - t : UINT64_MAX;
}

extern bool input_bow_aiming(void);  // runtime/hle/input.c: the bow's camera runs

#define BOW_GIVE 6      // the bowstring's full draw: the zone where R2's resistance gives
#define SHIELD_CLICK 4  // the zone where L2 clicks
#define DRAW_MS 600     // Link's draw, from nocking to full

static bool tpulled[2];  // (main thread) L2 and R2 counted as pulled (dualsense_trigger_pulled)
static uint64_t draw_ns; // (main thread) when Link began to draw (R2 past the give, the bow's camera up)

static void trig_choose(Triggers *t, SDL_Gamepad *pad, bool play, uint64_t now) {
    (void)pad;
    memset(t->press, 0, sizeof t->press), memset(t->hold, 0, sizeof t->hold);
    if (!play) {
        trig_off(t->r), trig_off(t->l);
        draw_ns = 0;
        return;
    }
    // Where each goes down and comes back up: the same whatever is felt, so that a pull never surprises
    t->press[0] = PULL(SHIELD_CLICK + .5f), t->hold[0] = PULL(2.5f);
    t->press[1] = PULL(BOW_GIVE + .5f), t->hold[1] = PULL(4);
    bool zl = tpulled[0], zr = tpulled[1], drawing = zr && input_bow_aiming();
    if (!drawing) draw_ns = 0;
    else if (!draw_ns) draw_ns = now;
    // What the whole hand feels, in both alike
    int hq = te_arg[DS_TE_HURT], hurt_amp = hq >= 8 ? 8 : 3 + hq / 2;  // (a quarter heart: a jolt; two hearts: a blow)
    int blast = te_arg[DS_TE_BLAST], danger = te_arg[DS_TE_DANGER];
    blast = blast < 1 ? 1 : blast > 8 ? 8 : blast, danger = danger < 1 ? 1 : danger > 3 ? 3 : danger;
    uint8_t both[11];
    bool all = true;
    if (since(DS_TE_SHOCK, now) < MS(600)) trig_vibration(both, 0, 6, 55);
    else if (since(DS_TE_HURT, now) < MS(140)) trig_vibration(both, 0, hurt_amp, 30);
    else if (since(DS_TE_BLAST, now) < MS(90 + 20 * blast)) trig_vibration(both, 0, blast, 24);  // (a kick, as hard as it is close)
    else if (since(DS_TE_DANGER, now) < MS(160)) trig_vibration(both, 0, 2 * danger, 40 + 45 * danger);  // (a Guardian's sight: quickening)
    else all = false;
    if (all) {
        memcpy(t->l, both, 11), memcpy(t->r, both, 11);
        return;
    }
    // The hands busy: climbing, each grip in its own trigger, the hands taking turns; swimming, each stroke in both
    bool climbing = since(DS_TE_CLIMB, now) < MS(700), swimming = since(DS_TE_SWIM, now) < MS(900);
    if (climbing || swimming) {
        trig_off(t->l), trig_off(t->r);
        if (climbing && since(DS_TE_CLIMB, now) < MS(90)) trig_vibration(te_count[DS_TE_CLIMB] & 1 ? t->r : t->l, 0, 3, 26);
        if (swimming && since(DS_TE_SWIM, now) < MS(160)) trig_vibration(t->l, 0, 2, 14), trig_vibration(t->r, 0, 2, 14);
        return;
    }
    if (!zl && !zr) {
        if (since(DS_TE_MAGNE, now) < MS(150)) {  // (Magnesis' pull: throbbing in both)
            trig_machine(t->l, 0, 9, 1, 3, 45, 3), trig_machine(t->r, 0, 9, 1, 3, 45, 3);
            return;
        }
        if (since(DS_TE_TICK, now) < MS(55)) {  // (Stasis' clock: each tick in turn)
            trig_off(t->l), trig_off(t->r);
            trig_vibration(te_count[DS_TE_TICK] & 1 ? t->r : t->l, 0, 3, 140);
            return;
        }
    }
    uint64_t glide = te_ns[DS_TE_GLIDE_ON];
    bool gliding = glide && now - glide < MS(1500) && glide > te_ns[DS_TE_GLIDE_OFF] && glide > te_ns[DS_TE_GROUND];
    // R2, the bowstring
    if (since(DS_TE_BOW_RELEASE, now) < MS(110)) trig_vibration(t->r, 0, 5, 40);  // (the string's recoil)
    else if (drawing) {
        // Drawn: the string pulls back, harder as the draw comes to full (by time, or the draw's own sounds)
        float p = (float)(now - draw_ns) / (float)MS(DRAW_MS), s = since(DS_TE_BOW_DRAW, now) < MS(400) ? te_arg[DS_TE_BOW_DRAW] / 5.0f : 0;
        p = p > s ? p : s;
        p = p > 1 ? 1 : p;
        if (since(DS_TE_SLOWMO, now) < MS(300)) trig_bow(t->r, 1, BOW_GIVE, 8, 8);  // (time slowed: heavy, steady)
        else trig_bow(t->r, 1, BOW_GIVE, 6, 3 + (int)lroundf(5 * p));
    } else if (gliding && !zr) trig_vibration(t->r, 3, 1, 9);
    else trig_bow(t->r, 1, BOW_GIVE, 4, 3);  // (at rest: a slack string to pull)
    // L2, the shield
    int g = te_arg[DS_TE_GUARD], gait = te_arg[DS_TE_GALLOP];
    g = g < 0 ? 0 : g > 3 ? 3 : g;
    gait = gait < 1 ? 1 : gait > 3 ? 3 : gait;
    if (since(DS_TE_GUARD, now) < MS(120 + 40 * g)) trig_vibration(t->l, 0, 3 + g * 5 / 3, 34 - 4 * g);
    else if (since(DS_TE_LOCKON, now) < MS(70)) trig_vibration(t->l, 0, 3, 70);
    else if (since(DS_TE_SURF, now) < MS(250)) trig_vibration(t->l, 0, 3, te_arg[DS_TE_SURF]);
    else if (zl) trig_slope(t->l, 2, 3, 5);  // (the shield's weight, held up)
    else if (since(DS_TE_GALLOP, now) < MS(700)) trig_gallop(t->l, 0, 9, 2, 4, gait);  // (the horse's gait)
    else if (gliding) trig_vibration(t->l, 3, 1, 9);
    else trig_weapon(t->l, 2, SHIELD_CLICK, 5);  // (at rest: the click that brings the shield up)
}

// SDL_SendGamepadEffect can block on a Bluetooth HID write: sent from a thread of their own, the latest request
// replacing one not sent yet (runtime/hle/vibration.c sends the rumble alike)
static pthread_mutex_t tlock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t tcond = PTHREAD_COND_INITIALIZER, tdone = PTHREAD_COND_INITIALIZER;
static SDL_Gamepad *treq_pad, *tbusy_pad;
static Triggers treq;
static uint64_t treq_seq, tdone_seq;
static bool tworker, texiting;

static SDL_Gamepad *lreq_pad;          // the light bar's colour, asked for alike
static uint8_t lreq[3];
static uint64_t lreq_seq, ldone_seq;

static void *trigger_worker(void *arg) {
    (void)arg;
    pthread_mutex_lock(&tlock);
    for (;;) {
        while (tdone_seq == treq_seq && ldone_seq == lreq_seq) pthread_cond_wait(&tcond, &tlock);
        if (tdone_seq == treq_seq) {  // (only the light bar)
            SDL_Gamepad *p = lreq_pad;
            uint8_t c[3] = {lreq[0], lreq[1], lreq[2]};
            uint64_t seq = lreq_seq;
            tbusy_pad = p;
            pthread_mutex_unlock(&tlock);
            if (p) SDL_SetGamepadLED(p, c[0], c[1], c[2]);
            pthread_mutex_lock(&tlock);
            tbusy_pad = NULL;
            ldone_seq = seq;
            pthread_cond_broadcast(&tdone);
            continue;
        }
        SDL_Gamepad *p = treq_pad;
        Triggers t = treq;
        uint64_t seq = treq_seq;
        tbusy_pad = p;
        pthread_mutex_unlock(&tlock);
        if (p) send_triggers(p, &t);
        pthread_mutex_lock(&tlock);
        tbusy_pad = NULL;
        tdone_seq = seq;
        pthread_cond_broadcast(&tdone);
    }
    return NULL;
}

static void worker_start(void) {  // (tlock held)
    if (tworker) return;
    pthread_t th;
    if (pthread_create(&th, NULL, trigger_worker, NULL) == 0) {
        pthread_detach(th);
        tworker = true;
    }
}

static void trig_request(SDL_Gamepad *pad, const Triggers *t) {
    pthread_mutex_lock(&tlock);
    worker_start();
    if (tworker && !texiting) {
        treq_pad = pad, treq = *t, treq_seq++;
        pthread_cond_signal(&tcond);
    }
    pthread_mutex_unlock(&tlock);
}

static void light_request(SDL_Gamepad *pad, const uint8_t *rgb) {
    pthread_mutex_lock(&tlock);
    worker_start();
    if (tworker && !texiting) {
        lreq_pad = pad, memcpy(lreq, rgb, 3), lreq_seq++;
        pthread_cond_signal(&tcond);
    }
    pthread_mutex_unlock(&tlock);
}

static void trig_flush(void) {  // (until what was asked for has been sent)
    pthread_mutex_lock(&tlock);
    while (tdone_seq != treq_seq) pthread_cond_wait(&tdone, &tlock);
    pthread_mutex_unlock(&tlock);
}

static SDL_Gamepad *tpad;            // the controller whose triggers were set last (main thread)
static Triggers tsent;               // what it was sent
static bool tsent_valid, tslack;
static _Atomic uint64_t play_ns;     // the game's last frame (dualsense_frame) ...
static _Atomic bool play_ui = true;  // ... and whether a menu or screen of its own was up in it

// (atexit, before the window's handler ends the process: a controller's triggers never stay stiff after the game)
static void trig_exit(void) {
    pthread_mutex_lock(&tlock);
    texiting = true;
    while (tdone_seq != treq_seq) pthread_cond_wait(&tdone, &tlock);
    pthread_mutex_unlock(&tlock);
    if (tpad && !tslack) {
        Triggers off;
        trig_off(off.r), trig_off(off.l);
        send_triggers(tpad, &off);
    }
}

// ------------------------------------------------------------------ the light bar
// Its colour tells what Link goes through (Controls > DualSense light bar): a calm blue in play, dim in menus and on
// the game's own screens; a flash as he is hurt (as bright as the blow), a red beat with the low-heart alarm, a
// Guardian's sight in red, Stasis' ticks amber, Magnesis pink, Cryonis and frost ice blue, fire orange, a shock
// yellow, lightning white, a bomb blue, hearts filled rose, the Sheikah Slate cyan - each fading, the most pressing
// on top. Sent from the triggers' thread (a Bluetooth write can block), only as it changes, 30 times a second at most.
typedef struct { uint8_t r, g, b, flicker; uint16_t ms; } Glow;
static const Glow glows[DS_GLOW_COUNT] = {
    [DS_GLOW_HURT] = {255, 0, 0, 0, 650},          [DS_GLOW_LOW_LIFE] = {255, 8, 0, 0, 420},
    [DS_GLOW_SHOCK] = {255, 225, 60, 1, 550},      [DS_GLOW_FIRE] = {255, 85, 0, 1, 750},
    [DS_GLOW_FROST] = {150, 215, 255, 0, 900},     [DS_GLOW_GUARDIAN] = {255, 0, 40, 0, 240},
    [DS_GLOW_STASIS] = {255, 165, 0, 0, 280},      [DS_GLOW_MAGNESIS] = {255, 30, 150, 0, 320},
    [DS_GLOW_CRYONIS] = {70, 225, 255, 0, 650},    [DS_GLOW_BOMB] = {40, 140, 255, 0, 500},
    [DS_GLOW_FLASH] = {255, 255, 255, 0, 320},     [DS_GLOW_HEAL] = {255, 70, 115, 0, 900},
    [DS_GLOW_SHRINE] = {0, 195, 255, 0, 320},
};
// (least pressing first: each drawn over the ones before)
static const uint8_t glow_order[] = {DS_GLOW_SHRINE, DS_GLOW_HEAL, DS_GLOW_BOMB, DS_GLOW_CRYONIS, DS_GLOW_FROST,
                                     DS_GLOW_MAGNESIS, DS_GLOW_STASIS, DS_GLOW_FIRE, DS_GLOW_GUARDIAN, DS_GLOW_LOW_LIFE,
                                     DS_GLOW_FLASH, DS_GLOW_SHOCK, DS_GLOW_HURT};
static _Atomic uint64_t glow_ns[DS_GLOW_COUNT];
static _Atomic float glow_amp[DS_GLOW_COUNT];

void dualsense_glow(int kind, float strength) {
    if (kind <= DS_GLOW_NONE || kind >= DS_GLOW_COUNT) return;
    glow_amp[kind] = strength < .2f ? .2f : strength > 1 ? 1 : strength;
    glow_ns[kind] = plat_now_ns();
}

static void light_choose(uint8_t *rgb, bool play, uint64_t now) {
    float c[3] = {0, 45, 150};  // (in play: a calm blue)
    if (!play) c[1] = 18, c[2] = 60;
    else
        for (size_t i = 0; i < sizeof glow_order; i++) {
            int k = glow_order[i];
            uint64_t t = glow_ns[k];
            if (!t || now < t) continue;
            float x = (float)(now - t) / ((float)glows[k].ms * 1e6f);
            if (x >= 1) continue;
            float w = glow_amp[k] * (1 - x) * (1 - x);
            if (glows[k].flicker) {  // (fire and sparks: a restless flicker)
                uint32_t h = (uint32_t)(now / 40000000ull) * 2654435761u + (uint32_t)k;
                w *= .45f + .55f * (float)(h >> 24) / 255.0f;
            }
            c[0] += ((float)glows[k].r - c[0]) * w, c[1] += ((float)glows[k].g - c[1]) * w;
            c[2] += ((float)glows[k].b - c[2]) * w;
        }
    for (int i = 0; i < 3; i++) rgb[i] = (uint8_t)lroundf(c[i] < 0 ? 0 : c[i] > 255 ? 255 : c[i]);
}

static SDL_Gamepad *lpad;  // (main thread) the controller whose light was set last, the colour, when
static uint8_t lsent[3];
static uint64_t lsent_ns;

static void light_update(SDL_Gamepad *pad, bool on, bool play, uint64_t now) {
    if (!pad || !on) {
        lpad = NULL;  // (left as it is; set afresh when it is on again)
        return;
    }
    if (pad == lpad && now - lsent_ns < MS(33)) return;
    uint8_t c[3];
    light_choose(c, play, now);
    if (pad == lpad && !memcmp(c, lsent, 3)) return;
    lpad = pad, memcpy(lsent, c, 3), lsent_ns = now;
    light_request(pad, c);
}

static void trig_update(SDL_Gamepad *pad, bool focused, uint64_t now) {
    if (pad != tpad) {
        if (tpad && tsent_valid && !tslack) {  // (the one used before lets go, before the next is set)
            Triggers off;
            trig_off(off.r), trig_off(off.l);
            trig_request(tpad, &off);
            trig_flush();
        }
        tpad = is_dualsense(pad) ? pad : NULL;
        tsent_valid = false;  // (set once in any case: a crashed run may have left them stiff)
    }
    if (!tpad) return;
    uint64_t frame = play_ns;
    bool play = g_settings.ds_triggers && focused && !play_ui && frame && now - frame < MS(500) && !menu_input_captured();
    Triggers t;
    trig_choose(&t, tpad, play, now);
    light_update(tpad, g_settings.ds_lightbar && focused && frame && now - frame < MS(500), play, now);
    if (tsent_valid && !memcmp(&t, &tsent, sizeof t)) return;
    static bool registered;
    if (!registered) {
        registered = true;
        atexit(trig_exit);
    }
    if (ds_log() && (!tsent_valid || tslack == play)) LOG("[dualsense] triggers: %s\n", play ? "in play" : "slack");
    tsent = t, tsent_valid = true, tslack = !play;
    trig_request(tpad, &t);
}

bool dualsense_trigger_pulled(SDL_Gamepad *pad, int side, int axis, bool *pulled) {
    side = side ? 1 : 0;
    if (!pad || pad != tpad || !tsent_valid || tslack || !tsent.press[side]) {
        tpulled[side] = axis > 16000;  // (the usual halfway: carried on from, should an effect come)
        return false;
    }
    *pulled = tpulled[side] = tpulled[side] ? axis > tsent.hold[side] : axis >= tsent.press[side];
    return true;
}

// ------------------------------------------------------------------ blows, breath
void dualsense_hurt(int quarters) {
    dualsense_trigger_event(DS_TE_HURT, quarters);
    dualsense_glow(DS_GLOW_HURT, .45f + .07f * (float)quarters);
    int q = quarters > 12 ? 12 : quarters;
    dualsense_fx_impact(q >= 8 ? 1.0f : .5f + .06f * q, 0, 45, 60 + 6 * q);  // (both hands: a jolt .. a heavy blow)
}

void dualsense_hit(uint32_t cost) {
    static _Atomic uint64_t last;
    uint64_t now = plat_now_ns();
    if (now - last < MS(45)) return;  // (one per blow: a swing can strike several things at once)
    last = now;
    // Both hands, in the band the actuators give most (a thump near 120 Hz, its knock near 190), long enough to be
    // felt through the swing's own effect: a stick's tap .. a claymore's blow, each one plain
    float a = cost >= 20 ? 1.0f : .85f + .0075f * (float)cost;
    dualsense_fx_impact(a, 0, 120, 75);
}

void dualsense_exhausted(void) { dualsense_fx_exhausted(); }

// ------------------------------------------------------------------ the rest
void dualsense_frame(bool menu) {
    play_ui = menu || framepace_loading_ui() || framepace_dialogue_ui();
    play_ns = plat_now_ns();
}

RT_ON_RESET(dualsense_reset) {
    play_ns = 0;
    play_ui = true;
    for (int i = 0; i < DS_TE_COUNT; i++) te_ns[i] = 0;
    for (int i = 0; i < DS_GLOW_COUNT; i++) glow_ns[i] = 0;
}

static SDL_Gamepad *last_pad;  // (dualsense_update's last full turn: main thread)
static uint64_t last_ns;
static bool last_focused, last_hd, last_valid;

bool dualsense_update(SDL_Gamepad *pad, bool focused) {
    uint64_t now = plat_now_ns();
    alive_ns = now;
    hd_focus = focused;
    // (called for every controller event too - a DualSense's sensors send a thousand a second)
    if (last_valid && pad == last_pad && focused == last_focused && now - last_ns < MS(5)) return last_hd;
    last_valid = true, last_pad = pad, last_focused = focused, last_ns = now;
    trig_update(pad, focused, now);
    last_hd = hd_update(pad, now);
    hd_live = last_hd;
    dualsense_fx_enable(last_hd && focused && g_settings.ds_effects);
    return last_hd;
}

void dualsense_pad_closed(SDL_Gamepad *gone) {
    if (!gone) return;
    last_valid = false;
    if (usb_pad == gone) usb_close();
    if (bt_pad == gone) bt_close();
    hd_live = usb_stream || bt_dev;
    pthread_mutex_lock(&tlock);
    if (treq_pad == gone) treq_pad = NULL;  // (a request not sent yet: dropped)
    if (lreq_pad == gone) lreq_pad = NULL;
    while (tbusy_pad == gone) pthread_cond_wait(&tdone, &tlock);
    pthread_mutex_unlock(&tlock);
    if (tpad == gone) tpad = NULL, tsent_valid = false;
    if (lpad == gone) lpad = NULL;
}
