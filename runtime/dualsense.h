// DualSense HD haptics and adaptive triggers (runtime/hle/dualsense.c), and the haptic effects made from the game's
// own sounds (runtime/hle/dualsense_fx.c; Controls > DualSense haptics / haptic effects / adaptive triggers).
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct SDL_Gamepad SDL_Gamepad;

// Main thread, from vibration_update: the controller in use and whether the game has the focus. True while this pad's
// HD haptics play (by cable through its audio device, over Bluetooth through its haptics reports): the SDL two-motor
// rumble then stays off.
bool dualsense_update(SDL_Gamepad *pad, bool focused);
// Main thread: a controller is about to be closed (nothing is sent to it after this returns)
void dualsense_pad_closed(SDL_Gamepad *pad);
// Game thread, once a frame (runtime/hle/input.c input_cam_frame): the pause menu, the map, the start screen or the PC
// pointer's menus are up (it adds loading screens and message boxes: the triggers go slack), or play
void dualsense_frame(bool menu);
// Game thread (runtime/assists.c): Link lost `quarters` quarter hearts / something else lost `cost` life to a blow /
// his stamina ran out
void dualsense_hurt(int quarters);
void dualsense_hit(uint32_t cost);
void dualsense_exhausted(void);

// Main thread (runtime/hle/input.c): whether the trigger on `side` (0 L2, 1 R2) at `axis` (0..32767) counts as pulled.
// False: no adaptive effect sets where (the caller's own threshold). With one, the pull counts where the effect gives
// - the bow's full draw, the shield's click - and lets go once the trigger is back past the point it held from.
bool dualsense_trigger_pulled(SDL_Gamepad *pad, int side, int axis, bool *pulled);

// What happens that the triggers and the light bar answer (dualsense_trigger_event; from the effects: the sounds that
// tell of it)
enum {
    DS_TE_NONE, DS_TE_SHIELD_UP, DS_TE_SHIELD_DOWN, DS_TE_GUARD, DS_TE_BOW_DRAW, DS_TE_BOW_RELEASE, DS_TE_SURF,
    DS_TE_CLIMB, DS_TE_SWIM, DS_TE_GLIDE_ON, DS_TE_GLIDE_OFF, DS_TE_GROUND, DS_TE_SHOCK, DS_TE_SLOWMO, DS_TE_HURT,
    DS_TE_MAGNE, DS_TE_LOCKON, DS_TE_RECOIL, DS_TE_GALLOP, DS_TE_BLAST, DS_TE_DANGER, DS_TE_TICK,
    DS_TE_COUNT
};
// Any thread: it happened now (arg: its strength or kind, per event)
void dualsense_trigger_event(int ev, int arg);

// The light bar's moods (dualsense_glow, any thread: a flash or a glow of `kind`, `strength` 0..1)
enum {
    DS_GLOW_NONE, DS_GLOW_HURT, DS_GLOW_LOW_LIFE, DS_GLOW_SHOCK, DS_GLOW_FIRE, DS_GLOW_FROST, DS_GLOW_GUARDIAN,
    DS_GLOW_STASIS, DS_GLOW_MAGNESIS, DS_GLOW_CRYONIS, DS_GLOW_BOMB, DS_GLOW_FLASH, DS_GLOW_HEAL, DS_GLOW_SHRINE,
    DS_GLOW_COUNT
};
void dualsense_glow(int kind, float strength);

// ---- the effects (runtime/hle/dualsense_fx.c)
// The RomFS was opened (runtime/services/fs.c): its sound archives are read for the catalog, once, on a thread of its own
void dualsense_fx_load(const char *romfs_dir);
// The sdk's audio renderer, before it runs a command list (runtime/services/audio.c sdk_process): the sounds starting
// in it that have an effect
void dualsense_fx_sounds(uint64_t list);
// The haptics' thread (the USB audio callback or the Bluetooth sender): n frames of the effects at rate, added to l / r
void dualsense_fx_render(float *l, float *r, int n, double rate, float gain);
// (dualsense.c, main thread) effects wanted: HD haptics playing, Haptic effects on, the game in the foreground
void dualsense_fx_enable(bool on);
// (dualsense.c) an effect of no sound: one blow of amp (0..1) at tone Hz, falling in tau ms; side 0 both, 1 left, 2 right
void dualsense_fx_impact(float amp, int side, float tone, float tau_ms);
// (dualsense.c) Link out of breath: three slow, heavy beats
void dualsense_fx_exhausted(void);
