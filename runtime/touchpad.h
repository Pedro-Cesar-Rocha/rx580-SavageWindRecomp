// A PlayStation controller's extras (runtime/hle/touchpad.c): its touchpad as the Sheikah Slate's screen (Controls >
// Touchpad gestures), its Share button as the console's capture button (Controls > Share: pictures and clips).
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef union SDL_Event SDL_Event;
typedef struct SDL_Window SDL_Window;
typedef struct SDL_Gamepad SDL_Gamepad;

// Window thread, first thing for each event (runtime/hle/input.c): true when the gestures took it
bool touchpad_event(const SDL_Event *e);
// Window thread, each loop: the gestures' and Share's timing (the window itself is unused)
void touchpad_window(SDL_Window *w);
// Window thread (runtime/hle/input.c recompute_pad): the controller's buttons (SDL_GamepadButton bits) as the game
// gets them - on a PlayStation controller Share taken for pictures and clips, the touchpad's click opening the map
uint32_t touchpad_buttons(SDL_Gamepad *pad, uint32_t host);
