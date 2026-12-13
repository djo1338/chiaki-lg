#pragma once

#include <SDL2/SDL.h>
#include <chiaki/session.h>
#include <chiaki/controller.h>

typedef struct InputContext InputContext;

InputContext *input_init(void);
void          input_fini(InputContext *ctx);

// Set the active chiaki session so the evdev reader thread can push
// controller state updates directly (bypassing SDL's joystick subsystem).
// Call this after chiaki_session_start() succeeds.
void input_set_session(InputContext *ctx, ChiakiSession *session);

// Rumble from the console (CHIAKI_EVENT_RUMBLE): left = low-frequency motor,
// right = high-frequency motor, 0-255. Sent to every pad with kernel force
// feedback; 0/0 stops. Safe to call from the chiaki event thread.
void input_rumble(InputContext *ctx, uint8_t left, uint8_t right);

// Handle SDL keyboard events from the TV remote only.
// Gamepad buttons/axes are handled internally via direct evdev + EVIOCGRAB.
void input_handle_event(SDL_Event *ev, InputContext *ctx, ChiakiSession *session);
