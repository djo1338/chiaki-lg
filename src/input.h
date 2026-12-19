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

// The pad is announced to the PS5 as a DualSense (true) or a DualShock 4:
// sets the touchpad coordinate range to match. Call before the session starts.
void input_set_dualsense(InputContext *ctx, bool dualsense);

// Rumble from the console (CHIAKI_EVENT_RUMBLE): left = low-frequency motor,
// right = high-frequency motor, 0-255. Sent to every pad with kernel force
// feedback; 0/0 stops. Safe to call from the chiaki event thread.
void input_rumble(InputContext *ctx, uint8_t left, uint8_t right);

// Stop every pad's rumble (app side: session end, shutdown). Not counted as a
// console event.
void input_rumble_stop(InputContext *ctx);

// PS5 vibration intensity (CHIAKI_EVENT_HAPTIC_INTENSITY): scales console
// rumble events like chiaki-ng does; Off drops them.
void input_set_rumble_intensity(InputContext *ctx, ChiakiDualSenseEffectIntensity intensity);

// DualSense haptics stream (16-bit stereo PCM, 3000 Hz), turned into rumble on
// pads without haptic actuators. Use as the session's haptics sink frame_cb.
void input_haptics_frame(uint8_t *buf, size_t buf_size, void *user);

// Handle SDL keyboard events from the TV remote only.
// Gamepad buttons/axes are handled internally via direct evdev + EVIOCGRAB.
void input_handle_event(SDL_Event *ev, InputContext *ctx, ChiakiSession *session);
