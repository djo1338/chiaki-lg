#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <ss4s.h>
#include <chiaki/audio.h>
#include <chiaki/session.h>

typedef struct AudioContext AudioContext;

/* passthrough=false (default): Opus is decoded in the app with libopus and
 * fed to SS4S as PCM S16LE, like Moonlight does for stereo on webOS.
 * passthrough=true: raw Opus packets are fed to NDL (behaviour of v0.1.2,
 * crashes in NDL_DirectMediaLoad on webOS 11). */
AudioContext    *audio_init(SS4S_Player *player, bool passthrough);
void             audio_fini(AudioContext *ctx);
ChiakiAudioSink  audio_make_sink(AudioContext *ctx);
