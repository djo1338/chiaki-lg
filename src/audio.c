#include "audio.h"
#include "app_log.h"
#include "stats.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <opus/opus.h>

/* ------------------------------------------------------------------------- */
/* SS4S compatibility layer                                                   */
/* ------------------------------------------------------------------------- */

#ifndef SS4S_OK
#ifdef SS4S_RESULT_OK
#define SS4S_OK SS4S_RESULT_OK
#else
#define SS4S_OK 0
#endif
#endif

/* Longest Opus frame is 120 ms: 5760 samples per channel at 48 kHz. */
#define AUDIO_MAX_FRAME_SAMPLES 5760
/* opus_decoder_create() handles mono and stereo only (the PS5 sends stereo). */
#define AUDIO_MAX_CHANNELS      2

/* ------------------------------------------------------------------------- */

struct AudioContext {
    SS4S_Player *player;
    bool         passthrough;   /* true: raw Opus to NDL; false: decode to PCM */
    bool         opened;
    int          channels;
    int          rate;

    OpusDecoder *decoder;
    int16_t     *pcm;           /* AUDIO_MAX_FRAME_SAMPLES * channels */
    unsigned     decode_errors;
    unsigned     feed_errors;
    uint64_t     frames;
};

static void audio_close_output(AudioContext *ctx)
{
    if (ctx->opened) {
        SS4S_PlayerAudioClose(ctx->player);
        ctx->opened = false;
    }
    if (ctx->decoder) {
        opus_decoder_destroy(ctx->decoder);
        ctx->decoder = NULL;
    }
    free(ctx->pcm);
    ctx->pcm = NULL;
}

/* ChiakiAudioSink.header_cb: called at the start of every session (also after
 * an auto-reconnect), from the chiaki audio receiver thread. */
static void audio_header_cb(ChiakiAudioHeader *header, void *user)
{
    AudioContext *ctx = (AudioContext *)user;

    app_log_always("[AUDIO] Header: rate=%u ch=%u bits=%u frame_size=%u mode=%s\n",
                   header->rate, header->channels, header->bits, header->frame_size,
                   ctx->passthrough ? "opus-passthrough" : "pcm");

    if (header->channels == 0 || header->channels > AUDIO_MAX_CHANNELS || header->rate == 0) {
        app_log_always("[AUDIO] Unsupported audio header, audio disabled\n");
        audio_close_output(ctx);
        return;
    }

    /* Same format as the running output: keep it, just reset the decoder. */
    if (ctx->opened && ctx->channels == (int)header->channels && ctx->rate == (int)header->rate) {
        if (ctx->decoder)
            opus_decoder_ctl(ctx->decoder, OPUS_RESET_STATE);
        app_log("[AUDIO] Output already open with the same format, reused\n");
        return;
    }

    audio_close_output(ctx);
    ctx->channels = (int)header->channels;
    ctx->rate     = (int)header->rate;
    ctx->decode_errors = 0;
    ctx->feed_errors   = 0;
    ctx->frames        = 0;

    SS4S_AudioInfo info;
    memset(&info, 0, sizeof(info));
    info.numOfChannels   = ctx->channels;
    info.sampleRate      = ctx->rate;
    info.samplesPerFrame = (int)header->frame_size;
    info.appName         = "org.homebrew.chiaki";

    if (ctx->passthrough) {
        info.codec = SS4S_AUDIO_OPUS;
    } else {
        int err = OPUS_OK;
        ctx->decoder = opus_decoder_create(ctx->rate, ctx->channels, &err);
        if (!ctx->decoder || err != OPUS_OK) {
            app_log_always("[AUDIO] opus_decoder_create(%d Hz, %d ch) failed: %s\n",
                           ctx->rate, ctx->channels, opus_strerror(err));
            ctx->decoder = NULL;
            return;
        }
        ctx->pcm = malloc(sizeof(int16_t) * AUDIO_MAX_FRAME_SAMPLES * (size_t)ctx->channels);
        if (!ctx->pcm) {
            app_log_always("[AUDIO] PCM buffer allocation failed\n");
            audio_close_output(ctx);
            return;
        }
        info.codec = SS4S_AUDIO_PCM_S16LE;
    }

    app_log_always("[AUDIO] SS4S_PlayerAudioOpen codec=%s ch=%d rate=%d\n",
                   ctx->passthrough ? "OPUS" : "PCM_S16LE", info.numOfChannels, info.sampleRate);
    int rc = SS4S_PlayerAudioOpen(ctx->player, &info);
    if (rc == SS4S_OK) {
        ctx->opened = true;
        app_log_always("[AUDIO] SS4S_PlayerAudioOpen OK\n");
    } else {
        app_log_always("[AUDIO] SS4S_PlayerAudioOpen FAILED rc=%d\n", rc);
        audio_close_output(ctx);
    }
}

/* ChiakiAudioSink.frame_cb: one raw Opus packet per call (buf_size is a byte
 * count, not a sample count). */
static void audio_frame_cb(uint8_t *buf, size_t buf_size, void *user)
{
    AudioContext *ctx = (AudioContext *)user;

    if (!ctx->opened || !buf || buf_size == 0) return;

    // Stats overlay counters (callback thread): encoded bytes received
    atomic_fetch_add_explicit(&g_stream_stats.audio_bytes, (uint64_t)buf_size, memory_order_relaxed);
    atomic_fetch_add_explicit(&g_stream_stats.audio_packets, 1, memory_order_relaxed);

    const unsigned char *data = buf;
    size_t size = buf_size;

    if (!ctx->passthrough) {
        int samples = opus_decode(ctx->decoder, buf, (opus_int32)buf_size,
                                  ctx->pcm, AUDIO_MAX_FRAME_SAMPLES, 0);
        if (samples < 0) {
            if (ctx->decode_errors++ < 10)
                app_log_always("[AUDIO] opus_decode failed (%u): %s\n",
                               ctx->decode_errors, opus_strerror(samples));
            return;
        }
        data = (const unsigned char *)ctx->pcm;
        size = (size_t)samples * (size_t)ctx->channels * sizeof(int16_t);
    }

    ctx->frames++;
    if (ctx->frames <= 3)
        app_log("[AUDIO] frame #%llu: %zu bytes in, %zu bytes fed\n",
                (unsigned long long)ctx->frames, buf_size, size);

    /* NOT_READY (1) is normal until NDL has loaded the media; log real errors. */
    int rc = SS4S_PlayerAudioFeed(ctx->player, data, size);
    if (rc < 0 && ctx->feed_errors++ < 10)
        app_log_always("[AUDIO] SS4S_PlayerAudioFeed error rc=%d (%u)\n", rc, ctx->feed_errors);
}

AudioContext *audio_init(SS4S_Player *player, bool passthrough)
{
    AudioContext *ctx = calloc(1, sizeof(*ctx));
    if (!ctx) return NULL;
    ctx->player = player;
    ctx->passthrough = passthrough;
    return ctx;
}

void audio_fini(AudioContext *ctx)
{
    if (!ctx) return;
    audio_close_output(ctx);
    free(ctx);
}

ChiakiAudioSink audio_make_sink(AudioContext *ctx)
{
    ChiakiAudioSink sink;
    memset(&sink, 0, sizeof(sink));
    sink.header_cb = audio_header_cb;
    sink.frame_cb  = audio_frame_cb;
    sink.user      = ctx;
    return sink;
}
