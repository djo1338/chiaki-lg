#pragma once
#include <stdbool.h>

typedef struct {
    char    *host;
    char    *psn_account_id_b64;
    char    *registered_key_b64;
    char    *rp_key_b64;
    int      rp_key_type;
    int      video_width;
    int      video_height;
    int      video_fps;
    int      video_bitrate;
    bool     ps5;
    bool     hw_decode;
    char    *video_codec;       // "h265" (default), "h265_hdr" (PS5 HDR/HEVC), or "h264"
    int      audio_volume;
    char    *audio_codec;       // "pcm" (default: Opus decoded in the app) or "opus" (raw passthrough to NDL)
    bool     enable_dualsense;  // PS5: announce a DualSense (default true) so the console sends vibration
    bool     wakeup;
    char    *ps5_mac;
    int      wakeup_delay_ms;
    bool     sleep_on_exit;
    char    *ss4s_module;
    int      log_level;         // chiaki bitmask: ERROR=1 WARNING=2 INFO=4 VERBOSE=8 DEBUG=16
    // PSN cloud wakeup — needed when PS5 ignores local UDP wakeup (port 987).
    // Copy from: %APPDATA%\Roaming\Chiaki\Chiaki.conf  →  psn_refresh_token = v3.xxxxx
    char    *psn_refresh_token; // long-lived OAuth2 refresh token (optional)
} AppConfig;

int  config_load(AppConfig *cfg, const char *path);
void config_free(AppConfig *cfg);