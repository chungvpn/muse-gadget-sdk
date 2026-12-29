/*
 * Xiaobai v1: spoken replies through Mason's self-hosted EdgeTTS service
 * (the gadget-tts container on the Singapore host, voice
 * zh-TW-HsiaoChenNeural, proven on the Waveshare 1.85B on 2026-12-12).
 *
 * Registers a muse_tts.h provider when CONFIG_MUSE_TTS_URL is set; with an
 * empty URL it registers nothing and replies stay captions, as stock.
 * The endpoint expects POST {"text": "..."} with an optional
 * "Authorization: Bearer <CONFIG_MUSE_TTS_TOKEN>" header and returns MP3.
 * The server strips markdown and truncates to 800 characters.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Call once at startup, before muse_chat_start(). */
void muse_tts_edgetts_init(void);

#ifdef __cplusplus
}
#endif
