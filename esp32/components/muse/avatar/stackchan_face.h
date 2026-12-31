/*
 * stackchan-faces — shared expression engine and 4 face styles for 320x240 robots.
 * One motion engine turns time into an expression state (sc_expr_t); four style renderers
 * (Plain, LED dot matrix, Kawaii minimal, Sci-fi visor) draw it into an RGB565 framebuffer.
 * Pure C99 with zero heap allocation; standalone host build with optional ESP-IDF
 * PSRAM placement macro (`esp_attr.h`).
 *
 * Plain style is inspired by m5stack-avatar (MIT License, Copyright (c) 2018 Shinya Ishikawa).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SC_FACE_MAX_W 320
#define SC_FACE_MAX_H 240
#define SC_MAX_MARKS 24
#define SC_FACE_FPS 24.0f

typedef enum {
    SC_FACE_PLAIN = 0,   /* Plain (classic round eyes & bar mouth); default */
    SC_FACE_LED = 1,     /* 64x48 LED dot matrix */
    SC_FACE_KAWAII = 2,  /* Kawaii minimal */
    SC_FACE_VISOR = 3,   /* Sci-fi visor (colour) */
    SC_FACE_STYLE_COUNT = 4,
} sc_face_style_t;

typedef enum {
    SC_ANIM_NONE = 0,
    /* Shake loop + 4 random reactions */
    SC_ANIM_SHAKING = 1,     /* 24 f loop */
    SC_ANIM_SURPRISED = 2,   /* 36 f */
    SC_ANIM_WOBBLY = 3,      /* 48 f */
    SC_ANIM_DIZZY = 4,       /* 60 f */
    SC_ANIM_KNOCKED_OUT = 5, /* 72 f */
    /* 8 idle faces between clock moments */
    SC_ANIM_LOOK = 6,        /* 72 f Look around */
    SC_ANIM_TILT = 7,        /* 72 f Curious head tilt */
    SC_ANIM_YAWN = 8,        /* 96 f Sleepy yawn */
    SC_ANIM_BOUNCE = 9,      /* 48 f Happy bounce */
    SC_ANIM_WINK = 10,       /* 48 f Wink and sparkle */
    SC_ANIM_SIGH = 11,       /* 96 f Bored sigh */
    SC_ANIM_NOTICE = 12,     /* 72 f Notice something */
    SC_ANIM_HUM = 13,        /* 72 f Hum */
    SC_ANIM_CLOCK = 14,      /* 3.0 s Clock moment (72 f) */
    SC_ANIM_COUNT = 15,
} sc_anim_id_t;

typedef enum {
    SC_EYE_OPEN = 0,
    SC_EYE_HAPPY,
    SC_EYE_SHUT,
    SC_EYE_X,
    SC_EYE_SWIRL,
    SC_EYE_SHOCK,
    SC_EYE_SLEEPY,
    SC_EYE_SPARKLE,
    SC_EYE_TEAR,
    SC_EYE_WINK,
} sc_eye_kind_t;

typedef enum {
    SC_MOUTH_REST = 0,
    SC_MOUTH_SMILE,
    SC_MOUTH_GRIN,
    SC_MOUTH_O,
    SC_MOUTH_WAVE,
    SC_MOUTH_FROWN,
    SC_MOUTH_SHOUT,
    SC_MOUTH_YAWN,
    SC_MOUTH_CAT,
    SC_MOUTH_FLAT,
} sc_mouth_kind_t;

typedef enum {
    SC_MK_NONE = 0,
    SC_MK_SWEAT,
    SC_MK_BLUSH,
    SC_MK_STAR,
    SC_MK_Z,
    SC_MK_NOTE,
    SC_MK_QUESTION,
    SC_MK_BANG,
    SC_MK_SPARKLE,
    SC_MK_CRACK,
    SC_MK_STREAK,
    SC_MK_GHOST,
    SC_MK_PUFF,
    SC_MK_DOT,
    SC_MK_RAY,
    SC_MK_VEIN,
    SC_MK_BUBBLE,
    SC_MK_GLOOM,
    SC_MK_SHADOW,
} sc_mark_kind_t;

typedef struct {
    uint8_t k;     /* sc_eye_kind_t */
    float open;    /* 0..1 */
    float spin;    /* radians (swirl / tear) */
    float w;       /* width factor (default 1) */
    float sc;      /* uniform scale (default 1) */
    float dy;      /* vertical px offset in 320x240 units (default 0) */
} sc_eye_t;

typedef struct {
    uint8_t k;     /* sc_mouth_kind_t */
    float open;    /* 0..1 intensity or openness */
    float w;       /* width factor (default 1) */
    float ph;      /* wave phase */
    bool has_open; /* whether open was explicitly set */
} sc_mouth_t;

typedef struct {
    uint8_t k;     /* sc_mark_kind_t */
    bool screen;   /* true = 320x240 screen space; false = face space */
    bool back;     /* true = draw behind face */
    float x, y;
    float r;
    float a;
    float rot;
    float len;
} sc_mark_t;

typedef struct {
    bool on;
    bool out;
    float k;          /* 1..0 eye scale factor */
    float roll;       /* 0..1 row roll progress */
    uint8_t digits[4];
} sc_clock_t;

typedef struct {
    float x, y;
    float s;
    float rot;
    float sx, sy;
    float persp;
    float look_x, look_y;
    sc_eye_t eyeL, eyeR;
    sc_mouth_t mouth;
    float cam_x, cam_y;
    float flash;      /* 0..0.5 white flash */
    float bright;     /* 0..1 overall brightness (OFF mode fade) */
    float t;          /* seconds since boot (for subtle visor scan / shimmer) */
    sc_clock_t clock;
    int nmarks;
    sc_mark_t marks[SC_MAX_MARKS];
} sc_expr_t;

/* 3x5 clock digit font (bit 2 = left pixel), shared across all 4 styles. */
extern const uint8_t SC_CK_FONT[10][5];
extern const int SC_CK_X[4];

/* Reset expression to exact rest pose ({}). */
void sc_expr_rest(sc_expr_t *e);

/* Number of 24 fps frames for animation id (1..14); 0 for NONE. */
int sc_anim_frames(int id);
float sc_anim_duration(int id);
bool sc_anim_is_loop(int id);
const char *sc_anim_name(int id);
const char *sc_style_name(int style);

/* Evaluate animation id (1..13) at elapsed seconds `t_sec` into `out` (resets `out` first). */
void sc_engine_eval(int id, float t_sec, sc_expr_t *out);

/* Evaluate clock moment at elapsed seconds `t_sec` (0..3.0 s) with digits[4]. */
void sc_engine_clock(float t_sec, const uint8_t digits[4], sc_expr_t *out);

/* Bitmask (bits 0..4) of clock rows visible for `ck`. */
uint8_t sc_clock_rows(const sc_clock_t *ck);

/* Render `E` in `style` (0..3) into RGB565 buffer `fb` of size `W x H` (W <= 320, H <= 240).
 * Rejects NULL pointers, non-positive dimensions, out-of-range `nmarks`, or non-finite fields.
 * `lite` = true is a caller-controlled flag to drop optional glow/halo passes.
 * Note: Not thread-safe (uses shared static LUTs/buffers); callers must serialize rendering.
 * Assumes >= 32-bit signed `int` and caller-owned contiguous `fb` of at least `W * H` uint16_t. */
void sc_face_render(uint16_t *fb, int W, int H, int style, const sc_expr_t *E, bool lite);

#ifdef __cplusplus
}
#endif
