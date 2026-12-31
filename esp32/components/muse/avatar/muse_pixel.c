/* Xiaobai face: upstream Agent-Tong/stackchan-faces Kawaii style.
 *
 * The face engine and renderer are copied verbatim (unmodified) from
 * https://github.com/Agent-Tong/stackchan-faces commit 22be61d:
 *   stackchan_face.h, stackchan_face_engine.c, stackchan_face_render.c
 * Copyright (c) 2026 Agent-Tong, MIT License; full text in
 * STACKCHAN_FACES_LICENSE.txt next to this file. The Plain style in
 * that code is inspired by m5stack-avatar (MIT, Copyright (c) 2018
 * Shinya Ishikawa), as noted in the upstream license file.
 *
 * This file is only the glue between muse_pixel_* (the firmware's
 * avatar API) and the upstream engine/renderer, rendering style
 * SC_FACE_KAWAII (the third style). Canvas is the full 320x240
 * panel, so the upstream renderer's viewport is 1:1 with its
 * 320x240 design space (no shrink, no side/top bands). Pure-black
 * background, as upstream (v2.31's 0x1a1218 remap read as dark
 * grey on device, Mason 2026-12-31). Double-buffered in PSRAM
 * (2x153600 B): render into the back buffer, swap, so LVGL strip
 * decode never reads a frame being redrawn (v2.31 eye double
 * image / tearing).
 * muse_pixel_set_size() takes the canvas height; the width is
 * always 4:3 of it (320 at full size). */
#include "muse_pixel.h"
#include "stackchan_face.h"
#include <math.h>
#include <string.h>
#include <time.h>
#include "esp_attr.h"
#include "esp_netif_sntp.h"
#include "esp_sntp.h"
#include <stdlib.h>
#include <stdatomic.h>
#include "esp_random.h"

#define FB_W 320
#define FB_H 240
EXT_RAM_BSS_ATTR static uint16_t s_fb[2][FB_W * FB_H];
static volatile int s_front;   /* buffer LVGL strips read; render writes the other */
static int s_size;

void muse_pixel_set_background(uint32_t rgb)
{
    (void)rgb;   /* pure black, as upstream; backdrop matches in muse_ui */
    /* Clock-in-eyes needs a wall clock. Nothing else starts SNTP in
     * this build: noise_device_key_time_init() is behind
     * CONFIG_HOMEHUB_DEVICE_KEY_AUTH, which is off here, so time()
     * stayed at epoch and clock_digits() never passed its
     * 1700000000 floor (37 s idle on device, no clock, v2.31).
     * Start SNTP once (called from muse_ui_start) and pin Taiwan
     * time so localtime_r shows HH:MM correctly. */
    static bool sntp_started;
    if (!sntp_started) {
        sntp_started = true;
        setenv("TZ", "CST-8", 1);
        tzset();
        esp_sntp_config_t cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
        cfg.start = true;
        if (!esp_sntp_enabled()) esp_netif_sntp_init(&cfg);
    }
}
uint32_t muse_pixel_accent(muse_mode_t mode)
{
    switch (mode) {
    case MUSE_MODE_LISTENING: return 0xf28bb4;
    case MUSE_MODE_THINKING: return 0xb79ced;
    case MUSE_MODE_SPEAKING: return 0xff9e9e;
    case MUSE_MODE_ERROR: return 0xd64545;
    default: return 0xf6b8c1;
    }
}
uint32_t muse_pixel_working_accent(void) { return 0xb79ced; }
uint16_t muse_pixel_cell_rgb565(int x, int y)
{
    if (x < 0 || x >= MUSE_PX_W || y < 0 || y >= MUSE_PX_H) return 0;
    int fx = (x * FB_W) / MUSE_PX_W + FB_W / MUSE_PX_W / 2;
    int fy = (y * FB_H) / MUSE_PX_H + FB_H / MUSE_PX_H / 2;
    return s_fb[s_front][fy * FB_W + fx];
}
void muse_pixel_set_size(int px)
{
    s_size = px < MUSE_PIXEL_MAX_PX ? px : MUSE_PIXEL_MAX_PX;
}
void muse_pixel_scale(uint16_t *dst, int stride_px, int x0, int x1, int y0, int y1)
{
    int size = s_size > 0 ? s_size : FB_H;   /* canvas height; width is 4:3 */
    int dst_w = size * FB_W / FB_H;
    for (int y = y0; y <= y1; y++, dst += stride_px) {
        int fy = y * FB_H / size;
        if (fy < 0) fy = 0;
        if (fy >= FB_H) fy = FB_H - 1;
        const uint16_t *row = &s_fb[s_front][fy * FB_W];
        if (size == FB_H) {
            memcpy(dst, row + x0, (size_t)(x1 - x0 + 1) * sizeof(uint16_t));
        } else {
            for (int x = x0; x <= x1; x++) {
                int fx = x * FB_W / dst_w;
                if (fx < 0) fx = 0;
                if (fx >= FB_W) fx = FB_W - 1;
                dst[x - x0] = row[fx];
            }
        }
    }
}


/* Shake faces (upstream SHAKING loop + 4 reactions): the board's
 * BMI270 task reports shaking edges here; build_expr() loops
 * SC_ANIM_SHAKING while shaking and, on the stop edge, plays one
 * random reaction (SURPRISED/WOBBLY/DIZZY/KNOCKED_OUT) once.
 * Idle only, so a shake never interrupts a conversation. */
static atomic_bool s_shaking;
void muse_pixel_shake(bool shaking) { atomic_store(&s_shaking, shaking); }

static bool clock_digits(uint8_t out[4])
{
    time_t now = time(NULL);
    struct tm tmv;
    if (now < 1700000000 || !localtime_r(&now, &tmv)) return false;
    out[0] = (uint8_t)(tmv.tm_hour / 10);
    out[1] = (uint8_t)(tmv.tm_hour % 10);
    out[2] = (uint8_t)(tmv.tm_min / 10);
    out[3] = (uint8_t)(tmv.tm_min % 10);
    return true;
}

static float clamp01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }

/* Blink factor for the hand-built expressions below: 1 normally,
 * dipping to 0 briefly every 3.4 s (the upstream idle animations
 * blink on their own). */
static float blink_open(float t)
{
    float ph = fmodf(t, 3.4f);
    if (ph <= 3.22f) return 1.0f;
    return 1.0f - sinf((ph - 3.22f) / 0.18f * 3.14159f);
}

static void add_blush(sc_expr_t *e, float a)
{
    for (int s = -1; s <= 1; s += 2) {
        if (e->nmarks >= SC_MAX_MARKS) return;
        sc_mark_t *m = &e->marks[e->nmarks++];
        memset(m, 0, sizeof(*m));
        m->k = SC_MK_BLUSH;
        m->x = 76.0f * (float)s;
        m->y = 24.0f;
        m->r = 20.0f;
        m->a = a;
    }
}

static void build_expr(const muse_pose_t *p, sc_expr_t *e)
{
    float t = p->t;
    bool happy = p->happy > 0.3f;

    if (p->mode == MUSE_MODE_IDLE && !happy) {
        static bool was_shaking;
        static float shake_t0, reaction_t0 = -100.0f;
        static int reaction = SC_ANIM_SURPRISED;
        bool shaking = atomic_load(&s_shaking);
        if (shaking && !was_shaking) shake_t0 = t;
        if (!shaking && was_shaking) {
            reaction = SC_ANIM_SURPRISED + (int)(esp_random() % 4);
            reaction_t0 = t;
        }
        was_shaking = shaking;
        if (shaking) {
            sc_engine_eval(SC_ANIM_SHAKING,
                           fmodf(t - shake_t0, sc_anim_duration(SC_ANIM_SHAKING)), e);
            e->t = t;
            return;
        }
        if (t - reaction_t0 < sc_anim_duration(reaction)) {
            sc_engine_eval(reaction, t - reaction_t0, e);
            e->t = t;
            return;
        }
        /* Clock-in-eyes: last 3 s of every 20 s while idle, only
         * with a valid wall clock (upstream sc_engine_clock). */
        float cycle = fmodf(t, 20.0f);
        uint8_t digits[4];
        if (cycle > 17.0f && clock_digits(digits)) {
            sc_engine_clock(cycle - 17.0f, digits, e);
            e->t = t;
            return;
        }
        /* Upstream 8 idle faces in sequence (24 s loop). */
        static const int idle_anims[] = {
            SC_ANIM_LOOK, SC_ANIM_TILT, SC_ANIM_WINK, SC_ANIM_BOUNCE,
            SC_ANIM_HUM, SC_ANIM_NOTICE, SC_ANIM_YAWN, SC_ANIM_SIGH,
        };
        float pos = fmodf(t, 24.0f);
        for (unsigned i = 0; i < sizeof(idle_anims) / sizeof(idle_anims[0]); i++) {
            float dur = sc_anim_duration(idle_anims[i]);
            if (pos < dur) {
                sc_engine_eval(idle_anims[i], pos, e);
                e->t = t;
                return;
            }
            pos -= dur;
        }
        sc_expr_rest(e);
        e->t = t;
        return;
    }

    if (happy && p->mode != MUSE_MODE_ERROR && p->mode != MUSE_MODE_OFF &&
        p->mode != MUSE_MODE_SPEAKING) {
        sc_engine_eval(SC_ANIM_BOUNCE, fmodf(t, sc_anim_duration(SC_ANIM_BOUNCE)), e);
        e->t = t;
        return;
    }

    sc_expr_rest(e);
    e->t = t;
    float open = blink_open(t);
    switch (p->mode) {
    case MUSE_MODE_LISTENING:
        e->eyeL.open = e->eyeR.open = open;
        e->eyeL.sc = e->eyeR.sc = 1.15f;
        e->mouth.k = SC_MOUTH_CAT;
        add_blush(e, 0.85f);
        break;
    case MUSE_MODE_THINKING:
        e->eyeL.k = e->eyeR.k = SC_EYE_SLEEPY;
        e->eyeL.open = e->eyeR.open = 0.45f * open + 0.1f;
        e->look_x = 0.5f;
        e->look_y = -0.5f;
        e->mouth.k = SC_MOUTH_O;
        e->mouth.open = 0.25f;
        e->mouth.has_open = true;
        if (e->nmarks < SC_MAX_MARKS) {
            sc_mark_t *m = &e->marks[e->nmarks++];
            memset(m, 0, sizeof(*m));
            m->k = SC_MK_QUESTION;
            m->screen = true;
            m->x = 252.0f;
            m->y = 48.0f;
            m->r = 14.0f;
            m->a = 0.6f + 0.4f * sinf(t * 3.0f);
        }
        break;
    case MUSE_MODE_SPEAKING: {
        float level = clamp01(p->level);
        if (happy) {
            e->eyeL.k = e->eyeR.k = SC_EYE_HAPPY;
        } else {
            e->eyeL.open = e->eyeR.open = open;
        }
        e->mouth.k = SC_MOUTH_GRIN;
        e->mouth.open = 0.12f + 0.88f * level;
        e->mouth.has_open = true;
        add_blush(e, 0.9f);
        break;
    }
    case MUSE_MODE_ERROR:
        e->eyeL.k = e->eyeR.k = SC_EYE_X;
        e->mouth.k = SC_MOUTH_FROWN;
        break;
    case MUSE_MODE_OFF:
    case MUSE_MODE_BOOT:
        e->eyeL.k = e->eyeR.k = SC_EYE_SLEEPY;
        e->eyeL.open = e->eyeR.open = 0.08f;
        e->mouth.k = SC_MOUTH_CAT;
        e->bright = p->mode == MUSE_MODE_OFF ? 0.35f : 0.8f;
        break;
    default: /* IDLE with happy handled above; rest pose otherwise */
        e->eyeL.open = e->eyeR.open = open;
        e->mouth.k = SC_MOUTH_CAT;
        add_blush(e, 0.7f);
        break;
    }
}

void muse_pixel_render(const muse_pose_t *p)
{
    sc_expr_t expr;
    build_expr(p, &expr);
    int back = s_front ^ 1;
    sc_face_render(s_fb[back], FB_W, FB_H, SC_FACE_KAWAII, &expr, false);
    s_front = back;   /* publish whole frame at once */
}
