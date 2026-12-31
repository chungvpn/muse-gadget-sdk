/*
 * stackchan-faces — shared motion engine (pure C99, zero heap allocation).
 * Turns animation id + elapsed time into expression state sc_expr_t.
 */
#include "stackchan_face.h"

#include <math.h>
#include <string.h>

#define PI  3.14159265358979323846f
#define TAU 6.28318530717958647692f

const uint8_t SC_CK_FONT[10][5] = {
    { 7, 5, 5, 5, 7 }, { 2, 6, 2, 2, 7 }, { 7, 1, 7, 4, 7 }, { 7, 1, 7, 1, 7 }, { 5, 5, 7, 1, 1 },
    { 7, 4, 7, 1, 7 }, { 7, 4, 7, 5, 7 }, { 7, 1, 1, 1, 1 }, { 7, 5, 7, 5, 7 }, { 7, 5, 7, 1, 7 },
};
const int SC_CK_X[4] = { 60, 108, 180, 228 };

static const int ANIM_N[SC_ANIM_COUNT] = {
    0,  /* NONE */
    24, /* SHAKING (loop) */
    36, /* SURPRISED */
    48, /* WOBBLY */
    60, /* DIZZY */
    72, /* KNOCKED_OUT */
    72, /* LOOK */
    72, /* TILT */
    96, /* YAWN */
    48, /* BOUNCE */
    48, /* WINK */
    96, /* SIGH */
    72, /* NOTICE */
    72, /* HUM */
    72, /* CLOCK (3.0 s) */
};

static const char *const ANIM_NAMES[SC_ANIM_COUNT] = {
    "normal",    "shaking",     "surprised", "wobbly",  "dizzy",
    "knocked_out", "look_around", "head_tilt", "yawn",    "happy_bounce",
    "wink",      "bored_sigh",  "notice",    "hum",     "clock",
};

static const char *const STYLE_NAMES[SC_FACE_STYLE_COUNT] = {
    "Plain", "LED", "Kawaii", "Visor",
};

int sc_anim_frames(int id)
{
    return (id >= 0 && id < SC_ANIM_COUNT) ? ANIM_N[id] : 0;
}

float sc_anim_duration(int id)
{
    return (float)sc_anim_frames(id) / SC_FACE_FPS;
}

bool sc_anim_is_loop(int id)
{
    return id == SC_ANIM_SHAKING;
}

const char *sc_anim_name(int id)
{
    return (id >= 0 && id < SC_ANIM_COUNT) ? ANIM_NAMES[id] : "unknown";
}

const char *sc_style_name(int style)
{
    return (style >= 0 && style < SC_FACE_STYLE_COUNT) ? STYLE_NAMES[style] : STYLE_NAMES[0];
}

void sc_expr_rest(sc_expr_t *e)
{
    if (!e) return;
    memset(e, 0, sizeof(*e));
    e->s = 1.0f;
    e->sx = 1.0f;
    e->sy = 1.0f;
    e->bright = 1.0f;
    e->eyeL.k = SC_EYE_OPEN;
    e->eyeL.open = 1.0f;
    e->eyeL.w = 1.0f;
    e->eyeL.sc = 1.0f;
    e->eyeR = e->eyeL;
    e->mouth.k = SC_MOUTH_REST;
    e->mouth.w = 1.0f;
}

static inline float clampf(float x, float a, float b)
{
    if (!isfinite(x)) return a;
    return x < a ? a : (x > b ? b : x);
}

static inline float clamp01(float x)
{
    return clampf(x, 0.0f, 1.0f);
}

static inline float lerpf(float a, float b, float t)
{
    return a + (b - a) * t;
}

static inline float prog(float f, float a, float b)
{
    return clamp01((f - a) / (b - a));
}

static inline float e_out(float t)
{
    float u = 1.0f - t;
    return 1.0f - u * u * u;
}

static inline float e_inout(float t)
{
    if (t < 0.5f) return 4.0f * t * t * t;
    float u = -2.0f * t + 2.0f;
    return 1.0f - u * u * u * 0.5f;
}

static inline float e_back(float t)
{
    float u = t - 1.0f;
    return 1.0f + 3.2f * u * u * u + 2.2f * u * u;
}

static inline float tri(float t)
{
    return 1.0f - fabsf(2.0f * t - 1.0f);
}

typedef struct { float f, v; } kf_pt_t;

static float kf(float f, const kf_pt_t *p, int n)
{
    if (f <= p[0].f) return p[0].v;
    for (int i = 1; i < n; i++) {
        if (f <= p[i].f) {
            return lerpf(p[i - 1].v, p[i].v, e_inout((f - p[i - 1].f) / (p[i].f - p[i - 1].f)));
        }
    }
    return p[n - 1].v;
}

static float edge_dist(float px, float py, float an)
{
    float dx = cosf(an), dy = sinf(an);
    float tx = dx > 1e-6f ? (320.0f - px) / dx : dx < -1e-6f ? -px / dx : 1e9f;
    float ty = dy > 1e-6f ? (240.0f - py) / dy : dy < -1e-6f ? -py / dy : 1e9f;
    return tx < ty ? tx : ty;
}

static void add_mark(sc_expr_t *e, uint8_t k, bool screen, bool back,
                     float x, float y, float r, float a, float rot, float len)
{
    if (e->nmarks >= SC_MAX_MARKS) return;
    sc_mark_t *m = &e->marks[e->nmarks++];
    m->k = k;
    m->screen = screen;
    m->back = back;
    m->x = x;
    m->y = y;
    m->r = r;
    m->a = a;
    m->rot = rot;
    m->len = len;
}

static void set_mouth_mo(sc_expr_t *e, uint8_t k, float intensity, float w, float ph)
{
    if (intensity < 0.012f) {
        e->mouth.k = SC_MOUTH_REST;
        e->mouth.open = 0.0f;
        e->mouth.has_open = false;
    } else {
        e->mouth.k = k;
        e->mouth.open = intensity;
        e->mouth.has_open = true;
    }
    e->mouth.w = w;
    e->mouth.ph = ph;
}

static sc_eye_t eye_open(float open, float w, float sc, float dy)
{
    sc_eye_t r = { SC_EYE_OPEN, open, 0.0f, w, sc, dy };
    return r;
}

static sc_eye_t eye_sleepy(float open)
{
    if (open >= 0.995f) return eye_open(1.0f, 1.0f, 1.0f, 0.0f);
    sc_eye_t r = { SC_EYE_SLEEPY, open < 0.0f ? 0.0f : open, 0.0f, 1.0f, 1.0f, 0.0f };
    return r;
}

/* ================= SHAKE FACES ================= */

static float shake_xf(float g)
{
    return 78.0f * clampf(1.5f * sinf(TAU * 2.0f * g / 24.0f), -1.0f, 1.0f);
}

static void a_shake(float f, sc_expr_t *e)
{
    f = fmodf(f, 24.0f);
    if (f < 0.0f) f += 24.0f;
    float X = shake_xf(f);
    float V = shake_xf(f + 0.5f) - shake_xf(f - 0.5f);
    float av = fabsf(V);
    float dir = V > 0.0f ? 1.0f : (V < 0.0f ? -1.0f : 1.0f);
    float imp = clamp01((fabsf(X) - 70.0f) / 8.0f);

    for (int i = 0; i < 5; i++) {
        float len = av * (1.1f + 0.25f * (float)(i % 3));
        if (len > 70.0f) len = 70.0f;
        if (len < 2.0f) continue;
        float sx = clampf(160.0f + X - dir * (100.0f + 10.0f * (float)(i % 2)), 4.0f, 316.0f);
        add_mark(e, SC_MK_STREAK, true, false, sx, 40.0f + (float)i * 40.0f, 0.0f, 0.7f, dir > 0.0f ? PI : 0.0f, len);
    }
    for (int g = 1; g <= 2; g++) {
        add_mark(e, SC_MK_GHOST, false, false, shake_xf(f - (float)g * 1.2f) - X, 0.0f, 0.0f, 0.34f / (float)g, 0.0f, 0.0f);
    }
    if (imp > 0.3f) {
        float xe = X > 0.0f ? 312.0f : 8.0f;
        float sg = X >= 0.0f ? 1.0f : -1.0f;
        for (int j = -1; j <= 1; j++) {
            float ddx = -sg * (10.0f + 8.0f * imp), ddy = 8.0f * (float)j;
            add_mark(e, SC_MK_RAY, true, false, xe, 91.0f + (float)j * 26.0f, 0.0f, 1.0f, atan2f(ddy, ddx), hypotf(ddx, ddy));
        }
    }
    e->x = X;
    e->rot = 0.0017f * X;
    e->sx = 1.0f - 0.16f * imp;
    e->sy = 1.0f + 0.12f * imp;
    e->eyeL = eye_open(1.0f - av * 0.004f, 1.0f + av * 0.01f, 1.0f, 0.0f);
    e->eyeR = e->eyeL;
    e->mouth.k = SC_MOUTH_WAVE;
    e->mouth.open = 0.67f;
    e->mouth.has_open = true;
    e->mouth.ph = TAU * 7.0f * f / 24.0f;
    e->cam_x = 3.0f * sinf(TAU * 9.0f * f / 24.0f);
    e->cam_y = 2.0f * sinf(TAU * 12.0f * f / 24.0f);
}

static void a_surprised(float f, sc_expr_t *e)
{
    float back = prog(f, 0.0f, 6.0f), pop = prog(f, 6.0f, 13.0f), set = prog(f, 24.0f, 35.0f);
    float K = pop * (1.0f - set);
    float s = f < 6.0f ? lerpf(1.0f, 0.5f, e_inout(back))
              : f < 24.0f ? lerpf(0.5f, 1.65f, e_back(pop))
              : lerpf(1.65f, 1.0f, e_inout(set));
    float sh = (f >= 6.0f && f < 24.0f) ? 6.0f * expf(-(f - 6.0f) / 4.0f) : 0.0f;

    if (f >= 7.0f) {
        static const float ANG[8] = { 0, 180, -62, -118, 32, 148, -25, 205 };
        float ext = e_out(prog(f, 7.0f, 15.0f)), fade = 1.0f - prog(f, 20.0f, 30.0f);
        if (fade > 0.0f && 30.0f * ext > 0.5f) {
            for (int i = 0; i < 8; i++) {
                float an = ANG[i] * PI / 180.0f;
                float ed = edge_dist(160.0f, 120.0f, an);
                float r1 = ed * (0.6f + 0.38f * ext), r0 = r1 - 30.0f * ext;
                add_mark(e, SC_MK_RAY, true, false, 160.0f + cosf(an) * r0, 120.0f + sinf(an) * r0, 0.0f, fade, an, 30.0f * ext);
            }
        }
    }
    float bsc = 1.15f * e_back(prog(f, 9.0f, 17.0f)) * (1.0f - prog(f, 28.0f, 35.0f));
    if (bsc > 0.03f) {
        add_mark(e, SC_MK_BANG, true, false, 160.0f, 58.0f, 16.0f * bsc, 1.0f, 0.1f * sinf(f) * (1.0f - prog(f, 17.0f, 26.0f)), 0.0f);
    }
    float op = f >= 6.0f ? 20.0f * e_back(pop) * (1.0f - e_inout(prog(f, 22.0f, 32.0f))) : 0.0f;
    float ey = 1.0f - 0.4f * e_inout(back) * (1.0f - pop) + 0.12f * K;
    bool shock = (f >= 6.0f && set < 0.5f);
    sc_eye_t eye;
    if (shock) {
        eye = (sc_eye_t){ SC_EYE_SHOCK, ey < 1.0f ? ey : 1.0f, 0.0f, 1.0f, 1.0f, 0.0f };
    } else {
        eye = eye_open(ey < 1.0f ? ey : 1.0f, 1.0f, ey > 1.0f ? ey : 1.0f, 0.0f);
    }
    e->s = s;
    e->y = -14.0f * e_inout(back) * (1.0f - e_out(pop));
    e->eyeL = eye;
    e->eyeR = eye;
    if (op > 0.4f) {
        e->mouth.k = SC_MOUTH_O;
        e->mouth.open = op / 20.0f;
        e->mouth.has_open = true;
    } else {
        e->mouth.k = SC_MOUTH_REST;
        e->mouth.open = 0.0f;
        e->mouth.has_open = false;
    }
    e->mouth.w = 1.0f - 0.35f * back * (1.0f - pop);
    e->cam_x = sh * sinf(f * 2.1f);
    e->cam_y = sh * cosf(f * 2.7f);
}

static void a_wobbly(float f, sc_expr_t *e)
{
    float t = f / 24.0f;
    float env = expf(-1.3f * t) * e_out(prog(f, 0.0f, 3.0f)) * (1.0f - e_inout(prog(f, 32.0f, 47.0f)));
    float w0 = sinf(TAU * 1.7f * t);
    if (env > 0.02f) {
        static const float D1[5][2] = { {30,40},{90,205},{150,28},{235,214},{292,64} };
        static const float D2[3][2] = { {56,120},{262,150},{205,34} };
        float a1 = clamp01(env * 3.0f);
        for (int i = 0; i < 5; i++)
            add_mark(e, SC_MK_DOT, true, true, D1[i][0] - 0.25f * 78.0f * env * w0, D1[i][1], 1.8f, a1 * 0.55f, 0.0f, 0.0f);
        for (int i = 0; i < 3; i++)
            add_mark(e, SC_MK_DOT, true, true, D2[i][0] + 0.7f * 78.0f * env * w0, D2[i][1], 4.0f, a1, 0.0f, 0.0f);
    }
    float p = prog(f, 6.0f, 36.0f), sa = prog(f, 6.0f, 9.0f) * (1.0f - prog(f, 32.0f, 37.0f));
    if (sa > 0.01f) add_mark(e, SC_MK_SWEAT, true, false, 274.0f, lerpf(46.0f, 170.0f, p * p), 9.0f, sa, 0.0f, 0.0f);

    float js = 1.0f + 0.22f * env * sinf(TAU * 1.7f * t + 2.2f);
    e->x = 78.0f * env * w0;
    e->rot = 0.32f * env * sinf(TAU * 1.7f * t + 0.9f);
    e->sx = js;
    e->sy = 1.0f / js;
    e->persp = 0.5f * env * sinf(TAU * 1.7f * t + 1.3f);
    e->eyeL = eye_open(1.0f - 0.15f * env * sinf(TAU * 1.7f * t + 0.3f),
                       1.0f + 0.3f * env * sinf(TAU * 1.7f * t + 0.3f),
                       1.0f,
                       9.0f * env * sinf(TAU * 1.7f * t + 1.5f));
    e->eyeR = eye_open(1.0f - 0.15f * env * sinf(TAU * 1.7f * t + 2.5f),
                       1.0f + 0.3f * env * sinf(TAU * 1.7f * t + 2.5f),
                       1.0f,
                       9.0f * env * sinf(TAU * 1.7f * t + 3.7f));
    set_mouth_mo(e, SC_MOUTH_WAVE, env * 0.9f, 1.0f, -t * 9.0f);
}

static void a_dizzy(float f, sc_expr_t *e)
{
    float env = e_inout(prog(f, 0.0f, 10.0f)) * (1.0f - e_inout(prog(f, 46.0f, 58.0f)));
    float th = f * 0.2f;
    bool sp = (f >= 2.0f && f <= 54.0f);
    float x = 84.0f * env * sinf(th), y = 44.0f * env * sinf(2.0f * th);
    float sa = e_inout(prog(f, 3.0f, 10.0f)) * (1.0f - e_inout(prog(f, 46.0f, 58.0f)));

    if (sa > 0.02f) {
        for (int i = 0; i < 5; i++) {
            float q = TAU * (float)i / 5.0f + f * 0.25f;
            float dep = sinf(q), r = 5.0f + 5.0f * dep;
            if (r < 0.6f) continue;
            add_mark(e, SC_MK_STAR, true, dep < 0.0f,
                     160.0f + x * 0.6f + 130.0f * cosf(q),
                     115.0f + y * 0.6f + 62.0f * dep,
                     r, sa, f * 0.1f + (float)i, 0.0f);
        }
    }
    e->x = x;
    e->y = y;
    e->rot = 0.25f * env * sinf(th + 1.0f);
    e->s = 1.0f + 0.12f * env * sinf(th * 2.0f);
    e->persp = 0.5f * env * cosf(th);
    if (sp) {
        e->eyeL = (sc_eye_t){ SC_EYE_SWIRL, 1.0f, f * 0.45f, 1.0f, 1.0f, 0.0f };
        e->eyeR = (sc_eye_t){ SC_EYE_SWIRL, 1.0f, -f * 0.45f, 1.0f, 1.0f, 0.0f };
    } else {
        e->eyeL = eye_open(1.0f, 1.0f, 1.0f, 0.0f);
        e->eyeR = e->eyeL;
    }
    set_mouth_mo(e, SC_MOUTH_WAVE, 0.67f * env, 1.0f - 0.1f * env, f * 0.5f);
}

static void a_knock(float f, sc_expr_t *e)
{
    static const kf_pt_t KX[7] = { {0,0},{4,128},{7,98},{10,122},{16,112},{40,30},{50,0} };
    static const kf_pt_t KY[4] = { {0,0},{4,-14},{10,6},{16,0} };
    static const kf_pt_t KR[5] = { {0,0},{4,0.5f},{10,0.38f},{40,0.1f},{50,0} };
    static const kf_pt_t KSX[5] = { {0,1},{3,1.15f},{4,0.7f},{6,1.05f},{9,1} };
    static const kf_pt_t KSY[5] = { {0,1},{3,0.9f},{4,1.2f},{6,0.98f},{9,1} };

    float x = kf(f, KX, 7), y = kf(f, KY, 4);
    float r = kf(f, KR, 5), sx = kf(f, KSX, 5), sy = kf(f, KSY, 5);
    float sh = (f >= 3.0f && f < 30.0f) ? 9.0f * expf(-(f - 3.0f) / 6.0f) : 0.0f;
    float px = 312.0f, py = 96.0f;
    float cp = e_out(prog(f, 4.0f, 16.0f)), ca = 1.0f - prog(f, 34.0f, 48.0f);
    if (f >= 4.0f && ca > 0.01f) {
        add_mark(e, SC_MK_CRACK, true, false, px, py, 0.0f, ca, -2.55f, 92.0f * cp);
        add_mark(e, SC_MK_CRACK, true, false, px, py, 0.0f, ca,  2.60f, 70.0f * cp);
    }
    float bp = prog(f, 4.0f, 14.0f);
    if (bp > 0.0f && bp < 1.0f) {
        add_mark(e, SC_MK_STAR, true, false, px, py, 46.0f * e_out(prog(f, 4.0f, 8.0f)), 1.0f - bp, 0.3f, 0.0f);
        for (int i = 0; i < 6; i++) {
            float an = PI * (0.55f + (float)i * 0.18f), r0 = 18.0f + 30.0f * bp;
            add_mark(e, SC_MK_RAY, true, false, px + cosf(an) * r0, py + sinf(an) * r0, 0.0f, 1.0f - bp, an, 16.0f + 20.0f * bp);
        }
    }
    float so = prog(f, 12.0f, 18.0f) * (1.0f - prog(f, 42.0f, 50.0f));
    if (so > 0.02f) {
        for (int i = 0; i < 3; i++) {
            float q = f * 0.28f + (float)i * TAU / 3.0f;
            add_mark(e, SC_MK_STAR, true, false, 160.0f + x + 56.0f * cosf(q), 52.0f + y + 13.0f * sinf(q), 6.0f, so, f * 0.12f, 0.0f);
        }
    }
    float wl = prog(f, 44.0f, 52.0f), wr = prog(f, 52.0f, 60.0f), bl = 1.0f - 0.85f * tri(prog(f, 62.0f, 70.0f));
    for (int side = 0; side < 2; side++) {
        float wk = side == 0 ? wl : wr;
        sc_eye_t eye;
        if (f < 6.0f) eye = eye_open(1.0f, 1.0f, 1.0f + 0.2f * prog(f, 0.0f, 3.0f), 0.0f);
        else if (wk <= 0.0f) eye = (sc_eye_t){ SC_EYE_X, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f };
        else eye = eye_open(lerpf(0.1f, 1.0f, e_inout(wk)) * (f >= 62.0f ? bl : 1.0f), 1.0f, 1.0f, 0.0f);
        if (side == 0) e->eyeL = eye; else e->eyeR = eye;
    }
    float op = f < 6.0f ? 16.0f * prog(f, 1.0f, 4.0f) : 0.0f;
    if (f < 6.0f) {
        if (op > 0.3f) { e->mouth.k = SC_MOUTH_O; e->mouth.open = op / 20.0f; e->mouth.has_open = true; }
        else { e->mouth.k = SC_MOUTH_REST; e->mouth.open = 0.0f; e->mouth.has_open = false; }
    } else {
        set_mouth_mo(e, SC_MOUTH_FROWN, 1.0f - e_inout(prog(f, 50.0f, 60.0f)), 1.0f, 0.0f);
    }
    e->x = x;
    e->y = y;
    e->rot = r;
    e->sx = sx;
    e->sy = sy;
    e->cam_x = sh * sinf(f * 3.1f);
    e->cam_y = sh * cosf(f * 2.3f);
    e->flash = f >= 4.0f ? 0.4f * (1.0f - prog(f, 4.0f, 10.0f)) : 0.0f;
}

/* ================= IDLE FACES (8) ================= */

static void a_look(float f, sc_expr_t *e)
{
    static const kf_pt_t KX[6] = { {0,0},{12,-84},{34,-84},{46,86},{60,86},{71,0} };
    static const kf_pt_t KL[7] = { {0,0},{4,-10},{28,-10},{34,10},{60,10},{66,0},{71,0} };
    float x = kf(f, KX, 6), lx = kf(f, KL, 7);
    float a = fabsf(x) / 86.0f;
    if (a > 0.02f) {
        add_mark(e, SC_MK_DOT, true, true,  50.0f - x * 0.3f,  40.0f, 2.0f, 0.45f * a, 0.0f, 0.0f);
        add_mark(e, SC_MK_DOT, true, true, 270.0f - x * 0.3f, 200.0f, 2.0f, 0.45f * a, 0.0f, 0.0f);
        add_mark(e, SC_MK_DOT, true, true, 180.0f - x * 0.3f, 222.0f, 2.0f, 0.45f * a, 0.0f, 0.0f);
    }
    e->x = x;
    e->rot = (x / 86.0f) * 0.12f;
    e->s = 1.0f + 0.08f * a;
    e->persp = -(x / 86.0f) * 0.6f;
    e->look_x = lx / 14.0f;
}

static void a_tilt(float f, sc_expr_t *e)
{
    float env = e_inout(prog(f, 0.0f, 10.0f)) * (1.0f - e_inout(prog(f, 56.0f, 70.0f)));
    float bl = 1.0f - 0.9f * tri(prog(f, 36.0f, 41.0f));
    float sc = 1.6f * e_back(prog(f, 8.0f, 18.0f)) * (1.0f - prog(f, 56.0f, 66.0f));
    if (sc > 0.03f) add_mark(e, SC_MK_QUESTION, true, false, 258.0f, 60.0f, 17.0f * sc, 1.0f, 0.15f * sinf(f * 0.3f), 0.0f);
    e->rot = -0.38f * env;
    e->x = -26.0f * env;
    e->persp = 0.5f * env;
    e->s = 1.0f + 0.1f * env;
    e->look_y = -0.36f * env;
    e->eyeL = eye_open(bl, 1.0f, 1.0f, 0.0f);
    e->eyeR = e->eyeL;
    e->mouth.k = SC_MOUTH_REST;
    e->mouth.w = 1.0f - 0.35f * env;
}

static void a_yawn(float f, sc_expr_t *e)
{
    float dr = e_inout(prog(f, 0.0f, 18.0f));
    float sq = e_inout(prog(f, 22.0f, 34.0f)) * (1.0f - e_inout(prog(f, 50.0f, 60.0f)));
    float wk = e_inout(prog(f, 64.0f, 84.0f));
    float op = 34.0f * e_inout(prog(f, 18.0f, 36.0f)) * (1.0f - e_inout(prog(f, 46.0f, 58.0f)));
    float ey = 1.0f - 0.65f * dr * (1.0f - wk) - 0.3f * sq;
    for (int i = 0; i < 3; i++) {
        float s0 = 36.0f + 10.0f * (float)i, p = prog(f, s0, s0 + 34.0f);
        if (p > 0.0f && p < 1.0f) {
            add_mark(e, SC_MK_Z, true, false, lerpf(205.0f, 318.0f, p) + 4.0f * sinf(p * 9.0f),
                     lerpf(80.0f, -5.0f, p), 9.0f * (0.9f + 0.45f * (float)i), 1.0f, 0.0f, 0.0f);
        }
    }
    e->y = 9.0f * dr * (1.0f - wk);
    e->sy = 1.0f + 0.07f * op / 34.0f;
    e->sx = 1.0f - 0.05f * op / 34.0f;
    e->eyeL = eye_sleepy(ey);
    e->eyeR = e->eyeL;
    set_mouth_mo(e, SC_MOUTH_YAWN, op / 34.0f, 1.0f, 0.0f);
}

static void a_bounce(float f, sc_expr_t *e)
{
    static const float HP[3][3] = { {0,16,66}, {16,32,44}, {32,46,24} };
    float ramp = e_inout(prog(f, 0.0f, 5.0f)) * (1.0f - e_inout(prog(f, 40.0f, 47.0f)));
    float y = 0.0f, u = 0.0f;
    for (int i = 0; i < 3; i++) {
        if (f >= HP[i][0] && f < HP[i][1]) {
            u = (f - HP[i][0]) / (HP[i][1] - HP[i][0]);
            y = -HP[i][2] * sinf(PI * u);
        }
    }
    float su = sinf(PI * u);
    float g = powf(1.0f - su, 6.0f);
    if (ramp > 0.02f) add_mark(e, SC_MK_SHADOW, true, false, 160.0f, 228.0f, 60.0f + y * 0.5f, 0.4f * ramp, 0.0f, 0.0f);
    sc_eye_t eye = ramp > 0.3f ? (sc_eye_t){ SC_EYE_HAPPY, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f } : eye_open(1.0f, 1.0f, 1.0f, 0.0f);
    e->y = y;
    e->sx = 1.0f + 0.22f * g * ramp;
    e->sy = 1.0f - 0.2f * g * ramp + 0.1f * su * ramp;
    e->eyeL = eye;
    e->eyeR = eye;
    set_mouth_mo(e, SC_MOUTH_SMILE, ramp, 1.0f + 0.1f * ramp, 0.0f);
}

static void a_wink(float f, sc_expr_t *e)
{
    float env = e_inout(prog(f, 0.0f, 8.0f)) * (1.0f - e_inout(prog(f, 34.0f, 46.0f)));
    float wn = e_inout(prog(f, 10.0f, 14.0f)) * (1.0f - e_inout(prog(f, 28.0f, 34.0f)));
    float sp = e_back(prog(f, 12.0f, 20.0f)) * (1.0f - prog(f, 28.0f, 34.0f));
    if (sp > 0.03f) {
        add_mark(e, SC_MK_SPARKLE, true, false, 62.0f, 52.0f, 18.0f * sp, 1.0f,  f * 0.15f, 0.0f);
        add_mark(e, SC_MK_STAR,    true, false, 36.0f, 86.0f,  7.0f * sp, 1.0f, -f * 0.10f, 0.0f);
        add_mark(e, SC_MK_STAR,    true, false, 90.0f, 36.0f,  8.0f * sp, 1.0f,  f * 0.20f, 0.0f);
    }
    float p = prog(f, 16.0f, 34.0f);
    if (p > 0.0f && p < 1.0f) {
        static const float Q[3][2] = { {14,20},{10,70},{40,8} };
        float eo = e_out(p);
        for (int i = 0; i < 3; i++)
            add_mark(e, SC_MK_DOT, true, false, lerpf(62.0f, Q[i][0], eo), lerpf(52.0f, Q[i][1], eo), 2.6f * (1.0f - p), 1.0f, 0.0f, 0.0f);
    }
    e->s = 1.0f + 0.12f * env;
    e->rot = -0.08f * env;
    e->persp = 0.4f * env;
    e->eyeL = wn > 0.5f ? (sc_eye_t){ SC_EYE_WINK, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f } : eye_open(1.0f - 0.96f * wn, 1.0f, 1.0f, 0.0f);
    e->eyeR = eye_open(1.0f, 1.0f, env > 0.01f ? 1.0f + 0.1f * env : 1.0f, 0.0f);
    set_mouth_mo(e, SC_MOUTH_SMILE, env, 1.0f - 0.15f * env, 0.0f);
}

static void a_sigh(float f, sc_expr_t *e)
{
    float sag = e_inout(prog(f, 30.0f, 52.0f)) * (1.0f - e_inout(prog(f, 72.0f, 92.0f)));
    float br = sinf(PI * prog(f, 0.0f, 30.0f));
    float op = 7.0f * e_inout(prog(f, 32.0f, 40.0f)) * (1.0f - e_inout(prog(f, 56.0f, 66.0f)));
    for (int i = 0; i < 3; i++) {
        float p = prog(f, 32.0f + 7.0f * (float)i, 62.0f + 7.0f * (float)i);
        if (p > 0.0f && p < 1.0f) {
            add_mark(e, SC_MK_PUFF, true, false, lerpf(150.0f, 30.0f, p), 220.0f - p * 50.0f - 9.0f * (float)i,
                     lerpf(5.0f, 17.0f, p), 0.75f * (1.0f - p), 0.0f, 0.0f);
        }
    }
    float eo = 1.0f - 0.55f * sag;
    e->s = 1.0f + 0.06f * br;
    e->y = 62.0f * sag - 4.0f * br;
    e->sy = 1.0f - 0.1f * sag;
    e->look_x = -sag;
    e->look_y = 0.43f * sag;
    e->eyeL = eye_open(eo, 1.0f, 1.0f, 0.0f);
    e->eyeR = e->eyeL;
    set_mouth_mo(e, SC_MOUTH_O, op / 7.0f * 0.34f, 1.0f, 0.0f);
}

static void a_notice(float f, sc_expr_t *e)
{
    float att = e_inout(prog(f, 12.0f, 16.0f)) * (1.0f - e_inout(prog(f, 50.0f, 60.0f)));
    float pd = prog(f, 20.0f, 46.0f);
    float dx = lerpf(-10.0f, 330.0f, pd), dy = 40.0f + 30.0f * sinf(PI * pd);
    float tx = f < 20.0f ? -10.0f : f <= 46.0f ? clampf((dx - 160.0f) / 150.0f, -1.0f, 1.0f) * 10.0f : 10.0f;
    float ty = (f < 20.0f || f > 46.0f) ? -5.0f : clamp01((dy - 91.0f) / 60.0f) * 6.0f - 3.0f;
    float bsc = 0.8f * e_back(prog(f, 12.0f, 20.0f)) * (1.0f - prog(f, 24.0f, 30.0f));
    if (bsc > 0.03f) add_mark(e, SC_MK_BANG, true, false, 160.0f, 34.0f, 16.0f * bsc, 1.0f, 0.0f, 0.0f);
    if (f >= 20.0f && f <= 46.0f) {
        for (int k = 0; k < 4; k++) {
            add_mark(e, SC_MK_DOT, true, false, dx - (float)k * 13.0f,
                     dy + (k ? 4.0f : 0.0f) * cosf(PI * pd), (float)(5 - k), 1.0f - (float)k * 0.25f, 0.0f, 0.0f);
        }
    }
    float sc = 1.0f + 0.18f * att;
    e->look_x = att * tx / 14.0f;
    e->look_y = att * ty / 14.0f;
    e->rot = 0.05f * att * tx / 10.0f;
    e->eyeL = eye_open(1.0f, 1.0f, att > 0.005f ? sc : 1.0f, 0.0f);
    e->eyeR = e->eyeL;
}

static void a_hum(float f, sc_expr_t *e)
{
    float env = e_inout(prog(f, 0.0f, 8.0f)) * (1.0f - e_inout(prog(f, 60.0f, 71.0f)));
    for (int i = 0; i < 3; i++) {
        float p = prog(f, 4.0f + 12.0f * (float)i, 40.0f + 12.0f * (float)i);
        if (p > 0.0f && p < 1.0f) {
            float sg = (i & 1) ? 1.0f : -1.0f;
            add_mark(e, SC_MK_NOTE, true, false,
                     160.0f + sg * lerpf(30.0f, 130.0f, p) + 8.0f * sinf(p * 9.0f),
                     lerpf(150.0f, 12.0f, p), 12.0f, 1.0f - prog(p, 0.7f, 1.0f), 0.0f, 0.0f);
        }
    }
    sc_eye_t eye = env > 0.3f ? (sc_eye_t){ SC_EYE_HAPPY, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f } : eye_open(1.0f, 1.0f, 1.0f, 0.0f);
    e->x = 14.0f * env * sinf(f * 0.26f);
    e->rot = 0.1f * env * sinf(f * 0.26f + 1.2f);
    e->eyeL = eye;
    e->eyeR = eye;
    set_mouth_mo(e, SC_MOUTH_O, env * (3.0f + 2.5f * sinf(f * 0.7f)) * 0.032f, 1.0f, 0.0f);
}

void sc_engine_eval(int id, float t_sec, sc_expr_t *out)
{
    if (!out) return;
    sc_expr_rest(out);
    if (id <= SC_ANIM_NONE || id >= SC_ANIM_CLOCK) return;
    if (!isfinite(t_sec)) return;
    int n = ANIM_N[id];
    float dur = (float)n / SC_FACE_FPS;
    bool loop = (id == SC_ANIM_SHAKING);
    if (loop) {
        if (t_sec < 0.0f) return;
        /* Reduce elapsed time before multiplying by FPS to prevent float precision loss / overflow. */
        t_sec = fmodf(t_sec, dur);
        if (t_sec < 0.0f) t_sec += dur;
    } else if (t_sec <= 0.0f || t_sec >= dur) {
        return;
    }
    float f = t_sec * SC_FACE_FPS;
    switch (id) {
    case SC_ANIM_SHAKING:     a_shake(f, out); break;
    case SC_ANIM_SURPRISED:   a_surprised(f, out); break;
    case SC_ANIM_WOBBLY:      a_wobbly(f, out); break;
    case SC_ANIM_DIZZY:       a_dizzy(f, out); break;
    case SC_ANIM_KNOCKED_OUT: a_knock(f, out); break;
    case SC_ANIM_LOOK:        a_look(f, out); break;
    case SC_ANIM_TILT:        a_tilt(f, out); break;
    case SC_ANIM_YAWN:        a_yawn(f, out); break;
    case SC_ANIM_BOUNCE:      a_bounce(f, out); break;
    case SC_ANIM_WINK:        a_wink(f, out); break;
    case SC_ANIM_SIGH:        a_sigh(f, out); break;
    case SC_ANIM_NOTICE:      a_notice(f, out); break;
    case SC_ANIM_HUM:         a_hum(f, out); break;
    default: break;
    }
}

void sc_engine_clock(float t_sec, const uint8_t digits[4], sc_expr_t *out)
{
    if (!out) return;
    sc_expr_rest(out);
    if (!isfinite(t_sec) || t_sec <= 0.0f || t_sec >= 3.0f) return;
    float k = 1.0f, roll = 0.0f;
    bool is_out = false;
    if (t_sec < 0.25f) {
        k = 1.0f - t_sec / 0.25f;
    } else if (t_sec < 0.5f) {
        k = 0.0f;
        roll = (t_sec - 0.25f) / 0.25f;
    } else if (t_sec < 2.5f) {
        k = 0.0f;
        roll = 1.0f;
    } else if (t_sec < 2.75f) {
        k = 0.0f;
        is_out = true;
        roll = (t_sec - 2.5f) / 0.25f;
    } else {
        k = clamp01((t_sec - 2.75f) / 0.25f);
        is_out = true;
        roll = 1.0f;
    }
    out->clock.on = true;
    out->clock.out = is_out;
    out->clock.k = k;
    out->clock.roll = roll;
    for (int i = 0; i < 4; i++) out->clock.digits[i] = digits ? (digits[i] % 10) : (uint8_t)(i + 1);
}

uint8_t sc_clock_rows(const sc_clock_t *ck)
{
    if (!ck || !ck->on || !isfinite(ck->roll)) return 0;
    float r = clampf(ck->roll, 0.0f, 1.0f);
    if (!ck->out) {
        if (r <= 0.0f) return 0;
        int n = (int)floorf(r * 5.0f) + 1;
        if (n < 0) n = 0;
        if (n > 5) n = 5;
        return (uint8_t)((1u << (unsigned)n) - 1u);
    }
    int n = (int)floorf(r * 5.0f);
    if (n < 0) n = 0;
    if (n > 5) n = 5;
    return (uint8_t)(0x1fu & ~((1u << (unsigned)n) - 1u));
}
