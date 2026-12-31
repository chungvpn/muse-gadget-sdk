/*
 * stackchan-faces — fast RGB565 software rasterizer & 4 face styles.
 * Styles: Plain, LED dot matrix (64x48), Kawaii minimal, Sci-fi visor (colour).
 * Pure C99, zero heap allocation, scanline polygon & LUT-based for 24 fps on ESP32-S3.
 */
#include "stackchan_face.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#if defined(ESP_PLATFORM) && !defined(SC_FACE_HOST_TEST)
#include "esp_attr.h"
#else
#ifndef EXT_RAM_BSS_ATTR
#define EXT_RAM_BSS_ATTR
#endif
#endif

#define PI  3.14159265358979323846f
#define TAU 6.28318530717958647692f

static inline float cl(float x, float a, float b)
{
    if (!isfinite(x)) return a;
    return x < a ? a : (x > b ? b : x);
}
static inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
static inline float smooth01(float t) { t = cl(t, 0.0f, 1.0f); return t * t * (3.0f - 2.0f * t); }
static inline float rndf(float i) { float s = sinf(i * 12.9898f) * 43758.5453f; return s - floorf(s); }

/* Clip a floating-point half-open range [floor(f0), ceil(f1)-1] against [lo, hi] BEFORE int cast. */
static inline bool clip_f_range(float f0, float f1, int lo, int hi, int *out0, int *out1)
{
    if (!isfinite(f0) || !isfinite(f1) || hi < lo) return false;
    float a = floorf(f0);
    float b = ceilf(f1) - 1.0f;
    float flo = (float)lo, fhi = (float)hi;
    if (b < flo || a > fhi) return false;
    if (a < flo) a = flo;
    if (b > fhi) b = fhi;
    int ia = (int)a, ib = (int)b;
    if (ia < lo) ia = lo;
    if (ib > hi) ib = hi;
    if (ib < ia) return false;
    *out0 = ia;
    *out1 = ib;
    return true;
}

/* Clip a floating-point inclusive range [floor(f0), ceil(f1)] against [lo, hi] BEFORE int cast. */
static inline bool clip_f_range_incl(float f0, float f1, int lo, int hi, int *out0, int *out1)
{
    if (!isfinite(f0) || !isfinite(f1) || hi < lo) return false;
    float a = floorf(f0);
    float b = ceilf(f1);
    float flo = (float)lo, fhi = (float)hi;
    if (b < flo || a > fhi) return false;
    if (a < flo) a = flo;
    if (b > fhi) b = fhi;
    int ia = (int)a, ib = (int)b;
    if (ia < lo) ia = lo;
    if (ib > hi) ib = hi;
    if (ib < ia) return false;
    *out0 = ia;
    *out1 = ib;
    return true;
}

/* ================= RGB565 helpers ================= */
typedef struct { uint8_t r, g, b; } rgb_t;

static inline uint16_t pack565(int r, int g, int b)
{
    if (r < 0) r = 0; else if (r > 255) r = 255;
    if (g < 0) g = 0; else if (g > 255) g = 255;
    if (b < 0) b = 0; else if (b > 255) b = 255;
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static inline uint16_t rgb_to_565(rgb_t c)
{
    return (uint16_t)(((c.r >> 3) << 11) | ((c.g >> 2) << 5) | (c.b >> 3));
}

static inline rgb_t rgb_lerp(rgb_t a, rgb_t b, float t)
{
    if (!isfinite(t) || t <= 0.0f) return a;
    if (t >= 1.0f) return b;
    int ti = (int)(t * 256.0f);
    rgb_t o = {
        (uint8_t)(a.r + (((int)b.r - (int)a.r) * ti >> 8)),
        (uint8_t)(a.g + (((int)b.g - (int)a.g) * ti >> 8)),
        (uint8_t)(a.b + (((int)b.b - (int)a.b) * ti >> 8)),
    };
    return o;
}

static inline uint16_t blend565(uint16_t dst, rgb_t s, int a)
{
    if (a <= 0) return dst;
    if (a >= 255) return rgb_to_565(s);
    int dr = ((dst >> 11) & 31) << 3;
    int dg = ((dst >> 5) & 63) << 2;
    int db = (dst & 31) << 3;
    int ia = 255 - a;
    int r = (s.r * a + dr * ia + 127) >> 8;
    int g = (s.g * a + dg * ia + 127) >> 8;
    int b = (s.b * a + db * ia + 127) >> 8;
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static inline uint16_t add565(uint16_t dst, rgb_t s, int a)
{
    if (a <= 0) return dst;
    int dr = ((dst >> 11) & 31) << 3;
    int dg = ((dst >> 5) & 63) << 2;
    int db = (dst & 31) << 3;
    int r = dr + ((s.r * a) >> 8); if (r > 255) r = 255;
    int g = dg + ((s.g * a) >> 8); if (g > 255) g = 255;
    int b = db + ((s.b * a) >> 8); if (b > 255) b = 255;
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

/* ================= 2D Rasterizer Context ================= */
#define GX_STACK_MAX 10
#define GX_MAX_VERTS 128

typedef struct {
    float a, b, tx;
    float c, d, ty;
} mat2d_t;

typedef struct {
    mat2d_t m;
    float alpha;
    int cx0, cy0, cx1, cy1;
    bool additive;
} gx_state_t;

typedef struct {
    uint16_t *fb;       /* non-NULL in RGB565 mode */
    uint8_t *cov;       /* non-NULL in 8-bit coverage mode (LED) */
    int W, H;
    gx_state_t st;
    gx_state_t stack[GX_STACK_MAX];
    int sp;
} gx_t;

static void gx_init_fb(gx_t *g, uint16_t *fb, int W, int H)
{
    memset(g, 0, sizeof(*g));
    g->fb = fb;
    g->W = W;
    g->H = H;
    g->st.m = (mat2d_t){ 1, 0, 0, 0, 1, 0 };
    g->st.alpha = 1.0f;
    g->st.cx0 = 0; g->st.cy0 = 0; g->st.cx1 = W - 1; g->st.cy1 = H - 1;
}

static void gx_init_cov(gx_t *g, uint8_t *cov, int W, int H)
{
    memset(g, 0, sizeof(*g));
    g->cov = cov;
    g->W = W;
    g->H = H;
    g->st.m = (mat2d_t){ 1, 0, 0, 0, 1, 0 };
    g->st.alpha = 1.0f;
    g->st.cx0 = 0; g->st.cy0 = 0; g->st.cx1 = W - 1; g->st.cy1 = H - 1;
}

static inline void gx_push(gx_t *g)
{
    if (g->sp < GX_STACK_MAX) g->stack[g->sp++] = g->st;
}

static inline void gx_pop(gx_t *g)
{
    if (g->sp > 0) g->st = g->stack[--g->sp];
}

static inline void gx_translate(gx_t *g, float x, float y)
{
    mat2d_t *m = &g->st.m;
    m->tx += m->a * x + m->b * y;
    m->ty += m->c * x + m->d * y;
}

static inline void gx_scale(gx_t *g, float sx, float sy)
{
    mat2d_t *m = &g->st.m;
    m->a *= sx; m->c *= sx;
    m->b *= sy; m->d *= sy;
}

static inline void gx_rotate(gx_t *g, float r)
{
    if (fabsf(r) < 1e-6f) return;
    float cs = cosf(r), sn = sinf(r);
    mat2d_t *m = &g->st.m;
    float a = m->a * cs + m->b * sn;
    float b = -m->a * sn + m->b * cs;
    float c = m->c * cs + m->d * sn;
    float d = -m->c * sn + m->d * cs;
    m->a = a; m->b = b; m->c = c; m->d = d;
}

static inline void gx_xf(const gx_t *g, float x, float y, float *ox, float *oy)
{
    const mat2d_t *m = &g->st.m;
    *ox = m->a * x + m->b * y + m->tx;
    *oy = m->c * x + m->d * y + m->ty;
}

static inline void gx_clip_local_rect(gx_t *g, float x0, float y0, float x1, float y1)
{
    float px[4], py[4];
    gx_xf(g, x0, y0, &px[0], &py[0]);
    gx_xf(g, x1, y0, &px[1], &py[1]);
    gx_xf(g, x1, y1, &px[2], &py[2]);
    gx_xf(g, x0, y1, &px[3], &py[3]);
    float mnx = px[0], mxx = px[0], mny = py[0], mxy = py[0];
    for (int i = 0; i < 4; i++) {
        if (!isfinite(px[i]) || !isfinite(py[i])) {
            g->st.cx1 = g->st.cx0 - 1;
            g->st.cy1 = g->st.cy0 - 1;
            return;
        }
        if (px[i] < mnx) mnx = px[i];
        if (px[i] > mxx) mxx = px[i];
        if (py[i] < mny) mny = py[i];
        if (py[i] > mxy) mxy = py[i];
    }
    int ix0, ix1, iy0, iy1;
    if (!clip_f_range(mnx, mxx, g->st.cx0, g->st.cx1, &ix0, &ix1) ||
        !clip_f_range(mny, mxy, g->st.cy0, g->st.cy1, &iy0, &iy1)) {
        g->st.cx1 = g->st.cx0 - 1;
        g->st.cy1 = g->st.cy0 - 1;
        return;
    }
    g->st.cx0 = ix0;
    g->st.cy0 = iy0;
    g->st.cx1 = ix1;
    g->st.cy1 = iy1;
}

static inline void gx_put_span(gx_t *g, int y, float xl, float xr, rgb_t col, int a255)
{
    if (!isfinite(xl) || !isfinite(xr) || xr <= xl || a255 <= 0) return;
    if (y < g->st.cy0 || y > g->st.cy1) return;
    float c0 = (float)g->st.cx0, c1 = (float)(g->st.cx1 + 1);
    if (xl < c0) xl = c0;
    if (xr > c1) xr = c1;
    if (xr <= xl) return;

    int ix0 = (int)floorf(xl);
    int ix1 = (int)ceilf(xr) - 1;
    if (ix0 < g->st.cx0) ix0 = g->st.cx0;
    if (ix1 > g->st.cx1) ix1 = g->st.cx1;
    if (ix1 < ix0) return;

    if (g->cov) {
        uint8_t *row = g->cov + y * g->W;
        int lum = (col.r * 77 + col.g * 150 + col.b * 29) >> 8;
        int val = (lum * a255 + 127) / 255;
        for (int x = ix0; x <= ix1; x++) {
            float lo = xl > (float)x ? xl : (float)x;
            float hi = xr < (float)(x + 1) ? xr : (float)(x + 1);
            int ca = (int)((hi - lo) * 255.0f + 0.5f);
            if (col.r == 0 && col.g == 0 && col.b == 0) {
                /* Black cutout in LED coverage buffer */
                int ka = (ca * a255 + 127) / 255;
                row[x] = (uint8_t)((row[x] * (255 - ka)) / 255);
            } else {
                int v = (val * ca + 127) / 255;
                if (g->st.additive) {
                    int s = row[x] + v;
                    row[x] = (uint8_t)(s > 255 ? 255 : s);
                } else {
                    int ka = (ca * a255 + 127) / 255;
                    row[x] = (uint8_t)((lum * ka + row[x] * (255 - ka) + 127) / 255);
                }
            }
        }
        return;
    }

    uint16_t *row = g->fb + y * g->W;
    if (ix0 == ix1) {
        int ca = (int)((xr - xl) * (float)a255 + 0.5f);
        row[ix0] = g->st.additive ? add565(row[ix0], col, ca) : blend565(row[ix0], col, ca);
        return;
    }
    int aL = (int)(((float)(ix0 + 1) - xl) * (float)a255 + 0.5f);
    int aR = (int)((xr - (float)ix1) * (float)a255 + 0.5f);
    if (g->st.additive) {
        row[ix0] = add565(row[ix0], col, aL);
        for (int x = ix0 + 1; x < ix1; x++) row[x] = add565(row[x], col, a255);
        row[ix1] = add565(row[ix1], col, aR);
    } else if (a255 >= 255) {
        uint16_t c565 = rgb_to_565(col);
        row[ix0] = blend565(row[ix0], col, aL);
        for (int x = ix0 + 1; x < ix1; x++) row[x] = c565;
        row[ix1] = blend565(row[ix1], col, aR);
    } else {
        row[ix0] = blend565(row[ix0], col, aL);
        for (int x = ix0 + 1; x < ix1; x++) row[x] = blend565(row[x], col, a255);
        row[ix1] = blend565(row[ix1], col, aR);
    }
}

/* Scanline polygon filler with optional vertical linear gradient in local Y. */
static void gx_poly_grad(gx_t *g, const float *vx, const float *vy, int n,
                         rgb_t c0, rgb_t c1, bool grad, float gy0, float gy1)
{
    if (n < 3 || g->st.alpha <= 0.004f) return;
    if (n > GX_MAX_VERTS) n = GX_MAX_VERTS;
    float sx[GX_MAX_VERTS], sy[GX_MAX_VERTS];
    float miny = 1e9f, maxy = -1e9f;
    for (int i = 0; i < n; i++) {
        gx_xf(g, vx[i], vy[i], &sx[i], &sy[i]);
        if (!isfinite(sx[i]) || !isfinite(sy[i])) return;
        if (sy[i] < miny) miny = sy[i];
        if (sy[i] > maxy) maxy = sy[i];
    }
    int y0, y1;
    if (!clip_f_range(miny, maxy, g->st.cy0, g->st.cy1, &y0, &y1)) return;

    float sgy0 = 0.0f, sgy1 = 1.0f;
    if (grad) {
        float dmy;
        gx_xf(g, 0.0f, gy0, &dmy, &sgy0);
        gx_xf(g, 0.0f, gy1, &dmy, &sgy1);
        if (fabsf(sgy1 - sgy0) < 1e-3f) grad = false;
    }

    int a255 = (int)(cl(g->st.alpha, 0.0f, 1.0f) * 255.0f + 0.5f);
    float xs[48];
    for (int y = y0; y <= y1; y++) {
        float yc = (float)y + 0.5f;
        int nx = 0;
        for (int i = 0, j = n - 1; i < n; j = i++) {
            float yi = sy[i], yj = sy[j];
            if ((yi <= yc && yj > yc) || (yj <= yc && yi > yc)) {
                float xi = sx[i] + (yc - yi) * (sx[j] - sx[i]) / (yj - yi);
                if (nx < 48) xs[nx++] = xi;
            }
        }
        if (nx < 2) continue;
        /* Insertion sort */
        for (int i = 1; i < nx; i++) {
            float k = xs[i];
            int j = i - 1;
            while (j >= 0 && xs[j] > k) { xs[j + 1] = xs[j]; j--; }
            xs[j + 1] = k;
        }
        rgb_t col = grad ? rgb_lerp(c0, c1, (yc - sgy0) / (sgy1 - sgy0)) : c0;
        for (int i = 0; i + 1 < nx; i += 2) {
            gx_put_span(g, y, xs[i], xs[i + 1], col, a255);
        }
    }
}

static inline void gx_poly(gx_t *g, const float *vx, const float *vy, int n, rgb_t col)
{
    gx_poly_grad(g, vx, vy, n, col, col, false, 0.0f, 1.0f);
}

static void gx_rect(gx_t *g, float x, float y, float w, float h, rgb_t c0, rgb_t c1, bool grad)
{
    float vx[4] = { x, x + w, x + w, x };
    float vy[4] = { y, y, y + h, y + h };
    gx_poly_grad(g, vx, vy, 4, c0, c1, grad, y, y + h);
}

static void gx_ellipse_grad(gx_t *g, float cx, float cy, float rx, float ry, float rot,
                            rgb_t c0, rgb_t c1, bool grad)
{
    if (rx <= 0.1f || ry <= 0.1f) return;
    /* Fast axis-aligned scanline ellipse when transform has no rotation/shear and rot==0 */
    const mat2d_t *m = &g->st.m;
    if (fabsf(rot) < 1e-4f && fabsf(m->b) < 1e-4f && fabsf(m->c) < 1e-4f) {
        float scx = m->a * cx + m->tx;
        float scy = m->d * cy + m->ty;
        float srx = fabsf(m->a * rx);
        float sry = fabsf(m->d * ry);
        if (!isfinite(scx) || !isfinite(scy) || !isfinite(srx) || !isfinite(sry)) return;
        if (srx < 0.15f || sry < 0.15f) return;
        int y0, y1;
        if (!clip_f_range(scy - sry, scy + sry, g->st.cy0, g->st.cy1, &y0, &y1)) return;
        int a255 = (int)(cl(g->st.alpha, 0.0f, 1.0f) * 255.0f + 0.5f);
        float inv_ry = 1.0f / sry;
        for (int y = y0; y <= y1; y++) {
            float dy = ((float)y + 0.5f - scy) * inv_ry;
            float q = 1.0f - dy * dy;
            if (q <= 0.0f) continue;
            float hw = srx * sqrtf(q);
            rgb_t col = grad ? rgb_lerp(c0, c1, 0.5f + 0.5f * dy) : c0;
            gx_put_span(g, y, scx - hw, scx + hw, col, a255);
        }
        return;
    }
    int segs = (rx + ry > 24.0f) ? 28 : 18;
    float vx[32], vy[32];
    float cs = cosf(rot), sn = sinf(rot);
    for (int i = 0; i < segs; i++) {
        float a = TAU * (float)i / (float)segs;
        float ex = cosf(a) * rx, ey = sinf(a) * ry;
        vx[i] = cx + ex * cs - ey * sn;
        vy[i] = cy + ex * sn + ey * cs;
    }
    gx_poly_grad(g, vx, vy, segs, c0, c1, grad, cy - ry, cy + ry);
}

static inline void gx_ell(gx_t *g, float cx, float cy, float rx, float ry, rgb_t col)
{
    gx_ellipse_grad(g, cx, cy, rx, ry, 0.0f, col, col, false);
}

static inline void gx_circle(gx_t *g, float cx, float cy, float r, rgb_t col)
{
    gx_ellipse_grad(g, cx, cy, r, r, 0.0f, col, col, false);
}

static void gx_rrect_grad(gx_t *g, float x, float y, float w, float h, float rad,
                          rgb_t c0, rgb_t c1, bool grad)
{
    if (w <= 0.2f || h <= 0.2f) return;
    float r = rad;
    if (r > w * 0.5f) r = w * 0.5f;
    if (r > h * 0.5f) r = h * 0.5f;
    if (r < 0.5f) { gx_rect(g, x, y, w, h, c0, c1, grad); return; }

    /* Fast axis-aligned scanline rrect */
    const mat2d_t *m = &g->st.m;
    if (fabsf(m->b) < 1e-4f && fabsf(m->c) < 1e-4f) {
        float sx0 = m->a * x + m->tx, sx1 = m->a * (x + w) + m->tx;
        float sy0 = m->d * y + m->ty, sy1 = m->d * (y + h) + m->ty;
        if (sx0 > sx1) { float t = sx0; sx0 = sx1; sx1 = t; }
        if (sy0 > sy1) { float t = sy0; sy0 = sy1; sy1 = t; }
        float srx = fabsf(m->a * r), sry = fabsf(m->d * r);
        int y0, y1;
        if (!isfinite(sx0) || !isfinite(sx1) || !isfinite(srx) || !isfinite(sry)) return;
        if (!clip_f_range(sy0, sy1, g->st.cy0, g->st.cy1, &y0, &y1)) return;
        int a255 = (int)(cl(g->st.alpha, 0.0f, 1.0f) * 255.0f + 0.5f);
        float invh = (sy1 - sy0) > 1e-3f ? 1.0f / (sy1 - sy0) : 0.0f;
        for (int row = y0; row <= y1; row++) {
            float yc = (float)row + 0.5f;
            float inset = 0.0f;
            if (yc < sy0 + sry && sry > 0.1f) {
                float dy = (sy0 + sry - yc) / sry;
                inset = srx * (1.0f - sqrtf(cl(1.0f - dy * dy, 0.0f, 1.0f)));
            } else if (yc > sy1 - sry && sry > 0.1f) {
                float dy = (yc - (sy1 - sry)) / sry;
                inset = srx * (1.0f - sqrtf(cl(1.0f - dy * dy, 0.0f, 1.0f)));
            }
            rgb_t col = grad ? rgb_lerp(c0, c1, (yc - sy0) * invh) : c0;
            gx_put_span(g, row, sx0 + inset, sx1 - inset, col, a255);
        }
        return;
    }

    float vx[28], vy[28];
    int n = 0;
    const int k = 5;
    float cx[4] = { x + w - r, x + w - r, x + r, x + r };
    float cy[4] = { y + r,     y + h - r, y + h - r, y + r };
    float a0[4] = { -PI * 0.5f, 0.0f, PI * 0.5f, PI };
    for (int c = 0; c < 4; c++) {
        for (int i = 0; i <= k; i++) {
            float a = a0[c] + (PI * 0.5f) * (float)i / (float)k;
            vx[n] = cx[c] + cosf(a) * r;
            vy[n] = cy[c] + sinf(a) * r;
            n++;
        }
    }
    gx_poly_grad(g, vx, vy, n, c0, c1, grad, y, y + h);
}

/* Tapered thick line segment with round caps. */
static void gx_taper(gx_t *g, float x1, float y1, float x2, float y2, float w1, float w2, rgb_t col)
{
    float dx = x2 - x1, dy = y2 - y1, d = hypotf(dx, dy);
    if (d < 1e-4f) { gx_circle(g, x1, y1, w1 * 0.5f, col); return; }
    float nx = -dy / d, ny = dx / d;
    float h1 = w1 * 0.5f, h2 = w2 * 0.5f;
    float vx[4] = { x1 + nx * h1, x2 + nx * h2, x2 - nx * h2, x1 - nx * h1 };
    float vy[4] = { y1 + ny * h1, y2 + ny * h2, y2 - ny * h2, y1 - ny * h1 };
    gx_poly(g, vx, vy, 4, col);
    gx_circle(g, x1, y1, h1, col);
    gx_circle(g, x2, y2, h2, col);
}

/* Filled ribbon along polyline (px, py) with per-point widths w[i] (or uniform uw if w == NULL). */
static void gx_ribbon(gx_t *g, const float *px, const float *py, const float *w, float uw, int n, bool caps, rgb_t col)
{
    if (n < 2) return;
    if (n * 2 > GX_MAX_VERTS) {
        /* Split into segments if very long */
        for (int i = 0; i + 1 < n; i++) {
            float w1 = w ? w[i] : uw, w2 = w ? w[i + 1] : uw;
            gx_taper(g, px[i], py[i], px[i + 1], py[i + 1], w1, w2, col);
        }
        return;
    }
    float vx[GX_MAX_VERTS], vy[GX_MAX_VERTS];
    for (int i = 0; i < n; i++) {
        int ia = i > 0 ? i - 1 : 0;
        int ib = i + 1 < n ? i + 1 : n - 1;
        float dx = px[ib] - px[ia], dy = py[ib] - py[ia];
        float d = hypotf(dx, dy);
        if (d < 1e-5f) d = 1.0f;
        float nx = -dy / d, ny = dx / d;
        float h = (w ? w[i] : uw) * 0.5f;
        vx[i] = px[i] + nx * h;
        vy[i] = py[i] + ny * h;
        vx[2 * n - 1 - i] = px[i] - nx * h;
        vy[2 * n - 1 - i] = py[i] - ny * h;
    }
    gx_poly(g, vx, vy, 2 * n, col);
    if (caps) {
        gx_circle(g, px[0], py[0], (w ? w[0] : uw) * 0.5f, col);
        gx_circle(g, px[n - 1], py[n - 1], (w ? w[n - 1] : uw) * 0.5f, col);
    }
}

/* Stroke polyline with clean round joins (segments + circles at vertices for sharp bends). */
static void gx_stroke_poly(gx_t *g, const float *px, const float *py, int n, float width, rgb_t col, bool closed)
{
    if (n < 2) return;
    int m = closed ? n : n - 1;
    for (int i = 0; i < m; i++) {
        int j = (i + 1) % n;
        gx_taper(g, px[i], py[i], px[j], py[j], width, width, col);
    }
}

/* Quadratic bezier sampler into (ox, oy), returns vertex count. */
static int sample_quad(float x0, float y0, float x1, float y1, float x2, float y2, int steps, float *ox, float *oy, int pos)
{
    for (int i = 0; i <= steps; i++) {
        float t = (float)i / (float)steps, it = 1.0f - t;
        ox[pos] = it * it * x0 + 2.0f * it * t * x1 + t * t * x2;
        oy[pos] = it * it * y0 + 2.0f * it * t * y1 + t * t * y2;
        pos++;
    }
    return pos;
}

/* Cubic bezier sampler (skips i=0 if skip0). */
static int sample_cubic(float x0, float y0, float x1, float y1, float x2, float y2, float x3, float y3,
                        int steps, float *ox, float *oy, int pos, bool skip0)
{
    for (int i = skip0 ? 1 : 0; i <= steps; i++) {
        float t = (float)i / (float)steps, it = 1.0f - t;
        float it2 = it * it, t2 = t * t;
        ox[pos] = it2 * it * x0 + 3.0f * it2 * t * x1 + 3.0f * it * t2 * x2 + t2 * t * x3;
        oy[pos] = it2 * it * y0 + 3.0f * it2 * t * y1 + 3.0f * it * t2 * y2 + t2 * t * y3;
        pos++;
    }
    return pos;
}

static void gx_star4(gx_t *g, float x, float y, float r, float rot, float pin, rgb_t col)
{
    if (r <= 0.3f) return;
    gx_push(g);
    gx_translate(g, x, y);
    gx_rotate(g, rot);
    float vx[32], vy[32];
    int n = 0;
    float cr = r * pin;
    for (int i = 0; i < 4; i++) {
        float a0 = (float)i * PI * 0.5f;
        float am = ((float)i + 0.5f) * PI * 0.5f;
        float a1 = ((float)i + 1.0f) * PI * 0.5f;
        float x0 = cosf(a0) * r, y0 = sinf(a0) * r;
        float xm = cosf(am) * cr, ym = sinf(am) * cr;
        float x1 = cosf(a1) * r, y1 = sinf(a1) * r;
        for (int s = 0; s < 4; s++) {
            float t = (float)s / 4.0f, it = 1.0f - t;
            vx[n] = it * it * x0 + 2.0f * it * t * xm + t * t * x1;
            vy[n] = it * it * y0 + 2.0f * it * t * ym + t * t * y1;
            n++;
        }
    }
    gx_poly(g, vx, vy, n, col);
    gx_pop(g);
}

static void gx_star5(gx_t *g, float x, float y, float R, float inner_ratio, float rot, rgb_t c0, rgb_t c1, bool grad)
{
    if (R <= 0.3f) return;
    float vx[10], vy[10];
    for (int i = 0; i < 10; i++) {
        float a = rot - PI * 0.5f + (float)i * PI / 5.0f;
        float rr = (i & 1) ? R * inner_ratio : R;
        vx[i] = x + cosf(a) * rr;
        vy[i] = y + sinf(a) * rr;
    }
    gx_poly_grad(g, vx, vy, 10, c0, c1, grad, y - R, y + R);
}

static void gx_teardrop(gx_t *g, float x, float y, float r, rgb_t c0, rgb_t c1, bool grad)
{
    if (r <= 0.3f) return;
    float rho = r * 0.62f, cy = y + r * 0.25f;
    float vx[32], vy[32];
    int n = 0;
    n = sample_cubic(x, y - r * 1.15f, x - rho * 0.15f, y - r * 0.6f, x - rho, y - r * 0.05f, x - rho, cy, 5, vx, vy, n, false);
    for (int i = 1; i < 8; i++) {
        float a = PI - PI * (float)i / 8.0f;
        vx[n] = x + cosf(a) * rho;
        vy[n] = cy + sinf(a) * rho;
        n++;
    }
    n = sample_cubic(x + rho, cy, x + rho, y - r * 0.05f, x + rho * 0.15f, y - r * 0.6f, x, y - r * 1.15f, 5, vx, vy, n, false);
    gx_poly_grad(g, vx, vy, n, c0, c1, grad, y - r * 1.15f, cy + rho);
}

/* Fast radial soft blob (zero sqrtf, 64-entry LUT on squared radius). */
static uint8_t s_rad_lut[65];
static bool s_rad_lut_ok;

static void ensure_rad_lut(void)
{
    if (s_rad_lut_ok) return;
    for (int i = 0; i <= 64; i++) {
        float r = sqrtf((float)i / 64.0f);
        float v = (1.0f - r);
        v = v * v * (1.25f - 0.25f * r);
        if (v < 0.0f) v = 0.0f;
        if (v > 1.0f) v = 1.0f;
        s_rad_lut[i] = (uint8_t)(v * 255.0f + 0.5f);
    }
    s_rad_lut_ok = true;
}

static void gx_radial_blob(gx_t *g, float cx, float cy, float rx, float ry, rgb_t col, float alpha, bool additive)
{
    if (rx <= 0.5f || ry <= 0.5f || alpha <= 0.005f || !g->fb) return;
    ensure_rad_lut();
    float scx, scy;
    gx_xf(g, cx, cy, &scx, &scy);
    const mat2d_t *m = &g->st.m;
    float sx = hypotf(m->a, m->c) * rx;
    float sy = hypotf(m->b, m->d) * ry;
    if (!isfinite(scx) || !isfinite(scy) || !isfinite(sx) || !isfinite(sy)) return;
    if (sx < 1.0f || sy < 1.0f) return;
    int x0, x1, y0, y1;
    if (!clip_f_range_incl(scx - sx, scx + sx, g->st.cx0, g->st.cx1, &x0, &x1) ||
        !clip_f_range_incl(scy - sy, scy + sy, g->st.cy0, g->st.cy1, &y0, &y1)) return;

    int a_base = (int)(cl(alpha * g->st.alpha, 0.0f, 1.0f) * 255.0f + 0.5f);
    if (a_base <= 0) return;
    float invx = 1.0f / sx, invy = 1.0f / sy;
    for (int y = y0; y <= y1; y++) {
        float dy = ((float)y + 0.5f - scy) * invy;
        float dy2 = dy * dy;
        if (dy2 >= 1.0f) continue;
        float dx_max = sx * sqrtf(1.0f - dy2);
        int rx0, rx1;
        if (!clip_f_range_incl(scx - dx_max, scx + dx_max, x0, x1, &rx0, &rx1)) continue;
        uint16_t *row = g->fb + y * g->W;
        for (int x = rx0; x <= rx1; x++) {
            float dx = ((float)x + 0.5f - scx) * invx;
            float r2 = dx * dx + dy2;
            if (!isfinite(r2) || r2 >= 1.0f || r2 < 0.0f) continue;
            int idx = (int)(r2 * 64.0f);
            if (idx < 0) idx = 0;
            if (idx > 63) idx = 63;
            int a = (s_rad_lut[idx] * a_base) >> 8;
            if (a > 0) row[x] = additive ? add565(row[x], col, a) : blend565(row[x], col, a);
        }
    }
}

/* Helper: apply 320x240 -> W x H viewport transform (1:1 at 320x240, centered aspect-preserving when square). */
static void gx_set_viewport(gx_t *g, int W, int H)
{
    if (W == 320 && H == 240) return;
    float sx = (float)W / 320.0f, sy = (float)H / 240.0f;
    float sc = sx < sy ? sx : sy;
    float ox = ((float)W - 320.0f * sc) * 0.5f;
    float oy = ((float)H - 240.0f * sc) * 0.5f;
    gx_translate(g, ox, oy);
    gx_scale(g, sc, sc);
}

/* Helper: draw clock digits using custom cell callback or simple rects. */
typedef void (*clock_cell_fn)(gx_t *g, float x, float y, float w, float h, int col, int row, int di);

static void draw_clock_digits_ex(gx_t *g, const sc_clock_t *ck, rgb_t col, clock_cell_fn cell)
{
    uint8_t rows = sc_clock_rows(ck);
    if (!rows) return;
    for (int fr = 0; fr < 5; fr++) {
        if (!((rows >> fr) & 1)) continue;
        float y = 60.0f + (float)fr * 12.0f;
        for (int d = 0; d < 4; d++) {
            uint8_t bits = SC_CK_FONT[ck->digits[d] % 10][fr];
            if (cell) {
                for (int i = 0; i < 3; i++) {
                    if (bits & (4 >> i)) cell(g, (float)SC_CK_X[d] + (float)i * 12.0f, y, 12.0f, 12.0f, i, fr, d);
                }
            } else {
                int c0 = -1;
                for (int i = 0; i <= 3; i++) {
                    bool on = (i < 3) && (bits & (4 >> i));
                    if (on && c0 < 0) c0 = i;
                    if (!on && c0 >= 0) {
                        gx_rect(g, (float)SC_CK_X[d] + (float)c0 * 12.0f, y, (float)(i - c0) * 12.0f, 12.0f, col, col, false);
                        c0 = -1;
                    }
                }
            }
        }
        if (fr == 1 || fr == 3) {
            if (cell) cell(g, 156.0f, y, 8.0f, 12.0f, -1, fr, -1);
            else gx_rect(g, 156.0f, y, 8.0f, 12.0f, col, col, false);
        }
    }
}

/* ============================================================================
 * STYLE 0: PLAIN (classic round eyes & bar mouth)
 * ============================================================================ */
static const rgb_t C_WHITE = { 255, 255, 255 };
static const rgb_t C_BLACK = { 0, 0, 0 };

static void plain_crescent(gx_t *g, float cx, float cy, float hw, float ho, float th, rgb_t col)
{
    float vx[24], vy[24];
    int n = 0;
    for (int i = 0; i <= 10; i++) {
        float t = (float)i / 10.0f, it = 1.0f - t;
        vx[n] = it * it * (cx - hw) + 2.0f * it * t * cx + t * t * (cx + hw);
        vy[n] = it * it * cy + 2.0f * it * t * (cy - 2.0f * ho) + t * t * cy;
        n++;
    }
    for (int i = 1; i < 10; i++) {
        float t = (float)i / 10.0f, it = 1.0f - t;
        vx[n] = it * it * (cx + hw) + 2.0f * it * t * cx + t * t * (cx - hw);
        vy[n] = it * it * cy + 2.0f * it * t * (cy - 2.0f * (ho - th)) + t * t * cy;
        n++;
    }
    gx_poly(g, vx, vy, n, col);
    gx_circle(g, cx - hw, cy, th * 0.14f, col);
    gx_circle(g, cx + hw, cy, th * 0.14f, col);
}

static void plain_eye(gx_t *g, float X, float Y, int side, const sc_eye_t *e, float ks)
{
    float r = 20.0f * ks * e->sc;
    if (r < 0.8f) return;
    Y += e->dy;
    float op = cl(e->open, 0.0f, 1.2f);
    switch (e->k) {
    case SC_EYE_HAPPY:
        plain_crescent(g, X, Y + r * 0.55f, r * 1.02f, r * 0.95f, r * 0.52f, C_WHITE);
        break;
    case SC_EYE_WINK:
        plain_crescent(g, X, Y + r * 0.35f, r * 0.98f, r * 0.55f, r * 0.40f, C_WHITE);
        break;
    case SC_EYE_SHUT: {
        float sg = side < 0 ? 1.0f : -1.0f, vx = X + sg * r * 0.75f;
        gx_taper(g, X - sg * r * 0.85f, Y - r * 0.8f, vx, Y, r * 0.28f, r * 0.42f, C_WHITE);
        gx_taper(g, X - sg * r * 0.85f, Y + r * 0.8f, vx, Y, r * 0.28f, r * 0.42f, C_WHITE);
        break;
    }
    case SC_EYE_X:
        gx_taper(g, X - r * 0.8f, Y - r * 0.8f, X + r * 0.8f, Y + r * 0.8f, r * 0.36f, r * 0.36f, C_WHITE);
        gx_taper(g, X + r * 0.8f, Y - r * 0.8f, X - r * 0.8f, Y + r * 0.8f, r * 0.36f, r * 0.36f, C_WHITE);
        break;
    case SC_EYE_SWIRL: {
        float px[34], py[34], ws[34];
        const int N = 32;
        for (int i = 0; i <= N; i++) {
            float t = (float)i / (float)N;
            float an = t * PI * 5.0f + e->spin, rr = r * 1.2f * t;
            px[i] = X + rr * cosf(an);
            py[i] = Y + rr * sinf(an);
            ws[i] = fmaxf(1.6f, r * (0.10f + 0.12f * t));
        }
        gx_ribbon(g, px, py, ws, 0, N + 1, true, C_WHITE);
        break;
    }
    case SC_EYE_SHOCK: {
        float rs = r * 1.1f;
        gx_ell(g, X, Y, rs * e->w, rs * cl(op, 0.2f, 1.1f), C_WHITE);
        gx_circle(g, X, Y, r * 0.2f, C_BLACK);
        break;
    }
    case SC_EYE_SLEEPY:
        if (op < 0.08f) {
            gx_ell(g, X, Y, r, fminf(2.4f, r * 0.5f), C_WHITE);
        } else {
            float lid = Y - r + 2.0f * r * (1.0f - cl(op, 0.0f, 1.0f));
            gx_push(g);
            gx_clip_local_rect(g, X - r - 2.0f, lid, X + r + 2.0f, Y + r + 2.0f);
            gx_circle(g, X, Y, r, C_WHITE);
            gx_pop(g);
        }
        break;
    case SC_EYE_SPARKLE:
        gx_circle(g, X, Y, r * 0.8f, C_WHITE);
        gx_star4(g, X, Y, r * 1.55f, 0.0f, 0.14f, C_WHITE);
        gx_star4(g, X, Y, r * 0.46f, 0.0f, 0.20f, C_BLACK);
        break;
    case SC_EYE_TEAR: {
        float wob = sinf(e->spin) * 0.03f;
        gx_ell(g, X, Y, r * 1.04f, r * (0.93f + wob), C_WHITE);
        float px[10], py[10];
        float wy = Y + r * 0.34f;
        for (int i = 0; i < 10; i++) {
            float u = (float)i / 9.0f;
            px[i] = X - r * 0.85f + u * r * 1.7f;
            py[i] = wy + sinf(u * 9.0f + e->spin * 2.0f) * r * 0.07f;
        }
        gx_ribbon(g, px, py, NULL, r * 0.13f, 10, false, C_BLACK);
        gx_teardrop(g, X + (float)side * r * 0.62f, Y + r * 1.32f, r * 0.3f, C_WHITE, C_WHITE, false);
        break;
    }
    default: /* open */
        gx_ell(g, X, Y, r * e->w, fmaxf(r * cl(op, 0.0f, 1.1f), fminf(2.4f, r * 0.5f)), C_WHITE);
        break;
    }
}

static void plain_eyes(gx_t *g, const sc_expr_t *E)
{
    float p = E->persp, lx = E->look_x * 14.0f, ly = E->look_y * 14.0f;
    float kk = E->clock.on ? E->clock.k : 1.0f;
    plain_eye(g, 100.0f + lx, 91.0f - p * 6.0f + ly, -1, &E->eyeL, (1.0f - 0.28f * p) * kk);
    plain_eye(g, 220.0f + lx, 91.0f + p * 6.0f + ly,  1, &E->eyeR, (1.0f + 0.28f * p) * kk);
}

static void plain_mouth(gx_t *g, const sc_mouth_t *m)
{
    float w = cl(m->w, 0.3f, 1.8f), hw = 64.0f * w, my = 158.0f, cx = 160.0f;
    float op = m->has_open ? cl(m->open, 0.0f, 1.3f)
               : (m->k == SC_MOUTH_O ? 0.6f : (m->k == SC_MOUTH_GRIN || m->k == SC_MOUTH_YAWN || m->k == SC_MOUTH_SHOUT) ? 0.8f : 1.0f);
    float I = cl(op, 0.0f, 1.2f);
    const int N = 22;
    float px[24], py[24], ws[24];
    switch (m->k) {
    case SC_MOUTH_SMILE:
    case SC_MOUTH_FROWN: {
        float cv = (m->k == SC_MOUTH_SMILE ? 13.0f : -11.0f) * I;
        for (int i = 0; i <= N; i++) {
            float u = (float)i / (float)N, b = 1.0f - (2.0f * u - 1.0f) * (2.0f * u - 1.0f);
            px[i] = cx - hw + 2.0f * hw * u;
            py[i] = my + cv * b - cv * 0.4f;
            ws[i] = lerpf(5.0f, 2.0f + 3.6f * powf(fmaxf(0.0f, sinf(PI * u)), 0.6f), cl(I, 0.0f, 1.0f));
        }
        gx_ribbon(g, px, py, ws, 0, N + 1, true, C_WHITE);
        break;
    }
    case SC_MOUTH_WAVE: {
        float am = 9.0f * I;
        for (int i = 0; i <= N; i++) {
            float u = (float)i / (float)N;
            px[i] = cx - hw + 2.0f * hw * u;
            py[i] = my + am * sinf(u * 9.0f + m->ph) * sinf(PI * u);
        }
        gx_ribbon(g, px, py, NULL, 5.0f, N + 1, true, C_WHITE);
        break;
    }
    case SC_MOUTH_CAT: {
        float h2 = hw * lerpf(1.0f, 0.5f, cl(I, 0.0f, 1.0f));
        float uw = lerpf(5.0f, 4.2f, cl(I, 0.0f, 1.0f));
        for (int i = 0; i <= N; i++) {
            float u = (float)i / (float)N;
            px[i] = cx - h2 + 2.0f * h2 * u;
            py[i] = my + 7.0f * I * fabsf(sinf(TAU * u)) - 3.5f * I;
        }
        gx_ribbon(g, px, py, NULL, uw, N + 1, true, C_WHITE);
        break;
    }
    case SC_MOUTH_FLAT: {
        float h3 = hw * lerpf(1.0f, 0.62f, cl(I, 0.0f, 1.0f));
        float uw = lerpf(5.0f, 4.4f, cl(I, 0.0f, 1.0f));
        gx_rrect_grad(g, cx - h3, my - uw * 0.5f, 2.0f * h3, uw, uw * 0.5f, C_WHITE, C_WHITE, false);
        break;
    }
    case SC_MOUTH_O: {
        float ro = 2.5f + op * 17.0f, mo = smooth01(op / 0.14f);
        float rx = lerpf(hw, ro * 0.82f, mo), ry = lerpf(2.5f, ro, mo);
        gx_rrect_grad(g, cx - rx, my - ry, 2.0f * rx, 2.0f * ry, fminf(rx, ry), C_WHITE, C_WHITE, false);
        break;
    }
    case SC_MOUTH_YAWN: {
        float my2 = my + op * 4.0f, mm = smooth01(op / 0.3f);
        float rx = lerpf(hw, 22.0f * (0.9f + 0.1f * w), mm), ry = 2.5f + op * 32.0f;
        gx_rrect_grad(g, cx - rx, my2 - ry, 2.0f * rx, 2.0f * ry, fminf(rx, ry), C_WHITE, C_WHITE, false);
        break;
    }
    case SC_MOUTH_SHOUT: {
        float ms = smooth01(op / 0.2f);
        float rx = lerpf(hw, hw * 0.62f, ms), ry = 2.5f + op * 24.0f;
        gx_rrect_grad(g, cx - rx, my + op * 3.0f - ry, 2.0f * rx, 2.0f * ry, fminf(rx, ry), C_WHITE, C_WHITE, false);
        break;
    }
    case SC_MOUTH_GRIN: {
        float hg = hw * (1.0f - 0.32f * cl(op, 0.0f, 1.0f)), H = 34.0f * op;
        float vx[32], vy[32];
        int k = 0;
        for (int i = 0; i <= 14; i++) {
            float u = (float)i / 14.0f, b = 1.0f - (2.0f * u - 1.0f) * (2.0f * u - 1.0f);
            vx[k] = cx - hg + 2.0f * hg * u;
            vy[k] = my - 2.5f - 1.5f * op * b;
            k++;
        }
        for (int i = 14; i >= 0; i--) {
            float u = (float)i / 14.0f, b = fmaxf(0.0f, 1.0f - (2.0f * u - 1.0f) * (2.0f * u - 1.0f));
            vx[k] = cx - hg + 2.0f * hg * u;
            vy[k] = my + 2.5f + H * sqrtf(b);
            k++;
        }
        gx_poly(g, vx, vy, k, C_WHITE);
        break;
    }
    default: /* rest */
        gx_rrect_grad(g, cx - hw, my - 2.5f, 2.0f * hw, 5.0f, 2.5f, C_WHITE, C_WHITE, false);
        break;
    }
}

static void plain_mark(gx_t *g, const sc_mark_t *m)
{
    float r = m->r > 0.0f ? m->r : 10.0f, len = m->len > 0.0f ? m->len : 40.0f;
    gx_push(g);
    gx_translate(g, m->x, m->y);
    g->st.alpha *= cl(m->a, 0.0f, 1.0f);
    switch (m->k) {
    case SC_MK_SWEAT:
        gx_rotate(g, m->rot);
        gx_teardrop(g, 0, 0, r, C_WHITE, C_WHITE, false);
        break;
    case SC_MK_BLUSH:
        gx_radial_blob(g, 0, 0, r * 1.48f, r * 0.88f, C_WHITE, 0.55f, false);
        break;
    case SC_MK_STAR:
        gx_star4(g, 0, 0, r, m->rot, 0.17f, C_WHITE);
        break;
    case SC_MK_SPARKLE:
        gx_star4(g, 0, 0, r, m->rot, 0.10f, C_WHITE);
        gx_circle(g, r * 0.95f, -r * 0.75f, fmaxf(1.0f, r * 0.10f), C_WHITE);
        gx_circle(g, -r * 0.80f, r * 0.85f, fmaxf(0.8f, r * 0.07f), C_WHITE);
        break;
    case SC_MK_Z: {
        gx_rotate(g, m->rot);
        static const float ZX[10] = { -1, 1, 1, -0.28f, 1, 1, -1, -1, 0.28f, -1 };
        static const float ZY[10] = { -1, -1, -0.6f, 0.6f, 0.6f, 1, 1, 0.6f, -0.6f, -0.6f };
        float vx[10], vy[10];
        for (int i = 0; i < 10; i++) { vx[i] = ZX[i] * r; vy[i] = ZY[i] * r; }
        gx_poly(g, vx, vy, 10, C_WHITE);
        break;
    }
    case SC_MK_NOTE: {
        gx_rotate(g, m->rot);
        float n = r / 10.0f;
        gx_ellipse_grad(g, 0, 0, 5.6f * n, 4.0f * n, -0.4f, C_WHITE, C_WHITE, false);
        gx_rect(g, 4.2f * n, -17.5f * n, 2.2f * n, 17.5f * n, C_WHITE, C_WHITE, false);
        float vx[16], vy[16];
        int k = 0;
        k = sample_cubic(4.4f * n, -17.5f * n, 8.0f * n, -14.0f * n, 14.0f * n, -14.0f * n, 12.2f * n, -7.5f * n, 5, vx, vy, k, false);
        k = sample_cubic(12.2f * n, -7.5f * n, 11.5f * n, -11.5f * n, 8.5f * n, -11.2f * n, 4.4f * n, -10.5f * n, 5, vx, vy, k, true);
        gx_poly(g, vx, vy, k, C_WHITE);
        break;
    }
    case SC_MK_QUESTION: {
        gx_rotate(g, m->rot);
        float q = r / 17.0f;
        float px[16], py[16];
        for (int i = 0; i <= 12; i++) {
            float a = PI + (1.5f * PI) * (float)i / 12.0f;
            px[i] = cosf(a) * 9.0f * q;
            py[i] = -9.0f * q + sinf(a) * 9.0f * q;
        }
        px[13] = 0.0f; py[13] = 5.0f * q;
        gx_ribbon(g, px, py, NULL, 5.0f * q, 14, true, C_WHITE);
        gx_circle(g, 0, 13.0f * q, 3.4f * q, C_WHITE);
        break;
    }
    case SC_MK_BANG: {
        gx_rotate(g, m->rot);
        float b = r / 16.0f;
        float vx[4] = { -4.4f * b, 4.4f * b, 2.6f * b, -2.6f * b };
        float vy[4] = { -17.0f * b, -17.0f * b, 4.0f * b, 4.0f * b };
        gx_poly(g, vx, vy, 4, C_WHITE);
        gx_circle(g, 0, 11.0f * b, 3.5f * b, C_WHITE);
        break;
    }
    case SC_MK_CRACK: {
        gx_rotate(g, m->rot);
        const int segs = 8;
        float sl = len / (float)segs;
        float px[9], py[9], ws[9];
        for (int i = 0; i <= segs; i++) {
            px[i] = (float)i * sl;
            py[i] = i ? (rndf((float)i * 3.3f + 1.0f) - 0.5f) * sl * 0.9f : 0.0f;
            ws[i] = fmaxf(1.0f, 4.2f * (1.0f - (float)i / (float)segs) + 0.8f);
        }
        gx_ribbon(g, px, py, ws, 0, segs + 1, true, C_WHITE);
        if (len > sl * 3.5f) {
            float bx = px[3], by = py[3], bl = len * 0.28f;
            float bpx[3] = { bx, bx + cosf(0.8f) * bl * 0.5f, bx + cosf(0.7f) * bl };
            float bpy[3] = { by, by + sinf(0.8f) * bl * 0.5f + 2.0f, by + sinf(0.7f) * bl };
            float bws[3] = { 2.4f, 1.6f, 0.8f };
            gx_ribbon(g, bpx, bpy, bws, 0, 3, true, C_WHITE);
        }
        break;
    }
    case SC_MK_STREAK: {
        gx_rotate(g, m->rot);
        float px[3] = { 0, len * 0.5f, len }, py[3] = { 0, 0, 0 }, ws[3] = { 4.2f, 2.6f, 0.7f };
        gx_ribbon(g, px, py, ws, 0, 3, true, C_WHITE);
        break;
    }
    case SC_MK_RAY: {
        gx_rotate(g, m->rot);
        float px[3] = { 0, len * 0.5f, len }, py[3] = { 0, 0, 0 }, ws[3] = { 3.6f, 3.0f, 1.4f };
        gx_ribbon(g, px, py, ws, 0, 3, true, C_WHITE);
        break;
    }
    case SC_MK_PUFF:
        gx_circle(g, 0, 0, r, C_WHITE);
        gx_circle(g, -r * 0.70f, r * 0.22f, r * 0.68f, C_WHITE);
        gx_circle(g,  r * 0.68f, r * 0.20f, r * 0.74f, C_WHITE);
        break;
    case SC_MK_DOT:
        gx_circle(g, 0, 0, r, C_WHITE);
        break;
    case SC_MK_VEIN: {
        gx_rotate(g, m->rot);
        for (int i = 0; i < 4; i++) {
            float a0 = (float)i * PI * 0.5f + 0.35f;
            float px[8], py[8], ws[8];
            for (int j = 0; j < 8; j++) {
                float u = (float)j / 7.0f, an = a0 + u * (PI * 0.5f - 0.7f);
                px[j] = cosf(an) * r * 0.72f;
                py[j] = sinf(an) * r * 0.72f;
                ws[j] = fmaxf(1.2f, r * 0.34f * powf(fmaxf(0.0f, sinf(PI * u)), 0.55f));
            }
            gx_ribbon(g, px, py, ws, 0, 8, false, C_WHITE);
        }
        break;
    }
    case SC_MK_BUBBLE: {
        float px[24], py[24];
        for (int i = 0; i < 24; i++) {
            float a = TAU * (float)i / 24.0f;
            px[i] = cosf(a) * r; py[i] = sinf(a) * r;
        }
        gx_stroke_poly(g, px, py, 24, fmaxf(2.0f, r * 0.15f), C_WHITE, true);
        break;
    }
    case SC_MK_GLOOM: {
        static const float LS[6] = { 1.2f, 0.8f, 1.5f, 1.0f, 1.3f, 0.9f };
        for (int i = 0; i < 6; i++) {
            float gx = ((float)i - 2.5f) * r * 0.32f;
            gx_taper(g, gx, 0.0f, gx, r * LS[i], 2.8f, 1.6f, C_WHITE);
        }
        break;
    }
    case SC_MK_SHADOW:
        gx_ell(g, 0, 0, r, fmaxf(1.5f, r * 0.09f), C_WHITE);
        break;
    default: break;
    }
    gx_pop(g);
}

static void draw_plain(uint16_t *fb, int W, int H, const sc_expr_t *E, bool lite)
{
    (void)lite;
    memset(fb, 0, (size_t)W * (size_t)H * sizeof(uint16_t));
    gx_t g;
    gx_init_fb(&g, fb, W, H);
    gx_set_viewport(&g, W, H);
    gx_translate(&g, E->cam_x, E->cam_y);
    float s = E->s > 0.05f ? E->s : 1.0f;
    float sx = E->sx * s, sy = E->sy * s;

    /* Back marks */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (!m->back || m->k == SC_MK_GHOST || m->a <= 0.005f) continue;
        gx_push(&g);
        if (!m->screen) { gx_translate(&g, 160.0f + E->x, 120.0f + E->y); gx_rotate(&g, E->rot); gx_scale(&g, sx, sy); }
        plain_mark(&g, m);
        gx_pop(&g);
    }

    /* Face pass */
    gx_push(&g);
    gx_translate(&g, 160.0f + E->x, 120.0f + E->y);
    gx_rotate(&g, E->rot);
    gx_scale(&g, sx, sy);
    gx_translate(&g, -160.0f, -120.0f);
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (m->k == SC_MK_GHOST && m->a > 0.005f) {
            gx_push(&g);
            g.st.alpha *= cl(m->a, 0.0f, 1.0f);
            gx_translate(&g, m->x, m->y);
            plain_eyes(&g, E);
            gx_pop(&g);
        }
    }
    plain_eyes(&g, E);
    plain_mouth(&g, &E->mouth);
    gx_pop(&g);

    /* Front marks */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (m->back || m->k == SC_MK_GHOST || m->a <= 0.005f) continue;
        gx_push(&g);
        if (!m->screen) { gx_translate(&g, 160.0f + E->x, 120.0f + E->y); gx_rotate(&g, E->rot); gx_scale(&g, sx, sy); }
        plain_mark(&g, m);
        gx_pop(&g);
    }

    /* Clock digits */
    if (E->clock.on) draw_clock_digits_ex(&g, &E->clock, C_WHITE, NULL);

    /* Flash */
    float fl = cl(E->flash, 0.0f, 0.5f);
    if (fl > 0.005f) {
        int a = (int)(fl * 255.0f + 0.5f);
        for (int i = 0; i < W * H; i++) fb[i] = blend565(fb[i], C_WHITE, a);
    }
}

/* ============================================================================
 * STYLE 1: LED DOT MATRIX (64x48 grid, 5x5 px per dot at 320x240)
 * ============================================================================ */
#define LED_GW 64
#define LED_GH 48

/* Xiaobai: PSRAM, not internal SRAM (only ~18-22 KB free before the
 * camera grabs its DMA buffers; the LED style is not even used). */
static EXT_RAM_BSS_ATTR uint8_t s_led_cov[LED_GW * LED_GH];
static EXT_RAM_BSS_ATTR uint8_t s_led_lev[LED_GW * LED_GH];
static EXT_RAM_BSS_ATTR uint16_t s_led_dots[6][25]; /* 6 brightness levels x 5x5 round dot sprite */
static bool s_led_dots_ok;

static void ensure_led_dots(void)
{
    if (s_led_dots_ok) return;
    static const float LEV[6] = { 0.10f, 0.24f, 0.42f, 0.62f, 0.82f, 1.00f };
    for (int l = 0; l < 6; l++) {
        float base = LEV[l] * 255.0f;
        for (int y = 0; y < 5; y++) {
            for (int x = 0; x < 5; x++) {
                float dx = ((float)x + 0.5f) - 2.5f;
                float dy = ((float)y + 0.5f) - 2.5f;
                float d = hypotf(dx, dy);
                float cov = cl((2.25f - d) * 1.15f, 0.0f, 1.0f);
                /* Slight top-left specular highlight */
                float hl = cl(1.0f - hypotf(dx + 0.5f, dy + 0.5f) * 0.4f, 0.0f, 1.0f);
                int v = (int)((base + hl * 14.0f) * cov + 0.5f);
                if (v > 255) v = 255;
                s_led_dots[l][y * 5 + x] = pack565(v, v, v);
            }
        }
    }
    s_led_dots_ok = true;
}

static void led_eye(gx_t *g, const sc_eye_t *e, int sd, float alpha, float sxf, float syf, float lx, float ly)
{
    float op = cl(e->open, 0.0f, 1.0f);
    gx_push(g);
    gx_scale(g, sxf, syf);
    g->st.alpha *= alpha;
    switch (e->k) {
    case SC_EYE_HAPPY:
    case SC_EYE_WINK: {
        float px[13], py[13];
        int n = sample_quad(-23, 10, 0, e->k == SC_EYE_HAPPY ? -28.0f : -8.0f, 23, 10, 12, px, py, 0);
        gx_ribbon(g, px, py, NULL, 10.0f, n, true, C_WHITE);
        break;
    }
    case SC_EYE_SHUT: {
        float px[3] = { -(float)sd * 16.0f, (float)sd * 14.0f, -(float)sd * 16.0f };
        float py[3] = { -18.0f, 0.0f, 18.0f };
        gx_stroke_poly(g, px, py, 3, 9.0f, C_WHITE, false);
        break;
    }
    case SC_EYE_X:
        gx_taper(g, -17, -17, 17, 17, 9.0f, 9.0f, C_WHITE);
        gx_taper(g,  17, -17, -17, 17, 9.0f, 9.0f, C_WHITE);
        break;
    case SC_EYE_SWIRL: {
        float px[28], py[28];
        for (int i = 0; i <= 26; i++) {
            float t = (float)i / 26.0f, a = e->spin + t * 1.55f * TAU, r = 2.0f + t * 26.0f;
            px[i] = cosf(a) * r; py[i] = sinf(a) * r;
        }
        gx_ribbon(g, px, py, NULL, 7.5f, 27, true, C_WHITE);
        break;
    }
    case SC_EYE_SHOCK:
        gx_ell(g, 0, 0, 28, 30, C_WHITE);
        gx_ell(g, lx * 8.0f, ly * 8.0f, 5.5f, 5.5f, C_BLACK);
        break;
    case SC_EYE_SLEEPY: {
        float top = 28.0f - (8.0f + op * 40.0f);
        gx_push(g);
        gx_clip_local_rect(g, -32.0f, top, 32.0f, 34.0f);
        gx_ell(g, 0, 0, 24, 28, C_WHITE);
        gx_pop(g);
        break;
    }
    case SC_EYE_SPARKLE:
        gx_ell(g, 0, 0, 26, 29, C_WHITE);
        gx_star4(g, 0, 1, 19, 0, 0.30f, (rgb_t){ 20, 20, 20 });
        gx_ell(g, 0, 1, 3.4f, 3.4f, C_WHITE);
        gx_ell(g, 14, -13, 3.2f, 3.2f, C_WHITE);
        break;
    case SC_EYE_TEAR:
        gx_ell(g, 0, 2, 24, 27, C_WHITE);
        gx_ell(g, -8, -8, 5.5f, 5.5f, (rgb_t){ 60, 60, 60 });
        gx_teardrop(g, (float)sd * 15.0f, 37.0f, 6.0f, (rgb_t){ 165, 165, 165 }, (rgb_t){ 165, 165, 165 }, false);
        break;
    default: {
        float ry = fmaxf(4.5f, 28.0f * op);
        gx_ell(g, 0, 0, 24, ry, C_WHITE);
        if (op > 0.55f) gx_ell(g, -8, -ry * 0.32f, 5.5f, fminf(5.5f, ry * 0.2f), (rgb_t){ 60, 60, 60 });
        break;
    }
    }
    gx_pop(g);
}

static void led_eyes(gx_t *g, const sc_expr_t *E, float alpha, float dx, float dy, float kk)
{
    float p = cl(E->persp, -1.0f, 1.0f);
    for (int i = 0; i < 2; i++) {
        int sd = i ? 1 : -1;
        const sc_eye_t *e = i ? &E->eyeR : &E->eyeL;
        float near = (float)sd * p;
        float sxf = 1.0f + near * 0.26f - (near < 0.0f ? 0.08f * -near : 0.0f);
        float syf = 1.0f + near * 0.12f;
        float esc = e->sc * kk;
        if (esc < 0.04f) continue;
        gx_push(g);
        gx_translate(g, (float)sd * 58.0f + p * 14.0f + E->look_x * 9.0f + dx,
                     -18.0f + E->look_y * 7.0f + dy - near * 2.0f + e->dy);
        led_eye(g, e, sd, alpha, sxf * esc * e->w, syf * esc, E->look_x, E->look_y);
        gx_pop(g);
    }
}

static void led_mouth(gx_t *g, const sc_mouth_t *m, float wp)
{
    uint8_t k = m->k;
    float o = cl(m->open, 0.0f, 1.0f), w = fmaxf(0.4f, m->w) * wp;
    float I = m->has_open ? o : 1.0f;
    if ((k == SC_MOUTH_GRIN || k == SC_MOUTH_O || k == SC_MOUTH_YAWN) && m->has_open && o < 0.1f) k = SC_MOUTH_REST;
    float px[20], py[20];
    switch (k) {
    case SC_MOUTH_SMILE: {
        int n = sample_quad(-(16.0f + 12.0f * I) * w, 1.0f - 4.0f * I, 0, 8.0f + 9.0f * I, (16.0f + 12.0f * I) * w, 1.0f - 4.0f * I, 12, px, py, 0);
        gx_ribbon(g, px, py, NULL, 9.0f, n, true, C_WHITE);
        break;
    }
    case SC_MOUTH_FROWN: {
        int n = sample_quad(-(16.0f + 10.0f * I) * w, 1.0f + 8.0f * I, 0, 8.0f - 21.0f * I, (16.0f + 10.0f * I) * w, 1.0f + 8.0f * I, 12, px, py, 0);
        gx_ribbon(g, px, py, NULL, 9.0f, n, true, C_WHITE);
        break;
    }
    case SC_MOUTH_GRIN: {
        float h = 6.0f + o * 26.0f;
        int n = 0;
        n = sample_quad(-34 * w, -6, 0, -1, 34 * w, -6, 6, px, py, n);
        n = sample_cubic(34 * w, -6, 32 * w, -6 + h * 1.2f, -32 * w, -6 + h * 1.2f, -34 * w, -6, 10, px, py, n, true);
        gx_poly(g, px, py, n, C_WHITE);
        if (o > 0.45f) gx_ell(g, 0, -6.0f + h * 0.95f, 13.0f * w, 5.0f + o * 2.5f, (rgb_t){ 122, 122, 122 });
        break;
    }
    case SC_MOUTH_O: {
        float h = 6.0f + o * 11.0f;
        gx_ell(g, 0, 4, h, h, C_WHITE);
        gx_ell(g, 0, 4, h * 0.46f, h * 0.46f, C_BLACK);
        break;
    }
    case SC_MOUTH_WAVE: {
        for (int i = 0; i <= 16; i++) {
            float t = (float)i / 16.0f;
            px[i] = (-32.0f + 64.0f * t) * w;
            py[i] = sinf(t * TAU * 1.5f + m->ph) * 5.5f * I;
        }
        gx_ribbon(g, px, py, NULL, 8.0f, 17, true, C_WHITE);
        break;
    }
    case SC_MOUTH_SHOUT: {
        float h = 14.0f + I * 22.0f;
        gx_rect(g, -27 * w, -h * 0.5f + 2, 54 * w, h, C_WHITE, C_WHITE, false);
        gx_rect(g, -27 * w + 6, -h * 0.5f + 8, 54 * w - 12, fmaxf(1.0f, h - 12), C_BLACK, C_BLACK, false);
        break;
    }
    case SC_MOUTH_YAWN: {
        float h = 12.0f + o * 22.0f;
        gx_ell(g, 0, 6, 16 * w, h, C_WHITE);
        gx_ell(g, 0, 6, fmaxf(1.0f, 16 * w - 6), fmaxf(1.0f, h - 6), C_BLACK);
        break;
    }
    case SC_MOUTH_CAT: {
        int n = 0;
        n = sample_quad(-(16.0f + 10.0f * I) * w, 1 - 2 * I, -13 * w, 6 + 15 * I, 0, 3, 6, px, py, n);
        n = sample_quad(0, 3, 13 * w, 6 + 15 * I, (16.0f + 10.0f * I) * w, 1 - 2 * I, 6, px, py, n - 1);
        gx_ribbon(g, px, py, NULL, 8.0f, n, true, C_WHITE);
        break;
    }
    case SC_MOUTH_FLAT:
        gx_taper(g, -22 * w, 2, 22 * w, 2, 8.0f, 8.0f, C_WHITE);
        break;
    default: {
        int n = sample_quad(-16 * w, 1, 0, 8, 16 * w, 1, 8, px, py, 0);
        gx_ribbon(g, px, py, NULL, 8.0f, n, true, C_WHITE);
        break;
    }
    }
}

static bool led_is_back(const sc_mark_t *m)
{
    return m->back || m->k == SC_MK_SHADOW || m->k == SC_MK_RAY || m->k == SC_MK_GLOOM;
}

static void draw_led(uint16_t *fb, int W, int H, const sc_expr_t *E, bool lite)
{
    ensure_led_dots();
    memset(s_led_cov, 0, sizeof(s_led_cov));
    gx_t g;
    gx_init_cov(&g, s_led_cov, LED_GW, LED_GH);
    gx_scale(&g, (float)LED_GW / 320.0f, (float)LED_GH / 240.0f);
    gx_translate(&g, E->cam_x, E->cam_y);
    float s = E->s > 0.05f ? E->s : 1.0f;

    /* Back marks */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (!led_is_back(m) || m->k == SC_MK_GHOST || m->a <= 0.005f) continue;
        gx_push(&g);
        if (!m->screen) { gx_translate(&g, 160.0f + E->x, 120.0f + E->y); gx_rotate(&g, E->rot); gx_scale(&g, s * E->sx, s * E->sy); }
        plain_mark(&g, m);
        gx_pop(&g);
    }

    /* Face pass */
    gx_push(&g);
    gx_translate(&g, 160.0f + E->x, 120.0f + E->y);
    gx_rotate(&g, E->rot);
    gx_scale(&g, s * E->sx, s * E->sy);
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (m->k == SC_MK_GHOST && m->a > 0.005f) led_eyes(&g, E, m->a, m->x, m->y, 1.0f);
    }
    float kk = E->clock.on ? cl(E->clock.k, 0.0f, 1.0f) : 1.0f;
    led_eyes(&g, E, 1.0f, 0.0f, 0.0f, kk);
    {
        float p = cl(E->persp, -1.0f, 1.0f);
        gx_push(&g);
        gx_translate(&g, p * 16.0f + E->look_x * 4.0f, 46.0f + E->look_y * 3.0f);
        led_mouth(&g, &E->mouth, 1.0f - 0.15f * fabsf(p));
        gx_pop(&g);
    }
    gx_pop(&g);

    /* Clock digits */
    if (E->clock.on) draw_clock_digits_ex(&g, &E->clock, C_WHITE, NULL);

    /* Front marks */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (led_is_back(m) || m->k == SC_MK_GHOST || m->a <= 0.005f) continue;
        gx_push(&g);
        if (!m->screen) { gx_translate(&g, 160.0f + E->x, 120.0f + E->y); gx_rotate(&g, E->rot); gx_scale(&g, s * E->sx, s * E->sy); }
        plain_mark(&g, m);
        gx_pop(&g);
    }

    /* Quantize coverage -> 6 levels */
    float fl = cl(E->flash, 0.0f, 1.0f);
    for (int n = 0; n < LED_GW * LED_GH; n++) {
        float v = (float)s_led_cov[n] * (1.0f / 255.0f);
        if (fl > 0.0f) v = v + fl * 0.38f * (1.0f - v);
        int lv;
        if (v < 0.03f) lv = 0;
        else {
            /* Fast approximation of pow(v, 0.85) * 5 */
            float gv = v * (1.12f - 0.12f * v);
            lv = (int)(gv * 5.0f + 0.5f);
            if (lv < 1) lv = 1;
            if (lv > 5) lv = 5;
        }
        s_led_lev[n] = (uint8_t)lv;
    }

    /* Blit 64x48 dot matrix to fb */
    if (W == 320 && H == 240) {
        for (int gy = 0; gy < LED_GH; gy++) {
            for (int gx_i = 0; gx_i < LED_GW; gx_i++) {
                const uint16_t *dot = s_led_dots[s_led_lev[gy * LED_GW + gx_i]];
                for (int sy = 0; sy < 5; sy++) {
                    const uint16_t *sp = dot + sy * 5;
                    uint16_t *dst = fb + (gy * 5 + sy) * 320 + (gx_i * 5);
                    dst[0] = sp[0]; dst[1] = sp[1]; dst[2] = sp[2]; dst[3] = sp[3]; dst[4] = sp[4];
                }
            }
        }
        if (!lite) {
            /* Subtle additive glow on 8-neighbors of bright dots (level >= 4) */
            for (int gy = 0; gy < LED_GH; gy++) {
                for (int gx_i = 0; gx_i < LED_GW; gx_i++) {
                    uint8_t lv = s_led_lev[gy * LED_GW + gx_i];
                    if (lv < 4) continue;
                    int ga = lv == 5 ? 36 : 18;
                    int x0 = gx_i * 5 - 3, y0 = gy * 5 - 3;
                    int x1 = gx_i * 5 + 7, y1 = gy * 5 + 7;
                    if (x0 < 0) x0 = 0;
                    if (y0 < 0) y0 = 0;
                    if (x1 > 319) x1 = 319;
                    if (y1 > 239) y1 = 239;
                    for (int y = y0; y <= y1; y++) {
                        uint16_t *row = fb + y * 320;
                        for (int x = x0; x <= x1; x++) row[x] = add565(row[x], C_WHITE, ga);
                    }
                }
            }
        }
    } else {
        /* Scaled viewport for smaller canvas (e.g. text reply) */
        memset(fb, 0, (size_t)W * (size_t)H * sizeof(uint16_t));
        float sc = fminf((float)W / 320.0f, (float)H / 240.0f);
        int vw = (int)(320.0f * sc), vh = (int)(240.0f * sc);
        if (vw > W) vw = W;
        if (vh > H) vh = H;
        if (vw <= 0 || vh <= 0) return;
        int ox = (W - vw) / 2, oy = (H - vh) / 2;
        for (int y = 0; y < vh; y++) {
            int sy = (y * 240) / vh;
            int gy = sy / 5, ly = sy % 5;
            uint16_t *dst = fb + (oy + y) * W + ox;
            for (int x = 0; x < vw; x++) {
                int sx = (x * 320) / vw;
                int gx_i = sx / 5, lx = sx % 5;
                dst[x] = s_led_dots[s_led_lev[gy * LED_GW + gx_i]][ly * 5 + lx];
            }
        }
    }
}

/* ============================================================================
 * STYLE 2: KAWAII MINIMAL
 * ============================================================================ */
static const rgb_t K_INK   = { 242, 242, 242 };
static const rgb_t K_BOT   = { 201, 201, 201 };
static const rgb_t K_GLINT = { 179, 179, 179 };
static const rgb_t K_PUPIL = { 64, 64, 64 };
static const rgb_t K_MID   = { 141, 141, 141 };
static const rgb_t K_DARK  = { 76, 76, 76 };
static const rgb_t K_TONG  = { 188, 188, 188 };
static const rgb_t K_BLUSH = { 135, 135, 135 };

static void kawaii_eye(gx_t *g, int sd, const sc_eye_t *e, float lx, float ly)
{
    const float RX = 20.0f, RY = 26.0f;
    float o = cl(e->open, 0.0f, 1.0f);
    switch (e->k) {
    case SC_EYE_HAPPY:
    case SC_EYE_WINK: {
        bool w = (e->k == SC_EYE_WINK);
        float px[13], py[13];
        int n = sample_quad(-17, w ? 8.0f : 9.0f, 0, w ? -4.0f : -27.0f, 17, w ? 8.0f : 9.0f, 12, px, py, 0);
        gx_ribbon(g, px, py, NULL, w ? 8.0f : 9.5f, n, true, K_INK);
        break;
    }
    case SC_EYE_SHUT: {
        float px[3] = { -(float)sd * 11.0f, (float)sd * 10.0f, -(float)sd * 11.0f };
        float py[3] = { -16.0f, 0.0f, 16.0f };
        gx_stroke_poly(g, px, py, 3, 8.5f, K_INK, false);
        break;
    }
    case SC_EYE_X:
        gx_taper(g, -12, -14, 12, 14, 8.5f, 8.5f, K_INK);
        gx_taper(g,  12, -14, -12, 14, 8.5f, 8.5f, K_INK);
        break;
    case SC_EYE_SWIRL: {
        gx_ellipse_grad(g, 0, 0, RX + 1, RY - 1, 0, C_WHITE, (rgb_t){ 207, 207, 207 }, true);
        float px[30], py[30];
        for (int i = 0; i <= 28; i++) {
            float u = (float)i / 28.0f, a = u * TAU * 2.6f + e->spin, r = 2.0f + u * 15.5f;
            px[i] = cosf(a) * r; py[i] = sinf(a) * r * 1.2f;
        }
        gx_ribbon(g, px, py, NULL, 4.0f, 29, true, (rgb_t){ 60, 60, 60 });
        break;
    }
    case SC_EYE_SHOCK:
        gx_ellipse_grad(g, 0, 0, 23, 29, 0, C_WHITE, (rgb_t){ 205, 205, 205 }, true);
        gx_ell(g, lx * 5.0f, ly * 6.0f, 5.6f, 6.4f, K_PUPIL);
        gx_ell(g, lx * 5.0f - 2.0f, ly * 6.0f - 2.4f, 2.0f, 2.4f, C_WHITE);
        break;
    case SC_EYE_SLEEPY: {
        float cA = cl((0.22f - o) / 0.05f, 0.0f, 1.0f), oA = 1.0f - cA;
        if (cA > 0.02f) {
            gx_push(g);
            g->st.alpha *= cA;
            float px[11], py[11];
            int n = sample_quad(-17, -1, 0, 15, 17, -1, 10, px, py, 0);
            gx_ribbon(g, px, py, NULL, 8.5f, n, true, K_INK);
            gx_pop(g);
        }
        if (oA > 0.02f) {
            gx_push(g);
            g->st.alpha *= oA;
            float lidY = cl(-RY + (1.0f - o) * 2.0f * RY * 0.8f, -RY * 0.9f, RY * 0.7f);
            float xw = RX * sqrtf(fmaxf(0.0f, 1.0f - (lidY / RY) * (lidY / RY)));
            gx_push(g);
            gx_clip_local_rect(g, -RX - 3, lidY, RX + 3, RY + 3);
            gx_ellipse_grad(g, 0, 0, RX, RY, 0, C_WHITE, K_BOT, true);
            float vis = RY - lidY;
            gx_ellipse_grad(g, -RX * 0.36f + lx * 3.0f, lidY + vis * 0.4f + ly * 2.0f, 4.4f, fminf(6.0f, vis * 0.22f + 1.5f), -0.4f, K_GLINT, K_GLINT, false);
            gx_pop(g);
            float px[9], py[9];
            int n = sample_quad(-xw + 1.0f, lidY - 1.0f, 0, lidY + 7.0f, xw - 1.0f, lidY - 1.0f, 8, px, py, 0);
            gx_ribbon(g, px, py, NULL, 5.0f, n, true, (rgb_t){ 138, 138, 138 });
            gx_pop(g);
        }
        break;
    }
    case SC_EYE_SPARKLE: {
        float ix = lx * 3.0f, iy = ly * 3.0f + 1.0f;
        gx_ellipse_grad(g, 0, 0, 21, 27, 0, C_WHITE, K_BOT, true);
        gx_ellipse_grad(g, ix, iy, 15, 20, 0, (rgb_t){ 94, 94, 94 }, (rgb_t){ 44, 44, 44 }, true);
        gx_star4(g, ix, iy, 13, 0, 0.20f, C_WHITE);
        gx_circle(g, ix - 8, iy - 11, 3.0f, C_WHITE);
        break;
    }
    case SC_EYE_TEAR: {
        float tx = lx * 3.0f, ty = ly * 3.0f;
        gx_ellipse_grad(g, 0, 0, RX + 1, RY - 1, 0, C_WHITE, K_BOT, true);
        gx_ellipse_grad(g, tx, ty + 3, 15, 19, 0, (rgb_t){ 106, 106, 106 }, (rgb_t){ 56, 56, 56 }, true);
        gx_circle(g, tx - 6, ty - 6, 5.8f, C_WHITE);
        gx_circle(g, tx + 6, ty + 9, 3.2f, C_WHITE);
        gx_teardrop(g, (float)sd * 13.0f, RY + 12.0f, 6.2f, C_WHITE, (rgb_t){ 196, 196, 196 }, true);
        break;
    }
    default: { /* open */
        float h = fmaxf(RY * o, 3.4f);
        gx_ellipse_grad(g, 0, 0, RX, h, 0, C_WHITE, K_BOT, true);
        float ga = cl((o - 0.35f) / 0.5f, 0.0f, 1.0f);
        if (ga > 0.02f) {
            float k = fminf(1.0f, h / RY);
            gx_push(g);
            g->st.alpha *= ga;
            gx_ellipse_grad(g, -RX * 0.36f + lx * 3.2f, -h * 0.38f + ly * 3.0f,
                            4.6f * (0.6f + 0.4f * k), 6.2f * k + 1.0f, -0.4f, K_GLINT, K_GLINT, false);
            gx_ell(g, RX * 0.34f + lx * 2.0f, h * 0.42f + ly * 2.0f, 2.7f, 2.7f * k + 0.6f, K_GLINT);
            gx_pop(g);
        }
        break;
    }
    }
}

static void kawaii_eyes(gx_t *g, const sc_expr_t *E, float ox, float oy, float ks)
{
    if (ks < 0.03f) return;
    float p = cl(E->persp, -1.0f, 1.0f), lx = cl(E->look_x, -1.0f, 1.0f), ly = cl(E->look_y, -1.0f, 1.0f);
    for (int s = 0; s < 2; s++) {
        int sd = s ? 1 : -1;
        const sc_eye_t *e = s ? &E->eyeR : &E->eyeL;
        float t = p * (float)sd;
        float kx = t > 0.0f ? 1.0f + 0.15f * t : 1.0f + 0.32f * t;
        float ky = 1.0f + 0.14f * t;
        float esc = ks * e->sc;
        gx_push(g);
        gx_translate(g, ox + (float)sd * 64.0f + p * 12.0f + lx * 8.0f, oy - 10.0f + ly * 6.0f + e->dy);
        gx_scale(g, kx * e->w * esc, ky * esc);
        kawaii_eye(g, sd, e, lx, ly);
        gx_pop(g);
    }
}

static void kawaii_open_oval(gx_t *g, float rx, float ry, float cy)
{
    gx_ell(g, 0, cy, rx, ry, K_INK);
    float irx = rx - 3.6f, iry = ry - 3.6f;
    if (irx < 1.5f || iry < 1.5f) return;
    gx_ellipse_grad(g, 0, cy, irx, iry, 0, K_MID, K_DARK, true);
    if (iry > 9.0f) {
        gx_push(g);
        gx_clip_local_rect(g, -irx, cy, irx, cy + iry);
        gx_ell(g, 0, cy + iry * 0.85f, irx * 0.62f, iry * 0.45f, K_TONG);
        gx_pop(g);
    }
}

static void kawaii_omega(gx_t *g, float hw, float depth, float lw)
{
    float px[16], py[16];
    int n = 0;
    n = sample_quad(-hw, -depth * 0.4f, -hw * 0.5f, depth * 1.6f, 0, -depth * 0.4f, 6, px, py, n);
    n = sample_quad(0, -depth * 0.4f, hw * 0.5f, depth * 1.6f, hw, -depth * 0.4f, 6, px, py, n - 1);
    gx_ribbon(g, px, py, NULL, lw, n, true, K_INK);
}

static void kawaii_mouth(gx_t *g, const sc_mouth_t *m, float ox, float oy)
{
    float w = cl(m->w, 0.5f, 1.6f);
    gx_push(g);
    gx_translate(g, ox, oy);
    float px[24], py[24];
    switch (m->k) {
    case SC_MOUTH_SMILE: {
        int n = sample_quad(-20 * w, -2, 0, 18, 20 * w, -2, 12, px, py, 0);
        gx_ribbon(g, px, py, NULL, 8.0f, n, true, K_INK);
        break;
    }
    case SC_MOUTH_FROWN: {
        int n = sample_quad(-17 * w, 9, 0, -7, 17 * w, 9, 12, px, py, 0);
        gx_ribbon(g, px, py, NULL, 7.5f, n, true, K_INK);
        break;
    }
    case SC_MOUTH_CAT:
        kawaii_omega(g, 19.0f * w, 10.0f, 7.5f);
        break;
    case SC_MOUTH_FLAT:
        gx_taper(g, -13 * w, 2, 13 * w, 2, 6.5f, 6.5f, K_INK);
        break;
    case SC_MOUTH_WAVE: {
        for (int i = 0; i <= 20; i++) {
            float u = (float)i / 20.0f;
            px[i] = (u * 2.0f - 1.0f) * 23.0f * w;
            py[i] = sinf(u * TAU * 2.5f + m->ph) * 4.2f + 2.0f;
        }
        gx_ribbon(g, px, py, NULL, 5.5f, 21, true, K_INK);
        break;
    }
    case SC_MOUTH_GRIN: {
        float o = m->has_open ? cl(m->open, 0.0f, 1.0f) : 0.6f;
        float hw = 22.0f * w, h = 7.0f + 22.0f * o;
        int n = 0;
        n = sample_cubic(-hw, 0, -hw * 0.9f, h * 1.35f, hw * 0.9f, h * 1.35f, hw, 0, 10, px, py, n, false);
        n = sample_quad(hw, 0, 0, 6, -hw, 0, 6, px, py, n - 1);
        gx_poly(g, px, py, n, K_INK);
        if (h > 12.0f) {
            float ihw = hw * 0.78f, ih = h * 0.7f, yo = h * 0.14f;
            n = 0;
            n = sample_cubic(-ihw, yo, -ihw * 0.9f, yo + ih * 1.35f, ihw * 0.9f, yo + ih * 1.35f, ihw, yo, 10, px, py, n, false);
            n = sample_quad(ihw, yo, 0, yo + 5, -ihw, yo, 6, px, py, n - 1);
            gx_poly_grad(g, px, py, n, K_MID, K_DARK, true, yo, yo + ih);
            gx_ell(g, 0, yo + ih * 0.72f, hw * 0.36f, h * 0.20f, K_TONG);
        }
        break;
    }
    case SC_MOUTH_O: {
        float oo = m->has_open ? cl(m->open, 0.0f, 1.0f) : 0.5f;
        float r = 6.0f + 8.0f * oo;
        kawaii_open_oval(g, r * w, r * 1.12f, r * 0.6f);
        break;
    }
    case SC_MOUTH_SHOUT: {
        float os = m->has_open ? cl(m->open, 0.0f, 1.0f) : 0.8f;
        float ry = 9.0f + 16.0f * os;
        kawaii_open_oval(g, 25.0f * w, ry, ry * 0.55f);
        break;
    }
    case SC_MOUTH_YAWN: {
        float oy2 = m->has_open ? cl(m->open, 0.0f, 1.0f) : 0.7f;
        float ry2 = 9.0f + 20.0f * oy2;
        kawaii_open_oval(g, 11.5f * w, ry2, ry2 * 0.5f);
        break;
    }
    default:
        kawaii_omega(g, 12.0f * w, 6.5f, 5.5f);
        break;
    }
    gx_pop(g);
}

static void kawaii_clock_cell(gx_t *g, float x, float y, float w, float h, int col, int row, int di)
{
    (void)col; (void)row; (void)di;
    gx_rrect_grad(g, x + 1.2f, y + 1.2f, w - 2.4f, h - 2.4f, 3.5f, C_WHITE, (rgb_t){ 212, 212, 212 }, true);
}

static void draw_kawaii(uint16_t *fb, int W, int H, const sc_expr_t *E, bool lite)
{
    (void)lite;
    memset(fb, 0, (size_t)W * (size_t)H * sizeof(uint16_t));
    gx_t g;
    gx_init_fb(&g, fb, W, H);
    gx_set_viewport(&g, W, H);
    gx_translate(&g, E->cam_x, E->cam_y);
    float s = cl(E->s, 0.1f, 4.0f);

    /* Screen back marks */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        bool bk = m->back || m->k == SC_MK_SHADOW || m->k == SC_MK_RAY;
        if (!m->screen || !bk || m->k == SC_MK_GHOST || m->a <= 0.005f) continue;
        if (m->k == SC_MK_SHADOW) {
            gx_radial_blob(&g, m->x, m->y, m->r * 1.4f, m->r * 0.28f, (rgb_t){ 150, 150, 150 }, 0.65f * m->a, false);
        } else {
            plain_mark(&g, m);
        }
    }

    /* Face pass */
    gx_push(&g);
    gx_translate(&g, 160.0f + E->x, 120.0f + E->y);
    gx_rotate(&g, E->rot);
    gx_scale(&g, s * E->sx, s * E->sy);

    bool has_blush = false;
    for (int i = 0; i < E->nmarks; i++) if (E->marks[i].k == SC_MK_BLUSH) has_blush = true;
    bool happy = E->eyeL.k == SC_EYE_HAPPY || E->eyeR.k == SC_EYE_HAPPY ||
                 E->eyeL.k == SC_EYE_WINK  || E->eyeR.k == SC_EYE_WINK  ||
                 E->mouth.k == SC_MOUTH_SMILE || E->mouth.k == SC_MOUTH_CAT || E->mouth.k == SC_MOUTH_GRIN;
    float p = cl(E->persp, -1.0f, 1.0f), lx = cl(E->look_x, -1.0f, 1.0f), ly = cl(E->look_y, -1.0f, 1.0f);
    if (happy && !has_blush) {
        gx_radial_blob(&g, -76.0f + p * 12.0f + lx * 4.0f, 24.0f, 30.0f, 15.0f, K_BLUSH, 0.42f, false);
        gx_radial_blob(&g,  76.0f + p * 12.0f + lx * 4.0f, 24.0f, 30.0f, 15.0f, K_BLUSH, 0.42f, false);
    }

    /* Ghost eyes */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (m->k == SC_MK_GHOST && m->a > 0.005f) {
            gx_push(&g);
            g.st.alpha *= cl(m->a, 0.0f, 1.0f);
            kawaii_eyes(&g, E, m->x, m->y, 1.0f);
            gx_pop(&g);
        }
    }

    float kk = E->clock.on ? cl(E->clock.k, 0.0f, 1.0f) : 1.0f;
    kawaii_eyes(&g, E, 0.0f, 0.0f, kk);
    kawaii_mouth(&g, &E->mouth, p * 14.0f + lx * 4.0f, 44.0f + ly * 3.0f);

    /* Face-space front marks */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (m->screen || m->k == SC_MK_GHOST || m->a <= 0.005f) continue;
        if (m->k == SC_MK_BLUSH) gx_radial_blob(&g, m->x, m->y, m->r * 1.5f, m->r * 0.75f, K_BLUSH, 0.78f * m->a, false);
        else plain_mark(&g, m);
    }
    gx_pop(&g);

    /* Screen front marks */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        bool bk = m->back || m->k == SC_MK_SHADOW || m->k == SC_MK_RAY;
        if (!m->screen || bk || m->k == SC_MK_GHOST || m->a <= 0.005f) continue;
        if (m->k == SC_MK_STAR) {
            gx_push(&g); g.st.alpha *= cl(m->a, 0.0f, 1.0f);
            gx_star5(&g, m->x, m->y, m->r * 1.15f, 0.52f, m->rot, C_WHITE, (rgb_t){ 210, 210, 210 }, true);
            gx_pop(&g);
        } else {
            plain_mark(&g, m);
        }
    }

    /* Clock digits */
    if (E->clock.on) draw_clock_digits_ex(&g, &E->clock, C_WHITE, kawaii_clock_cell);

    float fl = cl(E->flash, 0.0f, 0.5f);
    if (fl > 0.005f) {
        int a = (int)(fl * 255.0f + 0.5f);
        for (int i = 0; i < W * H; i++) fb[i] = blend565(fb[i], C_WHITE, a);
    }
}

/* ============================================================================
 * STYLE 3: SCI-FI VISOR (Colour: cyan glow, gold stars, pink blush, red anger)
 * ============================================================================ */
#define V_BX 148
#define V_BY 62
#define V_BW 320
#define V_BH 168
#define V_HBW 160
#define V_HBH 84
#define V_EYE_X 58.0f
#define V_EYE_Y (-8.0f)
#define V_MY 34.0f

static const rgb_t V_CY_G = { 110, 220, 255 };
static const rgb_t V_CY_C = { 234, 252, 255 };
static const rgb_t V_CY_B = { 126, 220, 244 };
static const rgb_t V_AM_G = { 255, 188, 80 };
static const rgb_t V_AM_C = { 255, 242, 204 };
static const rgb_t V_PK_G = { 255, 110, 175 };
static const rgb_t V_PK_C = { 255, 230, 241 };
static const rgb_t V_RD_G = { 255, 85, 95 };
static const rgb_t V_BL_G = { 130, 150, 255 };

/* Half-res (160x84 = 26.8 KB in PSRAM -> fits entirely inside ESP32-S3 32 KB L1 cache, zero internal RAM cost). */
static EXT_RAM_BSS_ATTR uint16_t s_visor_band[V_HBW * V_HBH];
static bool s_visor_band_ok;

/* Pre-bake the dark glass visor capsule + outer cyan halo + sheen ONCE at 160x84. */
static void ensure_visor_band(void)
{
    if (s_visor_band_ok) return;
    for (int y = 0; y < V_HBH; y++) {
        float ly = ((float)y + 0.5f) * 2.0f - (float)V_BH * 0.5f;
        float dy = fabsf(ly);
        uint16_t *row = s_visor_band + y * V_HBW;
        for (int x = 0; x < V_HBW; x++) {
            float lx = ((float)x + 0.5f) * 2.0f - (float)V_BW * 0.5f;
            float qx = fabsf(lx) - (float)(V_BX - V_BY);
            if (qx < 0.0f) qx = 0.0f;
            float sd = hypotf(qx, dy) - (float)V_BY;

            if (sd >= 16.0f) {
                row[x] = 0;
                continue;
            }
            if (sd > 0.0f) {
                float t = 1.0f - sd / 16.0f;
                float a = t * t * 0.24f;
                int r = (int)(110.0f * a + 0.5f);
                int g = (int)(220.0f * a + 0.5f);
                int b = (int)(255.0f * a + 0.5f);
                if (b < 8 && g >= 4) g = 0;
                row[x] = pack565(r, g, b);
                continue;
            }

            float ty = cl((ly + (float)V_BY) / (2.0f * (float)V_BY), 0.0f, 1.0f);
            float r = lerpf(38.0f, 7.0f, ty);
            float g = lerpf(53.0f, 11.0f, ty);
            float b = lerpf(60.0f, 13.0f, ty);
            float sheen_bot = -(float)V_BY * 0.25f + 0.0012f * lx * lx;
            if (ly < sheen_bot) {
                float sx_f = cl(1.0f - (lx + (float)V_BX) / (2.0f * (float)V_BX), 0.0f, 1.0f);
                float sh = 6.0f + 24.0f * sx_f;
                r += sh; g += sh; b += sh;
            }
            if (ly > 0.0f) {
                float bg = (ly / (float)V_BY) * 0.08f;
                r += 110.0f * bg; g += 220.0f * bg; b += 255.0f * bg;
            }
            float d_in = -sd;
            if (d_in < 2.2f) {
                float rm = (1.0f - d_in / 2.2f) * 0.30f;
                r += 150.0f * rm; g += 235.0f * rm; b += 255.0f * rm;
            }
            if (ly < -(float)V_BY + 6.0f && fabsf(lx) < 104.0f) {
                float t_hl = 1.0f - fabsf(lx) / 104.0f;
                float v_hl = 1.0f - fabsf(ly - (-(float)V_BY + 2.4f)) / 3.6f;
                if (v_hl > 0.0f) {
                    float hl = t_hl * v_hl * 0.72f;
                    r += 200.0f * hl; g += 248.0f * hl; b += 255.0f * hl;
                }
            }
            row[x] = pack565((int)(r + 0.5f), (int)(g + 0.5f), (int)(b + 0.5f));
        }
    }
    s_visor_band_ok = true;
}

static void visor_blit_band(uint16_t *fb, int W, int H, const sc_expr_t *E)
{
    ensure_visor_band();
    float cx = 160.0f + E->x + E->cam_x;
    float cy = 120.0f + E->y + E->cam_y;
    float s = E->s > 0.05f ? E->s : 1.0f;
    bool simple = (W == 320 && H == 240 && fabsf(E->rot) < 0.005f &&
                   fabsf(s - 1.0f) < 0.005f && fabsf(E->sx - 1.0f) < 0.005f &&
                   fabsf(E->sy - 1.0f) < 0.005f && fabsf(E->persp) < 0.02f);
    if (simple) {
        float fox = cx - V_BW * 0.5f + 0.5f;
        float foy = cy - V_BH * 0.5f + 0.5f;
        if (!isfinite(fox) || !isfinite(foy)) return;
        if (fox + (float)V_BW <= 0.0f || fox >= (float)W || foy + (float)V_BH <= 0.0f || foy >= (float)H) return;
        int ox = (int)floorf(fox);
        int oy = (int)floorf(foy);
        int sy0 = oy < 0 ? -oy : 0;
        int sy1 = oy + V_BH > H ? H - oy : V_BH;
        int sx0 = ox < 0 ? -ox : 0;
        int sx1 = ox + V_BW > W ? W - ox : V_BW;
        if (sx1 <= sx0 || sy1 <= sy0) return;
        for (int sy = sy0; sy < sy1; sy++) {
            const uint16_t *src = s_visor_band + (sy >> 1) * V_HBW;
            uint16_t *row = fb + (oy + sy) * W;
            bool scan = (sy & 3) == 0;
            for (int x = sx0; x < sx1; x++) {
                uint16_t px = src[x >> 1];
                if (px) row[ox + x] = scan ? ((px >> 1) & 0x7bef) : px;
            }
        }
        return;
    }

    /* Fast fixed-point affine blit from 160x84 L1-cached visor band */
    float vp_sc = (W == 320 && H == 240) ? 1.0f : fminf((float)W / 320.0f, (float)H / 240.0f);
    float vp_ox = ((float)W - 320.0f * vp_sc) * 0.5f;
    float vp_oy = ((float)H - 240.0f * vp_sc) * 0.5f;
    float scx = vp_ox + cx * vp_sc, scy = vp_oy + cy * vp_sc;
    float isx = 0.5f / (fmaxf(0.1f, s * E->sx * vp_sc));   /* 0.5x maps to 160x84 half-res */
    float isy = 0.5f / (fmaxf(0.1f, s * E->sy * vp_sc));
    float cs = cosf(-E->rot), sn = sinf(-E->rot);

    float rx = V_BW * 0.5f * s * E->sx * vp_sc;
    float ry = V_BH * 0.5f * s * E->sy * vp_sc;
    float ac = fabsf(cs), as = fabsf(sn);
    float bx = rx * ac + ry * as, by = rx * as + ry * ac;
    int x0, x1, y0, y1;
    if (!clip_f_range_incl(scx - bx, scx + bx, 0, W - 1, &x0, &x1) ||
        !clip_f_range_incl(scy - by, scy + by, 0, H - 1, &y0, &y1)) return;

    float fdu = cs * isx * 65536.0f;
    float fdv = sn * isy * 65536.0f;
    if (!isfinite(fdu) || !isfinite(fdv) || fabsf(fdu) > 1e12f || fabsf(fdv) > 1e12f) return;
    int64_t du16 = (int64_t)fdu;
    int64_t dv16 = (int64_t)fdv;
    for (int y = y0; y <= y1; y++) {
        float dy = (float)y + 0.5f - scy;
        float dx0 = (float)x0 + 0.5f - scx;
        float fu0 = ((dx0 * cs - dy * sn) * isx + V_HBW * 0.5f) * 65536.0f;
        float fv0 = ((dx0 * sn + dy * cs) * isy + V_HBH * 0.5f) * 65536.0f;
        if (!isfinite(fu0) || !isfinite(fv0) || fabsf(fu0) > 1e12f || fabsf(fv0) > 1e12f) continue;
        int64_t u16 = (int64_t)fu0;
        int64_t v16 = (int64_t)fv0;
        uint16_t *row = fb + y * W;
        bool scan = (y & 3) == 0;
        for (int x = x0; x <= x1; x++, u16 += du16, v16 += dv16) {
            if (u16 >= 0 && v16 >= 0) {
                uint64_t u = (uint64_t)u16 >> 16;
                uint64_t v = (uint64_t)v16 >> 16;
                if (u < V_HBW && v < V_HBH) {
                    uint16_t px = s_visor_band[v * V_HBW + u];
                    if (px) row[x] = scan ? ((px >> 1) & 0x7bef) : px;
                }
            }
        }
    }
}

static void visor_gl_poly(gx_t *g, const float *px, const float *py, int n, float w, float a, rgb_t glow, rgb_t core, bool lite)
{
    if (!lite) {
        gx_push(g);
        g->st.additive = true;
        g->st.alpha *= a * 0.22f;
        gx_ribbon(g, px, py, NULL, w * 2.1f, n, true, glow);
        gx_pop(g);
    }
    gx_push(g);
    g->st.alpha *= a;
    gx_ribbon(g, px, py, NULL, w, n, true, core);
    gx_pop(g);
}

static void visor_eye(gx_t *g, const sc_eye_t *e, int side, float lx, float ly, float t, float a, bool lite)
{
    float o = cl(e->open, 0.0f, 1.0f);
    a *= 0.97f + 0.03f * sinf(t * 3.0f);
    switch (e->k) {
    case SC_EYE_HAPPY:
    case SC_EYE_WINK: {
        bool flat = (e->k == SC_EYE_WINK);
        if (!lite) gx_radial_blob(g, 0, flat ? 0.0f : -4.0f, 40, flat ? 20.0f : 32.0f, V_CY_G, 0.45f * a, true);
        gx_push(g); g->st.alpha *= a;
        plain_crescent(g, 0, flat ? 8.0f : 12.0f, flat ? 20.0f : 21.0f, flat ? 11.0f : 23.0f, flat ? 5.0f : 10.5f, V_CY_C);
        gx_pop(g);
        break;
    }
    case SC_EYE_SHUT: {
        if (!lite) gx_radial_blob(g, 0, 0, 34, 34, V_CY_G, 0.40f * a, true);
        float px[3] = { -(float)side * 15.0f, (float)side * 11.0f, -(float)side * 15.0f };
        float py[3] = { -17.0f, 0.0f, 17.0f };
        visor_gl_poly(g, px, py, 3, 6.5f, a, V_CY_G, V_CY_C, lite);
        break;
    }
    case SC_EYE_X:
        if (!lite) gx_radial_blob(g, 0, 0, 36, 36, V_RD_G, 0.38f * a, true);
        {
            float p1x[2] = { -15, 15 }, p1y[2] = { -15, 15 };
            float p2x[2] = {  15, -15 }, p2y[2] = { -15, 15 };
            visor_gl_poly(g, p1x, p1y, 2, 6.2f, a, V_CY_G, V_CY_C, lite);
            visor_gl_poly(g, p2x, p2y, 2, 6.2f, a, V_CY_G, V_CY_C, lite);
        }
        break;
    case SC_EYE_SWIRL: {
        if (!lite) gx_radial_blob(g, 0, 0, 44, 44, V_CY_G, 0.45f * a, true);
        float px[32], py[32];
        for (int i = 0; i <= 30; i++) {
            float th = (float)i / 30.0f * TAU * 2.4f + e->spin, r = 1.5f + 23.0f * (float)i / 30.0f;
            px[i] = cosf(th) * r; py[i] = sinf(th) * r;
        }
        visor_gl_poly(g, px, py, 31, 3.8f, a, V_CY_G, V_CY_C, lite);
        break;
    }
    case SC_EYE_SHOCK:
        if (!lite) gx_radial_blob(g, 0, 0, 56, 56, V_CY_G, 0.55f * a, true);
        gx_push(g); g->st.alpha *= a;
        gx_ellipse_grad(g, 0, 0, 27, 27, 0, C_WHITE, V_CY_B, true);
        gx_ell(g, lx * 5.0f, ly * 5.0f, 5.2f, 5.2f, (rgb_t){ 5, 34, 42 });
        gx_pop(g);
        break;
    case SC_EYE_SLEEPY: {
        float vh = 50.0f * cl(o + 0.18f, 0.2f, 1.0f), top = 25.0f - vh;
        if (!lite) gx_radial_blob(g, 0, 6, 46, 30, V_CY_G, 0.40f * a, true);
        gx_push(g);
        gx_clip_local_rect(g, -28, top, 28, 30);
        g->st.alpha *= a;
        gx_rrect_grad(g, -19, -25, 38, 50, 15, C_WHITE, V_CY_B, true);
        gx_pop(g);
        gx_push(g); g->st.alpha *= 0.65f * a;
        gx_taper(g, -18, top, 18, top, 2.6f, 2.6f, V_CY_C);
        gx_pop(g);
        break;
    }
    case SC_EYE_SPARKLE: {
        float tw = 0.9f + 0.1f * sinf(t * 7.0f + (float)side * 2.0f);
        if (!lite) gx_radial_blob(g, 0, 0, 58, 58, V_CY_G, 0.55f * a, true);
        gx_push(g); g->st.alpha *= a;
        gx_star4(g, 0, 0, 31.0f * tw, 0, 0.15f, V_CY_C);
        gx_star4(g, 17, -19, 9.0f * (2.0f - tw), 0, 0.16f, V_CY_C);
        gx_pop(g);
        break;
    }
    case SC_EYE_TEAR: {
        float wb = 1.0f + 0.035f * sinf(t * 9.0f + (float)side);
        gx_push(g);
        gx_scale(g, 1.0f, wb);
        if (!lite) gx_radial_blob(g, 0, 0, 50, 46, V_CY_G, 0.50f * a, true);
        g->st.alpha *= a;
        gx_rrect_grad(g, -20, -25, 40, 50, 15, (rgb_t){ 210, 247, 255 }, (rgb_t){ 76, 195, 236 }, true);
        gx_ell(g, -7, -9, 8, 9, C_WHITE);
        gx_ell(g, 8, 8, 3.5f, 3.5f, C_WHITE);
        gx_pop(g);
        gx_push(g); g->st.alpha *= 0.85f * a;
        gx_teardrop(g, (float)side * 6.0f, 41.0f, 6.5f, V_CY_C, V_CY_B, true);
        gx_pop(g);
        break;
    }
    default: { /* open */
        float h = fmaxf(4.0f, 50.0f * o);
        float w = 38.0f + (o < 0.2f ? (0.2f - o) * 22.0f : 0.0f);
        float sc = 0.5f + 0.5f * o;
        if (!lite) gx_radial_blob(g, 0, 0, 50.0f * sc + 12.0f, 42.0f * sc + 8.0f, V_CY_G, 0.55f * a, true);
        gx_push(g); g->st.alpha *= a;
        gx_rrect_grad(g, -w * 0.5f, -h * 0.5f, w, h, fminf(15.0f, fminf(h * 0.5f, w * 0.5f)), C_WHITE, V_CY_B, true);
        gx_pop(g);
        break;
    }
    }
}

static void visor_eyes(gx_t *g, const sc_expr_t *E, float a, float t, float kk, bool lite)
{
    if (kk < 0.03f) return;
    float lx = cl(E->look_x, -1.0f, 1.0f), ly = cl(E->look_y, -1.0f, 1.0f);
    float px = cl(E->persp, -1.0f, 1.0f);
    for (int si = 0; si < 2; si++) {
        int side = si ? 1 : -1;
        const sc_eye_t *e = si ? &E->eyeR : &E->eyeL;
        gx_push(g);
        gx_translate(g, (float)side * V_EYE_X + lx * 10.0f + px * 7.0f, V_EYE_Y + ly * 6.0f + e->dy);
        float sc = (1.0f + 0.14f * px * (float)side) * e->sc * kk;
        gx_scale(g, sc * e->w, sc);
        visor_eye(g, e, side, lx, ly, t, a, lite);
        gx_pop(g);
    }
}

static void visor_mouth_shape(gx_t *g, const sc_mouth_t *m, float t, float a, bool lite)
{
    float w = cl(m->w, 0.4f, 1.7f), op = cl(m->open, 0.0f, 1.0f);
    if (!lite) gx_radial_blob(g, 0, V_MY, 40.0f * w + 10.0f, 18.0f, V_CY_G, 0.22f * a, true);
    float px[24], py[24];
    switch (m->k) {
    case SC_MOUTH_SMILE:
        gx_push(g); g->st.alpha *= a;
        plain_crescent(g, 0, V_MY - 4.0f, 25.0f * w, -9.5f, -5.5f, V_CY_C);
        gx_pop(g);
        break;
    case SC_MOUTH_FROWN:
        gx_push(g); g->st.alpha *= a;
        plain_crescent(g, 0, V_MY + 9.0f, 23.0f * w, 9.0f, 4.0f, V_CY_C);
        gx_pop(g);
        break;
    case SC_MOUTH_GRIN: {
        float y0 = V_MY - 7.0f, d = 6.0f + 17.0f * (m->has_open ? op : 0.5f);
        int n = 0;
        px[n] = -27 * w; py[n] = y0; n++;
        px[n] =  27 * w; py[n] = y0; n++;
        n = sample_cubic(27 * w, y0, 25 * w, y0 + d * 1.2f, -25 * w, y0 + d * 1.2f, -27 * w, y0, 10, px, py, n, true);
        gx_push(g); g->st.alpha *= 0.45f * a;
        gx_poly_grad(g, px, py, n, V_CY_C, (rgb_t){ 50, 160, 215 }, true, y0, y0 + d);
        gx_pop(g);
        gx_push(g); g->st.alpha *= a;
        gx_stroke_poly(g, px, py, n, 3.2f, V_CY_C, true);
        gx_pop(g);
        break;
    }
    case SC_MOUTH_O: {
        float o2 = m->has_open ? op : 0.6f;
        float rx = 5.0f + o2 * 7.0f, ry = 5.0f + o2 * 9.0f;
        gx_push(g); g->st.alpha *= a;
        gx_ell(g, 0, V_MY + 3.0f, rx, ry, V_CY_C);
        gx_ell(g, 0, V_MY + 3.0f, fmaxf(1.0f, rx - 3.2f), fmaxf(1.0f, ry - 3.2f), (rgb_t){ 35, 95, 125 });
        gx_pop(g);
        break;
    }
    case SC_MOUTH_SHOUT: {
        float so = fmaxf(op, 0.7f);
        float rx = 25.0f * w, ry = 7.0f + 10.0f * so;
        gx_push(g); g->st.alpha *= a;
        gx_ell(g, 0, V_MY + 3.0f, rx, ry, V_CY_C);
        gx_ell(g, 0, V_MY + 3.0f, fmaxf(1.0f, rx - 3.2f), fmaxf(1.0f, ry - 3.2f), (rgb_t){ 35, 95, 125 });
        gx_pop(g);
        break;
    }
    case SC_MOUTH_YAWN: {
        float yo = m->has_open ? op : 1.0f;
        float rx = 10.0f * w + 1.0f, ry = 6.0f + yo * 14.0f;
        gx_push(g); g->st.alpha *= a;
        gx_ell(g, 0, V_MY + 2.0f + yo * 3.0f, rx, ry, V_CY_C);
        gx_ell(g, 0, V_MY + 2.0f + yo * 3.0f, fmaxf(1.0f, rx - 3.2f), fmaxf(1.0f, ry - 3.2f), (rgb_t){ 35, 95, 125 });
        gx_pop(g);
        break;
    }
    case SC_MOUTH_WAVE: {
        float ph = m->ph != 0.0f ? m->ph : t * 6.0f;
        for (int i = 0; i <= 20; i++) {
            float u = (float)i / 20.0f;
            px[i] = -25.0f * w + 50.0f * w * u;
            py[i] = V_MY + 4.2f * sinf(u * TAU * 2.5f + ph);
        }
        visor_gl_poly(g, px, py, 21, 4.0f, a, V_CY_G, V_CY_C, lite);
        break;
    }
    case SC_MOUTH_CAT: {
        int n = 0;
        n = sample_quad(-17 * w, V_MY - 3, -8.5f * w, V_MY + 11, 0, V_MY - 1, 6, px, py, n);
        n = sample_quad(0, V_MY - 1, 8.5f * w, V_MY + 11, 17 * w, V_MY - 3, 6, px, py, n - 1);
        visor_gl_poly(g, px, py, n, 4.4f, a, V_CY_G, V_CY_C, lite);
        break;
    }
    case SC_MOUTH_FLAT: {
        float fx[2] = { -19 * w, 19 * w }, fy[2] = { V_MY, V_MY };
        visor_gl_poly(g, fx, fy, 2, 4.4f, 0.85f * a, V_CY_G, V_CY_C, lite);
        break;
    }
    default: {
        float rx[2] = { -13 * w, 13 * w }, ry[2] = { V_MY, V_MY };
        visor_gl_poly(g, rx, ry, 2, 3.8f, 0.70f * a, V_CY_G, V_CY_C, lite);
        break;
    }
    }
}

static void visor_mouth(gx_t *g, const sc_mouth_t *m, float t, float a, bool lite)
{
    if (m->has_open && m->k != SC_MOUTH_REST) {
        float ii = cl(m->open, 0.0f, 1.0f);
        bool soft = (m->k == SC_MOUTH_SMILE || m->k == SC_MOUTH_FROWN || m->k == SC_MOUTH_WAVE ||
                     m->k == SC_MOUTH_CAT || m->k == SC_MOUTH_FLAT);
        float f = soft ? ii : cl(ii / 0.15f, 0.0f, 1.0f);
        if (f < 0.999f) {
            sc_mouth_t rm = { SC_MOUTH_REST, 0, m->w, 0, false };
            visor_mouth_shape(g, &rm, t, a * (1.0f - f), lite);
            if (f <= 0.01f) return;
            a *= f;
        }
    }
    visor_mouth_shape(g, m, t, a, lite);
}

static void visor_clock_cell(gx_t *g, float x, float y, float w, float h, int col, int row, int di)
{
    (void)row; (void)di;
    if (col == -1) {
        gx_radial_blob(g, x + w * 0.5f, y + h * 0.5f, 9.0f, 9.0f, V_CY_G, 0.50f, true);
        gx_circle(g, x + w * 0.5f, y + h * 0.5f, 3.4f, V_CY_C);
        return;
    }
    gx_rrect_grad(g, x + 1.2f, y + 1.2f, w - 2.4f, h - 2.4f, 2.4f, C_WHITE, (rgb_t){ 159, 230, 251 }, true);
}

static void visor_mark(gx_t *g, const sc_mark_t *m, const sc_expr_t *E, float t, bool lite)
{
    float r = m->r > 0.0f ? m->r : 10.0f, a = cl(m->a, 0.0f, 1.0f), len = m->len > 0.0f ? m->len : 80.0f;
    gx_push(g);
    gx_translate(g, m->x, m->y);
    if (m->k == SC_MK_GHOST) {
        visor_eyes(g, E, a, t, 1.0f, lite);
        gx_pop(g);
        return;
    }
    gx_rotate(g, m->rot);
    switch (m->k) {
    case SC_MK_SWEAT:
        if (!lite) gx_radial_blob(g, 0, 0, r * 2.0f, r * 2.0f, V_CY_G, 0.40f * a, true);
        g->st.alpha *= 0.9f * a;
        gx_teardrop(g, 0, 0, r, V_CY_C, V_CY_B, true);
        break;
    case SC_MK_BLUSH:
        gx_radial_blob(g, 0, 0, r * 1.9f, r * 1.2f, V_PK_G, 0.62f * a, true);
        break;
    case SC_MK_STAR:
        if (!lite) gx_radial_blob(g, 0, 0, r * 2.2f, r * 2.2f, V_AM_G, 0.40f * a, true);
        g->st.alpha *= a;
        gx_star5(g, 0, 0, r, 0.45f, 0.0f, V_AM_C, V_AM_G, true);
        break;
    case SC_MK_Z: {
        float px[4] = { -r * 0.5f, r * 0.5f, -r * 0.5f, r * 0.5f };
        float py[4] = { -r * 0.5f, -r * 0.5f, r * 0.5f, r * 0.5f };
        visor_gl_poly(g, px, py, 4, fmaxf(2.0f, r * 0.22f), a, V_CY_G, V_CY_C, lite);
        break;
    }
    case SC_MK_NOTE:
        if (!lite) gx_radial_blob(g, 0, 0, r * 1.8f, r * 1.8f, V_PK_G, 0.30f * a, true);
        g->st.alpha *= a;
        gx_ell(g, -r * 0.35f, r * 0.55f, r * 0.46f, r * 0.32f, V_PK_C);
        {
            float px[8], py[8];
            px[0] = r * 0.08f; py[0] = r * 0.5f;
            int n = sample_cubic(r * 0.08f, -r * 0.95f, r * 0.3f, -r * 0.5f, r * 0.75f, -r * 0.55f, r * 0.7f, -r * 0.1f, 5, px, py, 1, false);
            gx_ribbon(g, px, py, NULL, fmaxf(1.8f, r * 0.18f), n, true, V_PK_C);
        }
        break;
    case SC_MK_QUESTION: {
        if (!lite) gx_radial_blob(g, 0, 0, r * 1.8f, r * 1.8f, V_AM_G, 0.30f * a, true);
        float px[12], py[12];
        for (int i = 0; i <= 10; i++) {
            float an = PI * 1.1f + PI * 1.35f * (float)i / 10.0f;
            px[i] = cosf(an) * r * 0.45f;
            py[i] = -r * 0.35f + sinf(an) * r * 0.45f;
        }
        px[11] = 0.0f; py[11] = r * 0.30f;
        visor_gl_poly(g, px, py, 12, fmaxf(2.2f, r * 0.22f), a, V_AM_G, V_AM_C, lite);
        g->st.alpha *= a;
        gx_circle(g, 0, r * 0.80f, fmaxf(2.0f, r * 0.15f), V_AM_C);
        break;
    }
    case SC_MK_BANG: {
        if (!lite) gx_radial_blob(g, 0, 0, r * 1.8f, r * 1.8f, V_AM_G, 0.32f * a, true);
        g->st.alpha *= a;
        float vx[4] = { -r * 0.28f, r * 0.28f, r * 0.14f, -r * 0.14f };
        float vy[4] = { -r, -r, r * 0.35f, r * 0.35f };
        gx_poly(g, vx, vy, 4, V_AM_C);
        gx_circle(g, 0, r * 0.80f, r * 0.17f, V_AM_C);
        break;
    }
    case SC_MK_SPARKLE: {
        float sc = 0.85f + 0.15f * sinf(t * 6.0f + r);
        if (!lite) gx_radial_blob(g, 0, 0, r * 2.2f, r * 2.2f, V_CY_G, 0.35f * a, true);
        g->st.alpha *= a;
        gx_star4(g, 0, 0, r * 1.1f * sc, 0, 0.14f, V_CY_C);
        break;
    }
    case SC_MK_CRACK: {
        const int n = 8;
        float px[9], py[9];
        float seed = len * 0.37f + m->x * 0.11f;
        for (int i = 0; i <= n; i++) {
            px[i] = len * (float)i / (float)n;
            py[i] = i ? (rndf(seed + (float)i * 12.9f) - 0.5f) * 10.0f : 0.0f;
        }
        visor_gl_poly(g, px, py, n + 1, 2.0f, 0.9f * a, V_CY_G, V_CY_C, lite);
        float bx[3] = { px[3], px[3] + len * 0.12f, px[3] + len * 0.20f };
        float by[3] = { py[3], py[3] + len * 0.14f, py[3] + len * 0.16f };
        visor_gl_poly(g, bx, by, 3, 1.4f, 0.7f * a, V_CY_G, V_CY_C, lite);
        break;
    }
    case SC_MK_STREAK:
    case SC_MK_RAY: {
        g->st.additive = true;
        g->st.alpha *= 0.65f * a;
        float vx[3] = { 0, len, 0 }, vy[3] = { -3.0f, 0, 3.0f };
        gx_poly(g, vx, vy, 3, V_CY_G);
        g->st.alpha *= 0.8f;
        float cx[3] = { 0, len * 0.85f, 0 }, cy[3] = { -1.4f, 0, 1.4f };
        gx_poly(g, cx, cy, 3, V_CY_C);
        break;
    }
    case SC_MK_PUFF:
        g->st.alpha *= 0.6f * a;
        gx_circle(g, -r * 0.5f, 0, r * 0.55f, V_CY_G);
        gx_circle(g,  r * 0.5f, 0, r * 0.55f, V_CY_G);
        gx_circle(g, 0, -r * 0.35f, r * 0.65f, V_CY_C);
        break;
    case SC_MK_BUBBLE:
        g->st.alpha *= 0.2f * a;
        gx_circle(g, 0, 0, r, V_CY_G);
        g->st.alpha = 0.85f * a;
        {
            float px[16], py[16];
            for (int i = 0; i < 16; i++) {
                float an = TAU * (float)i / 16.0f;
                px[i] = cosf(an) * r; py[i] = sinf(an) * r;
            }
            gx_stroke_poly(g, px, py, 16, 1.8f, V_CY_C, true);
        }
        break;
    case SC_MK_VEIN: {
        static const float SG[4][2] = { {1,1},{-1,1},{1,-1},{-1,-1} };
        for (int i = 0; i < 4; i++) {
            float sx = SG[i][0], sy = SG[i][1], ang = atan2f(-sy, -sx);
            float px[7], py[7];
            for (int j = 0; j < 7; j++) {
                float an = ang - PI / 3.0f + (2.0f * PI / 3.0f) * (float)j / 6.0f;
                px[j] = sx * r * 0.7f + cosf(an) * r * 0.6f;
                py[j] = sy * r * 0.7f + sinf(an) * r * 0.6f;
            }
            visor_gl_poly(g, px, py, 7, fmaxf(2.0f, r * 0.2f), a, V_RD_G, (rgb_t){ 255, 220, 220 }, lite);
        }
        break;
    }
    case SC_MK_GLOOM:
        g->st.alpha *= 0.75f * a;
        for (int i = 0; i < 5; i++) {
            float gx = ((float)i - 2.0f) * r * 0.42f;
            float gh = r * (1.5f + 0.6f * sinf((float)i * 2.3f + 1.0f));
            gx_taper(g, gx, 0, gx, gh, 3.2f, 1.2f, V_BL_G);
        }
        break;
    case SC_MK_SHADOW:
        gx_radial_blob(g, 0, 0, r * 1.25f, r * 0.25f, V_CY_G, 0.35f * a, true);
        break;
    case SC_MK_DOT:
        if (!lite) gx_radial_blob(g, 0, 0, r * 3.0f, r * 3.0f, V_CY_G, 0.50f * a, true);
        g->st.alpha *= a;
        gx_circle(g, 0, 0, fmaxf(1.2f, r * 0.6f), V_CY_C);
        break;
    default: break;
    }
    gx_pop(g);
}

static bool visor_is_pre(uint8_t k)
{
    return k == SC_MK_SHADOW || k == SC_MK_RAY || k == SC_MK_STREAK || k == SC_MK_BLUSH || k == SC_MK_GHOST;
}

static void draw_visor(uint16_t *fb, int W, int H, const sc_expr_t *E, bool lite)
{
    memset(fb, 0, (size_t)W * (size_t)H * sizeof(uint16_t));
    gx_t g;
    gx_init_fb(&g, fb, W, H);
    gx_set_viewport(&g, W, H);
    gx_translate(&g, E->cam_x, E->cam_y);
    float s = E->s > 0.05f ? E->s : 1.0f;

    /* Screen back & pre marks */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (!m->screen || (!m->back && !visor_is_pre(m->k))) continue;
        visor_mark(&g, m, E, E->t, lite);
    }

    /* Blit pre-baked visor glass band */
    visor_blit_band(fb, W, H, E);

    /* Face pass inside band */
    gx_push(&g);
    gx_translate(&g, 160.0f + E->x, 120.0f + E->y);
    gx_rotate(&g, E->rot);
    gx_scale(&g, s * E->sx, s * E->sy);

    /* Subtle idle scan sweep */
    if (!lite) {
        float sy = (fmodf(E->t * 0.3f, 1.5f) - 0.25f) * 2.0f * (float)V_BY * 1.2f - (float)V_BY;
        if (sy > -(float)V_BY + 10.0f && sy < (float)V_BY - 10.0f) {
            gx_push(&g);
            g.st.additive = true;
            g.st.alpha = 0.05f;
            gx_rect(&g, -(float)V_BX + 20.0f, sy - 7.0f, 2.0f * (V_BX - 20.0f), 14.0f, V_CY_G, V_CY_G, false);
            gx_pop(&g);
        }
    }

    /* Face-space pre marks (blush, ghost) */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (m->screen || (!m->back && !visor_is_pre(m->k))) continue;
        visor_mark(&g, m, E, E->t, lite);
    }

    float kk = E->clock.on ? cl(E->clock.k, 0.0f, 1.0f) : 1.0f;
    visor_eyes(&g, E, 1.0f, E->t, kk, lite);
    gx_push(&g);
    gx_translate(&g, 0.0f, 12.0f * (1.0f - kk)); /* lower mouth 12 px under digits during clock */
    visor_mouth(&g, &E->mouth, E->t, 1.0f, lite);
    gx_pop(&g);

    if (E->clock.on) {
        gx_push(&g);
        gx_translate(&g, -162.0f, -90.0f);
        draw_clock_digits_ex(&g, &E->clock, V_CY_C, visor_clock_cell);
        gx_pop(&g);
    }

    /* Face-space post marks */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (m->screen || m->back || visor_is_pre(m->k)) continue;
        visor_mark(&g, m, E, E->t, lite);
    }
    gx_pop(&g);

    /* Screen post marks */
    for (int i = 0; i < E->nmarks; i++) {
        const sc_mark_t *m = &E->marks[i];
        if (!m->screen || m->back || visor_is_pre(m->k)) continue;
        visor_mark(&g, m, E, E->t, lite);
    }

    float fl = cl(E->flash, 0.0f, 0.5f);
    if (fl > 0.005f) {
        int a = (int)(fl * 255.0f + 0.5f);
        for (int i = 0; i < W * H; i++) fb[i] = blend565(fb[i], C_WHITE, a);
    }
}

/* ============================================================================
 * Input validation & bounded geometry sanitization
 * ============================================================================ */
static bool sanitize_eye(const sc_eye_t *in, sc_eye_t *out)
{
    if (!isfinite(in->open) || !isfinite(in->spin) || !isfinite(in->w) ||
        !isfinite(in->sc) || !isfinite(in->dy)) return false;
    out->k = in->k;
    out->open = cl(in->open, 0.0f, 1.5f);
    out->spin = fmodf(in->spin, TAU);
    out->w = cl(in->w, 0.1f, 3.0f);
    out->sc = cl(in->sc, 0.0f, 3.0f);
    out->dy = cl(in->dy, -240.0f, 240.0f);
    return true;
}

static bool sanitize_expr(const sc_expr_t *in, sc_expr_t *out)
{
    if (in->nmarks < 0 || in->nmarks > SC_MAX_MARKS) return false;
    if (!isfinite(in->x) || !isfinite(in->y) || !isfinite(in->s) ||
        !isfinite(in->rot) || !isfinite(in->sx) || !isfinite(in->sy) ||
        !isfinite(in->persp) || !isfinite(in->look_x) || !isfinite(in->look_y) ||
        !isfinite(in->cam_x) || !isfinite(in->cam_y) || !isfinite(in->flash) ||
        !isfinite(in->bright) || !isfinite(in->t)) return false;
    if (!isfinite(in->mouth.open) || !isfinite(in->mouth.w) || !isfinite(in->mouth.ph)) return false;
    if (!isfinite(in->clock.k) || !isfinite(in->clock.roll)) return false;

    memset(out, 0, sizeof(*out));
    out->x = cl(in->x, -400.0f, 400.0f);
    out->y = cl(in->y, -400.0f, 400.0f);
    out->s = cl(in->s, 0.0f, 4.0f);
    out->rot = fmodf(in->rot, TAU);
    out->sx = cl(in->sx, 0.1f, 4.0f);
    out->sy = cl(in->sy, 0.1f, 4.0f);
    out->persp = cl(in->persp, -2.0f, 2.0f);
    out->look_x = cl(in->look_x, -2.0f, 2.0f);
    out->look_y = cl(in->look_y, -2.0f, 2.0f);
    if (!sanitize_eye(&in->eyeL, &out->eyeL)) return false;
    if (!sanitize_eye(&in->eyeR, &out->eyeR)) return false;
    out->mouth.k = in->mouth.k;
    out->mouth.open = cl(in->mouth.open, 0.0f, 2.0f);
    out->mouth.w = cl(in->mouth.w, 0.1f, 3.0f);
    out->mouth.ph = fmodf(in->mouth.ph, TAU);
    out->mouth.has_open = in->mouth.has_open;
    out->cam_x = cl(in->cam_x, -400.0f, 400.0f);
    out->cam_y = cl(in->cam_y, -400.0f, 400.0f);
    out->flash = cl(in->flash, 0.0f, 1.0f);
    out->bright = cl(in->bright, 0.0f, 1.0f);
    out->t = fmodf(fmaxf(0.0f, in->t), 3600.0f);
    out->clock.on = in->clock.on;
    out->clock.out = in->clock.out;
    out->clock.k = cl(in->clock.k, 0.0f, 1.0f);
    out->clock.roll = cl(in->clock.roll, 0.0f, 1.0f);
    for (int i = 0; i < 4; i++) out->clock.digits[i] = (uint8_t)(in->clock.digits[i] % 10);

    out->nmarks = in->nmarks;
    for (int i = 0; i < in->nmarks; i++) {
        const sc_mark_t *m = &in->marks[i];
        if (!isfinite(m->x) || !isfinite(m->y) || !isfinite(m->r) ||
            !isfinite(m->a) || !isfinite(m->rot) || !isfinite(m->len)) return false;
        sc_mark_t *om = &out->marks[i];
        om->k = m->k;
        om->screen = m->screen;
        om->back = m->back;
        om->x = cl(m->x, -640.0f, 640.0f);
        om->y = cl(m->y, -480.0f, 480.0f);
        om->r = cl(m->r, 0.0f, 320.0f);
        om->a = cl(m->a, 0.0f, 1.0f);
        om->rot = fmodf(m->rot, TAU);
        om->len = cl(m->len, 0.0f, 400.0f);
    }
    return true;
}

/* ============================================================================
 * Public entry point
 * ============================================================================ */
void sc_face_render(uint16_t *fb, int W, int H, int style, const sc_expr_t *E, bool lite)
{
    if (!fb || !E || W <= 0 || H <= 0) return;
    if (W > SC_FACE_MAX_W) W = SC_FACE_MAX_W;
    if (H > SC_FACE_MAX_H) H = SC_FACE_MAX_H;

    sc_expr_t clean;
    if (!sanitize_expr(E, &clean)) return;

    switch (style) {
    case SC_FACE_LED:    draw_led(fb, W, H, &clean, lite); break;
    case SC_FACE_KAWAII: draw_kawaii(fb, W, H, &clean, lite); break;
    case SC_FACE_VISOR:  draw_visor(fb, W, H, &clean, lite); break;
    default:               draw_plain(fb, W, H, &clean, lite); break;
    }

    /* Overall brightness scaling (e.g. OFF mode fade-out) */
    if (clean.bright < 0.995f) {
        int b = (int)(cl(clean.bright, 0.0f, 1.0f) * 255.0f + 0.5f);
        if (b <= 0) {
            memset(fb, 0, (size_t)W * (size_t)H * sizeof(uint16_t));
        } else {
            for (int i = 0; i < W * H; i++) {
                uint16_t px = fb[i];
                if (!px) continue;
                int r = ((((px >> 11) & 31) << 3) * b) >> 8;
                int gr = ((((px >> 5) & 63) << 2) * b) >> 8;
                int bl = (((px & 31) << 3) * b) >> 8;
                fb[i] = (uint16_t)(((r >> 3) << 11) | ((gr >> 2) << 5) | (bl >> 3));
            }
        }
    }
}
