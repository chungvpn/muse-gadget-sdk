/* Xiaobai face: Pickle's expression pack (shared memory
 * xiaobai-anime-expressions; Case png_320x240, 6 frames, 161 KB),
 * made from Mason's reference sheet. Whole-face frames as given
 * (brows/blush included), pure-white background; muse_ui paints the
 * side bands the same white so the face fills the 320x240 panel.
 *
 * Canvas is 240x240 centred; frames are centre-cropped 240x240 at
 * panel resolution and drawn 1:1 (no grid upscale, no pixelation),
 * 256-colour palette + RLE, ~140 KB embedded total. Generator:
 * ~/workspace/xiaobai-face/gen_pickle_face.py. Framebuffer in PSRAM;
 * a frame is decoded only when the expression changes. */
#include "muse_pixel.h"
#include <math.h>
#include <string.h>
#include "esp_attr.h"
#include "xiaobai_face_pickle.h"

#define FB_W 240
#define FB_H 240
EXT_RAM_BSS_ATTR static uint16_t s_fb[FB_W * FB_H]; /* PSRAM, 115200 B */
static uint32_t s_bg;
static int s_size;
static int s_frame = -1;
static int s_mouth = -1; /* -1 = base frame's own mouth, else 0/1/2 */

/* Frame indices, matching gen_pickle_face.py NAMES order. */
enum { FR_IDLE = 0,   /* shocked: brown eyes, open mouth */
       FR_HAPPY = 1,  /* happy: smile */
       FR_LISTEN = 2, /* surprised: blue eyes */
       FR_THINK = 3,  /* relaxed: purple half-lidded */
       FR_ERROR = 4,  /* sad */
       FR_BLINK = 5 };/* winking */

void muse_pixel_set_background(uint32_t rgb) { s_bg = rgb & 0xffffff; }
uint32_t muse_pixel_accent(muse_mode_t mode)
{
    switch (mode) {
    case MUSE_MODE_LISTENING: return 0x3a7bd5;
    case MUSE_MODE_THINKING: return 0x8a5fd6;
    case MUSE_MODE_SPEAKING: return 0x2bb3a3;
    case MUSE_MODE_ERROR: return 0xd64545;
    default: return 0xf2c49b;
    }
}
uint32_t muse_pixel_working_accent(void) { return 0x8a5fd6; }
uint16_t muse_pixel_cell_rgb565(int x, int y)
{
    if (x < 0 || x >= MUSE_PX_W || y < 0 || y >= MUSE_PX_H) return 0;
    int fx = (x * FB_W) / MUSE_PX_W + FB_W / MUSE_PX_W / 2;
    int fy = (y * FB_H) / MUSE_PX_H + FB_H / MUSE_PX_H / 2;
    uint16_t c = s_fb[fy * FB_W + fx];
    /* Dirty-check only: tag mouth cells with the mouth state so a
     * closed/half/open switch always invalidates the mouth band,
     * even if no sampled pixel happens to change. */
    if (fx >= XB_MOUTH_X && fx < XB_MOUTH_X + XB_MOUTH_W &&
        fy >= XB_MOUTH_Y && fy < XB_MOUTH_Y + XB_MOUTH_H)
        c ^= (uint16_t)((s_mouth + 1) * 0x1111);
    return c;
}
void muse_pixel_set_size(int px)
{
    s_size = px < MUSE_PIXEL_MAX_PX ? px : MUSE_PIXEL_MAX_PX;
}
void muse_pixel_scale(uint16_t *dst, int stride_px, int x0, int x1, int y0, int y1)
{
    int size = s_size > 0 ? s_size : FB_W;
    for (int y = y0; y <= y1; y++, dst += stride_px) {
        int fy = y * FB_H / size;
        if (fy < 0) fy = 0;
        if (fy >= FB_H) fy = FB_H - 1;
        const uint16_t *row = &s_fb[fy * FB_W];
        if (size == FB_W) {
            memcpy(dst, row + x0, (size_t)(x1 - x0 + 1) * sizeof(uint16_t));
        } else {
            for (int x = x0; x <= x1; x++) {
                int fx = x * FB_W / size;
                if (fx < 0) fx = 0;
                if (fx >= FB_W) fx = FB_W - 1;
                dst[x - x0] = row[fx];
            }
        }
    }
}
static void decode_base(int frame)
{
    const uint16_t *pal = xb_face_pal[frame];
    const uint8_t *rle = xb_face_rle[frame];
    uint32_t len = xb_face_rle_len[frame];
    int pos = 0;
    for (uint32_t i = 0; i + 1 < len && pos < FB_W * FB_H; i += 2) {
        uint16_t c = pal[rle[i + 1]];
        for (int n = rle[i]; n > 0 && pos < FB_W * FB_H; n--)
            s_fb[pos++] = c;
    }
}

/* Pickle v2 lip-sync patch (panel x=116,y=158,88x44; canvas x=76). */
static void decode_mouth(int frame, int mouth)
{
    int idx = frame * XB_MOUTH_STATES + mouth;
    const uint16_t *pal = xb_mouth_pal[idx];
    const uint8_t *rle = xb_mouth_rle[idx];
    uint32_t len = xb_mouth_rle_len[idx];
    int pos = 0;
    for (uint32_t i = 0; i + 1 < len && pos < XB_MOUTH_W * XB_MOUTH_H;
         i += 2) {
        uint16_t c = pal[rle[i + 1]];
        for (int n = rle[i]; n > 0 && pos < XB_MOUTH_W * XB_MOUTH_H; n--, pos++)
            s_fb[(XB_MOUTH_Y + pos / XB_MOUTH_W) * FB_W +
                 XB_MOUTH_X + pos % XB_MOUTH_W] = c;
    }
}

static void show_frame(int frame, int mouth)
{
    if (frame == s_frame && mouth == s_mouth) return;
    if (frame != s_frame || (mouth < 0 && s_mouth >= 0))
        decode_base(frame); /* new expression, or restore own mouth */
    if (mouth >= 0)
        decode_mouth(frame, mouth);
    s_frame = frame;
    s_mouth = mouth;
}
void muse_pixel_render(const muse_pose_t *p)
{
    (void)s_bg;
    float ph = fmodf(p->t, 3.4f);
    bool blink = ph > 3.28f && p->mode != MUSE_MODE_LISTENING;
    int frame;
    int mouth = -1;
    if (blink) {
        frame = FR_BLINK;
    } else if (p->mode == MUSE_MODE_ERROR) {
        frame = FR_ERROR;
    } else if (p->mode == MUSE_MODE_LISTENING) {
        frame = FR_LISTEN;
    } else if (p->mode == MUSE_MODE_THINKING) {
        frame = FR_THINK;
    } else if (p->mode == MUSE_MODE_SPEAKING) {
        /* Lip-sync: keep the expression, switch only the mouth patch
         * (closed / half / open) by voice level. */
        frame = p->happy > 0.3f ? FR_HAPPY : FR_IDLE;
        mouth = p->level < 0.06f ? 0 : p->level < 0.30f ? 1 : 2;
    } else if (p->happy > 0.3f) {
        frame = FR_HAPPY;
    } else {
        frame = FR_IDLE;
    }
    show_frame(frame, mouth);
}
