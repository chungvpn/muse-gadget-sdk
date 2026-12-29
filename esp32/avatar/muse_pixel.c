/* Xiaobai face v2.9: Mason image-427b0114.png expression sheet as the base art.
 * Bottom-right brown eyes + open mouth, top-right smile, cropped tight
 * (no brows/blush/hair) into xiaobai_face_ref.h sprites with alpha over
 * skin. Layered: eyes (blink swaps in lid arcs), mouth (open sprite
 * vertically scaled by live audio level). 64x64 grid, canvas = panel
 * height 240 centred on 320x240, caption band bottom 20 px untouched;
 * mouth lower edge grid 49 = 184 px, clear of caption top 218 px. */
#include "muse_pixel.h"
#include <math.h>
#include <string.h>
#include "esp_attr.h"
#include "xiaobai_face_ref.h"

#define W MUSE_PX_W
#define H MUSE_PX_H
#define SKIN565 0xFF18 /* 0xffe3c2 */
EXT_RAM_BSS_ATTR static uint16_t s_fb[W * H]; /* PSRAM */
static uint32_t s_bg;
static int s_size;
EXT_RAM_BSS_ATTR static uint8_t s_map[MUSE_PIXEL_MAX_PX];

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
    if (x < 0 || x >= W || y < 0 || y >= H) return 0;
    return s_fb[y * W + x];
}
void muse_pixel_set_size(int px)
{
    s_size = px < MUSE_PIXEL_MAX_PX ? px : MUSE_PIXEL_MAX_PX;
    for (int i = 0; i < s_size; i++) s_map[i] = (uint8_t)(i * W / (s_size ? s_size : 1));
}
void muse_pixel_scale(uint16_t *dst, int stride_px, int x0, int x1, int y0, int y1)
{
    int last = s_size > 0 ? s_size - 1 : 0;
    for (int y = y0; y <= y1; y++, dst += stride_px)
        for (int x = x0; x <= x1; x++)
            dst[x - x0] = muse_pixel_cell_rgb565(s_map[x < last ? x : last],
                                                 s_map[y < last ? y : last]);
}
/* Alpha-blit a sprite; out_h rows sampled nearest from src_h (mouth). */
static void blit(const uint16_t *rgb, const uint8_t *a, int sw, int sh,
                 int x0, int y0, int out_h)
{
    if (out_h < 1) out_h = 1;
    for (int y = 0; y < out_h; y++) {
        int sy = y * sh / out_h, dy = y0 + y;
        if (dy < 0 || dy >= H) continue;
        for (int x = 0; x < sw; x++) {
            int dx = x0 + x;
            if (dx < 0 || dx >= W) continue;
            int al = a[sy * sw + x];
            if (!al) continue;
            uint16_t fg = rgb[sy * sw + x], bg = s_fb[dy * W + dx];
            int r = (((fg >> 11) & 31) * al + ((bg >> 11) & 31) * (255 - al)) / 255;
            int g = (((fg >> 5) & 63) * al + ((bg >> 5) & 63) * (255 - al)) / 255;
            int b = ((fg & 31) * al + (bg & 31) * (255 - al)) / 255;
            s_fb[dy * W + dx] = (uint16_t)((r << 11) | (g << 5) | b);
        }
    }
}
void muse_pixel_render(const muse_pose_t *p)
{
    (void)s_bg;
    for (int i = 0; i < W * H; i++) s_fb[i] = SKIN565;
    float ph = fmodf(p->t, 3.4f);
    bool blink = ph > 3.28f && p->mode != MUSE_MODE_LISTENING;
    /* Expression per mode, all cropped from the same sheet. */
    if (blink) {
        blit(XB_BLINK_L, XB_BLINK_L_A, XB_BLINK_L_W, XB_BLINK_L_H, 5, 18, XB_BLINK_L_H);
        blit(XB_BLINK_R, XB_BLINK_R_A, XB_BLINK_R_W, XB_BLINK_R_H, 35, 18, XB_BLINK_R_H);
    } else if (p->mode == MUSE_MODE_ERROR) {
        blit(XB_SAD_L, XB_SAD_L_A, XB_SAD_L_W, XB_SAD_L_H, 5, 13, XB_SAD_L_H);
        blit(XB_SAD_R, XB_SAD_R_A, XB_SAD_R_W, XB_SAD_R_H, 35, 13, XB_SAD_R_H);
    } else if (p->mode == MUSE_MODE_LISTENING) {
        blit(XB_LISTEN_L, XB_LISTEN_L_A, XB_LISTEN_L_W, XB_LISTEN_L_H, 5, 13, XB_LISTEN_L_H);
        blit(XB_LISTEN_R, XB_LISTEN_R_A, XB_LISTEN_R_W, XB_LISTEN_R_H, 35, 13, XB_LISTEN_R_H);
    } else if (p->mode == MUSE_MODE_THINKING) {
        blit(XB_THINK_L, XB_THINK_L_A, XB_THINK_L_W, XB_THINK_L_H, 5, 13, XB_THINK_L_H);
        blit(XB_THINK_R, XB_THINK_R_A, XB_THINK_R_W, XB_THINK_R_H, 35, 13, XB_THINK_R_H);
    } else if (p->happy > 0.3f) {
        blit(XB_HAPPY_L, XB_HAPPY_L_A, XB_HAPPY_L_W, XB_HAPPY_L_H, 5, 13, XB_HAPPY_L_H);
        blit(XB_HAPPY_R, XB_HAPPY_R_A, XB_HAPPY_R_W, XB_HAPPY_R_H, 35, 13, XB_HAPPY_R_H);
    } else {
        blit(XB_IDLE_L, XB_IDLE_L_A, XB_IDLE_L_W, XB_IDLE_L_H, 5, 13, XB_IDLE_L_H);
        blit(XB_IDLE_R, XB_IDLE_R_A, XB_IDLE_R_W, XB_IDLE_R_H, 35, 13, XB_IDLE_R_H);
    }
    float lvl = p->mode == MUSE_MODE_SPEAKING ? p->level : 0.0f;
    if (lvl > 1.0f) lvl = 1.0f;
    if (p->mode == MUSE_MODE_ERROR) {
        blit(XB_MOUTH_SAD, XB_MOUTH_SAD_A, XB_MOUTH_SAD_W, XB_MOUTH_SAD_H, 24, 44, XB_MOUTH_SAD_H);
    } else if (p->mode == MUSE_MODE_SPEAKING && lvl > 0.08f) {
        int out_h = 3 + (int)(lvl * 4.0f); /* 3..7 rows by level */
        blit(XB_MOUTH_OPEN, XB_MOUTH_OPEN_A, XB_MOUTH_OPEN_W, XB_MOUTH_OPEN_H,
             23, 49 - out_h, out_h);
    } else if (p->mode == MUSE_MODE_LISTENING || p->mode == MUSE_MODE_THINKING) {
        blit(XB_MOUTH_SMALL, XB_MOUTH_SMALL_A, XB_MOUTH_SMALL_W, XB_MOUTH_SMALL_H,
             28, 46, XB_MOUTH_SMALL_H);
    } else {
        blit(XB_MOUTH_SMILE, XB_MOUTH_SMILE_A, XB_MOUTH_SMILE_W,
             XB_MOUTH_SMILE_H, 24, 44, XB_MOUTH_SMILE_H);
    }
}
