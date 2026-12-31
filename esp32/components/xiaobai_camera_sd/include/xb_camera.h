#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    XB_CAM_OK = 0,
    XB_CAM_BUSY,
    XB_CAM_INIT_FAIL,
    XB_CAM_SCCB_NACK,
    XB_CAM_FRAME_TIMEOUT,
    XB_CAM_ENCODE_FAIL,
    XB_CAM_INVALID_PARAM,
    XB_CAM_NO_MEM,
    XB_CAM_TOO_LARGE,   /* jpeg still over the 256 KB device cap at worst quality */
} xb_cam_err_t;

typedef enum {
    XB_RES_QVGA = 0, /* 320x240 */
    XB_RES_CIF,      /* 400x296 */
    XB_RES_VGA,      /* 640x480 */
} xb_resolution_t;

typedef struct {
    /* I2C port already initialized by HAL for system I2C (GPIO11/12).
       -1 = let esp32-camera create its own SCCB bus (NOT recommended on
       CoreS3, where SCCB shares I2C_SYS with PMU/touch/IMU). */
    int sccb_i2c_port;
    /* v2.14: optional LVGL display lock hooks (board display_lock /
       display_unlock). Capture holds the lock across warmup + frame
       grab + snapshot so LVGL flush (SPI DMA + PSRAM draw traffic)
       cannot contend with camera DMA/memcpy mid-frame. NULL = no
       pause. lock(timeout_ms) returns false on timeout; capture
       then proceeds unlocked rather than failing. */
    bool (*display_lock)(int timeout_ms);
    void (*display_unlock)(void);
    /* v2.15 frozen preview: called after a successful encode, before
     * upload, with the snapshot RGB565 frame (big-endian/high byte
     * first, esp32-camera's default JPEG input order). The callback
     * copies what it shows; the snapshot is freed on return. Return
     * true if shown. NULL = no preview. */
    bool (*preview)(const uint8_t *rgb565, int width, int height);
    /* Live preview before capture (Mason 2026-12-31): called with each
     * preview frame while preview_ms runs, so the user can see whether
     * they are in frame before the shot. remaining_ms counts down to
     * the capture. The frame is only valid during the call; copy what
     * is shown. Return false to stop previewing early (capture still
     * proceeds). NULL = no live preview. */
    bool (*live_preview)(const uint8_t *rgb565, int width, int height,
                         int remaining_ms);
} xb_camera_config_t;

typedef struct {
    xb_resolution_t resolution;
    int jpeg_quality;    /* 1..63, lower = better (esp32-camera convention) */
    int warmup_frames;   /* 0..5, discarded before the real frame */
    int timeout_ms;      /* overall capture budget, 0 = default 3000 */
    int preview_ms;      /* live preview before the shot, 0 = none,
                            max 30000; frames shown via live_preview */
} xb_capture_params_t;

typedef struct {
    uint8_t *jpeg;       /* heap buffer, caller frees with xb_capture_result_free */
    size_t jpeg_len;
    int width;
    int height;
    int64_t capture_ms;  /* frame acquisition incl. warmup */
    int64_t encode_ms;   /* software JPEG encode */
    int64_t timestamp_ms;
    bool preview_shown;  /* v2.15: frozen preview was put on screen */
    int preview_frames;  /* live preview frames shown before the shot */
    int64_t preview_ms;  /* live preview wall time actually run */
} xb_capture_result_t;

esp_err_t xb_camera_init(const xb_camera_config_t *cfg);
esp_err_t xb_camera_deinit(void);
bool xb_camera_is_init(void);

/* Synchronous, single-flight: concurrent call returns XB_CAM_BUSY. */
xb_cam_err_t xb_camera_capture(const xb_capture_params_t *params,
                               xb_capture_result_t *out);
void xb_capture_result_free(xb_capture_result_t *r);
const char *xb_cam_err_str(xb_cam_err_t e);

#ifdef __cplusplus
}
#endif
