#include "xb_camera.h"
#include <stdlib.h>
#include <string.h>
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "img_converters.h"   /* frame2jpg_cb: frame2jpg's fixed 128 KB buffer truncates VGA (v2.8) */
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "bsp/m5stack_core_s3.h" /* bsp_feature_enable(BSP_FEATURE_CAMERA) */
#include "driver/i2c_master.h"   /* GC0308 SCCB probe log (0x21) */

static const char *TAG = "xb_camera";
static SemaphoreHandle_t s_mutex;
static bool s_init;
static xb_resolution_t s_current_res = XB_RES_QVGA;
static int s_sccb_port = 1;
static bool (*s_display_lock)(int timeout_ms);
static void (*s_display_unlock)(void);
static bool (*s_preview)(const uint8_t *rgb565, int width, int height);
static bool (*s_live_preview)(const uint8_t *rgb565, int width, int height,
                              int remaining_ms);

/* v2.8 jpeg sizing: re-encode at worse quality until the jpeg fits the
 * 90 KB target (base64 then stays near 120 KB on the wire); the hard
 * device cap stays 256 KB, over which capture fails explicitly instead
 * of returning a truncated image. */
#define XB_JPEG_TARGET_BYTES (90 * 1024)
#define XB_JPEG_MAX_BYTES (256 * 1024)
#define XB_MIN_WARMUP_FRAMES 4   /* discard 4-5 frames before the real one */

static framesize_t to_framesize(xb_resolution_t r)
{
    switch (r) {
    case XB_RES_CIF: return FRAMESIZE_CIF;
    case XB_RES_VGA: return FRAMESIZE_VGA;
    case XB_RES_QVGA:
    default: return FRAMESIZE_QVGA;
    }
}

/* frame2jpg quality is 0..100, higher = better.
   Our API quality is 1..63, lower = better. Map linearly. */
static int map_quality(int q)
{
    if (q < 1) q = 1;
    if (q > 63) q = 63;
    return 100 - (q - 1) * 100 / 62;
}

/* Init at one resolution. esp32-camera sizes its frame buffers and DMA
 * receive length from the init frame_size only (cam_hal cam_config):
 * changing the sensor's framesize afterwards (the v2.7 VGA path) left
 * QVGA-sized buffers under a VGA sensor, so frame2jpg read 640x480x2
 * bytes out of a 320x240x2 buffer. A resolution change therefore goes
 * through deinit + init here, never sensor set_framesize alone.
 * SCCB deinit on the shared BSP bus only removes the camera's I2C
 * device (sccb-ng: the port is not owned), so touch/PMU keep working. */
static esp_err_t init_at(xb_resolution_t res)
{
    camera_config_t c = {
        .pin_pwdn = -1,
        .pin_reset = -1,
        .pin_xclk = -1,
        .pin_sccb_sda = -1, /* v2.6: share BSP I2C bus (port 1); naming
                               GPIO12/11 made esp32-camera install its own
                               SCCB driver on the BSP-owned bus and init
                               failed on device (camera init failed) */
        .pin_sccb_scl = -1,
        .pin_d7 = 47, .pin_d6 = 48, .pin_d5 = 16, .pin_d4 = 15,
        .pin_d3 = 42, .pin_d2 = 41, .pin_d1 = 40, .pin_d0 = 39,
        .pin_vsync = 46,
        .pin_href = 38,
        .pin_pclk = 45,
        /* No XCLK pin on this board (BSP_CAMERA_GPIO_XCLK is NC): the
         * sensor runs from its own clock, so xclk_freq_hz only tells the
         * sensor driver what to assume -- lowering it would not slow
         * the real PCLK (v2.8 tearing review). */
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_RGB565, /* GC0308 has no HW JPEG */
        .frame_size = to_framesize(res),
        .jpeg_quality = 12,
        /* v2.13 tearing fix: fb_count 1 + GRAB_WHEN_EMPTY.
         * Evidence: v2.8-v2.12 (fb_count 3 + GRAB_LATEST) still tore
         * on device (2026-12-28 13:49 capture, lower third displaced).
         * GRAB_LATEST keeps DMA continuously cycling through buffers;
         * with PSRAM DMA the buffer handed out can be re-entered by
         * DMA while frame2jpg_cb is still reading it (encode takes
         * ~80ms, a frame period is far shorter), splicing two frames
         * at a horizontal seam. With a single buffer + WHEN_EMPTY,
         * DMA only fills the buffer while it is empty (returned), so
         * a checked-out frame is never written under the reader.
         * Capture additionally snapshots the frame to private PSRAM
         * and returns the fb before encoding (see xb_camera_capture),
         * so encode time no longer holds the only buffer either.
         * Cost: warmup discards are serial frame waits; still fine
         * for single-shot capture. PSRAM cost drops to 1 frame. */
        .fb_count = 1,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
        .sccb_i2c_port = s_sccb_port, /* BSP I2C_SYS */
    };
    /* v2.6: camera rail (AXP2101 ALDO3 3.3V + IO expander enable) is off
     * until BSP_FEATURE_CAMERA; without it GC0308 never ACKs SCCB. */
    esp_err_t err = bsp_feature_enable(BSP_FEATURE_CAMERA, true);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bsp_feature_enable(CAMERA) failed: %s", esp_err_to_name(err));
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(100)); /* rail settle before SCCB probe */
    /* v2.7 diagnostic: probe GC0308 SCCB address 0x21 on the BSP bus
     * (new i2c_master driver, CONFIG_BSP_I2C_NUM=1, SDA12/SCL11) before
     * esp_camera_init, so the serial log separates "sensor does not ACK"
     * (rail/wiring) from later DMA/buffer failures. Log only; init
     * proceeds either way and its own error is what returns. */
    {
        i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
        esp_err_t probe = bus ? i2c_master_probe(bus, 0x21, 100)
                              : ESP_ERR_INVALID_STATE;
        ESP_LOGI(TAG, "GC0308 SCCB probe 0x21 on BSP I2C port %d: %s (0x%x)",
                 c.sccb_i2c_port, esp_err_to_name(probe), probe);
    }
    /* v2.14 internal DMA staging (reverses v2.7 PSRAM DMA).
     * v2.13 fb1+WHEN_EMPTY+snapshot still tore (004, band y107-134),
     * so the splice is inside the fb before snapshot: RGB565 DMA
     * straight into PSRAM under Wi-Fi/LVGL load loses data
     * (esp32-camera README warning), and PSRAM mode enables no
     * in_suc_eof, so no per-half integrity count exists.
     * With PSRAM DMA off: DMA -> internal ring -> cam_task memcpy
     * per EOF half-buffer into the PSRAM fb; VSYNC checks
     * fb.len == fb_size and drops short frames (FB-SIZE).
     * Ring size from CONFIG_CAMERA_DMA_BUFFER_SIZE_MAX=8192
     * (overlay): ll_cam_calc_rgb_dma rounds to whole halves,
     * QVGA/VGA ring = 7680B, CIF = 5632B, MALLOC_CAP_DMA.
     * Cap 32768 would need 30720B contiguous; heartbeat largest
     * internal/DMA block is ~21K, so it cannot allocate (v2.6
     * ESP_FAIL was exactly that 32 KB default). Log heap first so
     * a staging alloc failure is diagnosable from the serial log. */
    esp_camera_set_psram_mode(false);
    ESP_LOGI(TAG, "internal DMA staging: psram_dma=%d cap=%d heap int free=%u largest=%u dma free=%u largest=%u",
             (int)esp_camera_get_psram_mode(),
#ifdef CONFIG_CAMERA_DMA_BUFFER_SIZE_MAX
             CONFIG_CAMERA_DMA_BUFFER_SIZE_MAX,
#else
             -1,
#endif
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA));
    err = esp_camera_init(&c);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: %s (0x%x)", esp_err_to_name(err), err);
        bsp_feature_enable(BSP_FEATURE_CAMERA, false);
        return err;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        ESP_LOGI(TAG, "sensor PID=0x%02x VER=0x%02x", s->id.PID, s->id.VER);
        /* v2.14 PCLK divider: GC0308 PCLK_DIV reg 0x28 bits[6:4].
         * esp32-camera's gc0308 reset() sets value 1 only on
         * classic ESP32 ("ensure pclk <= 15MHz"); on S3 it stays
         * at the default-regs value 0x00, i.e. fastest PCLK.
         * Slowing PCLK widens the internal ring's overwrite
         * window (7680B) and cuts DVP/PSRAM bandwidth pressure.
         * Applied here in init_at, so every reinit (resolution
         * change deinit+init) reapplies it. Page 0 select first,
         * readback logged; failure is logged, not fatal, so a
         * sensor variant without the reg still captures. */
        if (s->set_reg && s->get_reg) {
            int before = s->get_reg(s, 0x28, 0xff);
            s->set_reg(s, 0xfe, 0xff, 0x00); /* page 0 */
            int wrc = s->set_reg(s, 0x28, 0x70, 1 << 4);
            int after = s->get_reg(s, 0x28, 0xff);
            ESP_LOGI(TAG, "GC0308 PCLK_DIV 0x28 bits6:4=1: before=0x%02x write_rc=%d readback=0x%02x",
                     before, wrc, after);
        } else {
            ESP_LOGW(TAG, "sensor set_reg/get_reg unavailable, PCLK_DIV not applied");
        }
    }
    s_current_res = res;
    s_init = true;
    ESP_LOGI(TAG, "camera init ok: res %d, fb_count 1, GRAB_WHEN_EMPTY, internal DMA staging psram_dma=%d",
             (int)res, (int)esp_camera_get_psram_mode());
    return ESP_OK;
}

esp_err_t xb_camera_init(const xb_camera_config_t *cfg)
{
    if (cfg) {   /* hooks refresh even when already init (v2.15 preview) */
        s_display_lock = cfg->display_lock;
        s_display_unlock = cfg->display_unlock;
        s_preview = cfg->preview;
        s_live_preview = cfg->live_preview;
    }
    if (s_init) return ESP_OK;
    if (!s_mutex) {
        s_mutex = xSemaphoreCreateMutex();
        if (!s_mutex) return ESP_ERR_NO_MEM;
    }
    if (cfg) {
        s_sccb_port = cfg->sccb_i2c_port;
        s_display_lock = cfg->display_lock;
        s_display_unlock = cfg->display_unlock;
        s_preview = cfg->preview;
        s_live_preview = cfg->live_preview;
    }
    return init_at(XB_RES_QVGA);   /* QVGA stays the default */
}

esp_err_t xb_camera_deinit(void)
{
    if (!s_init) return ESP_OK;
    esp_err_t err = esp_camera_deinit();
    if (err == ESP_OK) {
        s_init = false;
        bsp_feature_enable(BSP_FEATURE_CAMERA, false); /* rail off */
    }
    return err;
}

bool xb_camera_is_init(void) { return s_init; }

/* JPEG sink for frame2jpg_cb. frame2jpg (fmt2jpg) encodes into a fixed
 * 128 KB buffer and its memory_stream silently truncates overflow,
 * returning success with out_len exactly 131072 -- the v2.7 VGA
 * truncation. The callback path has no such cap: this sink stores up
 * to the 256 KB device cap and counts every byte the encoder emits,
 * so an over-cap image is detected and reported, never truncated. */
typedef struct {
    uint8_t *buf;
    size_t cap;
    size_t total;   /* bytes emitted, including any past cap */
} jpg_sink_t;

static size_t jpg_sink_cb(void *arg, size_t index, const void *data, size_t len)
{
    jpg_sink_t *s = arg;
    (void)index;
    if (data && len) {
        if (s->total < s->cap) {
            size_t room = s->cap - s->total;
            memcpy(s->buf + s->total, data, len < room ? len : room);
        }
        s->total += len;
    }
    return len;
}

/* Encode fb at quality q (1..63, lower = better), degrading quality
 * in steps while the jpeg exceeds the 90 KB target. On success
 * out->jpeg owns a PSRAM buffer of out->jpeg_len bytes. */
static xb_cam_err_t encode_jpeg(camera_fb_t *fb, int quality,
                                xb_capture_result_t *out)
{
    uint8_t *buf = heap_caps_malloc(XB_JPEG_MAX_BYTES,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) return XB_CAM_NO_MEM;
    int q = quality;
    for (;;) {
        jpg_sink_t sink = { .buf = buf, .cap = XB_JPEG_MAX_BYTES, .total = 0 };
        if (!frame2jpg_cb(fb, map_quality(q), jpg_sink_cb, &sink)) {
            free(buf);
            return XB_CAM_ENCODE_FAIL;
        }
        ESP_LOGI(TAG, "jpeg encode: %dx%d quality %d -> %u bytes",
                 fb->width, fb->height, q, (unsigned)sink.total);
        if (sink.total <= XB_JPEG_TARGET_BYTES || q >= 63) {
            if (sink.total > XB_JPEG_MAX_BYTES) {
                free(buf);
                return XB_CAM_TOO_LARGE;
            }
            out->jpeg = buf;
            out->jpeg_len = sink.total;
            return XB_CAM_OK;
        }
        q = q + 12 > 63 ? 63 : q + 12;   /* worse quality, smaller file */
    }
}

xb_cam_err_t xb_camera_capture(const xb_capture_params_t *params,
                               xb_capture_result_t *out)
{
    if (!params || !out) return XB_CAM_INVALID_PARAM;
    memset(out, 0, sizeof(*out));
    if (params->jpeg_quality < 1 || params->jpeg_quality > 63 ||
        params->warmup_frames < 0 || params->warmup_frames > 5 ||
        params->preview_ms < 0 || params->preview_ms > 30000) {
        return XB_CAM_INVALID_PARAM;
    }
    if (!s_init) return XB_CAM_INIT_FAIL;
    if (xSemaphoreTake(s_mutex, 0) != pdTRUE) return XB_CAM_BUSY;

    xb_cam_err_t rc = XB_CAM_OK;
    camera_fb_t *fb = NULL;
    int64_t t0 = esp_timer_get_time();

    /* v2.14 LVGL flush pause: hold the board display lock across
     * reinit + warmup + frame grab + snapshot (~200ms class), so
     * LVGL's flush (SPI DMA, draw-buffer traffic, avatar redraw)
     * cannot contend with camera DMA ring memcpy mid-frame.
     * Released before JPEG encode (snapshot is private PSRAM, no
     * DMA window left) and on every error path via done:.
     * Lock timeout is non-fatal: capture proceeds unlocked and
     * logs it, rather than failing the photo. */
    bool display_locked = false;
    if (s_display_lock && s_display_unlock) {
        display_locked = s_display_lock(200);
        ESP_LOGI(TAG, "LVGL flush pause: display_lock %s",
                 display_locked ? "held" : "timeout, proceeding unlocked");
    }

    if (params->resolution != s_current_res) {
        /* Full reinit at the new size (see init_at): sensor-only
         * set_framesize desyncs fb size from sensor output. */
        ESP_LOGI(TAG, "resolution change %d -> %d: reinit",
                 (int)s_current_res, (int)params->resolution);
        if (xb_camera_deinit() != ESP_OK ||
            init_at(params->resolution) != ESP_OK) {
            rc = XB_CAM_INIT_FAIL;
            goto done;
        }
    }

    /* Live preview (Mason 2026-12-31): show the camera view for
     * preview_ms before taking the shot, so the user can confirm
     * they are in frame. The display lock is RELEASED for the whole
     * preview -- holding it would freeze LVGL flush and the preview
     * would never reach the panel. Preview frames may tear under
     * DMA/LVGL contention; that is cosmetic here. The real frame
     * below re-acquires the lock and discards warmup frames, so the
     * captured photo keeps the v2.14 tearing protection.
     * Throttled to ~8 fps (external review 2026-12-31: 5-8 fps is
     * plenty to check framing): a full-panel LVGL flush per frame is the
     * bottleneck, and faster only burns SPI/PSRAM bandwidth.
     * No extra frame buffer: frames are shown straight from the
     * single camera fb and returned immediately. */
    if (params->preview_ms > 0 && s_live_preview) {
        if (display_locked) {
            s_display_unlock();
            display_locked = false;
        }
        int64_t pv_t0 = esp_timer_get_time();
        int64_t deadline = pv_t0 + (int64_t)params->preview_ms * 1000;
        int frames = 0;
        ESP_LOGI(TAG, "live preview %d ms start, heap int free=%u psram free=%u",
                 params->preview_ms,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        while (esp_timer_get_time() < deadline) {
            int64_t frame_t0 = esp_timer_get_time();
            camera_fb_t *pfb = esp_camera_fb_get();
            if (!pfb) {
                ESP_LOGW(TAG, "live preview frame timeout, stopping preview");
                break;
            }
            int remaining = (int)((deadline - esp_timer_get_time()) / 1000);
            bool keep = true;
            if (pfb->len >= (size_t)pfb->width * pfb->height * 2) {
                keep = s_live_preview(pfb->buf, pfb->width, pfb->height,
                                      remaining > 0 ? remaining : 0);
                frames++;
            }
            esp_camera_fb_return(pfb);
            if (!keep) break;
            /* ~8 fps cap */
            int64_t spent_ms = (esp_timer_get_time() - frame_t0) / 1000;
            if (spent_ms < 125)
                vTaskDelay(pdMS_TO_TICKS((uint32_t)(125 - spent_ms)));
        }
        out->preview_frames = frames;
        out->preview_ms = (esp_timer_get_time() - pv_t0) / 1000;
        ESP_LOGI(TAG, "live preview done: %d frames in %lld ms (%.1f fps), heap int free=%u psram free=%u",
                 frames, (long long)out->preview_ms,
                 out->preview_ms ? frames * 1000.0 / (double)out->preview_ms : 0.0,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        /* Re-acquire the flush pause for warmup + real frame grab. */
        if (s_display_lock && s_display_unlock) {
            display_locked = s_display_lock(200);
            ESP_LOGI(TAG, "LVGL flush pause after preview: %s",
                     display_locked ? "held" : "timeout, proceeding unlocked");
        }
        t0 = esp_timer_get_time();  /* capture_ms excludes preview */
    }

    /* Warmup: at least 4 frames discarded (exposure settles) even if
     * the caller asked for fewer. With fb_count 1 + WHEN_EMPTY each
     * discard waits for a fresh complete frame. */
    /* After a live preview the sensor has been running for seconds
     * and exposure is settled, but still discard at least 1 frame:
     * the first frame after re-acquiring the flush pause can be torn
     * (review 2026-12-31). Without preview, keep at-least-4. */
    int warmup = out->preview_frames > 0 ? 1
        : params->warmup_frames < XB_MIN_WARMUP_FRAMES
        ? XB_MIN_WARMUP_FRAMES : params->warmup_frames;
    for (int i = 0; i < warmup; i++) {
        fb = esp_camera_fb_get();
        if (!fb) { rc = XB_CAM_FRAME_TIMEOUT; goto done; }
        esp_camera_fb_return(fb);
        fb = NULL;
    }

    /* Take a frame and check it is whole: fb->len must cover the full
     * RGB565 image. A short frame is discarded and retried, never
     * encoded as if complete. (v2.14 internal staging: cam_task
     * memcpy's DMA halves into the PSRAM fb on CPU, so the fb is
     * cache-coherent for the snapshot copy; no msync needed. The
     * driver also drops short frames itself in this mode.) */
    for (int attempt = 0; attempt < 3 && !fb; attempt++) {
        camera_fb_t *cand = esp_camera_fb_get();
        if (!cand) { rc = XB_CAM_FRAME_TIMEOUT; goto done; }
        size_t expect = (size_t)cand->width * cand->height * 2;
        if (cand->len >= expect) {
            fb = cand;
        } else {
            ESP_LOGW(TAG, "short frame discarded: len %u < %u (%dx%d)",
                     (unsigned)cand->len, (unsigned)expect,
                     cand->width, cand->height);
            esp_camera_fb_return(cand);
        }
    }
    if (!fb) { rc = XB_CAM_FRAME_TIMEOUT; goto done; }
    out->capture_ms = (esp_timer_get_time() - t0) / 1000;
    out->width = fb->width;
    out->height = fb->height;
    ESP_LOGI(TAG, "frame: %dx%d len %u, warmup %d",
             fb->width, fb->height, (unsigned)fb->len, warmup);

    /* v2.13 snapshot encode: copy the checked-out frame to private
     * PSRAM and return the fb BEFORE encoding. Encode (~80ms) then
     * reads only memory DMA can never touch, and the single buffer
     * is free for the next frame immediately. Together with
     * fb_count 1 + WHEN_EMPTY this removes both tearing windows:
     * DMA writing under the reader, and a long-held buffer. */
    size_t snap_len = (size_t)fb->width * fb->height * 2;
    uint8_t *snap = heap_caps_malloc(snap_len,
                                     MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!snap) { rc = XB_CAM_NO_MEM; goto done; }
    memcpy(snap, fb->buf, snap_len);
    camera_fb_t snap_fb = *fb;
    snap_fb.buf = snap;
    snap_fb.len = snap_len;
    esp_camera_fb_return(fb);
    fb = NULL;
    ESP_LOGI(TAG, "snapshot: %u bytes copied, fb returned before encode",
             (unsigned)snap_len);
    if (display_locked) {
        s_display_unlock();
        display_locked = false;
        ESP_LOGI(TAG, "LVGL flush pause: released before encode, held %lld ms",
                 (long long)((esp_timer_get_time() - t0) / 1000));
    }

    int64_t t1 = esp_timer_get_time();
    rc = encode_jpeg(&snap_fb, params->jpeg_quality, out);
    if (rc == XB_CAM_OK && s_preview) {
        /* Frozen preview from the private snapshot: capture DMA is
         * already done and the fb returned, so LVGL redraw now cannot
         * tear the captured frame. Shown before upload so the user
         * sees the object while the JPEG is still on its way. */
        out->preview_shown = s_preview(snap, snap_fb.width, snap_fb.height);
        ESP_LOGI(TAG, "frozen preview %s (%dx%d)",
                 out->preview_shown ? "shown" : "not shown",
                 snap_fb.width, snap_fb.height);
    }
    free(snap);
    if (rc != XB_CAM_OK) goto done;
    out->encode_ms = (esp_timer_get_time() - t1) / 1000;
    out->timestamp_ms = esp_timer_get_time() / 1000;

done:
    if (display_locked) s_display_unlock();
    if (fb) esp_camera_fb_return(fb);
    if (rc != XB_CAM_OK && out->jpeg) {
        free(out->jpeg);
        out->jpeg = NULL;
        out->jpeg_len = 0;
    }
    xSemaphoreGive(s_mutex);
    return rc;
}

void xb_capture_result_free(xb_capture_result_t *r)
{
    if (!r) return;
    free(r->jpeg);
    r->jpeg = NULL;
    r->jpeg_len = 0;
}

const char *xb_cam_err_str(xb_cam_err_t e)
{
    switch (e) {
    case XB_CAM_OK: return "OK";
    case XB_CAM_BUSY: return "BUSY";
    case XB_CAM_INIT_FAIL: return "CAM_INIT_FAIL";
    case XB_CAM_SCCB_NACK: return "SCCB_NACK";
    case XB_CAM_FRAME_TIMEOUT: return "FRAME_TIMEOUT";
    case XB_CAM_ENCODE_FAIL: return "ENCODE_FAIL";
    case XB_CAM_INVALID_PARAM: return "INVALID_PARAM";
    case XB_CAM_NO_MEM: return "NO_MEM";
    case XB_CAM_TOO_LARGE: return "IMAGE_TOO_LARGE";
    }
    return "UNKNOWN";
}
