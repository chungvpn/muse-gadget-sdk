#include "xb_command.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "cJSON.h"
#include "esp_log.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "xb_camera.h"
#include "xb_sd35.h"

static char *error_json(const char *id, const char *code, const char *detail)
{
    cJSON *o = cJSON_CreateObject();
    if (id) cJSON_AddStringToObject(o, "id", id);
    cJSON_AddBoolToObject(o, "ok", 0);
    cJSON_AddStringToObject(o, "error", code);
    if (detail) cJSON_AddStringToObject(o, "detail", detail);
    char *s = cJSON_PrintUnformatted(o);
    cJSON_Delete(o);
    return s;
}


/* v2.11 / Pickle fix: POST JPEG binary to photo gateway with 1 retry on
 * transient failure, 10s per-attempt timeout (never hangs the 20s turn
 * timer), and exact upload_ms logging. Returns JSON body (malloc'd,
 * caller frees) or NULL with *status set. */
static char *photo_upload_once(const xb_capture_result_t *r, int *status,
                               int *elapsed_ms_out)
{
    *status = 0;
    int64_t t0 = esp_timer_get_time();
#if defined(CONFIG_MUSE_XIAOBAI_PHOTO_URL)
    if (!CONFIG_MUSE_XIAOBAI_PHOTO_URL[0]) return NULL;
    esp_http_client_config_t cfg = {
        .url = CONFIG_MUSE_XIAOBAI_PHOTO_URL,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 10000,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    esp_http_client_handle_t http = esp_http_client_init(&cfg);
    if (!http) return NULL;
    esp_http_client_set_header(http, "Content-Type", "image/jpeg");
#if defined(CONFIG_MUSE_XIAOBAI_PHOTO_TOKEN)
    if (CONFIG_MUSE_XIAOBAI_PHOTO_TOKEN[0])
        esp_http_client_set_header(http, "Authorization",
                                   "Bearer " CONFIG_MUSE_XIAOBAI_PHOTO_TOKEN);
#endif
    char wh[16];
    snprintf(wh, sizeof(wh), "%d", r->width);
    esp_http_client_set_header(http, "X-Width", wh);
    snprintf(wh, sizeof(wh), "%d", r->height);
    esp_http_client_set_header(http, "X-Height", wh);
    char *resp = NULL;
    if (esp_http_client_open(http, (int)r->jpeg_len) == ESP_OK) {
        size_t sent = 0;
        bool write_ok = true;
        while (sent < r->jpeg_len) {
            int w = esp_http_client_write(http,
                                          (const char *)r->jpeg + sent,
                                          (int)(r->jpeg_len - sent));
            if (w <= 0) { write_ok = false; break; }
            sent += (size_t)w;
        }
        if (write_ok && esp_http_client_fetch_headers(http) >= 0) {
            *status = esp_http_client_get_status_code(http);
            if (*status == 200) {
                resp = malloc(1024);
                int total = 0, n;
                while (resp && total < 1023 &&
                       (n = esp_http_client_read(http, resp + total, 1023 - total)) > 0)
                    total += n;
                if (resp) resp[total] = '\0';
                if (total == 0) { free(resp); resp = NULL; }
            }
        }
    }
    esp_http_client_close(http);
    esp_http_client_cleanup(http);
    if (elapsed_ms_out)
        *elapsed_ms_out = (int)((esp_timer_get_time() - t0) / 1000);
    return resp;
#else
    (void)r;
    if (elapsed_ms_out) *elapsed_ms_out = 0;
    return NULL;
#endif
}

static char *photo_upload(const xb_capture_result_t *r, int *status,
                          int *upload_ms_out)
{
    int ms = 0;
    char *resp = photo_upload_once(r, status, &ms);
    if (!resp && (*status == 0 || *status >= 500)) {
        ESP_LOGW("xb_command", "photo_upload retry after http=%d (%d ms)", *status, ms);
        vTaskDelay(pdMS_TO_TICKS(250));
        int ms2 = 0;
        resp = photo_upload_once(r, status, &ms2);
        ms += ms2;
    }
    if (upload_ms_out) *upload_ms_out = ms;
    return resp;
}

char *xb_command_camera_capture(const char *json_in)
{
    cJSON *in = cJSON_Parse(json_in ? json_in : "{}");
    if (!in) return error_json(NULL, "INVALID_PARAM", "bad json");
    const cJSON *id_j = cJSON_GetObjectItem(in, "id");
    const char *id = cJSON_IsString(id_j) ? id_j->valuestring : NULL;

    xb_capture_params_t p = {
        .resolution = XB_RES_QVGA,   /* default stays QVGA (v2.8) */
        .jpeg_quality = 12,
        .warmup_frames = 4,
        .timeout_ms = 3000,
        .preview_ms = 10000,  /* Mason 2026-12-31: 10 s live preview
                                 before the shot; preview_ms:0 disables */
    };
    const cJSON *res = cJSON_GetObjectItem(in, "resolution");
    if (cJSON_IsString(res)) {
        if (strcmp(res->valuestring, "vga") == 0) p.resolution = XB_RES_VGA;
        else if (strcmp(res->valuestring, "cif") == 0) p.resolution = XB_RES_CIF;
        else if (strcmp(res->valuestring, "qvga") != 0) {
            char *e = error_json(id, "INVALID_PARAM", "resolution");
            cJSON_Delete(in);
            return e;
        }
    }
    const cJSON *q = cJSON_GetObjectItem(in, "quality");
    if (cJSON_IsNumber(q)) p.jpeg_quality = q->valueint;
    const cJSON *w = cJSON_GetObjectItem(in, "warmup_frames");
    if (cJSON_IsNumber(w)) p.warmup_frames = w->valueint;
    const cJSON *t = cJSON_GetObjectItem(in, "timeout_ms");
    if (cJSON_IsNumber(t)) p.timeout_ms = t->valueint;
    const cJSON *pv = cJSON_GetObjectItem(in, "preview_ms");
    if (cJSON_IsNumber(pv)) p.preview_ms = pv->valueint;
    const cJSON *save = cJSON_GetObjectItem(in, "save_to_sd");
    int save_to_sd = cJSON_IsTrue(save);

    xb_capture_result_t r;
    xb_cam_err_t rc = xb_camera_capture(&p, &r);
    if (rc != XB_CAM_OK) {
        char *e = error_json(id, xb_cam_err_str(rc), NULL);
        cJSON_Delete(in);
        return e;
    }

    if (r.jpeg_len > 256 * 1024) {
        xb_capture_result_free(&r);
        char *e = error_json(id, "IMAGE_TOO_LARGE", "jpeg exceeds 256KB device cap");
        cJSON_Delete(in);
        return e;
    }

    if (save_to_sd) {
        /* SD removed per Mason 2026-12-27: never mount, never touch
         * GPIO35/CS. Capture itself still succeeds when save_to_sd
         * is not requested. */
        xb_capture_result_free(&r);
        char *e = error_json(id, "SD_NOT_MOUNTED", "SD disabled");
        cJSON_Delete(in);
        return e;
    }

    int http_status = 0, upload_ms = 0;
    char *gw = photo_upload(&r, &http_status, &upload_ms);
    if (!gw) {
        xb_capture_result_free(&r);
        char detail[96];
        snprintf(detail, sizeof(detail),
                 "photo gateway upload failed http=%d (%d ms)", http_status, upload_ms);
        char *e = error_json(id, "PHOTO_UPLOAD_FAIL", detail);
        cJSON_Delete(in);
        return e;
    }
    cJSON *gwj = cJSON_Parse(gw);
    free(gw);
    const cJSON *path_j = gwj ? cJSON_GetObjectItem(gwj, "path") : NULL;
    const cJSON *sha_j = gwj ? cJSON_GetObjectItem(gwj, "sha256") : NULL;
    const cJSON *url_j = gwj ? cJSON_GetObjectItem(gwj, "url") : NULL;
    if (!cJSON_IsString(path_j)) {
        cJSON_Delete(gwj);
        xb_capture_result_free(&r);
        char *e = error_json(id, "PHOTO_UPLOAD_FAIL", "gateway reply missing path");
        cJSON_Delete(in);
        return e;
    }
    ESP_LOGI("xb_command", "camera.capture ok: %dx%d jpeg_len %u upload_ms %d saved %s",
             r.width, r.height, (unsigned)r.jpeg_len, upload_ms, path_j->valuestring);
    cJSON *o = cJSON_CreateObject();
    if (id) cJSON_AddStringToObject(o, "id", id);
    cJSON_AddBoolToObject(o, "ok", 1);
    cJSON_AddNumberToObject(o, "width", r.width);
    cJSON_AddNumberToObject(o, "height", r.height);
    cJSON_AddNumberToObject(o, "bytes", (double)r.jpeg_len);
    cJSON_AddNumberToObject(o, "capture_ms", (double)r.capture_ms);
    cJSON_AddNumberToObject(o, "encode_ms", (double)r.encode_ms);
    cJSON_AddNumberToObject(o, "upload_ms", (double)upload_ms);
    cJSON_AddNumberToObject(o, "timestamp_ms", (double)r.timestamp_ms);
    cJSON_AddBoolToObject(o, "preview_shown", r.preview_shown);
    cJSON_AddNumberToObject(o, "preview_frames", r.preview_frames);
    cJSON_AddNumberToObject(o, "preview_ms", (double)r.preview_ms);
    cJSON_AddStringToObject(o, "path", path_j->valuestring);
    if (cJSON_IsString(sha_j)) cJSON_AddStringToObject(o, "sha256", sha_j->valuestring);
    if (cJSON_IsString(url_j)) cJSON_AddStringToObject(o, "url", url_j->valuestring);
    cJSON_Delete(gwj);
    char *s = cJSON_PrintUnformatted(o);
    cJSON_Delete(o);
    xb_capture_result_free(&r);
    cJSON_Delete(in);
    return s;
}
