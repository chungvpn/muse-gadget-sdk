/*
 * Xiaobai v1 TTS provider: see muse_tts_edgetts.h.
 *
 * One request at a time. start()/read()/state()/cancel() run on the chat
 * session task and never block; a worker task does the HTTPS POST and
 * streams MP3 into a PSRAM ring buffer that read() drains. A generation
 * counter invalidates the previous request on start()/cancel(), so stale
 * bytes are never returned (muse_tts.h contract). Any failure before audio
 * arrives reports MUSE_TTS_FAILED and the session falls back to silent
 * captions; failure after some audio ends the message with what arrived.
 */
#include "sdkconfig.h"
#include "muse_tts_edgetts.h"

#if defined(CONFIG_MUSE_TTS_URL) && defined(CONFIG_MUSE_VOICE_SESSION)

#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "muse_tts.h"

static const char *TAG = "xiaobai_tts";

#define RING_BYTES (128 * 1024)
#define HTTP_CHUNK 4096
#define HTTP_TIMEOUT_MS 30000

static uint8_t *s_ring;
static size_t s_head; /* next byte to read */
static size_t s_len;  /* bytes buffered */
static SemaphoreHandle_t s_mux;
static atomic_int s_state = MUSE_TTS_IDLE;
static atomic_uint s_gen;

struct job {
    char *text;
    unsigned gen;
};

/* Worker side: appends to the ring, waiting for room. False if this
 * request was superseded or cancelled while waiting. */
static bool ring_push(const uint8_t *data, size_t len, unsigned gen)
{
    while (len > 0) {
        if (atomic_load(&s_gen) != gen) {
            return false;
        }
        xSemaphoreTake(s_mux, portMAX_DELAY);
        /* Recheck under the mutex: cancel()/start() bump s_gen before
         * clearing the ring under this same mutex, so if the generation
         * moved on after the check above, copying now would put stale
         * bytes into the freshly cleared ring for read() to return. */
        if (atomic_load(&s_gen) != gen) {
            xSemaphoreGive(s_mux);
            return false;
        }
        size_t room = RING_BYTES - s_len;
        size_t take = len < room ? len : room;
        if (take > 0) {
            size_t tail = (s_head + s_len) % RING_BYTES;
            size_t first = RING_BYTES - tail;
            if (first > take) {
                first = take;
            }
            memcpy(s_ring + tail, data, first);
            if (take > first) {
                memcpy(s_ring, data + first, take - first);
            }
            s_len += take;
            data += take;
            len -= take;
        }
        xSemaphoreGive(s_mux);
        if (len > 0) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
    return atomic_load(&s_gen) == gen;
}

static void worker(void *arg)
{
    struct job *job = arg;
    int64_t t0 = esp_timer_get_time();
    int64_t t_first = 0;   /* v2.15: first MP3 byte, vs total below */
    size_t total = 0;
    int status = 0;
    bool ok = false;

    cJSON *j = cJSON_CreateObject();
    if (j) {
        cJSON_AddStringToObject(j, "text", job->text);
    }
    char *body = j ? cJSON_PrintUnformatted(j) : NULL;
    if (j) {
        cJSON_Delete(j);
    }

    esp_http_client_config_t cfg = {
        .url = CONFIG_MUSE_TTS_URL,
        .method = HTTP_METHOD_POST,
        .timeout_ms = HTTP_TIMEOUT_MS,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .buffer_size = HTTP_CHUNK,
    };
    esp_http_client_handle_t http = body ? esp_http_client_init(&cfg) : NULL;
    if (http) {
        esp_http_client_set_header(http, "Content-Type", "application/json");
#if defined(CONFIG_MUSE_TTS_TOKEN)
        if (CONFIG_MUSE_TTS_TOKEN[0]) {
            esp_http_client_set_header(http, "Authorization", "Bearer " CONFIG_MUSE_TTS_TOKEN);
        }
#endif
        size_t body_len = strlen(body);
        if (esp_http_client_open(http, (int)body_len) == ESP_OK &&
            esp_http_client_write(http, body, (int)body_len) == (int)body_len &&
            esp_http_client_fetch_headers(http) >= 0) {
            status = esp_http_client_get_status_code(http);
            if (status == 200) {
                ok = true;
                uint8_t *chunk = heap_caps_malloc(HTTP_CHUNK, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (!chunk) {
                    ok = false;
                }
                while (ok) {
                    int n = esp_http_client_read(http, (char *)chunk, HTTP_CHUNK);
                    if (n < 0) {
                        ok = false;
                        break;
                    }
                    if (n == 0) {
                        break;
                    }
                    if (!t_first) {
                        t_first = esp_timer_get_time();
                        ESP_LOGI(TAG, "TTS first byte in %lld ms",
                                 (long long)((t_first - t0) / 1000));
                    }
                    if (!ring_push(chunk, (size_t)n, job->gen)) {
                        ok = false; /* superseded: not a failure of the new request */
                        break;
                    }
                    total += (size_t)n;
                }
                heap_caps_free(chunk);
            }
        }
        esp_http_client_close(http);
        esp_http_client_cleanup(http);
    }
    free(body);

    if (atomic_load(&s_gen) == job->gen) {
        ESP_LOGI(TAG, "TTS http %d, %u bytes in %lld ms", status, (unsigned)total,
                 (long long)((esp_timer_get_time() - t0) / 1000));
        atomic_store(&s_state, ok && total > 0 ? MUSE_TTS_DONE : MUSE_TTS_FAILED);
    }
    heap_caps_free(job->text);
    free(job);
    vTaskDeleteWithCaps(NULL);
}

static bool tts_start(const char *text)
{
    if (!CONFIG_MUSE_TTS_URL[0] || !text || !text[0] || !s_ring || !s_mux) {
        return false;
    }
    struct job *job = calloc(1, sizeof(*job));
    size_t len = strlen(text);
    char *copy = heap_caps_malloc(len + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!job || !copy) {
        free(job);
        heap_caps_free(copy);
        return false;
    }
    memcpy(copy, text, len + 1);
    job->text = copy;
    job->gen = atomic_fetch_add(&s_gen, 1) + 1;

    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_head = 0;
    s_len = 0;
    xSemaphoreGive(s_mux);
    atomic_store(&s_state, MUSE_TTS_RUNNING);

    if (xTaskCreateWithCaps(worker, "xiaobai_tts", 16384, job, 4, NULL,
                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        atomic_store(&s_state, MUSE_TTS_FAILED);
        heap_caps_free(copy);
        free(job);
        return false;
    }
    return true;
}

static size_t tts_read(uint8_t *buf, size_t len)
{
    if (!s_ring || !s_mux) {
        return 0;
    }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    size_t take = len < s_len ? len : s_len;
    if (take > 0) {
        size_t first = RING_BYTES - s_head;
        if (first > take) {
            first = take;
        }
        memcpy(buf, s_ring + s_head, first);
        if (take > first) {
            memcpy(buf + first, s_ring, take - first);
        }
        s_head = (s_head + take) % RING_BYTES;
        s_len -= take;
    }
    xSemaphoreGive(s_mux);
    return take;
}

static muse_tts_state_t tts_state(void)
{
    return (muse_tts_state_t)atomic_load(&s_state);
}

static void tts_cancel(void)
{
    atomic_fetch_add(&s_gen, 1);
    atomic_store(&s_state, MUSE_TTS_IDLE);
    if (s_mux) {
        xSemaphoreTake(s_mux, portMAX_DELAY);
        s_head = 0;
        s_len = 0;
        xSemaphoreGive(s_mux);
    }
}

static const muse_tts_provider_t s_provider = {
    .start = tts_start,
    .read = tts_read,
    .state = tts_state,
    .cancel = tts_cancel,
};

void muse_tts_edgetts_init(void)
{
    if (!CONFIG_MUSE_TTS_URL[0]) {
        ESP_LOGI(TAG, "no TTS endpoint configured: replies stay captions");
        return;
    }
    s_ring = heap_caps_malloc(RING_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_mux = xSemaphoreCreateMutex();
    if (!s_ring || !s_mux) {
        ESP_LOGE(TAG, "TTS provider allocation failed: replies stay captions");
        return;
    }
    muse_tts_set_provider(&s_provider);
    ESP_LOGI(TAG, "EdgeTTS provider registered");
}

#else /* no endpoint configured at build time */

void muse_tts_edgetts_init(void)
{
}

#endif
