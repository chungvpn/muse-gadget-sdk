/*
 * ir_cmd.c - StackChan K151 IR command module (ESP-IDF v6, RMT new API)
 *
 * TX GPIO5 / RX GPIO10. NEC encode/decode follows the ESP-IDF
 * ir_nec_transceiver example pattern (copy + bytes encoders).
 * Code store: NVS namespace "ir_codes".
 *   key "index"  : JSON array of {id,device,action,protocol,carrier_hz}
 *   key "c_<id>" : binary blob (see ir_blob_encode)
 * NVS keys are limited to 15 chars, hence short ids instead of names.
 */
#include "ir_cmd.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_encoder.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "ir_cmd";

#define IR_RESOLUTION_HZ   1000000   /* 1 tick = 1 us */
#define IR_RX_SYMBOLS      512
#define IR_NVS_NAMESPACE   "ir_codes"
#define IR_BLOB_VERSION    1
#define IR_MIN_SEND_GAP_MS 1000

static rmt_channel_handle_t s_tx_chan;
static rmt_channel_handle_t s_rx_chan;
static rmt_encoder_handle_t s_copy_encoder;
static rmt_encoder_handle_t s_bytes_encoder;
static SemaphoreHandle_t s_rx_done;
static SemaphoreHandle_t s_lock;
static int64_t s_last_send_us;
static bool s_inited;
static int s_learn_ignored_short, s_learn_ignored_repeat, s_learn_seen_max;
static ir_sd_hooks_t s_sd;
void ir_set_sd_hooks(const ir_sd_hooks_t *hooks)
{
    if (hooks) s_sd = *hooks;
    else memset(&s_sd, 0, sizeof(s_sd));
}
static bool sd_ready(void) { return s_sd.mounted && s_sd.mounted(); }

/* ------------------------------------------------------------------ */
/* Result helpers                                                      */
/* ------------------------------------------------------------------ */
static ir_result_t result_err(const char *error, const char *message)
{
    ir_result_t r = {0};
    r.ok = false;
    snprintf(r.error, sizeof(r.error), "%s", error);
    snprintf(r.message, sizeof(r.message), "%s", message);
    return r;
}

static ir_result_t result_ok(void)
{
    ir_result_t r = {0};
    r.ok = true;
    return r;
}

void ir_code_free(ir_code_t *code)
{
    if (code && code->raw_durations) {
        free(code->raw_durations);
        code->raw_durations = NULL;
        code->raw_count = 0;
    }
}

/* ------------------------------------------------------------------ */
/* NVS code store                                                      */
/* ------------------------------------------------------------------ */
typedef struct {
    char id[8];
    char device[IR_MAX_NAME_LEN];
    char action[IR_MAX_NAME_LEN];
    ir_protocol_t protocol;
    uint16_t carrier_hz;
} ir_index_entry_t;

EXT_RAM_BSS_ATTR static ir_index_entry_t s_index[IR_MAX_CODES]; /* v2.4: 5120 B to PSRAM */
static int s_index_count;

/* Minimal JSON index parse: we only ever read what we wrote. Format:
 * [{"id":"a01","device":"tv","action":"power","protocol":0,"carrier_hz":38000},...]
 * Names are restricted to [A-Za-z0-9_-] at learn time, so no escaping. */
static bool name_valid(const char *s)
{
    if (!s || !*s || strlen(s) >= IR_MAX_NAME_LEN) return false;
    for (const char *p = s; *p; p++) {
        char c = *p;
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '_' || c == '-'))
            return false;
    }
    return true;
}

static esp_err_t index_save(void)
{
    char *buf = malloc(IR_MAX_CODES * 128);
    if (!buf) return ESP_ERR_NO_MEM;
    int off = snprintf(buf, 128, "[");
    for (int i = 0; i < s_index_count; i++) {
        off += snprintf(buf + off, 128,
            "%s{\"id\":\"%s\",\"device\":\"%s\",\"action\":\"%s\","
            "\"protocol\":%d,\"carrier_hz\":%u}",
            i ? "," : "", s_index[i].id, s_index[i].device,
            s_index[i].action, (int)s_index[i].protocol,
            s_index[i].carrier_hz);
    }
    snprintf(buf + off, 128, "]");
    nvs_handle_t h;
    esp_err_t err = nvs_open(IR_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_str(h, "index", buf);
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    free(buf);
    return err;
}

static void index_load(void)
{
    s_index_count = 0;
    nvs_handle_t h;
    if (nvs_open(IR_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return;
    size_t len = 0;
    if (nvs_get_str(h, "index", NULL, &len) == ESP_OK && len > 1) {
        char *buf = malloc(len);
        if (buf && nvs_get_str(h, "index", buf, &len) == ESP_OK) {
            const char *p = buf;
            while (s_index_count < IR_MAX_CODES &&
                   (p = strstr(p, "\"id\":\"")) != NULL) {
                ir_index_entry_t *e = &s_index[s_index_count];
                unsigned proto = 0, carrier = IR_DEFAULT_CARRIER;
                if (sscanf(p,
                        "\"id\":\"%7[^\"]\",\"device\":\"%31[^\"]\","
                        "\"action\":\"%31[^\"]\",\"protocol\":%u,"
                        "\"carrier_hz\":%u",
                        e->id, e->device, e->action, &proto, &carrier) == 5) {
                    e->protocol = (ir_protocol_t)proto;
                    e->carrier_hz = (uint16_t)carrier;
                    s_index_count++;
                }
                p += 6;
            }
        }
        free(buf);
    }
    nvs_close(h);
    ESP_LOGI(TAG, "code store: %d entries", s_index_count);
}

static int index_find(const char *device, const char *action)
{
    for (int i = 0; i < s_index_count; i++) {
        if (strcmp(s_index[i].device, device) == 0 &&
            strcmp(s_index[i].action, action) == 0)
            return i;
    }
    return -1;
}

/* Blob: [ver:u8][proto:u8][carrier:u16][gap_ms:u16]
 *       nec: [address:u16][command:u16]
 *       raw: [count:u16][durations[count]:u16]  (little-endian) */
/* Xiaobai v2 cap: the NVS partition is 48 KB total
 * (partitions_muse.csv nvs 0xC000) and shared with pairing/settings,
 * so IR blobs are capped at 8 KB total (conservative) instead of the
 * design's 64 raw codes. NEC codes are tiny; raw codes beyond the cap
 * are refused at learn time. */
#define IR_NVS_BLOB_BUDGET 8192
static size_t blob_payload_len(const ir_code_t *code)
{
    if (code->protocol == IR_PROTO_NEC) return 4;
    if (code->protocol == IR_PROTO_PANASONIC_AC) return IR_PANASONIC_STATE_LEN;
    return 2 + (size_t)code->raw_count * 2;
}
/* Encode blob into malloc'd buffer (caller frees). Same bytes in NVS
 * and on SD (/sdcard/xiaobai_ir/<device>/<action>.bin). */
static uint8_t *blob_encode(const ir_code_t *code, size_t *len_out)
{
    size_t payload = blob_payload_len(code);
    uint8_t *buf = malloc(6 + payload);
    if (!buf) return NULL;
    buf[0] = IR_BLOB_VERSION;
    buf[1] = (uint8_t)code->protocol;
    memcpy(buf + 2, &code->carrier_hz, 2);
    memcpy(buf + 4, &code->repeat_gap_ms, 2);
    if (code->protocol == IR_PROTO_NEC) {
        memcpy(buf + 6, &code->nec_address, 2);
        memcpy(buf + 8, &code->nec_command, 2);
    } else if (code->protocol == IR_PROTO_PANASONIC_AC) {
        memcpy(buf + 6, code->pana_state, IR_PANASONIC_STATE_LEN);
    } else {
        memcpy(buf + 6, &code->raw_count, 2);
        memcpy(buf + 8, code->raw_durations, code->raw_count * 2);
    }
    *len_out = 6 + payload;
    return buf;
}
static esp_err_t blob_decode(const uint8_t *buf, size_t len, ir_code_t *out)
{
    if (len < 6 || buf[0] != IR_BLOB_VERSION) return ESP_ERR_INVALID_RESPONSE;
    out->protocol = (ir_protocol_t)buf[1];
    memcpy(&out->carrier_hz, buf + 2, 2);
    memcpy(&out->repeat_gap_ms, buf + 4, 2);
    if (out->protocol == IR_PROTO_NEC && len >= 10) {
        memcpy(&out->nec_address, buf + 6, 2);
        memcpy(&out->nec_command, buf + 8, 2);
    } else if (out->protocol == IR_PROTO_PANASONIC_AC &&
               len >= 6 + IR_PANASONIC_STATE_LEN) {
        memcpy(out->pana_state, buf + 6, IR_PANASONIC_STATE_LEN);
    } else if (out->protocol == IR_PROTO_RAW && len >= 8) {
        memcpy(&out->raw_count, buf + 6, 2);
        if (out->raw_count > IR_MAX_RAW_DURATIONS ||
            len < 8 + (size_t)out->raw_count * 2)
            return ESP_ERR_INVALID_RESPONSE;
        out->raw_durations = malloc(out->raw_count * 2);
        if (!out->raw_durations) return ESP_ERR_NO_MEM;
        memcpy(out->raw_durations, buf + 8, out->raw_count * 2);
    } else return ESP_ERR_INVALID_RESPONSE;
    return ESP_OK;
}
static void sd_code_path(char *out, size_t cap,
                         const char *device, const char *action)
{
    snprintf(out, cap, "/sdcard/xiaobai_ir/%s/%s.bin", device, action);
}
/* Mirror blob to SD. Best-effort at learn; send prefers SD so a code
 * survives NVS loss and large raw frames are not NVS-budget bound. */
static esp_err_t sd_blob_store(const ir_code_t *code)
{
    if (!sd_ready() || !s_sd.write_file) return ESP_ERR_INVALID_STATE;
    size_t len = 0;
    uint8_t *buf = blob_encode(code, &len);
    if (!buf) return ESP_ERR_NO_MEM;
    char dir[96], path[128];
    snprintf(dir, sizeof(dir), "/sdcard/xiaobai_ir/%s", code->device);
    if (s_sd.mkdir) { s_sd.mkdir("/sdcard/xiaobai_ir"); s_sd.mkdir(dir); }
    sd_code_path(path, sizeof(path), code->device, code->action);
    esp_err_t err = s_sd.write_file(path, buf, len);
    free(buf);
    ESP_LOGI(TAG, "ir sd store %s: %s (%u bytes)", path,
             esp_err_to_name(err), (unsigned)len);
    return err;
}
static esp_err_t sd_blob_load(const char *device, const char *action,
                              ir_code_t *out)
{
    if (!sd_ready() || !s_sd.read_file) return ESP_ERR_INVALID_STATE;
    char path[128];
    sd_code_path(path, sizeof(path), device, action);
    size_t cap = 6 + 2 + IR_MAX_RAW_DURATIONS * 2;
    uint8_t *buf = malloc(cap);
    if (!buf) return ESP_ERR_NO_MEM;
    size_t len = 0;
    esp_err_t err = s_sd.read_file(path, buf, cap, &len);
    if (err == ESP_OK) err = blob_decode(buf, len, out);
    free(buf);
    if (err == ESP_OK)
        ESP_LOGI(TAG, "ir sd load %s ok (%u bytes)", path, (unsigned)len);
    return err;
}
static esp_err_t blob_store(const char *id, const ir_code_t *code)
{
    size_t payload = blob_payload_len(code);
    {
        size_t total = 6 + payload;
        nvs_handle_t h;
        if (nvs_open(IR_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
            for (int i = 0; i < s_index_count; i++) {
                if (strcmp(s_index[i].id, id) == 0) continue;
                char key[16]; size_t len = 0;
                snprintf(key, sizeof(key), "c_%.7s", s_index[i].id);
                if (nvs_get_blob(h, key, NULL, &len) == ESP_OK) total += len;
            }
            nvs_close(h);
        }
        if (total > IR_NVS_BLOB_BUDGET) return ESP_ERR_NO_MEM;
    }
    size_t len = 0;
    uint8_t *buf = blob_encode(code, &len);
    if (!buf) return ESP_ERR_NO_MEM;
    char key[16];
    snprintf(key, sizeof(key), "c_%s", id);
    nvs_handle_t h;
    esp_err_t err = nvs_open(IR_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, key, buf, len);
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    free(buf);
    return err;
}
static esp_err_t blob_load(const char *id, ir_code_t *out)
{
    char key[16];
    snprintf(key, sizeof(key), "c_%s", id);
    nvs_handle_t h;
    esp_err_t err = nvs_open(IR_NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) return err;
    size_t len = 0;
    err = nvs_get_blob(h, key, NULL, &len);
    uint8_t *buf = (err == ESP_OK) ? malloc(len) : NULL;
    if (!buf) { nvs_close(h); return err ? err : ESP_ERR_NO_MEM; }
    err = nvs_get_blob(h, key, buf, &len);
    nvs_close(h);
    if (err == ESP_OK) err = blob_decode(buf, len, out);
    free(buf);
    return err;
}

/* Merge SD-only codes into the index (NVS wiped / card moved):
 * /sdcard/xiaobai_ir/<device>/<action>.bin */
typedef struct { char device[IR_MAX_NAME_LEN]; } sd_scan_ctx_t;
static bool sd_scan_action_cb(const char *name, void *vctx)
{
    sd_scan_ctx_t *ctx = vctx;
    size_t len = strlen(name);
    if (len <= 4 || strcmp(name + len - 4, ".bin") != 0) return true;
    char action[IR_MAX_NAME_LEN];
    if (len - 4 >= sizeof(action)) return true;
    memcpy(action, name, len - 4);
    action[len - 4] = '\0';
    if (!name_valid(action) || index_find(ctx->device, action) >= 0)
        return true;
    if (s_index_count >= IR_MAX_CODES) return false;
    ir_code_t code = {0};
    if (sd_blob_load(ctx->device, action, &code) != ESP_OK) return true;
    ir_index_entry_t *e = &s_index[s_index_count];
    snprintf(e->id, sizeof(e->id), "s%02d", s_index_count % 100);
    snprintf(e->device, sizeof(e->device), "%s", ctx->device);
    snprintf(e->action, sizeof(e->action), "%s", action);
    e->protocol = code.protocol;
    e->carrier_hz = code.carrier_hz;
    s_index_count++;
    ir_code_free(&code);
    ESP_LOGI(TAG, "ir sd index: %s/%s", ctx->device, action);
    return true;
}
static bool sd_scan_device_cb(const char *name, void *ctx)
{
    (void)ctx;
    if (!name_valid(name) || !s_sd.list_dir) return true;
    sd_scan_ctx_t c;
    snprintf(c.device, sizeof(c.device), "%s", name);
    char dir[96];
    snprintf(dir, sizeof(dir), "/sdcard/xiaobai_ir/%s", name);
    s_sd.list_dir(dir, sd_scan_action_cb, &c);
    return true;
}
static void sd_index_scan(void)
{
    if (!sd_ready() || !s_sd.list_dir) return;
    s_sd.list_dir("/sdcard/xiaobai_ir", sd_scan_device_cb, NULL);
    ESP_LOGI(TAG, "code store after SD scan: %d entries", s_index_count);
}

/* ------------------------------------------------------------------ */
/* NEC encode / decode                                                 */
/* ------------------------------------------------------------------ */
/* NEC: leader 9ms/4.5ms, bit = 562us mark + 562us (0) or 1687us (1)
 * space, LSB first, final 562us mark. Address/command each 16-bit
 * including inverse byte for classic NEC. */
static size_t nec_encode_symbols(uint16_t address, uint16_t command,
                                 rmt_symbol_word_t *out)
{
    size_t n = 0;
    out[n++] = (rmt_symbol_word_t){.duration0 = 9000, .level0 = 1,
                                   .duration1 = 4500, .level1 = 0};
    uint32_t bits = ((uint32_t)command << 16) | address;
    for (int i = 0; i < 32; i++) {
        int bit = (bits >> i) & 1;
        out[n++] = (rmt_symbol_word_t){.duration0 = 562, .level0 = 1,
                                       .duration1 = bit ? 1687 : 562,
                                       .level1 = 0};
    }
    out[n++] = (rmt_symbol_word_t){.duration0 = 562, .level0 = 1,
                                   .duration1 = 0, .level1 = 0};
    return n;
}

static bool in_range(uint32_t v, uint32_t target, uint32_t tol)
{
    return v >= target - tol && v <= target + tol;
}

/* Try NEC decode from durations (mark/space alternating, us). */
static bool nec_decode(const uint16_t *d, uint16_t count,
                       uint16_t *address, uint16_t *command)
{
    if (count < 66) return false;
    if (!in_range(d[0], 9000, 1500) || !in_range(d[1], 4500, 1000))
        return false;
    uint32_t bits = 0;
    for (int i = 0; i < 32; i++) {
        uint16_t mark = d[2 + i * 2], space = d[3 + i * 2];
        if (!in_range(mark, 562, 300)) return false;
        if (in_range(space, 562, 300)) {
            /* bit 0 */
        } else if (in_range(space, 1687, 500)) {
            bits |= (1u << i);
        } else {
            return false;
        }
    }
    *address = (uint16_t)(bits & 0xFFFF);
    *command = (uint16_t)(bits >> 16);
    return true;
}

/* ------------------------------------------------------------------ */
/* Panasonic AC (216-bit, two sections, full-state every press)      */
/* Timings: leader 3456/1728, bit mark 432, 0-space 432, 1-space     */
/* 1296, section gap 10000, carrier 36700. Bytes LSB-first.          */
/* State: [0..7]=02 20 E0 04 00 00 00 06, [8..12]=02 20 E0 04 00,   */
/* [13]=mode<<4|0x08|power, [14]=0x20|(temp-16)<<1, [15]=0x80,       */
/* [16]=fan_nibble<<4|swing_v, [17]=swing_h, [19]=0x0E,[20]=0xE0,    */
/* [21]=0x81, [26]=sum(state[8..25])&0xFF. Learned frame on Mason's  */
/* remote: 439 durations, matching this layout exactly.              */
/* ------------------------------------------------------------------ */
#define PANA_CARRIER_HZ 36700
static uint8_t pana_checksum(const uint8_t *st)
{
    unsigned sum = 0;
    for (int i = 8; i < 26; i++) sum += st[i];
    return (uint8_t)(sum & 0xFF);
}
static bool pana_decode(const uint16_t *d, uint16_t count, uint8_t *state)
{
    if (count < 430 || count > 450) return false;
    size_t idx = 0;
    memset(state, 0, IR_PANASONIC_STATE_LEN);
    for (int section = 0; section < 2; section++) {
        int bytes = section == 0 ? 8 : 19;
        if (idx + 1 >= count || !in_range(d[idx], 3456, 900) ||
            !in_range(d[idx + 1], 1728, 600)) return false;
        idx += 2;
        for (int b = 0; b < bytes; b++) {
            uint8_t byte = 0;
            for (int bit = 0; bit < 8; bit++) {
                if (idx + 1 >= count || !in_range(d[idx], 432, 300))
                    return false;
                uint16_t space = d[idx + 1];
                if (space > 800 && space < 2200) byte |= (1u << bit);
                else if (!(space >= 150 && space <= 800)) return false;
                idx += 2;
            }
            state[section == 0 ? b : 8 + b] = byte;
        }
        /* trailing mark, then section gap (section 1) or end */
        if (idx >= count || !in_range(d[idx], 432, 300)) return false;
        idx++;
        if (section == 0) {
            if (idx >= count || d[idx] < 5000) return false;
            idx++;
        }
    }
    static const uint8_t hdr[5] = {0x02, 0x20, 0xE0, 0x04, 0x00};
    if (memcmp(state, hdr, 5) != 0 || memcmp(state + 8, hdr, 5) != 0)
        return false;
    if (state[26] != pana_checksum(state)) return false;
    ESP_LOGI(TAG, "panasonic decode ok: power=%d mode=%d temp=%d",
             state[13] & 1, state[13] >> 4, 16 + ((state[14] >> 1) & 0x1F));
    return true;
}
static size_t pana_encode_symbols(const uint8_t *state,
                                  rmt_symbol_word_t *out)
{
    size_t n = 0;
    for (int section = 0; section < 2; section++) {
        int bytes = section == 0 ? 8 : 19;
        out[n++] = (rmt_symbol_word_t){.duration0 = 3456, .level0 = 1,
                                       .duration1 = 1728, .level1 = 0};
        for (int b = 0; b < bytes; b++) {
            uint8_t byte = state[section == 0 ? b : 8 + b];
            for (int bit = 0; bit < 8; bit++) {
                out[n++] = (rmt_symbol_word_t){
                    .duration0 = 432, .level0 = 1,
                    .duration1 = (byte >> bit) & 1 ? 1296 : 432,
                    .level1 = 0};
            }
        }
        out[n++] = (rmt_symbol_word_t){.duration0 = 432, .level0 = 1,
            .duration1 = section == 0 ? 10000 : 0, .level1 = 0};
    }
    return n; /* 220 symbols */
}

/* ------------------------------------------------------------------ */
/* RMT plumbing                                                        */
/* ------------------------------------------------------------------ */
typedef struct {
    rmt_symbol_word_t symbols[IR_RX_SYMBOLS];
    size_t count;
} ir_rx_frame_t;

static ir_rx_frame_t s_rx_frame;

static bool IRAM_ATTR rx_done_cb(rmt_channel_handle_t chan,
                                const rmt_rx_done_event_data_t *edata,
                                void *user_ctx)
{
    (void)chan;
    SemaphoreHandle_t done = (SemaphoreHandle_t)user_ctx;
    s_rx_frame.count = edata->num_symbols < IR_RX_SYMBOLS
        ? edata->num_symbols : IR_RX_SYMBOLS;
    memcpy(s_rx_frame.symbols, edata->received_symbols,
           s_rx_frame.count * sizeof(rmt_symbol_word_t));
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(done, &woken);
    return woken == pdTRUE;
}

esp_err_t ir_cmd_init(void)
{
    if (s_inited) return ESP_OK;
    esp_err_t err;
    /* v2.7: v2.6 ir.list returned ESP_ERR_NOT_FOUND (0x105) -- not NVS.
     * ESP32-S3 RMT has 48 symbols per channel block
     * (CONFIG_SOC_RMT_MEM_WORDS_PER_CHANNEL=48); TX asked 128 and RX 256,
     * more contiguous blocks than exist (RX total is 4x48=192), so
     * rmt_new_*_channel returned ESP_ERR_NOT_FOUND. No other code in the
     * tree creates RMT channels (grep rmt_new_ outside this file: none).
     * TX 64 / RX 128 fit the block budget; NEC is 34 symbols and raw
     * frames refill through the copy encoder / RX ping-pong. Every step
     * logs its name so a failure is attributable from the serial log,
     * and partial init is torn down so a retry starts clean. */
    ESP_LOGI(TAG, "ir init step 1/6: semaphores");
    s_lock = xSemaphoreCreateMutex();
    s_rx_done = xSemaphoreCreateBinary();
    if (!s_lock || !s_rx_done) { err = ESP_ERR_NO_MEM; goto fail; }

    ESP_LOGI(TAG, "ir init step 2/6: rmt tx channel GPIO%d mem 192", IR_TX_GPIO);
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = IR_TX_GPIO,
        .mem_block_symbols = 192,
        .resolution_hz = IR_RESOLUTION_HZ,
        .trans_queue_depth = 4,
    };
    err = rmt_new_tx_channel(&tx_cfg, &s_tx_chan);
    if (err != ESP_OK) { ESP_LOGE(TAG, "ir init step 2 tx channel: %s (0x%x)", esp_err_to_name(err), err); goto fail; }

    ESP_LOGI(TAG, "ir init step 3/6: rmt rx channel GPIO%d mem 128", IR_RX_GPIO);
    rmt_rx_channel_config_t rx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = IR_RX_GPIO,
        .mem_block_symbols = 128,
        .resolution_hz = IR_RESOLUTION_HZ,
        .flags.invert_in = true, /* IRM56384 output is active-low */
    };
    err = rmt_new_rx_channel(&rx_cfg, &s_rx_chan);
    if (err != ESP_OK) { ESP_LOGE(TAG, "ir init step 3 rx channel: %s (0x%x)", esp_err_to_name(err), err); goto fail; }

    ESP_LOGI(TAG, "ir init step 4/6: rx callbacks");
    rmt_rx_event_callbacks_t cbs = {.on_recv_done = rx_done_cb};
    err = rmt_rx_register_event_callbacks(s_rx_chan, &cbs, s_rx_done);
    if (err != ESP_OK) { ESP_LOGE(TAG, "ir init step 4 rx callbacks: %s (0x%x)", esp_err_to_name(err), err); goto fail; }

    ESP_LOGI(TAG, "ir init step 5/6: encoders");
    rmt_copy_encoder_config_t copy_cfg = {};
    err = rmt_new_copy_encoder(&copy_cfg, &s_copy_encoder);
    if (err != ESP_OK) { ESP_LOGE(TAG, "ir init step 5 copy encoder: %s (0x%x)", esp_err_to_name(err), err); goto fail; }
    rmt_bytes_encoder_config_t bytes_cfg = {};
    err = rmt_new_bytes_encoder(&bytes_cfg, &s_bytes_encoder);
    if (err != ESP_OK) { ESP_LOGE(TAG, "ir init step 5 bytes encoder: %s (0x%x)", esp_err_to_name(err), err); goto fail; }

    gpio_set_drive_capability(IR_TX_GPIO, GPIO_DRIVE_CAP_3);
    ESP_LOGI(TAG, "ir init step 6/6: enable tx + load index");
    err = rmt_enable(s_tx_chan);
    if (err != ESP_OK) { ESP_LOGE(TAG, "ir init step 6 enable tx: %s (0x%x)", esp_err_to_name(err), err); goto fail; }
    index_load();
    sd_index_scan();
    s_inited = true;
    ESP_LOGI(TAG, "IR ready: TX GPIO%d RX GPIO%d", IR_TX_GPIO, IR_RX_GPIO);
    return ESP_OK;

fail:
    if (s_bytes_encoder) { rmt_del_encoder(s_bytes_encoder); s_bytes_encoder = NULL; }
    if (s_copy_encoder) { rmt_del_encoder(s_copy_encoder); s_copy_encoder = NULL; }
    if (s_rx_chan) { rmt_del_channel(s_rx_chan); s_rx_chan = NULL; }
    if (s_tx_chan) { rmt_disable(s_tx_chan); rmt_del_channel(s_tx_chan); s_tx_chan = NULL; }
    if (s_rx_done) { vSemaphoreDelete(s_rx_done); s_rx_done = NULL; }
    if (s_lock) { vSemaphoreDelete(s_lock); s_lock = NULL; }
    return err;
}

static esp_err_t apply_carrier(uint16_t carrier_hz)
{
    rmt_carrier_config_t carrier = {
        .frequency_hz = carrier_hz ? carrier_hz : IR_DEFAULT_CARRIER,
        .duty_cycle = 0.70,
    };
    return rmt_apply_carrier(s_tx_chan, &carrier);
}

static esp_err_t transmit_symbols(const rmt_symbol_word_t *symbols,
                                  size_t count)
{
    rmt_transmit_config_t tx_cfg = {.loop_count = 0};
    esp_err_t err = rmt_transmit(s_tx_chan, s_copy_encoder, symbols,
                                 count * sizeof(rmt_symbol_word_t), &tx_cfg);
    if (err == ESP_OK) err = rmt_tx_wait_all_done(s_tx_chan, 1000);
    return err;
}

/* ------------------------------------------------------------------ */
/* Public commands                                                     */
/* ------------------------------------------------------------------ */
bool ir_router_check(const char *device, const char *action,
                     char *candidates_json, size_t candidates_len)
{
    if (index_find(device, action) >= 0) return true;
    if (candidates_json && candidates_len > 2) {
        int off = snprintf(candidates_json, candidates_len, "[");
        for (int i = 0; i < s_index_count && off < (int)candidates_len - 2; i++) {
            off += snprintf(candidates_json + off, candidates_len - off,
                            "%s\"%s/%s\"", i ? "," : "",
                            s_index[i].device, s_index[i].action);
        }
        snprintf(candidates_json + off, candidates_len - off, "]");
    }
    return false;
}

ir_result_t ir_send(const char *device, const char *action, int repeat)
{
    if (!s_inited) return result_err("not_inited", "IR module not initialised");
    if (repeat < 1 || repeat > 3)
        return result_err("router_rejected", "repeat must be 1..3");
    int idx = index_find(device, action);
    if (idx < 0)
        return result_err("code_not_found",
                          "no learned code for this device/action; clarify first");

    xSemaphoreTake(s_lock, portMAX_DELAY);
    int64_t now = esp_timer_get_time();
    if (now - s_last_send_us < IR_MIN_SEND_GAP_MS * 1000) {
        xSemaphoreGive(s_lock);
        return result_err("tx_busy", "send rate limit: wait 1s between sends");
    }

    ir_code_t code = {0};
    /* NVS first (newest learn wins), SD fallback (survives NVS loss).
     * v2.27: SD-first sent the stale pre-raw code after re-learn. */
    esp_err_t err = blob_load(s_index[idx].id, &code);
    if (err != ESP_OK) err = sd_blob_load(device, action, &code);
    if (err != ESP_OK) {
        xSemaphoreGive(s_lock);
        return result_err("storage_error", "failed to load code from SD/NVS");
    }

    int64_t t0 = esp_timer_get_time();
    apply_carrier(code.carrier_hz);
    int sent = 0;
    for (int r = 0; r < repeat && err == ESP_OK; r++) {
        if (code.protocol == IR_PROTO_NEC) {
            rmt_symbol_word_t syms[34];
            size_t n = nec_encode_symbols(code.nec_address,
                                          code.nec_command, syms);
            err = transmit_symbols(syms, n);
        } else if (code.protocol == IR_PROTO_PANASONIC_AC) {
            rmt_symbol_word_t syms[220];
            size_t n = pana_encode_symbols(code.pana_state, syms);
            err = transmit_symbols(syms, n);
        } else {
            /* durations -> symbols (pairs of mark/space) */
            size_t pairs = (code.raw_count + 1) / 2;
            rmt_symbol_word_t *syms = calloc(pairs, sizeof(*syms));
            if (!syms) { err = ESP_ERR_NO_MEM; break; }
            for (size_t i = 0; i < pairs; i++) {
                syms[i].duration0 = code.raw_durations[i * 2];
                syms[i].level0 = 1;
                syms[i].duration1 = (i * 2 + 1 < code.raw_count)
                    ? code.raw_durations[i * 2 + 1] : 0;
                syms[i].level1 = 0;
            }
            err = transmit_symbols(syms, pairs);
            free(syms);
        }
        if (err == ESP_OK) {
            sent++;
            if (r + 1 < repeat)
                vTaskDelay(pdMS_TO_TICKS(code.repeat_gap_ms
                                             ? code.repeat_gap_ms : 110));
        }
    }
    s_last_send_us = esp_timer_get_time();
    ir_result_t res = (err == ESP_OK)
        ? result_ok()
        : result_err("tx_failed", "RMT transmit failed");
    res.protocol = code.protocol;
    res.protocol_valid = err == ESP_OK;
    res.carrier_hz = code.carrier_hz;
    res.sent_frames = sent;
    res.duration_ms = (int)((esp_timer_get_time() - t0) / 1000);
    ir_code_free(&code);
    xSemaphoreGive(s_lock);
    return res;
}

/* Receive one valid IR frame during learn mode within timeout_s.
 * Loops until deadline so stray ambient IR glitches or NEC repeat
 * frames never abort learn early with a false timeout/mismatch.
 *
 * Returns durations count (>= IR_LEARN_MIN_DURATIONS); *err_out is:
 *   ESP_OK          - valid candidate frame captured
 *   ESP_ERR_TIMEOUT - full timeout_s elapsed without a valid frame
 *   other esp_err   - real RMT driver failure (never disguised) */
#define IR_LEARN_MIN_DURATIONS 16   /* rejects ambient spikes & 2-4 edge NEC repeat codes */

static bool is_nec_repeat_frame(const uint16_t *d, uint16_t n)
{
    /* Standard NEC repeat: ~9000 us mark, ~2250 us space, ~560 us mark (3-4 durations) */
    if (n >= 2 && n <= 6 &&
        d[0] >= 7500 && d[0] <= 10500 &&
        d[1] >= 1700 && d[1] <= 2900) {
        return true;
    }
    return false;
}

static bool frames_match(const uint16_t *a, uint16_t na,
                         const uint16_t *b, uint16_t nb)
{
    if (abs((int)na - (int)nb) > 2) return false;
    uint16_t cmp = na < nb ? na : nb;
    /* Compare pulse durations with +/-25% (or +/-250 us) tolerance so slight
     * receiver/carrier jitter does not cause false learn_mismatch. */
    size_t bad = 0;
    for (uint16_t i = 0; i < cmp; i++) {
        int tol = (int)a[i] / 4;
        if (tol < 250) tol = 250;
        if (abs((int)a[i] - (int)b[i]) > tol) {
            bad++;
            if (bad > 2) return false;
        }
    }
    return true;
}

static uint16_t learn_receive(uint16_t *durations, int timeout_s,
                              esp_err_t *err_out)
{
    EXT_RAM_BSS_ATTR static rmt_symbol_word_t rx_buf[IR_RX_SYMBOLS]; /* v2.4: 2048 B to PSRAM */
    rmt_receive_config_t rx_cfg = {
        .signal_range_min_ns = 1250,       /* IDF NEC example; RMT filter max is 255 ticks */
        .signal_range_max_ns = 20000000,   /* 20 ms idle = frame end; Panasonic section gap is 10 ms and receiver AGC stretches it, 12 ms split frames */
    };
    *err_out = ESP_OK;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_s * 1000000LL;
    uint32_t ignored_short = 0, ignored_repeat = 0;

    /* No stale completion from an earlier learn may satisfy this one. */
    while (xSemaphoreTake(s_rx_done, 0) == pdTRUE) { }
    /* Self-heal: clear any leftover enabled/running state. Failing
     * with ESP_ERR_INVALID_STATE here just means it was already in
     * init state, which is what enable wants. */
    esp_err_t dis = rmt_disable(s_rx_chan);
    if (dis != ESP_OK && dis != ESP_ERR_INVALID_STATE)
        ESP_LOGW(TAG, "ir learn: pre-disable: %s (0x%x)",
                 esp_err_to_name(dis), dis);
    while (xSemaphoreTake(s_rx_done, 0) == pdTRUE) { }

    esp_err_t err = rmt_enable(s_rx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ir learn: rmt_enable(rx): %s (0x%x)",
                 esp_err_to_name(err), err);
        *err_out = err;
        return 0;
    }

    uint16_t count = 0;
    while (true) {
        int64_t rem_us = deadline - esp_timer_get_time();
        if (rem_us <= 0) {
            *err_out = ESP_ERR_TIMEOUT;
            count = 0;
            break;
        }
        err = rmt_receive(s_rx_chan, rx_buf, sizeof(rx_buf), &rx_cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ir learn: rmt_receive: %s (0x%x)",
                     esp_err_to_name(err), err);
            *err_out = err;
            count = 0;
            break;
        }
        TickType_t wait_ticks = pdMS_TO_TICKS((rem_us + 999) / 1000);
        if (wait_ticks == 0) wait_ticks = 1;
        if (xSemaphoreTake(s_rx_done, wait_ticks) != pdTRUE) {
            *err_out = ESP_ERR_TIMEOUT;   /* waited the full remaining timeout_s */
            count = 0;
            break;
        }
        count = 0;
        for (size_t i = 0; i < s_rx_frame.count &&
                           count + 1 < IR_MAX_RAW_DURATIONS; i++) {
            durations[count++] = s_rx_frame.symbols[i].duration0;
            if (s_rx_frame.symbols[i].duration1)
                durations[count++] = s_rx_frame.symbols[i].duration1;
        }
        /* Trim trailing idle space if present. */
        while (count > 0 && durations[count - 1] > 12000) count--;

        if ((int)count > s_learn_seen_max) s_learn_seen_max = count;
        ESP_LOGI(TAG, "ir learn: frame %u durations head=%u,%u,%u",
                 count, count > 0 ? durations[0] : 0,
                 count > 1 ? durations[1] : 0, count > 2 ? durations[2] : 0);
        if (is_nec_repeat_frame(durations, count)) {
            ignored_repeat++;
            continue;
        }
        if (count < IR_LEARN_MIN_DURATIONS) {
            ignored_short++;
            continue;
        }
        /* Valid candidate frame captured! */
        *err_out = ESP_OK;
        break;
    }

    /* Paired cleanup on every path: channel back to init state and no
     * semaphore left given for the next learn to trip over. */
    esp_err_t derr = rmt_disable(s_rx_chan);
    if (derr != ESP_OK)
        ESP_LOGW(TAG, "ir learn: rmt_disable(rx): %s (0x%x)",
                 esp_err_to_name(derr), derr);
    while (xSemaphoreTake(s_rx_done, 0) == pdTRUE) { }
    s_learn_ignored_short += (int)ignored_short;
    s_learn_ignored_repeat += (int)ignored_repeat;
    ESP_LOGI(TAG, "ir learn: receive %s, %u durations (ignored short=%u, repeat=%u, seen_max=%d, rx_gpio=%d)",
             esp_err_to_name(*err_out), count,
             (unsigned)ignored_short, (unsigned)ignored_repeat,
             s_learn_seen_max, gpio_get_level(IR_RX_GPIO));
    return count;
}

ir_result_t ir_panasonic_send(bool power, int temp_c, int mode,
                              int fan, int swing_v, int repeat)
{
    if (!s_inited) return result_err("not_inited", "IR module not initialised");
    if (temp_c < 16 || temp_c > 30)
        return result_err("router_rejected", "temp must be 16..30");
    if (mode != 0 && mode != 2 && mode != 3 && mode != 4 && mode != 6)
        return result_err("router_rejected", "mode must be 0,2,3,4,6");
    if (fan < 0 || fan > 3)
        return result_err("router_rejected", "fan must be 0..3");
    if (!((swing_v >= 1 && swing_v <= 5) || swing_v == 0xF))
        return result_err("router_rejected", "swing_v must be 1..5 or 15");
    if (repeat < 1 || repeat > 3)
        return result_err("router_rejected", "repeat must be 1..3");
    /* Known-good template (IRremoteESP8266), fields overwritten. */
    uint8_t st[IR_PANASONIC_STATE_LEN] = {
        0x02,0x20,0xE0,0x04,0x00,0x00,0x00,0x06,
        0x02,0x20,0xE0,0x04,0x00,0x00,0x00,0x80,
        0x00,0x0D,0x00,0x0E,0xE0,0x00,0x00,0x81,0x00,0x00,0x00}; /* [17]=swing_h auto */
    st[13] = (uint8_t)((mode << 4) | 0x08 | (power ? 1 : 0));
    st[14] = (uint8_t)(0x20 | ((temp_c - 16) << 1));
    int fan_nibble = fan == 0 ? 0xA : (fan == 1 ? 3 : (fan == 2 ? 5 : 7));
    st[16] = (uint8_t)((fan_nibble << 4) | swing_v);
    st[26] = pana_checksum(st);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int64_t now = esp_timer_get_time();
    if (now - s_last_send_us < IR_MIN_SEND_GAP_MS * 1000) {
        xSemaphoreGive(s_lock);
        return result_err("tx_busy", "send rate limit: wait 1s between sends");
    }
    apply_carrier(PANA_CARRIER_HZ);
    rmt_symbol_word_t syms[220];
    size_t n = pana_encode_symbols(st, syms);
    int64_t t0 = esp_timer_get_time();
    /* Full-state frame is idempotent; send twice by default (caller
     * repeat) so one missed/occluded frame does not lose the command. */
    esp_err_t err = ESP_OK;
    int sent = 0;
    for (int r = 0; r < repeat && err == ESP_OK; r++) {
        err = transmit_symbols(syms, n);
        if (err == ESP_OK) {
            sent++;
            if (r + 1 < repeat) vTaskDelay(pdMS_TO_TICKS(120));
        }
    }
    s_last_send_us = esp_timer_get_time();
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "panasonic send power=%d temp=%d mode=%d fan=%d swing=%d: %s",
             power, temp_c, mode, fan, swing_v, esp_err_to_name(err));
    ir_result_t res = (err == ESP_OK)
        ? result_ok() : result_err("tx_failed", "RMT transmit failed");
    res.protocol = IR_PROTO_PANASONIC_AC;
    res.carrier_hz = PANA_CARRIER_HZ;
    res.sent_frames = sent;
    res.protocol_valid = err == ESP_OK;
    res.symbols = (uint16_t)n;
    res.duration_ms = (int)((esp_timer_get_time() - t0) / 1000);
    return res;
}

ir_result_t ir_learn(const char *device, const char *action,
                     int timeout_s, bool overwrite, int presses)
{
    if (!s_inited) return result_err("not_inited", "IR module not initialised");
    if (!name_valid(device) || !name_valid(action))
        return result_err("router_rejected",
                          "device/action must be [A-Za-z0-9_-], <32 chars");
    if (timeout_s < 5 || timeout_s > 60)
        return result_err("router_rejected", "timeout_s must be 5..60");
    if (presses != 1 && presses != 2)
        return result_err("router_rejected", "presses must be 1 or 2");

    xSemaphoreTake(s_lock, portMAX_DELAY);
    int idx = index_find(device, action);
    if (idx >= 0 && !overwrite) {
        xSemaphoreGive(s_lock);
        return result_err("already_exists",
                          "code exists; pass overwrite=true to replace");
    }
    if (idx < 0 && s_index_count >= IR_MAX_CODES) {
        xSemaphoreGive(s_lock);
        return result_err("storage_full", "code store full (64 entries)");
    }

    /* presses=2: learn twice and compare, to reject noise / partial
     * frames: the same button is pressed twice, both frames must
     * arrive and agree before anything is stored.
     * presses=1 (stateful AC remotes): ON and OFF are different
     * full-state codes, so the second press can never match the
     * first. Accept the first valid frame (glitch/repeat filtering
     * and the minimum-duration floor in learn_receive still apply)
     * and learn on/off as separate actions, one press each. */
    uint16_t *d1 = malloc(IR_MAX_RAW_DURATIONS * 2);
    uint16_t *d2 = malloc(IR_MAX_RAW_DURATIONS * 2);
    if (!d1 || !d2) {
        free(d1); free(d2);
        xSemaphoreGive(s_lock);
        return result_err("no_mem", "out of memory");
    }
    s_learn_ignored_short = s_learn_ignored_repeat = s_learn_seen_max = 0;
    int64_t learn_t0 = esp_timer_get_time();
    esp_err_t err1 = ESP_OK, err2 = ESP_OK;
    ESP_LOGI(TAG, "ir learn: %s/%s presses=%d timeout_s=%d",
             device, action, presses, timeout_s);
    uint16_t n1 = learn_receive(d1, timeout_s, &err1);
    uint16_t n2 = (presses == 2 && err1 == ESP_OK &&
                   n1 >= IR_LEARN_MIN_DURATIONS)
        ? learn_receive(d2, timeout_s, &err2) : 0;

    ir_result_t res;
    char msg[128];
    int elapsed_ms = (int)((esp_timer_get_time() - learn_t0) / 1000);
    if (err1 != ESP_OK && err1 != ESP_ERR_TIMEOUT) {
        snprintf(msg, sizeof(msg), "ir learn receive failed: %s (0x%x)",
                 esp_err_to_name(err1), err1);
        res = result_err("learn_failed", msg);
        goto out;
    }
    if (err2 != ESP_OK && err2 != ESP_ERR_TIMEOUT) {
        snprintf(msg, sizeof(msg),
                 "ir learn second receive failed: %s (0x%x)",
                 esp_err_to_name(err2), err2);
        res = result_err("learn_failed", msg);
        goto out;
    }
    if (err1 == ESP_ERR_TIMEOUT || n1 < IR_LEARN_MIN_DURATIONS) {
        snprintf(msg, sizeof(msg),
                 "no valid IR frame after %d ms (limit %d s); press the button %s, aimed at the device",
                 elapsed_ms, timeout_s, presses == 1 ? "once" : "twice");
        res = result_err("learn_timeout", msg);
        goto out;
    }
    if (presses == 2 && err2 == ESP_ERR_TIMEOUT) {
        snprintf(msg, sizeof(msg),
                 "got first IR frame (%u durations) but timed out waiting for second press after %d ms",
                 (unsigned)n1, elapsed_ms);
        res = result_err("learn_timeout", msg);
        goto out;
    }
    if (presses == 2 && !frames_match(d1, n1, d2, n2)) {
        /* Stateful AC remotes land here by design (on != off code):
         * point the caller at the single-press path instead of
         * telling them to press the same button again forever. */
        snprintf(msg, sizeof(msg),
                 "two frames differ (n1=%u, n2=%u); AC/stateful remote? learn on/off separately with presses=1",
                 (unsigned)n1, (unsigned)n2);
        res = result_err("learn_mismatch", msg);
        goto out;
    }

    ir_code_t code = {0};
    snprintf(code.device, sizeof(code.device), "%s", device);
    snprintf(code.action, sizeof(code.action), "%s", action);
    code.carrier_hz = IR_DEFAULT_CARRIER;
    code.repeat_gap_ms = 110;
    if (pana_decode(d1, n1, code.pana_state)) {
        /* v2.26: store raw durations for exact replay; re-encoding
         * the decoded state beeped Mason's AC but did not turn it on. */
        code.protocol = IR_PROTO_RAW;
        code.carrier_hz = PANA_CARRIER_HZ;
        code.raw_count = n1;
        code.raw_durations = malloc(n1 * 2);
        if (!code.raw_durations) {
            res = result_err("no_mem", "out of memory");
            goto out;
        }
        memcpy(code.raw_durations, d1, n1 * 2);
    } else if (nec_decode(d1, n1, &code.nec_address, &code.nec_command)) {
        code.protocol = IR_PROTO_NEC;
    } else {
        code.protocol = IR_PROTO_RAW;
        code.raw_count = n1;
        code.raw_durations = malloc(n1 * 2);
        if (!code.raw_durations) {
            res = result_err("no_mem", "out of memory");
            goto out;
        }
        memcpy(code.raw_durations, d1, n1 * 2);
    }

    char id[8];
    if (idx >= 0) {
        snprintf(id, sizeof(id), "%s", s_index[idx].id);
    } else {
        snprintf(id, sizeof(id), "a%02d", (s_index_count + 1) % 100);
    }
    esp_err_t err = blob_store(id, &code);
    esp_err_t sd_err = sd_blob_store(&code);
    bool sd_stored = sd_err == ESP_OK;
    if (err != ESP_OK && sd_stored) {
        ESP_LOGW(TAG, "ir learn: NVS store failed (%s), SD copy kept",
                 esp_err_to_name(err));
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        ir_index_entry_t *e = (idx >= 0) ? &s_index[idx]
                                         : &s_index[s_index_count++];
        snprintf(e->id, sizeof(e->id), "%s", id);
        snprintf(e->device, sizeof(e->device), "%s", device);
        snprintf(e->action, sizeof(e->action), "%s", action);
        e->protocol = code.protocol;
        e->carrier_hz = code.carrier_hz;
        err = index_save();
    }
    if (err == ESP_OK) {
        res = result_ok();
        res.protocol_valid = true;
        res.protocol = code.protocol;
        res.carrier_hz = code.carrier_hz;
        res.nec_address = code.nec_address;
        res.nec_command = code.nec_command;
        res.symbols = n1;
        res.stored = true;
        res.sd_stored = sd_stored;
    } else {
        res = result_err("storage_error", "failed to store code in NVS");
    }
    ir_code_free(&code);
out:
    res.ignored_short = s_learn_ignored_short;
    res.ignored_repeat = s_learn_ignored_repeat;
    res.seen_max_durations = s_learn_seen_max;
    res.learn_presses = presses;
    res.duration_ms = (int)((esp_timer_get_time() - learn_t0) / 1000);
    free(d1);
    free(d2);
    xSemaphoreGive(s_lock);
    return res;
}

ir_result_t ir_import(const char *device, const char *action,
                      const uint8_t *pana_state,
                      const uint16_t *raw, uint16_t raw_count,
                      uint16_t carrier_hz, bool overwrite)
{
    if (!s_inited) return result_err("not_inited", "IR module not initialised");
    if (!name_valid(device) || !name_valid(action))
        return result_err("router_rejected", "device/action must be [A-Za-z0-9_-], <32 chars");
    if ((pana_state == NULL) == (raw == NULL))
        return result_err("router_rejected", "give exactly one of state_hex or durations");
    if (raw && (raw_count < IR_LEARN_MIN_DURATIONS || raw_count > IR_MAX_RAW_DURATIONS))
        return result_err("router_rejected", "durations count must be 16..1024");
    if (carrier_hz && (carrier_hz < 30000 || carrier_hz > 60000))
        return result_err("router_rejected", "carrier_hz must be 30000..60000");
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int idx = index_find(device, action);
    if (idx >= 0 && !overwrite) {
        xSemaphoreGive(s_lock);
        return result_err("already_exists", "code exists; pass overwrite=true to replace");
    }
    if (idx < 0 && s_index_count >= IR_MAX_CODES) {
        xSemaphoreGive(s_lock);
        return result_err("storage_full", "code store full (64 entries)");
    }
    ir_code_t code = {0};
    snprintf(code.device, sizeof(code.device), "%s", device);
    snprintf(code.action, sizeof(code.action), "%s", action);
    code.repeat_gap_ms = 110;
    if (pana_state) {
        static const uint8_t hdr[5] = {0x02, 0x20, 0xE0, 0x04, 0x00};
        if (memcmp(pana_state, hdr, 5) != 0 || memcmp(pana_state + 8, hdr, 5) != 0 ||
            pana_state[26] != pana_checksum(pana_state)) {
            xSemaphoreGive(s_lock);
            return result_err("router_rejected", "Panasonic state header/checksum invalid");
        }
        code.protocol = IR_PROTO_PANASONIC_AC;
        code.carrier_hz = carrier_hz ? carrier_hz : PANA_CARRIER_HZ;
        memcpy(code.pana_state, pana_state, IR_PANASONIC_STATE_LEN);
    } else {
        code.protocol = IR_PROTO_RAW;
        code.carrier_hz = carrier_hz ? carrier_hz : IR_DEFAULT_CARRIER;
        code.raw_count = raw_count;
        code.raw_durations = malloc(raw_count * 2);
        if (!code.raw_durations) {
            xSemaphoreGive(s_lock);
            return result_err("no_mem", "out of memory");
        }
        memcpy(code.raw_durations, raw, raw_count * 2);
        uint8_t st[IR_PANASONIC_STATE_LEN];
        if (pana_decode(raw, raw_count, st)) {
            code.protocol = IR_PROTO_PANASONIC_AC;
            code.carrier_hz = carrier_hz ? carrier_hz : PANA_CARRIER_HZ;
            memcpy(code.pana_state, st, sizeof(st));
            ir_code_free(&code);
        }
    }
    char id[8];
    if (idx >= 0) snprintf(id, sizeof(id), "%s", s_index[idx].id);
    else snprintf(id, sizeof(id), "a%02d", (s_index_count + 1) % 100);
    esp_err_t err = blob_store(id, &code);
    esp_err_t sd_err = sd_blob_store(&code);
    bool sd_stored = sd_err == ESP_OK;
    if (err != ESP_OK && sd_stored) err = ESP_OK;
    ir_result_t res;
    if (err == ESP_OK) {
        ir_index_entry_t *e = (idx >= 0) ? &s_index[idx] : &s_index[s_index_count++];
        snprintf(e->id, sizeof(e->id), "%s", id);
        snprintf(e->device, sizeof(e->device), "%s", device);
        snprintf(e->action, sizeof(e->action), "%s", action);
        e->protocol = code.protocol;
        e->carrier_hz = code.carrier_hz;
        err = index_save();
    }
    if (err == ESP_OK) {
        res = result_ok();
        res.protocol_valid = true;
        res.protocol = code.protocol;
        res.carrier_hz = code.carrier_hz;
        res.symbols = raw_count;
        res.stored = true;
        res.sd_stored = sd_stored;
    } else {
        res = result_err("storage_error", "failed to store imported code");
    }
    ir_code_free(&code);
    xSemaphoreGive(s_lock);
    return res;
}

ir_result_t ir_delete(const char *device, const char *action)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int idx = index_find(device, action);
    if (idx < 0) {
        xSemaphoreGive(s_lock);
        return result_err("code_not_found", "no such device/action");
    }
    char key[16];
    snprintf(key, sizeof(key), "c_%s", s_index[idx].id);
    nvs_handle_t h;
    if (nvs_open(IR_NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, key);
        nvs_commit(h);
        nvs_close(h);
    }
    if (sd_ready() && s_sd.remove_file) {
        char path[128];
        sd_code_path(path, sizeof(path), device, action);
        s_sd.remove_file(path);
    }
    memmove(&s_index[idx], &s_index[idx + 1],
            (s_index_count - idx - 1) * sizeof(ir_index_entry_t));
    s_index_count--;
    index_save();
    xSemaphoreGive(s_lock);
    return result_ok();
}

int ir_list_json(char *buf, size_t buf_len)
{
    int off = snprintf(buf, buf_len, "[");
    for (int i = 0; i < s_index_count; i++) {
        int w = snprintf(buf + off, buf_len - off,
            "%s{\"device\":\"%s\",\"action\":\"%s\",\"protocol\":\"%s\"}",
            i ? "," : "", s_index[i].device, s_index[i].action,
            s_index[i].protocol == IR_PROTO_NEC ? "nec" :
            s_index[i].protocol == IR_PROTO_PANASONIC_AC ? "panasonic_ac" : "raw");
        if (w < 0 || off + w >= (int)buf_len) return -1;
        off += w;
    }
    if (off + 2 > (int)buf_len) return -1;
    off += snprintf(buf + off, buf_len - off, "]");
    return off;
}

/* ------------------------------------------------------------------ */
/* v2.25: SD code library (.ir files) + TX self-test                   */
/* Library layout on SD: /sdcard/ir/<Category>/<Brand>/<file>.ir      */
/* Flipper-IRDB format, parsed on demand, nothing baked into flash.   */
/* ------------------------------------------------------------------ */
#define IR_LIB_MAX_FILE   (256 * 1024)
#define IR_LIB_MAX_RAW    2048

static bool lib_path_ok(const char *path)
{
    if (!path || strncmp(path, "/sdcard/ir/", 11) != 0) return false;
    if (strstr(path, "..")) return false;
    size_t n = strlen(path);
    if (n < 15 || n > 180) return false;
    for (const char *p = path; *p; p++) {
        char c = *p;
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '/' || c == '_' ||
              c == '-' || c == '.' || c == '+'))
            return false;
    }
    return true;
}

/* Encode parsed-protocol entry into durations. Returns count or 0. */
static uint16_t lib_encode_parsed(const char *proto, const uint8_t addr[4],
                                  const uint8_t cmd[4], uint16_t *d,
                                  uint16_t cap)
{
    uint16_t n = 0;
    if (strcmp(proto, "NEC") == 0 || strcmp(proto, "NECext") == 0 ||
        strcmp(proto, "Samsung32") == 0) {
        uint8_t b[4];
        if (strcmp(proto, "NEC") == 0) {
            b[0] = addr[0]; b[1] = ~addr[0]; b[2] = cmd[0]; b[3] = ~cmd[0];
        } else if (strcmp(proto, "Samsung32") == 0) {
            b[0] = addr[0]; b[1] = addr[0]; b[2] = cmd[0]; b[3] = ~cmd[0];
        } else {
            b[0] = addr[0]; b[1] = addr[1]; b[2] = cmd[0]; b[3] = cmd[1];
        }
        bool samsung = strcmp(proto, "Samsung32") == 0;
        if (cap < 67) return 0;
        d[n++] = samsung ? 4500 : 9000;
        d[n++] = 4500;
        for (int i = 0; i < 32; i++) {
            int bit = (b[i / 8] >> (i % 8)) & 1;
            d[n++] = 562;
            d[n++] = bit ? 1687 : 562;
        }
        d[n++] = 562;
        return n;
    }
    if (strcmp(proto, "SIRC") == 0 || strcmp(proto, "SIRC15") == 0 ||
        strcmp(proto, "SIRC20") == 0) {
        int addr_bits = strcmp(proto, "SIRC") == 0 ? 5 :
                        strcmp(proto, "SIRC15") == 0 ? 8 : 13;
        uint32_t bits = (uint32_t)(cmd[0] & 0x7F) |
                        ((uint32_t)(addr[0] | (addr[1] << 8)) << 7);
        int total = 7 + addr_bits;
        if (cap < (uint16_t)(2 + total * 2)) return 0;
        d[n++] = 2400; d[n++] = 600;
        for (int i = 0; i < total; i++) {
            d[n++] = ((bits >> i) & 1) ? 1200 : 600;
            d[n++] = 600;
        }
        return n;
    }
    if (strcmp(proto, "RC5") == 0 || strcmp(proto, "RC6") == 0) {
        /* Manchester: build level runs then merge. RC5: 889us half-bits,
         * start 1,1 toggle 0, addr 5 MSB, cmd 6 MSB, 36kHz.
         * RC6 mode 0: leader 2666/889, start 1, mode 000, trailer
         * toggle double-width, addr 8, cmd 8, 36kHz, half-bit 444us. */
        bool rc6 = strcmp(proto, "RC6") == 0;
        uint16_t half = rc6 ? 444 : 889;
        uint8_t levels[64];
        int ln = 0;
        if (rc6) {
            /* leader handled as durations directly below via marker */
            levels[ln++] = 2; /* special: leader */
        }
        /* bit 1 = mark-then-space (RC5), space-then-mark (RC6) */
        #define PUSH_BIT(bit) do { \
            int first = rc6 ? !(bit) : (bit); \
            levels[ln++] = first; levels[ln++] = !first; } while (0)
        if (!rc6) { PUSH_BIT(1); PUSH_BIT(1); PUSH_BIT(0); }
        else { PUSH_BIT(1); PUSH_BIT(0); PUSH_BIT(0); PUSH_BIT(0);
               /* trailer: double-width toggle 0 */
               levels[ln++] = 1; levels[ln++] = 1;
               levels[ln++] = 0; levels[ln++] = 0; }
        int addr_bits = rc6 ? 8 : 5;
        int cmd_bits = rc6 ? 8 : 6;
        for (int i = addr_bits - 1; i >= 0; i--)
            PUSH_BIT((addr[0] >> i) & 1);
        for (int i = cmd_bits - 1; i >= 0; i--)
            PUSH_BIT((cmd[0] >> i) & 1);
        #undef PUSH_BIT
        int prev_level = -1;
        for (int i = 0; i < ln; i++) {
            if (levels[i] == 2) {
                if (n + 2 > cap) return 0;
                d[n++] = 2666; d[n++] = 889;
                prev_level = 0;
                continue;
            }
            if (levels[i] == prev_level) {
                d[n - 1] += half;
            } else {
                if (n + 1 > cap) return 0;
                d[n++] = half;
                prev_level = levels[i];
            }
        }
        /* RC5 frame must start with a mark; leader-less merge above
         * starts at first half-bit which is a mark for RC5 start=1. */
        return n;
    }
    return 0; /* Kaseikyo/RCA/Pioneer etc: unsupported, caller reports */
}

static bool lib_parse_hex4(const char *s, uint8_t out[4])
{
    for (int i = 0; i < 4; i++) {
        while (*s == ' ') s++;
        char *end = NULL;
        long v = strtol(s, &end, 16);
        if (end == s || v < 0 || v > 255) return false;
        out[i] = (uint8_t)v;
        s = end;
    }
    return true;
}

/* Send one named entry from a Flipper .ir file on SD. */
ir_result_t ir_send_file(const char *path, const char *name, int repeat)
{
    if (!s_inited) return result_err("not_inited", "IR module not initialised");
    if (!lib_path_ok(path))
        return result_err("router_rejected", "path must be under /sdcard/ir/");
    if (!name || !*name || strlen(name) > 48)
        return result_err("router_rejected", "name required");
    if (repeat < 1 || repeat > 3)
        return result_err("router_rejected", "repeat must be 1..3");
    if (!sd_ready() || !s_sd.read_file)
        return result_err("sd_not_mounted", "SD card not mounted");

    char *buf = heap_caps_malloc(IR_LIB_MAX_FILE, MALLOC_CAP_SPIRAM);
    if (!buf) buf = malloc(IR_LIB_MAX_FILE);
    if (!buf) return result_err("out_of_memory", "library buffer");
    size_t len = 0;
    esp_err_t err = s_sd.read_file(path, (uint8_t *)buf,
                                   IR_LIB_MAX_FILE - 1, &len);
    if (err != ESP_OK || len == 0) {
        free(buf);
        return result_err("code_not_found", "cannot read .ir file on SD");
    }
    buf[len] = '\0';

    /* Walk entries: name:/type:/frequency:/data: or protocol:/address:/command: */
    uint16_t *dur = heap_caps_malloc(IR_LIB_MAX_RAW * sizeof(uint16_t),
                                     MALLOC_CAP_SPIRAM);
    if (!dur) dur = malloc(IR_LIB_MAX_RAW * sizeof(uint16_t));
    if (!dur) { free(buf); return result_err("out_of_memory", "durations"); }
    uint16_t dur_n = 0;
    uint32_t carrier = IR_DEFAULT_CARRIER;
    bool found = false, unsupported = false;
    char cur_name[64] = "", cur_type[16] = "", cur_proto[24] = "";
    uint8_t addr[4] = {0}, cmd[4] = {0};
    bool have_addr = false, have_cmd = false;

    char *save = NULL;
    for (char *line = strtok_r(buf, "\r\n", &save); line && !found;
         line = strtok_r(NULL, "\r\n", &save)) {
        if (strncmp(line, "name:", 5) == 0) {
            /* previous entry complete? checked at its data/command line */
            snprintf(cur_name, sizeof(cur_name), "%s", line + 5);
            char *p = cur_name;
            while (*p == ' ') p++;
            memmove(cur_name, p, strlen(p) + 1);
            cur_type[0] = cur_proto[0] = '\0';
            have_addr = have_cmd = false;
            carrier = IR_DEFAULT_CARRIER;
        } else if (strncmp(line, "type:", 5) == 0) {
            sscanf(line + 5, " %15s", cur_type);
        } else if (strncmp(line, "frequency:", 10) == 0) {
            carrier = (uint32_t)strtol(line + 10, NULL, 10);
            if (carrier < 20000 || carrier > 60000)
                carrier = IR_DEFAULT_CARRIER;
        } else if (strncmp(line, "protocol:", 9) == 0) {
            sscanf(line + 9, " %23s", cur_proto);
            if (strcmp(cur_proto, "RC5") == 0 ||
                strcmp(cur_proto, "RC6") == 0)
                carrier = 36000;
        } else if (strncmp(line, "address:", 8) == 0) {
            have_addr = lib_parse_hex4(line + 8, addr);
        } else if (strncmp(line, "command:", 8) == 0) {
            have_cmd = lib_parse_hex4(line + 8, cmd);
            if (strcmp(cur_name, name) == 0 &&
                strcmp(cur_type, "parsed") == 0 && have_addr && have_cmd) {
                dur_n = lib_encode_parsed(cur_proto, addr, cmd, dur,
                                          IR_LIB_MAX_RAW);
                if (dur_n) found = true; else unsupported = true;
            }
        } else if (strncmp(line, "data:", 5) == 0) {
            if (strcmp(cur_name, name) == 0 &&
                strcmp(cur_type, "raw") == 0) {
                const char *q = line + 5;
                dur_n = 0;
                while (*q && dur_n < IR_LIB_MAX_RAW) {
                    char *end = NULL;
                    long v = strtol(q, &end, 10);
                    if (end == q) break;
                    if (v < 50) v = 50;
                    if (v > 60000) v = 60000;
                    dur[dur_n++] = (uint16_t)v;
                    q = end;
                }
                if (dur_n >= 4) found = true;
            }
        }
    }
    free(buf);
    if (!found) {
        free(dur);
        return result_err(unsupported ? "unsupported_protocol" : "code_not_found",
                          unsupported ? "protocol not supported yet"
                                      : "entry name not in .ir file");
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    int64_t now = esp_timer_get_time();
    if (now - s_last_send_us < IR_MIN_SEND_GAP_MS * 1000) {
        xSemaphoreGive(s_lock);
        free(dur);
        return result_err("tx_busy", "send rate limit: wait 1s between sends");
    }
    size_t pairs = (dur_n + 1) / 2;
    rmt_symbol_word_t *syms = heap_caps_calloc(pairs, sizeof(*syms),
                                               MALLOC_CAP_SPIRAM);
    if (!syms) syms = calloc(pairs, sizeof(*syms));
    if (!syms) {
        xSemaphoreGive(s_lock);
        free(dur);
        return result_err("out_of_memory", "symbols");
    }
    for (size_t i = 0; i < pairs; i++) {
        syms[i].duration0 = dur[i * 2];
        syms[i].level0 = 1;
        syms[i].duration1 = (i * 2 + 1 < dur_n) ? dur[i * 2 + 1] : 0;
        syms[i].level1 = 0;
    }
    apply_carrier((uint16_t)carrier);
    int64_t t0 = esp_timer_get_time();
    int sent = 0;
    err = ESP_OK;
    for (int r = 0; r < repeat && err == ESP_OK; r++) {
        err = transmit_symbols(syms, pairs);
        if (err == ESP_OK) {
            sent++;
            if (r + 1 < repeat) vTaskDelay(pdMS_TO_TICKS(110));
        }
    }
    s_last_send_us = esp_timer_get_time();
    free(syms);
    free(dur);
    xSemaphoreGive(s_lock);
    ir_result_t res = (err == ESP_OK) ? result_ok()
                                      : result_err("tx_failed", "RMT transmit failed");
    res.protocol = IR_PROTO_RAW;
    res.protocol_valid = err == ESP_OK;
    res.carrier_hz = (uint16_t)carrier;
    res.symbols = dur_n;
    res.sent_frames = sent;
    res.duration_ms = (int)((esp_timer_get_time() - t0) / 1000);
    return res;
}

/* List one SD library directory as JSON array of names. */
typedef struct { char *buf; size_t cap; int off; int count; } lib_list_ctx_t;
static bool lib_list_cb(const char *name, void *vctx)
{
    lib_list_ctx_t *c = vctx;
    /* names come from our own library pack; still skip quote/backslash */
    if (strchr(name, '"') || strchr(name, '\\')) return true;
    int w = snprintf(c->buf + c->off, c->cap - c->off, "%s\"%s\"",
                     c->count ? "," : "", name);
    if (w < 0 || c->off + w >= (int)c->cap - 2) return false;
    c->off += w;
    c->count++;
    return true;
}
int ir_lib_list_json(const char *path, char *buf, size_t buf_len)
{
    if (!lib_path_ok(path) && strcmp(path, "/sdcard/ir") != 0 &&
        strcmp(path, "/sdcard/ir/") != 0)
        return -1;
    if (!sd_ready() || !s_sd.list_dir) return -2;
    lib_list_ctx_t c = {.buf = buf, .cap = buf_len, .off = 0, .count = 0};
    c.off = snprintf(buf, buf_len, "[");
    esp_err_t err = s_sd.list_dir(path, lib_list_cb, &c);
    if (err != ESP_OK) return -2;
    if (c.off + 2 > (int)buf_len) return -1;
    c.off += snprintf(buf + c.off, buf_len - c.off, "]");
    return c.off;
}

/* TX self-test: transmit a known NEC frame while own receiver listens,
 * decode what came back. Proves TX LED + carrier + waveform without
 * needing the appliance. Receiver must see the LED (same board). */
ir_result_t ir_selftest(void)
{
    if (!s_inited) return result_err("not_inited", "IR module not initialised");
    xSemaphoreTake(s_lock, portMAX_DELAY);
    EXT_RAM_BSS_ATTR static rmt_symbol_word_t rx_buf[IR_RX_SYMBOLS];
    rmt_receive_config_t rx_cfg = {
        .signal_range_min_ns = 1250,
        .signal_range_max_ns = 20000000,
    };
    while (xSemaphoreTake(s_rx_done, 0) == pdTRUE) { }
    rmt_disable(s_rx_chan);
    while (xSemaphoreTake(s_rx_done, 0) == pdTRUE) { }
    esp_err_t err = rmt_enable(s_rx_chan);
    if (err != ESP_OK) {
        xSemaphoreGive(s_lock);
        return result_err("rx_failed", "cannot enable receiver");
    }
    err = rmt_receive(s_rx_chan, rx_buf, sizeof(rx_buf), &rx_cfg);
    if (err != ESP_OK) {
        rmt_disable(s_rx_chan);
        xSemaphoreGive(s_lock);
        return result_err("rx_failed", "cannot start receive");
    }
    apply_carrier(IR_DEFAULT_CARRIER);
    rmt_symbol_word_t syms[34];
    size_t n = nec_encode_symbols(0x00FF, 0xA55A, syms);
    err = transmit_symbols(syms, n);
    bool got = xSemaphoreTake(s_rx_done, pdMS_TO_TICKS(2000)) == pdTRUE;
    rmt_disable(s_rx_chan);
    while (xSemaphoreTake(s_rx_done, 0) == pdTRUE) { }
    xSemaphoreGive(s_lock);
    if (err != ESP_OK)
        return result_err("tx_failed", "RMT transmit failed");
    if (!got)
        return result_err("selftest_no_rx",
                          "transmitted but own receiver heard nothing");
    uint16_t dur[160];
    uint16_t dn = 0;
    for (size_t i = 0; i < s_rx_frame.count && dn + 1 < 160; i++) {
        dur[dn++] = s_rx_frame.symbols[i].duration0;
        if (s_rx_frame.symbols[i].duration1)
            dur[dn++] = s_rx_frame.symbols[i].duration1;
    }
    while (dn > 0 && dur[dn - 1] > 12000) dn--;
    uint16_t addr = 0, cmdv = 0;
    bool ok = nec_decode(dur, dn, &addr, &cmdv) &&
              addr == 0x00FF && cmdv == 0xA55A;
    ir_result_t res = ok ? result_ok()
        : result_err("selftest_mismatch",
                     "receiver heard a frame but it does not match sent NEC");
    res.protocol = IR_PROTO_NEC;
    res.protocol_valid = true;
    res.carrier_hz = IR_DEFAULT_CARRIER;
    res.symbols = dn;
    res.sent_frames = 1;
    res.seen_max_durations = dn;
    snprintf(res.message, sizeof(res.message),
             "rx %u durations addr=%04X cmd=%04X", dn, addr, cmdv);
    return res;
}
