#include "xb_sd35.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <dirent.h>
#include <errno.h>
#include <unistd.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdmmc_cmd.h"
#include "esp_rom_crc.h"
#include "soc/gpio_sig_map.h"
#include "esp_rom_gpio.h"

static const char *TAG = "xb_sd35";

#define PIN_SCK   36
#define PIN_MOSI  37
#define PIN_MISO  35 /* also LCD DC */
#define PIN_SD_CS 4
#define PIN_LCD_CS 3

static SemaphoreHandle_t s_bus_mutex; /* owns SPI3 + GPIO35 direction */
static sdmmc_card_t *s_card;
static bool s_mounted;
static char s_mount_point[32] = "/sdcard";

static xb_sd_flush_pause_cb s_pause_cb;
static xb_sd_flush_resume_cb s_resume_cb;
static bool s_flush_paused;
void xb_sd35_set_flush_hooks(xb_sd_flush_pause_cb pause_cb,
                             xb_sd_flush_resume_cb resume_cb)
{
    s_pause_cb = pause_cb;
    s_resume_cb = resume_cb;
}

static void gpio35_as_miso_input(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_MISO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    /* gpio_config() drops the matrix routing; restore SPI3 MISO input.
     * BSP spi_bus_config miso_io_num is GPIO35 (BSP_SD_SPI_MISO). */
    esp_rom_gpio_connect_in_signal(PIN_MISO, SPI3_Q_IN_IDX, false);
}

/* Restore GPIO35 as LCD DC, open-drain + input-enable + pull-up
 * (administrative A scheme): esp_lcd panel IO (BSP uses
 * esp_lcd_new_panel_io_spi, dc_gpio_num=GPIO35) re-enables output in
 * its pre-transaction callback and disables it after, setting the
 * level per transaction; OD+pull-up means DC=1 releases the line and
 * never fights the SD card's MISO drive. */
static void gpio35_as_dc_output(int level)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_MISO,
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(PIN_MISO, level ? 1 : 0);
}

esp_err_t xb_sd35_init_and_mount(const xb_sd35_config_t *cfg,
                                 const char *mount_point)
{
    if (s_mounted) return ESP_OK;
    if (!s_bus_mutex) {
        s_bus_mutex = xSemaphoreCreateMutex();
        if (!s_bus_mutex) return ESP_ERR_NO_MEM;
    }
    if (mount_point) {
        strncpy(s_mount_point, mount_point, sizeof(s_mount_point) - 1);
    }
    spi_host_device_t host = cfg ? cfg->host : SPI3_HOST;
    int clock_khz = (cfg && cfg->sd_clock_khz > 0) ? cfg->sd_clock_khz : 4000;

    /* Hold LVGL flush (display lock) across mount traffic: LCD and SD
     * share SPI3 + GPIO35. Do NOT gpio_config LCD CS (GPIO3): that
     * drops its SPI matrix routing (v2 second fault). Panel IO keeps
     * LCD CS idle high between transactions. */
    bool paused = false;
    if (s_pause_cb) {
        if (!s_pause_cb()) return ESP_ERR_TIMEOUT;
        paused = true;
    }
    gpio_config_t cs_io = {
        .pin_bit_mask = (1ULL << PIN_SD_CS),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cs_io);
    gpio_set_level(PIN_SD_CS, 1);
    gpio35_as_miso_input();

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };
    esp_err_t err = spi_bus_initialize(host, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        /* INVALID_STATE = bus already initialized by LCD driver; reuse it.
           Integration must ensure pins match; see README. */
        ESP_LOGE(TAG, "spi_bus_initialize: %s", esp_err_to_name(err));
        gpio35_as_dc_output(1);
        if (paused && s_resume_cb) s_resume_cb(true);
        return err;
    }

    sdmmc_host_t sd_host = SDSPI_HOST_DEFAULT();
    sd_host.slot = host;
    sd_host.max_freq_khz = clock_khz;

    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = PIN_SD_CS;
    slot.host_id = host;

    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024,
    };
    err = esp_vfs_fat_sdspi_mount(s_mount_point, &sd_host, &slot,
                                  &mount_cfg, &s_card);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SD mount failed: %s", esp_err_to_name(err));
        gpio35_as_dc_output(1);
        if (paused && s_resume_cb) s_resume_cb(true);
        return err;
    }
    s_mounted = true;
    ESP_LOGI(TAG, "SD mounted at %s, clock %d kHz", s_mount_point, clock_khz);
    /* Leave GPIO35 as DC output for LCD until first SD access. */
    gpio35_as_dc_output(1);
    if (paused && s_resume_cb) s_resume_cb(true);
    return ESP_OK;
}

esp_err_t xb_sd35_unmount(void)
{
    if (!s_mounted) return ESP_OK;
    esp_err_t err = esp_vfs_fat_sdcard_unmount(s_mount_point, s_card);
    if (err == ESP_OK) {
        s_mounted = false;
        s_card = NULL;
    }
    return err;
}

bool xb_sd35_is_mounted(void) { return s_mounted; }

esp_err_t xb_spi3_acquire_lcd(int timeout_ms)
{
    if (!s_bus_mutex) return ESP_ERR_INVALID_STATE;
    TickType_t ticks = timeout_ms < 0 ? portMAX_DELAY
                                      : pdMS_TO_TICKS(timeout_ms);
    if (xSemaphoreTake(s_bus_mutex, ticks) != pdTRUE) return ESP_ERR_TIMEOUT;
    gpio35_as_dc_output(1);
    return ESP_OK;
}

esp_err_t xb_spi3_release_lcd(int dc_level)
{
    if (!s_bus_mutex) return ESP_ERR_INVALID_STATE;
    gpio35_as_dc_output(dc_level);
    xSemaphoreGive(s_bus_mutex);
    return ESP_OK;
}

/* Internal: take bus for SD, GPIO35 -> input. Caller must release. */
static esp_err_t sd_acquire(int timeout_ms)
{
    if (!s_bus_mutex) return ESP_ERR_INVALID_STATE;
    TickType_t ticks = timeout_ms < 0 ? portMAX_DELAY
                                      : pdMS_TO_TICKS(timeout_ms);
    if (xSemaphoreTake(s_bus_mutex, ticks) != pdTRUE) return ESP_ERR_TIMEOUT;
    /* A: stop LVGL flush before any SD traffic on the shared bus. */
    if (s_pause_cb && !s_pause_cb()) {
        xSemaphoreGive(s_bus_mutex);
        return ESP_ERR_TIMEOUT;
    }
    s_flush_paused = s_pause_cb != NULL;
    gpio35_as_miso_input();
    return ESP_OK;
}

static void sd_release(void)
{
    gpio_set_level(PIN_SD_CS, 1);
    gpio35_as_dc_output(1);
    /* B: full-screen redraw after SD traffic, then resume flushing. */
    if (s_flush_paused && s_resume_cb) s_resume_cb(true);
    s_flush_paused = false;
    xSemaphoreGive(s_bus_mutex);
}

esp_err_t xb_sd35_write_file(const char *path, const uint8_t *data, size_t len)
{
    if (!s_mounted) return ESP_ERR_INVALID_STATE;
    esp_err_t err = sd_acquire(3000);
    if (err != ESP_OK) return err;
    /* Temp file + fsync + read-back CRC verify + rename: a torn write
     * never replaces the previous file, corruption is reported. */
    char tmp[160];
    if (snprintf(tmp, sizeof(tmp), "%s.tmp", path) >= (int)sizeof(tmp)) {
        sd_release();
        return ESP_ERR_INVALID_ARG;
    }
    err = ESP_FAIL;
    FILE *f = fopen(tmp, "wb");
    if (f) {
        bool ok = fwrite(data, 1, len, f) == len && fflush(f) == 0
                  && fsync(fileno(f)) == 0;
        fclose(f);
        if (ok) {
            uint32_t want = esp_rom_crc32_le(0, data, len);
            uint32_t got = 0;
            size_t total = 0;
            f = fopen(tmp, "rb");
            if (f) {
                uint8_t buf[1024];
                size_t n;
                while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
                    got = esp_rom_crc32_le(got, buf, n);
                    total += n;
                }
                fclose(f);
                ok = total == len && got == want;
            } else ok = false;
        }
        if (ok) { remove(path); if (rename(tmp, path) == 0) err = ESP_OK; }
        else remove(tmp);
    }
    sd_release();
    return err;
}

esp_err_t xb_sd35_mkdir(const char *path)
{
    if (!s_mounted) return ESP_ERR_INVALID_STATE;
    esp_err_t err = sd_acquire(3000);
    if (err != ESP_OK) return err;
    int r = mkdir(path, 0777);
    sd_release();
    return (r == 0) ? ESP_OK : ESP_FAIL; /* EEXIST also lands here; check errno at call site if needed */
}

esp_err_t xb_sd35_read_file(const char *path, uint8_t *buf, size_t cap,
                            size_t *len_out)
{
    if (!s_mounted) return ESP_ERR_INVALID_STATE;
    esp_err_t err = sd_acquire(3000);
    if (err != ESP_OK) return err;
    err = ESP_FAIL;
    FILE *f = fopen(path, "rb");
    if (!f) {
        err = errno == ENOENT ? ESP_ERR_NOT_FOUND : ESP_FAIL;
    } else {
        size_t n = fread(buf, 1, cap, f);
        if (n == cap && fgetc(f) != EOF) err = ESP_ERR_INVALID_SIZE;
        else if (ferror(f)) err = ESP_FAIL;
        else { err = ESP_OK; if (len_out) *len_out = n; }
        fclose(f);
    }
    sd_release();
    return err;
}

esp_err_t xb_sd35_remove_file(const char *path)
{
    if (!s_mounted) return ESP_ERR_INVALID_STATE;
    esp_err_t err = sd_acquire(3000);
    if (err != ESP_OK) return err;
    err = remove(path) == 0 ? ESP_OK
          : (errno == ENOENT ? ESP_ERR_NOT_FOUND : ESP_FAIL);
    sd_release();
    return err;
}

esp_err_t xb_sd35_list_dir(const char *path, xb_sd_list_cb cb, void *ctx)
{
    if (!s_mounted) return ESP_ERR_INVALID_STATE;
    /* Collect names under arbitration, call back after release so the
     * callback may list a subdirectory without deadlocking s_bus_mutex. */
    enum { MAX_NAMES = 64, NAME_LEN = 64 };
    char (*names)[NAME_LEN] = calloc(MAX_NAMES, NAME_LEN);
    if (!names) return ESP_ERR_NO_MEM;
    esp_err_t err = sd_acquire(3000);
    if (err != ESP_OK) { free(names); return err; }
    int count = 0;
    DIR *dir = opendir(path);
    if (!dir) {
        err = errno == ENOENT ? ESP_ERR_NOT_FOUND : ESP_FAIL;
    } else {
        struct dirent *ent;
        while (count < MAX_NAMES && (ent = readdir(dir)) != NULL) {
            if (strcmp(ent->d_name, ".") == 0 ||
                strcmp(ent->d_name, "..") == 0) continue;
            size_t nl = strnlen(ent->d_name, NAME_LEN - 1);
            memcpy(names[count], ent->d_name, nl);
            names[count][nl] = '\0';
            count++;
        }
        closedir(dir);
        err = ESP_OK;
    }
    sd_release();
    if (err == ESP_OK && cb) {
        for (int i = 0; i < count; i++)
            if (!cb(names[i], ctx)) break;
    }
    free(names);
    return err;
}

static uint8_t pattern_byte(size_t i)
{
    return (uint8_t)((i * 2654435761u) >> 24);
}

esp_err_t xb_sd35_verify_rw(const char *path, size_t size_bytes,
                            int64_t *write_ms, int64_t *read_ms)
{
    if (!s_mounted) return ESP_ERR_INVALID_STATE;
    const size_t chunk = 4096;
    uint8_t *buf = malloc(chunk);
    if (!buf) return ESP_ERR_NO_MEM;
    esp_err_t err = sd_acquire(-1);
    if (err != ESP_OK) { free(buf); return err; }

    int64_t t0 = esp_timer_get_time();
    FILE *f = fopen(path, "wb");
    if (!f) { err = ESP_FAIL; goto done; }
    for (size_t off = 0; off < size_bytes; off += chunk) {
        size_t n = size_bytes - off < chunk ? size_bytes - off : chunk;
        for (size_t i = 0; i < n; i++) buf[i] = pattern_byte(off + i);
        if (fwrite(buf, 1, n, f) != n) { err = ESP_FAIL; break; }
    }
    fflush(f);
    if (fileno(f) >= 0) fsync(fileno(f));
    fclose(f);
    if (write_ms) *write_ms = (esp_timer_get_time() - t0) / 1000;
    if (err != ESP_OK) goto done;

    t0 = esp_timer_get_time();
    f = fopen(path, "rb");
    if (!f) { err = ESP_FAIL; goto done; }
    for (size_t off = 0; off < size_bytes; off += chunk) {
        size_t n = size_bytes - off < chunk ? size_bytes - off : chunk;
        if (fread(buf, 1, n, f) != n) { err = ESP_FAIL; break; }
        for (size_t i = 0; i < n; i++) {
            if (buf[i] != pattern_byte(off + i)) { err = ESP_ERR_INVALID_CRC; break; }
        }
        if (err != ESP_OK) break;
    }
    fclose(f);
    if (read_ms) *read_ms = (esp_timer_get_time() - t0) / 1000;

done:
    sd_release();
    free(buf);
    return err;
}
