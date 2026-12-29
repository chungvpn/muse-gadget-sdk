#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/spi_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* CoreS3: LCD and microSD share one SPI bus.
   SCK=GPIO36 MOSI=GPIO37 MISO=GPIO35 SD_CS=GPIO4 LCD_CS=GPIO3.
   GPIO35 is also LCD DC (output, 3-wire mode) -> direction conflict.
   This module owns bus arbitration and GPIO35 direction switching.
   LCD code MUST take xb_spi3_acquire_lcd() before any LCD SPI traffic
   and xb_spi3_release_lcd() after; SD access goes through this module. */

typedef struct {
    spi_host_device_t host; /* default SPI3_HOST; match LCD driver config */
    int sd_clock_khz;       /* start 4000, raise only after verification */
} xb_sd35_config_t;

/* Mount SD lazily, AFTER the BSP/LCD owns SPI3 (v2.17). Never call
   before display init: initializing SPI3 first made the BSP's
   error-checked spi_bus_initialize abort (v2 boot loop). Reuses the
   BSP bus (INVALID_STATE), holds the flush-pause hook across mount
   traffic, and never reconfigures LCD CS (GPIO3) -- gpio_config on it
   drops the SPI matrix routing. Failure is non-fatal to the caller. */
/* Flush arbitration hooks (A+B): pause() must stop LVGL flushing
 * (display lock) before SD traffic; resume(full_redraw) invalidates the
 * whole screen and releases. Registered by app layer; NULL = no-op. */
typedef bool (*xb_sd_flush_pause_cb)(void);
typedef void (*xb_sd_flush_resume_cb)(bool full_redraw);
void xb_sd35_set_flush_hooks(xb_sd_flush_pause_cb pause_cb,
                             xb_sd_flush_resume_cb resume_cb);

esp_err_t xb_sd35_init_and_mount(const xb_sd35_config_t *cfg,
                                 const char *mount_point);
esp_err_t xb_sd35_unmount(void);
bool xb_sd35_is_mounted(void);

/* LCD arbitration. acquire blocks until SD is idle and GPIO35 is
   restored to output (DC). dc_level is the DC level to restore. */
esp_err_t xb_spi3_acquire_lcd(int timeout_ms);
esp_err_t xb_spi3_release_lcd(int dc_level);

/* Write file under SD arbitration (GPIO35=input during SD traffic).
   Path is absolute, e.g. /sdcard/captures/a.jpg. Parent dir must exist. */
esp_err_t xb_sd35_write_file(const char *path, const uint8_t *data, size_t len);
esp_err_t xb_sd35_mkdir(const char *path);
/* Read whole file (cap bytes). ESP_ERR_NOT_FOUND if absent,
 * ESP_ERR_INVALID_SIZE if larger than cap. */
esp_err_t xb_sd35_read_file(const char *path, uint8_t *buf, size_t cap,
                            size_t *len_out);
esp_err_t xb_sd35_remove_file(const char *path);
/* List entry names in dir. Names are collected under arbitration and
 * callbacks run after release, so cb may call back into this module
 * (nested listing). cb returning false stops. Missing dir = NOT_FOUND. */
typedef bool (*xb_sd_list_cb)(const char *name, void *ctx);
esp_err_t xb_sd35_list_dir(const char *path, xb_sd_list_cb cb, void *ctx);

/* Verification: write deterministic pattern, read back, byte-compare.
   Returns ESP_OK only on exact match. size_bytes e.g. 10*1024*1024. */
esp_err_t xb_sd35_verify_rw(const char *path, size_t size_bytes,
                            int64_t *write_ms, int64_t *read_ms);

#ifdef __cplusplus
}
#endif
