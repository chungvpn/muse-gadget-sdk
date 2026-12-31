/*
 * ir_cmd.h - StackChan K151 IR command module (ESP-IDF, RMT new API)
 *
 * Design: LLM may only send named, learned codes. Raw waveforms are
 * produced only in learn mode on-device and stored in NVS.
 * TX = GPIO5, RX = GPIO10 (IRM56384, demodulated output).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IR_TX_GPIO          5
#define IR_RX_GPIO          10
#define IR_DEFAULT_CARRIER  38000
#define IR_MAX_CODES        64
#define IR_MAX_RAW_DURATIONS 1024
#define IR_MAX_NAME_LEN     32

typedef enum {
    IR_PROTO_NEC = 0,
    IR_PROTO_RAW = 1,
    IR_PROTO_PANASONIC_AC = 2, /* 27-byte full-state frame, decoded at learn */
} ir_protocol_t;
#define IR_PANASONIC_STATE_LEN 27

typedef struct {
    char device[IR_MAX_NAME_LEN];
    char action[IR_MAX_NAME_LEN];
    ir_protocol_t protocol;
    uint16_t carrier_hz;
    uint16_t repeat_gap_ms;
    /* NEC payload */
    uint16_t nec_address;
    uint16_t nec_command;
    /* RAW payload: mark/space durations in microseconds, alternating,
     * starting with a mark. Heap-allocated; free with ir_code_free(). */
    uint16_t *raw_durations;
    uint16_t raw_count;
    /* Panasonic AC payload: 27-byte state (checksum in [26]). */
    uint8_t pana_state[IR_PANASONIC_STATE_LEN];
} ir_code_t;

/* SD mirror hooks, registered by the app layer (which owns the SD
 * mount + LCD/SPI arbitration). NULL hooks = NVS only. Paths are
 * absolute, e.g. /sdcard/xiaobai_ir/ac/power_on.bin. list() calls cb
 * once per entry name (not full path) in dir. */
typedef bool (*ir_sd_list_cb)(const char *name, void *ctx);
typedef struct {
    bool (*mounted)(void);
    esp_err_t (*mkdir)(const char *path);
    esp_err_t (*write_file)(const char *path, const uint8_t *data, size_t len);
    esp_err_t (*read_file)(const char *path, uint8_t *buf, size_t cap,
                           size_t *len_out);
    esp_err_t (*list_dir)(const char *path, ir_sd_list_cb cb, void *ctx);
    esp_err_t (*remove_file)(const char *path);
} ir_sd_hooks_t;
void ir_set_sd_hooks(const ir_sd_hooks_t *hooks);

typedef struct {
    bool ok;
    char error[24];          /* empty when ok */
    char message[96];
    ir_protocol_t protocol;
    uint16_t carrier_hz;
    uint16_t nec_address;
    uint16_t nec_command;
    uint16_t symbols;
    int sent_frames;
    int duration_ms;
    int learn_presses;       /* frames required/accepted at learn: 1 or 2 */
    bool sd_stored;          /* blob mirrored to SD (learn) */
    bool stored;
    bool protocol_valid;     /* false on failure: protocol field is meaningless */
    int ignored_short;       /* learn: glitch frames filtered */
    int ignored_repeat;      /* learn: NEC repeat frames filtered */
    int seen_max_durations;  /* learn: largest frame seen, 0 = nothing arrived */
} ir_result_t;

/* Initialise RMT TX/RX channels and the NVS code store. Call once. */
esp_err_t ir_cmd_init(void);

/* Send a learned code by device/action name. repeat: 1..3. */
ir_result_t ir_send(const char *device, const char *action, int repeat);

/* Enter learn mode: wait up to timeout_s per press, decode NEC if
 * possible else store raw timings. Refuses to overwrite an existing
 * entry unless overwrite is true.
 * presses=2 (default at the command layer): same button twice, both
 * frames must match -- noise/partial-frame rejection for ordinary
 * remotes. presses=1: accept the first valid frame. Stateful AC
 * remotes need this: each power press sends the full new state, so
 * ON and OFF are different codes and a second press can never match
 * the first. Learn them as separate actions, one press each, e.g.
 * ir.learn ac/power_on presses=1 (remote off, press power), then
 * ir.learn ac/power_off presses=1 (press power again). */
ir_result_t ir_learn(const char *device, const char *action,
                     int timeout_s, bool overwrite, int presses);

/* Generate + send a Panasonic AC full-state frame directly (no learn
 * needed): power on/off, temp 16..30 C, mode 0=auto 2=dry 3=cool
 * 4=heat 6=fan, fan 0=auto 1=low 2=med 3=high, swing_v 1..5 or
 * 0xF=auto. Carrier 36700 Hz. Model variants exist; a learned
 * power_on/power_off pair is the exact-remote path. */
ir_result_t ir_panasonic_send(bool power, int temp_c, int mode,
                              int fan, int swing_v, int repeat);

/* Import an externally found code (brand pairing): exactly one of
 * pana_state (27 bytes, checksum validated) or raw durations.
 * Stored in NVS + mirrored to SD, then ir.send emits it. */
ir_result_t ir_import(const char *device, const char *action,
                      const uint8_t *pana_state,
                      const uint16_t *raw, uint16_t raw_count,
                      uint16_t carrier_hz, bool overwrite);

/* Delete one entry. Caller (router) must have user confirmation. */
ir_result_t ir_delete(const char *device, const char *action);

/* List entries as JSON into buf: [{"device":..,"action":..,"protocol":"nec|raw"}]
 * Returns bytes written (excluding NUL), or -1 if buf too small. */
int ir_list_json(char *buf, size_t buf_len);

/* Router gate: exact-match lookup only. Returns true if device/action
 * exists; on false, candidates_json (if non-NULL) receives a JSON array
 * of known "device/action" strings for clarification. */
bool ir_router_check(const char *device, const char *action,
                     char *candidates_json, size_t candidates_len);

/* v2.25 SD library: send named entry from Flipper .ir file under
 * /sdcard/ir/ (raw + NEC/NECext/Samsung32/SIRC/RC5/RC6 parsed). */
ir_result_t ir_send_file(const char *path, const char *name, int repeat);
/* List SD library dir as JSON names. -1 bad path/buf, -2 SD error. */
int ir_lib_list_json(const char *path, char *buf, size_t buf_len);
/* Transmit known NEC frame, own receiver decodes it back. */
ir_result_t ir_selftest(void);

void ir_code_free(ir_code_t *code);

#ifdef __cplusplus
}
#endif
