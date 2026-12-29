idf_component_register(
    SRCS "ir_cmd.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_rmt esp_driver_gpio nvs_flash esp_timer log freertos
)
