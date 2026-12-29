idf_component_register(
    SRCS "src/xb_camera.c" "src/xb_sd35.c" "src/xb_command.c"
    INCLUDE_DIRS "include"
    REQUIRES driver esp_http_client esp_timer fatfs sdmmc espressif__cjson mbedtls espressif__esp32-camera espressif__m5stack_core_s3
)
