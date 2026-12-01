idf_component_register(
    SRCS "app_main.c" "sensors.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES bt app_update esp_timer esp_driver_gpio esp_driver_i2c esp_driver_uart nvs_flash mbedtls
)
