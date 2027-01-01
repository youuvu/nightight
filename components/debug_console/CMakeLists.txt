idf_component_register(
    SRCS "debug_console.c" "cmd_system_common.c" "cmd_nvs.c"
    INCLUDE_DIRS "include"
    REQUIRES console nvs_flash spi_flash esp_driver_uart esp_driver_gpio
             captive_portal sensor_radar main light_log esp_timer esp_http_client
)
