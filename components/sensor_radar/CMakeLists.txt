idf_component_register(SRCS "sensor_radar.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES ld2420 esp_timer freertos log esp_driver_gpio esp_driver_uart nvs_flash)
