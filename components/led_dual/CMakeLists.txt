idf_component_register(SRCS "led_dual.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_ledc esp_timer)
