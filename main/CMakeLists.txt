idf_component_register(
    SRCS "app_main.c" "light_ctl.c" "sntp_time.c"
    PRIV_REQUIRES light_core led_dual sensor_lux sensor_pir sensor_radar esp_pm nvs_flash esp_timer ld2420 esp_wifi esp_netif esp_event captive_portal mqtt_app ota_update debug_console light_log
    INCLUDE_DIRS "."
)
