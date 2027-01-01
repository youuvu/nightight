idf_component_register(SRCS "sensor_lux.cpp"
    INCLUDE_DIRS "include"
    REQUIRES espp__filters espp__math
    PRIV_REQUIRES esp_adc)
