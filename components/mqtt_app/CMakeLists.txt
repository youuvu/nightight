idf_component_register(SRCS "mqtt_app.c"
    INCLUDE_DIRS "include"
    REQUIRES espressif__mqtt
    PRIV_REQUIRES mbedtls
    EMBED_TXTFILES "mosquitto.org.crt")
