/**
 * @file tests/stubs/sdkconfig.h
 * @brief 主机侧测试用最小 sdkconfig.h 桩(仅提供被测组件引用的 Kconfig 宏)
 */
#pragma once

/* mqtt_app */
#define CONFIG_MQTT_APP_BROKER_URI "mqtt://broker.test:1883"
#define CONFIG_MQTT_APP_CLIENT_ID "default-client"
#define CONFIG_MQTT_APP_SUB_TOPIC "default/topic"
#define CONFIG_MQTT_APP_CERT_VALIDATE_BUNDLE 1
