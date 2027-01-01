/**
 * @file tests/stubs/esp_check.h
 * @brief 主机侧测试用 ESP_RETURN_ON_* 宏桩(失败时打印并返回)
 */
#pragma once

#include "esp_err.h"
#include "esp_log.h"

#define ESP_RETURN_ON_FALSE(a, err_code, tag, format, ...)                 \
    do {                                                                   \
        if (!(a)) {                                                        \
            ESP_LOGE(tag, format, ##__VA_ARGS__);                          \
            return err_code;                                               \
        }                                                                  \
    } while (0)

#define ESP_RETURN_ON_ERROR(x, tag, format, ...)                           \
    do {                                                                   \
        esp_err_t _e = (x);                                                \
        if (_e != ESP_OK) {                                                \
            ESP_LOGE(tag, format, ##__VA_ARGS__);                          \
            return _e;                                                     \
        }                                                                  \
    } while (0)
