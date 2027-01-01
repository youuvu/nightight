/**
 * @file tests/stubs/esp_err.h
 * @brief 主机侧测试用的最小 esp_err.h 桩(只提供组件实际用到的声明)
 */
#pragma once

#include <stdio.h>
#include <stdlib.h>

typedef int esp_err_t;

#define ESP_OK                      0
#define ESP_FAIL                   -1
#define ESP_ERR_NO_MEM             0x101
#define ESP_ERR_INVALID_ARG        0x102
#define ESP_ERR_INVALID_STATE      0x103
#define ESP_ERR_INVALID_SIZE       0x104
#define ESP_ERR_NOT_FOUND          0x105
#define ESP_ERR_NOT_SUPPORTED      0x106
#define ESP_ERR_TIMEOUT            0x107
#define ESP_ERR_NVS_BASE           0x1100
#define ESP_ERR_NVS_NOT_FOUND      (ESP_ERR_NVS_BASE + 0x02)
#define ESP_ERR_NVS_INVALID_LENGTH (ESP_ERR_NVS_BASE + 0x0c)

/* 测试里断言失败直接从测试函数返回, 不 abort 整个进程 */
#define ESP_ERROR_CHECK(x)                                                     \
    do {                                                                       \
        esp_err_t _e = (x);                                                    \
        if (_e != ESP_OK) {                                                    \
            printf("[STUB] ESP_ERROR_CHECK failed: %d at %s:%d\n", _e,         \
                   __FILE__, __LINE__);                                        \
        }                                                                      \
    } while (0)

#define ESP_ERROR_CHECK_WITHOUT_ABORT(x) ESP_ERROR_CHECK(x)

const char *esp_err_to_name(esp_err_t err);
