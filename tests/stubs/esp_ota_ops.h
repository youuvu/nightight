/**
 * @file tests/stubs/esp_ota_ops.h
 * @brief 主机侧测试用 OTA 分区/写入桩
 */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define OTA_SIZE_UNKNOWN 0xFFFFFFFFu

typedef struct {
    const char *label;
    uint32_t address;
    uint32_t size;
} esp_partition_t;

typedef uint32_t esp_ota_handle_t;

const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *start_from);
esp_err_t esp_ota_begin(const esp_partition_t *partition, size_t image_size, esp_ota_handle_t *out_handle);
esp_err_t esp_ota_write(esp_ota_handle_t handle, const void *data, size_t size);
esp_err_t esp_ota_end(esp_ota_handle_t handle);
esp_err_t esp_ota_abort(esp_ota_handle_t handle);
esp_err_t esp_ota_set_boot_partition(const esp_partition_t *partition);
