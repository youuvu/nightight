/**
 * @file tests/stubs/esp_clk_tree.h
 * @brief 主机侧测试用时钟树桩(固定返回 80MHz APB)
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

typedef enum
{
    ESP_CLK_TREE_SRC_FREQ_PRECISION_APPROX = 0,
    ESP_CLK_TREE_SRC_FREQ_PRECISION_EXACT,
} esp_clk_tree_src_freq_precision_t;

uint32_t soc_clk_src_freq_stub(void);
esp_err_t esp_clk_tree_src_get_freq_hz(int clock_src,
                                       esp_clk_tree_src_freq_precision_t precision,
                                       uint32_t *freq_hz);
