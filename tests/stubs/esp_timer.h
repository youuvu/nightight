/**
 * @file tests/stubs/esp_timer.h
 * @brief 主机侧测试用 esp_timer 桩: 时间由测试变量控制
 */
#pragma once

#include <stdint.h>

int64_t esp_timer_get_time(void); /* 微秒 */
