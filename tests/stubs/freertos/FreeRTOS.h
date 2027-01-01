/**
 * @file tests/stubs/freertos/FreeRTOS.h
 * @brief 主机侧测试用最小 FreeRTOS 类型桩(队列/任务/信号量见各自头文件)
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

typedef int          BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t     TickType_t;

#define pdFALSE       0
#define pdTRUE        1
#define pdPASS        pdTRUE
#define pdFAIL        pdFALSE
#define portMAX_DELAY ((TickType_t)0xFFFFFFFFU)
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define IRAM_ATTR     /* 测试桩不需要把函数放进 IRAM */

/* 临界区桩: 单线程主机测试里为空操作 */
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(mux) do { (void)(mux); } while (0)
#define portEXIT_CRITICAL(mux)  do { (void)(mux); } while (0)
