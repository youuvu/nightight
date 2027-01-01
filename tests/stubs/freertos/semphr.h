/**
 * @file tests/stubs/freertos/semphr.h
 * @brief 主机侧测试用信号量桩: 单线程测试里 Take/Give 恒成功, 不做真实互斥
 */
#pragma once

#include "freertos/FreeRTOS.h"

typedef struct fake_sem *SemaphoreHandle_t;
typedef struct { int dummy; } StaticSemaphore_t;

SemaphoreHandle_t xSemaphoreCreateMutex(void);
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *buf);
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t wait);
BaseType_t xSemaphoreGive(SemaphoreHandle_t s);
