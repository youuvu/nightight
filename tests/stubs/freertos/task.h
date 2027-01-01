/**
 * @file tests/stubs/freertos/task.h
 * @brief 主机侧测试用任务桩: xTaskCreate 只记录入口函数, 由测试主动驱动
 */
#pragma once

#include "freertos/FreeRTOS.h"

typedef void (*TaskFunction_t)(void *);
typedef void *TaskHandle_t;

BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack,
                       void *arg, UBaseType_t prio, TaskHandle_t *out);

void vTaskDelay(TickType_t ticks);
void vTaskDelete(TaskHandle_t t);
