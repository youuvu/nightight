/**
 * @file tests/stubs/freertos/queue.h
 * @brief 主机侧测试用队列桩: 真实环形缓冲, 队列空时 xQueueReceive 退出任务循环
 */
#pragma once

#include "freertos/FreeRTOS.h"

typedef struct fake_queue *QueueHandle_t;

QueueHandle_t xQueueCreate(UBaseType_t len, UBaseType_t item_size);
BaseType_t    xQueueSendFromISR(QueueHandle_t q, const void *item, BaseType_t *woken);
BaseType_t    xQueueSend(QueueHandle_t q, const void *item, TickType_t wait);
BaseType_t    xQueueReceive(QueueHandle_t q, void *out, TickType_t wait);
BaseType_t    xQueueReset(QueueHandle_t q);
