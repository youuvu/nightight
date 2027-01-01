/**
 * @file tests/stubs/driver/gpio.h
 * @brief 主机侧测试用 GPIO 桩: 记录配置/中断处理函数, 由测试模拟电平与中断
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

typedef int gpio_num_t;

typedef enum
{
    GPIO_MODE_DISABLE = 0,
    GPIO_MODE_INPUT,
    GPIO_MODE_OUTPUT,
} gpio_mode_t;

typedef enum
{
    GPIO_PULLUP_DISABLE = 0,
    GPIO_PULLUP_ENABLE,
} gpio_pullup_t;

typedef enum
{
    GPIO_PULLDOWN_DISABLE = 0,
    GPIO_PULLDOWN_ENABLE,
} gpio_pulldown_t;

typedef enum
{
    GPIO_INTR_DISABLE = 0,
    GPIO_INTR_POSEDGE,
    GPIO_INTR_NEGEDGE,
    GPIO_INTR_ANYEDGE,
} gpio_int_type_t;

typedef struct
{
    uint64_t         pin_bit_mask;
    gpio_mode_t      mode;
    gpio_pullup_t    pull_up_en;
    gpio_pulldown_t  pull_down_en;
    gpio_int_type_t  intr_type;
} gpio_config_t;

typedef void (*gpio_isr_t)(void *arg);

esp_err_t gpio_config(const gpio_config_t *cfg);
esp_err_t gpio_install_isr_service(int flags);
esp_err_t gpio_isr_handler_add(gpio_num_t gpio, gpio_isr_t isr, void *arg);
esp_err_t gpio_isr_handler_remove(gpio_num_t gpio);
int       gpio_get_level(gpio_num_t gpio);

/* 测试驱动用的桩控制接口(实现见 test_sensor_pir.c) */
void test_gpio_reset(void);
void test_gpio_set_level(int gpio, int level);
void test_gpio_fire_isr(int gpio);
int  test_gpio_isr_installed(int gpio);
