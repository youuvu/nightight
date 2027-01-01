/**
 * @file tests/stubs/driver/ledc.h
 * @brief 主机侧测试用 LEDC 桩: 记录每通道最后一次占空比, 其余调用空实现
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum { LEDC_LOW_SPEED_MODE = 0, LEDC_HIGH_SPEED_MODE } ledc_mode_t;
typedef enum { LEDC_TIMER_0 = 0, LEDC_TIMER_1 } ledc_timer_t;
typedef enum { LEDC_CHANNEL_0 = 0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3 } ledc_channel_t;
typedef enum { LEDC_TIMER_10_BIT = 10, LEDC_TIMER_11_BIT, LEDC_TIMER_12_BIT, LEDC_TIMER_13_BIT } ledc_timer_bit_t;
typedef enum { LEDC_AUTO_CLK = 0, LEDC_USE_APB_CLK, LEDC_USE_RC_FAST_CLK } ledc_clk_cfg_t;
typedef enum { LEDC_INTR_DISABLE = 0, LEDC_INTR_FADE_END } ledc_intr_type_t;
typedef enum { LEDC_FADE_NO_WAIT = 0, LEDC_FADE_WAIT_DONE } ledc_fade_mode_t;
typedef enum { LEDC_FADE_END_EVT = 0 } ledc_cb_event_t;

typedef struct
{
    ledc_mode_t      speed_mode;
    ledc_timer_bit_t duty_resolution;
    ledc_timer_t     timer_num;
    uint32_t         freq_hz;
    ledc_clk_cfg_t   clk_cfg;
} ledc_timer_config_t;

typedef struct
{
    int gpio_num;
    ledc_mode_t speed_mode;
    ledc_channel_t channel;
    ledc_intr_type_t intr_type;
    ledc_timer_t timer_sel;
    uint32_t duty;
    int hpoint;
    struct {
        unsigned int output_invert : 1;
    } flags;
} ledc_channel_config_t;

typedef struct
{
    ledc_cb_event_t event;
    ledc_channel_t  channel;
} ledc_cb_param_t;

typedef bool (*ledc_cb_t)(const ledc_cb_param_t *param, void *user_arg);

typedef struct
{
    ledc_cb_t fade_cb;
} ledc_cbs_t;

esp_err_t ledc_timer_config(const ledc_timer_config_t *cfg);
esp_err_t ledc_channel_config(const ledc_channel_config_t *cfg);
esp_err_t ledc_fade_func_install(int intr_alloc_flags);
esp_err_t ledc_cb_register(ledc_mode_t mode, ledc_channel_t ch, ledc_cbs_t *cbs, void *user_arg);
esp_err_t ledc_set_duty(ledc_mode_t mode, ledc_channel_t ch, uint32_t duty);
esp_err_t ledc_set_duty_with_hpoint(ledc_mode_t mode, ledc_channel_t ch, uint32_t duty, uint32_t hpoint);
esp_err_t ledc_update_duty(ledc_mode_t mode, ledc_channel_t ch);
esp_err_t ledc_set_fade_with_time(ledc_mode_t mode, ledc_channel_t ch, uint32_t duty, int fade_ms);
esp_err_t ledc_fade_start(ledc_mode_t mode, ledc_channel_t ch, ledc_fade_mode_t wait);
esp_err_t ledc_fade_stop(ledc_mode_t mode, ledc_channel_t ch);
int       ledc_find_suitable_duty_resolution(uint32_t src_clk_freq, uint32_t timer_freq);

/* 测试驱动用的桩控制接口(实现在 ledc 测试文件) */
void     ledc_stub_reset(void);
uint32_t ledc_stub_duty(ledc_channel_t ch);
uint32_t ledc_stub_hpoint(ledc_channel_t ch);
uint32_t ledc_stub_writes(ledc_channel_t ch);
int      ledc_stub_fade_calls(void);
