/**
 * @file tests/stubs/esp_adc/adc_oneshot.h
 * @brief 主机侧测试用 ADC oneshot 桩(只保留 sensor_lux.cpp 用到的类型与接口)
 */
#pragma once

#include "esp_err.h"

typedef enum
{
    ADC_UNIT_1 = 0,
    ADC_UNIT_2,
} adc_unit_t;

typedef enum
{
    ADC_CHANNEL_0 = 0,
    ADC_CHANNEL_1,
    ADC_CHANNEL_2,
    ADC_CHANNEL_3,
} adc_channel_t;

typedef enum
{
    ADC_ATTEN_DB_0 = 0,
    ADC_ATTEN_DB_2_5,
    ADC_ATTEN_DB_6,
    ADC_ATTEN_DB_12,
} adc_atten_t;

typedef enum
{
    ADC_BITWIDTH_DEFAULT = 0,
    ADC_BITWIDTH_12 = 12,
} adc_bitwidth_t;

typedef enum
{
    ADC_DIGI_CLK_SRC_DEFAULT = 0,
} adc_oneshot_clk_src_t;

typedef enum
{
    ADC_ULP_MODE_DISABLE = 0,
    ADC_ULP_MODE_FSM,
} adc_ulp_mode_t;

typedef struct adc_stub_unit *adc_oneshot_unit_handle_t;

typedef struct
{
    adc_unit_t unit_id;
    adc_oneshot_clk_src_t clk_src;
    adc_ulp_mode_t ulp_mode;
} adc_oneshot_unit_init_cfg_t;

typedef struct
{
    adc_atten_t atten;
    adc_bitwidth_t bitwidth;
} adc_oneshot_chan_cfg_t;

esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *init_cfg,
                               adc_oneshot_unit_handle_t *ret_unit);
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t handle, adc_channel_t channel,
                                     const adc_oneshot_chan_cfg_t *config);
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t handle, adc_channel_t chan,
                           int *raw_out);
