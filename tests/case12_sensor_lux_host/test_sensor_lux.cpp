/**
 * @file test_sensor_lux.cpp
 * @brief 测试案例 12: 光敏 ADC 采集 (sensor_lux) 主机侧测试 (不需要开发板)
 *
 * 用 ADC oneshot 桩 + 与 espp 1.3.10 同算法/同成员名的低通滤波器桩(可强制输出),
 * 驱动真实 sensor_lux.cpp:
 * 覆盖 ADC 单元/通道配置(UNIT1/CHAN2/12dB/默认位宽)、init 清零读数、
 *      首样本 prime 原值直通、后续采样按一阶低通(τ=2s)收敛、输出四舍五入与 0..4095 钳位、
 *      采样周期 500ms、读取失败不崩溃、重复 init 重置状态。
 *
 * 编译运行: 见同目录 run.bat / run.sh
 * 预期结果: 末尾打印 "RESULT: PASS (N checks)" 且退出码为 0
 */
#include <cstdio>
#include <cstring>
#include <setjmp.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"
#include "simple_lowpass_filter.hpp"

#include "sensor_lux.h"

/* ==================== 断言宏 ==================== */

static int s_checks = 0;
static int s_failed = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        s_checks++;                                                        \
        if (!(cond)) {                                                     \
            s_failed++;                                                    \
            std::printf("  [FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);\
        }                                                                  \
    } while (0)

#define CHECK_EQ(got, want)                                                \
    do {                                                                   \
        long _g = (long)(got), _w = (long)(want);                          \
        s_checks++;                                                        \
        if (_g != _w) {                                                    \
            s_failed++;                                                    \
            std::printf("  [FAIL] %s:%d  %s = %ld, want %ld\n", __FILE__,  \
                        __LINE__, #got, _g, _w);                           \
        }                                                                  \
    } while (0)

/* ==================== ADC 桩 ==================== */

struct adc_stub_unit
{
    int id;
};

static adc_stub_unit s_unit_obj;

static int s_new_unit_calls;
static int s_read_calls;
static adc_unit_t s_cfg_unit;
static adc_oneshot_clk_src_t s_cfg_clk;
static adc_ulp_mode_t s_cfg_ulp;
static adc_oneshot_unit_handle_t s_new_unit_handle;
static int s_chan_cfg_calls;
static adc_oneshot_unit_handle_t s_chan_handle;
static adc_channel_t s_chan;
static adc_atten_t s_chan_atten;
static adc_bitwidth_t s_chan_bitwidth;
static adc_oneshot_unit_handle_t s_read_handle;
static adc_channel_t s_read_chan;

static int s_raw_seq[16];
static esp_err_t s_raw_err[16];
static int s_raw_n;
static int s_raw_idx;

esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *init_cfg,
                               adc_oneshot_unit_handle_t *ret_unit)
{
    s_new_unit_calls++;
    s_cfg_unit = init_cfg->unit_id;
    s_cfg_clk = init_cfg->clk_src;
    s_cfg_ulp = init_cfg->ulp_mode;
    s_unit_obj.id = s_new_unit_calls;
    s_new_unit_handle = &s_unit_obj;
    if (ret_unit)
        *ret_unit = &s_unit_obj;
    return ESP_OK;
}

esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t handle, adc_channel_t channel,
                                     const adc_oneshot_chan_cfg_t *config)
{
    s_chan_cfg_calls++;
    s_chan_handle = handle;
    s_chan = channel;
    s_chan_atten = config->atten;
    s_chan_bitwidth = config->bitwidth;
    return ESP_OK;
}

esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t handle, adc_channel_t chan, int *raw_out)
{
    s_read_calls++;
    s_read_handle = handle;
    s_read_chan = chan;
    int i = s_raw_idx < s_raw_n ? s_raw_idx : s_raw_n - 1;
    if (i < 0)
    {
        *raw_out = 0;
        return ESP_FAIL;
    }
    s_raw_idx++;
    if (s_raw_err[i] != ESP_OK)
        return s_raw_err[i]; /* 出错时不写输出, 被测代码里 raw 保持初值 0 */
    *raw_out = s_raw_seq[i];
    return ESP_OK;
}

/* ==================== 时间与任务桩 ==================== */

static int64_t s_now_us;
static int s_delay_calls;
static uint32_t s_delay_ticks;
static jmp_buf s_esc;

int64_t esp_timer_get_time(void) { return s_now_us; }

BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack, void *arg,
                       UBaseType_t prio, TaskHandle_t *out)
{
    (void)fn;
    (void)name;
    (void)stack;
    (void)arg;
    (void)prio;
    (void)out;
    return pdPASS;
}

void vTaskDelay(TickType_t ticks)
{
    s_delay_calls++;
    s_delay_ticks = (uint32_t)ticks;
    longjmp(s_esc, 1);
}

void vTaskDelete(TaskHandle_t t) { (void)t; }

/* 让 sensor_lux_task 采样一轮(到 vTaskDelay 返回) */
static void task_step(void)
{
    if (setjmp(s_esc) == 0)
        sensor_lux_task(NULL);
}

/* ==================== 辅助 ==================== */

static void stub_reset(void)
{
    s_new_unit_calls = 0;
    s_chan_cfg_calls = 0;
    s_read_calls = 0;
    s_cfg_unit = (adc_unit_t)-1;
    s_cfg_clk = (adc_oneshot_clk_src_t)-1;
    s_cfg_ulp = (adc_ulp_mode_t)-1;
    s_new_unit_handle = NULL;
    s_chan_handle = NULL;
    s_chan = (adc_channel_t)-1;
    s_chan_atten = (adc_atten_t)-1;
    s_chan_bitwidth = (adc_bitwidth_t)-1;
    s_read_handle = NULL;
    s_read_chan = (adc_channel_t)-1;
    s_raw_n = 0;
    s_raw_idx = 0;
    memset(s_raw_err, 0, sizeof(s_raw_err));
    s_now_us = 0;
    s_delay_calls = 0;
    s_delay_ticks = 0;
    espp::SimpleLowpassFilter::force_enabled = false;
    espp::SimpleLowpassFilter::forced_value = 0.0f;
}

static void set_raw(int n, int v0, esp_err_t e0 = ESP_OK)
{
    s_raw_n = n;
    s_raw_idx = 0;
    for (int i = 0; i < n && i < 16; i++)
    {
        s_raw_seq[i] = v0;
        s_raw_err[i] = e0;
    }
}

/* ==================== 用例 ==================== */

static void test_init_config(void)
{
    printf("[1] sensor_lux_init: ADC 单元/通道配置与清零\n");
    stub_reset();

    /* 未 init / 未采样时读数为 0 */
    CHECK_EQ(sensor_lux_get_raw(), 0);

    sensor_lux_init();
    CHECK_EQ(s_new_unit_calls, 1);
    CHECK_EQ(s_cfg_unit, ADC_UNIT_1);
    CHECK_EQ(s_cfg_clk, ADC_DIGI_CLK_SRC_DEFAULT);
    CHECK_EQ(s_cfg_ulp, ADC_ULP_MODE_DISABLE);

    CHECK_EQ(s_chan_cfg_calls, 1);
    CHECK(s_chan_handle == &s_unit_obj);
    CHECK_EQ(s_chan, ADC_CHANNEL_2); /* C3 GPIO2 */
    CHECK_EQ(s_chan_atten, ADC_ATTEN_DB_12);
    CHECK_EQ(s_chan_bitwidth, ADC_BITWIDTH_DEFAULT);

    CHECK_EQ(sensor_lux_get_raw(), 0);
    CHECK_EQ(s_read_calls, 0);

    /* 重复 init: 重新创建单元/通道并把共享读数清零 */
    sensor_lux_init();
    CHECK_EQ(s_new_unit_calls, 2);
    CHECK_EQ(s_chan_cfg_calls, 2);
    CHECK_EQ(sensor_lux_get_raw(), 0);
}

static void test_first_sample_prime_and_filter(void)
{
    printf("[2] 首样本 prime 直通 + 一阶低通(τ=2s)采样\n");
    stub_reset();
    sensor_lux_init();

    /* 首样本 raw=3000: 预热后 dt=0 原值直通, 不从 0 爬升 */
    set_raw(1, 3000);
    s_now_us = 5000000;
    task_step();
    CHECK_EQ(s_read_calls, 1);
    CHECK(s_read_handle == &s_unit_obj);
    CHECK_EQ(s_read_chan, ADC_CHANNEL_2);
    CHECK_EQ(sensor_lux_get_raw(), 3000);
    CHECK_EQ(s_delay_calls, 1);
    CHECK_EQ(s_delay_ticks, 500); /* 采样周期 500ms */

    /* 第二样本 500ms 后 raw=4000: alpha=0.5/(2+0.5)=0.2 -> 3000+0.2*1000=3200 */
    set_raw(1, 4000);
    s_now_us += 500000;
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 3200);
    CHECK_EQ(s_delay_ticks, 500);

    /* 第三样本 500ms 后仍 4000: 3200 + 0.2*800 = 3360 */
    set_raw(1, 4000);
    s_now_us += 500000;
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 3360);

    /* 第四样本 500ms 后 raw=0: 3360 + 0.2*(-3360)=2688 */
    set_raw(1, 0);
    s_now_us += 500000;
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 2688);

    /* 时间倒退(异常时钟)按 dt=0 处理: 输出保持 2688 */
    set_raw(1, 1000);
    s_now_us -= 100000;
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 2688);
}

static void test_round_and_clamp(void)
{
    printf("[3] 输出四舍五入与 0..4095 钳位\n");
    stub_reset();
    sensor_lux_init();
    set_raw(1, 1000);
    s_now_us = 1000000;
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 1000);

    /* 强制滤波器输出, 验证胶水层取整/钳位 */
    espp::SimpleLowpassFilter::force_enabled = true;

    espp::SimpleLowpassFilter::forced_value = 12.6f;
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 13);

    espp::SimpleLowpassFilter::forced_value = 12.4f;
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 12);

    espp::SimpleLowpassFilter::forced_value = 4095.4f;
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 4095);

    espp::SimpleLowpassFilter::forced_value = 5000.0f; /* 超上限 */
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 4095);

    espp::SimpleLowpassFilter::forced_value = -3.2f; /* 负值 */
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 0);

    espp::SimpleLowpassFilter::forced_value = 0.0f;
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 0);

    espp::SimpleLowpassFilter::force_enabled = false;
}

static void test_read_error_and_reinit(void)
{
    printf("[4] 读取失败容错与重复 init 重置\n");
    stub_reset();
    sensor_lux_init();

    /* 读取失败: ESP_ERROR_CHECK 仅记录, raw 保持 0, 首样本 prime(0) 不出错 */
    set_raw(1, 3000, ESP_FAIL);
    s_now_us = 1000000;
    task_step();
    CHECK_EQ(s_read_calls, 1);
    CHECK_EQ(sensor_lux_get_raw(), 0);

    /* 之后正常读到 3000: 从 0 按低通爬升 0 + 0.2*3000 = 600 */
    set_raw(1, 3000);
    s_now_us += 500000;
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 600);

    /* 重复调用 init: 读数清零, 且下一样本重新走 prime 直通 */
    sensor_lux_init();
    CHECK_EQ(s_new_unit_calls, 2);
    CHECK_EQ(s_chan_cfg_calls, 2);
    CHECK_EQ(sensor_lux_get_raw(), 0);

    set_raw(1, 1234);
    s_now_us = 8000000;
    task_step();
    CHECK_EQ(sensor_lux_get_raw(), 1234);

    /* init 后采样周期仍为 500ms */
    CHECK_EQ(s_delay_calls, 3);
    CHECK_EQ(s_delay_ticks, 500);
}

int main()
{
    printf("case12: sensor_lux host test\n");
    test_init_config();
    test_first_sample_prime_and_filter();
    test_round_and_clamp();
    test_read_error_and_reinit();

    if (s_failed == 0)
    {
        printf("RESULT: PASS (%d checks)\n", s_checks);
        return 0;
    }
    printf("RESULT: FAIL (%d/%d checks failed)\n", s_failed, s_checks);
    return 1;
}
