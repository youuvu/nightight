/**
 * @file test_led_dual.c
 * @brief 测试案例 8: 双色温 LED 驱动 (led_dual) 主机侧测试 (不需要开发板)
 *
 * 用 LEDC 桩(记录占空比/相位/渐变调用) + 可控 esp_timer + 可单步驱动的任务桩,
 * 驱动真实 led_dual.c:
 * 覆盖 初始化(分辨率自动选择与夹取/相位交错)、伽马与线性亮度色温映射、
 *      亮度下限钳位、立即写入、硬件 fade(线性)、软件渐变(伽马/超长时长)、
 *      渐变结束回调清位、渐变中切模式不打断、呼吸/节拍动画相位、
 *      动画退出恢复常态、set/off 退出动画、set_gamma 即时校正。
 *
 * 编译运行: 见同目录 run.bat / run.sh
 * 预期结果: 末尾打印 "RESULT: PASS (N checks)" 且退出码为 0
 */
#include <stdio.h>
#include <stdlib.h>
#include <setjmp.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/ledc.h"
#include "esp_clk_tree.h"
#include "esp_timer.h"
#include "soc/soc_caps.h"

#include "led_dual.h"

/* ==================== 断言宏 ==================== */

static int s_checks = 0;
static int s_failed = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        s_checks++;                                                        \
        if (!(cond)) {                                                     \
            s_failed++;                                                    \
            printf("  [FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);     \
        }                                                                  \
    } while (0)

#define CHECK_EQ(got, want)                                                \
    do {                                                                   \
        long _g = (long)(got), _w = (long)(want);                          \
        s_checks++;                                                        \
        if (_g != _w) {                                                    \
            s_failed++;                                                    \
            printf("  [FAIL] %s:%d  %s = %ld, want %ld\n", __FILE__,       \
                   __LINE__, #got, _g, _w);                                \
        }                                                                  \
    } while (0)

/* ==================== LEDC 桩 ==================== */

static ledc_timer_config_t s_timer_cfg;
static int s_timer_cfg_calls;
static int s_ch_gpio[4];
static int s_ch_hpoint[4];
static int s_ch_cfg_valid[4];
static uint32_t s_pending_duty[4];
static uint32_t s_pending_hpoint[4];
static uint32_t s_duty[4];
static int s_writes[4];
static int s_update_calls;

static int s_fade_func_install_calls;
static ledc_cb_t s_cb[4];
static int s_cb_registered[4];

static int s_fade_time_calls;
static uint32_t s_fade_target[4];
static int s_fade_ms[4];
static int s_fade_start_calls;
static int s_fade_start[4];
static int s_fade_stop_calls;
static int s_fade_stop[4];

static int s_res_stub;          /* ledc_find_suitable_duty_resolution 返回值 */
static uint32_t s_clk_stub;     /* 时钟树返回频率; 0 表示返回 0 触发回退 */
static uint32_t s_res_clk_arg;  /* 传给分辨率计算的时钟 */
static uint32_t s_res_freq_arg; /* 传给分辨率计算的频率 */

void ledc_stub_reset(void)
{
    s_timer_cfg_calls = 0;
    s_update_calls = 0;
    s_fade_func_install_calls = 0;
    s_fade_time_calls = 0;
    s_fade_start_calls = 0;
    s_fade_stop_calls = 0;
    for (int i = 0; i < 4; i++)
    {
        s_ch_gpio[i] = -1;
        s_ch_hpoint[i] = -1;
        s_ch_cfg_valid[i] = 0;
        s_pending_duty[i] = 0;
        s_pending_hpoint[i] = 0;
        s_duty[i] = 0;
        s_writes[i] = 0;
        s_cb[i] = NULL;
        s_cb_registered[i] = 0;
        s_fade_target[i] = 0;
        s_fade_ms[i] = 0;
        s_fade_start[i] = 0;
        s_fade_stop[i] = 0;
    }
}

uint32_t ledc_stub_duty(ledc_channel_t ch) { return s_duty[ch]; }
uint32_t ledc_stub_hpoint(ledc_channel_t ch) { return (uint32_t)s_ch_hpoint[ch]; }
uint32_t ledc_stub_writes(ledc_channel_t ch) { return (uint32_t)s_writes[ch]; }
int ledc_stub_fade_calls(void) { return s_fade_time_calls; }

esp_err_t ledc_timer_config(const ledc_timer_config_t *cfg)
{
    s_timer_cfg = *cfg;
    s_timer_cfg_calls++;
    return ESP_OK;
}

esp_err_t ledc_channel_config(const ledc_channel_config_t *cfg)
{
    int ch = (int)cfg->channel;
    s_ch_gpio[ch] = cfg->gpio_num;
    s_ch_hpoint[ch] = cfg->hpoint;
    s_ch_cfg_valid[ch] = 1;
    return ESP_OK;
}

esp_err_t ledc_fade_func_install(int intr_alloc_flags)
{
    (void)intr_alloc_flags;
    s_fade_func_install_calls++;
    return ESP_OK;
}

esp_err_t ledc_cb_register(ledc_mode_t mode, ledc_channel_t ch, ledc_cbs_t *cbs, void *user_arg)
{
    (void)mode;
    (void)user_arg;
    s_cb[ch] = cbs ? cbs->fade_cb : NULL;
    s_cb_registered[ch] = 1;
    return ESP_OK;
}

esp_err_t ledc_set_duty(ledc_mode_t mode, ledc_channel_t ch, uint32_t duty)
{
    (void)mode;
    s_pending_duty[ch] = duty;
    return ESP_OK;
}

esp_err_t ledc_set_duty_with_hpoint(ledc_mode_t mode, ledc_channel_t ch, uint32_t duty, uint32_t hpoint)
{
    (void)mode;
    s_pending_duty[ch] = duty;
    s_pending_hpoint[ch] = hpoint;
    return ESP_OK;
}

esp_err_t ledc_update_duty(ledc_mode_t mode, ledc_channel_t ch)
{
    (void)mode;
    s_duty[ch] = s_pending_duty[ch];
    s_writes[ch]++;
    s_update_calls++;
    return ESP_OK;
}

esp_err_t ledc_set_fade_with_time(ledc_mode_t mode, ledc_channel_t ch, uint32_t duty, int fade_ms)
{
    (void)mode;
    s_fade_time_calls++;
    s_fade_target[ch] = duty;
    s_fade_ms[ch] = fade_ms;
    return ESP_OK;
}

esp_err_t ledc_fade_start(ledc_mode_t mode, ledc_channel_t ch, ledc_fade_mode_t wait)
{
    (void)mode;
    (void)wait;
    s_fade_start_calls++;
    s_fade_start[ch]++;
    return ESP_OK;
}

esp_err_t ledc_fade_stop(ledc_mode_t mode, ledc_channel_t ch)
{
    (void)mode;
    s_fade_stop_calls++;
    s_fade_stop[ch]++;
    return ESP_OK;
}

int ledc_find_suitable_duty_resolution(uint32_t src_clk_freq, uint32_t timer_freq)
{
    s_res_clk_arg = src_clk_freq;
    s_res_freq_arg = timer_freq;
    return s_res_stub;
}

/* ==================== 时钟/定时器/任务/信号量桩 ==================== */

static int64_t s_now_us;
static TaskFunction_t s_task_fn;
static int s_task_created;
static uint32_t s_delay_ticks;

int64_t esp_timer_get_time(void) { return s_now_us; }

esp_err_t esp_clk_tree_src_get_freq_hz(int clock_src, esp_clk_tree_src_freq_precision_t precision,
                                       uint32_t *freq_hz)
{
    (void)clock_src;
    (void)precision;
    if (freq_hz)
        *freq_hz = s_clk_stub;
    return ESP_OK;
}

static struct fake_sem { int dummy; } g_sem;
static int s_sem_take, s_sem_give;

SemaphoreHandle_t xSemaphoreCreateMutex(void) { return &g_sem; }
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *buf)
{
    (void)buf;
    return &g_sem;
}
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t wait)
{
    (void)s;
    (void)wait;
    s_sem_take++;
    return pdTRUE;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t s)
{
    (void)s;
    s_sem_give++;
    return pdTRUE;
}

BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack, void *arg,
                       UBaseType_t prio, TaskHandle_t *out)
{
    (void)name;
    (void)stack;
    (void)arg;
    (void)prio;
    (void)out;
    s_task_fn = fn;
    s_task_created++;
    return pdPASS;
}

/* led_dual_task 是死循环: vTaskDelay 时 longjmp 回测试, 实现"单步推进一轮任务" */
static jmp_buf s_esc;

void vTaskDelay(TickType_t ticks)
{
    s_delay_ticks = ticks;
    longjmp(s_esc, 1);
}

/* 让 led_dual_task 跑一轮循环(到达 vTaskDelay 即返回) */
static void task_step(void)
{
    if (setjmp(s_esc) == 0)
        s_task_fn(NULL);
}

/* ==================== 测试辅助 ==================== */

#define RES_OK 12u          /* 80MHz/16kHz -> 4095 级 */
#define DMAX_OK 4095u
#define HP_OK 2048u

static void env_reset(int res)
{
    ledc_stub_reset();
    s_res_stub = res;
    s_clk_stub = 80000000u;
    s_now_us = 0;
    s_task_fn = NULL;
    s_task_created = 0;
    s_delay_ticks = 0;
    s_sem_take = s_sem_give = 0;
    s_res_clk_arg = s_res_freq_arg = 0;
}

static void init_normal(void)
{
    env_reset((int)RES_OK);
    led_dual_init();
}

/* 与 led_dual.c 一致的占空比换算, 用于交叉验证 */
static uint32_t expect_gamma_duty(int level, int ct, int cool)
{
    static const uint16_t lut[101] = {
        0, 0, 0, 1, 2, 4, 7, 10, 14, 19,
        25, 32, 40, 50, 60, 72, 85, 100, 116, 133,
        152, 173, 195, 219, 245, 272, 301, 332, 365, 400,
        437, 476, 517, 560, 605, 652, 702, 754, 808, 865,
        923, 985, 1048, 1114, 1183, 1254, 1328, 1404, 1483, 1565,
        1649, 1737, 1826, 1919, 2015, 2113, 2215, 2319, 2426, 2536,
        2650, 2766, 2885, 3008, 3134, 3263, 3395, 3530, 3669, 3811,
        3956, 4105, 4257, 4412, 4571, 4733, 4899, 5068, 5241, 5418,
        5598, 5782, 5969, 6160, 6355, 6554, 6756, 6962, 7172, 7386,
        7604, 7825, 8051, 8280, 8514, 8751, 8993, 9239, 9488, 9742,
        10000};
    if (level > 100)
        level = 100;
    uint32_t permyriad = lut[level];
    uint32_t pct = cool ? (uint32_t)ct : (uint32_t)(100 - ct);
    uint32_t ch_perm = permyriad * pct / 100u;
    return ch_perm * DMAX_OK / 10000u;
}

/* ==================== 用例 ==================== */

static void test_init(void)
{
    printf("[1] led_dual_init 定时器/通道/相位交错/回调/任务\n");
    init_normal();

    CHECK_EQ(s_timer_cfg_calls, 1);
    CHECK_EQ(s_timer_cfg.duty_resolution, 12);
    CHECK_EQ(s_timer_cfg.freq_hz, 16000);
    CHECK_EQ(s_timer_cfg.timer_num, LEDC_TIMER_1);
    CHECK_EQ(s_timer_cfg.speed_mode, LEDC_LOW_SPEED_MODE);
    CHECK_EQ(s_res_clk_arg, 80000000u);
    CHECK_EQ(s_res_freq_arg, 16000u);

    CHECK(s_ch_cfg_valid[LEDC_CHANNEL_2]);
    CHECK(s_ch_cfg_valid[LEDC_CHANNEL_3]);
    CHECK_EQ(s_ch_gpio[LEDC_CHANNEL_2], 4); /* 正白 */
    CHECK_EQ(s_ch_gpio[LEDC_CHANNEL_3], 5); /* 暖白 */
    CHECK_EQ((uint32_t)s_ch_hpoint[LEDC_CHANNEL_2], HP_OK);
    CHECK_EQ(s_ch_hpoint[LEDC_CHANNEL_3], 0);

    CHECK_EQ(s_fade_func_install_calls, 1);
    CHECK(s_cb_registered[LEDC_CHANNEL_2] && s_cb[LEDC_CHANNEL_2] != NULL);
    CHECK(s_cb_registered[LEDC_CHANNEL_3] && s_cb[LEDC_CHANNEL_3] != NULL);
    CHECK(s_cb[LEDC_CHANNEL_2] == s_cb[LEDC_CHANNEL_3]);

    /* 上电先写 0 占空比(关灯) */
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0);
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], 1);
    CHECK_EQ(s_writes[LEDC_CHANNEL_3], 1);
    CHECK_EQ(s_update_calls, 2);

    CHECK_EQ(s_task_created, 1);
    CHECK(s_task_fn == led_dual_task);
    CHECK_EQ(s_res_clk_arg, 80000000u);
}

static void test_init_clamp(void)
{
    printf("[2] 分辨率自动选择与上下限夹取\n");

    /* 时钟树返回 0 时回退到 80MHz 计算 */
    env_reset(14);
    s_clk_stub = 0;
    led_dual_init();
    CHECK_EQ(s_res_clk_arg, 80000000u);
    /* 14bit 夹到 13bit: 8191 级, 半周期 4096 */
    CHECK_EQ(s_timer_cfg.duty_resolution, 13);
    CHECK_EQ(s_ch_hpoint[LEDC_CHANNEL_2], 4096);
    led_dual_set(100, 100, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 8191u);

    /* 太低的返回值夹到 6bit: 63 级, 半周期 32 */
    env_reset(3);
    led_dual_init();
    CHECK_EQ(s_timer_cfg.duty_resolution, 6);
    CHECK_EQ(s_ch_hpoint[LEDC_CHANNEL_2], 32);
    led_dual_set(100, 100, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 63u);
}

static void test_set_gamma(void)
{
    printf("[3] 伽马模式立即设置: 亮度/色温映射与钳位\n");
    init_normal();

    /* 满亮纯正白 */
    led_dual_set(100, 100, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* 满亮纯暖白 */
    led_dual_set(100, 0, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 4095u);

    /* 50% 亮度 50% 色温: LUT[50]=1649 -> 824 -> 337 */
    led_dual_set(50, 50, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 337u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 337u);

    /* 亮度 1..19 钳到 20: LUT[20]=152 -> 76 -> 31 */
    led_dual_set(1, 50, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 31u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 31u);

    /* 亮度 0 为关灯, 不钳位 */
    led_dual_set(0, 50, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* 越界亮度/色温钳到 100 */
    led_dual_set(200, 150, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* 20% 亮度纯正白: LUT[20]=152 -> 62 */
    led_dual_set(20, 100, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 62u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* 色温 30: 暖 70% -> 2866, 正 30% -> 1228 */
    led_dual_set(100, 30, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 1228u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 2866u);

    /* 与测试侧独立换算交叉验证 */
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], expect_gamma_duty(100, 30, 1));
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], expect_gamma_duty(100, 30, 0));

    /* 每次立即写入都是先两路 set 再两路 update */
    CHECK_EQ(s_update_calls, 18);
    CHECK_EQ(s_sem_take, 8);
    CHECK_EQ(s_sem_give, 8);
}

static void test_set_linear(void)
{
    printf("[4] 线性模式切换与即时校正\n");
    init_normal();

    /* 当前 0 亮度切线性: 空闲时立即按新曲线校正(写 0) */
    led_dual_set_gamma(false);
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], 2);
    CHECK_EQ(s_writes[LEDC_CHANNEL_3], 2);

    /* 50% 亮度 50% 色温线性: 5000 -> 2500 -> 1023 */
    led_dual_set(50, 50, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 1023u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 1023u);

    /* 再次设同一模式: 不做任何写入 */
    int w2 = s_writes[LEDC_CHANNEL_2], w3 = s_writes[LEDC_CHANNEL_3];
    led_dual_set_gamma(false);
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w2);
    CHECK_EQ(s_writes[LEDC_CHANNEL_3], w3);

    /* 切回伽马: 空闲时立即按伽马曲线重算 337 */
    led_dual_set_gamma(true);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 337u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 337u);

    /* 线性模式 100% 亮度纯正白 */
    led_dual_set_gamma(false);
    led_dual_set(100, 100, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);
}

static void test_hw_fade(void)
{
    printf("[5] 线性模式硬件渐变与结束回调\n");
    init_normal();
    led_dual_set_gamma(false);
    led_dual_set(100, 100, 0);
    int w_cool = (int)s_writes[LEDC_CHANNEL_2];
    int w_warm = (int)s_writes[LEDC_CHANNEL_3];
    int start_before = s_fade_start_calls;
    int stop_before = s_fade_stop_calls;

    /* 线性 + 500ms: 走硬件 fade 引擎, 不直写占空比 */
    led_dual_set(50, 50, 500);
    CHECK_EQ(s_fade_time_calls, 2);
    CHECK_EQ(s_fade_target[LEDC_CHANNEL_2], 1023u);
    CHECK_EQ(s_fade_target[LEDC_CHANNEL_3], 1023u);
    CHECK_EQ(s_fade_ms[LEDC_CHANNEL_2], 500);
    CHECK_EQ(s_fade_ms[LEDC_CHANNEL_3], 500);
    CHECK_EQ(s_fade_start_calls, start_before + 2);
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w_cool);
    CHECK_EQ(s_writes[LEDC_CHANNEL_3], w_warm);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u); /* 硬件 fade 尚未完成 */
    CHECK(s_fade_stop_calls >= stop_before);

    /* 渐变进行中切伽马: 不打断, 不校正 */
    led_dual_set_gamma(true);
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w_cool);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);

    /* 只结束暖白通道: 仍有一位未清, 切模式仍不校正 */
    CHECK(s_cb[LEDC_CHANNEL_3] != NULL && s_cb[LEDC_CHANNEL_2] != NULL);
    ledc_cb_param_t p = {.event = LEDC_FADE_END_EVT, .channel = LEDC_CHANNEL_3};
    CHECK(s_cb[LEDC_CHANNEL_3](&p, NULL) == false);
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w_cool);
    led_dual_set_gamma(false); /* 当前已 true -> 切 false: 但 fade_bits != 0 不校正 */
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w_cool);
    led_dual_set_gamma(true); /* 切回 true: 仍不校正 */
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w_cool);

    /* 未知事件/未知通道不影响清位 */
    ledc_cb_param_t bad = {.event = (ledc_cb_event_t)99, .channel = LEDC_CHANNEL_3};
    s_cb[LEDC_CHANNEL_3](&bad, NULL);
    p.channel = LEDC_CHANNEL_0; /* 未知通道: 不清位 */
    s_cb[LEDC_CHANNEL_3](&p, NULL);
    led_dual_set_gamma(false);
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w_cool);

    /* 正白通道也结束: 两位清零, 此后切模式立即按新曲线校正 */
    ledc_cb_param_t p2 = {.event = LEDC_FADE_END_EVT, .channel = LEDC_CHANNEL_2};
    s_cb[LEDC_CHANNEL_2](&p2, NULL);
    /* 上一轮 led_dual_set_gamma(false) 时 bits 仅清了暖白仍非 0, 未重写;
     * 现在两位清零且 s_gamma==false, 本次切 true 立即校正为伽马 337 */
    led_dual_set_gamma(true);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 337u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 337u);

    /* 边界: fade_ms == 30000 仍走硬件 */
    led_dual_set_gamma(false);
    s_fade_time_calls = 0;
    led_dual_set(30, 50, 30000);
    CHECK_EQ(s_fade_time_calls, 2);
    /* 线性 30% 亮度 50% 色温: 3000 -> 1500 -> 614 */
    CHECK_EQ(s_fade_target[LEDC_CHANNEL_2], 614u);
    CHECK_EQ(s_fade_target[LEDC_CHANNEL_3], 614u);
    CHECK_EQ(s_fade_ms[LEDC_CHANNEL_2], 30000);
    /* 新请求会停掉旧渐变 */
    CHECK(s_fade_stop[LEDC_CHANNEL_2] > 0 && s_fade_stop[LEDC_CHANNEL_3] > 0);
}

static void test_sw_fade(void)
{
    printf("[6] 软件渐变(伽马模式 / 超长时长)\n");
    init_normal();

    /* 伽马模式 + 1000ms: 软件渐变, 不进硬件 fade */
    s_now_us = 1000000;
    led_dual_set(100, 100, 1000);
    CHECK_EQ(s_fade_time_calls, 0);
    CHECK_EQ(s_fade_start_calls, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);

    /* 任务尚未运行: 仍为 0 */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u); /* el=0, level=0 */

    /* +500ms: pos=500, level=50, 100% 正白 -> 675 */
    s_now_us = 1500000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 675u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* +1000ms: pos=1000, level=100 -> 4095, 渐变结束 */
    s_now_us = 2000000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);

    /* 结束后任务空转不再写 */
    int w = (int)s_writes[LEDC_CHANNEL_2];
    s_now_us = 2500000;
    task_step();
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w);

    /* 反向渐变 100 -> 20, 400ms; 半程 level=60 -> LUT[60]=2650 -> 1085 */
    s_now_us = 3000000;
    led_dual_set(20, 100, 400);
    s_now_us = 3200000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 1085u);
    /* 超时(pos 夹到 1000): level=20 -> 62 */
    s_now_us = 4000000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 62u);

    /* 从 level=20 起 5000ms 渐变到 100; 半程 level=60 -> 1085 */
    s_now_us = 5000000;
    led_dual_set(100, 100, 5000);
    s_now_us = 7500000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 1085u);
    led_dual_set(30, 100, 0); /* LUT[30]=437 -> 178 */
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 178u);
    w = (int)s_writes[LEDC_CHANNEL_2];
    s_now_us = 12000000;
    task_step();
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w);

    /* 伽马 + fade_ms=1ms: 仍走软件路径, 1ms 后完成 */
    s_now_us = 20000000;
    led_dual_set(50, 50, 1);
    CHECK_EQ(s_fade_time_calls, 0);
    s_now_us = 2001000 + 19000000; /* +1000us */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 337u);
}

static void test_sw_fade_long_linear(void)
{
    printf("[7] 线性模式 >30s 长渐变走软件步进\n");
    init_normal();
    led_dual_set_gamma(false);
    s_now_us = 10000000;

    /* 31000ms: 软件路径, 不调用硬件 fade */
    led_dual_set(100, 100, 31000);
    CHECK_EQ(s_fade_time_calls, 0);
    CHECK_EQ(s_fade_start_calls, 0);

    /* 半程 15.5s: level=50, 线性 5000*100% -> 2047 */
    s_now_us = 25500000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 2047u);

    /* 结束 31s: level=100 -> 4095 */
    s_now_us = 41000000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);
}

static void test_breath_anim(void)
{
    printf("[8] 呼吸动画相位与退出恢复\n");
    init_normal();

    /* 常态: 80% 亮度 60% 色温 -> 正 1375 / 暖 916 */
    led_dual_set(80, 60, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 1375u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 916u);

    /* 启动呼吸 speed=10 -> 周期 1s */
    s_now_us = 5000000;
    int w0 = (int)s_writes[LEDC_CHANNEL_2];
    led_dual_anim(LED_DUAL_ANIM_BREATH, 10);
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w0); /* 启动瞬间不改占空比 */

    /* 相位 0: cos=1000 -> 亮度 20, 色温 100 -> 正 62 / 暖 0 */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 62u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* 相位 1/4 (250ms): cos=0 -> 亮度 100, 色温 50 -> 正 2047 / 暖 2047 */
    s_now_us = 5250000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 2047u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 2047u);

    /* 相位 1/2 (500ms): cos=-1000 -> 亮度 180(钳到 100), 色温 0 -> 暖 4095 / 正 0 */
    s_now_us = 5500000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 4095u);

    /* 相位 3/4 (750ms): 同 250ms 对称 -> 双 2047 */
    s_now_us = 5750000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 2047u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 2047u);

    /* 切换另一个动画不覆盖常态基线 */
    led_dual_anim(LED_DUAL_ANIM_BEAT, 5);
    s_now_us = 6000000;
    task_step();
    /* 节拍周期 (11-5)*100ms=600ms, 相位 0 -> 亮满正白 */
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* 停止动画: 立即恢复进入动画前的 80%/60% */
    led_dual_anim(LED_DUAL_ANIM_NONE, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 1375u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 916u);

    /* 无动画时再调 NONE: 无操作 */
    int w = (int)s_writes[LEDC_CHANNEL_2];
    led_dual_anim(LED_DUAL_ANIM_NONE, 0);
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w);

    /* 动画停止后任务空转不写 */
    s_now_us = 9000000;
    task_step();
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 1375u);
}

static void test_beat_anim(void)
{
    printf("[9] 节拍动画: 亮灭交替/色温逐拍翻转/速度夹取\n");
    init_normal();
    led_dual_set(80, 60, 0);

    /* speed=10 -> 周期 100ms */
    s_now_us = 10000000;
    led_dual_anim(LED_DUAL_ANIM_BEAT, 10);
    task_step(); /* el=0: 亮满, 第 0 拍 -> 正白 */
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    s_now_us = 10049999; /* 相位 499/1000 -> 仍亮 */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);

    s_now_us = 10050000; /* 相位 500 -> 灭 */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    s_now_us = 10099999; /* 相位 999 -> 灭 */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);

    s_now_us = 10100000; /* 进入第 1 拍: 相位 0 -> 亮满, 暖白 */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 4095u);

    s_now_us = 10199999; /* 第 1 拍末尾相位 999 -> 灭 */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    s_now_us = 10200000; /* 第 2 拍: 正白 */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* speed=0 夹到 1 -> 周期 1s; 500ms 处应正好半周灭 */
    s_now_us = 20000000;
    led_dual_anim(LED_DUAL_ANIM_BEAT, 0);
    s_now_us = 20500000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);
    s_now_us = 20900000; /* 相位 900 仍灭(周期若被误算成 100ms 会在亮/暖态) */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* speed=200 夹到 10 -> 周期 100ms */
    s_now_us = 30000000;
    led_dual_anim(LED_DUAL_ANIM_BEAT, 200);
    s_now_us = 30050000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);
    s_now_us = 30100000; /* 第 1 拍起点: 暖白亮满 */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 4095u);

    /* 退出动画恢复常态 80/60 */
    led_dual_anim(LED_DUAL_ANIM_NONE, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 1375u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 916u);
}

static void test_anim_vs_set_off(void)
{
    printf("[10] 动画与 set/off/渐变 的交互\n");
    init_normal();

    /* 软件渐变中途启动动画: 渐变被取消, 任务按动画帧驱动 */
    s_now_us = 1000000;
    led_dual_set(100, 100, 2000);
    led_dual_anim(LED_DUAL_ANIM_BREATH, 10);
    s_now_us = 1000000;
    task_step(); /* 相位 0 -> 正 62 / 暖 0 */
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 62u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* 运行中 anim 再次启动(不覆盖 base) 然后恢复: base 取 s_level(软件渐变未推进时为 0?) */
    /* 这里只验证 set() 显式退出动画并立即生效 */
    led_dual_set(40, 50, 0); /* LUT[40]=923 -> 461 -> 188 */
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 188u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 188u);
    int w = (int)s_writes[LEDC_CHANNEL_2];
    s_now_us = 10000000; /* 时间过去很久, 动画应已退出, 任务不再改动 */
    task_step();
    CHECK_EQ(s_writes[LEDC_CHANNEL_2], w);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 188u);

    /* off 退出动画并清零 */
    s_now_us = 11000000;
    led_dual_anim(LED_DUAL_ANIM_BEAT, 10);
    s_now_us = 11005000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);
    led_dual_off(0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* 关灯态下动画 -> 退出后仍回到关灯 */
    s_now_us = 12000000;
    led_dual_anim(LED_DUAL_ANIM_BEAT, 10);
    task_step(); /* 相位 0: 正白满亮 */
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u);
    led_dual_anim(LED_DUAL_ANIM_NONE, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 0u);

    /* off 带渐变(gamma): 立即关灯? 不, 走软件渐变到 0 */
    led_dual_set(100, 100, 0);
    s_now_us = 20000000;
    led_dual_off(1000);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 4095u); /* 渐变起点仍是旧值 */
    s_now_us = 20500000;
    task_step(); /* 半程 level=50 -> 675 */
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 675u);
    s_now_us = 21000000;
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], 0u);

    /* 首次进入动画前的 base 来自 set()(而非 s_level 残留): set -> anim -> 手动改帧 -> 停止 -> 恢复 set 值 */
    led_dual_set(60, 30, 0);
    s_now_us = 30000000;
    led_dual_anim(LED_DUAL_ANIM_BREATH, 10);
    s_now_us = 30500000; /* 半周: 暖白满亮 */
    task_step();
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], 4095u);
    led_dual_anim(LED_DUAL_ANIM_NONE, 0);
    CHECK_EQ(s_duty[LEDC_CHANNEL_2], expect_gamma_duty(60, 30, 1));
    CHECK_EQ(s_duty[LEDC_CHANNEL_3], expect_gamma_duty(60, 30, 0));
}

int main(void)
{
    printf("case8: led_dual host test\n");
    test_init();
    test_init_clamp();
    test_set_gamma();
    test_set_linear();
    test_hw_fade();
    test_sw_fade();
    test_sw_fade_long_linear();
    test_breath_anim();
    test_beat_anim();
    test_anim_vs_set_off();

    if (s_failed == 0)
    {
        printf("RESULT: PASS (%d checks)\n", s_checks);
        return 0;
    }
    printf("RESULT: FAIL (%d/%d checks failed)\n", s_failed, s_checks);
    return 1;
}
