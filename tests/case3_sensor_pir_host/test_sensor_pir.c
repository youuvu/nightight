/**
 * @file test_sensor_pir.c
 * @brief 测试案例 3: 热释电 PIR 驱动(sensor_pir.c)主机侧测试(不需要开发板)
 *
 * 用 tests/stubs 里的最小 FreeRTOS/GPIO/日志桩驱动真实驱动源码:
 * 验证 默认禁用 / 使能后中断->队列->任务->回调 全链路 / 禁用清队列丢弃残留事件 /
 *      电平查询 active 随使能变化。
 *
 * 编译运行: 见同目录 run.bat / run.sh
 * 预期结果: 末尾打印 "RESULT: PASS (N checks)" 且退出码为 0
 */
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "sensor_pir.h"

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
            printf("  [FAIL] %s:%d  %s = %ld, 期望 %ld\n", __FILE__, __LINE__, \
                   #got, _g, _w);                                          \
        }                                                                  \
    } while (0)

/* ==================== FreeRTOS 桩实现 ==================== */

#define GPIODRV_MAX 40

static jmp_buf       g_escape; /* 队列空时从 pir_task 的无限循环里跳出来 */
static TaskFunction_t g_task_fn;
static void          *g_task_arg;
static int            g_task_created;

static int g_level[GPIODRV_MAX];
static gpio_isr_t g_isr[GPIODRV_MAX];
static int g_gpio_cfg_cnt;

struct fake_queue
{
    uint32_t buf[8];
    int head, tail;
};

static struct fake_queue g_q;

QueueHandle_t xQueueCreate(UBaseType_t len, UBaseType_t item_size)
{
    (void)len;
    (void)item_size;
    g_q.head = g_q.tail = 0;
    return &g_q;
}

static int q_count(void) { return g_q.tail - g_q.head; }

BaseType_t xQueueSendFromISR(QueueHandle_t q, const void *item, BaseType_t *woken)
{
    if (woken)
        *woken = pdFALSE;
    if (!q || q_count() >= 8)
        return pdFALSE;
    q->buf[q->tail++ % 8] = *(const uint32_t *)item;
    return pdTRUE;
}

BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait)
{
    (void)wait;
    return xQueueSendFromISR(q, item, NULL);
}

BaseType_t xQueueReceive(QueueHandle_t q, void *out, TickType_t wait)
{
    (void)wait;
    if (!q || q_count() <= 0)
        longjmp(g_escape, 1); /* 队列空: 结束本轮任务步进 */
    *(uint32_t *)out = q->buf[q->head++ % 8];
    if (g_q.head == g_q.tail)
        g_q.head = g_q.tail = 0;
    return pdTRUE;
}

BaseType_t xQueueReset(QueueHandle_t q)
{
    if (q)
        q->head = q->tail = 0;
    return pdPASS;
}

BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack,
                       void *arg, UBaseType_t prio, TaskHandle_t *out)
{
    (void)name;
    (void)stack;
    (void)prio;
    (void)out;
    g_task_fn = fn;
    g_task_arg = arg;
    g_task_created = 1;
    return pdPASS;
}

/* ==================== GPIO 桩实现 ==================== */

void test_gpio_reset(void)
{
    memset(g_level, 0, sizeof(g_level));
    memset(g_isr, 0, sizeof(g_isr));
    g_gpio_cfg_cnt = 0;
}

void test_gpio_set_level(int gpio, int level)
{
    if (gpio >= 0 && gpio < GPIODRV_MAX)
        g_level[gpio] = level;
}

void test_gpio_fire_isr(int gpio)
{
    if (gpio >= 0 && gpio < GPIODRV_MAX && g_isr[gpio])
        g_isr[gpio]((void *)(uint32_t)gpio);
}

int test_gpio_isr_installed(int gpio)
{
    return (gpio >= 0 && gpio < GPIODRV_MAX) ? (g_isr[gpio] != NULL) : 0;
}

esp_err_t gpio_config(const gpio_config_t *cfg)
{
    (void)cfg;
    g_gpio_cfg_cnt++;
    return ESP_OK;
}

esp_err_t gpio_install_isr_service(int flags)
{
    (void)flags;
    return ESP_OK;
}

esp_err_t gpio_isr_handler_add(gpio_num_t gpio, gpio_isr_t isr, void *arg)
{
    if (gpio < 0 || gpio >= GPIODRV_MAX)
        return ESP_ERR_INVALID_ARG;
    g_isr[gpio] = isr;
    (void)arg;
    return ESP_OK;
}

esp_err_t gpio_isr_handler_remove(gpio_num_t gpio)
{
    if (gpio < 0 || gpio >= GPIODRV_MAX)
        return ESP_ERR_INVALID_ARG;
    g_isr[gpio] = NULL;
    return ESP_OK;
}

int gpio_get_level(gpio_num_t gpio)
{
    if (gpio < 0 || gpio >= GPIODRV_MAX)
        return 0;
    return g_level[gpio];
}

/* ==================== 被测驱动 ==================== */

static int s_cb_count = 0;

static void pir_cb(void)
{
    s_cb_count++;
}

/** 让 pir_task 消费当前队列里的事件(队列空即返回) */
static void pir_step(void)
{
    if (!g_task_fn)
        return;
    if (setjmp(g_escape) == 0)
        g_task_fn(g_task_arg);
}

int main(void)
{
    printf("===== case3: sensor_pir driver host tests =====\n");
    test_gpio_reset();

    /* 1) 未初始化: set_enabled 返回 INVALID_STATE, active 恒 false */
    printf("[TEST] 未初始化行为\n");
    CHECK_EQ(sensor_pir_set_enabled(true), ESP_ERR_INVALID_STATE);
    CHECK(!sensor_pir_is_enabled());
    CHECK(!sensor_pir_active());

    /* 2) 初始化: 配置 GPIO / 建队列 / 建任务, 默认禁用且不挂中断 */
    printf("[TEST] 初始化后默认禁用\n");
    const int PIN = 7;
    CHECK_EQ(sensor_pir_init(PIN, pir_cb), ESP_OK);
    CHECK(g_gpio_cfg_cnt == 1);
    CHECK(g_task_created == 1);
    CHECK(!sensor_pir_is_enabled());
    CHECK(!test_gpio_isr_installed(PIN));
    test_gpio_set_level(PIN, 1); /* 引脚为高也不应报 active */
    CHECK(!sensor_pir_active());

    /* 3) 使能: 挂中断; 中断 -> 队列 -> 任务 -> 回调 */
    printf("[TEST] 使能后中断->队列->任务->回调 全链路\n");
    CHECK_EQ(sensor_pir_set_enabled(true), ESP_OK);
    CHECK(sensor_pir_is_enabled());
    CHECK(test_gpio_isr_installed(PIN));
    CHECK(sensor_pir_active()); /* 电平 High */

    test_gpio_set_level(PIN, 0);
    CHECK(!sensor_pir_active()); /* 电平 Low */

    test_gpio_fire_isr(PIN);
    test_gpio_fire_isr(PIN);
    pir_step(); /* 任务消费两个事件 → 回调两次 */
    CHECK_EQ(s_cb_count, 2);

    /* 4) 禁用: 摘中断 + 清队列, 残留事件不补触发 */
    printf("[TEST] 禁用后清空残留事件\n");
    test_gpio_fire_isr(PIN); /* 先入队一个事件 */
    CHECK_EQ(sensor_pir_set_enabled(false), ESP_OK);
    CHECK(!sensor_pir_is_enabled());
    CHECK(!test_gpio_isr_installed(PIN));
    pir_step(); /* 队列已清空, 不应再触发回调 */
    CHECK_EQ(s_cb_count, 2);

    /* 5) 再次使能: 重新挂中断, 事件恢复上报 */
    printf("[TEST] 重新使能\n");
    CHECK_EQ(sensor_pir_set_enabled(true), ESP_OK);
    test_gpio_fire_isr(PIN);
    pir_step();
    CHECK_EQ(s_cb_count, 3);
    CHECK_EQ(sensor_pir_set_enabled(true), ESP_OK); /* 重复使能幂等 */
    CHECK_EQ(s_cb_count, 3);

    printf("RESULT: %s (%d checks%s)\n",
           s_failed == 0 ? "PASS" : "FAIL", s_checks,
           s_failed == 0 ? "" : ", 有失败项");
    if (s_failed)
        printf("        失败 %d 项\n", s_failed);
    return s_failed == 0 ? 0 : 1;
}
