/**
 * @file sensor_pir.c
 * @brief 热释电(PIR)运动检测: GPIO 任意边沿中断 -> 队列 -> pir_task -> 上层回调
 *
 * @par 数据通路
 * pir_isr(ISR 上下文, 只投队列) -> s_q(深度 4) -> pir_task(优先级 2) -> s_cb()
 *
 * @par 使能语义
 * init 之后 PIR 处于禁用态(不挂中断), 由上层按配置调 sensor_pir_set_enabled(true)
 * 才开始检测; 禁用时会摘掉中断并清空队列, 残留事件不会补触发。
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "sensor_pir.h"

static const char *TAG = "sensor_pir";

/* PIR 输出脚号; -1 = 尚未 sensor_pir_init */
static int s_gpio = -1;
/* 上层回调, 在 pir_task 上下文被调用 */
static pir_motion_cb_t s_cb = NULL;
/* ISR -> 任务的事件队列, 元素是触发中断的 GPIO 号 */
static QueueHandle_t s_q = NULL;
/* 是否已挂中断; 只有 true 时 ISR 才会产生事件 */
static bool s_enabled = false;

/**
 * @brief GPIO 中断服务程序: 只把事件丢进队列, 绝不阻塞
 * @param arg gpio 号(以 void* 传进来)
 * @note 运行在 ISR 上下文: 不能调用日志、不能阻塞、不能 malloc;
 *       队列满(xQueueSendFromISR 返回失败)时事件被静默丢弃, 属预期行为
 */
static void IRAM_ATTR pir_isr(void *arg)
{
    uint32_t gpio = (uint32_t)arg;
    xQueueSendFromISR(s_q, &gpio, NULL);
}

/**
 * @brief 消费队列, 触发回调(优先级 2, 平时阻塞, 给别的任务让路)
 * @param arg 未使用
 * @note 先取事件再判 s_enabled/s_cb: 禁用瞬间已入队的事件会被丢弃而不是补触发;
 *       回调在本任务里同步执行, 回调耗时不会阻塞 ISR, 但会延后后续事件的处理
 */
static void pir_task(void *arg)
{
    (void)arg;
    uint32_t e;
    for (;;)
    {
        if (xQueueReceive(s_q, &e, portMAX_DELAY) == pdTRUE && s_enabled && s_cb)
        {
            ESP_LOGI(TAG, "Motion detected");
            s_cb();
        }
    }
}

/**
 * @brief 初始化 PIR: 配置 GPIO 输入并启动 pir_task
 * @param gpio PIR 模块输出脚(GPIO 号)
 * @param cb   检测到运动时的回调; 传 NULL 则事件被静默吃掉(日志也不打)
 * @return 恒为 ESP_OK; gpio_config/gpio_install_isr_service 失败走 ESP_ERROR_CHECK 直接 abort,
 *         而 xQueueCreate/xTaskCreate 的返回值未检查(队列建失败时 set_enabled 会返回 INVALID_STATE)
 * @note 初始化后仍是禁用态, 必须再调 sensor_pir_set_enabled(true) 才开始检测
 * @note 中断类型用 GPIO_INTR_POSEDGE(仅上升沿): PIR 输出高有效, 下降沿代表
 *       "运动结束"而不是"又有人", 不应再刷一次 motion/打一条 Motion detected;
 *       参考 ESPHome gpio binary_sensor 默认只上升沿触发。引脚开内部上拉,
 *       对应 PIR 模块输出应为开漏/推挽高有效
 * @note gpio_install_isr_service(0) 是全局一次性的: 若别处已装过会返回
 *       ESP_ERR_INVALID_STATE, 被 ESP_ERROR_CHECK 变成 abort
 */
esp_err_t sensor_pir_init(int gpio, pir_motion_cb_t cb)
{
    s_gpio = gpio;
    s_cb = cb;

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE, /* 仅高有效上升沿 = 检测到运动 */
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    s_q = xQueueCreate(4, sizeof(uint32_t));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    /* init 后默认禁用, 等上层按配置调用 sensor_pir_set_enabled() */
    s_enabled = false;

    xTaskCreate(pir_task, "pir_task", 3072, NULL, 2, NULL);
    ESP_LOGI(TAG, "PIR on GPIO%d (disabled by default)", gpio);
    return ESP_OK;
}

/**
 * @brief 运行期开启/关闭 PIR 检测
 * @param en true=挂 GPIO 中断开始检测; false=摘中断并清空队列
 * @return ESP_OK 成功(含"状态未变化"的快速返回); ESP_ERR_INVALID_STATE = 尚未 sensor_pir_init
 * @note 关闭后 sensor_pir_active() 恒返回 false, 且队列里残留的旧事件被 xQueueReset 丢掉
 */
esp_err_t sensor_pir_set_enabled(bool en)
{
    if (s_gpio < 0 || !s_q)
        return ESP_ERR_INVALID_STATE;
    if (en == s_enabled)
        return ESP_OK;
    if (en)
        gpio_isr_handler_add((gpio_num_t)s_gpio, pir_isr, (void *)s_gpio);
    else
    {
        gpio_isr_handler_remove((gpio_num_t)s_gpio);
        xQueueReset(s_q);
    }
    s_enabled = en;
    ESP_LOGI(TAG, "PIR %s", en ? "enabled" : "disabled");
    return ESP_OK;
}

/** @brief 取 PIR 是否已使能 */
bool sensor_pir_is_enabled(void)
{
    return s_enabled;
}

/**
 * @brief 读取 PIR 输出当前电平(不是"最近是否触发过事件")
 * @return true 此刻引脚为高(有运动输出); 禁用或未 init 时恒 false
 * @note 用于判断"人是否仍在动"这类电平查询; 边沿事件请用回调, 两者语义不同
 */
bool sensor_pir_active(void)
{
    if (!s_enabled || s_gpio < 0)
        return false;
    return (bool)gpio_get_level(s_gpio);
}
