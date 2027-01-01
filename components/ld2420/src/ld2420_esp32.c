/**
 * @file    ld2420_esp32.c
 * @brief   LD2420 ESP-IDF 移植层实现(普通 UART 驱动 + 独立 FreeRTOS 任务)
 *
 * @par 数据链路(拉模式,零额外缓冲)
 *   ld2420_task(10ms 节拍)
 *     └─ ld2420_update()                       核心驱动主入口(ld2420.h)
 *          ├─ port->uart_read() -> uart_read_bytes(超时 0,非阻塞)
 *          ├─ 逐字节解析(能量/调试/应答/文本帧)+ 命令状态机 + 校准状态机
 *          └─ 存在状态合成 + 回调
 *   命令发送:ld2420_cmd_*() -> port->uart_write() -> uart_write_bytes(TX 缓冲,非阻塞)
 *
 * @par 为什么不用 UHCI DMA
 *   115200 只有约 11.5KB/s,UART 驱动自带 RX FIFO(2KB)
 *   足够容纳;普通驱动无 DMA 重挂状态机,移植和维护都简单,
 *   能量模式(10Hz)甚至调试模式(10Hz)都不会溢出。
 */
#include "ld2420_esp32.h"

#include <string.h>
#include <stdint.h>

#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_private/esp_gpio_reserve.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ld2420-esp";

/* 默认参数(ESP32-C3 常用:UART0 原生引脚 21/20,控制台走内置 USB 后 UART0 空闲可用) */
#define LD2420_ESP32_UART_NUM_DEFAULT 0
#define LD2420_ESP32_TX_PIN_DEFAULT 21
#define LD2420_ESP32_RX_PIN_DEFAULT 20
#define LD2420_ESP32_BAUD_DEFAULT 115200
#define LD2420_ESP32_RX_BUF_SIZE 2048 /* UART 驱动 RX FIFO;10ms 节拍下 115200 最多 ~115B/拍,余量充足 */
#define LD2420_ESP32_TX_BUF_SIZE 256  /* 命令帧最大 15+ 字节,256 足够 */
#define LD2420_ESP32_TASK_STACK 4096
#define LD2420_ESP32_TASK_PRIO 5
#define LD2420_ESP32_TICK_MS 10
#define LD2420_ESP32_NO_DATA_WARN_MS 10000 /* 超过 10s 无数据帧:节流告警 */

static ld2420_t s_dev;
static ld2420_port_t s_port;
static TaskHandle_t s_task = NULL;
static int s_uart_num = -1;
static int s_tx_pin = -1;
static int s_rx_pin = -1;
static int s_presence_pin = -1;
static bool s_presence_active_low = false;
static bool s_initialized = false;

/* ==================== 端口层实现(核心驱动的 4 个接口) ==================== */

/**
 * @brief 串口写(命令帧):UART 驱动拷入 TX 缓冲即返回,非阻塞
 * @param data 待发送字节
 * @param len  字节数
 * @param ctx  未使用
 * @return 实际写入字节数(写入不足只打 WARN,由上层超时兜底)
 */
static int esp_port_uart_write(const uint8_t *data, uint16_t len, void *ctx)
{
    (void)ctx;
    int n = uart_write_bytes((uart_port_t)s_uart_num, data, len);
    if (n != (int)len)
    {
        ESP_LOGW(TAG, "uart_write short: %d/%u (TX busy?)", n, (unsigned)len);
    }
    return n;
}

/**
 * @brief 串口非阻塞读:超时 0 = 立即返回现有数据
 * @param buf     接收缓冲
 * @param max_len 最多读取字节数
 * @param ctx     未使用
 * @return 实际读到的字节数(0 = 当前 FIFO 已空)
 * @note 核心驱动循环调用直到返回 0,所以这里绝不能阻塞
 */
static int esp_port_uart_read(uint8_t *buf, uint16_t max_len, void *ctx)
{
    (void)ctx;
    return uart_read_bytes((uart_port_t)s_uart_num, buf, max_len, 0);
}

/**
 * @brief 系统时间(ms):esp_timer 微秒 / 1000 截成 32 位
 * @param ctx 未使用
 * @return 毫秒计数;32 位回绕由核心驱动的无符号减法处理
 */
static uint32_t esp_port_now_ms(void *ctx)
{
    (void)ctx;
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/**
 * @brief 存在输出 GPIO 电平(可选,OT2)
 * @param ctx 未使用
 * @return 1 = 有人,0 = 无人(按 s_presence_active_low 做了有效电平归一)
 * @note 只有配置了 presence_pin 才会被挂到端口层;否则该指针为 NULL,
 *       核心驱动不会用它回退
 */
static int esp_port_read_presence_io(void *ctx)
{
    (void)ctx;
    int lvl = gpio_get_level((gpio_num_t)s_presence_pin);
    return s_presence_active_low ? (lvl == 0) : (lvl != 0);
}

/* ==================== 独立消费任务 ==================== */

/**
 * @brief 驱动任务:10ms 节拍调用 ld2420_update()
 * @param arg 设备句柄(即 &s_dev)
 * @note ld2420_update() 内部:读空 UART RX FIFO 并逐字节解析 + 推进命令/校准状态机
 *       + 合成存在状态并触发回调。无数据时同样调用 —— 命令超时判定靠它推进。
 *       超过 10s 没有数据帧会打一条 WARN(按 10s 节流,只提示接线/波特率问题)。
 */
static void ld2420_task(void *arg)
{
    ld2420_t *dev = (ld2420_t *)arg;
    int64_t last_warn_us = 0;

    for (;;)
    {
        ld2420_update(dev);

        /* 无数据告警(节流:10s 最多一次) */
        uint32_t age = ld2420_data_age_ms(dev);
        int64_t now_us = esp_timer_get_time();
        bool no_data = (age == UINT32_MAX) || (age > LD2420_ESP32_NO_DATA_WARN_MS);
        if (no_data && (now_us - last_warn_us) > ((int64_t)LD2420_ESP32_NO_DATA_WARN_MS * 1000))
        {
            last_warn_us = now_us;
            if (age == UINT32_MAX)
            {
                ESP_LOGW(TAG, "no data yet (never got a frame) - check wiring OT1->rx, rx->tx, 3.3V, baud");
            }
            else
            {
                ESP_LOGW(TAG, "no data for %lu ms (data lost?) - check module/wiring", (unsigned long)age);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(LD2420_ESP32_TICK_MS));
    }
}

/* ==================== 对外接口 ==================== */

/**
 * @brief 初始化:配 UART、(可选)存在 GPIO、装核心驱动、创建独立任务
 * @param cfg 配置(未填字段用默认:uart0 / tx21 / rx20 / 115200);回调在 ld2420 任务上下文触发
 * @return ESP_OK 成功;ESP_ERR_INVALID_ARG 配置为空/核心驱动初始化失败;
 *         ESP_ERR_INVALID_STATE 已初始化过(须先 deinit);ESP_ERR_NO_MEM 任务创建失败;
 *         其余为 GPIO/UART 驱动返回的错误码
 * @note ① 先把 tx_pin 驱高并撤销 GPIO 占用登记,保证初始化窗口模块 RX 线不悬空;
 *       ② 装 UART 驱动并清空输入 FIFO(丢弃上电噪声);
 *       ③ 核心驱动用静态存储 s_dev/s_port,无堆分配;
 *       ④ 失败路径统一删任务、卸 UART、复位引脚
 */
esp_err_t ld2420_esp32_init(const ld2420_esp32_config_t *cfg)
{
    ESP_RETURN_ON_FALSE(cfg, ESP_ERR_INVALID_ARG, TAG, "cfg is NULL");
    ESP_RETURN_ON_FALSE(!s_initialized, ESP_ERR_INVALID_STATE, TAG, "already initialized, call deinit first");

    int uart_num = (cfg->uart_num > 0) ? cfg->uart_num : LD2420_ESP32_UART_NUM_DEFAULT;
    int tx_pin = (cfg->tx_pin >= 0) ? cfg->tx_pin : LD2420_ESP32_TX_PIN_DEFAULT;
    int rx_pin = (cfg->rx_pin >= 0) ? cfg->rx_pin : LD2420_ESP32_RX_PIN_DEFAULT;
    uint32_t baud = (cfg->baud_rate != 0) ? cfg->baud_rate : LD2420_ESP32_BAUD_DEFAULT;

    s_uart_num = uart_num;
    s_tx_pin = tx_pin;
    s_rx_pin = rx_pin;
    s_presence_pin = cfg->presence_pin;
    s_presence_active_low = cfg->presence_active_low;

    esp_err_t ret;

    /* ① 先把 tx_pin 驱高(UART 空闲电平):
     *    初始化窗口内模块 RX 线保持确定的高电平,不许悬空/拉低。
     *    这是“直接上电无数据”防护的一环(见头文件控制台警告一节)。 */
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << tx_pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ret = gpio_config(&io);
    if (ret != ESP_OK)
    {
        return ret;
    }
    gpio_set_level((gpio_num_t)tx_pin, 1);
    /* gpio_config(OUTPUT) 内部已把该引脚登记为占用(esp_gpio_reserve),
     * 先释放,否则 uart_set_pin() 再登记时会冲突告警 "GPIO x is not usable" */
    esp_gpio_revoke(1ULL << tx_pin);

    /* ② 数据 UART:115200-8-N-1(老固件 < v1.5.3 用 256000) */
    uart_config_t uart_cfg = {
        .baud_rate = (int)baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ret = uart_driver_install((uart_port_t)uart_num, LD2420_ESP32_RX_BUF_SIZE, LD2420_ESP32_TX_BUF_SIZE, 0, NULL, 0);
    if (ret != ESP_OK)
    {
        goto fail;
    }
    ret = uart_param_config((uart_port_t)uart_num, &uart_cfg);
    if (ret != ESP_OK)
    {
        goto fail;
    }
    ret = uart_set_pin((uart_port_t)uart_num, tx_pin, rx_pin, -1, -1);
    if (ret != ESP_OK)
    {
        goto fail;
    }
    /* 清空安装前可能已进入 FIFO 的噪声字节,避免污染首帧解析 */
    uart_flush_input((uart_port_t)uart_num);

    /* ③ 存在输出 GPIO(可选,OT2) */
    if (s_presence_pin >= 0)
    {
        gpio_config_t pio = {
            .pin_bit_mask = 1ULL << s_presence_pin,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ret = gpio_config(&pio);
        if (ret != ESP_OK)
        {
            goto fail;
        }
    }

    /* ④ 核心驱动初始化(静态存储,无堆分配) */
    s_port.uart_write = esp_port_uart_write;
    s_port.uart_read = esp_port_uart_read;
    s_port.now_ms = esp_port_now_ms;
    s_port.read_presence_io = (s_presence_pin >= 0) ? esp_port_read_presence_io : NULL;

    ld2420_config_t core_cfg = {
        .port = &s_port,
        .user_ctx = cfg->user_ctx,
        .on_energy = cfg->on_energy,
        .on_debug = cfg->on_debug,
        .on_text = cfg->on_text,
        .on_presence = cfg->on_presence,
        .on_cmd_done = cfg->on_cmd_done,
    };
    if (ld2420_init(&s_dev, &core_cfg) != 0)
    {
        ret = ESP_ERR_INVALID_ARG;
        goto fail;
    }

    /* ⑤ 独立任务:周期性推进核心驱动 */
    s_task = NULL;
    if (xTaskCreate(ld2420_task, "ld2420", LD2420_ESP32_TASK_STACK, &s_dev, LD2420_ESP32_TASK_PRIO, &s_task) != pdPASS)
    {
        ret = ESP_ERR_NO_MEM;
        goto fail;
    }

    s_initialized = true;
    ESP_LOGI(TAG, "init ok: uart%d tx=%d rx=%d pres=%d baud=%lu",
             uart_num, tx_pin, rx_pin, s_presence_pin, (unsigned long)baud);
    return ESP_OK;

fail:
    if (s_task)
    {
        vTaskDelete(s_task);
        s_task = NULL;
    }
    uart_driver_delete((uart_port_t)uart_num);
    gpio_reset_pin((gpio_num_t)tx_pin);
    if (s_presence_pin >= 0)
    {
        gpio_reset_pin((gpio_num_t)s_presence_pin);
    }
    s_uart_num = -1;
    s_tx_pin = -1;
    s_rx_pin = -1;
    s_presence_pin = -1;
    return ret;
}

/**
 * @brief 反初始化:删任务、卸 UART、恢复引脚
 * @note 未初始化时直接返回;复位 tx/rx/存在三个引脚后状态全部清回 -1,
 *       之后可以再次 ld2420_esp32_init()
 */
void ld2420_esp32_deinit(void)
{
    if (!s_initialized)
    {
        return;
    }
    if (s_task)
    {
        vTaskDelete(s_task);
        s_task = NULL;
    }
    uart_driver_delete((uart_port_t)s_uart_num);
    gpio_reset_pin((gpio_num_t)s_tx_pin);
    gpio_reset_pin((gpio_num_t)s_rx_pin);
    if (s_presence_pin >= 0)
    {
        gpio_reset_pin((gpio_num_t)s_presence_pin);
    }
    s_uart_num = -1;
    s_tx_pin = -1;
    s_rx_pin = -1;
    s_presence_pin = -1;
    s_initialized = false;
    ESP_LOGI(TAG, "deinit done");
}

/**
 * @brief 取核心驱动句柄(之后可直接用 ld2420.h 的完整 API)
 * @return 未初始化返回 NULL
 * @note 返回的是本文件内的静态对象 &s_dev,不要 free
 */
ld2420_t *ld2420_esp32_get_dev(void)
{
    return s_initialized ? &s_dev : NULL;
}

/* ==================== TX 线高阻控制 ==================== */

/**
 * @brief 把 tx_pin 设为高阻输入(断开 UART TX 驱动,iomux 切回 GPIO 功能)
 * @note 未初始化或 tx_pin < 0 时直接返回;INPUT + 无上下拉 = 线悬空,
 *       与"串口线拔掉"电学等效 —— 用于模块重新上电窗口,否则模块 RX 被驱动会卡死
 */
void ld2420_esp32_set_tx_high_z(void)
{
    if (!s_initialized || s_tx_pin < 0)
    {
        return;
    }
    /* gpio_config 会把引脚 iomux 功能切回 GPIO 函数(断开 UART0_TXD 驱动),
     * INPUT + 无上下拉 = 高阻悬空 —— 与“串口线拔掉”电学等效 */
    esp_gpio_revoke(1ULL << s_tx_pin); /* 释放 UART 驱动的占用登记,避免冲突告警 */
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << s_tx_pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&io) == ESP_OK)
    {
        ESP_LOGI(TAG, "tx pin %d set to HIGH-Z (line floats like an unplugged cable)", s_tx_pin);
    }
}

/**
 * @brief 恢复 tx_pin 为 UART TX 输出(空闲高);之后 uart_write 才有效
 * @note 未初始化或 tx_pin < 0 时直接返回;顺序是"GPIO 输出先驱高 -> 撤销占用
 *       -> uart_set_pin 重新挂 TX",避免开漏低电平进模块 RX
 */
void ld2420_esp32_enable_tx(void)
{
    if (!s_initialized || s_tx_pin < 0)
    {
        return;
    }
    /* 先驱高(GPIO 功能,空闲电平),再切回 UART TX 驱动 */
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << s_tx_pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&io) != ESP_OK)
    {
        return;
    }
    gpio_set_level((gpio_num_t)s_tx_pin, 1);
    esp_gpio_revoke(1ULL << s_tx_pin); /* 释放 gpio_config 的占用,避免 uart_set_pin 冲突 */
    uart_set_pin((uart_port_t)s_uart_num, s_tx_pin, s_rx_pin, -1, -1);
    ESP_LOGI(TAG, "tx pin %d re-enabled (UART TX, idle high)", s_tx_pin);
}
