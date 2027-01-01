/**
 * @file    ld2420_esp32.h
 * @brief   LD2420 ESP-IDF 移植层(普通 UART + 独立 FreeRTOS 任务,最小依赖,易移植)
 *
 * 移植方法:把整个 components/ld2420 目录拷进任意 ESP-IDF 工程(放在 components/ 下),
 * 应用里:
 *
 *   #include "ld2420_esp32.h"
 *
 *   ld2420_esp32_config_t cfg = {
 *       .uart_num     = 0,      // 数据串口,不要用控制台占用的 UART!(C3 上 21/20 是 UART0 原生引脚)
 *       .tx_pin       = 21,     // MCU TX -> LD2420 RX(命令输入)
 *       .rx_pin       = 20,     // LD2420 OT1(数据输出)-> MCU RX
 *       .presence_pin = -1,     // LD2420 OT2(存在输出,可选,-1 = 不用)
 *       .on_presence  = my_cb,  // 可选回调
 *   };
 *   ESP_ERROR_CHECK(ld2420_esp32_init(&cfg));
 *
 * init 后组件自动创建独立 FreeRTOS 任务(ld2420_task,10ms 节拍)周期性推进
 * 核心驱动:数据帧解析 / 配置命令状态机 / 存在状态合成。
 * 应用侧只需轮询 ld2420_present() / ld2420_state() / ld2420_distance_cm() /
 * ld2420_energy() 等接口(见 ld2420.h),或注册回调被动接收。
 *
 * ── 控制台警告(“直接上电无数据”坑的根源,必读)──────────────────────
 *   LD2420 的 RX 脚在模块自身上电窗口内不能收到任何有效波特率流量,
 *   否则模块启动期接收状态机会卡死,之后永久停止数据输出(必须重新上电)。
 *   因此:
 *   - ESP 日志控制台不要放在本组件使用的 UART / 引脚上
 *     (ESP32-C3 的默认控制台 UART0 引脚就是 GPIO20/21!);
 *   - C3 请用内置 USB 控制台:sdkconfig.defaults 加
 *       CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y
 *   - 其他芯片:把控制台放到另一路 UART / USB,数据 UART 保持独立。
 *
 *   本移植层 init 时会先把 tx_pin 驱为高电平(UART 空闲电平),
 *   再安装 UART 驱动,保证整个初始化窗口模块 RX 线都是确定的高电平。
 *
 * 接线(新固件 ≥ v1.5.3,市面常见):
 *   LD2420 3V3 -> 3.3V(必须 3.3V 供电,接 5V 会烧!)
 *   LD2420 GND -> GND
 *   LD2420 OT1 -> MCU 串口 RXD(串口数据输出)
 *   LD2420 RX  -> MCU 串口 TXD(命令输入)
 *   LD2420 OT2 -> MCU GPIO(存在输出,可选)
 * 老固件 < v1.5.3:串口数据在 OT2、存在输出在 OT1;波特率 256000。
 */
#ifndef LD2420_ESP32_H
#define LD2420_ESP32_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "ld2420.h"

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief ESP-IDF 移植层配置(未填字段用默认值:uart1 / tx21 / rx20 / 115200) */
    typedef struct
    {
        int uart_num;                        /* 数据 UART 号(0/1/2;C3 用 21/20 引脚时填 0;填 0 以下用默认) */
        int tx_pin;                          /* MCU TX 引脚(-> LD2420 RX) */
        int rx_pin;                          /* MCU RX 引脚(<- LD2420 OT1) */
        int presence_pin;                    /* LD2420 OT2 存在输出引脚(-1 = 不用) */
        bool presence_active_low;            /* true = 存在输出低电平有效 */
        uint32_t baud_rate;                  /* 0 = 默认 115200(老固件 < v1.5.3 用 256000) */

        void *user_ctx;                      /* 用户上下文,原样透传给所有回调 */

        /* 以下回调均可选(NULL = 不用),触发上下文为 ld2420 任务 */
        void (*on_energy)(const ld2420_energy_t *data, void *ctx);
        void (*on_debug)(const ld2420_debug_t *data, void *ctx);
        void (*on_text)(const ld2420_text_t *data, void *ctx);
        void (*on_presence)(bool present, void *ctx);
        void (*on_cmd_done)(ld2420_cmd_status_t status, void *ctx);
    } ld2420_esp32_config_t;

    /**
     * @brief 初始化:配 UART、(可选)存在 GPIO、装核心驱动、创建独立任务
     * @note  非阻塞;重复调用返回 ESP_ERR_INVALID_STATE
     */
    esp_err_t ld2420_esp32_init(const ld2420_esp32_config_t *cfg);

    /** @brief 反初始化:删任务、卸 UART、恢复引脚 */
    void ld2420_esp32_deinit(void);

    /**
     * @brief 获取核心驱动句柄,用 ld2420.h 的完整 API
     *       (ld2420_present / ld2420_cmd_read_version / ld2420_cal_start ...)
     * @return 未初始化返回 NULL
     */
    ld2420_t *ld2420_esp32_get_dev(void);

    /* ── TX 线高阻控制("插入 TX 线上电模块即卡死"的根治,见 README)──────
     *
     * 实测结论:LD2420 上电窗口内,其 RX 脚只要被驱动(高/低/任何电平)就会
     * 卡死,之后永久停发数据;RX 脚悬空(电缆未插)则正常启动出数据。
     * 因此"等模块上电/重新上电"期间,必须把 tx_pin 设为高阻(断开驱动),
     * 其效果与"拔掉串口线"完全等效:
     *
     *   模块掉电前:  ld2420_esp32_set_tx_high_z();   // 线变悬空
     *   (用户给模块掉电再上电)
     *   收到第一帧后:ld2420_esp32_enable_tx();       // 恢复驱动,可发命令 */

    /** @brief 把 tx_pin 设为高阻输入(断开 UART TX 驱动,iomux 切回 GPIO 功能) */
    void ld2420_esp32_set_tx_high_z(void);

    /** @brief 恢复 tx_pin 为 UART TX 输出(空闲高);之后 uart_write 才有效 */
    void ld2420_esp32_enable_tx(void);

#ifdef __cplusplus
}
#endif

#endif /* LD2420_ESP32_H */
