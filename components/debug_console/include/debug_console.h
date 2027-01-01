/**
 * @file debug_console.h
 * @brief 串口命令行调试组件(移植自 ESP-IDF examples/system/console)
 *
 * @par 来源
 * - examples/system/console/basic(main/console_example_main.c): esp_console REPL 框架
 * - examples/system/console/advanced/components/cmd_system/cmd_system_common.c
 * - examples/system/console/advanced/components/cmd_nvs/cmd_nvs.c
 *
 * 在此基础上增加夜灯业务调试命令(state/log/on/off/bright/ct/th/radar/pir/
 * timer/cd/scene/cal/ota/wifi/raw), 输出统一 key=value, 方便 AI 通过串口调试。
 *
 * @note 控制台 I/O 复用工程已有的 ESP-IDF 控制台通道(USB Serial/JTAG, 即烧录口),
 *       不额外占用 UART 引脚(UART0 已给 LD2420 雷达)。
 */
#pragma once

#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 应用注入的额外状态/日志输出钩子(避免组件反向依赖 main)
 */
typedef struct {
    /** 追加运行态 key=value 多行(与 /api/state 同口径); 可为 NULL */
    void (*extra_state)(char *out, size_t len, void *ctx);
    /** 追加最近事件日志; 可为 NULL */
    void (*event_log)(char *out, size_t len, void *ctx);
    void *ctx; /**< 透传给上面两个回调的用户上下文 */
} debug_console_hooks_t;

/**
 * @brief 初始化串口命令行 REPL
 *
 * 注册官方 help/version/restart/free/heap/tasks/log_level/nvs 命令,
 * 以及夜灯业务调试命令; 启动独立 REPL 任务, 不阻塞调用者。
 * @param hooks 应用钩子(可为 NULL)
 * @return ESP_OK 成功
 * @note 幂等: 重复调用只更新 hooks
 */
esp_err_t debug_console_init(const debug_console_hooks_t *hooks);

#ifdef __cplusplus
}
#endif
