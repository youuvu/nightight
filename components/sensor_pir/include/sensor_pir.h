/*
 * sensor_pir —— 热释电(PIR)运动传感器
 *
 * GPIO 输入(检测到运动输出高电平),边沿中断 -> 队列 -> 小任务 -> 回调。
 * 本组件不关心"运动后要做什么",只通过回调把"有运动"这件事抛给上层
 * (app_main 把回调接到 light_ctl_motion)。
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 检测到运动(任意边沿)时的回调
 * @note 运行于 pir_task 上下文, 不要在回调里做耗时操作
 */
typedef void (*pir_motion_cb_t)(void);

/**
 * @brief 初始化 PIR: 配置 GPIO 输入并启动 pir_task
 * @param gpio PIR 模块的输出脚
 * @param cb   检测到运动时的回调
 * @return 恒为 ESP_OK(内部用 ESP_ERROR_CHECK, 配置失败会直接 abort)
 * @note 初始化后 PIR 处于禁用态, 需调用 sensor_pir_set_enabled(true) 才开始检测
 */
esp_err_t sensor_pir_init(int gpio, pir_motion_cb_t cb);

/**
 * @brief 运行期开启/关闭 PIR 检测
 * @param en true=挂载 GPIO 中断开始检测; false=卸载中断并清空事件队列
 * @return ESP_OK 成功; ESP_ERR_INVALID_STATE 表示尚未 sensor_pir_init
 * @note 关闭时 sensor_pir_active() 恒返回 false
 */
esp_err_t sensor_pir_set_enabled(bool en);

/**
 * @brief 查询 PIR 是否已使能
 * @return true 已使能
 */
bool sensor_pir_is_enabled(void);

/**
 * @brief 读取 PIR 当前输出电平
 * @return true 此刻有运动输出; 禁用或未初始化时恒 false
 * @note 用于判断"人是否仍在动"(电平), 与边沿事件区分
 */
bool sensor_pir_active(void);

#ifdef __cplusplus
}
#endif
