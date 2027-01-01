/*
 * ota_update —— HTTP OTA 升级(双 app 分区)
 *
 * 从用户给的 HTTP 地址下载固件 .bin, 写入非运行分区, 校验通过后
 * 设置下次启动分区并重启。失败不影响当前固件, 可重试。
 *
 * 只调:
 *   ota_update_start(url)   开始升级(非阻塞, 内部起任务)
 *   ota_update_busy()       是否升级中
 *   ota_update_percent()    下载进度 0..100; -1 = 长度未知(无 Content-Length)
 *   ota_update_state_str()  当前状态(任意上下文)
 *   ota_update_fail_reason() 失败原因(成功/非失败态为空串)
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 开始 HTTP OTA 升级(非阻塞, 内部起任务)
 * @param url 固件 .bin 的 HTTP 地址
 * @return ESP_OK 已受理; ESP_ERR_INVALID_STATE 表示已在升级中
 * @note 需 STA 已连上路由器, 纯 AP 模式不可用;
 *       校验通过后自动设置启动分区并重启, 失败则回到 idle, 不影响当前固件
 */
esp_err_t ota_update_start(const char *url);

/**
 * @brief "升级结束"回调类型
 * @note 仅在失败路径(任务退出前)调用; 成功会直接重启, 不回调
 */
typedef void (*ota_update_done_cb_t)(void);

/**
 * @brief 注册"升级结束"回调
 * @param cb 回调函数; 业务侧用它恢复升级期间挂起的状态(BLE 链路、Wi-Fi 省电模式等)
 */
void ota_update_set_done_cb(ota_update_done_cb_t cb);

/**
 * @brief 查询是否正在升级
 * @return true 升级进行中
 */
bool ota_update_busy(void);

/**
 * @brief 查询下载进度
 * @return 0..100 的百分比; -1 表示长度未知(响应无 Content-Length)
 */
int ota_update_percent(void);

/**
 * @brief 查询当前升级状态描述
 * @return 状态字符串(任意上下文可调用)
 */
const char *ota_update_state_str(void);

/**
 * @brief 查询升级失败原因
 * @return 失败原因字符串; 成功或非失败态返回空串
 */
const char *ota_update_fail_reason(void);

#ifdef __cplusplus
}
#endif
