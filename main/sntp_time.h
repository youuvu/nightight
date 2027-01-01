/*
 * sntp_time —— SNTP 对时封装(esp_netif_sntp, IDF 6.x)
 *
 * 时区固定中国 UTC+8;拿到 IP 后开始轮询 NTP 服务器
 * (服务器由 Kconfig NIGHT_LIGHT_SNTP_SERVER 指定)。
 * 业务侧用 sntp_time_synced() 判断"对时是否成功"——
 * 未对成功前, 依赖时间的功能(睡眠模式)不生效。
 */
#pragma once

#include <stdbool.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 设时区(UTC+8)并注册 SNTP 客户端, 不启动轮询
 * @note 开机在 netif 就绪后调用一次; 服务器由 Kconfig NIGHT_LIGHT_SNTP_SERVER 指定
 */
void sntp_time_init(void);

/**
 * @brief 启动 SNTP 轮询(开始对时)
 * @note 拿到 IP 后调用; 重复调用安全
 */
void sntp_time_start(void);

/**
 * @brief 查询对时是否成功
 * @return true 已同步
 * @note 未同步前, 依赖时间的功能(睡眠模式、定时任务)不生效
 */
bool sntp_time_synced(void);

/**
 * @brief 获取当前本地时间
 * @return 当前时间的 time_t(已按 UTC+8 补偿); 未对时成功前该值不可信
 */
time_t sntp_time_now(void);

#ifdef __cplusplus
}
#endif
