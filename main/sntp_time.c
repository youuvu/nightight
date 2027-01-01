/**
 * @file sntp_time.c
 * @brief SNTP 对时实现(esp_netif_sntp, IDF 6.x)
 *
 * @par 参考实现
 * D:\esp6.1\C3\sntp(IDF 官方 LwIP SNTP 例程, IDF 6.x esp_netif_sntp API):
 *   - esp_netif_sntp_init: 配服务器 + start=false(等 IP 再启动)
 *   - esp_netif_sntp_start: 拿到 IP 后显式启动
 *   - 时区: setenv("TZ", "CST-8") + tzset(中国 UTC+8)
 *   - sync_cb: 同步成功回调(记录状态 + 日志)
 *
 * @note 时区必须早于任何 localtime_r/strftime: ESP-IDF 默认 TZ 是 UTC,
 *       漏设会让日志里所有时间差 8 小时。
 */
#include <string.h>
#include <time.h>
#include <sys/time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_sntp.h"
#include "esp_netif_sntp.h"
#include "sdkconfig.h"

#include "sntp_time.h"

static const char *TAG = "sntp_time";

/* 跨任务标志的 volatile 说明: 防止 getter 被内联后把值缓存进寄存器 */
static volatile bool s_synced = false; /* 同步成功标志(sync_cb 置位) */
/* 是否已调过 esp_netif_sntp_start, 保证只启动一次(库内部自己持续重试) */
static bool          s_started = false;

/**
 * @brief SNTP 同步成功回调: 置标志 + 打印一次对时后的本地时间
 * @param tv 同步时间(lwip 提供, 本实现不使用)
 * @note 在 SNTP/lwip 的上下文里执行, 只做置位和一条日志, 不可阻塞;
 *       每次成功同步都会回调一次(lwip 会周期性重新对时), 所以日志可能重复出现
 */
static void on_sync(struct timeval *tv)
{
    (void)tv;
    s_synced = true;
    time_t now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    char ts[24];
    strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm);
    ESP_LOGI(TAG, "对时成功: %s (UTC+8)", ts);
}

/**
 * @brief 设时区(UTC+8)并注册 SNTP 客户端, 但不启动轮询
 * @note 服务器来自 Kconfig CONFIG_NIGHT_LIGHT_SNTP_SERVER; cfg.start=false,
 *       必须等拿到 IP 后再调 sntp_time_start()
 * @note 初始化失败只打警告不返回错误: 之后 time(NULL) 停在 1970 附近,
 *       日志记录会以 epoch=0(未对时)形式保存
 */
void sntp_time_init(void)
{
    /* 时区: 中国标准时间(UTC+8) */
    setenv("TZ", "CST-8", 1);
    tzset();

    esp_sntp_config_t cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG(CONFIG_NIGHT_LIGHT_SNTP_SERVER);
    cfg.start = false; /* 初始化不启动, 等拿到 IP 后 sntp_time_start() */
    cfg.sync_cb = on_sync;
    if (esp_netif_sntp_init(&cfg) == ESP_OK)
        ESP_LOGI(TAG, "SNTP 就绪: server=%s (等 IP 后启动)", CONFIG_NIGHT_LIGHT_SNTP_SERVER);
    else
        ESP_LOGW(TAG, "SNTP 初始化失败, 时间相关功能不可用");
}

/**
 * @brief 启动 SNTP 轮询(开始对时)
 * @note 幂等: 重复调用只认第一次。lwip SNTP 自己会持续轮询重试,
 *       不需要上层反复调用来"催"。
 * @note 必须在 sntp_time_init() 之后、且已拿到 IP 时调用;
 *       启动失败只打警告, s_started 保持 false 以便下次再试
 */
void sntp_time_start(void)
{
    if (s_started)
        return; /* 幂等: lwip SNTP 会持续轮询重试, 启动一次即可 */
    if (esp_netif_sntp_start() == ESP_OK) {
        s_started = true;
        ESP_LOGI(TAG, "SNTP 已启动, 轮询对时中");
    } else {
        ESP_LOGW(TAG, "SNTP 启动失败");
    }
}

/**
 * @brief 查询是否已成功对时过
 * @return true 至少成功同步过一次
 * @note 一旦置位就永不清零(掉电重启才复位), 不代表"此刻网络正常";
 *       未同步前依赖时间的业务(睡眠模式/定时/日志时间戳)都不应生效
 */
bool sntp_time_synced(void)
{
    return s_synced;
}

/**
 * @brief 取当前本地时间
 * @return time(NULL), 已由系统按 TZ=CST-8 偏移; 未对时前该值不可信(≈1970)
 */
time_t sntp_time_now(void)
{
    return time(NULL);
}
