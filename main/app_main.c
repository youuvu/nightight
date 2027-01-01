/**
 * @file app_main.c
 * @brief 夜灯启动入口: 只负责"组装接线", 不写业务逻辑
 *
 * @par 当前实现范围
 * 传感(光敏 + 毫米波雷达/热释电 PIR 可独立使能) + 双路 LED + 决策中枢 +
 * SoftAP 配网页(WiFi STA+AP) + MQTT(巴法云) + OTA + 串口命令行。
 *
 * @par 业务胶水(组件只提供"配置/数据", 拿到数据后"做什么"全在本文件)
 * - 业务 1: WiFi 凭据变化 -> (重)连路由器
 * - 业务 2: 配网页设置变化 -> light_ctl 应用
 * - 业务 3: MQTT 命令 -> light_ctl; 状态 -> <topic>/up
 * - 业务 4: OTA 下载与升级
 */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
/* [LOW_POWER] 常插 USB 供电版本暂不启用电源管理; 恢复低功耗时取消下一行注释 */
/* #include "esp_pm.h" */
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

/* Kconfig bool 选项为 n 时 sdkconfig.h 不定义该宏(只在 y 时定义), 这里补 0 */
#ifndef CONFIG_NIGHT_LIGHT_SLEEP_EN
#define CONFIG_NIGHT_LIGHT_SLEEP_EN 0
#endif
#ifndef CONFIG_NIGHT_LIGHT_RADAR_EN
#define CONFIG_NIGHT_LIGHT_RADAR_EN 0
#endif
#ifndef CONFIG_NIGHT_LIGHT_PIR_EN
#define CONFIG_NIGHT_LIGHT_PIR_EN 0
#endif
#ifndef CONFIG_NIGHT_LIGHT_TMR_ON_EN
#define CONFIG_NIGHT_LIGHT_TMR_ON_EN 0
#endif
#ifndef CONFIG_NIGHT_LIGHT_TMR_OFF_EN
#define CONFIG_NIGHT_LIGHT_TMR_OFF_EN 0
#endif

#include "led_dual.h"
#include "sensor_lux.h"
#include "sensor_pir.h"
#include "light_ctl.h"
#include "sntp_time.h"
#include "captive_portal.h"
#include "mqtt_app.h"
#include "ota_update.h"
#include "sensor_radar.h" /* LD2420 雷达:引导/能量模式/自愈流程(可运行期开关) */
#include "debug_console.h" /* 串口命令行调试(移植自 ESP-IDF console 例程) */
#include "light_log.h"     /* 灯光日志(结构化 + NVS 持久化,供网页/命令行/AI 调试) */
#include "esp_timer.h"

static const char *TAG = "night_light";

/**
 * @brief 串口调试组件的事件日志钩子
 * @param out 输出缓冲
 * @param len 缓冲长度
 * @param ctx 未使用
 * @note 输出最近 12 条灯光日志, 格式兼容旧 log= 字段
 */
static void biz_event_log_hook(char *out, size_t len, void *ctx)
{
    (void)ctx;
    light_log_recent_str(out, len, 12);
}

/* ================= 雷达接线 =================
 * ld2420 驱动已做 on/hold 去抖; 这里只记日志,
 * 统一由 occupancy 任务做最终状态跳变判定与计时。 */
static bool s_radar_started = false;
static volatile bool s_occ_present = false;
static uint8_t s_sens_report_en = 1;   /**< 有人/无人状态上报开关(对标米家) */
static int8_t  s_range_pending = -1;   /**< 待下发的感应距离档位; -1=无需下发 */
static int16_t s_sens_pending = -1;    /**< 待下发的雷达灵敏度(0..100); -1=无需下发 */

/**
 * @brief 雷达 filtered presence 回调(仅打日志)
 * @param present 滤波后的存在状态
 * @param ctx     未使用
 * @note ld2420 驱动已做 on/hold 去抖; 真正的状态跳变由 biz_occupancy_task 统一判定
 */
void on_radar_presence(bool present, void *ctx)
{
    (void)ctx;
    ESP_LOGI(TAG, "[RADAR] filtered presence -> %d", (int)present);
}

/**
 * @brief 给 light_ctl 的"雷达 presence 级别源"
 * @return 占用状态机确认后的有人状态(雷达未启动时恒 false)
 */
static bool radar_present_fn(void)
{
    return s_occ_present;
}

static void biz_radar_op(sensor_radar_op_t op, uint8_t sec);
static void biz_presence_report(bool present);

/**
 * @brief 运行期开/关雷达
 * @param en true=启动, false=停止
 * @note 配网页"感应设置"保存时调用; 需要 TX/RX 引脚来自 Kconfig
 */
static void biz_radar_enable(bool en)
{
    if (en == s_radar_started)
        return;
    if (en)
    {
        sensor_radar_config_t rcfg = {
            .tx_pin = CONFIG_NIGHT_LIGHT_RADAR_TX_GPIO,
            .rx_pin = CONFIG_NIGHT_LIGHT_RADAR_RX_GPIO,
            .presence_pin = -1, /* 用串口存在, 不用 OT2 */
            .on_presence = on_radar_presence,
        };
        esp_err_t err = sensor_radar_init(&rcfg);
        if (err == ESP_OK)
        {
            s_radar_started = true;
            ESP_LOGI(TAG, "[RADAR] 已启动: UART0 TX=GPIO%d RX=GPIO%d, 等待模块出数据...",
                     rcfg.tx_pin, rcfg.rx_pin);
        }
        else
        {
            ESP_LOGE(TAG, "[RADAR] 启动失败: %s", esp_err_to_name(err));
        }
    }
    else
    {
        sensor_radar_deinit();
        s_radar_started = false;
        ESP_LOGI(TAG, "[RADAR] 已关闭");
    }
}

/**
 * @brief 配网页触发的雷达校准/撤销/恢复出厂
 * @param op  操作类型
 * @param sec 采集秒数(仅校准有效)
 * @note 只是投递请求, 实际由 sensor_radar 的任务串行执行
 */
static void biz_radar_op(sensor_radar_op_t op, uint8_t sec)
{
    esp_err_t err = sensor_radar_request(op, sec);
    if (err != ESP_OK)
        ESP_LOGW(TAG, "[RADAR] 操作 %u 未受理: %s", (unsigned)op, esp_err_to_name(err));
}

/**
 * @brief 下发感应距离档位到 LD2420 ROI; 雷达未就绪时记下, ready 后由 occupancy 任务补发
 */
static void biz_radar_apply_range(uint8_t range)
{
    s_range_pending = (range <= 2) ? (int8_t)range : 1;
    if (sensor_radar_ready())
    {
        if (sensor_radar_request(SENSOR_RADAR_OP_SET_RANGE, (uint8_t)s_range_pending) == ESP_OK)
            s_range_pending = -1;
    }
}

/**
 * @brief 下发雷达灵敏度到 LD2420 16 门阈值; 未就绪时记下, ready 后由 occupancy 任务补发
 */
static void biz_radar_apply_sens(uint8_t sens)
{
    if (sens > 100) sens = 100;
    s_sens_pending = (int16_t)sens;
    if (sensor_radar_ready())
    {
        if (sensor_radar_request(SENSOR_RADAR_OP_SET_SENS, sens) == ESP_OK)
            s_sens_pending = -1;
    }
}

/**
 * @brief PIR 边沿回调(仅打日志)
 * @note 只记日志, 由 occupancy 任务统一判定有人/无人
 */
static void on_pir_motion(void)
{
    ESP_LOGI(TAG, "[PIR] edge detected");
}

/* MQTT 每次(重)连上后由 occ_task 补发当前灯/占用状态, 避免服务器重启或
 * 长时间离线后 App 显示状态滞留(参考 ESPHome/Tasmota 上线状态上报)。
 * 不在 MQTT 任务里直接 publish, 避免与 mqtt_app_stop 争锁死锁 */
static volatile bool s_mqtt_resend_state = false;

static void biz_light_state_changed(bool on, uint8_t level); /* 前置声明(定义在下方 MQTT 段) */
static void biz_presence_report(bool present);

/**
 * @brief 灯状态变更回调(运行于灯控任务上下文)
 * @param on    当前是否点亮
 * @param level 当前亮度
 * @param ctx   未使用
 * @note 记录灯光日志(开/关事件) + 触发 MQTT 上报
 */
static void on_light_state(bool on, uint8_t level, void *ctx)
{
    (void)ctx;
    ESP_LOGI(TAG, "[STATE] light %s  level=%u", on ? "ON" : "off", level);
    sensor_radar_info_t ri;
    sensor_radar_info(&ri);
    uint8_t ll_src = light_log_src_from_str(light_ctl_last_trigger());
    uint8_t ll_amb = light_ctl_ambient_dark() ? LIGHT_LOG_AMB_DARK : LIGHT_LOG_AMB_BRIGHT;
    light_log_add(on ? LIGHT_LOG_ON : LIGHT_LOG_OFF, ll_src, ll_amb,
                  (uint16_t)ri.distance_cm, (uint16_t)light_ctl_ambient_ad(),
                  on ? level : 0, sensor_pir_active() ? 1 : 0);
    biz_light_state_changed(on, level);
}

/* ============ 业务 1: WiFi 凭据 -> 连路由器 ============ */

/**
 * @brief 用配网页保存的凭据连接路由器
 * @param cfg 设置快照(读 ssid/pass)
 * @note SSID 为空时保持 SoftAP-only; 密码为空按开放网络处理
 */
/* Wi-Fi STA 断线自动重连(参考 ESPHome wifi_component / tonyp7 esp32-wifi-manager):
 * 路由器重启/瞬断后不依赖人工重配或重启, 指数退避 5s..60s 重连;
 * 重连成功(SNTP/MQTT 依赖 STA IP)后重置退避。 */
#define WIFI_RECONNECT_BASE_MS 5000U
#define WIFI_RECONNECT_MAX_MS  60000U
static TimerHandle_t s_wifi_reconnect_timer = NULL;
static uint32_t s_wifi_reconnect_ms = WIFI_RECONNECT_BASE_MS;
/* STA 凭据轻量缓存: 重连定时器回调跑在 FreeRTOS 定时器任务(栈 2048B), 断线事件跑在
 * 系统事件任务(栈 2304B), 都不能像 httpd 任务那样放 768B 的 cp_settings_t 局部快照;
 * 这里只缓存"是否已配置 STA"和 SSID(日志用), 由 biz_connect_router 维护 */
static bool s_sta_configured = false;
static char s_sta_ssid[33];

static void biz_wifi_reconnect_cb(TimerHandle_t t)
{
    (void)t;
    if (!s_sta_configured)
        return;
    ESP_LOGI(TAG, "[WIFI] 断线重连(退避 %u ms): %s", (unsigned)s_wifi_reconnect_ms, s_sta_ssid);
    /* IDF 的 esp_wifi_connect() 主动失败(如扫描未完成/AP 暂不可达)时不会发
     * WIFI_EVENT_STA_DISCONNECTED, 而本定时器是一次性的 -> 若不自己重新武装,
     * 设备会永久停在离线态。参考 ESPHome wifi_component 的周期重试。 */
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK && err != ESP_ERR_WIFI_CONN)
    {
        ESP_LOGW(TAG, "[WIFI] esp_wifi_connect 失败(%s), 按退避重试", esp_err_to_name(err));
        xTimerChangePeriod(s_wifi_reconnect_timer, pdMS_TO_TICKS(s_wifi_reconnect_ms), 0);
    }
    s_wifi_reconnect_ms *= 2;
    if (s_wifi_reconnect_ms > WIFI_RECONNECT_MAX_MS)
        s_wifi_reconnect_ms = WIFI_RECONNECT_MAX_MS;
}

/** @brief STA 断开事件: 调度指数退避重连(不阻塞 Wi-Fi 事件任务) */
static void biz_on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    if (id != WIFI_EVENT_STA_DISCONNECTED || !s_wifi_reconnect_timer || !data)
        return;
    wifi_event_sta_disconnected_t *ev = (wifi_event_sta_disconnected_t *)data;
    /* 主动断开(用户改配置/切 AP)不自动重连, 避免与 biz_connect_router 打架 */
    if (ev->reason == WIFI_REASON_ASSOC_LEAVE || ev->reason == WIFI_REASON_STA_LEAVING)
        return;
    if (!s_sta_configured)
        return;
    /* xTimerChangePeriod 对休眠定时器会自动启动; 阻塞时间 0, 不在事件任务里等待 */
    xTimerChangePeriod(s_wifi_reconnect_timer, pdMS_TO_TICKS(s_wifi_reconnect_ms), 0);
    ESP_LOGW(TAG, "[WIFI] STA 断开(reason=%d), %u ms 后重连",
             (int)ev->reason, (unsigned)s_wifi_reconnect_ms);
}

static void biz_connect_router(const cp_settings_t *cfg)
{
    s_sta_configured = (cfg->ssid[0] != '\0');
    if (s_sta_configured)
        strlcpy(s_sta_ssid, cfg->ssid, sizeof(s_sta_ssid));
    if (cfg->ssid[0] == '\0')
    {
        ESP_LOGI(TAG, "[BIZ] 无保存的 WiFi, 保持 SoftAP-only");
        return;
    }
    /* 主动重配凭据: 取消待触发的断线重连并重置退避 */
    if (s_wifi_reconnect_timer)
        xTimerStop(s_wifi_reconnect_timer, 0);
    s_wifi_reconnect_ms = WIFI_RECONNECT_BASE_MS;
    wifi_config_t sta_cfg = {0};
    strlcpy((char *)sta_cfg.sta.ssid, cfg->ssid, sizeof(sta_cfg.sta.ssid));
    if (cfg->pass[0] == '\0')
        sta_cfg.sta.threshold.authmode = WIFI_AUTH_OPEN;
    else
    {
        strlcpy((char *)sta_cfg.sta.password, cfg->pass, sizeof(sta_cfg.sta.password));
        sta_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    }
    esp_wifi_disconnect();
    if (esp_wifi_set_config(WIFI_IF_STA, &sta_cfg) != ESP_OK)
    {
        ESP_LOGW(TAG, "[BIZ] 设置 STA 失败");
        return;
    }
    esp_wifi_connect();
    ESP_LOGI(TAG, "[BIZ] 正在连路由器 '%s'", cfg->ssid);
}

/* ============ 业务 2: 配网页设置 -> light_ctl ============ */

/**
 * @brief 把配网页设置转换成 light_ctl 设置并下发
 * @param s 配网页设置快照
 */
static void biz_apply_settings(const cp_settings_t *s)
{
    light_ctl_settings_t ls = {
        .bright = s->bright,
        .color_temp = s->color_temp,
        .ct_algo = s->ct_algo,
        .ad_th = s->light_th,
        .idle_s = s->idle_s,
        .fadeon = s->fadeon,
        .fadeoff = s->fadeoff,
        .fadetime = s->fadetime,
        .gamma_corr = s->gamma_corr,
        .sens_light_mode = s->sens_light_mode,
        .sens_on_act = s->sens_on_act,
        .sens_off_act = s->sens_off_act,
        .sens_quiet_en = s->sens_quiet_en,
        .sens_quiet_start = s->sens_quiet_start,
        .sens_quiet_end = s->sens_quiet_end,
        .sleep_en = s->sleep_en,
        .sleep_start = s->sleep_start,
        .sleep_end = s->sleep_end,
        .sleep_bright = s->sleep_bright,
        .sleep_ct = s->sleep_ct,
        .bio_en = s->bio_en,
        .bio_strength = s->bio_strength,
        .bio_cfg = {0},
        .scene_presets = {0},
        .scene_speed = s->scene_speed,
        .scene_dur = s->scene_dur,
        .timers = s->timers,
        .lat_x100 = s->lat_x100,
        .lon_x100 = s->lon_x100,
    };
    snprintf(ls.scene_presets, sizeof(ls.scene_presets), "%s",
             s->scene_presets[0] ? s->scene_presets : "100,70;20,50;70,0;20,20");
    snprintf(ls.bio_cfg, sizeof(ls.bio_cfg), "%s",
             s->bio_cfg[0] ? s->bio_cfg : "127;-1,0;-1,50;-1,80;-1,50;-1,40;-1,-1");
    s_sens_report_en = s->sens_report_en;
    light_ctl_update(&ls);
}

/**
 * @brief 出厂初始值(来自 Kconfig "夜灯参数")
 * @note 首次开机/NVS 无保存时生效; 之后用户在 AP 配网页保存的值(存 NVS)优先,
 *       Kconfig 值只在出厂态使用
 */
static const cp_settings_t s_cp_defaults = {
    .ssid = CONFIG_NIGHT_LIGHT_WIFI_SSID,
    .pass = CONFIG_NIGHT_LIGHT_WIFI_PASS,
    .onoff = 1,
    .bright = CONFIG_NIGHT_LIGHT_BRIGHT,
    .color_temp = CONFIG_NIGHT_LIGHT_COLOR_TEMP,
    .ct_algo = 0,
    .fadeon = CONFIG_NIGHT_LIGHT_FADEON,
    .fadeoff = CONFIG_NIGHT_LIGHT_FADEOFF,
    .fadetime = CONFIG_NIGHT_LIGHT_FADETIME,
    .gamma_corr = CONFIG_NIGHT_LIGHT_GAMMA,
    .radar_en = CONFIG_NIGHT_LIGHT_RADAR_EN,
    .pir_en = CONFIG_NIGHT_LIGHT_PIR_EN,
    .radar_sens = 50,
    .light_th = CONFIG_NIGHT_LIGHT_LIGHT_TH,
    .idle_s = CONFIG_NIGHT_LIGHT_IDLE_S,
    .sens_range = 1,
    .sens_light_mode = 1,
    .sens_on_act = 0,
    .sens_off_act = 0,
    .sens_report_en = 1,
    .sens_quiet_en = 0,
    .sens_quiet_start = 1320,
    .sens_quiet_end = 360,
    .sleep_en = CONFIG_NIGHT_LIGHT_SLEEP_EN,
    .sleep_start = CONFIG_NIGHT_LIGHT_SLEEP_START_MIN,
    .sleep_end = CONFIG_NIGHT_LIGHT_SLEEP_END_MIN,
    .sleep_bright = CONFIG_NIGHT_LIGHT_SLEEP_BRIGHT,
    .sleep_ct = CONFIG_NIGHT_LIGHT_SLEEP_CT,
    .bio_en = 0,
    .bio_strength = 60,
    .bio_cfg = "127;-1,0;-1,50;-1,80;-1,50;-1,40;-1,-1",
    /* 出厂默认两条(开/关), 由 cp_cfg_load 仅保留启用项(全关则定时列表为空) */
    .timers = {
        .count = 2,
        .items = {
            { .enable = CONFIG_NIGHT_LIGHT_TMR_ON_EN,
              .kind = CP_TIMER_POINT, .action = 1,
              .minute = CONFIG_NIGHT_LIGHT_TMR_ON_MIN, .days = 0x7F }, /* 定时开灯 每天 */
            { .enable = CONFIG_NIGHT_LIGHT_TMR_OFF_EN,
              .kind = CP_TIMER_POINT, .action = 0,
              .minute = CONFIG_NIGHT_LIGHT_TMR_OFF_MIN, .days = 0x7F }, /* 定时关灯 每天 */
        },
    },
    .cd_min = CONFIG_NIGHT_LIGHT_CD_MIN,
    .cd_action = CONFIG_NIGHT_LIGHT_CD_ACTION,
    .scene_presets = "100,70;20,50;70,0;20,20",
    .scene_speed = CONFIG_NIGHT_LIGHT_SCENE_SPEED,
    .scene_dur = CONFIG_NIGHT_LIGHT_SCENE_DUR,
    .cal_sec = 30,
    /* 巴法云缺省值打通到出厂态: NVS 无这两个键(未保存过巴法云页)时
     * 用 mqtt_app 组件的 Kconfig 默认值启动; 网页里清空保存 = 显式关闭 */
    .bemfa_id = CONFIG_MQTT_APP_CLIENT_ID,
    .bemfa_topic = CONFIG_MQTT_APP_SUB_TOPIC,
};

/**
 * @brief 占用状态机: 精确跳变时刻从 0 计数
 * @details 100ms 采样, 连续 2 次一致(200ms)才确认跳变; 跳变瞬间打时间戳。
 *          /api/state 只读取 s_occ_present 与 s_occ_change_us, 绝不在 HTTP 轮询里改状态,
 *          因此有人/无人时长只会在真实状态改变时从 0 开始, 不再跳变/累加错乱。
 */
#define OCC_TASK_TICK_MS      100
#define OCC_CONFIRM_TICKS     2
#define OCC_MOTION_REFRESH_TICKS 5 /* 有人期间每 500ms 续期一次 motion, 使关灯倒计时与"已无人秒数"对齐 */

static int64_t s_occ_change_us = 0;
static bool s_occ_candidate = false;
static uint8_t s_occ_cand_ticks = 0;
static uint8_t s_occ_refresh_ticks = 0;

/**
 * @brief 占用(有人/无人)状态机任务
 * @param arg 未使用
 * @note 融合"雷达 ready&&present"与"PIR 当前输出", 去抖 200ms 后确认跳变;
 *       跳变时写灯光日志并通知 light_ctl; 有人期间每 500ms 续期一次 motion,
 *       使关灯倒计时与"已无人秒数"对齐
 */
static void biz_occupancy_task(void *arg)
{
    (void)arg;
    sensor_radar_info_t ri;
    for (;;)
    {
        /* MQTT 每次(重)连上后补发当前灯/占用状态, 使服务器重启/长时间离线后
         * App 显示与设备真实状态一致(参考 ESPHome/Tasmota 上线状态上报) */
        if (s_mqtt_resend_state)
        {
            s_mqtt_resend_state = false;
            biz_light_state_changed(light_ctl_is_on(), light_ctl_get_level());
            biz_presence_report(s_occ_present);
            ESP_LOGI(TAG, "[MQTT] 上线状态已补发: light=%s presence=%s",
                     light_ctl_is_on() ? "on" : "off", s_occ_present ? "present" : "absent");
        }

        sensor_radar_info(&ri);
        /* 开机时雷达可能尚未 ready, 感应距离档位/灵敏度等 ready 后补发 */
        if (s_range_pending >= 0 && sensor_radar_ready())
        {
            if (sensor_radar_request(SENSOR_RADAR_OP_SET_RANGE, (uint8_t)s_range_pending) == ESP_OK)
                s_range_pending = -1;
        }
        if (s_sens_pending >= 0 && sensor_radar_ready())
        {
            if (sensor_radar_request(SENSOR_RADAR_OP_SET_SENS, (uint8_t)s_sens_pending) == ESP_OK)
                s_sens_pending = -1;
        }
        bool radar_hit = s_radar_started && ri.ready && ri.present;
        bool pir_hit = sensor_pir_active();
        bool raw = radar_hit || pir_hit;

        if (raw != s_occ_candidate)
        {
            s_occ_candidate = raw;
            s_occ_cand_ticks = 1;
        }
        else if (s_occ_cand_ticks < OCC_CONFIRM_TICKS)
        {
            s_occ_cand_ticks++;
        }

        if (s_occ_cand_ticks >= OCC_CONFIRM_TICKS && raw != s_occ_present)
        {
            s_occ_present = raw;
            s_occ_change_us = esp_timer_get_time(); /* 跳变瞬间: 另一侧的计时归零 */
            s_occ_refresh_ticks = 0;
            ESP_LOGI(TAG, "[OCC] -> %s (radar=%d pir=%d)",
                     raw ? "PRESENT" : "ABSENT", (int)radar_hit, (int)pir_hit);
            uint8_t ll_src = pir_hit ? LIGHT_LOG_SRC_PIR :
                             (radar_hit ? LIGHT_LOG_SRC_RADAR : LIGHT_LOG_SRC_UNKNOWN);
            uint8_t ll_amb = light_ctl_ambient_dark() ? LIGHT_LOG_AMB_DARK : LIGHT_LOG_AMB_BRIGHT;
            light_log_add(raw ? LIGHT_LOG_PRESENT : LIGHT_LOG_ABSENT, ll_src, ll_amb,
                          (uint16_t)ri.distance_cm, (uint16_t)light_ctl_ambient_ad(),
                          0, pir_hit ? 1 : 0);
            if (raw)
                light_ctl_motion();
            biz_presence_report(raw);
        }
        if (s_occ_present && ++s_occ_refresh_ticks >= OCC_MOTION_REFRESH_TICKS)
        {
            s_occ_refresh_ticks = 0;
            light_ctl_motion(); /* 静止存在时也保持 motion 新鲜, 避免无人起点偏移 */
        }
        light_log_poll(); /* 灯光日志延迟合并落盘: 标脏满 3s 才写 NVS, 平时快速返回 */
        vTaskDelay(pdMS_TO_TICKS(OCC_TASK_TICK_MS));
    }
}

/**
 * @brief 追加 uint16 十进制字符串(不调用 snprintf, 栈占用极小)
 * @param dst 目标缓冲(静态, 非任务栈)
 * @param pos 当前写入位置
 * @param cap 缓冲容量
 * @param v   待追加数值
 * @param comma 是否先写逗号
 * @return 新的写入位置
 */
static int biz_append_u16(char *dst, int pos, size_t cap, uint16_t v, bool comma)
{
    char tmp[5];
    int n = 0;
    do
    {
        tmp[n++] = (char)('0' + (v % 10));
        v = (uint16_t)(v / 10);
    } while (v > 0 && n < 5);
    if (comma && pos + 1 < (int)cap)
        dst[pos++] = ',';
    while (n > 0 && pos + 1 < (int)cap)
        dst[pos++] = tmp[--n];
    dst[pos] = '\0';
    return pos;
}

/**
 * @brief 配网页 /api/state 的附加实时状态
 * @param out      输出缓冲("key=value\n" 多行)
 * @param len      缓冲长度
 * @param ctx      未使用
 * @param want_log 是否输出 `log=`(最近 12 条灯光日志摘要); 网页默认轮询不带, 串口 state 带
 * @note AD 原始值 + 灯状态 + 感应实时读数 + 校准 + 对时/OTA/灯光日志;
 *       本回调跑在 httpd 任务(8KB 栈), 禁用 %f/%lf 浮点格式化,
 *       大缓冲全部 static 移出任务栈(曾因新增局部缓冲触发栈保护故障)
 */
static void biz_extra_state(char *out, size_t len, void *ctx, bool want_log)
{
    (void)ctx;
    static char ts[24];
    static char occ_ts[24];
    static char sunrise[24];
    static char sunset[24];
    static char ev_log[512];
    static char gates_str[128];
    static char base_str[128];
    strcpy(ts, "--");
    strcpy(occ_ts, "--");
    strcpy(sunrise, "--:--");
    strcpy(sunset, "--:--");
    ev_log[0] = '\0';
    int synced = 0;
    if (sntp_time_synced())
    {
        time_t now = sntp_time_now();
        struct tm tm;
        localtime_r(&now, &tm);
        strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm);
        int rm, sm;
        light_ctl_sun_events(now, &rm, &sm);
        snprintf(sunrise, sizeof(sunrise), "%02d:%02d", rm / 60, rm % 60);
        snprintf(sunset,  sizeof(sunset),  "%02d:%02d", sm / 60, sm % 60);
        synced = 1;
    }

    sensor_radar_info_t ri;
    sensor_radar_info(&ri);
    /* 16 门能量与环境学习底噪(静态缓冲 + 自写整数追加, 不消耗 httpd 任务栈) */
    int gp = 0, bp = 0;
    gates_str[0] = '\0';
    base_str[0] = '\0';
    for (int i = 0; i < SENSOR_RADAR_GATE_NUM; i++)
    {
        gp = biz_append_u16(gates_str, gp, sizeof(gates_str), ri.gate_energy[i], i > 0);
        bp = biz_append_u16(base_str, bp, sizeof(base_str), ri.gate_base[i], i > 0);
    }
    sensor_radar_cal_info_t ci;
    sensor_radar_cal_info(&ci);
    bool radar_hit = s_radar_started && ri.ready && ri.present;
    bool pir_hit = sensor_pir_active();
    bool any_presence = s_occ_present;

    int64_t now_us = esp_timer_get_time();
    int64_t since_us = now_us - s_occ_change_us;
    if (since_us < 0) since_us = 0;
    uint32_t since_s = (uint32_t)(since_us / 1000000);
    /* 有人/无人两个计数器互斥: 谁处于当前状态谁从跳变瞬间开始计秒, 另一侧恒为 0 */
    uint32_t absent_s = any_presence ? 0 : since_s;
    uint32_t present_s = any_presence ? since_s : 0;
    if (synced && s_occ_change_us > 0)
    {
        time_t occ_epoch = sntp_time_now() - (time_t)since_s;
        if (occ_epoch > 0)
        {
            struct tm otm;
            localtime_r(&occ_epoch, &otm);
            strftime(occ_ts, sizeof(occ_ts), "%Y-%m-%d %H:%M:%S", &otm);
        }
    }
    if (want_log)
        light_log_recent_str(ev_log, sizeof(ev_log), 12); /* 仅 ?log=1 / 串口 state 才格式化 */

    /* 联网诊断: Wi-Fi 信号强度与 MQTT 连接态(网页/串口 state 可见) */
    int8_t wifi_rssi = 0;
    wifi_ap_record_t ap_rec;
    if (esp_wifi_sta_get_ap_info(&ap_rec) == ESP_OK)
        wifi_rssi = ap_rec.rssi;
    esp_mqtt_client_handle_t mq_cli = mqtt_app_get_client();
    unsigned mqtt_conn = (mq_cli != NULL &&
                          esp_mqtt_client_get_state(mq_cli) == MQTT_CLIENT_STATE_CONNECTED) ? 1u : 0u;

    light_ctl_settings_t ls;
    light_ctl_get_settings(&ls);
    uint32_t motion_ago = light_ctl_secs_since_motion();
    /* 与 light_ctl 一致: 无人 + 非手动保持 + 距最近运动不足 idle_s 时才会到点自动关灯 */
    int32_t idle_left = (light_ctl_is_on() && !any_presence && !light_ctl_manual_hold() && ls.idle_s > motion_ago)
                        ? (int32_t)(ls.idle_s - motion_ago) : 0;
    const char *rstate = !s_radar_started ? "off" :
                         (!ri.ready ? "wait" :
                          (ri.state == 1 ? "move" : (ri.state == 2 ? "still" : "none")));
    const char *rraw = !s_radar_started ? "off" :
                       (!ri.ready ? "wait" :
                        (ri.raw_state == 1 ? "move" : (ri.raw_state == 2 ? "still" : "none")));
    /* 感应来源与"当前感应状态"同口径(均取 200ms 确认后的 s_occ_present),
     * 避免雷达瞬时帧与确认状态打架时显示"无人却来自毫米波雷达" */
    const char *psrc = !any_presence ? "none" :
                       (radar_hit ? (pir_hit ? "both" : "radar") :
                        (pir_hit ? "pir" : "none"));
    const char *cstate = "idle";
    switch (ci.state)
    {
    case SENSOR_RADAR_CAL_PREP:    cstate = "prep"; break;
    case SENSOR_RADAR_CAL_COLLECT: cstate = "collect"; break;
    case SENSOR_RADAR_CAL_APPLY:   cstate = "apply"; break;
    case SENSOR_RADAR_CAL_REVERT:  cstate = "revert"; break;
    case SENSOR_RADAR_CAL_FACTORY: cstate = "factory"; break;
    case SENSOR_RADAR_CAL_DONE:    cstate = "done"; break;
    case SENSOR_RADAR_CAL_FAIL:    cstate = "fail"; break;
    default: break;
    }

    /* 注意: 本回调跑在 httpd 任务(8KB 栈)里, 禁用 %f/%lf ——
     * picolibc 浮点格式化(dtoa_ryu)栈占用大, 曾打穿 httpd 栈导致栈保护故障 */
    snprintf(out, len,
             "ad_raw=%d\nlight=%s\nlight_src=%s\nmanual_hold=%u\npresence=%u\npresence_src=%s\nocc_time=%s\n"
             "radar=%s\nradar_state=%s\nradar_raw=%s\nradar_ratio=%u\n"
             "radar_dist=%u\nradar_energy=%u\nradar_gate=%u\n"
             "radar_gates=%s\nradar_base=%s\n"
             "pir=%s\nidle_now=%u\nidle_left=%d\npresence_s=%u\nidle_motion=%u\n"
             "cal_state=%s\ncal_left=%u\ncal_backup=%u\ncal_fail=%u\n"
             "time_synced=%d\ntime=%s\nsunrise=%s\nsunset=%s\ncd_remaining=%u\nscene=%u\n"
             "wifi_rssi=%d\nmqtt_connected=%u\n"
             "fw_version=%s\nota_state=%s\nota_pct=%d\nota_err=%s\n",
             light_ctl_ambient_ad(), light_ctl_is_on() ? "on" : "off",
             light_ctl_source_str(), (unsigned)(light_ctl_manual_hold() ? 1 : 0),
             (unsigned)(any_presence ? 1 : 0), psrc, occ_ts,
             sensor_radar_ready() ? "ready" : (s_radar_started ? "wait" : "off"),
             rstate, rraw, (unsigned)ri.presence_ratio,
             (unsigned)ri.distance_cm, (unsigned)ri.peak_energy,
             (unsigned)ri.peak_gate, gates_str, base_str,
             sensor_pir_is_enabled() ? "on" : "off",
             (unsigned)absent_s, (int)idle_left,
             (unsigned)present_s, (unsigned)motion_ago,
             cstate, (unsigned)ci.left_s, (unsigned)(ci.backup_valid ? 1 : 0),
             (unsigned)ci.fail_phase,
             synced, ts, sunrise, sunset,
             (unsigned)light_ctl_countdown_remaining(),
             (unsigned)light_ctl_scene_get(),
             (int)wifi_rssi, mqtt_conn,
             CONFIG_NIGHT_LIGHT_APP_VERSION, ota_update_state_str(),
             ota_update_percent(), ota_update_fail_reason());
    if (want_log) {
        size_t used = strlen(out);
        if (used < len)
            snprintf(out + used, len - used, "log=%s\n", ev_log);
    }
}

/**
 * @brief 串口 state 命令用的包装: 与旧输出一致, 始终附带 `log=`
 * @param out 输出缓冲
 * @param len 缓冲长度
 * @param ctx 透传上下文
 * @note debug_console 的 extra_state 钩子签名不带 want_log 标志, 但串口用户/AI 依赖
 *       state 里的最近日志摘要, 因此这里固定传 true
 */
static void biz_console_extra_state(char *out, size_t len, void *ctx)
{
    biz_extra_state(out, len, ctx, true);
}

/* ============ 业务 3: MQTT(巴法云)============ */
static char s_pub_topic[CP_MAX_BEMFA_TOPIC_LEN + 1] = {0};
static bool s_mqtt_started = false;

/** @brief MQTT 连接成功钩子(只置标志, 在 MQTT 客户端任务上下文执行) */
static void biz_on_mqtt_connected(void *ctx)
{
    (void)ctx;
    s_mqtt_resend_state = true;
}
/* [LOW_POWER] light sleep 锁: 仅 OTA 窗口持有(平时 PM 开着省电, 升级时禁 sleep 防睡-醒电流阶跃)
 * 当前 USB 常供电版本已禁用 PM, 故注释; 恢复低功耗时取消注释 */
/* static esp_pm_lock_handle_t s_ota_pm_lock = NULL; */

/**
 * @brief 把灯状态发布到巴法云
 * @param on    灯亮/灭
 * @param level 亮度
 * @note 主题 "<topic>/up", 载荷 "on#level" / "off#level"; 未配置 topic 时直接返回
 */
static void biz_light_state_changed(bool on, uint8_t level)
{
    char topic[CP_MAX_BEMFA_TOPIC_LEN + 8];
    char payload[32];
    if (s_pub_topic[0] == '\0')
        return; /* MQTT 未配置 */
    snprintf(topic, sizeof(topic), "%s/up", s_pub_topic);
    snprintf(payload, sizeof(payload), "%s#%u", on ? "on" : "off", level);
    mqtt_app_publish(topic, payload, strlen(payload));
}

/**
 * @brief 有人/无人状态上报(对标米家"有人无人状态上报"开关)
 * @note 关闭时仅本地联动不发布; 开启且已配置巴法云 topic 时发布 "<topic>/presence" = present/absent
 */
static void biz_presence_report(bool present)
{
    if (!s_sens_report_en || s_pub_topic[0] == '\0')
        return;
    char topic[CP_MAX_BEMFA_TOPIC_LEN + 16];
    snprintf(topic, sizeof(topic), "%s/presence", s_pub_topic);
    const char *payload = present ? "present" : "absent";
    mqtt_app_publish(topic, payload, strlen(payload));
}

/**
 * @brief MQTT 下行命令处理
 * @param topic    主题
 * @param topic_len 主题长度
 * @param data     载荷
 * @param data_len 载荷长度
 * @param ctx      未使用
 * @note 支持 on / off / auto(大小写不敏感); auto 已无模式区分, 仅告警
 */
static void on_mqtt_data(const char *topic, int topic_len, const char *data, int data_len, void *ctx)
{
    (void)ctx;
    (void)topic;
    (void)topic_len;
    if (data_len == 2 && strncasecmp(data, "on", 2) == 0)
        light_ctl_user_on_src("mqtt"); /* MQTT 开: 无人时保持亮, 有人->无人后按 idle_s 自动灭 */
    else if (data_len == 3 && strncasecmp(data, "off", 3) == 0)
        light_ctl_user_off_src("mqtt"); /* MQTT 关: 锁存到"无人" */
    else if (data_len == 4 && strncasecmp(data, "auto", 4) == 0)
        ESP_LOGW(TAG, "[MQTT] 'auto' 已无模式区分, 忽略");
    else
        ESP_LOGW(TAG, "[MQTT] 未知命令: %.*s", data_len, data);
}

/**
 * @brief 取有效 bemfa Client ID
 * @param s 设置快照
 * @return NVS 中有值则用它, 否则回落到 mqtt_app 组件的 Kconfig 默认值
 * @note "键存在但值为空"(用户在网页清空过)同样回落默认值,
 *       与本工程其他设置"清空 = 回出厂缺省"的语义一致
 */
static const char *biz_bemfa_id(const cp_settings_t *s)
{
    return (s->bemfa_id[0]) ? s->bemfa_id : CONFIG_MQTT_APP_CLIENT_ID;
}

/**
 * @brief 取有效 bemfa Topic
 * @param s 设置快照
 * @return NVS 中有值则用它, 否则回落到 mqtt_app 组件的 Kconfig 默认值
 */
static const char *biz_bemfa_topic(const cp_settings_t *s)
{
    return (s->bemfa_topic[0]) ? s->bemfa_topic : CONFIG_MQTT_APP_SUB_TOPIC;
}

/**
 * @brief 按当前设置启动 MQTT 客户端
 * @param s 设置快照
 * @note 启动失败只告警, 不影响灯控/日志; 成功时把发布主题缓存到 s_pub_topic
 */
static void biz_start_mqtt(const cp_settings_t *s)
{
    const char *id = biz_bemfa_id(s);
    const char *topic = biz_bemfa_topic(s);
    mqtt_app_config_t mq = {
        .client_id = (id[0]) ? id : NULL,
        .subscribe_topic = (topic[0]) ? topic : NULL,
        .on_data = on_mqtt_data,
        .on_connected = biz_on_mqtt_connected,
    };
    strlcpy(s_pub_topic, topic, sizeof(s_pub_topic));
    esp_err_t err = mqtt_app_start(&mq);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "[MQTT] 启动失败(不影响灯控/日志): %s", esp_err_to_name(err));
        s_mqtt_started = false;
        return;
    }
    ESP_LOGI(TAG, "[MQTT] 启动 id=%s topic=%s", id, topic);
}

/**
 * @brief 巴法云设置变化后重启 MQTT
 * @param s 新设置快照
 * @note 先停再按需启动: 凭据全为空 = 用户显式关闭;
 *       仅当 STA 已联网时才真正启动
 */
static void biz_restart_mqtt(const cp_settings_t *s)
{
    mqtt_app_stop();
    s_mqtt_started = false;
    if (biz_bemfa_id(s)[0] == '\0' && biz_bemfa_topic(s)[0] == '\0')
        return;
    if (captive_portal_is_sta_connected())
    {
        biz_start_mqtt(s);
    }
}

/* ============ 业务 4: OTA 升级(配网页 HTTP 地址)============ */


/**
 * @brief 启动 OTA 升级(进入升级窗口)
 * @param url 固件 .bin 的 HTTP 地址
 * @note 直接创建下载任务
 */
static void biz_ota_start(const char *url)
{
    if (url[0] == '\0')
    {
        ESP_LOGW(TAG, "[OTA] 固件地址为空, 忽略");
        return;
    }
    if (ota_update_busy())
    {
        ESP_LOGW(TAG, "[OTA] 已有升级任务在运行, 忽略重复触发");
        return;
    }
    if (!captive_portal_is_sta_connected())
        ESP_LOGW(TAG, "[OTA] 尚未连上路由器(OTA 需要网络), 本次升级大概率失败");
    esp_err_t e = ota_update_start(url);
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "[OTA] 启动失败: %s", esp_err_to_name(e));
    }
}

static const char *s_cmd_source = NULL; /* 一次性命令来源标记(见 app_main_set_cmd_source) */

/**
 * @brief 设置一次性命令来源标记
 * @param src 触发源("web"/"cli"); NULL = 下次按 "web" 处理
 * @note 命令行 on/off 也经 onoff+pwr_cmd 下发, 用此标记区分「网页触发」与「命令行触发」
 */
void app_main_set_cmd_source(const char *src)
{
    s_cmd_source = src;
}

/**
 * @brief 配网页数据变化回调(业务分发入口)
 * @param old 变化前快照
 * @param new 变化后快照
 * @param ctx 未使用
 * @note WiFi 凭据变化 -> 重连; 灯设置变化 -> 应用到 light_ctl;
 *       雷达/PIR 使能变化 -> 启停; 巴法云变化 -> 重启 MQTT;
 *       各 nonce(cd_start/scene_cmd/ota_cmd/cal_cmd...)变化 -> 触发对应动作
 */
static void on_data_changed(const cp_settings_t *old, const cp_settings_t *new, void *ctx)
{
    (void)ctx;
    if (strcmp(old->ssid, new->ssid) != 0 || strcmp(old->pass, new->pass) != 0)
        biz_connect_router(new);
    /* onoff 现在是"命令": onoff 值变化或 pwr_cmd nonce 递增时执行手动开/关,
     * 使主页按钮即使 onoff 锁存值恰好相同也能按真实灯态切换 */
    if (old->onoff != new->onoff || old->pwr_cmd != new->pwr_cmd)
    {
        const char *src = s_cmd_source ? s_cmd_source : "web";
        s_cmd_source = NULL;
        new->onoff ? light_ctl_user_on_src(src) : light_ctl_user_off_src(src);
    }
    if (        old->bright != new->bright ||
        old->color_temp != new->color_temp || old->ct_algo != new->ct_algo ||
        old->fadeon != new->fadeon ||
        old->fadeoff != new->fadeoff || old->fadetime != new->fadetime ||
        old->gamma_corr != new->gamma_corr ||
        old->light_th != new->light_th || old->idle_s != new->idle_s ||
        old->sens_light_mode != new->sens_light_mode ||
        old->sens_on_act != new->sens_on_act ||
        old->sens_off_act != new->sens_off_act ||
        old->sens_report_en != new->sens_report_en ||
        old->sens_quiet_en != new->sens_quiet_en ||
        old->sens_quiet_start != new->sens_quiet_start ||
        old->sens_quiet_end != new->sens_quiet_end ||
        old->bio_en != new->bio_en || old->bio_strength != new->bio_strength ||
        strcmp(old->bio_cfg, new->bio_cfg) != 0 ||
        old->sleep_en != new->sleep_en || old->sleep_start != new->sleep_start ||
        old->sleep_end != new->sleep_end || old->sleep_bright != new->sleep_bright ||
        old->sleep_ct != new->sleep_ct ||
        old->lat_x100 != new->lat_x100 || old->lon_x100 != new->lon_x100 ||
        old->scene_speed != new->scene_speed || old->scene_dur != new->scene_dur ||
        strcmp(old->scene_presets, new->scene_presets) != 0 ||
        memcmp(&old->timers, &new->timers, sizeof(new->timers)) != 0)
        biz_apply_settings(new);
    /* 定时设置变更: 写入灯光日志(开任务数<<8 | 关任务数, 总条数), 便于回溯谁在什么时候改过定时 */
    if (memcmp(&old->timers, &new->timers, sizeof(new->timers)) != 0)
    {
        uint8_t on_cnt = 0, off_cnt = 0;
        uint8_t total = new->timers.count;
        if (total > CP_MAX_TIMERS)
            total = CP_MAX_TIMERS;
        for (uint8_t i = 0; i < total; i++)
        {
            const cp_timer_item_t *it = &new->timers.items[i];
            if (!it->enable)
                continue;
            /* 开灯与情景动作(含唤醒/助眠)归为"开"，关灯与退出情景归为"关" */
            if (it->action == CP_ACT_ON ||
                (it->action >= CP_ACT_SCENE_BASE && it->action <= CP_ACT_SCENE_MAX))
                on_cnt++;
            else
                off_cnt++;
        }
        const char *lsrc = s_cmd_source ? s_cmd_source : "web";
        light_log_add(LIGHT_LOG_TIMER_SET, light_log_src_from_str(lsrc),
                      light_ctl_ambient_dark() ? LIGHT_LOG_AMB_DARK : LIGHT_LOG_AMB_BRIGHT,
                      0, (uint16_t)(((uint16_t)on_cnt << 8) | off_cnt), total, 0);
        ESP_LOGI(TAG, "[TIMER] 设置变更: 共%u条 开=%u 关=%u src=%s",
                 (unsigned)total, (unsigned)on_cnt, (unsigned)off_cnt, lsrc);
    }
    if (old->radar_en != new->radar_en)
        biz_radar_enable(new->radar_en != 0);
    if (old->sens_range != new->sens_range)
        biz_radar_apply_range(new->sens_range);
    if (old->radar_sens != new->radar_sens)
        biz_radar_apply_sens(new->radar_sens);
    if (old->pir_en != new->pir_en)
        sensor_pir_set_enabled(new->pir_en != 0);
    if (strcmp(old->bemfa_id, new->bemfa_id) != 0 ||
        strcmp(old->bemfa_topic, new->bemfa_topic) != 0)
        biz_restart_mqtt(new);
    /* 倒计时 nonce: 值变化 = 启动/取消(不需要对时) */
    if (old->cd_start != new->cd_start)
        light_ctl_countdown_start(new->cd_min, new->cd_action);
    else if (old->cd_stop != new->cd_stop)
        light_ctl_countdown_stop();
    /* 场景 nonce: 值变化 = 启动/退出场景(scene_id 随 cmd 一起提交) */
    if (old->scene_cmd != new->scene_cmd)
        light_ctl_scene_start(new->scene_id, new->scene_speed, new->scene_dur);
    /* OTA nonce: 值变化 = 用 ota_url 开始升级(不需要对时) */
    if (old->ota_cmd != new->ota_cmd)
        biz_ota_start(new->ota_url);
    /* 雷达校准/撤销/恢复出厂 nonce */
    if (old->cal_cmd != new->cal_cmd)
        biz_radar_op(SENSOR_RADAR_OP_CALIBRATE, new->cal_sec);
    if (old->rev_cmd != new->rev_cmd)
        biz_radar_op(SENSOR_RADAR_OP_REVERT, 0);
    if (old->fac_cmd != new->fac_cmd)
        biz_radar_op(SENSOR_RADAR_OP_FACTORY, 0);
}

/**
 * @brief 联网成功事件处理(启动 SNTP + MQTT)
 * @param arg  未使用
 * @param base 事件基
 * @param id   事件 id
 * @param data 事件数据
 * @note 只处理 IP_EVENT_STA_GOT_IP; MQTT 只启动一次(客户端自带自动重连)
 */
static void biz_on_ip_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)data;
    if (id != IP_EVENT_STA_GOT_IP)
        return;
    /* 连上路由器: 取消重连定时器并重置退避 */
    if (s_wifi_reconnect_timer)
        xTimerStop(s_wifi_reconnect_timer, 0);
    s_wifi_reconnect_ms = WIFI_RECONNECT_BASE_MS;
    sntp_time_start(); /* 拿到 IP: 启动 SNTP 对时(幂等, 重连再触发无害) */
    if (s_mqtt_started)
        return;
    /* 事件任务栈仅 2304B: 用 static 快照(仅本事件任务使用)避免 768B 局部变量,
     * 把栈留给随后 MQTT 客户端初始化 */
    static cp_settings_t s;
    captive_portal_get_settings(&s);
    if (biz_bemfa_id(&s)[0] == '\0' && biz_bemfa_topic(&s)[0] == '\0')
    {
        ESP_LOGW(TAG, "[MQTT] 未配置 Client ID / Topic(NVS 与 Kconfig 均为空), 不启动");
        return;
    }
    s_mqtt_started = true;
    biz_start_mqtt(&s);
}

/**
 * @brief 应用入口: 初始化外设/组件并按顺序组装业务接线
 *
 * 顺序要点:
 * 1. NVS -> 灯光日志 -> LED 驱动 -> 传感器 -> 灯控中枢(含回调注册)
 * 2. 独立任务(led/lux/occupancy)
 * 3. 配网页 + WiFi(先注册 IP 事件, 再启动 portal, 避免丢首个 IP 事件)
 * 4. 开机应用 NVS 里的设置(雷达/PIR 使能、WiFi 凭据)
 * 5. 串口命令行(可选)
 */
void app_main(void)
{
    ESP_LOGI(TAG, "[APP] night_light v%s 启动  Free heap: %" PRIu32,
             CONFIG_NIGHT_LIGHT_APP_VERSION, esp_get_free_heap_size());
    ESP_LOGI(TAG, "[APP] 参数: ad_th=%d  idle_s=%d  bright=%d%%  ct=%d  fadeon/off/time=%d/%d/%d(0.1s)  gamma=%d",
             CONFIG_NIGHT_LIGHT_LIGHT_TH, CONFIG_NIGHT_LIGHT_IDLE_S,
             CONFIG_NIGHT_LIGHT_BRIGHT, CONFIG_NIGHT_LIGHT_COLOR_TEMP,
             CONFIG_NIGHT_LIGHT_FADEON, CONFIG_NIGHT_LIGHT_FADEOFF,
             CONFIG_NIGHT_LIGHT_FADETIME, CONFIG_NIGHT_LIGHT_GAMMA);
    ESP_LOGI(TAG, "[APP] 分区: OTA 双分区; 定时出厂: on=%d %02d:%02d off=%d %02d:%02d "
                  "(最多 %d 条, 网页可增删改); 倒计时=%dmin/%d 情景速度=%d 时长=%dmin",
             CONFIG_NIGHT_LIGHT_TMR_ON_EN,
             CONFIG_NIGHT_LIGHT_TMR_ON_MIN / 60, CONFIG_NIGHT_LIGHT_TMR_ON_MIN % 60,
             CONFIG_NIGHT_LIGHT_TMR_OFF_EN,
             CONFIG_NIGHT_LIGHT_TMR_OFF_MIN / 60, CONFIG_NIGHT_LIGHT_TMR_OFF_MIN % 60,
             CP_MAX_TIMERS,
             CONFIG_NIGHT_LIGHT_CD_MIN, CONFIG_NIGHT_LIGHT_CD_ACTION,
             CONFIG_NIGHT_LIGHT_SCENE_SPEED, CONFIG_NIGHT_LIGHT_SCENE_DUR);
    ESP_LOGI(TAG, "[APP] 感应出厂默认: radar=%d(GPIO%d/%d) pir=%d(GPIO%d)",
             CONFIG_NIGHT_LIGHT_RADAR_EN, CONFIG_NIGHT_LIGHT_RADAR_TX_GPIO,
             CONFIG_NIGHT_LIGHT_RADAR_RX_GPIO,
             CONFIG_NIGHT_LIGHT_PIR_EN, CONFIG_NIGHT_LIGHT_PIR_GPIO);
    ESP_LOGI(TAG, "[APP] 睡眠: en=%d %02d:%02d-%02d:%02d bright=%d%% ct=%d%%  sntp=%s",
             CONFIG_NIGHT_LIGHT_SLEEP_EN,
             CONFIG_NIGHT_LIGHT_SLEEP_START_MIN / 60, CONFIG_NIGHT_LIGHT_SLEEP_START_MIN % 60,
             CONFIG_NIGHT_LIGHT_SLEEP_END_MIN / 60, CONFIG_NIGHT_LIGHT_SLEEP_END_MIN % 60,
             CONFIG_NIGHT_LIGHT_SLEEP_BRIGHT, CONFIG_NIGHT_LIGHT_SLEEP_CT,
             CONFIG_NIGHT_LIGHT_SNTP_SERVER);

    /* NVS */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    light_log_init();

    /* [LOW_POWER] 低功耗: 空闲降频 + light sleep
     * 当前硬件版本常插 USB 供电, 暂不启用; 恢复低功耗时取消整块注释并打开
     * sdkconfig.defaults 的 CONFIG_PM_ENABLE=y 与 led_dual.c 的 RC_FAST/KEEP_ALIVE。 */
    /* esp_pm_config_t pm = {
           .max_freq_mhz = 160,
           .min_freq_mhz = 80,
           .light_sleep_enable = true,
       };
       if (esp_pm_configure(&pm) == ESP_OK)
           ESP_LOGI(TAG, "[PM] 已配置: max=160 min=80 light_sleep=on");
       else
           ESP_LOGW(TAG, "[PM] 配置失败, 继续无 PM 运行"); */
    ESP_LOGI(TAG, "[PM] 常插 USB 供电版本: 电源管理/轻睡眠已禁用");

    /* LED 驱动(正白 G4 / 暖白 G5) */
    led_dual_init();

    /* 传感器 */
    sensor_lux_init();
    sensor_pir_init(CONFIG_NIGHT_LIGHT_PIR_GPIO, on_pir_motion);

    /* 决策中枢 + 状态回调 + 雷达 presence 源(雷达关时恒 false) */
    /* sensor_pir_init 后 PIR 为禁用, 由下面读取到的设置决定是否开启 */
    light_ctl_init();
    light_ctl_set_state_cb(on_light_state, NULL);
    light_ctl_set_presence_src(radar_present_fn);

    /* 独立任务 */
    xTaskCreate(led_dual_task, "led_task", 4096, NULL, 3, NULL);
    xTaskCreate(sensor_lux_task, "lux_task", 4096, NULL, 3, NULL);
    s_occ_change_us = esp_timer_get_time();
    xTaskCreate(biz_occupancy_task, "occ_task", 2560, NULL, 3, NULL);

    /* ============ 配网页 + WiFi(阶段 B)============ */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    /* 联网处理器要在 portal 启动 WiFi 前注册, 保证不丢首个 IP 事件 */
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               biz_on_ip_event, NULL));
    s_wifi_reconnect_timer = xTimerCreate("wifi_recon",
                                          pdMS_TO_TICKS(WIFI_RECONNECT_BASE_MS),
                                          pdFALSE, NULL, biz_wifi_reconnect_cb);
    ESP_ERROR_CHECK(s_wifi_reconnect_timer == NULL ? ESP_FAIL : ESP_OK);
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                               biz_on_wifi_event, NULL));

    cp_config_t cp = {
        .nvs_namespace = "night_light",
        .defaults = &s_cp_defaults, /* Kconfig 初始值(出厂态) */
        .on_data_changed = on_data_changed,
        .extra_state = biz_extra_state,
    };
    ESP_ERROR_CHECK(captive_portal_start(&cp));
    /* USB 常供电版本关闭 Wi-Fi Modem-sleep: 弱信号(-77dBm)下省电会导致
     * 信标/ACK 延迟到秒级, AP 配网页打开极慢甚至卡死 */
    esp_wifi_set_ps(WIFI_PS_NONE);

    /* SNTP 对时(netif 已在 portal 里创建; 拿到 IP 后由 IP 事件启动轮询) */
    sntp_time_init();

    /* 开机应用已保存设置: 独立使能雷达 / 热释电 PIR; 有 WiFi 凭据则连路由器 */
    cp_settings_t s;
    captive_portal_get_settings(&s);
    biz_apply_settings(&s);
    sensor_pir_set_enabled(s.pir_en != 0);
    biz_radar_enable(s.radar_en != 0);
    biz_radar_apply_range(s.sens_range);
    biz_radar_apply_sens(s.radar_sens);
    if (s.ssid[0] != '\0')
        biz_connect_router(&s);

    /* MQTT 不在开机时立即启动: 由 IP_EVENT_STA_GOT_IP 回调(biz_on_ip_event)在
     * 拿到 IP 后按需启动, 避免出厂默认 WiFi 连不上时每 5s 刷 DNS/连接错误日志 */

    ESP_LOGI(TAG, "[HEAP] 启动完成空闲堆: %u KB",
             (unsigned)(esp_get_free_heap_size() / 1024));

    /* 雷达引导/能量模式/断流自愈在 sensor_radar 组件的独立任务里跑,
     * 配网页"感应设置"可随时分别开关雷达与热释电 PIR。 */

    ESP_LOGI(TAG, "[APP] 就绪: 暗处+感应 -> 灯亮, 无人 %d 秒渐灭; SoftAP 配网页已开",
             CONFIG_NIGHT_LIGHT_IDLE_S);

#if CONFIG_DEBUG_CONSOLE_EN
    /* 串口命令行(官方 console 例程移植):与日志共用 USB Serial/JTAG,
     * 便于 AI 通过串口直接读状态/改参数/触发校准与 OTA */
    debug_console_hooks_t cli_hooks = {
        .extra_state = biz_console_extra_state,
        .event_log = biz_event_log_hook,
        .ctx = NULL,
    };
    ESP_ERROR_CHECK(debug_console_init(&cli_hooks));
#endif
}
