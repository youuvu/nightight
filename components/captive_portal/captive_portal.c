/**
 * @file captive_portal.c
 * @brief 配网组件实现: SoftAP + 配置页 HTTP 服务 + NVS 持久化 + DNS 劫持
 *
 * @par 职责边界
 * 仅包含 SoftAP 设置与配置页面的显示/数据读写;
 * 业务动作(连接路由器、开关灯等)全部交给应用层回调/接口,
 * 本文件内没有业务逻辑。
 *
 * @par 数据流
 * 网页 POST /api/state 或 CLI/业务调 captive_portal_set()
 *   -> cp_apply_field() 校验并写内存
 *   -> 值有变化时 cp_cfg_save() 落 NVS
 *   -> 锁外触发 on_data_changed(old, new), 由应用层执行真正动作
 *
 * @note 所有对 s.data 的读写都在 s.lock 保护下进行;
 *       回调 on_data_changed 一律在释放锁之后调用(回调里可以再读本组件)
 * @note httpd 是单 worker 顺序处理请求, 因此 handler 里的大缓冲全部用 static
 *       (httpd 任务栈约 8KB, 放栈上会直接栈溢出)
 */

#include <sys/param.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdbool.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_check.h"
#include "sdkconfig.h"

#include "nvs_flash.h"
#include "nvs.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "lwip/inet.h"

#include "esp_http_server.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "dns_server.h"
#include "captive_portal.h"
#include "light_log.h"

#define CP_TAG "captive_portal"

/* AP 参数缺省值来自组件 Kconfig(menuconfig 可改),运行时可用 cp_config_t 覆盖 */
#define CP_DEF_AP_SSID     CONFIG_CP_AP_SSID
#define CP_DEF_AP_PASSWORD CONFIG_CP_AP_PASSWORD
#define CP_DEF_AP_CHANNEL  CONFIG_CP_AP_CHANNEL
#define CP_DEF_AP_MAX_STA  CONFIG_CP_AP_MAX_STA

#define CP_AP_IFKEY "WIFI_AP_DEF"

/* 业务设置缺省值(未保存过配置时使用,与 nightlight 工程一致) */
#define CP_DEF_BRIGHT      50
#define CP_DEF_FADEON      10 /* 开灯渐变 1.0s(0.1s 单位) */
#define CP_DEF_FADEOFF     10 /* 关灯渐变 1.0s */
#define CP_DEF_FADETIME    10 /* 调光时长 1.0s */
#define CP_DEF_GAMMA       1  /* 伽马矫正(软件调光)默认开 */
#define CP_DEF_RADAR_EN    1  /* 毫米波雷达默认开 */
#define CP_DEF_PIR_EN      0  /* 热释电 PIR 默认关 */
#define CP_DEF_RADAR_SENS  50
#define CP_DEF_LIGHT_TH    800 /* 环境光阈值缺省: AD 原始值 800 (0..4095) */
#define CP_DEF_IDLE_S      30
/* 雷达感应逻辑缺省(对标米家: 中距离/昏暗判定/有人开灯/无人关灯/允许上报/免打扰关) */
#define CP_DEF_SENS_RANGE      1
#define CP_DEF_SENS_LIGHT_MODE 1
#define CP_DEF_SENS_ON_ACT     0
#define CP_DEF_SENS_OFF_ACT    0
#define CP_DEF_SENS_REPORT_EN  1
#define CP_DEF_SENS_QUIET_EN   0
#define CP_DEF_SENS_QUIET_START 1320 /* 22:00 */
#define CP_DEF_SENS_QUIET_END   360  /* 06:00 */
#define CP_DEF_COLOR_TEMP  50
#define CP_DEF_CT_ALGO     0  /* 默认线性混光(未标定灯具实际色温, 不预设修正曲线) */
/* 睡眠模式缺省: 关, 22:00..06:00, 1% 亮度, 50% 色温 */
#define CP_DEF_SLEEP_EN    0
#define CP_DEF_SLEEP_START 1320 /* 22:00 */
#define CP_DEF_SLEEP_END   360  /* 06:00 */
#define CP_DEF_SLEEP_BRIGHT 20
#define CP_DEF_SLEEP_CT    50
#define CP_DEF_CAL_SEC     30 /* 雷达底噪校准采集时长(秒) */
#define CP_DEF_SCENE_PRESETS "100,70;20,50;70,0;20,20" /* 日光/月光/温馨/影院 */
/* 生物节律 2.0 默认: 每天; 日出前/日出后/正午/日落前/日落后/00:00 六节点, -1=不调节 */
#define CP_DEF_BIO_CFG       "127;-1,0;-1,50;-1,80;-1,50;-1,40;-1,-1"
static bool cp_valid_scene_presets(const char *s);
static bool cp_valid_bio_cfg(const char *s);
/* 日出日落默认坐标: 北京 39.90°N 116.40°E (可用命令行 geo 或网页修改) */
#define CP_DEF_LAT_X100    3990
#define CP_DEF_LON_X100    11640

/* ---------------- 静态状态 ---------------- */

static struct {
    /* 设置数据(NVS 持久化) */
    char nvs_ns[16];
    cp_settings_t data;
    bool has_saved;

    /* 应用层提供的初始值(cp_config_t.defaults);NVS 无保存时使用 */
    cp_settings_t defaults;
    bool has_defaults;

    /* 业务钩子 */
    cp_data_changed_cb_t on_changed;
    cp_extra_state_cb_t extra_state;
    void *user_ctx;

    /* 服务句柄 */
    httpd_handle_t httpd;
    dns_server_handle_t dns;
    bool started;

    /* 显示状态:对默认 STA 网口的只读观察 */
    bool sta_connected;
    uint32_t sta_ip;

    SemaphoreHandle_t lock;
} s = {0};

/* ---------------- 定时列表紧凑字符串 ---------------- */
/* 新格式: "v2:en,kind,act,act_end,min,min2,days,sun_ref,sun_off,stage;..." (1 分钟粒度)
 * 旧格式: "en,act,min,days;..." (自动迁移为定点任务, 兼容旧网页/API/CLI) */

/**
 * @brief 把定时任务列表序列化成紧凑字符串(1 分钟粒度)
 * @param list    定时列表, 为 NULL 时直接返回
 * @param out     输出缓冲; 为 NULL 或 out_len==0 时直接返回
 * @param out_len 缓冲容量, 建议用 CP_TIMERS_STR_MAX
 * @note 写入前自行钳位: minute/minute2 上限 1439, days 只保留低 7 位(星期位),
 *       sun_ref 超过 CP_SUN_NIGHT 归零, sun_offset 限制在 ±120
 * @note 缓冲不足时在最后一个完整条目处截断并补 '\0', 不会写越界
 * @note 条数超过 CP_MAX_TIMERS 时只输出前 CP_MAX_TIMERS 条
 */
void cp_timers_to_str(const cp_timer_list_t *list, char *out, size_t out_len)
{
    if (!list || !out || out_len == 0)
        return;
    int n = snprintf(out, out_len, "v2:");
    if (n < 0 || (size_t)n >= out_len) {
        out[0] = '\0';
        return;
    }
    size_t pos = (size_t)n;
    uint8_t count = list->count > CP_MAX_TIMERS ? CP_MAX_TIMERS : list->count;
    for (uint8_t i = 0; i < count; i++) {
        const cp_timer_item_t *it = &list->items[i];
        int m = snprintf(out + pos, out_len - pos, "%s%u,%u,%u,%u,%u,%u,%u,%u,%d,%u",
                         i ? ";" : "",
                         it->enable ? 1u : 0u,
                         it->kind == CP_TIMER_RANGE ? 1u : 0u,
                         (unsigned)(it->action <= CP_ACT_MAX ? it->action : CP_ACT_OFF),
                         (unsigned)(it->act_end <= CP_ACT_MAX ? it->act_end : CP_ACT_OFF),
                         (unsigned)(it->minute > 1439 ? 1439 : it->minute),
                         (unsigned)(it->minute2 > 1439 ? 1439 : it->minute2),
                         (unsigned)(it->days & 0x7Fu),
                         (unsigned)(it->sun_ref > CP_SUN_NIGHT ? CP_SUN_NONE : it->sun_ref),
                         (int)(it->sun_offset < -120 ? -120 :
                               (it->sun_offset > 120 ? 120 : it->sun_offset)),
                         it->stage ? 1u : 0u);
        if (m <= 0 || (size_t)m >= out_len - pos)
            break;
        pos += (size_t)m;
    }
    out[pos] = '\0';
}

/**
 * @brief 从 *pp 起解析 fields 个逗号分隔的十进制整数
 * @param pp       输入输出指针: 入参为当前位置, 出参为最后一个字段之后(不含逗号)
 * @param fields   要解析的字段个数
 * @param signed_f 每个字段是否有符号; 为 NULL 时全部按无符号解析
 * @param v        输出数组, 至少 fields 项
 * @return true 解析成功; false 遇到非法字符或缺少逗号
 * @note 只负责切分与转换, 不校验取值区间(区间由 cp_timers_from_str 负责)
 */
static bool cp_parse_fields(const char **pp, int fields, const bool *signed_f, int *v)
{
    const char *p = *pp;
    for (int k = 0; k < fields; k++) {
        char *end = NULL;
        long x = signed_f && signed_f[k] ? strtol(p, &end, 10)
                                         : (long)strtoul(p, &end, 10);
        if (end == p || (k < fields - 1 && *end != ','))
            return false;
        v[k] = (int)x;
        p = end;
        if (k < fields - 1) p++;
    }
    *pp = p;
    return true;
}

/**
 * @brief 解析紧凑字符串为定时列表(同时兼容 v2 与 v1 两种格式)
 * @param str 输入字符串: 带 "v2:" 前缀按 10 字段解析, 否则按旧 4 字段解析并迁移为定点任务
 * @param out 输出列表, 函数入口即 memset 清零
 * @return true 合法(空串也算合法, 表示空列表); false 字段缺失或取值越界
 * @note 最多解析 CP_MAX_TIMERS 条, 超出的部分被静默丢弃(此时返回值仍可能是 true)
 * @note v2 的额外约束: 日出/日落锚点(rise/set)只能用于定点任务,
 *       白天/夜晚(DAY/NIGHT)只能用于时段任务, 不符合即判为非法
 * @note 容忍前端误传的前导/重复分隔符 ';'
 */
bool cp_timers_from_str(const char *str, cp_timer_list_t *out)
{
    if (!str || !out)
        return false;
    memset(out, 0, sizeof(*out));
    bool v2 = (strncmp(str, "v2:", 3) == 0);
    if (v2) str += 3;
    while (*str == ';') str++; /* 容忍前端误传前导分隔符 */
    if (*str == '\0')
        return true; /* 空列表合法 */
    const char *p = str;
    while (*p && out->count < CP_MAX_TIMERS) {
        cp_timer_item_t *it = &out->items[out->count];
        if (v2) {
            const bool sgn[10] = {false,false,false,false,false,false,false,false,true,false};
            int v[10];
            if (!cp_parse_fields(&p, 10, sgn, v) ||
                v[0] > 1 || v[1] > 1 || v[2] > CP_ACT_MAX || v[3] > CP_ACT_MAX ||
                v[4] < 0 || v[4] > 1439 || v[5] < 0 || v[5] > 1439 ||
                v[6] < 0 || v[6] > 127 || v[7] < 0 || v[7] > CP_SUN_NIGHT ||
                v[8] < -120 || v[8] > 120 || v[9] > 1)
                return false;
            /* 合法性: 日出/日落仅定点, 白天/夜晚仅时段 */
            if ((v[1] == CP_TIMER_POINT && v[7] >= CP_SUN_DAY) ||
                (v[1] == CP_TIMER_RANGE && v[7] == CP_SUN_RISE))
                return false;
            it->enable = (uint8_t)v[0];
            it->kind = (uint8_t)v[1];
            it->action = (uint8_t)v[2];
            it->act_end = (uint8_t)v[3];
            it->minute = (uint16_t)v[4];
            it->minute2 = (uint16_t)v[5];
            it->days = (uint8_t)v[6];
            it->sun_ref = (uint8_t)v[7];
            it->sun_offset = (int8_t)v[8];
            it->stage = (uint8_t)v[9];
        } else {
            const bool sgn[4] = {false,false,false,false};
            int v[4];
            if (!cp_parse_fields(&p, 4, sgn, v) ||
                v[0] > 1 || v[1] > 1 || v[2] < 0 || v[2] > 1439 || v[3] < 0 || v[3] > 127)
                return false;
            it->enable = (uint8_t)v[0];
            it->kind = CP_TIMER_POINT;
            it->action = (uint8_t)v[1];
            it->minute = (uint16_t)v[2];
            it->days = (uint8_t)v[3];
        }
        out->count++;
        if (*p == ';') {
            p++;
            while (*p == ';') p++;
        } else if (*p != '\0') {
            return false;
        }
    }
    return *p == '\0';
}

/* ---------------- NVS 持久化 ---------------- */

/**
 * @brief 用应用层 defaults(优先)或组件内 CP_DEF_* 宏填充 s.data
 * @note 只由 captive_portal_start() 在载入 NVS 之前调用一次
 * @note 走 defaults 分支时, 若经纬度全为 0 会回落成北京默认坐标;
 *       走宏分支时把 onoff 强制设为 1 —— 否则全新设备/缺配置时总开关默认关,
 *       AUTO 模式下永远不亮灯
 * @note 调用者需持有 s.lock(启动阶段尚无并发, 实际是单线程执行)
 */
static void cp_apply_defaults(void)
{
    if (s.has_defaults) {
        /* 应用层 Kconfig 初始值优先(见 cp_config_t.defaults) */
        s.data = s.defaults;
        if (s.data.lat_x100 == 0 && s.data.lon_x100 == 0) {
            s.data.lat_x100 = CP_DEF_LAT_X100;
            s.data.lon_x100 = CP_DEF_LON_X100;
        }
    } else {
        memset(&s.data, 0, sizeof(s.data));
        s.data.onoff = 1; /* 总开关默认开(与 light_ctl 一致); 否则全新/缺配置时 AUTO 永不亮 */
        s.data.bright = CP_DEF_BRIGHT;
        s.data.color_temp = CP_DEF_COLOR_TEMP;
        s.data.ct_algo = CP_DEF_CT_ALGO;
        s.data.fadeon = CP_DEF_FADEON;
        s.data.fadeoff = CP_DEF_FADEOFF;
        s.data.fadetime = CP_DEF_FADETIME;
        s.data.gamma_corr = CP_DEF_GAMMA;
        s.data.radar_en = CP_DEF_RADAR_EN;
        s.data.pir_en = CP_DEF_PIR_EN;
        s.data.radar_sens = CP_DEF_RADAR_SENS;
        s.data.light_th = CP_DEF_LIGHT_TH;
        s.data.idle_s = CP_DEF_IDLE_S;
        s.data.sens_range = CP_DEF_SENS_RANGE;
        s.data.sens_light_mode = CP_DEF_SENS_LIGHT_MODE;
        s.data.sens_on_act = CP_DEF_SENS_ON_ACT;
        s.data.sens_off_act = CP_DEF_SENS_OFF_ACT;
        s.data.sens_report_en = CP_DEF_SENS_REPORT_EN;
        s.data.sens_quiet_en = CP_DEF_SENS_QUIET_EN;
        s.data.sens_quiet_start = CP_DEF_SENS_QUIET_START;
        s.data.sens_quiet_end = CP_DEF_SENS_QUIET_END;
        s.data.sleep_en = CP_DEF_SLEEP_EN;
        s.data.sleep_start = CP_DEF_SLEEP_START;
        s.data.sleep_end = CP_DEF_SLEEP_END;
        s.data.sleep_bright = CP_DEF_SLEEP_BRIGHT;
        s.data.sleep_ct = CP_DEF_SLEEP_CT;
        s.data.bio_en = 0;
        s.data.bio_strength = 60;
        snprintf(s.data.bio_cfg, sizeof(s.data.bio_cfg), "%s", CP_DEF_BIO_CFG);
        snprintf(s.data.scene_presets, sizeof(s.data.scene_presets), "%s", CP_DEF_SCENE_PRESETS);
        s.data.scene_speed = 5; /* 动画速度: 中等 */
        s.data.scene_dur = 10;  /* 助眠/唤醒时长: 分钟 */
        s.data.cal_sec = CP_DEF_CAL_SEC;
        s.data.lat_x100 = CP_DEF_LAT_X100;
        s.data.lon_x100 = CP_DEF_LON_X100;
    }
}

/**
 * @brief 把旧版 light_th(lux) 换算成新版光敏 AD 原始值(0..4095)
 * @param lux 旧配置里的 lux 值(0..10000)
 * @return 对应的 AD 原始值; lux 超出表尾时返回 4095
 *
 * @note 背景: 旧版 NVS 的 "light_th" 存 lux(0..10000); 新版本改用 "light_ad_th"
 *       存 AD 原始值(0..4095)。仅在新键缺失时按旧 lux 标定表换算一次,
 *       避免老设备升级后沿用 lux 数值导致永不亮灯。
 * @note 换算表与旧 sensor_lux 的 LDR_TABLE 一致(raw -> lux), 5 个标定点之间线性插值。
 */
static uint16_t cp_lux_to_ad_raw(float lux)
{
    static const float lux_pts[5] = {0.0f, 378.0f, 1045.0f, 1700.0f, 10000.0f};
    static const float ad_pts[5]  = {740.0f, 800.0f, 936.0f, 1045.0f, 3500.0f};
    if (lux <= lux_pts[0])
        return (uint16_t)ad_pts[0];
    for (int i = 1; i < 5; ++i)
    {
        if (lux <= lux_pts[i])
        {
            float t = (lux - lux_pts[i - 1]) / (lux_pts[i] - lux_pts[i - 1]);
            return (uint16_t)(ad_pts[i - 1] + t * (ad_pts[i] - ad_pts[i - 1]) + 0.5f);
        }
    }
    return 4095;
}

/**
 * @brief 从 NVS 读取已保存的配置到 s.data(读不到的键保留缺省值)
 *
 * @note 不取 s.lock: 只由 captive_portal_start() 在启动阶段调用
 * @note 绝大多数字段是"键缺失时保留缺省值"语义, 不能无条件用 nvs_get_* 的失败结果覆盖;
 *       onoff 尤其如此(缺失时必须保持 1, 否则 AUTO 模式永不亮灯)
 * @note 兼容多代旧键, 每条迁移都在分支里注明:
 *       fade(秒 -> 0.1s, x10 且钳位 200)、light_th(lux -> AD)、
 *       tmr_list v1 blob、以及更早的 tmr_on_en/tmr_on_min/tmr_off_en/tmr_off_min 四键
 * @note 只要 nvs_open 成功就置 s.has_saved = true(后续保存用于区分是否已落盘)
 * @note 运行在启动上下文, 单次读取 + 一次 commit 之外无写操作, 不会阻塞 httpd
 */
static void cp_cfg_load(void)
{
    nvs_handle_t h;
    if (nvs_open(s.nvs_ns, NVS_READONLY, &h) != ESP_OK) {
        return; /* 尚无保存的配置,保持缺省值 */
    }
    size_t len = sizeof(s.data.ssid);
    nvs_get_str(h, "ssid", s.data.ssid, &len);
    len = sizeof(s.data.pass);
    nvs_get_str(h, "pass", s.data.pass, &len);
    uint8_t v8 = 0;
    uint16_t v16 = 0;
    uint32_t v32 = 0;
    /* onoff 键缺失时保持缺省(1), 不能强 0: 否则全新/旧残缺配置下总开关默认关, AUTO 永不亮 */
    v8 = s.data.onoff;
    if (nvs_get_u8(h, "onoff", &v8) == ESP_OK)
        s.data.onoff = v8;
    if (nvs_get_u8(h, "bright", &v8) == ESP_OK)
        s.data.bright = (v8 < 20) ? 20 : ((v8 > 100) ? 100 : v8); /* 旧配置低亮度迁移到 20% 下限 */
    if (nvs_get_u8(h, "color_temp", &v8) == ESP_OK)
        s.data.color_temp = v8;
    if (nvs_get_u8(h, "ct_algo", &v8) == ESP_OK && v8 <= 1)
        s.data.ct_algo = v8;
    /* 渐变参数: 新版 0.1s 单位(fadeon/fadeoff/fadetime);
     * 兼容旧版 "fade"(秒): 新键缺失时按 秒x10 迁移(钳位 200) */
    uint8_t legacy_fade = 0;
    bool have_legacy_fade = (nvs_get_u8(h, "fade", &legacy_fade) == ESP_OK);
    legacy_fade = (uint8_t)((legacy_fade * 10 > 200) ? 200 : legacy_fade * 10);
    if (nvs_get_u8(h, "fadeon", &v8) == ESP_OK)
        s.data.fadeon = (v8 > 200) ? 200 : v8;
    else if (have_legacy_fade)
        s.data.fadeon = legacy_fade;
    if (nvs_get_u8(h, "fadeoff", &v8) == ESP_OK)
        s.data.fadeoff = (v8 > 200) ? 200 : v8;
    else if (have_legacy_fade)
        s.data.fadeoff = legacy_fade;
    if (nvs_get_u8(h, "fadetime", &v8) == ESP_OK)
        s.data.fadetime = (v8 > 200) ? 200 : v8;
    else if (have_legacy_fade)
        s.data.fadetime = legacy_fade;
    if (nvs_get_u8(h, "gamma", &v8) == ESP_OK)
        s.data.gamma_corr = (v8 > 1) ? 1 : v8;
    /* 感应使能: 键缺失时保留缺省值(radar 默认开, PIR 默认关) */
    if (nvs_get_u8(h, "rad_en", &v8) == ESP_OK)
        s.data.radar_en = (v8 > 1) ? 1 : v8;
    if (nvs_get_u8(h, "pir_en", &v8) == ESP_OK)
        s.data.pir_en = (v8 > 1) ? 1 : v8;
    if (nvs_get_u8(h, "rad_sens", &v8) == ESP_OK)
        s.data.radar_sens = v8;
    /* 光强阈值: 新版 "light_ad_th" 直接存 AD 原始值(0..4095);
     * 老设备若只有旧 "light_th"(lux), 一次性换算成 AD 原始值;
     * 都没有时保留缺省值 CP_DEF_LIGHT_TH */
    {
        uint16_t th = 0;
        if (nvs_get_u16(h, "light_ad_th", &th) == ESP_OK) {
            s.data.light_th = (th > 4095) ? 4095 : th;
        } else {
            uint16_t lux = 0;
            esp_err_t r = nvs_get_u16(h, "light_th", &lux);
            if (r != ESP_OK) {
                uint8_t lux8 = 0;
                if (nvs_get_u8(h, "light_th", &lux8) == ESP_OK) {
                    lux = lux8;
                    r = ESP_OK;
                }
            }
            if (r == ESP_OK)
                s.data.light_th = cp_lux_to_ad_raw((float)lux);
        }
    }
    if (nvs_get_u16(h, "idle_s", &v16) == ESP_OK)
        s.data.idle_s = (v16 < 5) ? 5 : ((v16 > 1800) ? 1800 : v16);
    /* 雷达感应逻辑(键缺失时保留缺省值) */
    if (nvs_get_u8(h, "sns_rng", &v8) == ESP_OK && v8 <= 2)
        s.data.sens_range = v8;
    if (nvs_get_u8(h, "sns_lm", &v8) == ESP_OK && v8 <= 2)
        s.data.sens_light_mode = v8;
    if (nvs_get_u8(h, "sns_on", &v8) == ESP_OK && v8 <= 1)
        s.data.sens_on_act = v8;
    if (nvs_get_u8(h, "sns_off", &v8) == ESP_OK && v8 <= 1)
        s.data.sens_off_act = v8;
    if (nvs_get_u8(h, "sns_rpt", &v8) == ESP_OK && v8 <= 1)
        s.data.sens_report_en = v8;
    if (nvs_get_u8(h, "sns_qen", &v8) == ESP_OK && v8 <= 1)
        s.data.sens_quiet_en = v8;
    {
        uint16_t q;
        if (nvs_get_u16(h, "sns_qst", &q) == ESP_OK && q <= 1439)
            s.data.sens_quiet_start = q;
        if (nvs_get_u16(h, "sns_qed", &q) == ESP_OK && q <= 1439)
            s.data.sens_quiet_end = q;
    }
    /* 睡眠模式(键缺失时保留缺省值) */
    if (nvs_get_u8(h, "slp_en", &v8) == ESP_OK)
        s.data.sleep_en = (v8 > 1) ? 1 : v8;
    {
        uint16_t v16x;
        v16x = s.data.sleep_start;
        if (nvs_get_u16(h, "slp_st", &v16x) == ESP_OK && v16x <= 1439)
            s.data.sleep_start = v16x;
        v16x = s.data.sleep_end;
        if (nvs_get_u16(h, "slp_ed", &v16x) == ESP_OK && v16x <= 1439)
            s.data.sleep_end = v16x;
        if (nvs_get_u8(h, "slp_b", &v8) == ESP_OK)
            s.data.sleep_bright = (v8 < 20) ? 20 : ((v8 > 100) ? 100 : v8);
        if (nvs_get_u8(h, "slp_ct", &v8) == ESP_OK)
            s.data.sleep_ct = (v8 > 100) ? 100 : v8;
    }
    /* 生物节律 2.0(键缺失时保留缺省值) */
    if (nvs_get_u8(h, "bio_en", &v8) == ESP_OK)
        s.data.bio_en = (v8 > 1) ? 1 : v8;
    if (nvs_get_u8(h, "bio_str", &v8) == ESP_OK)
        s.data.bio_strength = (v8 > 100) ? 100 : v8;
    len = sizeof(s.data.bio_cfg);
    if (nvs_get_str(h, "bio_cfg", s.data.bio_cfg, &len) == ESP_OK &&
        !cp_valid_bio_cfg(s.data.bio_cfg))
        snprintf(s.data.bio_cfg, sizeof(s.data.bio_cfg), "%s", CP_DEF_BIO_CFG);
    len = sizeof(s.data.bemfa_id);
    nvs_get_str(h, "bemfa_id", s.data.bemfa_id, &len);
    len = sizeof(s.data.bemfa_topic);
    nvs_get_str(h, "bemfa_topic", s.data.bemfa_topic, &len);
    /* 定时任务列表 + 经纬度 + 倒计时(键缺失时保留缺省值) */
    {
        uint16_t v16x;
        int16_t v16s = 0;
        if (nvs_get_i16(h, "geo_lat", &v16s) == ESP_OK &&
            v16s >= -9000 && v16s <= 9000) s.data.lat_x100 = v16s;
        v16s = 0;
        if (nvs_get_i16(h, "geo_lon", &v16s) == ESP_OK &&
            v16s >= -18000 && v16s <= 18000) s.data.lon_x100 = v16s;
        /* v2 格式: 整份列表 blob 一次存取; 兼容 v1(4 字段 * 16 条)blob 迁移 */
        typedef struct { uint8_t enable, action; uint16_t minute; uint8_t days; } cp_timer_v1_t;
        typedef struct { uint8_t count; cp_timer_v1_t items[CP_MAX_TIMERS]; } cp_timer_list_v1_t;
        cp_timer_list_v1_t v1;
        size_t v1len = sizeof(v1);
        bool loaded = false;
        size_t blen = sizeof(s.data.timers);
        if (nvs_get_blob(h, "tmr_list", &s.data.timers, &blen) == ESP_OK &&
            blen == sizeof(s.data.timers) && s.data.timers.count <= CP_MAX_TIMERS) {
            loaded = true;
            /* 逐条校验, 越界值钳位 */
            for (int i = 0; i < s.data.timers.count; i++) {
                cp_timer_item_t *it = &s.data.timers.items[i];
                it->enable = (it->enable > 1) ? 1 : it->enable;
                it->kind = (it->kind > CP_TIMER_RANGE) ? CP_TIMER_POINT : it->kind;
                it->action = (it->action > CP_ACT_MAX) ? CP_ACT_OFF : it->action;
                it->act_end = (it->act_end > CP_ACT_MAX) ? CP_ACT_OFF : it->act_end;
                if (it->minute > 1439) it->minute = 1439;
                if (it->minute2 > 1439) it->minute2 = 1439;
                it->days &= 0x7F;
                if (it->sun_ref > CP_SUN_NIGHT) it->sun_ref = CP_SUN_NONE;
                if (it->sun_offset < -120) it->sun_offset = -120;
                if (it->sun_offset > 120) it->sun_offset = 120;
                it->stage = (it->stage > 1) ? 0 : it->stage;
            }
        } else if (nvs_get_blob(h, "tmr_list", &v1, &v1len) == ESP_OK &&
                   v1len == sizeof(v1) && v1.count <= CP_MAX_TIMERS) {
            /* v1 blob -> v2 定点任务迁移 */
            memset(&s.data.timers, 0, sizeof(s.data.timers));
            s.data.timers.count = v1.count;
            for (int i = 0; i < v1.count; i++) {
                cp_timer_item_t *it = &s.data.timers.items[i];
                it->enable = (v1.items[i].enable > 1) ? 1 : v1.items[i].enable;
                it->kind = CP_TIMER_POINT;
                it->action = (v1.items[i].action > 1) ? 1 : v1.items[i].action;
                it->minute = (v1.items[i].minute > 1439) ? 1439 : v1.items[i].minute;
                it->days = v1.items[i].days & 0x7F;
            }
            ESP_LOGI(CP_TAG, "migrated v1 tmr_list blob (%u items)", (unsigned)v1.count);
            loaded = true;
        }
        if (!loaded) {
            /* 旧版 4 键(tmr_on_en/min 与 tmr_off_en/min)一次性迁移, 或从 Kconfig 出厂项生成 */
            cp_timer_list_t list = {0};
            uint8_t oe = 0, fe = 0;
            uint16_t om = 1320, fm = 360;
            bool has_legacy = (nvs_get_u8(h, "tmr_on_en", &oe) == ESP_OK ||
                               nvs_get_u16(h, "tmr_on_min", &om) == ESP_OK ||
                               nvs_get_u8(h, "tmr_off_en", &fe) == ESP_OK ||
                               nvs_get_u16(h, "tmr_off_min", &fm) == ESP_OK);
            if (has_legacy) {
                if (oe > 1) oe = 1;
                if (fe > 1) fe = 1;
                if (om > 1439) om = 1439;
                if (fm > 1439) fm = 1439;
                list.items[list.count++] = (cp_timer_item_t){
                    .enable = oe, .kind = CP_TIMER_POINT, .action = 1, .minute = om, .days = 0x7F };
                list.items[list.count++] = (cp_timer_item_t){
                    .enable = fe, .kind = CP_TIMER_POINT, .action = 0, .minute = fm, .days = 0x7F };
            } else {
                /* s.data.timers.items[0..1] 来自 Kconfig 出厂默认 */
                for (int i = 0; i < 2 && i < s.data.timers.count; i++)
                    list.items[list.count++] = s.data.timers.items[i];
            }
            /* 只保留启用的条目: Kconfig 默认全关时定时列表为空(同米家初始态) */
            cp_timer_list_t enabled = {0};
            for (int i = 0; i < list.count; i++) {
                if (list.items[i].enable)
                    enabled.items[enabled.count++] = list.items[i];
            }
            s.data.timers = enabled;
        }
        v16x = s.data.cd_min;
        if (nvs_get_u16(h, "cd_min", &v16x) == ESP_OK && v16x >= 1 && v16x <= 1440)
            s.data.cd_min = v16x;
        v8 = s.data.cd_action;
        if (nvs_get_u8(h, "cd_act", &v8) == ESP_OK)
            s.data.cd_action = (v8 > 1) ? 1 : v8;
        nvs_get_u32(h, "cd_start", &v32);
        s.data.cd_start = v32;
        nvs_get_u32(h, "cd_stop", &v32);
        s.data.cd_stop = v32;
        /* 情景模式: 预设/速度/时长持久化; scene_id 不持久化(开机回常规) */
        len = sizeof(s.data.scene_presets);
        if (nvs_get_str(h, "sce_prs", s.data.scene_presets, &len) == ESP_OK &&
            !cp_valid_scene_presets(s.data.scene_presets))
            snprintf(s.data.scene_presets, sizeof(s.data.scene_presets), "%s", CP_DEF_SCENE_PRESETS);
        v8 = s.data.scene_speed;
        if (nvs_get_u8(h, "sce_sp", &v8) == ESP_OK && v8 >= 1 && v8 <= 10)
            s.data.scene_speed = v8;
        v8 = s.data.scene_dur;
        if (nvs_get_u8(h, "sce_dur", &v8) == ESP_OK && v8 >= 1 && v8 <= 180)
            s.data.scene_dur = v8;
        nvs_get_u32(h, "sce_cmd", &v32);
        s.data.scene_cmd = v32;
        /* OTA 升级: 地址持久化, 触发 nonce 持久化(重启后页面 nonce 对齐) */
        len = sizeof(s.data.ota_url);
        nvs_get_str(h, "ota_url", s.data.ota_url, &len);
        nvs_get_u32(h, "ota_cmd", &v32);
        s.data.ota_cmd = v32;
        /* 雷达校准: 采集时长持久化, 三个 nonce 持久化以对齐页面 */
        v8 = s.data.cal_sec;
        if (nvs_get_u8(h, "cal_sec", &v8) == ESP_OK && v8 >= 5 && v8 <= 120)
            s.data.cal_sec = v8;
        nvs_get_u32(h, "cal_cmd", &v32);
        s.data.cal_cmd = v32;
        nvs_get_u32(h, "rev_cmd", &v32);
        s.data.rev_cmd = v32;
        nvs_get_u32(h, "fac_cmd", &v32);
        s.data.fac_cmd = v32;
    }
    nvs_close(h);
    s.has_saved = true;
    ESP_LOGI(CP_TAG, "saved config loaded: ssid='%s' onoff=%u bright=%u radar_en=%u pir_en=%u",
             s.data.ssid, s.data.onoff, s.data.bright, s.data.radar_en, s.data.pir_en);
}

/**
 * @brief 把 s.data 全量写回 NVS 并 commit
 * @return ESP_OK 成功; 否则为 nvs_open / nvs_set_* / nvs_commit 的错误码
 * @note 调用者需持有 s.lock(与其他读写 s.data 的路径互斥)
 * @note 无事务语义: 各键用 if (err == ESP_OK) 串联短路, 中途失败时前面的键已经写入,
 *       结果是"部分字段落盘"; 此时 s.data 内存值也不会回滚
 * @note 字段较多, 单次调用会写 30+ 个键, 由调用方(网页保存/CLI 单键)决定触发频率
 */
static esp_err_t cp_cfg_save(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(s.nvs_ns, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_str(h, "ssid", s.data.ssid);
    if (err == ESP_OK) err = nvs_set_str(h, "pass", s.data.pass);
    if (err == ESP_OK) err = nvs_set_u8(h, "onoff", s.data.onoff);
    if (err == ESP_OK) err = nvs_set_u32(h, "pwr_cmd", s.data.pwr_cmd);
    if (err == ESP_OK) err = nvs_set_u8(h, "bright", s.data.bright);
    if (err == ESP_OK) err = nvs_set_u8(h, "color_temp", s.data.color_temp);
    if (err == ESP_OK) err = nvs_set_u8(h, "ct_algo", s.data.ct_algo);
    if (err == ESP_OK) err = nvs_set_u8(h, "fadeon", s.data.fadeon);
    if (err == ESP_OK) err = nvs_set_u8(h, "fadeoff", s.data.fadeoff);
    if (err == ESP_OK) err = nvs_set_u8(h, "fadetime", s.data.fadetime);
    if (err == ESP_OK) err = nvs_set_u8(h, "gamma", s.data.gamma_corr);
    if (err == ESP_OK) err = nvs_set_u8(h, "rad_en", s.data.radar_en);
    if (err == ESP_OK) err = nvs_set_u8(h, "pir_en", s.data.pir_en);
    if (err == ESP_OK) err = nvs_set_u8(h, "rad_sens", s.data.radar_sens);
    if (err == ESP_OK) err = nvs_set_u16(h, "light_ad_th", s.data.light_th);
    if (err == ESP_OK) err = nvs_set_u16(h, "idle_s", s.data.idle_s);
    if (err == ESP_OK) err = nvs_set_u8(h, "sns_rng", s.data.sens_range);
    if (err == ESP_OK) err = nvs_set_u8(h, "sns_lm", s.data.sens_light_mode);
    if (err == ESP_OK) err = nvs_set_u8(h, "sns_on", s.data.sens_on_act);
    if (err == ESP_OK) err = nvs_set_u8(h, "sns_off", s.data.sens_off_act);
    if (err == ESP_OK) err = nvs_set_u8(h, "sns_rpt", s.data.sens_report_en);
    if (err == ESP_OK) err = nvs_set_u8(h, "sns_qen", s.data.sens_quiet_en);
    if (err == ESP_OK) err = nvs_set_u16(h, "sns_qst", s.data.sens_quiet_start);
    if (err == ESP_OK) err = nvs_set_u16(h, "sns_qed", s.data.sens_quiet_end);
    if (err == ESP_OK) err = nvs_set_u8(h, "slp_en", s.data.sleep_en);
    if (err == ESP_OK) err = nvs_set_u16(h, "slp_st", s.data.sleep_start);
    if (err == ESP_OK) err = nvs_set_u16(h, "slp_ed", s.data.sleep_end);
    if (err == ESP_OK) err = nvs_set_u8(h, "slp_b", s.data.sleep_bright);
    if (err == ESP_OK) err = nvs_set_u8(h, "slp_ct", s.data.sleep_ct);
    if (err == ESP_OK) err = nvs_set_u8(h, "bio_en", s.data.bio_en);
    if (err == ESP_OK) err = nvs_set_u8(h, "bio_str", s.data.bio_strength);
    if (err == ESP_OK) err = nvs_set_str(h, "bio_cfg", s.data.bio_cfg);
    if (err == ESP_OK) err = nvs_set_str(h, "bemfa_id", s.data.bemfa_id);
    if (err == ESP_OK) err = nvs_set_str(h, "bemfa_topic", s.data.bemfa_topic);
    if (err == ESP_OK) err = nvs_set_blob(h, "tmr_list", &s.data.timers, sizeof(s.data.timers));
    if (err == ESP_OK) err = nvs_set_i16(h, "geo_lat", s.data.lat_x100);
    if (err == ESP_OK) err = nvs_set_i16(h, "geo_lon", s.data.lon_x100);
    if (err == ESP_OK) err = nvs_set_u16(h, "cd_min", s.data.cd_min);
    if (err == ESP_OK) err = nvs_set_u8(h, "cd_act", s.data.cd_action);
    if (err == ESP_OK) err = nvs_set_u32(h, "cd_start", s.data.cd_start);
    if (err == ESP_OK) err = nvs_set_u32(h, "cd_stop", s.data.cd_stop);
    if (err == ESP_OK) err = nvs_set_str(h, "sce_prs", s.data.scene_presets);
    if (err == ESP_OK) err = nvs_set_u8(h, "sce_sp", s.data.scene_speed);
    if (err == ESP_OK) err = nvs_set_u8(h, "sce_dur", s.data.scene_dur);
    if (err == ESP_OK) err = nvs_set_u32(h, "sce_cmd", s.data.scene_cmd);
    if (err == ESP_OK) err = nvs_set_str(h, "ota_url", s.data.ota_url);
    if (err == ESP_OK) err = nvs_set_u32(h, "ota_cmd", s.data.ota_cmd);
    if (err == ESP_OK) err = nvs_set_u8(h, "cal_sec", s.data.cal_sec);
    if (err == ESP_OK) err = nvs_set_u32(h, "cal_cmd", s.data.cal_cmd);
    if (err == ESP_OK) err = nvs_set_u32(h, "rev_cmd", s.data.rev_cmd);
    if (err == ESP_OK) err = nvs_set_u32(h, "fac_cmd", s.data.fac_cmd);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) {
        s.has_saved = true;
        ESP_LOGI(CP_TAG, "config saved to nvs ns='%s'", s.nvs_ns);
    } else {
        ESP_LOGE(CP_TAG, "nvs save failed: %s", esp_err_to_name(err));
    }
    return err;
}

/* ---------------- WiFi(AP+STA 模式,只建 AP,不连 STA) ---------------- */

/**
 * @brief WIFI_EVENT 统一回调: 记录配置页客户端上下线, 并同步 STA 连接标志
 * @param arg        未使用
 * @param event_base 事件基, 这里只关心 WIFI_EVENT
 * @param event_id   事件 ID: AP 客户端上线/下线, 或 STA 断开
 * @param event_data 事件数据, 按 event_id 转型
 * @note 运行在 WiFi 事件任务上下文; 回调里只做日志和标志位操作, 不要在这里做重活
 * @note STA 断开只清 s.sta_connected, 不做重连(重连策略属于应用层)
 * @note 这里写 s.sta_connected 时不取 s.lock(与读接口存在竞态, 但只是单字节标志)
 */
static void cp_wifi_event_handler(void *arg, esp_event_base_t event_base,
                                  int32_t event_id, void *event_data)
{
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *ev = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(CP_TAG, "config client " MACSTR " joined (AID=%d)", MAC2STR(ev->mac), ev->aid);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *ev = (wifi_event_ap_stadisconnected_t *)event_data;
        ESP_LOGI(CP_TAG, "config client " MACSTR " left (AID=%d, reason=%d)",
                 MAC2STR(ev->mac), ev->aid, ev->reason);
    } else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
        s.sta_connected = false;
        ESP_LOGI(CP_TAG, "STA disconnected from router");
    }
}

/**
 * @brief IP_EVENT 统一回调: 缓存 STA 拿到的 IP, 供只读接口/网页显示
 * @param arg        未使用
 * @param event_base 事件基, 这里只关心 IP_EVENT
 * @param event_id   IP_EVENT_STA_GOT_IP(拿到地址) 或 IP_EVENT_STA_LOST_IP(地址失效)
 * @param event_data 事件数据, GOT_IP 时按 ip_event_got_ip_t 解析
 * @note 与 cp_wifi_event_handler 一样在事件任务里直接写 s.sta_ip/s.sta_connected,
 *       不取 s.lock; 读侧(captive_portal_get_sta_ip)是加锁读, 两者间存在竞态窗口,
 *       但写的都是 32 位标量, 不会读到撕裂值
 * @note STA IP 只用于显示, 组件本身不依赖它发任何请求
 */
static void cp_ip_event_handler(void *arg, esp_event_base_t event_base,
                                int32_t event_id, void *event_data)
{
    if (event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)event_data;
        s.sta_ip = ev->ip_info.ip.addr;
        s.sta_connected = true;
        char ip[16];
        inet_ntoa_r(s.sta_ip, ip, sizeof(ip));
        ESP_LOGI(CP_TAG, "STA connected to router, IP: %s", ip);
    } else if (event_id == IP_EVENT_STA_LOST_IP) {
        s.sta_connected = false;
        s.sta_ip = 0;
    }
}

/**
 * @brief 初始化 WiFi 为 APSTA 模式并启动 SoftAP(只建 AP, 不负责连路由器)
 * @param cfg 组件配置; ap_ssid/ap_password 为空、ap_channel/ap_max_sta 为 0 时回落 Kconfig 缺省
 * @return ESP_OK 成功; 否则为 esp_wifi_init / set_mode / set_config / start 的错误码
 * @note 内部会创建默认 STA 与 AP 两个 netif, 所以应用层不必再自己创建
 * @note 密码为空串时用 WIFI_AUTH_OPEN, 否则固定 WIFI_AUTH_WPA2_PSK
 * @note 启动后用 esp_wifi_get_config 回读一次并打印实际参数, 方便用户照抄热点名/密码
 *       (回读必须用 get: 误用 set 会把刚设好的配置清掉)
 * @note 依赖 nvs_flash 已初始化, 且此时还没调用 esp_wifi_start 之外的联网动作
 */
static esp_err_t cp_wifi_init_ap(const cp_config_t *cfg)
{
    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&wcfg), CP_TAG, "wifi init failed");

    ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                   &cp_wifi_event_handler, NULL),
                        CP_TAG, "register wifi handler failed");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID,
                                                   &cp_ip_event_handler, NULL),
                        CP_TAG, "register ip handler failed");

    const char *ssid = (cfg->ap_ssid && cfg->ap_ssid[0]) ? cfg->ap_ssid : CP_DEF_AP_SSID;
    const char *pass = cfg->ap_password ? cfg->ap_password : CP_DEF_AP_PASSWORD;

    wifi_config_t ap_cfg = {0};
    strlcpy((char *)ap_cfg.ap.ssid, ssid, sizeof(ap_cfg.ap.ssid));
    ap_cfg.ap.ssid_len = strlen(ssid);
    ap_cfg.ap.channel = cfg->ap_channel ? cfg->ap_channel : CP_DEF_AP_CHANNEL;
    strlcpy((char *)ap_cfg.ap.password, pass, sizeof(ap_cfg.ap.password));
    ap_cfg.ap.max_connection = cfg->ap_max_sta ? cfg->ap_max_sta : CP_DEF_AP_MAX_STA;
    ap_cfg.ap.authmode = (pass[0] == '\0') ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;

    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_APSTA), CP_TAG, "set mode APSTA failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg), CP_TAG, "set AP config failed");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), CP_TAG, "wifi start failed");

    /* 打印 AP 实际参数,方便用户连接热点(get 才是读,误用 set 会把配置清零) */
    wifi_config_t cur = {0};
    if (esp_wifi_get_config(WIFI_IF_AP, &cur) == ESP_OK) {
        char ip_addr[16] = "?";
        esp_netif_ip_info_t ip_info;
        if (esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey(CP_AP_IFKEY), &ip_info) == ESP_OK) {
            inet_ntoa_r(ip_info.ip.addr, ip_addr, sizeof(ip_addr));
        }
        ESP_LOGI(CP_TAG, "softAP up: SSID:'%s' password:'%s' channel:%u IP:%s",
                 (const char *)cur.ap.ssid, (const char *)cur.ap.password, cur.ap.channel, ip_addr);
    }
    return ESP_OK;
}

#ifdef CONFIG_CP_ENABLE_DHCP_CAPTIVEPORTAL
/**
 * @brief 用 DHCP option 114 把配置页 URI 下发, 现代系统会直接弹页面
 * @note 只在 CONFIG_CP_ENABLE_DHCP_CAPTIVEPORTAL 打开时编译
 * @note 必须"先 dhcps_stop 再改 option 再 start", 运行中直接设会被拒绝
 * @note uri 缓冲是 malloc 的且全流程没有 free(只在启动时调用一次, 影响可忽略,
 *       但若将来重复调用会泄漏)
 */
static void cp_dhcp_set_captiveportal_url(void)
{
    esp_netif_ip_info_t ip_info;
    if (esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey(CP_AP_IFKEY), &ip_info) != ESP_OK) {
        return;
    }
    char ip_addr[16];
    inet_ntoa_r(ip_info.ip.addr, ip_addr, sizeof(ip_addr));

    char *uri = (char *)malloc(32 * sizeof(char));
    assert(uri && "failed to allocate captiveportal uri");
    strcpy(uri, "http://");
    strcat(uri, ip_addr);

    esp_netif_t *netif = esp_netif_get_handle_from_ifkey(CP_AP_IFKEY);
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_dhcps_stop(netif));
    ESP_ERROR_CHECK(esp_netif_dhcps_option(netif, ESP_NETIF_OP_SET,
                                           ESP_NETIF_CAPTIVEPORTAL_URI,
                                           uri, strlen(uri)));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_dhcps_start(netif));
    ESP_LOGI(CP_TAG, "DHCP option 114 -> %s", uri);
}
#endif /* CONFIG_CP_ENABLE_DHCP_CAPTIVEPORTAL */

/* ---------------- 字段写入(校验 + 暂存,不含持久化) ---------------- */

/**
 * @brief 校验并写入单个字段到 s.data, 用 *changed 标记值是否真的变化
 * @param key     设置项名称(与网页/CLI 的 key 完全一致, 如 "bright"、"tmr_list")
 * @param value   文本值; 数字字段统一走 strtol, 字符串字段直接用原文
 * @param changed 输出: 值变化置 true; 调用者据此决定是否落盘 + 触发回调
 * @return ESP_OK 成功; ESP_ERR_INVALID_ARG 越界或格式非法; ESP_ERR_NOT_FOUND 未知 key
 *
 * @note 调用者需持有 s.lock
 * @note 只改内存, 不写 NVS(落盘由 cp_cfg_save 负责)
 * @note 取值范围与 nightlight 工程保持一致
 * @note cd_start/cd_stop/scene_cmd/ota_cmd/cal_cmd/rev_cmd/fac_cmd 是 nonce 触发键:
 *       页面/CLI 每次按下都送一个递增数, 只要值变了就算一次动作;
 *       因此重复点同一个按钮不会因为"值没变"而失效
 * @note APPLY_U8/U16/I16 三个宏把"范围校验 + 判变化 + 赋值"合成一步,
 *       越界直接返回 ESP_ERR_INVALID_ARG(不做钳位, 钳位是 CLI/网页侧的事)
 */
/** @brief 校验 "b,ct;b,ct;b,ct;b,ct" 静态情景预设(亮度 20..100, 色温 0..100) */
static bool cp_valid_scene_presets(const char *s)
{
    if (!s || strlen(s) > CP_SCENE_PRESETS_MAX)
        return false;
    int idx = 0;
    const char *p = s;
    while (*p && idx < 4)
    {
        char *end;
        long b = strtol(p, &end, 10);
        if (end == p || *end != ',') return false;
        long ct = strtol(end + 1, &end, 10);
        if (*end != '\0' && *end != ';') return false;
        if (b < 20 || b > 100 || ct < 0 || ct > 100) return false;
        idx++;
        p = (*end == ';') ? end + 1 : end;
    }
    return (idx == 4 && *p == '\0');
}

/** @brief 校验生物节律 2.0 配置 "days;b,ct;...*6" (days 0..127, b/ct -1=不调节 或 0..100) */
static bool cp_valid_bio_cfg(const char *s)
{
    if (!s || strlen(s) > CP_BIO_CFG_MAX)
        return false;
    const char *p = s;
    char *end;
    long days = strtol(p, &end, 10);
    if (end == p || *end != ';' || days < 0 || days > 127)
        return false;
    p = end + 1;
    for (int idx = 0; idx < 6; idx++)
    {
        long b = strtol(p, &end, 10);
        if (end == p || *end != ',') return false;
        long ct = strtol(end + 1, &end, 10);
        if (*end != '\0' && *end != ';') return false;
        if ((b != -1 && (b < 0 || b > 100)) ||
            (ct != -1 && (ct < 0 || ct > 100))) return false;
        p = (*end == ';') ? end + 1 : end;
    }
    return (*p == '\0');
}

static esp_err_t cp_apply_field(const char *key, const char *value, bool *changed)
{
    const long n = strtol(value, NULL, 10);
#define APPLY_U8(field, lo, hi) do {                                   \
        if (n < (lo) || n > (hi)) return ESP_ERR_INVALID_ARG;          \
        if (s.data.field != (uint8_t)n) *changed = true;               \
        s.data.field = (uint8_t)n;                                     \
    } while (0)
#define APPLY_U16(field, lo, hi) do {                                  \
        if (n < (lo) || n > (hi)) return ESP_ERR_INVALID_ARG;          \
        if (s.data.field != (uint16_t)n) *changed = true;              \
        s.data.field = (uint16_t)n;                                    \
    } while (0)
#define APPLY_I16(field, lo, hi) do {                                  \
        if (n < (lo) || n > (hi)) return ESP_ERR_INVALID_ARG;          \
        if (s.data.field != (int16_t)n) *changed = true;               \
        s.data.field = (int16_t)n;                                     \
    } while (0)

    if (strcmp(key, "onoff") == 0) {
        APPLY_U8(onoff, 0, 1);
    } else if (strcmp(key, "pwr_cmd") == 0) {
        if (n < 0) return ESP_ERR_INVALID_ARG;
        if (s.data.pwr_cmd != (uint32_t)n) *changed = true;
        s.data.pwr_cmd = (uint32_t)n;
    } else if (strcmp(key, "bright") == 0) {
        APPLY_U8(bright, 20, 100);
    } else if (strcmp(key, "color_temp") == 0) {
        APPLY_U8(color_temp, 0, 100);
    } else if (strcmp(key, "ct_algo") == 0) {
        APPLY_U8(ct_algo, 0, 1);
    } else if (strcmp(key, "fadeon") == 0) {
        APPLY_U8(fadeon, 0, 200);
    } else if (strcmp(key, "fadeoff") == 0) {
        APPLY_U8(fadeoff, 0, 200);
    } else if (strcmp(key, "fadetime") == 0) {
        APPLY_U8(fadetime, 0, 200);
    } else if (strcmp(key, "gamma_corr") == 0) {
        APPLY_U8(gamma_corr, 0, 1);
    } else if (strcmp(key, "radar_en") == 0) {
        APPLY_U8(radar_en, 0, 1);
    } else if (strcmp(key, "pir_en") == 0) {
        APPLY_U8(pir_en, 0, 1);
    } else if (strcmp(key, "radar_sens") == 0) {
        APPLY_U8(radar_sens, 0, 100);
    } else if (strcmp(key, "light_th") == 0) {
        APPLY_U16(light_th, 0, 4095);
    } else if (strcmp(key, "idle_s") == 0) {
        APPLY_U16(idle_s, 5, 1800);
    } else if (strcmp(key, "sens_range") == 0) {
        APPLY_U8(sens_range, 0, 2);
    } else if (strcmp(key, "sens_light_mode") == 0) {
        APPLY_U8(sens_light_mode, 0, 2);
    } else if (strcmp(key, "sens_on_act") == 0) {
        APPLY_U8(sens_on_act, 0, 1);
    } else if (strcmp(key, "sens_off_act") == 0) {
        APPLY_U8(sens_off_act, 0, 1);
    } else if (strcmp(key, "sens_report_en") == 0) {
        APPLY_U8(sens_report_en, 0, 1);
    } else if (strcmp(key, "sens_quiet_en") == 0) {
        APPLY_U8(sens_quiet_en, 0, 1);
    } else if (strcmp(key, "sens_quiet_start") == 0) {
        APPLY_U16(sens_quiet_start, 0, 1439);
    } else if (strcmp(key, "sens_quiet_end") == 0) {
        APPLY_U16(sens_quiet_end, 0, 1439);
    } else if (strcmp(key, "sleep_en") == 0) {
        APPLY_U8(sleep_en, 0, 1);
    } else if (strcmp(key, "sleep_start") == 0) {
        APPLY_U16(sleep_start, 0, 1439);
    } else if (strcmp(key, "sleep_end") == 0) {
        APPLY_U16(sleep_end, 0, 1439);
    } else if (strcmp(key, "sleep_bright") == 0) {
        APPLY_U8(sleep_bright, 20, 100);
    } else if (strcmp(key, "sleep_ct") == 0) {
        APPLY_U8(sleep_ct, 0, 100);
    } else if (strcmp(key, "bio_en") == 0) {
        APPLY_U8(bio_en, 0, 1);
    } else if (strcmp(key, "bio_strength") == 0) {
        APPLY_U8(bio_strength, 0, 100);
    } else if (strcmp(key, "bio_cfg") == 0) {
        if (!cp_valid_bio_cfg(value)) return ESP_ERR_INVALID_ARG;
        if (strcmp(s.data.bio_cfg, value) != 0) *changed = true;
        snprintf(s.data.bio_cfg, sizeof(s.data.bio_cfg), "%s", value);
    } else if (strcmp(key, "ssid") == 0) {
        if (strlen(value) > CP_MAX_SSID_LEN) return ESP_ERR_INVALID_ARG;
        if (strncmp(value, s.data.ssid, CP_MAX_SSID_LEN + 1) != 0) *changed = true;
        strlcpy(s.data.ssid, value, sizeof(s.data.ssid));
    } else if (strcmp(key, "pass") == 0) {
        if (strlen(value) > CP_MAX_PASS_LEN) return ESP_ERR_INVALID_ARG;
        if (strncmp(value, s.data.pass, CP_MAX_PASS_LEN + 1) != 0) *changed = true;
        strlcpy(s.data.pass, value, sizeof(s.data.pass));
    } else if (strcmp(key, "bemfa_id") == 0) {
        if (strlen(value) > CP_MAX_BEMFA_ID_LEN) return ESP_ERR_INVALID_ARG;
        if (strncmp(value, s.data.bemfa_id, CP_MAX_BEMFA_ID_LEN + 1) != 0) *changed = true;
        strlcpy(s.data.bemfa_id, value, sizeof(s.data.bemfa_id));
    } else if (strcmp(key, "bemfa_topic") == 0) {
        if (strlen(value) > CP_MAX_BEMFA_TOPIC_LEN) return ESP_ERR_INVALID_ARG;
        if (strncmp(value, s.data.bemfa_topic, CP_MAX_BEMFA_TOPIC_LEN + 1) != 0) *changed = true;
        strlcpy(s.data.bemfa_topic, value, sizeof(s.data.bemfa_topic));
    } else if (strcmp(key, "tmr_list") == 0) {
        cp_timer_list_t tmp;
        if (!cp_timers_from_str(value, &tmp)) {
            ESP_LOGW(CP_TAG, "invalid tmr_list: '%s'", value);
            return ESP_ERR_INVALID_ARG;
        }
        if (memcmp(&s.data.timers, &tmp, sizeof(tmp)) != 0) {
            s.data.timers = tmp;
            *changed = true;
        }
    } else if (strcmp(key, "geo_lat") == 0) {
        APPLY_I16(lat_x100, -9000, 9000);
    } else if (strcmp(key, "geo_lon") == 0) {
        APPLY_I16(lon_x100, -18000, 18000);
    } else if (strcmp(key, "cd_min") == 0) {
        APPLY_U16(cd_min, 1, 1440);
    } else if (strcmp(key, "cd_action") == 0) {
        APPLY_U8(cd_action, 0, 1);
    } else if (strcmp(key, "cd_start") == 0 || strcmp(key, "cd_stop") == 0) {
        /* nonce 触发: 值变化 = 启动/取消倒计时(JS 用递增数, 每次按压必变) */
        if (n < 0) return ESP_ERR_INVALID_ARG;
        if (strcmp(key, "cd_start") == 0) {
            if (s.data.cd_start != (uint32_t)n) *changed = true;
            s.data.cd_start = (uint32_t)n;
        } else {
            if (s.data.cd_stop != (uint32_t)n) *changed = true;
            s.data.cd_stop = (uint32_t)n;
        }
    } else if (strcmp(key, "scene_presets") == 0) {
        if (!cp_valid_scene_presets(value)) return ESP_ERR_INVALID_ARG;
        if (strcmp(s.data.scene_presets, value) != 0) *changed = true;
        snprintf(s.data.scene_presets, sizeof(s.data.scene_presets), "%s", value);
    } else if (strcmp(key, "scene_speed") == 0) {
        APPLY_U8(scene_speed, 1, 10);
    } else if (strcmp(key, "scene_dur") == 0) {
        APPLY_U8(scene_dur, 1, 180);
    } else if (strcmp(key, "scene_id") == 0) {
        APPLY_U8(scene_id, 0, 8);
    } else if (strcmp(key, "scene_cmd") == 0) {
        /* nonce 触发: 值变化 = 启动/退出场景(JS 用递增数, 每次按压必变) */
        if (n < 0) return ESP_ERR_INVALID_ARG;
        if (s.data.scene_cmd != (uint32_t)n) *changed = true;
        s.data.scene_cmd = (uint32_t)n;
    } else if (strcmp(key, "ota_url") == 0) {
        if (strlen(value) > CP_MAX_OTA_URL_LEN) return ESP_ERR_INVALID_ARG;
        if (strncmp(value, s.data.ota_url, CP_MAX_OTA_URL_LEN + 1) != 0) *changed = true;
        strlcpy(s.data.ota_url, value, sizeof(s.data.ota_url));
    } else if (strcmp(key, "ota_cmd") == 0) {
        /* nonce 触发: 值变化 = 开始升级(JS 用递增数, 每次按压必变) */
        if (n < 0) return ESP_ERR_INVALID_ARG;
        if (s.data.ota_cmd != (uint32_t)n) *changed = true;
        s.data.ota_cmd = (uint32_t)n;
    } else if (strcmp(key, "cal_sec") == 0) {
        APPLY_U8(cal_sec, 5, 120);
    } else if (strcmp(key, "cal_cmd") == 0) {
        if (n < 0) return ESP_ERR_INVALID_ARG;
        if (s.data.cal_cmd != (uint32_t)n) *changed = true;
        s.data.cal_cmd = (uint32_t)n;
    } else if (strcmp(key, "rev_cmd") == 0) {
        if (n < 0) return ESP_ERR_INVALID_ARG;
        if (s.data.rev_cmd != (uint32_t)n) *changed = true;
        s.data.rev_cmd = (uint32_t)n;
    } else if (strcmp(key, "fac_cmd") == 0) {
        if (n < 0) return ESP_ERR_INVALID_ARG;
        if (s.data.fac_cmd != (uint32_t)n) *changed = true;
        s.data.fac_cmd = (uint32_t)n;
    } else {
        return ESP_ERR_NOT_FOUND;
    }
#undef APPLY_U8
#undef APPLY_U16
    return ESP_OK;
}

/* ---------------- URL 编解码(页面参数传递) ---------------- */

static const char HEX_DIGITS[] = "0123456789abcdef";

/**
 * @brief 把字符串做 URL 百分号编码(只保留 RFC3986 未保留字符)
 * @param src     源字符串
 * @param dst     输出缓冲
 * @param dst_len 输出缓冲容量; 空间不足时在最后一个完整编码处截断并补 '\0'
 * @note 只保留字母数字和 -_.~, 其余字节都按 %XX 展开(每字节最多变 3 字节),
 *       所以调用方缓冲要按 3 倍长度预留
 * @note /api/state 用它编码 ssid/pass/bemfa_id/bemfa_topic/ota_url 这五个字符串字段,
 *       避免中文 SSID 或含 & 和 = 的密码把 key=value 行解析坏
 */
static void cp_url_encode(const char *src, char *dst, size_t dst_len)
{
    size_t o = 0;
    for (size_t i = 0; src[i] != '\0' && o + 3 < dst_len; i++) {
        unsigned char c = (unsigned char)src[i];
        if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
            dst[o++] = (char)c;
        } else {
            dst[o++] = '%';
            dst[o++] = HEX_DIGITS[c >> 4];
            dst[o++] = HEX_DIGITS[c & 0xF];
        }
    }
    dst[o] = '\0';
}

/**
 * @brief 单个十六进制字符转数值
 * @param c 字符
 * @return 0..15; 非十六进制字符返回 -1
 */
static int cp_hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/**
 * @brief 就地做 URL 解码: %XX 还原成字节, '+' 还原成空格
 * @param s 以 '\0' 结尾的字符串; 解码结果写回 s(只会变短)
 * @note 只解码完整的 %XX, 不完整的序列(如行尾的 "%4")原样保留
 * @note '+' 一律当空格处理, 这是 application/x-www-form-urlencoded 的约定,
 *       所以密码里真实的 '+' 必须在提交前由前端编码成 %2B
 */
static void cp_url_decode(char *s)
{
    char *dst = s;
    for (char *p = s; *p; p++) {
        if (*p == '%' && cp_hexval(p[1]) >= 0 && cp_hexval(p[2]) >= 0) {
            *dst++ = (char)((cp_hexval(p[1]) << 4) | cp_hexval(p[2]));
            p += 2;
        } else if (*p == '+') {
            *dst++ = ' ';
        } else {
            *dst++ = *p;
        }
    }
    *dst = '\0';
}

/**
 * @brief 从 urlencoded 请求体中取出指定 key 的值并做百分号解码
 * @param body    urlencoded 请求体(形如 "bright=50&ssid=abc")
 * @param key     要查找的键名
 * @param out     输出缓冲, 值过长时截断(不会越界)
 * @param out_len 输出缓冲容量
 * @return true 找到并已写出; false 请求体里没有该 key(未提交的字段按"不动"处理)
 * @note 只认"位于 body 开头"或"紧跟 & 之后"的 key, 并且要求紧跟 '=', 
 *       避免 "ssid" 误匹配到 "bemfa_ssid" 这类子串
 * @note 值为空串(如 "ssid=&pass=x")也算找到, 表示用户主动清空
 */
static bool cp_body_get(const char *body, const char *key, char *out, size_t out_len)
{
    size_t klen = strlen(key);
    const char *p = body;
    while ((p = strstr(p, key)) != NULL) {
        if ((p == body || p[-1] == '&') && p[klen] == '=') {
            p += klen + 1;
            const char *end = strchr(p, '&');
            size_t vlen = end ? (size_t)(end - p) : strlen(p);
            if (vlen >= out_len) {
                vlen = out_len - 1;
            }
            memcpy(out, p, vlen);
            out[vlen] = '\0';
            cp_url_decode(out);
            return true;
        }
        p += klen;
    }
    return false;
}

/* ---------------- Web 配置服务(显示 + 设置数据) ---------------- */

extern const char root_start[] asm("_binary_root_html_start");
extern const char root_end[] asm("_binary_root_html_end");
extern const char root_gz_start[] asm("_binary_root_html_gz_start");
extern const char root_gz_end[] asm("_binary_root_html_gz_end");

/**
 * @brief 打印一次 HTTP 请求的 URI 与关键请求头, 便于手机侧白屏时从串口定位
 * @param req 请求句柄
 * @param tag 调用方标记, 直接拼进日志(如 "GET /"、"404"、"PORTAL")
 * @note 只取 Host 与 Accept-Encoding: 前者可确认手机访问的是哪个地址,
 *       后者可确认 gzip 分支是否命中
 */
static void cp_req_log(httpd_req_t *req, const char *tag)
{
    char host[64] = "", enc[48] = "";
    if (httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) != ESP_OK) host[0] = '\0';
    if (httpd_req_get_hdr_value_str(req, "Accept-Encoding", enc, sizeof(enc)) != ESP_OK) enc[0] = '\0';
    ESP_LOGI(CP_TAG, "HTTP %s uri=%s host=%s enc=%s", tag, req->uri, host, enc);
}

/**
 * @brief 处理 GET / — 返回配置主页
 * @param req 请求句柄
 * @return esp_err_t: httpd_resp_send 的返回值(发送失败时会出错)
 * @note 仅按 Accept-Encoding 是否含 "gzip" 在"预压缩 gz 文件"和"原文"之间二选一,
 *       不碰连接/超时等 httpd 传输层配置
 * @note 原文由 EMBED_TXTFILES 嵌入, 末尾会被工具补一个 '\0', 发送前必须 len--,
 *       否则手机会多收到一个 NUL 字节
 * @note 显式设置 Cache-Control: no-cache, 避免手机 WebView 缓存旧页面
 */
static esp_err_t cp_root_get_handler(httpd_req_t *req)
{
    cp_req_log(req, "GET /");
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");

    char accept[128] = "";
    bool use_gz = false;
    if (httpd_req_get_hdr_value_str(req, "Accept-Encoding", accept, sizeof(accept)) == ESP_OK) {
        use_gz = (strstr(accept, "gzip") != NULL);
    }

    const char *body;
    size_t len;
    if (use_gz) {
        httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
        body = root_gz_start;
        len = (size_t)(root_gz_end - root_gz_start);
    } else {
        body = root_start;
        len = (size_t)(root_end - root_start);
        /* EMBED_TXTFILES 会在文本末尾补一个 '\0', 发送时去掉 */
        if (len > 0 && body[len - 1] == '\0') len--;
    }
    esp_err_t err = httpd_resp_send(req, body, len);
    ESP_LOGI(CP_TAG, "GET / %s %u bytes -> %s", use_gz ? "gzip" : "plain",
             (unsigned)len, esp_err_to_name(err));
    return err;
}

/**
 * @brief 处理 404 — 统一 303 重定向到配置页
 * @param req 请求句柄
 * @param err 错误码(注册时固定为 HTTPD_404_NOT_FOUND)
 * @return ESP_OK 恒成功
 * @note iOS 要求响应体非空才会把这次跳转识别为"劫持门户", 所以这里带了一句英文文案
 * @note 用 303 而不是 302: 保证客户端改用 GET 重新请求配置页
 */
static esp_err_t cp_404_handler(httpd_req_t *req, httpd_err_code_t err)
{
    cp_req_log(req, "404");
    httpd_resp_set_status(req, "303 See Other");
    httpd_resp_set_hdr(req, "Location", "/");
    /* iOS 要求响应体非空才会识别为劫持门户 */
    httpd_resp_send(req, "Redirect to the captive portal", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/**
 * @brief 各平台 captive portal 探测端点的公共重定向实现
 * @param req 请求句柄
 * @return ESP_OK 成功; ESP_FAIL 表示取不到 AP IP, 已回 500
 *
 * @note 各平台 captive portal 探测端点(iOS/Android/Windows/Firefox 等)。
 *       手机连上 AP 后会探测这些 URL; 回 302 重定向到绝对配置地址,
 *       系统才会认为这是一个合法的劫持门户并自动弹出页面。
 * @note Location 用绝对 URL(主机部分取 AP 当前 IP), 不依赖请求里的 Host 头
 * @note 附带一个毫秒级时间戳参数 "_=", 让每次跳转都是不同 URL, 规避客户端缓存
 * @note 响应体为空(0 字节), 与 404 处理器不同: 这里由状态码 + Location 表达意图
 */
static esp_err_t cp_portal_redirect(httpd_req_t *req)
{
    esp_netif_ip_info_t ip_info;
    if (esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey(CP_AP_IFKEY), &ip_info) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no AP IP");
        return ESP_FAIL;
    }
    char ip[16];
    inet_ntoa_r(ip_info.ip.addr, ip, sizeof(ip));

    char location[64];
    snprintf(location, sizeof(location), "http://%s/?_=%lld", ip,
             (long long)(esp_timer_get_time() / 1000));

    cp_req_log(req, "PORTAL");
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", location);
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

/** @brief 所有门户探测端点共用的 GET 处理器, 直接转给 cp_portal_redirect() */
static esp_err_t cp_portal_get_handler(httpd_req_t *req)
{
    return cp_portal_redirect(req);
}

static const httpd_uri_t cp_uri_portal[] = {
    {.uri = "/hotspot-detect.html", .method = HTTP_GET, .handler = cp_portal_get_handler},
    {.uri = "/generate_204*", .method = HTTP_GET, .handler = cp_portal_get_handler},
    {.uri = "/mobile/status.php", .method = HTTP_GET, .handler = cp_portal_get_handler},
    {.uri = "/check_network_status.txt", .method = HTTP_GET, .handler = cp_portal_get_handler},
    {.uri = "/ncsi.txt", .method = HTTP_GET, .handler = cp_portal_get_handler},
    {.uri = "/fwlink/", .method = HTTP_GET, .handler = cp_portal_get_handler},
    {.uri = "/connectivity-check.html", .method = HTTP_GET, .handler = cp_portal_get_handler},
    {.uri = "/success.txt", .method = HTTP_GET, .handler = cp_portal_get_handler},
    {.uri = "/portal.html", .method = HTTP_GET, .handler = cp_portal_get_handler},
    {.uri = "/library/test/success.html", .method = HTTP_GET, .handler = cp_portal_get_handler},
};

/**
 * @brief 处理 GET /api/state — 输出全部设置 + STA/AP 联网状态(urlencoded 键值行)
 * @param req 请求句柄
 * @return ESP_OK 恒成功(httpd_resp_send 的错误没有向上传递)
 *
 * @note 先在锁内拷一份 cp_settings_t 快照, 拼字符串在锁外进行, 缩短持锁时间
 * @note ssid/pass/bemfa_id/bemfa_topic/ota_url 都做了百分号编码(每字节最多 3 倍),
 *       所以编码缓冲按 3N+1 定尺
 * @note 所有缓冲都是 static: httpd 单 worker 顺序处理请求(无并发), 而这些缓冲合计
 *       约 1.1KB, 放栈上会和 buf 一起把 httpd 任务栈(约 8KB)打穿(栈保护故障)
 * @note 末尾追加 extra_state 回调的实时状态后必须重算 len, 否则追加内容会被截掉
 * @note 默认不输出 `log=`(网页轮询不读它, 却要格式化 12 条日志并多传 ~0.5KB);
 *       需要时加 query `?log=1`(排障/脚本), 串口 state 命令始终带
 */
static esp_err_t cp_state_get_handler(httpd_req_t *req)
{
    static char query[32]; /* static: 避开 httpd 任务栈; 只解析 log=1 一个键 */
    bool want_log = false;
    size_t qlen = httpd_req_get_url_query_len(req) + 1;
    if (qlen > 1 && qlen <= sizeof(query)) {
        if (httpd_req_get_url_query_str(req, query, qlen) == ESP_OK) {
            char v[4];
            if (httpd_query_key_value(query, "log", v, sizeof(v)) == ESP_OK && strcmp(v, "1") == 0)
                want_log = true;
        }
    }
    xSemaphoreTake(s.lock, portMAX_DELAY);
    cp_settings_t snap = s.data;
    bool sta_conn = s.sta_connected;
    uint32_t sta_ip = s.sta_ip;
    xSemaphoreGive(s.lock);

    /* static: httpd 是单 worker 任务顺序处理请求(无并发), 而这些缓冲合计 ~1.1KB,
     * 放栈上会和下面的 buf 一起把 httpd 任务栈(~8KB)打穿(栈保护故障) */
    static char enc_ssid[CP_MAX_SSID_LEN * 3 + 1];
    static char enc_pass[CP_MAX_PASS_LEN * 3 + 1];
    static char enc_bemfa_id[CP_MAX_BEMFA_ID_LEN * 3 + 1];
    static char enc_bemfa_topic[CP_MAX_BEMFA_TOPIC_LEN * 3 + 1];
    static char enc_ota_url[CP_MAX_OTA_URL_LEN * 3 + 1];
    static char enc_scene_presets[CP_SCENE_PRESETS_MAX * 3 + 1];
    static char enc_bio_cfg[CP_BIO_CFG_MAX * 3 + 1];
    cp_url_encode(snap.ssid, enc_ssid, sizeof(enc_ssid));
    cp_url_encode(snap.pass, enc_pass, sizeof(enc_pass));
    cp_url_encode(snap.bemfa_id, enc_bemfa_id, sizeof(enc_bemfa_id));
    cp_url_encode(snap.bemfa_topic, enc_bemfa_topic, sizeof(enc_bemfa_topic));
    cp_url_encode(snap.ota_url, enc_ota_url, sizeof(enc_ota_url));
    cp_url_encode(snap.scene_presets, enc_scene_presets, sizeof(enc_scene_presets));
    cp_url_encode(snap.bio_cfg, enc_bio_cfg, sizeof(enc_bio_cfg));

    char ip[16] = "0.0.0.0";
    if (sta_conn) {
        inet_ntoa_r(sta_ip, ip, sizeof(ip));
    }
    char ap_ip[16] = "0.0.0.0";
    esp_netif_ip_info_t ap_info;
    if (esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey(CP_AP_IFKEY), &ap_info) == ESP_OK) {
        inet_ntoa_r(ap_info.ip.addr, ap_ip, sizeof(ap_ip));
    }

    static char buf[4096]; /* static: 同上面的原因, 移出 httpd 任务栈; 含多条定时列表, 留足余量 */
    char tmr_str[CP_TIMERS_STR_MAX];
    cp_timers_to_str(&snap.timers, tmr_str, sizeof(tmr_str));
    int len = snprintf(buf, sizeof(buf),
                       "onoff=%u\npwr_cmd=%u\nbright=%u\ncolor_temp=%u\nct_algo=%u\n"
                       "fadeon=%u\nfadeoff=%u\nfadetime=%u\ngamma_corr=%u\n"
                       "radar_en=%u\npir_en=%u\nradar_sens=%u\nlight_th=%u\nidle_s=%u\n"
                       "sens_range=%u\nsens_light_mode=%u\nsens_on_act=%u\nsens_off_act=%u\n"
                       "sens_report_en=%u\nsens_quiet_en=%u\nsens_quiet_start=%u\nsens_quiet_end=%u\n"
                       "sleep_en=%u\nsleep_start=%u\nsleep_end=%u\nsleep_bright=%u\nsleep_ct=%u\n"
                       "bio_en=%u\nbio_strength=%u\nbio_cfg=%s\n"
                       "ssid=%s\npass=%s\n"
                       "bemfa_id=%s\nbemfa_topic=%s\n"
                       "tmr_list=%s\n"
                       "geo_lat=%d\ngeo_lon=%d\n"
                       "cd_min=%u\ncd_action=%u\ncd_start=%u\ncd_stop=%u\n"
                       "scene_presets=%s\nscene_speed=%u\nscene_dur=%u\nscene_cmd=%u\n"
                       "ota_url=%s\nota_cmd=%u\n"
                       "cal_sec=%u\ncal_cmd=%u\nrev_cmd=%u\nfac_cmd=%u\n"
                       "sta_connected=%d\nsta_ip=%s\n"
                       "ap_ip=%s\n",
                       snap.onoff, (unsigned)snap.pwr_cmd, snap.bright, snap.color_temp,
                       snap.ct_algo,
                       snap.fadeon, snap.fadeoff, snap.fadetime, snap.gamma_corr,
                       snap.radar_en, snap.pir_en, snap.radar_sens, snap.light_th, snap.idle_s,
                       snap.sens_range, snap.sens_light_mode, snap.sens_on_act, snap.sens_off_act,
                       snap.sens_report_en, snap.sens_quiet_en, snap.sens_quiet_start, snap.sens_quiet_end,
                       snap.sleep_en, snap.sleep_start, snap.sleep_end,
                       snap.sleep_bright, snap.sleep_ct,
                       snap.bio_en, snap.bio_strength, enc_bio_cfg,
                       enc_ssid, enc_pass,
                       enc_bemfa_id, enc_bemfa_topic,
                       tmr_str, (int)snap.lat_x100, (int)snap.lon_x100,
                       snap.cd_min, snap.cd_action, (unsigned)snap.cd_start, (unsigned)snap.cd_stop,
                       enc_scene_presets,
                       snap.scene_speed, snap.scene_dur, (unsigned)snap.scene_cmd,
                       enc_ota_url, (unsigned)snap.ota_cmd,
                       snap.cal_sec, (unsigned)snap.cal_cmd,
                       (unsigned)snap.rev_cmd, (unsigned)snap.fac_cmd,
                       sta_conn ? 1 : 0, ip, ap_ip);
    if (s.extra_state) {
        s.extra_state(buf + len, sizeof(buf) - len, s.user_ctx, want_log);
    }
    len = (int)strlen(buf); /* 重算长度:包含 extra_state 追加的实时状态行 */
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_send(req, buf, len);
    return ESP_OK;
}

/* 页面保存的字段清单(与 cp_apply_field 支持的 key 一致) */
static const char *const CP_STATE_KEYS[] = {
    "onoff", "pwr_cmd", "bright", "color_temp", "ct_algo",
    "fadeon", "fadeoff", "fadetime", "gamma_corr",
    "radar_en", "pir_en", "radar_sens", "light_th", "idle_s",
    "sens_range", "sens_light_mode", "sens_on_act", "sens_off_act",
    "sens_report_en", "sens_quiet_en", "sens_quiet_start", "sens_quiet_end",
    "sleep_en", "sleep_start", "sleep_end", "sleep_bright", "sleep_ct",
    "bio_en", "bio_strength", "bio_cfg",
    "ssid", "pass",
    "bemfa_id", "bemfa_topic",
    "tmr_list", "geo_lat", "geo_lon",
    "cd_min", "cd_action", "cd_start", "cd_stop",
    "scene_presets", "scene_speed", "scene_dur", "scene_id", "scene_cmd",
    "ota_url", "ota_cmd",
    "cal_sec", "cal_cmd", "rev_cmd", "fac_cmd",
};

/**
 * @brief 处理 POST /api/state — 保存配置页提交的数据
 * @param req 请求句柄; body 为 urlencoded, 可包含 CP_STATE_KEYS 的任意子集
 * @return ESP_OK 成功(回 "ok" 两字节); ESP_FAIL 表示已回 400/500
 *
 * @note 页面只需提交想改的字段: 未提交的 key 保持原值(逐键 cp_body_get, 取不到就跳过)
 * @note 有一个字段校验失败就整体判为无效(400), 但前面已写入内存的字段不会被回滚;
 *       同理 cp_cfg_save 失败时内存值也已更新, 只是没落盘
 * @note 有变化才写 NVS; 无变化时直接回 "ok", 不会白耗一次 flash 写入
 * @note on_data_changed 在释放锁之后调用, 回调里可以安全地再调读接口
 * @note body 缓冲 1024B 且是 static: 原因同 cp_state_get_handler(避开 httpd 任务栈)
 */
static esp_err_t cp_state_post_handler(httpd_req_t *req)
{
    static char body[1024]; /* static: 同上面的原因, 移出 httpd 任务栈 */
    const int nr = httpd_req_recv(req, body, sizeof(body) - 1);
    if (nr <= 0) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "recv failed");
        return ESP_FAIL;
    }
    body[nr] = '\0';

    xSemaphoreTake(s.lock, portMAX_DELAY);
    cp_settings_t old = s.data;
    bool changed = false;
    bool valid = true;
    for (size_t i = 0; i < sizeof(CP_STATE_KEYS) / sizeof(CP_STATE_KEYS[0]); i++) {
        /* 缓冲区按最大字段(ota_url, URL 编码后最长 3 倍)定尺; static: 同 body, 避开 httpd 任务栈 */
        static char v[CP_MAX_OTA_URL_LEN * 3 + 1];
        if (!cp_body_get(body, CP_STATE_KEYS[i], v, sizeof(v))) {
            continue; /* 未提交的字段不动 */
        }
        if (cp_apply_field(CP_STATE_KEYS[i], v, &changed) != ESP_OK) {
            valid = false;
            break;
        }
    }
    esp_err_t err = (changed && valid) ? cp_cfg_save() : ESP_OK;
    cp_settings_t snap = s.data;
    xSemaphoreGive(s.lock);

    if (!valid) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid field");
        return ESP_FAIL;
    }
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "save failed");
        return ESP_FAIL;
    }
    if (changed && s.on_changed) {
        s.on_changed(&old, &snap, s.user_ctx);
    }

    httpd_resp_set_type(req, "text/plain");
    httpd_resp_send(req, "ok", 2);
    return ESP_OK;
}

/**
 * @brief 处理 GET /api/log — 灯光日志(网页时间轴 / AI 调试用)
 * @param req 请求句柄, query 支持 date=YYYY-MM-DD、limit=N、format=csv|json
 * @return ESP_OK 恒成功
 * @note date 非法时退化为"全部日期"; format 只有恰好等于 "json" 才走 JSON,
 *       其余(含拼错的)一律按 csv 输出
 * @note limit 会被钳到 1..LIGHT_LOG_MAX
 * @note out 是 8KB static 缓冲: httpd 任务栈约 8KB, 这个尺寸放栈上必然溢出
 * @note csv 分支会先在输出头写一行 "date=<日期>", 再追加日志正文
 */
static esp_err_t cp_log_get_handler(httpd_req_t *req)
{
    static char out[8192]; /* static: httpd 任务栈 ~8KB, 大缓冲移出栈 */
    static char query[160];
    char date[16] = "";
    char fmt[8] = "csv";
    uint16_t limit = LIGHT_LOG_MAX;

    size_t qlen = httpd_req_get_url_query_len(req) + 1;
    if (qlen > 1) {
        if (qlen > sizeof(query)) qlen = sizeof(query);
        if (httpd_req_get_url_query_str(req, query, qlen) == ESP_OK) {
            char v[24];
            if (httpd_query_key_value(query, "date", v, sizeof(v)) == ESP_OK)
                strlcpy(date, v, sizeof(date));
            if (httpd_query_key_value(query, "format", v, sizeof(v)) == ESP_OK)
                strlcpy(fmt, v, sizeof(fmt));
            if (httpd_query_key_value(query, "limit", v, sizeof(v)) == ESP_OK) {
                long n = strtol(v, NULL, 10);
                if (n > 0) limit = (uint16_t)(n > LIGHT_LOG_MAX ? LIGHT_LOG_MAX : n);
            }
        }
    }
    if (date[0] && !light_log_day_range(date, NULL, NULL))
        date[0] = '\0'; /* 非法日期退化为全部 */

    bool as_json = (strcmp(fmt, "json") == 0);
    uint16_t n;
    if (as_json) {
        n = light_log_json(date[0] ? date : NULL, out, sizeof(out), limit);
    } else {
        int head = snprintf(out, sizeof(out), "date=%s\n", date[0] ? date : "all");
        if (head < 0 || (size_t)head >= sizeof(out)) head = 0;
        n = light_log_csv(date[0] ? date : NULL, out + head, sizeof(out) - (size_t)head, limit);
    }
    httpd_resp_set_type(req, as_json ? "application/json" : "text/plain");
    httpd_resp_send(req, out, HTTPD_RESP_USE_STRLEN);
    (void)n;
    return ESP_OK;
}

static const httpd_uri_t cp_uri_log_get = {.uri = "/api/log", .method = HTTP_GET, .handler = cp_log_get_handler};
static const httpd_uri_t cp_uri_root = {.uri = "/", .method = HTTP_GET, .handler = cp_root_get_handler};
static const httpd_uri_t cp_uri_state_get = {.uri = "/api/state", .method = HTTP_GET, .handler = cp_state_get_handler};
static const httpd_uri_t cp_uri_state_post = {.uri = "/api/state", .method = HTTP_POST, .handler = cp_state_post_handler};

/**
 * @brief 启动 httpd, 注册配置页/API/门户探测/404 全部路由
 * @return ESP_OK 成功; 否则为 httpd_start 的错误码
 * @note 先把 httpd_uri/httpd_txrx/httpd_parse 三个 TAG 的日志降到 ERROR,
 *       否则劫持门户收到的大量无效探测请求会把串口刷满
 * @note max_open_sockets=7 + lru_purge_enable 是与"历史上能正常打开配网页"的版本对齐的参数;
 *       keep_alive / recv_wait_timeout / send_wait_timeout / open_fn 全部保持默认,
 *       否则 gzip + 强制短连接 + TCP_NODELAY 的组合会让手机 WebView 白屏
 * @note 路由注册的返回值没有检查; 门户探测端点数组里的 handler 全部是同一个函数
 */
static esp_err_t cp_start_webserver(void)
{
    /* 劫持门户会收到大量无效探测请求,关掉 httpd 的告警刷屏 */
    esp_log_level_set("httpd_uri", ESP_LOG_ERROR);
    esp_log_level_set("httpd_txrx", ESP_LOG_ERROR);
    esp_log_level_set("httpd_parse", ESP_LOG_ERROR);

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    /* 与历史可正常打开配网页的版本保持一致: 仅设 max_open_sockets=7 与 LRU 回收,
     * keep_alive / recv_wait_timeout / send_wait_timeout / open_fn 全部用默认值,
     * 避免 gzip + 强制短连接 + TCP_NODELAY 组合导致手机 WebView 白屏 */
    config.max_open_sockets = 7;
    config.lru_purge_enable = true;

    esp_err_t err = httpd_start(&s.httpd, &config);
    if (err != ESP_OK) {
        return err;
    }
    httpd_register_uri_handler(s.httpd, &cp_uri_root);
    httpd_register_uri_handler(s.httpd, &cp_uri_state_get);
    httpd_register_uri_handler(s.httpd, &cp_uri_state_post);
    httpd_register_uri_handler(s.httpd, &cp_uri_log_get);
    for (size_t i = 0; i < sizeof(cp_uri_portal) / sizeof(cp_uri_portal[0]); i++) {
        httpd_register_uri_handler(s.httpd, &cp_uri_portal[i]);
    }
    httpd_register_err_handler(s.httpd, HTTPD_404_NOT_FOUND, cp_404_handler);
    ESP_LOGI(CP_TAG, "web server started on port %d", config.server_port);
    return ESP_OK;
}

/* ---------------- 对外 API ---------------- */

/**
 * @brief 启动整套配网服务: 建锁 -> 载入配置 -> 起 SoftAP -> 起 HTTP -> 起 DNS 劫持
 * @param cfg 组件配置, 不可为 NULL
 * @return ESP_OK 成功; ESP_ERR_INVALID_ARG cfg 为空;
 *         ESP_ERR_INVALID_STATE 已启动过; ESP_ERR_NO_MEM 建锁失败; 或 WiFi/httpd 的失败码
 *
 * @note 需已初始化 nvs_flash(WiFi 与配置读写都依赖它)
 * @note cfg 里的 ap_ssid/ap_password 只在初始化时读取, 不保存指针;
 *       cfg->defaults 会被整份拷贝进 s.defaults, 之后可以释放
 * @note 中途失败不回滚: 已创建的互斥锁、已启动的 SoftAP 都会留着,
 *       而 s.started 仍为 false, 再次调用会在旧锁之上再建一把锁
 * @note DNS 启动失败只告警不返回错误: 没有 DNS 劫持时, 直连 AP 的 IP 仍能打开配置页
 */
esp_err_t captive_portal_start(const cp_config_t *cfg)
{
    ESP_RETURN_ON_FALSE(cfg, ESP_ERR_INVALID_ARG, CP_TAG, "cfg is NULL");
    ESP_RETURN_ON_FALSE(!s.started, ESP_ERR_INVALID_STATE, CP_TAG, "already started");

    s.lock = xSemaphoreCreateMutex();
    if (s.lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    /* 记录配置,初始化缺省数据 */
    const char *ns = (cfg->nvs_namespace && cfg->nvs_namespace[0]) ? cfg->nvs_namespace : CP_NVS_NAMESPACE_DEFAULT;
    strlcpy(s.nvs_ns, ns, sizeof(s.nvs_ns));
    s.on_changed = cfg->on_data_changed;
    s.extra_state = cfg->extra_state;
    s.user_ctx = cfg->user_ctx;
    if (cfg->defaults) {
        s.defaults = *cfg->defaults;
        s.has_defaults = true;
    }
    cp_apply_defaults();
    s.has_saved = false;

    /* 读取已保存的配置 */
    cp_cfg_load();

    /* SoftAP(AP+STA 模式) */
    esp_err_t err = cp_wifi_init_ap(cfg);
    if (err != ESP_OK) {
        return err;
    }

#ifdef CONFIG_CP_ENABLE_DHCP_CAPTIVEPORTAL
    cp_dhcp_set_captiveportal_url();
#endif

    /* HTTP 配置服务 */
    err = cp_start_webserver();
    if (err != ESP_OK) {
        return err;
    }

    /* DNS 重定向:所有 A 查询都应答 AP 的 IP,保证任意网址都落到配置页 */
    dns_server_config_t dns_cfg = DNS_SERVER_CONFIG_SINGLE("*", CP_AP_IFKEY);
    s.dns = start_dns_server(&dns_cfg);
    if (s.dns == NULL) {
        ESP_LOGW(CP_TAG, "dns server not started (portal still works via HTTP)");
    }

    s.started = true;
    ESP_LOGI(CP_TAG, "captive portal started");
    return ESP_OK;
}

/**
 * @brief 停止配网服务: 关 httpd -> 停 DNS -> 停 WiFi -> 销毁锁
 * @note 幂等: 未启动时直接返回
 * @note 会调用 esp_wifi_stop(), 连 STA 连接一起停; 若应用层之后还要联网需自行 esp_wifi_start()
 * @note 不清理 NVS 里的配置, 重启后仍会载入
 */
void captive_portal_stop(void)
{
    if (!s.started) {
        return;
    }
    if (s.httpd) {
        httpd_stop(s.httpd);
        s.httpd = NULL;
    }
    if (s.dns) {
        stop_dns_server(s.dns);
        s.dns = NULL;
    }
    esp_wifi_stop();
    s.started = false;
    if (s.lock) {
        vSemaphoreDelete(s.lock);
        s.lock = NULL;
    }
    ESP_LOGI(CP_TAG, "captive portal stopped");
}

/**
 * @brief 取一份完整设置快照
 * @param out 输出结构体, 不可为 NULL
 * @return ESP_OK 成功; ESP_ERR_INVALID_ARG out 为 NULL
 * @note 内部持 s.lock 整份拷贝, 因此可以在任意任务调用, 拿到的是自洽的一份数据
 * @note 高频轮询请改用 on_data_changed 回调, 不要靠反复调用本函数
 */
esp_err_t captive_portal_get_settings(cp_settings_t *out)
{
    ESP_RETURN_ON_FALSE(out, ESP_ERR_INVALID_ARG, CP_TAG, "out is NULL");
    xSemaphoreTake(s.lock, portMAX_DELAY);
    *out = s.data;
    xSemaphoreGive(s.lock);
    return ESP_OK;
}

/**
 * @brief 按 key 设置单个配置项(网页 POST、CLI 与业务代码共用的唯一写入口)
 * @param key   设置项名称, 取值见 cp_apply_field
 * @param value 文本值(数字项也传字符串)
 * @return ESP_OK 成功; ESP_ERR_INVALID_ARG 参数为空或越界; ESP_ERR_NOT_FOUND 未知 key;
 *         ESP_ERR_INVALID_STATE 组件未启动; 或 NVS 写入失败的错误码
 *
 * @note 值真的变化才会写 NVS 并触发 on_data_changed; 值没变是一次"静默成功"
 *       (所以 nonce 类命令必须每次给不同的值才会生效)
 * @note on_changed 在锁外调用, 回调里可以安全地再调本组件的读接口
 * @note 必须在 captive_portal_start() 之后调用, 否则返回 ESP_ERR_INVALID_STATE
 * @note 写入是逐键的: 一次只改一个字段, 多个字段请分多次调用
 */
esp_err_t captive_portal_set(const char *key, const char *value)
{
    ESP_RETURN_ON_FALSE(key && value, ESP_ERR_INVALID_ARG, CP_TAG, "bad args");
    ESP_RETURN_ON_FALSE(s.started, ESP_ERR_INVALID_STATE, CP_TAG, "not started");

    xSemaphoreTake(s.lock, portMAX_DELAY);
    cp_settings_t old = s.data;
    bool changed = false;
    esp_err_t err = cp_apply_field(key, value, &changed);
    if (err == ESP_OK && changed) {
        err = cp_cfg_save();
    }
    cp_settings_t snap = s.data;
    xSemaphoreGive(s.lock);

    if (err != ESP_OK) {
        return err;
    }
    if (changed && s.on_changed) {
        s.on_changed(&old, &snap, s.user_ctx);
    }
    return ESP_OK;
}

/**
 * @brief 查询 STA 是否已连上路由器
 * @return true 已连接(收到过 GOT_IP 且之后未断开); false 未连接
 * @note 结果由 IP/WiFi 事件回调维护, 加锁读取一个字节标志
 */
bool captive_portal_is_sta_connected(void)
{
    xSemaphoreTake(s.lock, portMAX_DELAY);
    bool c = s.sta_connected;
    xSemaphoreGive(s.lock);
    return c;
}

/**
 * @brief 取 STA 当前 IP 的点分十进制字符串
 * @param buf 输出缓冲, 不可为 NULL
 * @param len 缓冲长度, 必须 >= INET_ADDRSTRLEN(16)
 * @return ESP_OK 成功; ESP_ERR_INVALID_ARG buf 为空或 len 不足
 * @note 未连接时输出 "0.0.0.0"
 * @note 只用于显示; 拿到地址不代表 STA 链路一直可用(断线事件会把它清 0)
 */
esp_err_t captive_portal_get_sta_ip(char *buf, size_t len)
{
    ESP_RETURN_ON_FALSE(buf && len >= INET_ADDRSTRLEN, ESP_ERR_INVALID_ARG, CP_TAG, "bad buf");
    xSemaphoreTake(s.lock, portMAX_DELAY);
    uint32_t ip = s.sta_ip;
    xSemaphoreGive(s.lock);
    inet_ntoa_r(ip, buf, len);
    return ESP_OK;
}
