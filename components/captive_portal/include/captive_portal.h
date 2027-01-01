/**
 * @file captive_portal.h
 * @brief 可移植的 ESP32 SoftAP + 劫持门户(AP 配网)组件
 *
 * @par 职责(只做"设置"与"显示/获取", 不含任何业务动作)
 * - 建立 SoftAP(AP+STA 模式), 手机连接后自动弹出配置页
 * - 页面可显示/设置以下数据:
 *   - WiFi 凭据: ssid / pass
 *   - 业务设置: onoff 开关灯、bright 亮度、color_temp 色温、
 *     fadeon/fadeoff/fadetime 渐变时长(0.1s 单位, 0..200)、
 *     gamma_corr 伽马矫正(软件调光)开关、
 *     radar_en 毫米波雷达(LD2420)、pir_en 热释电 PIR、
 *     radar_sens 雷达灵敏度、light_th 环境光 AD 原始值阈值(0..4095)、
 *     idle_s 无人延迟、
 *     sleep_en/sleep_start/sleep_end/sleep_bright/sleep_ct 睡眠模式
 *     (对时成功后, 时段内用睡眠亮度/色温)
 *   - 巴法云: bemfa_id Client ID(token)、bemfa_topic Topic
 *   - 定时开关: tmr_list 多条定时任务(定点/时段 + 日出日落 + 开/关 + 重复星期/单次 + 启用)、
 *     geo_lat / geo_lon 经纬度×100(用于日出日落计算, 默认北京)
 *     (对时成功后才生效; 最多 CP_MAX_TIMERS 条)
 *   - 倒计时: cd_min 时长(分钟)、cd_action 到点动作(0=关灯 1=开灯)、
 *     cd_start/cd_stop 触发 nonce(值变化=启动/取消, 不需要对时)
 *   - 情景模式: scene_speed 动画速度(1..10)、scene_dur 助眠/唤醒时长(分钟)、
 *     scene_id/scene_cmd 触发 nonce(值变化=启动/退出场景, 不需要对时)
 *   - OTA 升级: ota_url 固件 HTTP 地址、ota_cmd 触发 nonce(值变化=开始升级)
 *   - 雷达校准: cal_sec 底噪采集秒数、cal_cmd/rev_cmd/fac_cmd 触发 nonce
 *     (值变化=开始校准 / 撤销 / 恢复出厂)
 * - NVS 持久化 + 数据变化回调
 *
 * @par 边界
 * 组件只负责数据的读写与展示。拿到数据后"做什么"
 * (连路由器、开灯/关灯、启动感应等)全部由应用层/业务任务
 * 通过 on_data_changed 回调与下面两个数据接口完成:
 * - 开机获取: captive_portal_get_settings()
 * - 实时获取: on_data_changed 回调(页面保存或 API 写入后调用)
 * - 主动设置: captive_portal_set("onoff", "1") 等
 *
 * @note 本组件参考 Espressif captive portal 示例与 nightlight 配网工程思路编写, 公有领域(CC0)。
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 配网上限(WiFi 协议限制) */
#define CP_MAX_SSID_LEN        32
#define CP_MAX_PASS_LEN        64

/* 巴法云(MQTT)设置上限 */
#define CP_MAX_BEMFA_ID_LEN    32
#define CP_MAX_BEMFA_TOPIC_LEN 32

/* OTA 固件地址上限(HTTP URL) */
#define CP_MAX_OTA_URL_LEN     128

/* 定时任务条数上限(对标米家: 多条独立"开灯/关灯 + 时间 + 重复"任务) */
#define CP_MAX_TIMERS         16
/* 定时列表紧凑字符串最大长度("v2:" + "en,kind,act,act_end,min,min2,days,sun_ref,sun_off,stage;" * 16) */
#define CP_TIMERS_STR_MAX     512
/* 静态情景预设字符串最大长度("b,ct;b,ct;b,ct;b,ct", 日光/月光/温馨/影院) */
#define CP_SCENE_PRESETS_MAX  64
/* 生物节律 2.0 配置字符串最大长度("days;b,ct;...*6", -1=不调节) */
#define CP_BIO_CFG_MAX        128

/* 定时类型(对标米家: 定点开关设备 / 定时段开关设备) */
#define CP_TIMER_POINT        0 /* 定点: 到 start 执行一次 action */
#define CP_TIMER_RANGE        1 /* 时段: 到 start 执行 action, 到 end 执行 act_end */

/* 定时动作编码(action / act_end 共用; 与网页下拉框/light_ctl 保持一致):
 * 0=关灯 1=开灯 2..9=启动情景(1..8: 日光/月光/温馨/影院/呼吸/节拍/助眠/唤醒)
 * 10=退出情景(回常规感应逻辑) */
#define CP_ACT_OFF            0
#define CP_ACT_ON             1
#define CP_ACT_SCENE_BASE     2 /* action=CP_ACT_SCENE_BASE+(scene_id-1) */
#define CP_ACT_SCENE_MAX      9 /* 9 -> LIGHT_SCENE_WAKE */
#define CP_ACT_SCENE_EXIT     10
#define CP_ACT_MAX            CP_ACT_SCENE_EXIT

/* 日出/日落/昼夜锚点(需 SNTP 对时 + 经纬度) */
#define CP_SUN_NONE           0 /* 固定时刻(可使用任意分钟 0..1439) */
#define CP_SUN_RISE           1 /* 定点: 日出 + sun_offset 分钟 */
#define CP_SUN_SET            2 /* 定点: 日落 + sun_offset 分钟 */
#define CP_SUN_DAY            3 /* 时段: 白天 = 日出至日落 */
#define CP_SUN_NIGHT          4 /* 时段: 夜晚 = 日落至次日日出 */

/**
 * @brief 单条定时任务(米家风格: 定点开关 / 定时段开关)
 */
typedef struct {
    uint8_t  enable;     /**< 0=停用 1=启用 */
    uint8_t  kind;       /**< CP_TIMER_POINT / CP_TIMER_RANGE */
    uint8_t  action;     /**< 定点动作 / 时段开始动作: CP_ACT_* (关灯/开灯/情景/退出情景) */
    uint8_t  act_end;    /**< 时段结束动作: CP_ACT_* */
    uint16_t minute;     /**< 定点时刻或时段开始时刻: 当日分钟 0..1439 (1320=22:00) */
    uint16_t minute2;    /**< 时段结束时刻: 当日分钟 0..1439 */
    uint8_t  days;       /**< 重复: bit0=周一 .. bit6=周日; 0x7F=每天, 0=单次(触发后自动停用) */
    uint8_t  sun_ref;    /**< CP_SUN_* 日出/日落锚点 */
    int8_t   sun_offset; /**< 相对日出/日落偏移分钟 -120..120 */
    uint8_t  stage;      /**< 单次时段内部状态: 0=未开始 1=已开始(等结束动作) */
} cp_timer_item_t;

/** @brief 定时任务列表 */
typedef struct {
    uint8_t count;                    /**< 有效条目数 0..CP_MAX_TIMERS */
    cp_timer_item_t items[CP_MAX_TIMERS]; /**< 任务数组 */
} cp_timer_list_t;

/**
 * @brief 定时列表与紧凑字符串互转
 *
 * 新格式 "v2:en,kind,act,act_end,min,min2,days,sun_ref,sun_off,stage;...";
 * 解析时兼容旧格式 "en,act,min,days;..."(自动转为定点任务)。
 * 供 NVS/HTTP /api/state 与网页间传递整份列表, 一次提交即原子生效。
 *
 * @param list    定时任务列表
 * @param out     输出字符串缓冲
 * @param out_len 缓冲长度
 * @note 写入 out 时保证 NUL 结尾
 */
void cp_timers_to_str(const cp_timer_list_t *list, char *out, size_t out_len);

/**
 * @brief 紧凑字符串转定时列表
 * @param str 紧凑字符串(新格式或兼容的旧格式)
 * @param out 输出定时列表
 * @return true=解析成功; false=格式非法
 */
bool cp_timers_from_str(const char *str, cp_timer_list_t *out);

/* NVS 命名空间缺省值(未在 cp_config_t 中指定时使用) */
#define CP_NVS_NAMESPACE_DEFAULT "captive_portal"

/**
 * @brief 全部设置数据(WiFi 凭据 + 业务设置, 纯数据)
 *
 * 业务设置项与 nightlight 配网工程保持一致;
 * 组件只存值、显示值, 不执行任何动作。
 */
typedef struct {
    /* ---- WiFi 凭据 ---- */
    char ssid[CP_MAX_SSID_LEN + 1]; /**< 目标路由器 SSID */
    char pass[CP_MAX_PASS_LEN + 1]; /**< 密码; 开放网络为空串 */

    /* ---- 业务设置(数据项, 动作由业务侧执行) ---- */
    uint8_t onoff;      /**< 开关灯: 0 关 / 1 开(命令值, 与 pwr_cmd 配对) */
    uint32_t pwr_cmd;   /**< 开关灯 nonce: 值变化即执行一次 onoff 命令(不持久化灯态) */
    uint8_t bright;     /**< 亮度: 0..100 (%) */
    uint8_t color_temp; /**< 色温档位: 0=纯暖白 .. 100=纯正白(双色温 LED) */
    uint8_t ct_algo;    /**< 色温算法: 0=双色线性 1=双色宽域(色温修正曲线, 默认 1) */
    uint8_t fadeon;     /**< 开灯渐变时长: 0.1s 单位, 0..200(=0..20s), 0 = 立即 */
    uint8_t fadeoff;    /**< 关灯渐变时长: 0.1s 单位, 0..200, 0 = 立即 */
    uint8_t fadetime;   /**< 调光时长(亮着改亮度/色温): 0.1s 单位, 0..200, 0 = 立即 */
    uint8_t gamma_corr; /**< 伽马矫正(软件调光): 1=渐变走伽马曲线 0=直接硬件调(立即, 无渐变) */
    uint8_t radar_en;   /**< 毫米波雷达感应(LD2420): 0/1 */
    uint8_t pir_en;     /**< 热释电 PIR 感应: 0/1 */
    uint8_t radar_sens; /**< 雷达灵敏度: 0..100 */
    uint16_t light_th;  /**< 环境光 AD 原始值阈值: 0..4095(低于此值才算够暗) */
    uint16_t idle_s;    /**< "无人"自动关延迟(秒): 5..1800 */

    /* ---- 雷达感应逻辑(对标米家"雷达感应设置", 仅业务逻辑) ---- */
    uint8_t  sens_range;       /**< 感应距离档位: 0=近 1=中(默认) 2=远 -> LD2420 ROI */
    uint8_t  sens_light_mode;  /**< 环境光判断: 0=不判断 1=昏暗(AD<th, 默认) 2=明亮(AD>=th) */
    uint8_t  sens_on_act;      /**< 有人灯光动作: 0=开灯(默认) 1=不动作 */
    uint8_t  sens_off_act;     /**< 无人灯光动作: 0=关灯(默认) 1=不动作 */
    uint8_t  sens_report_en;   /**< 有人/无人状态上报: 0/1(默认 1) */
    uint8_t  sens_quiet_en;    /**< 感应开灯不生效时段开关: 0/1(默认 0) */
    uint16_t sens_quiet_start; /**< 不生效起点: 当日分钟 0..1439(默认 1320=22:00) */
    uint16_t sens_quiet_end;   /**< 不生效终点: 当日分钟 0..1439(默认 360=06:00, 可跨午夜) */

    /* ---- 睡眠模式(对时成功后才生效)---- */
    uint8_t  sleep_en;    /**< 睡眠模式: 0/1 */
    uint16_t sleep_start; /**< 开始时刻: 当日分钟 0..1439(1320=22:00) */
    uint16_t sleep_end;   /**< 结束时刻: 当日分钟 0..1439(360=06:00, 可跨午夜) */
    uint8_t  sleep_bright;/**< 睡眠亮度: 0..100 (%) */
    uint8_t  sleep_ct;    /**< 睡眠色温: 0=纯暖白 .. 100=纯正白 */

    /* ---- 生物节律 2.0 ---- */
    uint8_t  bio_en;       /**< 生物节律开关: 0/1 */
    uint8_t  bio_strength; /**< 节律幅度: 0..100 (%) */
    char     bio_cfg[CP_BIO_CFG_MAX + 1]; /**< 6 节点节律配置 "days;b,ct;...", -1=不调节 */

    /* ---- 巴法云(MQTT)设置(数据项, 业务侧用来连接巴法云) ---- */
    char bemfa_id[CP_MAX_BEMFA_ID_LEN + 1];       /**< 巴法云 Client ID(token) */
    char bemfa_topic[CP_MAX_BEMFA_TOPIC_LEN + 1]; /**< 巴法云 Topic(订阅/发布) */

    /* ---- 定时开关(对时成功后才生效, 数据项, 动作由 light_ctl 执行) ---- */
    cp_timer_list_t timers; /**< 多条定时任务(米家风格: 定点/时段 + 日出日落 + 重复) */
    int16_t  lat_x100;      /**< 纬度 ×100(如 3990 = 39.90°N), 用于日出日落计算 */
    int16_t  lon_x100;      /**< 经度 ×100(如 11640 = 116.40°E) */

    /* ---- 倒计时(不需要对时, 数据项, 动作由 light_ctl 执行) ---- */
    uint16_t cd_min;     /**< 时长: 1..1440 分钟 */
    uint8_t  cd_action;  /**< 到点动作: 0=关灯 1=开灯 */
    uint32_t cd_start;   /**< 启动 nonce: 值变化 = 启动/重启倒计时(不持久化动作) */
    uint32_t cd_stop;    /**< 取消 nonce: 值变化 = 取消倒计时 */

    /* ---- 情景模式(不需要对时, 数据项, 动作由 light_ctl 执行) ---- */
    char     scene_presets[CP_SCENE_PRESETS_MAX + 1]; /**< 4 个静态情景预设 "b,ct;...", 亮度 20..100 */
    uint8_t  scene_speed; /**< 动画速度 1..10(呼吸/节拍), 按压场景时随 cmd 提交 */
    uint8_t  scene_dur;   /**< 助眠/唤醒时长 1..180 分钟, 按压场景时随 cmd 提交 */
    uint8_t  scene_id;    /**< 目标场景 0..8(0=退出; 仅运行期触发用, 不持久化) */
    uint32_t scene_cmd;   /**< 触发 nonce: 值变化 = 启动/退出场景(不需要对时) */

    /* ---- OTA 升级(数据项, 动作由业务侧 ota_update 组件执行) ---- */
    char     ota_url[CP_MAX_OTA_URL_LEN + 1]; /**< 固件 .bin 的 HTTP 地址(持久化) */
    uint32_t ota_cmd;     /**< 触发 nonce: 值变化 = 开始升级(用 ota_url) */

    /* ---- 雷达底噪校准(数据项, 动作由 sensor_radar 执行) ---- */
    uint8_t  cal_sec;     /**< 底噪采集时长 5..120 秒(默认 30) */
    uint32_t cal_cmd;     /**< 开始校准 nonce */
    uint32_t rev_cmd;     /**< 撤销 nonce(写回校准前配置) */
    uint32_t fac_cmd;     /**< 恢复出厂 nonce */
} cp_settings_t;

/**
 * @brief 数据变化回调(业务钩子)
 *
 * 页面保存或 captive_portal_set() 成功后调用, 给出变化前后快照。
 * @param old      变化前的设置快照
 * @param new      变化后的设置快照
 * @param user_ctx 注册时传入的用户上下文
 * @note 可能运行在 HTTP 服务器任务上下文(页面保存)或调用者任务
 *       (API 写入)中, 请勿长时间阻塞; 建议投递队列或另起任务处理。
 */
typedef void (*cp_data_changed_cb_t)(const cp_settings_t *old, const cp_settings_t *new,
                                     void *user_ctx);

/**
 * @brief 可选: 实时状态附加回调(传感器读数等业务数据)
 *
 * GET /api/state 处理时被调用, 向 out 写入至多 out_len 字节的
 * "key=value\n" 行, 追加到设置状态之后。组件不解释内容, 保持通用。
 * @param out      输出缓冲
 * @param out_len  缓冲长度
 * @param user_ctx 注册时传入的用户上下文
 * @param want_log 是否附带"最近事件日志"等大块调试字段: 仅当请求带 ?log=1 时为 true,
 *                 默认轮询不带(省去每次格式化/传输约 0.5KB); 串口 state 传 true
 * @note 运行于 HTTP 服务器任务上下文, 请勿阻塞; 输出保持 1~2 行。
 */
typedef void (*cp_extra_state_cb_t)(char *out, size_t out_len, void *user_ctx, bool want_log);

/**
 * @brief 组件启动参数(全部为"设置"项, 无业务项)
 */
typedef struct {
    /* ---- SoftAP 参数 ---- */
    const char *ap_ssid;        /**< 配置热点名称; NULL = 用组件 Kconfig 缺省值 */
    const char *ap_password;    /**< 热点密码; NULL = 缺省值, 空串 = 开放热点 */
    uint8_t ap_channel;         /**< 1..13, 0 = 缺省 */
    uint8_t ap_max_sta;         /**< 1..15, 0 = 缺省 */

    /* ---- 持久化 ---- */
    const char *nvs_namespace;  /**< NVS 命名空间, NULL/空串 = CP_NVS_NAMESPACE_DEFAULT */

    /* ---- 初始值(首次开机/NVS 无保存时使用, 之后被配网页保存值覆盖)---- */
    const cp_settings_t *defaults; /**< NULL = 用组件内置缺省值 */

    /* ---- 业务钩子(可为 NULL)---- */
    cp_data_changed_cb_t on_data_changed; /**< 数据保存成功后回调 */
    void *user_ctx;                       /**< 透传给回调 */

    /* ---- 只读状态扩展(可为 NULL)---- */
    cp_extra_state_cb_t extra_state;      /**< GET /api/state 追加实时状态行(如传感器读数) */
} cp_config_t;

/**
 * @brief 启动组件: 初始化 WiFi(AP+STA 模式)、SoftAP、HTTP 配置服务、DNS 重定向,
 *        并加载已保存的设置数据
 *
 * @param cfg 启动参数(见 cp_config_t)
 * @return ESP_OK 成功; 组件重复调用返回 ESP_ERR_INVALID_STATE
 * @note 调用前需已初始化 nvs_flash / esp_netif / 默认事件循环
 */
esp_err_t captive_portal_start(const cp_config_t *cfg);

/**
 * @brief 停止组件
 * @note 关闭 HTTP 服务、DNS 服务, 停止 WiFi
 */
void captive_portal_stop(void);

/**
 * @brief 获取当前全部设置(业务侧"获取数据"入口)
 *
 * 开机调用得到已保存数据(未保存项为缺省值); 线程安全。
 * @param out 输出设置快照
 * @return 恒为 ESP_OK
 */
esp_err_t captive_portal_get_settings(cp_settings_t *out);

/**
 * @brief 按 key 设置单个设置项(业务侧"设置数据"入口)
 *
 * 写入并持久化到 NVS, 成功后触发 on_data_changed 回调; 线程安全。
 * @param key   设置项名称
 *              "ssid" "pass" "onoff" "bright" "color_temp" "ct_algo"
 *              "fadeon" "fadeoff" "fadetime" "gamma_corr"
 *              "radar_en" "pir_en" "radar_sens" "light_th" "idle_s"
 *              "sens_range" "sens_light_mode" "sens_on_act" "sens_off_act"
 *              "sens_report_en" "sens_quiet_en" "sens_quiet_start" "sens_quiet_end"
 *              "sleep_en" "sleep_start" "sleep_end" "sleep_bright" "sleep_ct"
 *              "bio_en" "bio_strength" "bio_cfg"
 *              "tmr_list" (多条定时任务的紧凑字符串, 见 cp_timers_to_str)
 *              "geo_lat" "geo_lon" (经纬度×100, 如 "3990" "11640")
 *              "cd_min" "cd_action" "cd_start" "cd_stop"
 *              "scene_presets" "scene_speed" "scene_dur" "scene_id" "scene_cmd"
 *              "ota_url" "ota_cmd"
 *              "cal_sec" "cal_cmd" "rev_cmd" "fac_cmd"
 * @param value 字符串形式, 数字以字符串传入(如 "1"、"80")
 * @return ESP_OK 成功; ESP_ERR_NOT_FOUND key 不存在;
 *         ESP_ERR_INVALID_ARG 取值越界
 */
esp_err_t captive_portal_set(const char *key, const char *value);

/* ---- 显示状态(只读观察默认 STA 网口, 组件不主动联网) ---- */

/**
 * @brief STA 是否已连上路由器
 * @return true=已获得 IP
 */
bool captive_portal_is_sta_connected(void);

/**
 * @brief 取 STA 当前 IP 的字符串形式
 * @param buf 输出缓冲区(建议 >= 16 字节)
 * @param len 缓冲长度
 * @return ESP_OK 成功(未联网时输出 "0.0.0.0")
 */
esp_err_t captive_portal_get_sta_ip(char *buf, size_t len);

#ifdef __cplusplus
}
#endif
