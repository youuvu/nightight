/**
 * @file light_ctl.c
 * @brief 灯控决策实现(单一状态机, 不区分手动/自动模式)
 *
 * @par 数据流
 * 请求队列(多生产者: PIR 边沿/雷达/手动开/手动关/场景)
 *   ↑ light_ctl_motion() / light_ctl_user_on() / light_ctl_user_off() / light_ctl_scene_start()
 *   ↓
 * 唯一灯控任务(1s 心跳) -> apply_light() -> led_dual
 *
 * @par 业务逻辑
 * - 亮: 感应(暗+有人) 或 手动开(不看光敏); 无人时手动开进入"手动保持",
 *   保持亮直到经历一次"有人 -> 无人"后才恢复 idle_s 自动灭
 * - 灭: 有人变无人(超 idle_s) 或 手动关(锁存到"无人"才解锁,
 *   有人期间手动关后不会被感应立即点亮)
 *
 * @par 滞回(修自干扰死循环的关键)
 * - 灭->亮(感应): person_present() && sens_ambient_ok()  [灯灭着, AD 原始值干净]
 * - 亮->灭:        !person_present()                   [只看人, 不看光敏]
 */
#include <string.h>
#include <time.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

/* Kconfig bool 选项为 n 时 sdkconfig.h 不定义该宏(只在 y 时定义), 这里补 0 */
#ifndef CONFIG_NIGHT_LIGHT_SLEEP_EN
#define CONFIG_NIGHT_LIGHT_SLEEP_EN 0
#endif

#include "led_dual.h"
#include "sensor_lux.h"
#include "sensor_pir.h"
#include "sntp_time.h"
#include "light_ctl.h"

static const char *TAG = "light_ctl";

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define LIGHT_REQ_MOTION 0
#define LIGHT_REQ_USER_ON 1  /* 手动开灯(命令) */
#define LIGHT_REQ_USER_OFF 2 /* 手动关灯(命令, 锁存到"无人") */
#define LIGHT_REQ_SCENE 3    /* 情景模式(id/speed/dur_min) */

typedef struct
{
    int type;
    uint8_t id;      /* LIGHT_REQ_SCENE: 场景 id(LIGHT_SCENE_*) */
    uint8_t speed;   /* LIGHT_REQ_SCENE: 动画速度 1..10 */
    uint8_t dur_min; /* LIGHT_REQ_SCENE: 助眠/唤醒时长(分钟) */
    const char *trigger; /* LIGHT_REQ_USER_*: 触发源(灯光日志用, 静态字符串) */
} light_req_t;

static light_ctl_settings_t s_set;
static bool s_on = false;
static uint8_t s_last_bright, s_last_ct;   /* 已下发给 LED 的亮度/色温(调光路径比对用) */
static bool s_manual_off = false;          /* 手动关锁存(仅灯控任务读写) */
static bool s_manual_hold = false;         /* 无人时手动开灯保持: 等"有人->无人"后才恢复自动关 */
static int  s_ambient_ad_cached = -1;      /* 真实环境 AD 原始值(仅灯灭时更新, 灯亮后冻结) */
static TickType_t s_last_motion = 0;       /* 仅灯控任务读写 */
static int64_t s_off_since_us = 0;
static int64_t s_on_since_us = 0;
static light_ctl_presence_fn s_presence = NULL;
static light_ctl_state_cb_t s_state_cb = NULL;
static void *s_state_ctx = NULL;
static QueueHandle_t s_q = NULL;
static bool s_cd_active = false;       /* 倒计时进行中(撕裂读无害, 最多差 1s 到点) */
static int64_t s_cd_deadline_us = 0;   /* 倒计时到点时刻(esp_timer us) */
static bool s_cd_action_on = false;    /* 到点动作: 1=开灯 0=关灯 */
static int64_t s_tmr_last_min = -1;    /* 上次已处理的绝对分钟(边沿触发, 仅灯控任务读写) */
static bool s_timer_hold = false;      /* 定时开灯保持中: 到点关灯/手动关灯才解除 */
static uint8_t s_scene = 0;            /* 当前场景 id(仅灯控任务读写; 0=常规) */
static int64_t s_scene_start_us = 0;   /* 场景启动时刻(助眠/唤醒到点判断) */
static int64_t s_scene_dur_us = 0;     /* 助眠/唤醒时长(us) */
static const char *s_on_source = "off";/* 最近一次亮灯来源(供主页显示真实状态) */
static const char *s_last_trigger = "radar"; /* 最近一次动作的触发源(供灯光日志记录原因) */

/**
 * @brief 用 Kconfig 默认值填满 s_set
 * @note 只在 light_ctl_init() 里调一次; 之后被配网页/NVS 的设置覆盖。
 *       出厂默认定时任务只在对应 Kconfig 开关为 y 时才生成。
 */
static void defaults_from_kconfig(void)
{
    s_set.bright = CONFIG_NIGHT_LIGHT_BRIGHT;
    s_set.color_temp = CONFIG_NIGHT_LIGHT_COLOR_TEMP;
    s_set.ct_algo = 1;
    s_set.ad_th = CONFIG_NIGHT_LIGHT_LIGHT_TH;
    s_set.idle_s = CONFIG_NIGHT_LIGHT_IDLE_S;
    s_set.fadeon = CONFIG_NIGHT_LIGHT_FADEON;
    s_set.fadeoff = CONFIG_NIGHT_LIGHT_FADEOFF;
    s_set.fadetime = CONFIG_NIGHT_LIGHT_FADETIME;
    s_set.gamma_corr = CONFIG_NIGHT_LIGHT_GAMMA;
    s_set.sleep_en = CONFIG_NIGHT_LIGHT_SLEEP_EN;
    s_set.sleep_start = CONFIG_NIGHT_LIGHT_SLEEP_START_MIN;
    s_set.sleep_end = CONFIG_NIGHT_LIGHT_SLEEP_END_MIN;
    s_set.sleep_bright = CONFIG_NIGHT_LIGHT_SLEEP_BRIGHT;
    s_set.sleep_ct = CONFIG_NIGHT_LIGHT_SLEEP_CT;
    s_set.bio_en = 0;
    s_set.bio_strength = 60;
    snprintf(s_set.bio_cfg, sizeof(s_set.bio_cfg), "%s",
             "127;-1,0;-1,50;-1,80;-1,50;-1,40;-1,-1");
    s_set.sens_light_mode = 1; /* 默认昏暗判定 */
    s_set.sens_on_act = 0;     /* 有人开灯 */
    s_set.sens_off_act = 0;    /* 无人关灯 */
    s_set.sens_quiet_en = 0;
    s_set.sens_quiet_start = 1320;
    s_set.sens_quiet_end = 360;
    s_set.scene_speed = 5;
    s_set.scene_dur = 10;
    s_set.lat_x100 = 3990;  /* 北京 39.90N, 116.40E (可被 NVS 覆盖) */
    s_set.lon_x100 = 11640;
#ifndef CONFIG_NIGHT_LIGHT_TMR_ON_EN
#define CONFIG_NIGHT_LIGHT_TMR_ON_EN 0
#endif
#ifndef CONFIG_NIGHT_LIGHT_TMR_OFF_EN
#define CONFIG_NIGHT_LIGHT_TMR_OFF_EN 0
#endif
    /* 出厂默认两条(开/关), 仅保留 Kconfig 启用的; 全关则定时列表为空 */
    if (CONFIG_NIGHT_LIGHT_TMR_ON_EN) {
        s_set.timers.items[s_set.timers.count++] = (cp_timer_item_t){
            .enable = 1, .kind = CP_TIMER_POINT, .action = 1,
            .minute = CONFIG_NIGHT_LIGHT_TMR_ON_MIN, .days = 0x7F };
    }
    if (CONFIG_NIGHT_LIGHT_TMR_OFF_EN) {
        s_set.timers.items[s_set.timers.count++] = (cp_timer_item_t){
            .enable = 1, .kind = CP_TIMER_POINT, .action = 0,
            .minute = CONFIG_NIGHT_LIGHT_TMR_OFF_MIN, .days = 0x7F };
    }
}

/* ---------------- 日出日落 / 定时窗口(对标米家: 定点 + 时段 + 日出日落) ---------------- */

/**
 * @brief NOAA 太阳位置近似算法求日出/日落(当地时区 UTC+8)
 * @param day_ts   该日任一时刻(epoch 秒)
 * @param rise_min 输出日出时刻(当日分钟 0..1439)
 * @param set_min  输出日落时刻(当日分钟 0..1439)
 * @note 误差约 ±1 分钟, 无需联网/地理 API; 经纬度取 s_set.lat_x100 / lon_x100
 */
void light_ctl_sun_events(time_t day_ts, int *rise_min, int *set_min)
{
    struct tm tm;
    localtime_r(&day_ts, &tm);
    double rad = M_PI / 180.0;
    /* 以当地正午近似求太阳赤纬与均时差 */
    double gamma = 2.0 * M_PI / 365.0 * (tm.tm_yday + 0.5);
    double eqtime = 229.18 * (0.000075 + 0.001868 * cos(gamma) - 0.032077 * sin(gamma)
                              - 0.014615 * cos(2 * gamma) - 0.040849 * sin(2 * gamma));
    double decl = 0.006918 - 0.399912 * cos(gamma) + 0.070257 * sin(gamma)
                  - 0.006758 * cos(2 * gamma) + 0.000907 * sin(2 * gamma)
                  - 0.002697 * cos(3 * gamma) + 0.00148 * sin(3 * gamma);
    double lat = s_set.lat_x100 / 100.0;
    double lon = s_set.lon_x100 / 100.0;
    double cos_ha = (cos(90.833 * rad) - sin(lat * rad) * sin(decl)) /
                    (cos(lat * rad) * cos(decl));
    if (cos_ha < -1.0) cos_ha = -1.0;
    if (cos_ha > 1.0)  cos_ha = 1.0;
    double ha_deg = acos(cos_ha) / rad;
    int sunrise_utc = (int)(720.0 - 4.0 * (lon + ha_deg) - eqtime + 0.5);
    int sunset_utc  = (int)(720.0 - 4.0 * (lon - ha_deg) - eqtime + 0.5);
    int rise = sunrise_utc + 480; /* UTC+8 */
    int set  = sunset_utc + 480;
    *rise_min = (rise < 0) ? 0 : ((rise > 1439) ? 1439 : rise);
    *set_min  = (set  < 0) ? 0 : ((set  > 1439) ? 1439 : set);
}

/**
 * @brief 求某条定时任务在指定日期的有效开始/结束分钟
 * @param it        定时任务项(按 kind/sun_ref/minute/minute2 换算)
 * @param day_ts    当日参考时间戳
 * @param start_min 输出开始时刻(当日分钟 0..1439)
 * @param end_min   输出结束时刻(当日分钟 0..1439)
 * @param cross     输出是否跨午夜
 */
void light_ctl_timer_window(const cp_timer_item_t *it, time_t day_ts,
                            int *start_min, int *end_min, bool *cross)
{
    int rise = 720, set = 1080;
    if (it->sun_ref != CP_SUN_NONE)
        light_ctl_sun_events(day_ts, &rise, &set);
    int st = it->minute, en = it->minute2;
    bool cr = false;
    switch (it->sun_ref) {
    case CP_SUN_RISE:  st = rise + it->sun_offset; break;
    case CP_SUN_SET:   st = set  + it->sun_offset; break;
    case CP_SUN_DAY:   st = rise; en = set; break;
    case CP_SUN_NIGHT: st = set;  en = rise; cr = true; break;
    default: break;
    }
    if (it->kind == CP_TIMER_RANGE && en < st)
        cr = true;
    if (st < 0) st = 0;
    if (st > 1439) st = 1439;
    if (en < 0) en = 0;
    if (en > 1439) en = 1439;
    *start_min = st;
    *end_min = en;
    *cross = cr;
}

/**
 * @brief 当前是否有人
 * @return true = PIR 当前输出 || 雷达 presence(级别) || 最近 idle_s 内动过
 */
static bool person_present(void)
{
    if (sensor_pir_active())
        return true;
    if (s_presence && s_presence())
        return true;
    uint32_t idle_ms = (uint32_t)s_set.idle_s * 1000u;
    return (xTaskGetTickCount() - s_last_motion) <= pdMS_TO_TICKS(idle_ms);
}

/**
 * @brief 环境光 AD 原始值(开灯前冻结)
 * @note 灯亮后灯珠自发光被光敏读到, 实时 AD 偏高无参考意义;
 *       只在灯灭且关灯余光稳定后刷新, 亮灯期间沿用开灯前最后一次真实环境读数。
 *       页面 /api/state、灯光日志、串口状态统一显示本值。
 */
int light_ctl_ambient_ad(void)
{
    if (!s_on)
    {
        int64_t settle_us = (int64_t)s_set.fadeoff * 100000 + 50000; /* 0.1s 单位 */
        if (esp_timer_get_time() - s_off_since_us >= settle_us)
            s_ambient_ad_cached = sensor_lux_get_raw();
    }
    return (s_ambient_ad_cached < 0) ? sensor_lux_get_raw() : s_ambient_ad_cached;
}

/**
 * @brief 感应开灯的环境光条件(对标米家"环境光判断": 不判断 / 昏暗 / 明亮)
 * @note 仍保留关灯后自发光稳定等待, 避免灯自身光照导致亮/灭/亮死循环
 */
static bool sens_ambient_ok(void)
{
    int64_t settle_us = (int64_t)s_set.fadeoff * 100000 + 50000; /* 0.1s 单位 */
    if (esp_timer_get_time() - s_off_since_us < settle_us)
        return false;
    if (s_set.sens_light_mode == 0)
        return true; /* 不判断环境光 */
    bool dark = light_ctl_ambient_ad() < (int)s_set.ad_th;
    return (s_set.sens_light_mode == 2) ? !dark : dark;
}

/**
 * @brief 是否处于"感应开灯不生效时间段"(夜间免打扰)
 * @note 仅限制感应自动开灯, 不影响手动/定时/倒计时/情景; 未对时不生效
 */
static bool sens_quiet_now(void)
{
    if (!s_set.sens_quiet_en || !sntp_time_synced())
        return false;
    time_t now = sntp_time_now();
    struct tm tm;
    localtime_r(&now, &tm);
    int m = tm.tm_hour * 60 + tm.tm_min;
    int st = s_set.sens_quiet_start, ed = s_set.sens_quiet_end;
    if (st == ed)
        return false;
    if (st < ed)
        return (m >= st && m < ed);
    return (m >= st || m < ed); /* 跨午夜 */
}

/**
 * @brief 当前是否处于睡眠时段, 并给出"有效"亮度/色温
 * @param eff_bright 输出有效亮度(时段内=睡眠亮度, 否则=常规亮度)
 * @param eff_ct     输出有效色温(时段内=睡眠色温, 否则=常规色温)
 * @return true = 处于睡眠时段
 * @note SNTP 未对时成功时恒为常规值(睡眠模式不生效); 仅灯控任务调用
 */
static bool sleep_active(uint8_t *eff_bright, uint8_t *eff_ct)
{
    *eff_bright = s_set.bright;
    *eff_ct = s_set.color_temp;
    if (!s_set.sleep_en || !sntp_time_synced())
        return false;
    time_t now = sntp_time_now();
    struct tm tm;
    localtime_r(&now, &tm);
    uint16_t min = (uint16_t)(tm.tm_hour * 60 + tm.tm_min);
    bool in;
    if (s_set.sleep_start <= s_set.sleep_end)
        in = (min >= s_set.sleep_start && min < s_set.sleep_end);
    else
        in = (min >= s_set.sleep_start || min < s_set.sleep_end); /* 跨午夜时段 */
    if (in)
    {
        *eff_bright = s_set.sleep_bright;
        *eff_ct = s_set.sleep_ct;
    }
    return in;
}

/** @brief 静态场景预设表: SUN..CINEMA -> 亮度/色温(规格固定, 无设置项) */
static struct
{
    uint8_t b, ct;
} s_scene_preset[] = {
    [LIGHT_SCENE_SUN - 1] = { 100, 70 },   /* 日光 */
    [LIGHT_SCENE_MOON - 1] = { 20, 50 },   /* 月光(20% 为最小可见亮度) */
    [LIGHT_SCENE_WARM - 1] = { 70, 0 },    /* 温馨 */
    [LIGHT_SCENE_CINEMA - 1] = { 20, 20 }, /* 影院 */
};

/** @brief 从 "b,ct;b,ct;b,ct;b,ct" 解析 4 个静态情景预设; 格式非法时保留旧值 */
static void scene_presets_parse(const char *str)
{
    if (!str || !*str)
        return;
    uint8_t nb[4], nct[4];
    int idx = 0;
    const char *p = str;
    while (*p && idx < 4)
    {
        char *end;
        long b = strtol(p, &end, 10);
        if (end == p || *end != ',')
            return;
        long ct = strtol(end + 1, &end, 10);
        if (*end != '\0' && *end != ';')
            return;
        if (b < 20 || b > 100 || ct < 0 || ct > 100)
            return;
        nb[idx] = (uint8_t)b;
        nct[idx] = (uint8_t)ct;
        idx++;
        p = (*end == ';') ? end + 1 : end;
    }
    if (idx != 4 || *p != '\0')
        return;
    for (int i = 0; i < 4; i++)
    {
        s_scene_preset[i].b = nb[i];
        s_scene_preset[i].ct = nct[i];
    }
}

/**
 * @brief 是否为动画场景(呼吸/节拍)
 * @param id LIGHT_SCENE_* 场景 id
 * @return true = 呼吸或节拍(由 led_dual 直驱, 不走常规调光路径)
 */
static bool scene_is_anim(uint8_t id)
{
    return id == LIGHT_SCENE_BREATH || id == LIGHT_SCENE_BEAT;
}

/**
 * @brief 是否为长渐变场景(助眠/唤醒)
 * @param id LIGHT_SCENE_* 场景 id
 * @return true = 助眠或唤醒(有 dur_min 分钟的长渐变在跑)
 */
static bool scene_is_ramp(uint8_t id)
{
    return id == LIGHT_SCENE_SLEEP || id == LIGHT_SCENE_WAKE;
}

/* 生物节律 2.0: 生效日 + 6 节点(日出前/日出后/正午/日落前/日落后/00:00) */
static uint8_t s_bio_days = 0x7F;
static int     s_bio_b[6]  = { -1, -1, -1, -1, -1, -1 }; /* -1 = 不调节 */
static int     s_bio_ct[6] = { 0, 50, 80, 50, 40, -1 };

/**
 * @brief 解析 "days;b,ct;...*6" 配置; 格式非法时保留旧值
 * @note -1 表示"不调节", 按一天时间顺序(00:00→日出前→…→日落后)向前延续最近有效值,
 *       开头仍为 -1 的用末尾有效值循环回填(跨午夜连续)
 */
static void bio_cfg_parse(const char *str)
{
    if (!str || !*str)
        return;
    uint8_t days;
    int nb[6], nct[6];
    const char *p = str;
    char *end;
    long d = strtol(p, &end, 10);
    if (end == p || *end != ';' || d < 0 || d > 127)
        return;
    days = (uint8_t)d;
    p = end + 1;
    for (int i = 0; i < 6; i++)
    {
        long b = strtol(p, &end, 10);
        if (end == p || *end != ',') return;
        long ct = strtol(end + 1, &end, 10);
        if (*end != '\0' && *end != ';') return;
        if ((b != -1 && (b < 0 || b > 100)) ||
            (ct != -1 && (ct < 0 || ct > 100))) return;
        nb[i] = (int)b;
        nct[i] = (int)ct;
        p = (*end == ';') ? end + 1 : end;
    }
    if (*p != '\0')
        return;
    /* 按时间顺序填补 -1: 节点5(00:00) -> 节点0(日出前) -> ... -> 节点4(日落后) */
    static const int order[6] = { 5, 0, 1, 2, 3, 4 };
    int last_b = -1, last_ct = -1;
    for (int i = 0; i < 6; i++)
    {
        int k = order[i];
        if (nb[k] < 0) nb[k] = last_b; else last_b = nb[k];
        if (nct[k] < 0) nct[k] = last_ct; else last_ct = nct[k];
    }
    for (int i = 0; i < 6; i++)
    {
        int k = order[i];
        if (nb[k] < 0) nb[k] = last_b;
        if (nct[k] < 0) nct[k] = last_ct;
    }
    s_bio_days = days;
    for (int i = 0; i < 6; i++)
    {
        s_bio_b[i] = nb[i];
        s_bio_ct[i] = nct[i];
    }
}

/**
 * @brief 按生物节律 2.0 的 6 节点微调"有效"亮度/色温
 * @param eff_b  输入输出: 亮度(%), 按节点系数打折并夹住 20% 下限; -1=不调节
 * @param eff_ct 输入输出: 色温(0..100), 按节点色温与节律幅度混合; -1=不调节
 * @return true = 已应用节律; false = 未开启 / 未对时 / 非生效日 / 幅度为 0
 */
static bool bio_active(uint8_t *eff_b, uint8_t *eff_ct)
{
    if (!s_set.bio_en || !sntp_time_synced() || s_set.bio_strength == 0)
        return false;
    time_t now = sntp_time_now();
    struct tm tm;
    localtime_r(&now, &tm);
    int wday = (tm.tm_wday + 6) % 7; /* 0=周一 .. 6=周日 */
    if (!(s_bio_days & (1 << wday)))
        return false;

    int rise = 450, set = 1050; /* 兜底 07:30 / 17:30 */
    light_ctl_sun_events(now, &rise, &set);
    /* 一日时间顺序: 00:00(节点5) < 日出前(0) < 日出后(1) < 正午(2) < 日落前(3) < 日落后(4) */
    int t[6]             = { 0, rise - 30, rise + 120, 720, set - 120, set + 30 };
    const int idx[6]     = { 5, 0, 1, 2, 3, 4 };
    int seg = 0;
    for (int i = 1; i < 6; i++)
    {
        if (t[i] <= t[i - 1])
            t[i] = t[i - 1] + 1; /* 极端纬度下保证单调 */
    }
    int min = tm.tm_hour * 60 + tm.tm_min;
    while (seg < 4 && min >= t[seg + 1])
        seg++;
    int span = t[seg + 1] - t[seg];
    int num = min - t[seg];
    if (num < 0) num = 0;
    int a = idx[seg], b = idx[seg + 1];
    int t_bf = (s_bio_b[a] < 0 || s_bio_b[b] < 0)
               ? -1 : s_bio_b[a] + (s_bio_b[b] - s_bio_b[a]) * num / span;
    int t_ct = (s_bio_ct[a] < 0 || s_bio_ct[b] < 0)
               ? -1 : s_bio_ct[a] + (s_bio_ct[b] - s_bio_ct[a]) * num / span;

    int st = s_set.bio_strength > 100 ? 100 : s_set.bio_strength;
    int bb = (int)*eff_b;
    if (t_bf >= 0)
    {
        bb = bb + (bb * t_bf / 100 - bb) * st / 100;
        if (bb < 20) bb = 20; /* 亮度下限 20% */
        if (bb > 100) bb = 100;
    }
    int ct = (int)*eff_ct;
    if (t_ct >= 0)
    {
        ct = ct + (t_ct - ct) * st / 100;
        if (ct < 0) ct = 0;
        if (ct > 100) ct = 100;
    }
    *eff_b = (uint8_t)bb;
    *eff_ct = (uint8_t)ct;
    return true;
}

/**
 * @brief 双色宽域算法色温修正表(y = 100*(x/100)^1.5, 查表免浮点)
 * @note 对标米家「色温大师」双色宽域算法: 低色温段更暖、高色温段扩展更宽,
 *       使 APP 显示的色温值更接近灯具实际色温; 双色线性算法则直接使用原值。
 */
static const uint8_t s_ct_wide[101] = {
    0,0,0,1,1,1,1,2,2,3,3,4,4,5,5,6,6,7,8,8,9,10,10,11,12,12,13,14,15,16,16,17,18,19,20,21,22,23,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,39,40,41,42,43,44,45,46,48,49,50,51,52,54,55,56,57,59,60,61,62,64,65,66,68,69,70,72,73,74,76,77,78,80,81,83,84,85,87,88,90,91,93,94,96,97,99,100
};

/** @brief 按当前色温算法把 APP 色温档位映射为 LED 实际混光比 */
static uint8_t ct_apply_algo(int ct)
{
    if (ct < 0) ct = 0;
    if (ct > 100) ct = 100;
    return (s_set.ct_algo == 1) ? s_ct_wide[ct] : (uint8_t)ct;
}

/**
 * @brief 计算当前"有效"亮度/色温
 * @param eff_b  输出有效亮度
 * @param eff_ct 输出有效色温(已应用色温算法)
 * @return true = 当前处于睡眠时段
 * @note 优先级: 静态场景预设 > 睡眠时段 > 生物节律 > 用户设置。
 *       动画场景由 led_dual 直驱、助眠/唤醒有长渐变在跑, 这两种都不走这里。
 */
static bool eff_level(uint8_t *eff_b, uint8_t *eff_ct)
{
    bool slp = sleep_active(eff_b, eff_ct);
    if (!slp)
        bio_active(eff_b, eff_ct);
    if (s_scene >= LIGHT_SCENE_SUN && s_scene <= LIGHT_SCENE_CINEMA)
    {
        *eff_b = s_scene_preset[s_scene - 1].b;
        *eff_ct = s_scene_preset[s_scene - 1].ct;
    }
    *eff_ct = ct_apply_algo(*eff_ct);
    return slp;
}

/* 手动开/关(队列命令 + 倒计时到点 共用): 先退出场景 */
static void apply_light(void);
static void apply_light_force_on(void);
static void scene_apply(uint8_t id, uint8_t speed, uint8_t dur_min);

/**
 * @brief 退出当前场景(若有), 并让下一次 apply_light 必定重新下发亮度/色温
 * @note 动画场景退出时 led_dual 会先恢复进入动画前的常态占空比, 这与 light_ctl
 *       记录的 s_last_bright/s_last_ct 未必一致(例如灯灭时进动画, base=0);
 *       把上次值置 0xFF 失效后, apply_light 的"有效亮度变化"路径必定重新 led_dual_set,
 *       避免出现"状态是亮/界面显示亮, 但 LED 停在旧占空比甚至全灭"的失步。
 */
static void scene_exit(void)
{
    if (!s_scene)
        return;
    s_scene = 0;
    led_dual_anim(LED_DUAL_ANIM_NONE, 0);
    s_last_bright = 0xFF;
    s_last_ct = 0xFF;
}

/**
 * @brief 执行"手动开灯": 退出场景 -> 清手动关锁存 -> 无条件点亮
 * @note 队列命令、定时开灯、倒计时到点共用; 调用前已把 s_last_trigger 设为触发源
 * @note 当前无人且非定时保持时进入 s_manual_hold: 不启动 idle_s 倒计时,
 *       灯一直保持亮, 直到实际经历一次"有人 -> 无人"后由 apply_light 解除;
 *       避免没人在家时远程/网页开灯, 过 idle_s 秒又自动灭掉
 */
static void cmd_user_on(void)
{
    scene_exit();
    s_manual_off = false;
    if (s_timer_hold || person_present())
    {
        s_manual_hold = false;
        s_last_motion = xTaskGetTickCount();
    }
    else
    {
        s_manual_hold = true;
        ESP_LOGI(TAG, "手动开: 当前无人, 保持亮(有人->无人后才自动关)");
    }
    apply_light_force_on();
    /* 场景里灯本来就是亮的, force_on 会直接返回(不重新下发 LED);
     * 再跑一次 apply_light: scene_exit 已让上次值失效, 会按当前有效亮度/色温重新下发 */
    if (s_on)
        apply_light();
}

/**
 * @brief 执行"手动关灯": 退出场景 -> 解除定时保持 -> 置手动关锁存 -> 重新决策
 * @note 锁存期间即使有人也不会被感应点亮, 直到无人(超 idle_s)才解锁
 */
static void cmd_user_off(void)
{
    scene_exit();
    s_timer_hold = false; /* 手动/倒计时/定时关灯 解除定时开灯保持 */
    s_manual_hold = false; /* 手动关灯同时解除"无人时手动开"保持 */
    s_manual_off = true;
    apply_light();
}

/**
 * @brief 定时动作的日志名称
 * @param action CP_ACT_* 动作编码
 * @return 可读中文名(未知编码返回 "未知")
 */
static const char *timer_action_name(uint8_t action)
{
    static const char *const k_names[] = {
        "关灯", "开灯", "日光", "月光", "温馨", "影院",
        "呼吸", "节拍", "助眠", "唤醒", "退出情景",
    };
    return action <= CP_ACT_MAX ? k_names[action] : "未知";
}

/**
 * @brief 执行一次定时动作(开/关灯或启动/退出情景)
 * @param action       CP_ACT_* 动作编码
 * @param range_dur_min 时段长度(分钟, 仅时段启动助眠/唤醒时作为渐变时长; 定点传 0 用全局 scene_dur)
 * @note 与手动/倒计时共用灯控命令; 触发源记为 "timer";
 *       启动情景前解除 s_timer_hold(否则 apply_light 的定时保持优先会立刻退出场景);
 *       助眠/唤醒时长由时段长度决定(夹到 1..180), 定点/手动用全局 scene_dur
 */
static void timer_execute_action(uint8_t action, uint8_t range_dur_min)
{
    s_last_trigger = "timer";
    if (action == CP_ACT_ON)
    {
        s_timer_hold = true;
        cmd_user_on();
    }
    else if (action == CP_ACT_OFF)
    {
        s_timer_hold = false;
        cmd_user_off();
    }
    else if (action >= CP_ACT_SCENE_BASE && action <= CP_ACT_SCENE_MAX)
    {
        uint8_t id = (uint8_t)(action - CP_ACT_SCENE_BASE + 1); /* 2->日光(1) .. 9->唤醒(8) */
        uint8_t dur = range_dur_min ? range_dur_min : (s_set.scene_dur ? s_set.scene_dur : 10);
        uint8_t spd = s_set.scene_speed ? s_set.scene_speed : 5;
        s_timer_hold = false; /* 场景接管亮灭 */
        s_manual_off = false; /* 允许情景点亮/渐变 */
        scene_apply(id, spd, dur);
    }
    else if (action == CP_ACT_SCENE_EXIT)
    {
        s_timer_hold = false;
        scene_apply(LIGHT_SCENE_NONE, 0, 0);
    }
    else
    {
        ESP_LOGW(TAG, "[TIMER] 未知动作 %u, 忽略", (unsigned)action);
    }
}

/**
 * @brief 取时间戳对应的"重复星期"位序号
 * @param tt 时间戳
 * @return 0..6, 对应 bit0=周一 .. bit6=周日
 */
static uint8_t day_bit_of(time_t tt)
{
    struct tm tm;
    localtime_r(&tt, &tm);
    return (uint8_t)((tm.tm_wday + 6) % 7); /* 0=周日..6=周六 -> bit0=周一..bit6=周日 */
}

/**
 * @brief 定时任务边沿检测(每秒调用一次)
 * @details 对标米家: 定点开关 + 定时段开关 + 日出日落/白天夜晚 + 重复星期/单次。
 *          逐分钟扫描 (上次处理分钟, 当前分钟] 内到点的事件, 避免漏触发;
 *          先快照列表再遍历, 单次任务触发后批量写回 NVS(避免回调改写 s_set 重入)。
 * @note 定时开灯后 s_timer_hold 保持亮, 直到定时关灯/手动关灯;
 *       未对时(SNTP 未同步)时不补算历史任务。仅灯控任务调用。
 */
static void timers_tick(void)
{
    if (!sntp_time_synced())
    {
        s_tmr_last_min = -1; /* 未对时: 不补算历史任务(此时灯控日志会提示未对时) */
        return;
    }
    int64_t cur_min = (int64_t)(sntp_time_now() / 60);
    if (s_tmr_last_min < 0)
    {
        s_tmr_last_min = cur_min;
        return;
    }
    if (cur_min <= s_tmr_last_min)
        return;
    int64_t from = s_tmr_last_min + 1;
    if (cur_min - from > 60)
        from = cur_min - 60; /* 掉线过久只补 1 小时, 防止一瞬间连发多条 */
    cp_timer_list_t list = s_set.timers; /* 快照 */
    bool dirty = false;
    for (int64_t m = from; m <= cur_min; m++)
    {
        time_t tt = (time_t)(m * 60);
        struct tm tm;
        localtime_r(&tt, &tm);
        uint16_t min = (uint16_t)(tm.tm_hour * 60 + tm.tm_min);
        uint8_t bit_today = day_bit_of(tt);
        uint8_t bit_yest  = day_bit_of(tt - 86400);
        for (int i = 0; i < list.count && i < CP_MAX_TIMERS; i++)
        {
            cp_timer_item_t *it = &list.items[i];
            if (!it->enable)
                continue;
            int st, en;
            bool cross;
            light_ctl_timer_window(it, tt, &st, &en, &cross);
            /* 时段长度(分钟, 跨午夜加回一天): 启动助眠/唤醒时作为渐变时长 */
            int range_dur = en - st;
            if (range_dur <= 0)
                range_dur += 1440;
            if (range_dur > 180)
                range_dur = 180;
            if (it->kind == CP_TIMER_POINT)
            {
                if (min != st || (it->days && !(it->days & (1u << bit_today))))
                    continue;
                timer_execute_action(it->action, 0);
                ESP_LOGI(TAG, "[TIMER] #%d 定点 %02d:%02d 执行%s (重复=%u, sun=%u)%s",
                         i + 1, st / 60, st % 60, timer_action_name(it->action),
                         (unsigned)it->days, (unsigned)it->sun_ref,
                         it->days == 0 ? " 单次已停用" : "");
                if (it->days == 0)
                {
                    it->enable = 0;
                    dirty = true;
                }
            }
            else /* CP_TIMER_RANGE: 开始动作 + 结束动作 */
            {
                /* 开始事件: 今天匹配的开始时刻 */
                if (min == st && (!it->days || (it->days & (1u << bit_today))))
                {
                    timer_execute_action(it->action, (uint8_t)range_dur);
                    ESP_LOGI(TAG, "[TIMER] #%d 时段开始 %02d:%02d->%02d:%02d 执行%s (重复=%u, sun=%u)",
                             i + 1, st / 60, st % 60, en / 60, en % 60,
                             timer_action_name(it->action), (unsigned)it->days,
                             (unsigned)it->sun_ref);
                    if (it->days == 0)
                    {
                        it->stage = 1; /* 等结束动作执行后才停用整条任务 */
                        dirty = true;
                    }
                }
                /* 结束事件: 跨午夜时段的结束属于"昨天开始的那一轮" */
                uint8_t end_bit = cross ? bit_yest : bit_today;
                if (min == en && (!it->days || (it->days & (1u << end_bit))) &&
                    (it->days != 0 || it->stage == 1))
                {
                    timer_execute_action(it->act_end, (uint8_t)range_dur);
                    ESP_LOGI(TAG, "[TIMER] #%d 时段结束 %02d:%02d->%02d:%02d 执行%s (重复=%u, sun=%u)%s",
                             i + 1, st / 60, st % 60, en / 60, en % 60,
                             timer_action_name(it->act_end), (unsigned)it->days,
                             (unsigned)it->sun_ref,
                             it->days == 0 ? " 单次已停用" : "");
                    if (it->days == 0)
                    {
                        it->stage = 0;
                        it->enable = 0;
                        dirty = true;
                    }
                }
            }
        }
    }
    s_tmr_last_min = cur_min;
    if (dirty)
    {
        char str[CP_TIMERS_STR_MAX];
        cp_timers_to_str(&list, str, sizeof(str));
        captive_portal_set("tmr_list", str);
        ESP_LOGI(TAG, "[TIMER] 单次任务状态已写回 NVS: %s", str[0] ? str : "(空)");
    }
}

/**
 * @brief 启动/退出情景模式(灯控任务上下文)
 * @param id      场景 id(LIGHT_SCENE_*), 0 = 退出场景回常规
 * @param speed   动画速度 1..10(呼吸/节拍)
 * @param dur_min 助眠/唤醒时长(分钟, 内部夹到 1..180; 定时时段 = 时段长度)
 * @note 静态 = 预设亮度/色温强制点亮; 动画 = led_dual 动画直驱;
 *       助眠 = 从当前状态 dur 分钟渐灭(灯已灭则忽略); 唤醒 = dur 分钟渐亮;
 *       灯由灭转亮时主动回调 state_cb(灯光日志/MQTT 能看到情景或定时开灯) */
static void scene_apply(uint8_t id, uint8_t speed, uint8_t dur_min)
{
    if (dur_min == 0)
        dur_min = 1;
    if (dur_min > 180)
        dur_min = 180;
    if (id == LIGHT_SCENE_NONE)
    {
        if (!s_scene)
            return;
        /* 退出场景并让上次下发值失效, 保证随后 apply_light 按常规有效亮度/色温重新应用,
         * 避免与动画退出后恢复的常态占空比状态不一致 */
        scene_exit();
        apply_light(); /* 回常规: 由感应/手动锁存决定 */
        return;
    }
    if (id > LIGHT_SCENE_WAKE)
        return;

    s_manual_hold = false; /* 进入场景后由场景接管亮灭, 不再沿用人工保持 */
    s_scene = id;
    /* 定时触发的场景保留 "timer" 触发源, 便于灯光日志区分 */
    if (strcmp(s_last_trigger, "timer") != 0)
        s_last_trigger = "scene";
    const char *on_src = (strcmp(s_last_trigger, "timer") == 0) ? "timer" : "scene";
    s_scene_start_us = esp_timer_get_time();
    led_dual_anim(LED_DUAL_ANIM_NONE, 0);

    if (id == LIGHT_SCENE_SLEEP)
    {
        if (!s_on)
        {
            s_scene = 0;
            ESP_LOGI(TAG, "场景: 助眠忽略(灯已灭)");
            return;
        }
        s_scene_dur_us = (int64_t)dur_min * 60 * 1000000;
        led_dual_off((uint32_t)(s_scene_dur_us / 1000)); /* 长渐灭 */
        ESP_LOGI(TAG, "场景: 助眠, %u 分钟内缓慢灭灯", (unsigned)dur_min);
        return;
    }
    if (id == LIGHT_SCENE_WAKE)
    {
        bool was_off = !s_on;
        s_scene_dur_us = (int64_t)dur_min * 60 * 1000000;
        s_on = true;
        s_manual_off = false;
        s_on_source = on_src;
        s_last_motion = xTaskGetTickCount();
        s_on_since_us = esp_timer_get_time();
        uint8_t b, ct;
        sleep_active(&b, &ct);
        led_dual_set(b, ct, (uint32_t)(s_scene_dur_us / 1000)); /* 长渐亮 */
        s_last_bright = b;
        s_last_ct = ct;
        ESP_LOGI(TAG, "场景: 唤醒, %u 分钟内缓慢亮灯", (unsigned)dur_min);
        if (was_off && s_state_cb)
            s_state_cb(true, b, s_state_ctx);
        return;
    }
    if (scene_is_anim(id))
    {
        bool was_off = !s_on;
        s_on = true;
        s_manual_off = false;
        s_on_source = on_src;
        s_on_since_us = esp_timer_get_time();
        led_dual_anim(id == LIGHT_SCENE_BREATH ? LED_DUAL_ANIM_BREATH : LED_DUAL_ANIM_BEAT, speed);
        ESP_LOGI(TAG, "场景: %s(速度 %u)",
                 id == LIGHT_SCENE_BREATH ? "呼吸" : "节拍", (unsigned)speed);
        if (was_off && s_state_cb)
            s_state_cb(true, s_set.bright, s_state_ctx);
        return;
    }
    /* 静态场景: 预设亮度/色温强制点亮 */
    bool was_off = !s_on;
    s_on = true;
    s_manual_off = false;
    s_on_source = on_src;
    s_last_motion = xTaskGetTickCount();
    s_on_since_us = esp_timer_get_time();
    const char *const names[] = { "日光", "月光", "温馨", "影院" };
    uint8_t pb = s_scene_preset[id - 1].b, pc = ct_apply_algo(s_scene_preset[id - 1].ct);
    led_dual_set(pb, pc, (uint32_t)s_set.fadetime * 100u);
    s_last_bright = pb;
    s_last_ct = pc;
    ESP_LOGI(TAG, "场景: %s  bright=%u%%  ct=%u%%",
             names[id - LIGHT_SCENE_SUN], (unsigned)pb, (unsigned)pc);
    if (was_off && s_state_cb)
        s_state_cb(true, pb, s_state_ctx);
}

/**
 * @brief 心跳决策核心: 算出"该亮还是该灭", 只有状态真正变化时才驱动 LED
 * @note 决策优先级: 定时保持 > 场景 > 手动关锁存 > 感应(暗+有人) / 只看有人;
 *       亮着且有效亮度/色温变化时走调光路径(动画与长渐变场景不碰 LED)
 */
static void apply_light(void)
{
    (void)light_ctl_ambient_ad(); /* 灯灭时刷新真实环境 AD; 一旦点亮即冻结此值 */
    bool want;
    /* 本次决策是否因"手动关锁存"而灭灯(含无人时锁存当场解除的情况):
     * 是则保持调用方写入的触发源(网页/命令行/MQTT/定时), 不要被下面改写成运动来源 */
    bool off_by_manual_off = false;
    if (s_timer_hold)
    {
        scene_exit(); /* 定时开灯保持优先于场景 */
        want = true; /* 定时开灯: 保持亮直到定时关灯/手动关灯 */
    }
    else if (s_scene)
    {
        want = true; /* 场景保持: 静态/动画/助眠/唤醒都维持"亮"状态 */
        if (scene_is_ramp(s_scene) &&
            esp_timer_get_time() - s_scene_start_us >= s_scene_dur_us)
        {
            /* 助眠结束 -> 灭(回感应); 唤醒结束 -> 保持亮(视为"有人", idle 后自动灭) */
            bool was_sleep = (s_scene == LIGHT_SCENE_SLEEP);
            s_scene = 0;
            if (was_sleep)
            {
                s_on = false;
                s_on_source = "off";
                s_last_trigger = "scene";
                s_off_since_us = esp_timer_get_time();
                led_dual_off(0);
                if (s_state_cb)
                    s_state_cb(false, s_last_bright, s_state_ctx);
                ESP_LOGI(TAG, "场景: 助眠结束, 灯灭");
                return;
            }
            s_last_motion = xTaskGetTickCount();
            ESP_LOGI(TAG, "场景: 唤醒结束, 保持亮(无人延时后自动灭)");
        }
    }
    else if (s_manual_off)
    {
        want = false; /* 手动关锁存中: 强制灭 */
        off_by_manual_off = true;
        if (!person_present())
        {
            s_manual_off = false; /* 已"无人": 解锁, 恢复感应逻辑 */
            ESP_LOGI(TAG, "手动关锁存解除(无人), 恢复感应");
        }
    }
    else if (!s_on)
        /* 灭->亮(感应): 有人 + 环境光判断通过 + 不在免打扰时段 + 有人动作=开灯 */
        want = person_present() && sens_ambient_ok() && !sens_quiet_now() &&
               (s_set.sens_on_act == 0);
    else
    {
        /* 手动保持解除条件: 手动开后实际检测到有人(进入过"有人"态),
         * 此后人离开, person_present() 在 idle_s 后变 false 触发自动关灯 */
        if (s_manual_hold && person_present())
        {
            s_manual_hold = false;
            ESP_LOGI(TAG, "手动保持解除: 检测到有人, 之后无人按 idle_s 自动关");
        }
        /* 亮->灭: 仍不看光敏(防自干扰死循环); 无人动作=不动作时保持亮 */
        want = person_present() || s_manual_hold || (s_set.sens_off_act == 1);
    }

    if (want != s_on)
    {
        s_on = want;
        if (s_on)
        {
            uint8_t eff_b, eff_ct;
            bool slp = eff_level(&eff_b, &eff_ct);
            s_on_source = s_timer_hold ? "timer" : (s_scene ? "scene" : "sensor");
            s_on_since_us = esp_timer_get_time();
            led_dual_set(eff_b, eff_ct, (uint32_t)s_set.fadeon * 100u);
            s_last_bright = eff_b;
            s_last_ct = eff_ct;
            ESP_LOGI(TAG, "灯亮  ad=%d(th=%u)  bright=%d%%  ct=%d%%%s%s",
                     light_ctl_ambient_ad(), (unsigned)s_set.ad_th, eff_b, eff_ct,
                     slp ? "  (睡眠时段)" : "", s_timer_hold ? "  (定时保持)" : "");
        }
        else
        {
            /* 非手动/定时/场景锁存的灭灯 = 无人自动关灯, 记为运动来源(雷达/PIR) */
            if (!s_timer_hold && !s_manual_off && !off_by_manual_off && !s_scene)
                s_last_trigger = sensor_pir_active() ? "pir" : "radar";
            s_manual_hold = false; /* 关灯后清保持, 下次感应/手动开按新流程走 */
            s_on_source = "off";
            s_off_since_us = esp_timer_get_time();
            led_dual_off((uint32_t)s_set.fadeoff * 100u);
            ESP_LOGI(TAG, "灯灭  亮过 %ldms",
                     (long)((esp_timer_get_time() - s_on_since_us) / 1000));
        }
        if (s_state_cb)
            s_state_cb(s_on, s_last_bright, s_state_ctx);
        return;
    }
    /* 亮着且"有效"亮度/色温变化(手动改设置, 或进出睡眠时段/对时状态变化) -> 调光。
     * 动画场景由 led_dual 直驱、助眠/唤醒有长渐变在跑: 都不碰 LED */
    if (s_on && !scene_is_anim(s_scene) && !scene_is_ramp(s_scene))
    {
        uint8_t eff_b, eff_ct;
        eff_level(&eff_b, &eff_ct);
        if (eff_b != s_last_bright || eff_ct != s_last_ct)
        {
            led_dual_set(eff_b, eff_ct, (uint32_t)s_set.fadetime * 100u);
            s_last_bright = eff_b;
            s_last_ct = eff_ct;
            if (s_state_cb)
                s_state_cb(true, eff_b, s_state_ctx);
        }
    }
}

/**
 * @brief 无条件点亮(不看光敏)
 * @note 手动开灯用; 调用前 s_last_motion 已续期(视同"有人", idle_s 后自动灭)
 */
static void apply_light_force_on(void)
{
    if (s_on)
        return;
    (void)light_ctl_ambient_ad(); /* 锁存开灯前真实环境 AD */
    uint8_t eff_b, eff_ct;
    bool slp = eff_level(&eff_b, &eff_ct);
    s_on = true;
    s_on_since_us = esp_timer_get_time();
    s_on_source = s_timer_hold ? "timer" : "manual";
    led_dual_set(eff_b, eff_ct, (uint32_t)s_set.fadeon * 100u);
    s_last_bright = eff_b;
    s_last_ct = eff_ct;
    ESP_LOGI(TAG, "灯亮(%s)  ad=%d  bright=%d%%  ct=%d%%%s",
             s_timer_hold ? "定时保持" : "手动",
             light_ctl_ambient_ad(), eff_b, eff_ct, slp ? "  (睡眠时段)" : "");
    if (s_state_cb)
        s_state_cb(s_on, eff_b, s_state_ctx);
}

/**
 * @brief 灯控任务: 消费请求队列 + 1s 心跳决策
 * @param arg 未使用
 * @note 有请求立即处理(低延迟点亮/熄灭), 无请求时 1s 醒一次;
 *       队列按序消费, 快速 on/off 连发时最后一条意图生效
 */
static void light_task(void *arg)
{
    (void)arg;
    light_req_t req;
    TickType_t last_status = 0;
    for (;;)
    {
        /* 1s 心跳: 有请求立即处理(低延迟点亮/熄灭); 无请求 1s 后醒来。
         * 队列按序消费, 快速 on/off 连发时最后一条意图生效 */
        if (xQueueReceive(s_q, &req, pdMS_TO_TICKS(1000)) == pdTRUE)
        {
            switch (req.type)
            {
            case LIGHT_REQ_MOTION:
                s_last_motion = xTaskGetTickCount();
                /* 感应来源只用于给"感应开灯"记触发源: 灯亮着时不覆盖手动/定时/MQTT 等
                 * 触发源, 否则有人期间的 500ms motion 续期会把刚发出的关灯命令日志来源
                 * 改写成"雷达"(跨任务直接写 s_last_trigger 的竞态同时消除) */
                if (!s_on && req.trigger)
                    s_last_trigger = req.trigger;
                break;
            case LIGHT_REQ_USER_ON:
                s_last_trigger = req.trigger ? req.trigger : "manual";
                cmd_user_on();
                break;
            case LIGHT_REQ_USER_OFF:
                s_last_trigger = req.trigger ? req.trigger : "manual";
                cmd_user_off();
                break;
            case LIGHT_REQ_SCENE:
                scene_apply(req.id, req.speed, req.dur_min);
                break;
            default:
                break;
            }
        }
        /* PIR 当前输出高(人还在) -> 续期, 灯保持亮 */
        if (sensor_pir_active())
            s_last_motion = xTaskGetTickCount();

        /* 多条定时任务边沿检测(需 SNTP 对时) */
        timers_tick();
        /* 倒计时到点: 执行 开灯/关灯 */
        if (s_cd_active && esp_timer_get_time() >= s_cd_deadline_us)
        {
            s_cd_active = false;
            s_last_trigger = "countdown";
            if (s_cd_action_on)
                cmd_user_on();
            else
                cmd_user_off();
            ESP_LOGI(TAG, "倒计时到点: 执行%s", s_cd_action_on ? "开灯" : "关灯");
        }

        apply_light();

        /* 每 5s 打一行状态, 方便调参 */
        TickType_t now = xTaskGetTickCount();
        if (now - last_status >= pdMS_TO_TICKS(5000))
        {
            last_status = now;
            ESP_LOGI(TAG, "ad=%d(th=%u)  pir=%s  radar=%s  light=%s  lock=%s  hold=%s  scene=%u  bright=%d%%",
                     light_ctl_ambient_ad(), (unsigned)s_set.ad_th,
                     sensor_pir_active() ? "ACTIVE" : "idle",
                     (s_presence && s_presence()) ? "PRE" : "-",
                     s_on ? "ON" : "off", s_manual_off ? "manual_off" : "-",
                     s_manual_hold ? "manual_hold" : "-",
                     (unsigned)s_scene, s_set.bright);
        }
    }
}

/**
 * @brief 创建请求队列 + 灯控任务
 * @note 应用启动调一次
 */
void light_ctl_init(void)
{
    defaults_from_kconfig();
    s_q = xQueueCreate(8, sizeof(light_req_t));
    xTaskCreate(light_task, "light_ctl", 4096, NULL, 3, NULL);
}

/**
 * @brief 应用一整份设置快照(配网页/MQTT 分发进来)
 * @param s 设置快照; NULL 时直接返回
 * @note 整体直接拷贝(字段字长对齐, 撕裂读无害, 下轮心跳自校正);
 *       同时把亮度/睡眠亮度夹到 20..100, 并把伽马调光开关下发给 led_dual
 */
void light_ctl_update(const light_ctl_settings_t *s)
{
    if (!s)
        return;
    s_set = *s;                                /* 字段字长对齐, 撕裂读无害(下轮心跳自校正) */
    if (s_set.bright < 20) s_set.bright = 20;          /* 兼容旧 NVS/米家下发的低亮度 */
    if (s_set.sleep_bright < 20) s_set.sleep_bright = 20;
    if (s_set.bright > 100) s_set.bright = 100;
    if (s_set.sleep_bright > 100) s_set.sleep_bright = 100;
    if (s_set.lat_x100 == 0 && s_set.lon_x100 == 0) {
        s_set.lat_x100 = 3990;
        s_set.lon_x100 = 11640;
    }
    led_dual_set_gamma(s_set.gamma_corr != 0); /* 调光模式随设置切换 */
    scene_presets_parse(s_set.scene_presets);
    bio_cfg_parse(s_set.bio_cfg);
    ESP_LOGI(TAG, "settings: bright=%u ct=%u ct_algo=%u ad_th=%u idle_s=%u fadeon/off/time=%u/%u/%u(0.1s) gamma=%u",
             s_set.bright, s_set.color_temp, (unsigned)s_set.ct_algo, s_set.ad_th,
             s_set.idle_s, s_set.fadeon, s_set.fadeoff, s_set.fadetime,
             (unsigned)s_set.gamma_corr);
    ESP_LOGI(TAG, "scene presets: %s", s_set.scene_presets[0] ? s_set.scene_presets : "(default)");
    ESP_LOGI(TAG, "bio 2.0: en=%u strength=%u%% days=%u cfg=%s",
             (unsigned)s_set.bio_en, (unsigned)s_set.bio_strength,
             (unsigned)s_bio_days, s_set.bio_cfg[0] ? s_set.bio_cfg : "(default)");
    ESP_LOGI(TAG, "sens logic: light_mode=%u on_act=%u off_act=%u quiet=%u %02u:%02u-%02u:%02u",
             (unsigned)s_set.sens_light_mode, (unsigned)s_set.sens_on_act,
             (unsigned)s_set.sens_off_act, (unsigned)s_set.sens_quiet_en,
             s_set.sens_quiet_start / 60, s_set.sens_quiet_start % 60,
             s_set.sens_quiet_end / 60, s_set.sens_quiet_end % 60);
    ESP_LOGI(TAG, "sleep: en=%u %02u:%02u-%02u:%02u bright=%u%% ct=%u%%%s",
             (unsigned)s_set.sleep_en,
             s_set.sleep_start / 60, s_set.sleep_start % 60,
             s_set.sleep_end / 60, s_set.sleep_end % 60,
             (unsigned)s_set.sleep_bright, (unsigned)s_set.sleep_ct,
             sntp_time_synced() ? "" : " (未对时, 暂不生效)");
    {
        char tmr_str[CP_TIMERS_STR_MAX];
        cp_timers_to_str(&s_set.timers, tmr_str, sizeof(tmr_str));
        ESP_LOGI(TAG, "timers(%u): %s%s", (unsigned)s_set.timers.count,
                 tmr_str[0] ? tmr_str : "(空)",
                 sntp_time_synced() ? "" : " (未对时, 暂不生效)");
        if (sntp_time_synced())
        {
            int rise, set;
            light_ctl_sun_events(sntp_time_now(), &rise, &set);
            ESP_LOGI(TAG, "日出日落(geo=%.2f,%.2f): 日出 %02d:%02d 日落 %02d:%02d",
                     s_set.lat_x100 / 100.0, s_set.lon_x100 / 100.0,
                     rise / 60, rise % 60, set / 60, set % 60);
        }
    }
}

/**
 * @brief 读取当前生效的设置
 * @param out 输出结构体; NULL 时忽略
 */
void light_ctl_get_settings(light_ctl_settings_t *out)
{
    if (out)
        *out = s_set;
}

/**
 * @brief 投递"手动开灯"命令(带触发源)
 * @param src 触发源("web"/"cli"/"mqtt"/"ble"), 为空按 "manual"
 * @note 非阻塞: 只入队, 由灯控任务执行
 */
void light_ctl_user_on_src(const char *src)
{
    if (!s_q)
        return;
    light_req_t req = {
        .type = LIGHT_REQ_USER_ON,
        .trigger = (src && src[0]) ? src : "manual",
    };
    xQueueSend(s_q, &req, 0);
}

/**
 * @brief 投递"手动关灯"命令(带触发源)
 * @param src 触发源("web"/"cli"/"mqtt"/"ble"), 为空按 "manual"
 * @note 非阻塞: 只入队, 由灯控任务执行(执行后进入手动关锁存)
 */
void light_ctl_user_off_src(const char *src)
{
    if (!s_q)
        return;
    light_req_t req = {
        .type = LIGHT_REQ_USER_OFF,
        .trigger = (src && src[0]) ? src : "manual",
    };
    xQueueSend(s_q, &req, 0);
}

void light_ctl_user_on(void)
{
    light_ctl_user_on_src("manual");
}

void light_ctl_user_off(void)
{
    light_ctl_user_off_src("manual");
}

/**
 * @brief 投递"检测到运动"事件(PIR/雷达调用)
 * @note 非阻塞; 灯控任务收到后刷新 s_last_motion(续期"有人")
 */
void light_ctl_motion(void)
{
    if (!s_q)
        return;
    /* 不直接写 s_last_trigger(调用方在 occ_task 上下文, 与灯控任务竞争);
     * 触发源随请求入队, 由灯控任务在灯灭时记录 */
    light_req_t req = {
        .type = LIGHT_REQ_MOTION,
        .trigger = sensor_pir_active() ? "pir" : "radar",
    };
    xQueueSend(s_q, &req, 0);
}

void light_ctl_countdown_start(uint32_t min, uint8_t action_on)
{
    if (min == 0) min = 1;
    if (min > 1440) min = 1440;
    s_cd_active = true;
    s_cd_action_on = action_on != 0;
    s_cd_deadline_us = esp_timer_get_time() + (int64_t)min * 60 * 1000000;
    ESP_LOGI(TAG, "倒计时启动: %umin 后%s", (unsigned)min, s_cd_action_on ? "开灯" : "关灯");
}

void light_ctl_countdown_stop(void)
{
    if (s_cd_active)
        ESP_LOGI(TAG, "倒计时取消");
    s_cd_active = false;
}

uint32_t light_ctl_countdown_remaining(void)
{
    if (!s_cd_active)
        return 0;
    int64_t rem = s_cd_deadline_us - esp_timer_get_time();
    return (rem <= 0) ? 0 : (uint32_t)(rem / 1000000);
}

void light_ctl_scene_start(uint8_t id, uint8_t speed, uint8_t dur_min)
{
    light_req_t req;
    req.type = LIGHT_REQ_SCENE;
    req.id = id;
    req.speed = speed;
    req.dur_min = dur_min;
    if (xQueueSend(s_q, &req, 0) != pdTRUE)
        ESP_LOGW(TAG, "队列满, 场景命令丢弃: id=%u", (unsigned)id);
}

uint8_t light_ctl_scene_get(void)
{
    return s_scene;
}

void light_ctl_set_presence_src(light_ctl_presence_fn fn)
{
    s_presence = fn;
}

void light_ctl_set_state_cb(light_ctl_state_cb_t cb, void *ctx)
{
    s_state_cb = cb;
    s_state_ctx = ctx;
}

bool light_ctl_is_on(void)
{
    return s_on;
}

bool light_ctl_manual_hold(void)
{
    return s_manual_hold;
}

const char *light_ctl_source_str(void)
{
    return s_on ? s_on_source : "off";
}

const char *light_ctl_last_trigger(void)
{
    return s_last_trigger;
}

uint8_t light_ctl_get_level(void)
{
    return s_set.bright;
}

/* 米家广播等业务读真实状态(只读, 可在任意任务上下文调用) */
bool light_ctl_person_present(void)
{
    return person_present();
}

bool light_ctl_ambient_dark(void)
{
    /* 沿用开灯前真实环境 AD(见 light_ctl_ambient_ad), 灯亮期间"暗/亮"态不会翻转 */
    return light_ctl_ambient_ad() < (int)s_set.ad_th;
}

uint32_t light_ctl_secs_since_motion(void)
{
    uint32_t now = xTaskGetTickCount();
    uint32_t secs = (now - s_last_motion) / pdMS_TO_TICKS(1000); /* 回绕安全 */
    return secs > 1800 ? 1800 : secs;
}
