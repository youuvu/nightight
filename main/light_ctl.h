/**
 * @file light_ctl.h
 * @brief 灯控决策中枢 —— 唯一允许调用 LED 驱动的模块
 *
 * 所有控制源(PIR/雷达/MQTT/米家/配网页)只调这里的接口;唯一的灯控任务消费队列,
 * 按"单一状态机"决策,再调 led_dual 执行。新增控制源 = 调一行 light_ctl_xxx()。
 *
 * @par 业务逻辑(不区分手动/自动模式, 只有 亮/灭 一个状态)
 * - 亮灯来源: 感应(暗+有人) 或 手动开(user_on, 不看光敏)
 * - 灭灯来源: 有人变无人(超过 idle_s 无人) 或 手动关(user_off)
 * - 手动开 = 当作"有人": 亮灯, 之后有人变无人(超过 idle_s)自动灭
 * - 手动关 = 锁存到"无人": 有人时手动关后不会被感应立即点亮;
 *   无人(超过 idle_s)后解锁, 恢复感应逻辑
 *
 * @par 为什么用滞回(而非"当前输入的直接函数")
 * 灯自己会发光, 光敏会把灯的光读回来。
 * - 灭->亮(感应): 需 [有人 且 够暗](此刻灯灭着, AD 读数干净)
 * - 亮->灭: 只看 [有人](绝不用光敏, 否则 亮/灭/亮 死循环)
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "captive_portal.h" /* cp_timer_list_t: 与配网页共用定时任务结构 */

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 运行期设置(由配网页/MQTT 更新; 缺省值来自 Kconfig)
 * @note 没有"总开关/onoff"字段 —— 开关灯是"命令"(user_on/user_off), 不是设置;
 *       配网页 onoff 的变化在 app_main 里翻译成命令。
 */
typedef struct
{
    uint8_t  bright;      /**< 亮度 0..100 (%) */
    uint8_t  color_temp;  /**< 色温档位 0=纯暖白 .. 100=纯正白 */
    uint8_t  ct_algo;     /**< 色温算法: 0=双色线性 1=双色宽域(修正曲线) */
    uint16_t ad_th;       /**< 环境光 AD 原始值阈值 0..4095(低于此值才算够暗) */
    uint16_t idle_s;      /**< 无人关灯延迟(秒) */
    uint8_t  fadeon;      /**< 开灯渐变时长(0.1s 单位, 0..200) */
    uint8_t  fadeoff;     /**< 关灯渐变时长(0.1s 单位, 0..200) */
    uint8_t  fadetime;    /**< 调光时长(0.1s 单位, 0..200) */
    uint8_t  gamma_corr;  /**< 1=软件调光(伽马曲线) 0=直接硬件调(立即) */
    /* 雷达感应逻辑(对标米家雷达感应设置) */
    uint8_t  sens_light_mode;  /**< 环境光判断: 0=不判断 1=昏暗(AD<ad_th) 2=明亮(AD>=ad_th) */
    uint8_t  sens_on_act;      /**< 有人动作: 0=开灯 1=不动作 */
    uint8_t  sens_off_act;     /**< 无人动作: 0=关灯 1=不动作 */
    uint8_t  sens_quiet_en;    /**< 感应开灯不生效时段开关 0/1 */
    uint16_t sens_quiet_start; /**< 不生效时段起点(当日分钟, 可跨午夜) */
    uint16_t sens_quiet_end;   /**< 不生效时段终点(当日分钟) */
    /* 睡眠模式: 时段内改用睡眠亮度/色温; SNTP 未对时成功时不生效 */
    uint8_t  sleep_en;    /**< 睡眠模式开关 0/1 */
    uint16_t sleep_start; /**< 睡眠时段开始(当日分钟 0..1439, 1320=22:00) */
    uint16_t sleep_end;   /**< 睡眠时段结束(当日分钟 0..1439; >start 时跨午夜) */
    uint8_t  sleep_bright;/**< 睡眠亮度 0..100 (%) */
    uint8_t  sleep_ct;    /**< 睡眠色温 0=纯暖白 .. 100=纯正白 */
    /* 生物节律 2.0: 按一天中的时间自动微调色温/亮度; 睡眠时段优先级更高 */
    uint8_t  bio_en;      /**< 生物节律开关 0/1 */
    uint8_t  bio_strength;/**< 节律幅度 0..100 (%) */
    char     bio_cfg[CP_BIO_CFG_MAX + 1]; /**< 6 节点节律配置 "days;b,ct;..." */
    /* 静态情景预设(对标米家"模式设置"): "b,ct;b,ct;b,ct;b,ct" 日光/月光/温馨/影院 */
    char     scene_presets[CP_SCENE_PRESETS_MAX + 1];
    uint8_t  scene_speed; /**< 情景动画速度 1..10(呼吸/节拍) */
    uint8_t  scene_dur;   /**< 情景助眠/唤醒时长(分钟, 1..180); 定时时段启动时以时段长度为准 */
    /* 定时任务(米家风格): 多条独立"定点/时段 + 日出日落 + 重复"; SNTP 未对时成功时不生效。
     * 动作支持开灯/关灯/启动情景/退出情景(CP_ACT_*); 定时开灯后保持亮,
     * 直到定时关灯/手动关灯/倒计时关灯; 手动操作可随时覆盖。 */
    cp_timer_list_t timers; /**< 定时任务列表(与配网页共用结构) */
    int16_t  lat_x100;    /**< 纬度 ×100 (如 3990 = 39.90°N), 日出日落计算用 */
    int16_t  lon_x100;    /**< 经度 ×100 (如 11640 = 116.40°E) */
} light_ctl_settings_t;

/**
 * @brief 情景模式 id(用于 light_ctl_scene_start / light_ctl_scene_get)
 *
 * 静态场景 = 强制点亮并保持, 亮度/色温取预设;
 * 手动开/关、定时强制、倒计时到点、助眠/唤醒结束 都会退出场景回常规感应逻辑。
 */
enum {
    LIGHT_SCENE_NONE = 0, /**< 常规: 不在场景中 */
    LIGHT_SCENE_SUN = 1,  /**< 日光: 亮度 100 / 色温 70 */
    LIGHT_SCENE_MOON,     /**< 月光: 亮度 20  / 色温 50 */
    LIGHT_SCENE_WARM,     /**< 温馨: 亮度 70  / 色温 0  */
    LIGHT_SCENE_CINEMA,   /**< 影院: 亮度 20  / 色温 20 */
    LIGHT_SCENE_BREATH,   /**< 呼吸: 平滑呼吸动画(速度见 speed) */
    LIGHT_SCENE_BEAT,     /**< 节拍: 方波节拍动画(速度见 speed) */
    LIGHT_SCENE_SLEEP,    /**< 助眠: 从当前状态缓慢灭灯 dur_min 分钟 */
    LIGHT_SCENE_WAKE,     /**< 唤醒: 从当前状态缓慢亮灯 dur_min 分钟 */
};

/**
 * @brief 状态变更回调(运行于灯控任务上下文)
 * @param on    当前是否点亮
 * @param level 当前亮度设置(%)
 * @param ctx   注册时传入的用户上下文
 * @note 回调内不要阻塞, 也不要再调用 light_ctl_xxx() 命令接口
 */
typedef void (*light_ctl_state_cb_t)(bool on, uint8_t level, void *ctx);

/**
 * @brief presence 级别源(由雷达提供), 返回"当前是否有人"
 * @return true=有人, false=无人
 * @note 注册时传 NULL 表示未接雷达, 灯控只用 PIR 与运动时间判断
 */
typedef bool (*light_ctl_presence_fn)(void);

/**
 * @brief 创建请求队列 + 灯控任务
 * @note 应用启动时调一次
 */
void light_ctl_init(void);

/**
 * @brief 应用一整份设置快照
 * @param s 设置快照(不会被保存指针, 内部拷贝)
 * @note 配网页/MQTT 调用; 非阻塞
 */
void light_ctl_update(const light_ctl_settings_t *s);

/**
 * @brief 读取当前生效的设置
 * @param out 输出结构体
 */
void light_ctl_get_settings(light_ctl_settings_t *out);

/**
 * @brief 手动开灯
 * @note 亮灯(不看光敏); 当前有人时按 idle_s 在无人后自动灭,
 *       当前无人时进入"手动保持"一直亮, 直到经历一次"有人->无人"后
 *       再按 idle_s 自动灭。MQTT/米家/配网页调用; 非阻塞
 */
void light_ctl_user_on(void);

/**
 * @brief 手动关灯
 * @note 灭灯, 并锁存到"无人" —— 有人期间不被感应点亮,
 *       无人(超过 idle_s)后解锁恢复感应。非阻塞
 */
void light_ctl_user_off(void);

/**
 * @brief 检测到运动边沿
 * @note PIR/雷达调用; 非阻塞
 */
void light_ctl_motion(void);

/**
 * @brief 启动倒计时(不需要对时, 相对计时)
 * @param min       倒计时分钟数
 * @param action_on 1=到点开灯, 0=到点关灯
 * @note 启动后 min 分钟到点执行 开灯/关灯; 再启动 = 重启(覆盖原倒计时)。非阻塞
 */
void light_ctl_countdown_start(uint32_t min, uint8_t action_on);

/**
 * @brief 取消进行中的倒计时
 * @note 无倒计时时为空操作
 */
void light_ctl_countdown_stop(void);

/**
 * @brief 查询倒计时剩余秒数
 * @return 剩余秒数; 0 = 未在倒计时
 */
uint32_t light_ctl_countdown_remaining(void);

/**
 * @brief 启动情景模式
 * @param id      场景 id, 见 LIGHT_SCENE_* 枚举; 0=退出场景回常规
 * @param speed   呼吸/节拍动画速度 1..10
 * @param dur_min 助眠/唤醒时长 1..60 分钟
 * @note 配网页场景按钮触发; 非阻塞
 */
void light_ctl_scene_start(uint8_t id, uint8_t speed, uint8_t dur_min);

/**
 * @brief 查询当前场景 id
 * @return 场景 id; 0 = 常规
 * @note 供 /api/state 查询, 可在任意上下文调用
 */
uint8_t light_ctl_scene_get(void);

/**
 * @brief 注册雷达 presence 级别源
 * @param fn presence 回调; NULL 表示不接雷达
 * @note 可选功能
 */
void light_ctl_set_presence_src(light_ctl_presence_fn fn);

/**
 * @brief 注册状态变更回调
 * @param cb  回调函数
 * @param ctx 传给回调的用户上下文
 * @note MQTT/米家上报用
 */
void light_ctl_set_state_cb(light_ctl_state_cb_t cb, void *ctx);

/* ---------- 只读查询(配网页 /api/state 用) ---------- */

/**
 * @brief 当前是否点亮
 * @return true=亮
 */
bool    light_ctl_is_on(void);

/**
 * @brief 当前是否处于"无人时手动开灯"保持状态
 * @return true=保持亮, 等检测到有人再无人后才恢复自动关灯
 * @note 供 /api/state 与网页显示用
 */
bool    light_ctl_manual_hold(void);

/**
 * @brief 当前亮度设置
 * @return 亮度 0..100 (%)
 */
uint8_t light_ctl_get_level(void);

/**
 * @brief 当前亮灯来源
 * @return 静态字符串: off/sensor/manual/timer/scene/countdown
 */
const char *light_ctl_source_str(void);

/**
 * @brief 最近一次动作的触发源(供灯光日志记录)
 * @return 静态字符串: manual/web/cli/mqtt/ble/radar/pir/timer/countdown/scene
 */
const char *light_ctl_last_trigger(void);

/**
 * @brief 带明确来源的手动开灯命令
 * @param src 触发源字符串(如 "web"/"cli"/"mqtt"/"ble"); 为空时按 "manual" 处理
 * @note 供网页/命令行/MQTT/BLE 各自标注灯光日志的触发原因
 */
void light_ctl_user_on_src(const char *src);

/**
 * @brief 带明确来源的手动关灯命令
 * @param src 触发源字符串(如 "web"/"cli"/"mqtt"/"ble"); 为空时按 "manual" 处理
 */
void light_ctl_user_off_src(const char *src);

/**
 * @brief 计算指定日期的日出/日落时刻(当地分钟 0..1439)
 * @param day_ts   当日参考时间戳
 * @param rise_min 输出日出时刻(分钟)
 * @param set_min  输出日落时刻(分钟)
 */
void light_ctl_sun_events(time_t day_ts, int *rise_min, int *set_min);

/**
 * @brief 计算一条定时任务在指定日期的有效时段
 * @param it        定时任务项
 * @param day_ts    当日参考时间戳
 * @param start_min 输出开始时刻(分钟)
 * @param end_min   输出结束时刻(分钟)
 * @param cross     输出是否跨午夜
 * @note 供网页/命令行显示与自测
 */
void light_ctl_timer_window(const cp_timer_item_t *it, time_t day_ts,
                            int *start_min, int *end_min, bool *cross);

/* ---------- 只读查询(米家广播等业务读真实状态用) ---------- */

/**
 * @brief 当前是否有人
 * @return true=有人(PIR/雷达/最近 idle_s 内动过)
 */
bool     light_ctl_person_present(void);

/**
 * @brief 环境光 AD 原始值(开灯前冻结)
 * @return 0..4095; 灯灭时取真实环境读数, 灯亮期间沿用开灯前最后一次值
 * @note 灯亮后灯珠自发光会被光敏读到, 读数偏高无参考意义;
 *       页面/日志/状态统一显示本值, 不用 sensor_lux_get_raw() 的实时值
 */
int      light_ctl_ambient_ad(void);

/**
 * @brief 环境是否够暗
 * @return true=环境 AD 原始值 < ad_th 阈值
 */
bool     light_ctl_ambient_dark(void);

/**
 * @brief 距上次运动的秒数
 * @return 秒数(封顶 1800, 供 no_motion 对象)
 */
uint32_t light_ctl_secs_since_motion(void);

#ifdef __cplusplus
}
#endif
