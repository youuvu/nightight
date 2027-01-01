/**
 * @file light_core.h
 * @brief 夜灯纯逻辑计算(无 ESP-IDF / FreeRTOS 依赖, 可在 PC 上直接单元测试)
 *
 * 这里只放"给定输入就能算出结果"的纯函数: 色温算法查表、NOAA 日出日落、
 * 定时窗口换算、跨午夜时段判断、静态情景预设解析。
 * 任何与硬件、NVS、任务、时钟相关的部分都留在 main/light_ctl.c。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 静态情景预设个数(日光/月光/温馨/影院) */
#define LC_SCENE_PRESETS     4
/** @brief 静态情景亮度下限(%) 与上限 */
#define LC_SCENE_BRIGHT_MIN  20
#define LC_SCENE_BRIGHT_MAX  100
/** @brief 色温(混光比)取值上限 */
#define LC_CT_MAX            100

/* 定时任务类型/日出日落锚点: 数值与 components/captive_portal 的 CP_TIMER_* / CP_SUN_* 一致,
 * 纯逻辑组件不反向依赖配网页组件, 由 light_ctl.c 里 _Static_assert 保证两边不漂移 */
#define LC_TIMER_POINT       0
#define LC_TIMER_RANGE       1
#define LC_SUN_NONE          0
#define LC_SUN_RISE          1
#define LC_SUN_SET           2
#define LC_SUN_DAY           3
#define LC_SUN_NIGHT         4

/**
 * @brief 色温算法: 把 APP 色温档位换算成 LED 实际混光比
 * @param ct   色温档位 0..100(越界自动夹住)
 * @param algo 0=双色线性(原值), 1=双色宽域(查表 100*(x/100)^1.5)
 * @return 实际混光比 0..100
 */
uint8_t lc_ct_apply(int ct, uint8_t algo);

/**
 * @brief NOAA 太阳位置近似算法求日出/日落时刻
 * @param lat_deg  纬度(十进制度, 北纬为正)
 * @param lon_deg  经度(十进制度, 东经为正)
 * @param yday0    年内日序, 0=1 月 1 日(即 tm_yday)
 * @param rise_min 输出日出(当地 UTC+8 分钟数, 0..1439); 可为 NULL
 * @param set_min  输出日落(当地 UTC+8 分钟数, 0..1439); 可为 NULL
 * @note 误差约 ±1 分钟; 极昼/极夜时 cos(时角) 会被夹到 [-1,1] 得到边界值
 */
void lc_sun_events(double lat_deg, double lon_deg, int yday0,
                   int *rise_min, int *set_min);

/**
 * @brief 计算一条定时任务在指定日期的有效开始/结束分钟
 * @param kind       LC_TIMER_POINT / LC_TIMER_RANGE
 * @param sun_ref    LC_SUN_* 锚点; LC_SUN_NONE 时用 minute/minute2
 * @param minute     定点时间 / 时段开始(0..1439)
 * @param minute2    时段结束(0..1439)
 * @param sun_offset 相对日出/日落的偏移(分钟, -120..120)
 * @param rise_min   当日日出(分钟); 仅 sun_ref != NONE 时使用
 * @param set_min    当日日落(分钟)
 * @param start_min  输出开始(0..1439)
 * @param end_min    输出结束(0..1439)
 * @param cross      输出是否跨午夜
 */
void lc_timer_window(uint8_t kind, uint8_t sun_ref, int minute, int minute2,
                     int sun_offset, int rise_min, int set_min,
                     int *start_min, int *end_min, bool *cross);

/**
 * @brief 判断某分钟是否落在 [start, end) 区间内(支持跨午夜)
 * @param minute    待判断分钟 0..1439
 * @param start_min 开始 0..1439
 * @param end_min   结束 0..1439
 * @return true = 在区间内; start == end 视为空区间(恒 false)
 * @note 睡眠时段、夜间免打扰时段共用
 */
bool lc_minute_in_range(int minute, int start_min, int end_min);

/**
 * @brief 解析静态情景预设字符串 "b,ct;b,ct;b,ct;b,ct"
 * @param str      输入("" 或 NULL 视为无效)
 * @param out_b    输出亮度, 长度 LC_SCENE_PRESETS
 * @param out_ct   输出色温, 长度 LC_SCENE_PRESETS
 * @return true = 解析成功且已写入 out; false = 格式非法, out 保持原值
 * @note 亮度必须在 20..100, 色温 0..100, 必须正好 4 组
 */
bool lc_scene_presets_parse(const char *str, uint8_t out_b[LC_SCENE_PRESETS],
                            uint8_t out_ct[LC_SCENE_PRESETS]);

#ifdef __cplusplus
}
#endif
