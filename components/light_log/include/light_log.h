/*
 * light_log —— 灯光日志(对标米家「灯光日志」页面)
 *
 * 结构化记录灯态与感应事件,供配网页时间轴与串口命令行/AI 调试共用:
 *   - 开灯 / 关灯: 带触发源(手动/网页/命令行/MQTT/BLE/雷达/PIR/定时/倒计时/情景)、环境光、AD、亮度、距离
 *   - 有人 / 无人: 带环境光(昏暗/明亮)、AD、雷达距离、PIR 标记
 *   - 最多 LIGHT_LOG_MAX 条环形缓冲,NVS 持久化(掉电/重启不丢)
 *   - 时间基于 SNTP 对时后的 UTC epoch,按 TZ=CST-8 格式化;未对时记录 epoch=0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LIGHT_LOG_MAX      160  /* 环缓冲容量(NVS blob ~2.5KB) */
#define LIGHT_LOG_DIST_UNK 255  /* dist_dm 未知 */
#define LIGHT_LOG_FLUSH_DEBOUNCE_MS 3000 /* 关键事件落盘的最大延迟(ms) */

typedef enum {
    LIGHT_LOG_NONE      = 0,
    LIGHT_LOG_ON        = 1, /* 开灯 */
    LIGHT_LOG_OFF       = 2, /* 关灯 */
    LIGHT_LOG_PRESENT   = 3, /* 有人 */
    LIGHT_LOG_ABSENT    = 4, /* 无人 */
    LIGHT_LOG_TIMER_SET = 5, /* 定时设置变更: ad_raw=(开任务数<<8)|关任务数, bright=总条数 */
} light_log_type_t;

/* 触发源: 1..6 与旧 NVS 日志兼容(仅 1 的文案由"米家触发"更正为"手动触发") */
typedef enum {
    LIGHT_LOG_SRC_UNKNOWN   = 0,
    LIGHT_LOG_SRC_MANUAL    = 1, /* 手动触发(通用/未细分来源) */
    LIGHT_LOG_SRC_RADAR     = 2, /* 毫米波雷达感应触发 */
    LIGHT_LOG_SRC_PIR       = 3, /* 热释电 PIR 触发 */
    LIGHT_LOG_SRC_TIMER     = 4, /* 定时触发 */
    LIGHT_LOG_SRC_COUNTDOWN = 5, /* 倒计时触发 */
    LIGHT_LOG_SRC_SCENE     = 6, /* 情景模式触发 */
    LIGHT_LOG_SRC_WEB       = 7, /* 配网网页按钮触发 */
    LIGHT_LOG_SRC_CLI       = 8, /* 串口命令行触发 */
    LIGHT_LOG_SRC_MQTT      = 9, /* 巴法云 MQTT 命令触发 */
    LIGHT_LOG_SRC_BLE       = 10,/* 保留: BLE 属性下发触发(当前版本未启用) */
} light_log_src_t;

typedef enum {
    LIGHT_LOG_AMB_UNKNOWN = 0,
    LIGHT_LOG_AMB_DARK    = 1, /* 昏暗 */
    LIGHT_LOG_AMB_BRIGHT  = 2, /* 明亮 */
} light_log_amb_t;

typedef struct {
    uint32_t epoch;     /* UTC epoch 秒(0=未对时),格式化用 localtime_r(TZ=CST-8) */
    uint8_t  type;      /* light_log_type_t */
    uint8_t  src;       /* light_log_src_t */
    uint8_t  amb;       /* light_log_amb_t */
    uint8_t  dist_dm;   /* 雷达距离 0.1m 单位(14=1.4m),255=未知 */
    uint16_t ad_raw;    /* 环境光 ADC 原始值 0..4095 */
    uint8_t  bright;    /* 开灯时有效亮度 % */
    uint8_t  pir;       /* PIR 是否同时触发 */
} light_log_entry_t;

/**
 * @brief 初始化: 从 NVS(namespace "light_log")加载已有记录
 * @note 需在 nvs_flash_init() 之后调用
 */
void light_log_init(void);

/**
 * @brief 追加一条记录
 * @param type     事件类型, 见 light_log_type_t
 * @param src      触发源, 见 light_log_src_t
 * @param amb      环境光等级, 见 light_log_amb_t
 * @param dist_cm  雷达距离(cm), 内部换算成 0.1m 单位存储
 * @param ad_raw   环境光 ADC 原始值 0..4095
 * @param bright   开灯时的有效亮度(%) 0..100
 * @param pir      当时 PIR 是否同时触发(0/1)
 * @note 开/关灯、定时设置不立即写 flash: 标脏后最多延迟 LIGHT_LOG_FLUSH_DEBOUNCE_MS(3s)
 *       合并成一次落盘(由 light_log_poll() 驱动); 未落盘累计满 4 条则立即落盘
 * @note 异常掉电最多丢最近 3s 内未落盘的一批事件; 需要立刻持久化时调 light_log_flush()
 */
void light_log_add(uint8_t type, uint8_t src, uint8_t amb,
                   uint16_t dist_cm, uint16_t ad_raw, uint8_t bright, uint8_t pir);

/**
 * @brief 延迟合并落盘的驱动: 标脏满 LIGHT_LOG_FLUSH_DEBOUNCE_MS 就落盘一次
 * @note 需在初始化后周期性调用(当前由占用状态机任务 100ms 调用一次);
 *       无待落盘事件时几乎零开销(无锁快速返回)
 */
void light_log_poll(void);

/**
 * @brief 立即把 RAM 环缓冲写入 NVS(强制落盘, 不受延迟合并影响)
 */
void light_log_flush(void);

/**
 * @brief 清空日志(RAM + NVS), 供命令行调试用
 */
void light_log_clear(void);

/**
 * @brief 查询当前已记录条数
 * @return 条数 0..LIGHT_LOG_MAX
 */
uint16_t light_log_count(void);

/**
 * @brief 按索引读取一条记录
 * @param index 0=最新一条, 最大为 light_log_count()-1
 * @param out   输出结构体
 * @return true 读取成功; false 索引越界
 */
bool light_log_get(uint16_t index, light_log_entry_t *out);

/**
 * @brief 把触发源字符串(如 light_ctl_last_trigger 的返回值)映射为 light_log_src_t
 * @param s 触发源字符串
 * @return 对应的 light_log_src_t; 无法识别时返回 LIGHT_LOG_SRC_UNKNOWN
 */
uint8_t light_log_src_from_str(const char *s);

/**
 * @brief 取触发源的显示名
 * @param src light_log_src_t 值
 * @return 静态字符串, 不可释放
 */
const char *light_log_src_name(uint8_t src);

/**
 * @brief 取事件类型的显示名
 * @param type light_log_type_t 值
 * @return 静态字符串, 不可释放
 */
const char *light_log_type_name(uint8_t type);

/**
 * @brief 取环境光等级的显示名
 * @param amb light_log_amb_t 值
 * @return 静态字符串, 不可释放
 */
const char *light_log_amb_name(uint8_t amb);

/* ---------- 输出格式(全部最新在前, 与米家时间轴一致) ---------- */

/**
 * @brief 生成兼容旧 log= 字段的一行摘要: "HH:MM:SS 开灯（手动触发）|..."
 * @param out       输出缓冲
 * @param len       缓冲长度
 * @param max_items 最多输出条数
 */
void light_log_recent_str(char *out, size_t len, uint16_t max_items);

/**
 * @brief 生成指定日期的紧凑 CSV
 * @param date      本地日期 "YYYY-MM-DD"; NULL 表示全部
 * @param out       输出缓冲; 首行 date=YYYY-MM-DD, 之后每行
 *                  "HH:MM:SS,type,src,amb,dist_cm,ad,bright,pir"
 * @param len       缓冲长度
 * @param max_items 最多输出条数
 * @return 实际输出的记录条数(不含首行)
 */
uint16_t light_log_csv(const char *date, char *out, size_t len, uint16_t max_items);

/**
 * @brief 生成指定日期的 JSON 数组(字段名短小, 便于 AI/网页解析)
 * @param date      本地日期 "YYYY-MM-DD"; NULL 表示全部
 * @param out       输出缓冲
 * @param len       缓冲长度
 * @param max_items 最多输出条数
 * @return 实际输出的记录条数
 */
uint16_t light_log_json(const char *date, char *out, size_t len, uint16_t max_items);

/**
 * @brief 生成指定日期的可读中文行(CLI 用)
 * @param date      本地日期 "YYYY-MM-DD"; NULL 表示全部
 * @param out       输出缓冲; 每行形如
 *                  "2026-12-27 12:32:04 开灯（手动触发） ad=812 ..."
 * @param len       缓冲长度
 * @param max_items 最多输出条数
 * @return 实际输出的记录条数
 */
uint16_t light_log_text(const char *date, char *out, size_t len, uint16_t max_items);

/**
 * @brief 生成统计信息: 总条数、最早/最新日期、各事件计数
 * @param out 输出缓冲
 * @param len 缓冲长度
 */
void light_log_stats(char *out, size_t len);

/**
 * @brief 由 "YYYY-MM-DD" 计算该日本地起止 UTC epoch
 * @param date  本地日期字符串
 * @param start 输出当日 00:00:00 的 UTC epoch
 * @param end   输出次日 00:00:00 的 UTC epoch
 * @return true 成功; false 日期格式非法
 */
bool light_log_day_range(const char *date, time_t *start, time_t *end);

/**
 * @brief 把 UTC epoch 格式化为本地日期
 * @param epoch UTC 秒
 * @param buf   输出缓冲, 至少 11 字节
 * @param len   缓冲长度
 */
void light_log_date_of(time_t epoch, char *buf, size_t len);

#ifdef __cplusplus
}
#endif
