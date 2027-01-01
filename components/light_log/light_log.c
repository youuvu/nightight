/**
 * @file light_log.c
 * @brief 灯光日志实现(结构化环缓冲 + NVS 持久化)
 *
 * @par 存储
 * NVS namespace "light_log", key "events", blob = light_log_store_t
 *
 * @par 写入策略
 * 开/关灯、定时设置先标脏, 最多延迟 LL_FLUSH_DEBOUNCE_MS 合并落盘一次(由
 * light_log_poll() 驱动), 避免连续开关/感应进出时反复擦写整块 1.9KB blob;
 * 未落盘累计满 LL_FLUSH_EVERY(4) 条则立即落盘; 另提供 light_log_flush() 强制落盘
 *
 * @note 写路径(add/flush/clear)用 FreeRTOS 互斥量串行: 灯控任务、占用状态机、
 *       httpd(定时设置保存)与命令行都会写入。读者(查询/导出)不加锁,
 *       沿用"值拷贝 + 单条字段自洽"的约定, 不保证跨条目时间快照一致。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "light_log.h"

static const char *TAG = "light_log";
#define LL_NVS_NS    "light_log"
#define LL_NVS_KEY   "events"
#define LL_FLUSH_EVERY 4
#define LL_FLUSH_DEBOUNCE_MS 3000 /* 标脏后最长延迟(自首个未落盘事件起算) */

/**
 * @brief NVS blob 布局: 环缓冲头 + 全部条目, 每次整体读写
 * @note blob 长度必须与 sizeof(light_log_store_t) 完全相等; light_log_init()
 *       用长度+头字段双重校验, 任一不符就把整块当成旧版/损坏数据清零
 */
typedef struct {
    uint8_t head;   /**< 最旧条目下标 */
    uint8_t count;  /**< 0..LIGHT_LOG_MAX */
    uint8_t pad[2]; /**< 填充字节, 无业务含义 */
    light_log_entry_t items[LIGHT_LOG_MAX];
} light_log_store_t;

/* RAM 主副本: 所有查询/导出都直接读它, NVS 只做掉电保存 */
static light_log_store_t s_store;
/* NVS 句柄, 仅在 s_nvs_open 为 true 时有意义 */
static nvs_handle_t s_nvs = 0;
/* nvs_open 是否成功; 为 false 时所有写入只留在内存, 掉电即丢 */
static bool s_nvs_open = false;
/* 距上次落盘累计的未持久化条数(到 LL_FLUSH_EVERY 触发一次 flush) */
static uint8_t s_pending = 0;
/* 写路径互斥量(静态分配, 不占堆); light_log_init() 里创建 */
static StaticSemaphore_t s_lock_buf;
static SemaphoreHandle_t s_lock = NULL;
/* 是否有"已记录但尚未落盘"的事件, 及首个此类事件的时间(ms, esp_timer) */
static bool s_dirty = false;
static int64_t s_dirty_ms = 0;

/** @brief 取开机毫秒数(与 esp_timer 同源) */
static int64_t ll_now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

/** @brief 获取写路径互斥量(init 之前调用时退化为不加锁) */
static void ll_lock(void)
{
    if (s_lock)
        xSemaphoreTake(s_lock, portMAX_DELAY);
}

/** @brief 释放写路径互斥量 */
static void ll_unlock(void)
{
    if (s_lock)
        xSemaphoreGive(s_lock);
}

/* 事件类型 -> 中文显示名, 下标即 light_log_type_t */
static const char *const s_type_names[] = {
    [LIGHT_LOG_ON]      = "开灯",
    [LIGHT_LOG_OFF]     = "关灯",
    [LIGHT_LOG_PRESENT] = "有人",
    [LIGHT_LOG_ABSENT]  = "无人",
    [LIGHT_LOG_TIMER_SET] = "定时设置",
};
/* 触发源 -> 中文显示名, 下标即 light_log_src_t(1..6 兼容旧 NVS 数据) */
static const char *const s_src_names[] = {
    [LIGHT_LOG_SRC_UNKNOWN]   = "未知",
    [LIGHT_LOG_SRC_MANUAL]    = "手动触发",
    [LIGHT_LOG_SRC_RADAR]     = "雷达触发",
    [LIGHT_LOG_SRC_PIR]       = "PIR触发",
    [LIGHT_LOG_SRC_TIMER]     = "定时触发",
    [LIGHT_LOG_SRC_COUNTDOWN] = "倒计时触发",
    [LIGHT_LOG_SRC_SCENE]     = "情景触发",
    [LIGHT_LOG_SRC_WEB]       = "网页触发",
    [LIGHT_LOG_SRC_CLI]       = "命令行触发",
    [LIGHT_LOG_SRC_MQTT]      = "MQTT触发",
    [LIGHT_LOG_SRC_BLE]       = "BLE触发",
};
/* 环境光等级 -> 中文显示名, 下标即 light_log_amb_t */
static const char *const s_amb_names[] = {
    [LIGHT_LOG_AMB_UNKNOWN] = "未知",
    [LIGHT_LOG_AMB_DARK]    = "昏暗",
    [LIGHT_LOG_AMB_BRIGHT]  = "明亮",
};

/**
 * @brief 取触发源显示名
 * @param src light_log_src_t 值
 * @return 静态字符串(不可 free); 越界时退化成下标 0 的"未知"
 */
const char *light_log_src_name(uint8_t src)
{
    return src <= LIGHT_LOG_SRC_BLE ? s_src_names[src] : s_src_names[0];
}
/**
 * @brief 取事件类型显示名
 * @param type light_log_type_t 值
 * @return 静态字符串(不可 free); 0(NONE) 与越界值都返回空串 "" (不是"未知")
 */
const char *light_log_type_name(uint8_t type)
{
    return type <= LIGHT_LOG_TIMER_SET && type > 0 ? s_type_names[type] : "";
}
/**
 * @brief 取环境光等级显示名
 * @param amb light_log_amb_t 值
 * @return 静态字符串(不可 free); 越界时退化成下标 0 的"未知"
 */
const char *light_log_amb_name(uint8_t amb)
{
    return amb <= LIGHT_LOG_AMB_BRIGHT ? s_amb_names[amb] : s_amb_names[0];
}

/**
 * @brief 把业务层的触发源英文串映射成 light_log_src_t
 * @param s 触发源字符串, 可为 NULL
 * @return 对应枚举值; NULL 或无法识别时返回 LIGHT_LOG_SRC_UNKNOWN
 * @note 精确匹配(strcmp), 大小写敏感; 只认 "manual/radar/pir/timer/countdown/
 *       scene/web/cli/mqtt/ble" 这 10 个词
 */
uint8_t light_log_src_from_str(const char *s)
{
    if (!s) return LIGHT_LOG_SRC_UNKNOWN;
    if (strcmp(s, "manual") == 0)    return LIGHT_LOG_SRC_MANUAL;
    if (strcmp(s, "radar") == 0)     return LIGHT_LOG_SRC_RADAR;
    if (strcmp(s, "pir") == 0)       return LIGHT_LOG_SRC_PIR;
    if (strcmp(s, "timer") == 0)     return LIGHT_LOG_SRC_TIMER;
    if (strcmp(s, "countdown") == 0) return LIGHT_LOG_SRC_COUNTDOWN;
    if (strcmp(s, "scene") == 0)     return LIGHT_LOG_SRC_SCENE;
    if (strcmp(s, "web") == 0)       return LIGHT_LOG_SRC_WEB;
    if (strcmp(s, "cli") == 0)       return LIGHT_LOG_SRC_CLI;
    if (strcmp(s, "mqtt") == 0)      return LIGHT_LOG_SRC_MQTT;
    if (strcmp(s, "ble") == 0)       return LIGHT_LOG_SRC_BLE;
    return LIGHT_LOG_SRC_UNKNOWN;
}

/**
 * @brief 格式化某条记录的本地日期 YYYY-MM-DD;epoch=0 返回 "----------"
 * @param epoch UTC 秒; 0 = 未对时
 * @param buf   输出缓冲
 * @param len   缓冲长度; "YYYY-MM-DD"+结尾 NUL 共需 11 字节,
 *              len < 11 时只写空串(len > 0 时)并直接返回
 * @note 结果按 localtime_r 的当前 TZ 计算, 依赖 sntp_time_init() 里设置的 "CST-8"
 */
void light_log_date_of(time_t epoch, char *buf, size_t len)
{
    if (len < 11) { if (len) buf[0] = '\0'; return; }
    if (epoch == 0) {
        strcpy(buf, "----------");
        return;
    }
    struct tm tm;
    localtime_r(&epoch, &tm);
    strftime(buf, len, "%Y-%m-%d", &tm);
}

/**
 * @brief 把 "YYYY-MM-DD" 换算成本地当天的起止 UTC epoch
 * @param date  本地日期字符串, 必须能被 "%4d-%2d-%2d" 完整解析
 * @param start 输出当日 00:00:00 的 epoch; 可传 NULL
 * @param end   输出次日 00:00:00 的 epoch(左闭右开, 不是当日 23:59:59); 可传 NULL
 * @return true 成功; false 格式非法/年份越界/mktime 失败
 * @note 年份只接受 2000..2100, 日只粗查 1..31 不查当月天数:
 *       "2026-02-31" 会经 mktime 规整成 3 月 3 日, 仍返回 true
 */
bool light_log_day_range(const char *date, time_t *start, time_t *end)
{
    int y = 0, m = 0, d = 0;
    if (!date || sscanf(date, "%4d-%2d-%2d", &y, &m, &d) != 3 ||
        y < 2000 || y > 2100 || m < 1 || m > 12 || d < 1 || d > 31)
        return false;
    struct tm tm;
    memset(&tm, 0, sizeof(tm));
    tm.tm_year = y - 1900;
    tm.tm_mon  = m - 1;
    tm.tm_mday = d;
    tm.tm_hour = 0;
    tm.tm_min  = 0;
    tm.tm_sec  = 0;
    tm.tm_isdst = -1;
    time_t st = mktime(&tm);
    if (st == (time_t)-1) return false;
    if (start) *start = st;
    if (end)   *end   = st + 86400;
    return true;
}

/**
 * @brief 从 NVS 加载历史日志, 并把环缓冲指向有效状态
 * @note 依赖 nvs_flash_init() 已完成; 内部直接 memset 全局 s_store,
 *       所以必须在任何 light_log_add() 之前调用, 否则先写入的记录会被抹掉。
 * @note NVS 打不开不返回错误, 只是 s_nvs_open=false: 之后退化为纯 RAM 日志。
 * @note 判定"空/损坏"的三个条件: 读失败、blob 长度 != sizeof(s_store)、
 *       count/head 越界; 命中任一条就整块清零并从 0 开始累积。
 */
void light_log_init(void)
{
    memset(&s_store, 0, sizeof(s_store));
    s_pending = 0;
    s_dirty = false;
    if (!s_lock)
        s_lock = xSemaphoreCreateMutexStatic(&s_lock_buf);
    esp_err_t err = nvs_open(LL_NVS_NS, NVS_READWRITE, &s_nvs);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open(%s) failed: %s", LL_NVS_NS, esp_err_to_name(err));
        s_nvs_open = false;
        return;
    }
    s_nvs_open = true;
    size_t blen = sizeof(s_store);
    err = nvs_get_blob(s_nvs, LL_NVS_KEY, &s_store, &blen);
    if (err != ESP_OK || blen != sizeof(s_store) ||
        s_store.count > LIGHT_LOG_MAX || s_store.head >= LIGHT_LOG_MAX) {
        memset(&s_store, 0, sizeof(s_store));
        ESP_LOGI(TAG, "log store empty/invalid, initialized (max=%u)", (unsigned)LIGHT_LOG_MAX);
    } else {
        ESP_LOGI(TAG, "loaded %u light log entries from NVS", (unsigned)s_store.count);
    }
}

/**
 * @brief 把 RAM 环缓冲整块写入 NVS 并 commit(调用方须已持有 ll_lock)
 * @note 先清 s_pending/s_dirty 再落盘: 写失败时这批记录不会重试, 只打一条警告日志
 * @note 整块 blob 的写入+commit 会阻塞当前任务, 不要在中断或高频路径里调用
 */
static void flush_unlocked(void)
{
    s_pending = 0;
    s_dirty = false;
    if (!s_nvs_open)
        return;
    esp_err_t err = nvs_set_blob(s_nvs, LL_NVS_KEY, &s_store, sizeof(s_store));
    if (err == ESP_OK)
        err = nvs_commit(s_nvs);
    if (err != ESP_OK)
        ESP_LOGW(TAG, "flush failed: %s", esp_err_to_name(err));
}

/**
 * @brief 立即把 RAM 环缓冲写入 NVS(强制落盘, 不受延迟合并影响)
 */
void light_log_flush(void)
{
    ll_lock();
    flush_unlocked();
    ll_unlock();
}

/**
 * @brief 延迟合并落盘的驱动: 标脏后满 LL_FLUSH_DEBOUNCE_MS 就落盘一次
 * @note 由占用状态机任务(100ms 周期)调用; 读 s_dirty 无锁快速返回,
 *       真正落盘在锁内进行, 与 light_log_add() 串行
 */
void light_log_poll(void)
{
    if (!s_dirty)
        return;
    int64_t now = ll_now_ms();
    ll_lock();
    if (s_dirty && now - s_dirty_ms >= LL_FLUSH_DEBOUNCE_MS)
        flush_unlocked();
    ll_unlock();
}

/**
 * @brief 清空日志(RAM 环缓冲 + NVS 持久化文件)
 * @note 内部会立刻 flush 一次, 因此 NVS 不可用时只清内存
 */
void light_log_clear(void)
{
    ll_lock();
    memset(&s_store, 0, sizeof(s_store));
    flush_unlocked();
    ll_unlock();
    ESP_LOGI(TAG, "light log cleared");
}

/**
 * @brief 追加一条记录到环缓冲(满后覆盖最旧)
 * @param type     事件类型, 见 light_log_type_t
 * @param src      触发源, 见 light_log_src_t
 * @param amb      环境光等级, 见 light_log_amb_t
 * @param dist_cm  雷达距离(厘米), 内部按 (cm+5)/10 四舍五入成 0.1m 单位存储
 * @param ad_raw   环境光 ADC 原始值 0..4095
 * @param bright   开灯时的有效亮度 0..100 (%)
 * @param pir      当时 PIR 是否同时触发(非 0 都存成 1)
 * @note 开灯/关灯/定时设置不立即写 flash: 标脏后最多延迟 LL_FLUSH_DEBOUNCE_MS(3s)
 *       合并成一次落盘(由 light_log_poll() 驱动, 期间又来事件不重置计时);
 *       未落盘累计满 LL_FLUSH_EVERY(4) 条则当场落盘
 * @note 因此异常掉电最多丢最近 3s 内未落盘的一批事件; 需要立刻持久化(如 CLI)调 light_log_flush()
 * @note dist_cm 传 0 或 >2540cm 时存成 LIGHT_LOG_DIST_UNK(255), 不会被误当 0 距离
 */
void light_log_add(uint8_t type, uint8_t src, uint8_t amb,
                   uint16_t dist_cm, uint16_t ad_raw, uint8_t bright, uint8_t pir)
{
    ll_lock();
    uint8_t idx = (uint8_t)((s_store.head + s_store.count) % LIGHT_LOG_MAX);
    light_log_entry_t *e = &s_store.items[idx];
    memset(e, 0, sizeof(*e));
    time_t now = time(NULL);
    /* SNTP 未对时: system time 从 1970 起,记 0 显示 "--:--:--" */
    e->epoch   = (now > 1700000000) ? (uint32_t)now : 0;
    e->type    = type;
    e->src     = src;
    e->amb     = amb;
    e->dist_dm = (dist_cm == 0 || dist_cm > 2540) ? LIGHT_LOG_DIST_UNK : (uint8_t)((dist_cm + 5) / 10);
    e->ad_raw  = ad_raw;
    e->bright  = bright;
    e->pir     = pir ? 1 : 0;

    if (s_store.count < LIGHT_LOG_MAX) {
        s_store.count++;
    } else {
        s_store.head = (uint8_t)((s_store.head + 1) % LIGHT_LOG_MAX);
    }
    s_pending++;
    /* 关键事件(开/关/定时)标脏等待合并落盘; 计时从首个未落盘事件开始, 不被后续事件顺延 */
    if (type == LIGHT_LOG_ON || type == LIGHT_LOG_OFF || type == LIGHT_LOG_TIMER_SET) {
        if (!s_dirty)
            s_dirty_ms = ll_now_ms();
        s_dirty = true;
    }
    /* 攒满一批(开/关+有人/无人常见组合)直接落盘, 不再等延迟窗口 */
    if (s_pending >= LL_FLUSH_EVERY)
        flush_unlocked();
    ll_unlock();
}

/** @brief 取当前已记录条数(0..LIGHT_LOG_MAX) */
uint16_t light_log_count(void)
{
    return s_store.count;
}

/**
 * @brief 按"最新在前"的顺序读取一条记录
 * @param index 0 = 最新一条; 有效范围 0..light_log_count()-1
 * @param out   输出结构体, 指向调用方内存
 * @return true 读取成功; false out 为 NULL 或 index 越界
 * @note 与 NVS 无关, 只读 RAM; 返回的是值拷贝, 之后被新记录覆盖也不影响 out
 */
bool light_log_get(uint16_t index, light_log_entry_t *out)
{
    if (!out || index >= s_store.count)
        return false;
    /* index=0 最新 */
    uint8_t idx = (uint8_t)((s_store.head + s_store.count - 1 - index) % LIGHT_LOG_MAX);
    *out = s_store.items[idx];
    return true;
}

/**
 * @brief 生成常用事件文案: 开灯（网页触发） / 有人(环境光：昏暗) / 无人
 * @param e   输入记录
 * @param out 输出缓冲
 * @param len 缓冲长度
 * @note 有人/无人两种走专门文案, 其余类型统一为"类型（触发源）", 用全角括号
 */
static void format_event_text(const light_log_entry_t *e, char *out, size_t len)
{
    if (e->type == LIGHT_LOG_PRESENT) {
        snprintf(out, len, "有人(环境光：%s)", light_log_amb_name(e->amb));
    } else if (e->type == LIGHT_LOG_ABSENT) {
        snprintf(out, len, "无人");
    } else {
        snprintf(out, len, "%s（%s）", light_log_type_name(e->type),
                 light_log_src_name(e->src));
    }
}

/**
 * @brief 生成 "HH:MM:SS 事件|HH:MM:SS 事件|..." 的一行摘要(兼容旧 log= 字段)
 * @param out       输出缓冲, 至少 1 字节
 * @param len       缓冲长度; 0 时直接返回
 * @param max_items 最多输出条数; 超过 LIGHT_LOG_MAX 的部分自然被截断
 * @note 最新一条在前; 未对时的记录时间显示 "--:--:--";
 *       缓冲不够时 snprintf 会把"当前这一条"截断后跳出循环, 所以末尾可能
 *       出现半条记录(不会写越界), 想拿完整数据请用 light_log_json()/csv()
 */
void light_log_recent_str(char *out, size_t len, uint16_t max_items)
{
    if (!out || len == 0) return;
    out[0] = '\0';
    size_t pos = 0;
    uint16_t n = max_items < s_store.count ? max_items : s_store.count;
    if (n > LIGHT_LOG_MAX) n = LIGHT_LOG_MAX;
    for (uint16_t i = 0; i < n; i++) {
        light_log_entry_t e;
        if (!light_log_get(i, &e)) break;
        char hhmmss[12] = "--:--:--";
        if (e.epoch) {
            struct tm tm;
            time_t ep = (time_t)e.epoch;
            localtime_r(&ep, &tm);
            strftime(hhmmss, sizeof(hhmmss), "%H:%M:%S", &tm);
        }
        char ev[64];
        format_event_text(&e, ev, sizeof(ev));
        int w = snprintf(out + pos, len - pos, "%s%s %s",
                         pos ? "|" : "", hhmmss, ev);
        if (w <= 0 || (size_t)w >= len - pos) break;
        pos += (size_t)w;
    }
}

/**
 * @brief 判断某条记录是否属于 date(YYYY-MM-DD);date==NULL 表示全部
 * @param e    待判断记录
 * @param date 本地日期字符串; NULL / 空串 / "all" 都视为"不过滤"
 * @return true 属于该日期(或不做过滤)
 * @note 比较的是格式化后的日期字符串, 因此记录时区与查询时区必须同为 CST-8
 */
static bool match_date(const light_log_entry_t *e, const char *date)
{
    if (!date || !*date || strcmp(date, "all") == 0)
        return true;
    char d[12];
    light_log_date_of(e->epoch ? (time_t)e->epoch : 0, d, sizeof(d));
    return strcmp(d, date) == 0;
}

/**
 * @brief 按日期过滤并把记录导出成 csv/json/text 三种格式
 * @param date      本地日期 "YYYY-MM-DD"; NULL = 全部
 * @param out       输出缓冲, 写入 '\0' 结尾
 * @param len       缓冲长度; 0 时返回 0
 * @param max_items 最多导出条数
 * @param fmt       0=csv 1=json 2=text
 * @return 实际写出的记录条数; 空间写满时提前返回已写条数
 * @note index 0 = 最新; 按日期输出时仍保持最新在前(与米家时间轴一致),
 *       一条日期过滤出来的数据可能跨日, 所以 csv 每行都带完整日期列
 * @note 缓冲写满时直接 break: 丢掉的是"更老的"记录, 且最后一条可能被 snprintf
 *       截断(output 仍是合法 C 字符串, 只是末尾那行不完整)
 * @note csv 无表头, 列序为 时间,type,src,amb,dist_dm,dist_cm,ad,bright,pir
 */
static uint16_t emit_day(const char *date, char *out, size_t len, uint16_t max_items,
                         int fmt /* 0=csv 1=json 2=text */)
{
    if (!out || len == 0) return 0;
    out[0] = '\0';
    size_t pos = 0;
    uint16_t emitted = 0;
    if (fmt == 1) {
        int w = snprintf(out, len, "[");
        if (w <= 0 || (size_t)w >= len) return 0;
        pos = (size_t)w;
    }
    for (uint16_t i = 0; i < s_store.count && emitted < max_items; i++) {
        light_log_entry_t e;
        if (!light_log_get(i, &e) || !match_date(&e, date))
            continue;
        char d[12], t[12] = "--:--:--";
        light_log_date_of(e.epoch ? (time_t)e.epoch : 0, d, sizeof(d));
        if (e.epoch) {
            struct tm tm;
            time_t ep = (time_t)e.epoch;
            localtime_r(&ep, &tm);
            strftime(t, sizeof(t), "%H:%M:%S", &tm);
        }
        int dist_cm = (e.dist_dm == LIGHT_LOG_DIST_UNK) ? 0 : (int)e.dist_dm * 10;
        int w = 0;
        if (fmt == 0) {
            w = snprintf(out + pos, len - pos,
                         "%s%s,%u,%u,%u,%u,%d,%u,%u,%u",
                         emitted ? "\n" : "", t,
                         (unsigned)e.type, (unsigned)e.src, (unsigned)e.amb,
                         (unsigned)e.dist_dm, dist_cm, (unsigned)e.ad_raw,
                         (unsigned)e.bright, (unsigned)e.pir);
        } else if (fmt == 1) {
            w = snprintf(out + pos, len - pos,
                         "%s{\"d\":\"%s\",\"t\":\"%s\",\"e\":%u,\"s\":%u,\"a\":%u,"
                         "\"dist\":%d,\"ad\":%u,\"b\":%u,\"pir\":%u}",
                         emitted ? "," : "", d, t,
                         (unsigned)e.type, (unsigned)e.src, (unsigned)e.amb,
                         dist_cm, (unsigned)e.ad_raw, (unsigned)e.bright,
                         (unsigned)e.pir);
        } else {
            char ev[64];
            format_event_text(&e, ev, sizeof(ev));
            char extra[96] = "";
            if (e.type == LIGHT_LOG_ON || e.type == LIGHT_LOG_OFF) {
                snprintf(extra, sizeof(extra), "  ad=%u bright=%u%%",
                         (unsigned)e.ad_raw, (unsigned)e.bright);
            } else if (e.type == LIGHT_LOG_PRESENT) {
                snprintf(extra, sizeof(extra), "  ad=%u 距离=%d.%dm",
                         (unsigned)e.ad_raw, dist_cm / 100, (dist_cm % 100) / 10);
            } else if (e.type == LIGHT_LOG_TIMER_SET) {
                snprintf(extra, sizeof(extra), "  共%u条 开%u/关%u",
                         (unsigned)e.bright,
                         (unsigned)(e.ad_raw >> 8), (unsigned)(e.ad_raw & 0xFF));
            }
            w = snprintf(out + pos, len - pos, "%s%s %s %s%s",
                         emitted ? "\n" : "", d, t, ev, extra);
        }
        if (w <= 0 || (size_t)w >= len - pos)
            break;
        pos += (size_t)w;
        emitted++;
    }
    if (fmt == 1) {
        int w = snprintf(out + pos, len - pos, "]");
        if (w > 0 && (size_t)w < len - pos)
            pos += (size_t)w;
    }
    return emitted;
}

/** @brief 导出指定日期 CSV(时间,type,src,amb,dist_dm,dist_cm,ad,bright,pir) */
uint16_t light_log_csv(const char *date, char *out, size_t len, uint16_t max_items)
{
    return emit_day(date, out, len, max_items, 0);
}
/** @brief 导出指定日期 JSON 数组(短字段名 d/t/e/s/a/dist/ad/b/pir, 便于网页/AI 解析) */
uint16_t light_log_json(const char *date, char *out, size_t len, uint16_t max_items)
{
    return emit_day(date, out, len, max_items, 1);
}
/** @brief 导出指定日期可读中文行(CLI 用, 开/关灯附 ad+bright, 有人附 ad+距离) */
uint16_t light_log_text(const char *date, char *out, size_t len, uint16_t max_items)
{
    return emit_day(date, out, len, max_items, 2);
}

/**
 * @brief 生成 "key=value" 多行统计文本: count/oldest/newest/on/off/present/absent
 * @param out 输出缓冲
 * @param len 缓冲长度; 0 时直接返回
 * @note oldest/newest 是日期不是时间; 全部未对时时两者均为 "----------"
 */
void light_log_stats(char *out, size_t len)
{
    if (!out || len == 0) return;
    uint16_t c_on = 0, c_off = 0, c_pre = 0, c_abs = 0;
    char oldest[12] = "----------", newest[12] = "----------";
    for (uint16_t i = 0; i < s_store.count; i++) {
        light_log_entry_t e;
        if (!light_log_get(i, &e)) break;
        if (i == 0) light_log_date_of(e.epoch ? (time_t)e.epoch : 0, newest, sizeof(newest));
        if (i == s_store.count - 1) light_log_date_of(e.epoch ? (time_t)e.epoch : 0, oldest, sizeof(oldest));
        switch (e.type) {
        case LIGHT_LOG_ON:      c_on++; break;
        case LIGHT_LOG_OFF:     c_off++; break;
        case LIGHT_LOG_PRESENT: c_pre++; break;
        case LIGHT_LOG_ABSENT:  c_abs++; break;
        default: break;
        }
    }
    snprintf(out, len,
             "count=%u\noldest=%s\nnewest=%s\non=%u\noff=%u\npresent=%u\nabsent=%u\n",
             (unsigned)s_store.count, oldest, newest,
             (unsigned)c_on, (unsigned)c_off, (unsigned)c_pre, (unsigned)c_abs);
}
