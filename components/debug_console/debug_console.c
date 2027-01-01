/**
 * @file debug_console.c
 * @brief 串口命令行调试组件(ESP-IDF console 例程移植 + 夜灯业务命令)
 *
 * @par 官方例程来源
 * - examples/system/console/basic/main/console_example_main.c (esp_console REPL)
 * - examples/system/console/advanced/components/cmd_system/cmd_system_common.c
 * - examples/system/console/advanced/components/cmd_nvs/cmd_nvs.c
 *
 * @par 设计约束
 * 所有业务命令统一通过 captive_portal_set() 下发, 与软 AP 网页共享同一套
 * NVS 持久化与 on_data_changed 回调, 避免"串口改了但网页/灯控没同步"。
 * 输出采用 key=value 文本行, 便于 AI 通过串口自动解析。
 *
 * @note REPL 挂在工程已有的 stdio(USB Serial/JTAG) 上, 不额外占用 UART 引脚;
 *       REPL 任务栈只有 6144B, 所以大缓冲一律用 static(见 cmd_state/cmd_log)
 * @note linenoise 已打开 dumb mode, 输出不带 ANSI 转义, 保证 pyserial 可直接解析
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <ctype.h>
#include <time.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_http_client.h"
#include "esp_console.h"
#include "linenoise/linenoise.h"
#include "esp_vfs_dev.h"
#include "cmd_system.h"
#include "cmd_nvs.h"
#include "captive_portal.h"
#include "sensor_radar.h"
#include "light_ctl.h"
#include "sntp_time.h"
#include "light_log.h"
#include "debug_console.h"

/* 由 main/app_main.c 实现: 给接下来的 onoff/pwr_cmd 命令标注真实来源 */
extern void app_main_set_cmd_source(const char *src);

static const char *TAG = "debug_console";
static debug_console_hooks_t s_hooks;
static uint32_t s_nonce = 0; /* 本会话递增 nonce, 首次使用前先对齐 NVS 已存值 */
static bool s_nonce_seeded = false;

/**
 * @brief 取下一个不会与已持久化动作键碰撞的 nonce
 * @return 大于本机全部已存 nonce 的递增值
 * @note 网页侧约定"nonce 值变化 = 触发一次动作", 而 captive_portal_set() 对
 *       "值没变"的写入是完全静默的, 所以 CLI 每次必须给一个不同的数
 * @note 首次调用先读回 pwr_cmd/OTA/校准等全部持久化 nonce 并取最大值;
 *       否则重启后重新从 1 开始, 很容易与某个键上次保存的 1 相同,
 *       导致该命令在重启后的第一次执行被静默忽略
 */
static uint32_t next_nonce(void)
{
    if (!s_nonce_seeded)
    {
        static cp_settings_t saved; /* REPL 栈仅 6144B, 设置快照不放栈上 */
        captive_portal_get_settings(&saved);
        const uint32_t persisted[] = {
            saved.pwr_cmd, saved.cd_start, saved.cd_stop, saved.scene_cmd,
            saved.ota_cmd, saved.cal_cmd, saved.rev_cmd, saved.fac_cmd,
        };
        for (size_t i = 0; i < sizeof(persisted) / sizeof(persisted[0]); i++)
            if (persisted[i] > s_nonce)
                s_nonce = persisted[i];
        s_nonce_seeded = true;
    }
    return ++s_nonce;
}

/* ---------- 通用设置写入 ---------- */
/**
 * @brief 把一个整型设置项以十进制文本写入组件, 并回显 "OK/ERR key=value"
 * @param key 设置项名, 与网页/API 同名(见 cp_apply_field 支持的 key)
 * @param v   数值
 * @note 失败时多打一行 reason=<错误名>, 便于串口侧直接看到越界/未知 key
 * @note 内部走 captive_portal_set(), 所以值真的变化时会落 NVS 并触发 on_data_changed
 */
static void cp_set_num(const char *key, long v)
{
    char buf[32];
    snprintf(buf, sizeof(buf), "%ld", v);
    esp_err_t err = captive_portal_set(key, buf);
    printf("%s %s=%s\n", err == ESP_OK ? "OK" : "ERR", key, buf);
    if (err != ESP_OK)
        printf("  reason=%s\n", esp_err_to_name(err));
}

/**
 * @brief 把一个字符串设置项写入组件, 并回显 "OK/ERR key=value"
 * @param key 设置项名(如 "ssid"/"pwr_cmd"/"tmr_list")
 * @param val 文本值, 不做转义, 直接交给 cp_apply_field 校验
 * @note 回显里的 value 是原文, 输密码时注意串口日志会明文留下
 */
static void cp_set_str(const char *key, const char *val)
{
    esp_err_t err = captive_portal_set(key, val);
    printf("%s %s=%s\n", err == ESP_OK ? "OK" : "ERR", key, val);
    if (err != ESP_OK)
        printf("  reason=%s\n", esp_err_to_name(err));
}

/**
 * @brief 把命令行文本解析成 long 并钳位到 [lo, hi]
 * @param s   输入文本
 * @param lo  下限
 * @param hi  上限
 * @param out 输出值; 越界时写入的是钳位后的边界值
 * @return 0 解析成功; -1 不是完整的十进制数(含空串/带尾巴)
 * @note 越界不报错而是静默钳位: 命令行输 9999 只会得到 hi, 不会提示被改过
 */
static int clamp_int(const char *s, long lo, long hi, long *out)
{
    char *end = NULL;
    long v = strtol(s, &end, 10);
    if (end == s || *end != '\0')
        return -1;
    if (v < lo) v = lo;
    if (v > hi) v = hi;
    *out = v;
    return 0;
}

/* ---------- state: 一次性输出配置 + 运行态(key=value) ---------- */
/**
 * @brief state 命令: 一次性输出全部配置 + 联网状态(带 # BEGIN/END STATE 标记)
 * @param argc 未使用
 * @param argv 未使用
 * @return 0 恒成功
 * @note 末尾会调用 hooks.extra_state 追加业务实时状态(灯态、雷达等);
 *       这块 1536B 缓冲必须是 static, REPL 任务栈只有 6144B
 * @note 所有字段一次性打印, 便于串口侧整块抓取后做断言/回归
 */
static int cmd_state(int argc, char **argv)
{
    (void)argc; (void)argv;
    cp_settings_t s;
    captive_portal_get_settings(&s);
    char tmr[CP_TIMERS_STR_MAX];
    cp_timers_to_str(&s.timers, tmr, sizeof(tmr));
    char sta_ip[16] = "0.0.0.0";
    captive_portal_get_sta_ip(sta_ip, sizeof(sta_ip));

    printf("# BEGIN STATE\n");
    printf("onoff=%u\npwr_cmd=%u\nbright=%u\ncolor_temp=%u\nct_algo=%u\n"
           "fadeon=%u\nfadeoff=%u\nfadetime=%u\ngamma_corr=%u\n"
           "radar_en=%u\npir_en=%u\nradar_sens=%u\nlight_th=%u\nidle_s=%u\n"
           "sens_range=%u\nsens_light_mode=%u\nsens_on_act=%u\nsens_off_act=%u\n"
           "sens_report_en=%u\nsens_quiet_en=%u\nsens_quiet_start=%u\nsens_quiet_end=%u\n"
           "sleep_en=%u\nsleep_start=%u\nsleep_end=%u\nsleep_bright=%u\nsleep_ct=%u\n"
           "bio_en=%u\nbio_strength=%u\nbio_cfg=%s\n"
           "tmr_list=%s\ngeo_lat=%d\ngeo_lon=%d\ncd_min=%u\ncd_action=%u\nscene_presets=%s\nscene_speed=%u\nscene_dur=%u\n"
           "ssid=%s\nsta_connected=%d\nsta_ip=%s\n",
           (unsigned)s.onoff, (unsigned)s.pwr_cmd, (unsigned)s.bright,
           (unsigned)s.color_temp, (unsigned)s.ct_algo, (unsigned)s.fadeon, (unsigned)s.fadeoff,
           (unsigned)s.fadetime, (unsigned)s.gamma_corr,
           (unsigned)s.radar_en, (unsigned)s.pir_en, (unsigned)s.radar_sens,
           (unsigned)s.light_th, (unsigned)s.idle_s,
           (unsigned)s.sens_range, (unsigned)s.sens_light_mode,
           (unsigned)s.sens_on_act, (unsigned)s.sens_off_act,
           (unsigned)s.sens_report_en, (unsigned)s.sens_quiet_en,
           (unsigned)s.sens_quiet_start, (unsigned)s.sens_quiet_end,
           (unsigned)s.sleep_en, (unsigned)s.sleep_start, (unsigned)s.sleep_end,
           (unsigned)s.sleep_bright, (unsigned)s.sleep_ct,
           (unsigned)s.bio_en, (unsigned)s.bio_strength, s.bio_cfg,
           tmr, (int)s.lat_x100, (int)s.lon_x100,
           (unsigned)s.cd_min, (unsigned)s.cd_action,
           s.scene_presets, (unsigned)s.scene_speed, (unsigned)s.scene_dur,
           s.ssid, captive_portal_is_sta_connected() ? 1 : 0, sta_ip);
    if (s_hooks.extra_state)
    {
        static char extra[1536]; /* static: 避开 REPL 任务栈 */
        extra[0] = '\0';
        s_hooks.extra_state(extra, sizeof(extra), s_hooks.ctx);
        printf("%s", extra);
    }
    printf("# END STATE\n");
    return 0;
}

/* ---------- log: 灯光日志(结构化持久化,供网页/AI 调试) ---------- */
/**
 * @brief 把一段多行日志包在 "# BEGIN LOG"/"# END LOG" 之间输出
 * @param s 内容, 可为 NULL 或空串(此时只打标记行)
 * @note 加标记是为了让串口侧(含 AI)能把多行日志当成一个块整体解析
 */
static void log_print_lines(const char *s)
{
    printf("# BEGIN LOG\n");
    if (s && *s)
        printf("%s\n", s);
    printf("# END LOG\n");
}

/**
 * @brief log 命令: 灯光日志的查看/导出/清理
 * @param argc 参数个数
 * @param argv argv[1] 为子命令: list|date|today|json|csv|stats|clear|flush;
 *             json/csv/list 可再跟个数(argv[2]) 限制条数, date 可跟 YYYY-MM-DD
 * @return 0 成功; 1 参数非法或缺少 hooks.event_log
 * @note 8KB 输出缓冲必须是 static: REPL 任务栈只有 6144B, 放栈上必然溢出
 * @note 不带子命令时退化为"最近 12 条事件"(兼容旧脚本), 走 hooks.event_log
 * @note date 非法时直接报错返回(与 HTTP 接口"退化为全部日期"的处理不同)
 */
static int cmd_log(int argc, char **argv)
{
    static char buf[8192]; /* static: REPL 任务栈 6KB, 大缓冲移出栈 */
    const char *sub = (argc >= 2) ? argv[1] : "";

    if (strcmp(sub, "clear") == 0)
    {
        light_log_clear();
        printf("OK log cleared\n");
        return 0;
    }
    if (strcmp(sub, "flush") == 0)
    {
        light_log_flush();
        printf("OK log flushed count=%u\n", (unsigned)light_log_count());
        return 0;
    }
    if (strcmp(sub, "stats") == 0 || strcmp(sub, "count") == 0)
    {
        light_log_stats(buf, sizeof(buf));
        printf("%s", buf);
        return 0;
    }
    if (strcmp(sub, "json") == 0 || strcmp(sub, "csv") == 0)
    {
        uint16_t limit = LIGHT_LOG_MAX;
        if (argc >= 3)
        {
            long v = strtol(argv[2], NULL, 10);
            if (v < 1) v = 1;
            limit = (uint16_t)(v > LIGHT_LOG_MAX ? LIGHT_LOG_MAX : v);
        }
        uint16_t n = (strcmp(sub, "json") == 0)
                     ? light_log_json(NULL, buf, sizeof(buf), limit)
                     : light_log_csv(NULL, buf, sizeof(buf), limit);
        log_print_lines(buf);
        printf("# COUNT=%u\n", (unsigned)n);
        return 0;
    }
    if (strcmp(sub, "date") == 0 || strcmp(sub, "today") == 0)
    {
        char date[16] = "";
        if (strcmp(sub, "today") == 0)
        {
            time_t now = time(NULL);
            light_log_date_of(now, date, sizeof(date));
        }
        else if (argc >= 3)
        {
            snprintf(date, sizeof(date), "%s", argv[2]);
            time_t st, en;
            if (!light_log_day_range(date, &st, &en))
            {
                printf("ERR invalid date '%s' (expect YYYY-MM-DD)\n", date);
                return 1;
            }
        }
        else
        {
            printf("usage: log date YYYY-MM-DD | log today\n");
            return 1;
        }
        light_log_text(date[0] ? date : NULL, buf, sizeof(buf), LIGHT_LOG_MAX);
        printf("# BEGIN LOG date=%s\n", date[0] ? date : "all");
        if (buf[0]) printf("%s\n", buf);
        printf("# END LOG\n");
        return 0;
    }
    if (argc >= 2 && strcmp(sub, "list") == 0)
    {
        uint16_t limit = 20;
        if (argc >= 3)
        {
            long v = strtol(argv[2], NULL, 10);
            if (v < 1) v = 1;
            limit = (uint16_t)(v > LIGHT_LOG_MAX ? LIGHT_LOG_MAX : v);
        }
        light_log_text(NULL, buf, sizeof(buf), limit);
        printf("# BEGIN LOG count=%u\n", (unsigned)light_log_count());
        if (buf[0]) printf("%s\n", buf);
        printf("# END LOG\n");
        return 0;
    }
    /* 无参(兼容旧脚本): 最近 12 条 "HH:MM:SS 事件（来源）" 逐行输出 */
    if (!s_hooks.event_log)
    {
        printf("ERR no event_log hook\n");
        return 1;
    }
    buf[0] = '\0';
    s_hooks.event_log(buf, sizeof(buf), s_hooks.ctx);
    log_print_lines(buf);
    return 0;
}

/* ---------- on / off: 命令行开关灯 ---------- */
/**
 * @brief on 命令: 手动开灯
 * @param argc 未使用
 * @param argv 未使用
 * @return 0 恒成功(写入失败只体现为 ERR 行)
 * @note 顺序有意义: 先 app_main_set_cmd_source("cli") 再写 onoff,
 *       否则应用层会把这次动作误判成网页/定时触发
 * @note 只写 onoff 不够: 必须再送一个变化的 pwr_cmd, 否则值没变不会触发动作
 */
static int cmd_power_on(int argc, char **argv)
{
    (void)argc; (void)argv;
    char nonce[24];
    snprintf(nonce, sizeof(nonce), "%u", (unsigned)next_nonce());
    app_main_set_cmd_source("cli");
    cp_set_num("onoff", 1);
    cp_set_str("pwr_cmd", nonce);
    return 0;
}

/**
 * @brief off 命令: 手动关灯
 * @param argc 未使用
 * @param argv 未使用
 * @return 0 恒成功(写入失败只体现为 ERR 行)
 * @note 与 cmd_power_on 完全对称: 先标来源 cli, 再写 onoff=0 + 新 nonce
 */
static int cmd_power_off(int argc, char **argv)
{
    (void)argc; (void)argv;
    char nonce[24];
    snprintf(nonce, sizeof(nonce), "%u", (unsigned)next_nonce());
    app_main_set_cmd_source("cli");
    cp_set_num("onoff", 0);
    cp_set_str("pwr_cmd", nonce);
    return 0;
}

/* ---------- bright / ct / th / idle / sens / bio ---------- */
/**
 * @brief bright 命令: 设置亮度百分比
 * @param argv[1] 亮度 20..100, 越界钳位; 缺参或非数字时打印用法
 * @return 0 成功; 1 参数非法
 * @note 下限 20 与 cp_apply_field、NVS 旧配置迁移里的 20 下限保持一致,
 *       所以命令行输 1 会静默变成 20
 */
static int cmd_bright(int argc, char **argv)
{
    long v;
    if (argc < 2 || clamp_int(argv[1], 20, 100, &v) != 0)
    {
        printf("usage: bright <20..100>\n");
        return 1;
    }
    cp_set_num("bright", v);
    return 0;
}

/**
 * @brief ct 命令: 设置色温
 * @param argv[1] 0=最暖 .. 100=最冷, 越界钳位
 * @return 0 成功; 1 参数非法
 * @note 对应设置项是 color_temp(注意 key 名与命令名不同)
 */
static int cmd_ct(int argc, char **argv)
{
    long v;
    if (argc < 2 || clamp_int(argv[1], 0, 100, &v) != 0)
    {
        printf("usage: ct <0..100>  (0=warm 100=cool)\n");
        return 1;
    }
    cp_set_num("color_temp", v);
    return 0;
}

/**
 * @brief th 命令: 设置环境光阈值(light_th)
 * @param argv[1] AD 原始值 0..4095(低于该值才算"够暗"), 越界钳位
 * @return 0 成功; 1 参数非法
 * @note 这是 ADC 原始值, 不是 lux; 旧固件的 lux 值已由 cp_cfg_load 换算过一次
 */
static int cmd_th(int argc, char **argv)
{
    long v;
    if (argc < 2 || clamp_int(argv[1], 0, 4095, &v) != 0)
    {
        printf("usage: th <0..4095>  (AD raw threshold)\n");
        return 1;
    }
    cp_set_num("light_th", v);
    return 0;
}

/**
 * @brief idle 命令: 设置无人自动关灯延迟(idle_s)
 * @param argv[1] 秒 5..600, 越界钳位
 * @return 0 成功; 1 参数非法
 */
static int cmd_idle(int argc, char **argv)
{
    long v;
    if (argc < 2 || clamp_int(argv[1], 5, 600, &v) != 0)
    {
        printf("usage: idle <5..600>  (seconds)\n");
        return 1;
    }
    cp_set_num("idle_s", v);
    return 0;
}

/**
 * @brief sens 命令: 设置雷达灵敏度(radar_sens)
 * @param argv[1] 0..100, 越界钳位
 * @return 0 成功; 1 参数非法
 * @note 走 captive_portal_set → on_data_changed → 立即按基准缩放并下发 16 门阈值,
 *       同时落 NVS; 50=出厂基准, 越小越迟钝, 越大越灵敏
 */
static int cmd_sens(int argc, char **argv)
{
    long v;
    if (argc < 2 || clamp_int(argv[1], 0, 100, &v) != 0)
    {
        printf("usage: sens <0..100>  (50=base, applies to 16 LD2420 gates)\n");
        return 1;
    }
    cp_set_num("radar_sens", v);
    return 0;
}

/**
 * @brief cfg 命令: 通用写入任意 captive_portal 设置键(AI 串口调试/自动化测试用)
 * @param argv[1] 键名(如 sens_range / sens_light_mode / bio_cfg / scene_presets)
 * @param argv[2] 字符串值
 */
static int cmd_cfg(int argc, char **argv)
{
    if (argc < 3)
    {
        printf("usage: cfg <key> <value>\n");
        return 1;
    }
    esp_err_t err = captive_portal_set(argv[1], argv[2]);
    printf("%s cfg %s=%s\n", (err == ESP_OK) ? "OK" : "ERR", argv[1], argv[2]);
    return (err == ESP_OK) ? 0 : 1;
}

/**
 * @brief radar 命令: 使能/关闭毫米波雷达(LD2420)
 * @param argv[1] 0=关 1=开
 * @return 0 成功; 1 参数非法
 */
static int cmd_radar(int argc, char **argv)
{
    long v;
    if (argc < 2 || clamp_int(argv[1], 0, 1, &v) != 0)
    {
        printf("usage: radar <0|1>\n");
        return 1;
    }
    cp_set_num("radar_en", v);
    return 0;
}

/**
 * @brief pir 命令: 使能/关闭热释电 PIR
 * @param argv[1] 0=关 1=开
 * @return 0 成功; 1 参数非法
 */
static int cmd_pir(int argc, char **argv)
{
    long v;
    if (argc < 2 || clamp_int(argv[1], 0, 1, &v) != 0)
    {
        printf("usage: pir <0|1>\n");
        return 1;
    }
    cp_set_num("pir_en", v);
    return 0;
}

/**
 * @brief bio 命令: 开关生物节律并可选设置强度
 * @param argc 2..3
 * @param argv argv[1]=0|1 开关; argv[2](可选)=强度 0..100
 * @return 0 成功; 1 参数非法
 * @note 代码顺序是先写 bio_strength 再写 bio_en, 两次写入都会各自触发一次
 *       on_data_changed, 所以应用层可能连续收到两帧状态
 */
static int cmd_bio(int argc, char **argv)
{
    long en, strength = -1;
    if (argc < 2 || clamp_int(argv[1], 0, 1, &en) != 0)
    {
        printf("usage: bio <0|1> [strength 0..100]\n");
        return 1;
    }
    if (argc >= 3 && clamp_int(argv[2], 0, 100, &strength) != 0)
    {
        printf("usage: bio <0|1> [strength 0..100]\n");
        return 1;
    }
    if (strength >= 0)
        cp_set_num("bio_strength", strength);
    cp_set_num("bio_en", en);
    return 0;
}

/* ---------- now / geo: 对时、日出日落与经纬度 ---------- */
/**
 * @brief now 命令: 输出对时状态、本地时间、星期与今日日出/日落
 * @param argc 未使用
 * @param argv 未使用
 * @return 0 恒成功
 * @note 未对时时打印 "--" 占位, 因为此时本地时间与日出日落都不可信
 * @note 结尾与 cmd_state 一样带 # BEGIN/END NOW 标记, 便于整块解析
 */
static int cmd_now(int argc, char **argv)
{
    (void)argc; (void)argv;
    int synced = sntp_time_synced() ? 1 : 0;
    char ts[24] = "--";
    char wday[8] = "--";
    static const char *const WD[7] = { "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat" };
    if (synced)
    {
        time_t now = sntp_time_now();
        struct tm tm;
        localtime_r(&now, &tm);
        strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm);
        snprintf(wday, sizeof(wday), "%s", WD[tm.tm_wday % 7]);
    }
    cp_settings_t s;
    captive_portal_get_settings(&s);
    int rise = -1, set = -1;
    if (synced)
        light_ctl_sun_events(sntp_time_now(), &rise, &set);
    printf("# BEGIN NOW\n");
    printf("time_synced=%d\ntime=%s\nweekday=%s\n", synced, ts, wday);
    printf("geo_lat=%d\ngeo_lon=%d\n", (int)s.lat_x100, (int)s.lon_x100);
    if (rise >= 0)
        printf("sunrise=%02d:%02d\nsunset=%02d:%02d\n", rise / 60, rise % 60, set / 60, set % 60);
    else
        printf("sunrise=--:--\nsunset=--:--\n");
    printf("# END NOW\n");
    return 0;
}

/**
 * @brief geo 命令: 设置经纬度并立刻回显 now 信息
 * @param argc 3
 * @param argv argv[1]=纬度x100(-9000..9000), argv[2]=经度x100(-18000..18000)
 * @return 0 成功(等于 cmd_now() 的返回值); 1 参数非法
 * @note 用 x100 整数传输避免浮点解析; 例: geo 3990 11640 = 北京
 * @note 经纬度只影响日出日落计算, 需要 SNTP 对时后才生效
 */
static int cmd_geo(int argc, char **argv)
{
    long lat, lon;
    if (argc < 3 || clamp_int(argv[1], -9000, 9000, &lat) != 0 ||
        clamp_int(argv[2], -18000, 18000, &lon) != 0)
    {
        printf("usage: geo <lat*100> <lon*100>  (e.g. geo 3990 11640 = Beijing)\n");
        return 1;
    }
    cp_set_num("geo_lat", lat);
    cp_set_num("geo_lon", lon);
    return cmd_now(0, NULL);
}

/* ---------- timer: 米家风格 定点/时段/日出日落 定时 ---------- */
/**
 * @brief 解析 "HH:MM" 为当日分钟数
 * @param s      输入, 不要求补零(如 "8:5")
 * @param minute 输出 0..1439
 * @return 0 成功; -1 格式非法或时/分越界
 */
static int parse_hhmm(const char *s, int *minute)
{
    int hh, mm;
    if (sscanf(s, "%d:%d", &hh, &mm) != 2 || hh < 0 || hh > 23 || mm < 0 || mm > 59)
        return -1;
    *minute = hh * 60 + mm;
    return 0;
}

/* 解析日出/日落锚点: "rise[±N]" / "set[±N]" / "HH:MM" */
/**
 * @brief 解析定时锚点 "rise[±N]" / "set[±N]" / "HH:MM" 并写入任务项
 * @param s  输入文本
 * @param it 输出: 只写 sun_ref / sun_offset / minute / minute2
 * @return 0 成功; -1 格式非法或偏移超出 ±120 分钟
 * @note 固定时刻分支会把 minute2 也设为同一个值, 避免结构体里残留旧的结束时刻
 */
static int parse_anchor(const char *s, cp_timer_item_t *it)
{
    int off = 0;
    if (strncmp(s, "rise", 4) == 0 || strncmp(s, "set", 3) == 0)
    {
        bool rise = (s[0] == 'r');
        const char *p = s + (rise ? 4 : 3);
        if (*p == '+' || *p == '-')
        {
            char *end = NULL;
            long v = strtol(p, &end, 10);
            if (end == p || *end != '\0' || v < -120 || v > 120)
                return -1;
            off = (int)v;
        }
        else if (*p != '\0')
            return -1;
        it->sun_ref = rise ? CP_SUN_RISE : CP_SUN_SET;
        it->sun_offset = (int8_t)off;
        it->minute = 0;
        it->minute2 = 0;
        return 0;
    }
    int m;
    if (parse_hhmm(s, &m) != 0)
        return -1;
    it->sun_ref = CP_SUN_NONE;
    it->sun_offset = 0;
    it->minute = (uint16_t)m;
    it->minute2 = (uint16_t)m;
    return 0;
}

/**
 * @brief 解析开/关动作文本
 * @param s "on"/"1" 或 "off"/"0"
 * @return 1 开灯; 0 关灯; -1 无法识别
 */
static int parse_action(const char *s)
{
    if (strcmp(s, "on") == 0 || strcmp(s, "1") == 0) return 1;
    if (strcmp(s, "off") == 0 || strcmp(s, "0") == 0) return 0;
    return -1;
}

/**
 * @brief 把整份定时列表序列化后经 captive_portal_set("tmr_list") 保存
 * @param list 待保存的列表
 * @note 走 tmr_list 通道(而不是直接写 NVS), 保证网页/CLI/业务回调看到的是同一份数据,
 *       并且会触发一次 on_data_changed
 * @note 返回值被丢弃: 保存失败只会在串口出现 "ERR tmr_list=..." 一行
 */
static void save_timers(cp_timer_list_t *list)
{
    char str[CP_TIMERS_STR_MAX];
    cp_timers_to_str(list, str, sizeof(str));
    cp_set_str("tmr_list", str);
}

/**
 * @brief 打印一条定时任务(定点或时段), 供命令行自查
 * @param i  从 0 开始的数组下标, 显示时打印成 i+1
 * @param it 任务项
 * @note 起始时刻按 sun_ref 分情况显示: rise±N / set±N / DAY(rise->set) /
 *       NIGHT(set->rise) / HH:MM
 */
static void print_timer(int i, const cp_timer_item_t *it)
{
    char start[24] = "--:--", end[24] = "--:--";
    if (it->sun_ref == CP_SUN_RISE)
        snprintf(start, sizeof(start), "rise%+d", (int)it->sun_offset);
    else if (it->sun_ref == CP_SUN_SET)
        snprintf(start, sizeof(start), "set%+d", (int)it->sun_offset);
    else if (it->sun_ref == CP_SUN_DAY)
        snprintf(start, sizeof(start), "DAY(rise->set)");
    else if (it->sun_ref == CP_SUN_NIGHT)
        snprintf(start, sizeof(start), "NIGHT(set->rise)");
    else
        snprintf(start, sizeof(start), "%02u:%02u",
                 (unsigned)(it->minute / 60), (unsigned)(it->minute % 60));
    snprintf(end, sizeof(end), "%02u:%02u",
             (unsigned)(it->minute2 / 60), (unsigned)(it->minute2 % 60));
    if (it->kind == CP_TIMER_POINT)
        printf("  #%d en=%u POINT %s -> %s days=0x%02x sun=%u off=%d\n", i + 1,
               (unsigned)it->enable, start, it->action ? "ON" : "OFF",
               (unsigned)it->days, (unsigned)it->sun_ref, (int)it->sun_offset);
    else
        printf("  #%d en=%u RANGE %s..%s %s->%s days=0x%02x sun=%u stage=%u\n", i + 1,
               (unsigned)it->enable, start, end,
               it->action ? "ON" : "OFF", it->act_end ? "ON" : "OFF",
               (unsigned)it->days, (unsigned)it->sun_ref, (unsigned)it->stage);
}

/* 未来 3 天内的即将触发事件(按时间升序, 便于命令行验证定时逻辑) */
typedef struct {
    int64_t epoch_min;
    int idx;
    int kind; /* 0=定点 1=时段开始 2=时段结束 */
    int action;
} timer_event_t;

/**
 * @brief qsort 比较函数: 按 epoch_min 升序
 * @note 用 < / > 三态返回而不是相减, 避免 int64 差值溢出
 */
static int cmp_event(const void *a, const void *b)
{
    const timer_event_t *x = (const timer_event_t *)a;
    const timer_event_t *y = (const timer_event_t *)b;
    return (x->epoch_min < y->epoch_min) ? -1 : (x->epoch_min > y->epoch_min) ? 1 : 0;
}

/**
 * @brief 算出某条定时任务在"指定这一天"的实际起止分钟(含日出日落换算)
 * @param it    任务项
 * @param rise  当日日出(当日分钟)
 * @param set   当日日落(当日分钟)
 * @param st    输出: 开始分钟, 已钳位到 0..1439
 * @param en    输出: 结束分钟, 已钳位到 0..1439
 * @param cross 输出: true 表示该时段跨越午夜(夜段, 或结束早于开始)
 * @note 日出/日落加偏移后可能落到前一天或后一天, 所以必须钳位
 * @note "白天"= 日出到日落; "夜晚"= 日落到次日日出(因此必然 cross)
 */
static void window_fast(const cp_timer_item_t *it, int rise, int set,
                        int *st, int *en, bool *cross)
{
    *st = it->minute;
    *en = it->minute2;
    *cross = false;
    switch (it->sun_ref) {
    case CP_SUN_RISE:  *st = rise + it->sun_offset; break;
    case CP_SUN_SET:   *st = set  + it->sun_offset; break;
    case CP_SUN_DAY:   *st = rise; *en = set; break;
    case CP_SUN_NIGHT: *st = set;  *en = rise; *cross = true; break;
    default: break;
    }
    if (it->kind == CP_TIMER_RANGE && *en < *st) *cross = true;
    if (*st < 0) *st = 0; else if (*st > 1439) *st = 1439;
    if (*en < 0) *en = 0; else if (*en > 1439) *en = 1439;
}

/**
 * @brief 把 days 位图转成人类可读的重复描述
 * @param days 位图(bit0=周一 .. bit6=周日)
 * @param out  输出缓冲
 * @param n    缓冲长度
 * @note 特例: 0=once, 0x7F=everyday, 31=weekday, 96=weekend, 其余逐位拼 MTWTFSS
 */
static void day_bit_str(uint8_t days, char *out, size_t n)
{
    if (days == 0) { snprintf(out, n, "once"); return; }
    if (days == 0x7F) { snprintf(out, n, "everyday"); return; }
    if (days == 31) { snprintf(out, n, "weekday"); return; }
    if (days == 96) { snprintf(out, n, "weekend"); return; }
    static const char *const CH = "MTWTFSS";
    char *p = out;
    for (int b = 0; b < 7; b++)
        if (days & (1 << b)) *p++ = CH[b];
    *p = '\0';
}

/**
 * @brief timer next: 列出未来 3 天内最近的 8 个定时触发点(按时间升序)
 * @return 0 成功; 1 未对时(此时"现在"和日出日落都不成立, 无法算触发点)
 * @note 每天的日出/日落都重新算一次, 因为它随日期漂移
 * @note 跨午夜时段用"昨天的星期位"(bit_yest)匹配, 否则夜段在次日 0 点后会被漏掉
 * @note 事件数组按 CP_MAX_TIMERS * 2(开始/结束) * 3(天) 预留大小
 * @note 只在未来侧的判断上比较 cur_min, 因此已过去的事件不会重复列出
 */
static int cmd_timer_next(void)
{
    if (!sntp_time_synced())
    {
        printf("ERR time not synced (wait for SNTP; check 'now')\n");
        return 1;
    }
    cp_settings_t s;
    captive_portal_get_settings(&s);
    time_t now = sntp_time_now();
    struct tm tm;
    localtime_r(&now, &tm);
    int64_t cur_min = now / 60;
    time_t base_day = now - (tm.tm_hour * 3600 + tm.tm_min * 60 + tm.tm_sec);
    timer_event_t ev[CP_MAX_TIMERS * 2 * 3];
    int n = 0;
    for (int d = 0; d < 3 && n < (int)(sizeof(ev) / sizeof(ev[0])); d++)
    {
        time_t day_ts = base_day + d * 86400;
        int64_t day_min = day_ts / 60;
        int rise, set;
        light_ctl_sun_events(day_ts, &rise, &set);
        struct tm dtm;
        localtime_r(&day_ts, &dtm);
        uint8_t bit_today = (uint8_t)((dtm.tm_wday + 6) % 7);
        struct tm ytm;
        localtime_r(&day_ts - 86400, &ytm);
        uint8_t bit_yest = (uint8_t)((ytm.tm_wday + 6) % 7);
        for (int i = 0; i < s.timers.count && i < CP_MAX_TIMERS; i++)
        {
            const cp_timer_item_t *it = &s.timers.items[i];
            if (!it->enable) continue;
            int st, en;
            bool cross;
            window_fast(it, rise, set, &st, &en, &cross);
            int64_t m_start = day_min + st;
            int64_t m_end   = day_min + en;
            if (m_start > cur_min && (!it->days || (it->days & (1u << bit_today))))
            {
                ev[n++] = (timer_event_t){ m_start, i + 1,
                    it->kind == CP_TIMER_POINT ? 0 : 1,
                    it->kind == CP_TIMER_POINT ? it->action : it->action };
            }
            if (it->kind == CP_TIMER_RANGE && m_end > cur_min &&
                (!it->days || (it->days & (1u << (cross ? bit_yest : bit_today)))))
            {
                ev[n++] = (timer_event_t){ m_end, i + 1, 2, it->act_end };
            }
        }
    }
    qsort(ev, n, sizeof(ev[0]), cmp_event);
    printf("upcoming=%d\n", n > 8 ? 8 : n);
    for (int k = 0; k < n && k < 8; k++)
    {
        struct tm etm;
        time_t ett = (time_t)(ev[k].epoch_min * 60);
        localtime_r(&ett, &etm);
        char rep[16], dstr[16];
        strftime(dstr, sizeof(dstr), "%m-%d %H:%M", &etm);
        day_bit_str(s.timers.items[ev[k].idx - 1].days, rep, sizeof(rep));
        printf("  %s (#%d %s %s rep=%s)\n", dstr,
               ev[k].idx, ev[k].kind == 0 ? "POINT" : (ev[k].kind == 1 ? "START" : "END"),
               ev[k].action ? "ON" : "OFF", rep);
    }
    return 0;
}

/**
 * @brief timer 命令: 米家风格定时任务的增删改查
 * @param argc 参数个数
 * @param argv 子命令: list|next|clear|set|point|range|day|night|del|en|dis
 * @return 0 成功; 1 参数非法、列表已满或 tmr_list 格式错误
 * @note 所有修改都是"先改 s.timers 的副本, 再 save_timers() 整份下发",
 *       没有逐条增量写, 因此任何一次修改都是原子的
 * @note 参数不足时统一 goto usage 打印完整帮助, 不单独提示
 * @note days 位图: 0=单次, 127=每天, 31=工作日, 96=周末, 其余为自定义位
 */
static int cmd_timer(int argc, char **argv)
{
    cp_settings_t s;
    captive_portal_get_settings(&s);
    char tmr[CP_TIMERS_STR_MAX];
    cp_timers_to_str(&s.timers, tmr, sizeof(tmr));

    if (argc < 2 || strcmp(argv[1], "list") == 0)
    {
        printf("count=%u\ntmr_list=%s\n", (unsigned)s.timers.count, tmr);
        for (int i = 0; i < s.timers.count; i++)
            print_timer(i, &s.timers.items[i]);
        return 0;
    }
    if (strcmp(argv[1], "next") == 0)
        return cmd_timer_next();
    if (strcmp(argv[1], "clear") == 0)
    {
        cp_set_str("tmr_list", "");
        return 0;
    }
    if (strcmp(argv[1], "set") == 0 && argc >= 3)
    {
        cp_timer_list_t tmp;
        if (!cp_timers_from_str(argv[2], &tmp))
        {
            printf("ERR invalid tmr_list (format: v2:en,kind,act,act2,min,min2,days,sun,off,stage;...)\n");
            return 1;
        }
        cp_set_str("tmr_list", argv[2]);
        return 0;
    }
    if (s.timers.count >= CP_MAX_TIMERS &&
        (strcmp(argv[1], "add") == 0 || strcmp(argv[1], "point") == 0 ||
         strcmp(argv[1], "range") == 0 || strcmp(argv[1], "day") == 0 ||
         strcmp(argv[1], "night") == 0))
    {
        printf("ERR timer full (max %d)\n", CP_MAX_TIMERS);
        return 1;
    }
    /* 定点: timer point <on|off> <HH:MM|rise[±M]|set[±M]> <days> */
    if ((strcmp(argv[1], "add") == 0 || strcmp(argv[1], "point") == 0) && argc >= 5)
    {
        int act = parse_action(argv[2]);
        long days;
        if (act < 0 || clamp_int(argv[4], 0, 127, &days) != 0)
            goto usage;
        cp_timer_item_t *it = &s.timers.items[s.timers.count];
        memset(it, 0, sizeof(*it));
        it->enable = 1;
        it->kind = CP_TIMER_POINT;
        it->action = (uint8_t)act;
        it->days = (uint8_t)days;
        if (parse_anchor(argv[3], it) != 0)
            goto usage;
        s.timers.count++;
        save_timers(&s.timers);
        return 0;
    }
    /* 时段: timer range <on|off> <HH:MM> <on|off> <HH:MM> <days> */
    if (strcmp(argv[1], "range") == 0 && argc >= 7)
    {
        int a1 = parse_action(argv[2]), a2 = parse_action(argv[4]);
        long days;
        if (a1 < 0 || a2 < 0 || clamp_int(argv[6], 0, 127, &days) != 0)
            goto usage;
        cp_timer_item_t *it = &s.timers.items[s.timers.count];
        int m1, m2;
        if (parse_hhmm(argv[3], &m1) != 0 || parse_hhmm(argv[5], &m2) != 0)
            goto usage;
        memset(it, 0, sizeof(*it));
        it->minute = (uint16_t)m1;
        it->minute2 = (uint16_t)m2;
        it->enable = 1;
        it->kind = CP_TIMER_RANGE;
        it->action = (uint8_t)a1;
        it->act_end = (uint8_t)a2;
        it->days = (uint8_t)days;
        s.timers.count++;
        save_timers(&s.timers);
        return 0;
    }
    /* 白天/夜晚: timer day|night <开始动作> <结束动作> <days> */
    if ((strcmp(argv[1], "day") == 0 || strcmp(argv[1], "night") == 0) && argc >= 5)
    {
        int a1 = parse_action(argv[2]), a2 = parse_action(argv[3]);
        long days;
        if (a1 < 0 || a2 < 0 || clamp_int(argv[4], 0, 127, &days) != 0)
            goto usage;
        cp_timer_item_t *it = &s.timers.items[s.timers.count];
        memset(it, 0, sizeof(*it));
        it->enable = 1;
        it->kind = CP_TIMER_RANGE;
        it->action = (uint8_t)a1;
        it->act_end = (uint8_t)a2;
        it->days = (uint8_t)days;
        it->sun_ref = (argv[1][0] == 'd') ? CP_SUN_DAY : CP_SUN_NIGHT;
        s.timers.count++;
        save_timers(&s.timers);
        return 0;
    }
    /* 删除/使能/停用: timer del|en|dis <1..16> */
    if ((strcmp(argv[1], "del") == 0 || strcmp(argv[1], "rm") == 0 ||
         strcmp(argv[1], "en") == 0 || strcmp(argv[1], "dis") == 0) && argc >= 3)
    {
        long idx;
        if (clamp_int(argv[2], 1, CP_MAX_TIMERS, &idx) != 0 || idx > s.timers.count)
        {
            printf("ERR index out of range (1..%u)\n", (unsigned)s.timers.count);
            return 1;
        }
        if (strcmp(argv[1], "del") == 0 || strcmp(argv[1], "rm") == 0)
        {
            cp_timer_list_t tmp = s.timers;
            memmove(&tmp.items[idx - 1], &tmp.items[idx],
                    (tmp.count - idx) * sizeof(cp_timer_item_t));
            tmp.count--;
            save_timers(&tmp);
        }
        else
        {
            s.timers.items[idx - 1].enable = (argv[1][0] == 'e') ? 1 : 0;
            save_timers(&s.timers);
        }
        return 0;
    }
usage:
    printf("usage:\n");
    printf("  timer [list|next|clear]\n");
    printf("  timer set <v2:en,kind,act,act2,min,min2,days,sun,off,stage;...>\n");
    printf("  timer point <on|off> <HH:MM|rise[+-M]|set[+-M]> <days>\n");
    printf("  timer range <start_act> <HH:MM> <end_act> <HH:MM> <days>\n");
    printf("  timer day|night <start_act> <end_act> <days>\n");
    printf("  timer del|en|dis <1..16>\n");
    printf("  days: 0=once, 127=everyday, 31=weekday, 96=weekend, bitmask=custom\n");
    return 1;
}

/* ---------- cd: 倒计时 ---------- */
/**
 * @brief cd 命令: 倒计时(到点开灯/关灯)
 * @param argc 参数个数
 * @param argv "cd <1..1440 分钟> <0=关|1=开>" 或 "cd stop"
 * @return 0 成功; 1 参数非法
 * @note 启动与取消都靠 nonce(cd_start / cd_stop)值变化触发, 不需要对时
 * @note "cd stop" 分支不校验额外参数, 写了也会被忽略
 */
static int cmd_cd(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "stop") == 0)
    {
        char nonce[24];
        snprintf(nonce, sizeof(nonce), "%u", (unsigned)next_nonce());
        cp_set_str("cd_stop", nonce);
        return 0;
    }
    long min, act;
    if (argc < 3 || clamp_int(argv[1], 1, 1440, &min) != 0 ||
        clamp_int(argv[2], 0, 1, &act) != 0)
    {
        printf("usage: cd <1..1440 min> <0=off|1=on> | cd stop\n");
        return 1;
    }
    char nonce[24];
    snprintf(nonce, sizeof(nonce), "%u", (unsigned)next_nonce());
    cp_set_num("cd_min", min);
    cp_set_num("cd_action", act);
    cp_set_str("cd_start", nonce);
    return 0;
}

/* ---------- scene: 情景模式 ---------- */
/**
 * @brief scene 命令: 启动或退出情景动画
 * @param argv[1] 场景编号 0..8(0=退出)
 * @return 0 成功; 1 参数非法
 * @note scene_id 只是给应用层看的编号; 真正触发动作的是 scene_cmd 的 nonce 变化,
 *       所以重复设置同一个 id 也能重新启动同一场景
 */
static int cmd_scene(int argc, char **argv)
{
    long id;
    if (argc < 2 || clamp_int(argv[1], 0, 8, &id) != 0)
    {
        printf("usage: scene <0..8>  (0=exit)\n");
        return 1;
    }
    char nonce[24];
    snprintf(nonce, sizeof(nonce), "%u", (unsigned)next_nonce());
    cp_set_num("scene_id", id);
    cp_set_str("scene_cmd", nonce);
    return 0;
}

/* ---------- cal: 雷达校准/撤销/恢复出厂 ---------- */
/**
 * @brief cal 命令: 雷达底噪校准 / 撤销校准 / 恢复出厂
 * @param argc 参数个数
 * @param argv "start [5..120]" 采集秒数 | "undo" | "factory"
 * @return 0 成功; 1 参数非法
 * @note 三个动作各用一个独立 nonce(cal_cmd / rev_cmd / fac_cmd),
 *       这样应用层能区分"用户点的是哪个按钮", 而不是只看一个命令字
 */
static int cmd_cal(int argc, char **argv)
{
    if (argc < 2)
    {
        printf("usage: cal <start [5..120]|undo|factory>\n");
        return 1;
    }
    char nonce[24];
    snprintf(nonce, sizeof(nonce), "%u", (unsigned)next_nonce());
    if (strcmp(argv[1], "start") == 0)
    {
        long sec = 30;
        if (argc >= 3 && clamp_int(argv[2], 5, 120, &sec) != 0)
        {
            printf("usage: cal start [5..120]\n");
            return 1;
        }
        cp_set_num("cal_sec", sec);
        cp_set_str("cal_cmd", nonce);
    }
    else if (strcmp(argv[1], "undo") == 0)
        cp_set_str("rev_cmd", nonce);
    else if (strcmp(argv[1], "factory") == 0)
        cp_set_str("fac_cmd", nonce);
    else
    {
        printf("usage: cal <start [5..120]|undo|factory>\n");
        return 1;
    }
    return 0;
}

/* ---------- ota: HTTP 升级 ---------- */
/**
 * @brief ota 命令: 触发 HTTP 固件升级
 * @param argv[1] 固件 URL, 必须以 http 开头且长度 > 8
 * @return 0 已下发; 1 URL 非法
 * @note 本命令只写 ota_url + ota_cmd, 下载/校验/切分区/重启全部由 ota_update 组件完成
 * @note 长度校验 8 只是粗筛, 不校验 URL 是否可访问
 */
static int cmd_ota(int argc, char **argv)
{
    if (argc < 2 || strlen(argv[1]) < 8 || strncmp(argv[1], "http", 4) != 0)
    {
        printf("usage: ota <http://.../night_light.bin>\n");
        return 1;
    }
    char nonce[24];
    snprintf(nonce, sizeof(nonce), "%u", (unsigned)next_nonce());
    cp_set_str("ota_url", argv[1]);
    cp_set_str("ota_cmd", nonce);
    return 0;
}

/* ---------- wifi: 联网状态 ---------- */
/**
 * @brief wifi 命令: 输出 STA 联网状态块(# BEGIN WIFI .. # END WIFI)
 * @param argc 未使用
 * @param argv 未使用
 * @return 0 恒成功
 * @note 只读: ssid 是"目标路由器名", 不代表已经连上; 以 sta_connected 为准
 */
static int cmd_wifi(int argc, char **argv)
{
    (void)argc; (void)argv;
    cp_settings_t s;
    captive_portal_get_settings(&s);
    char sta_ip[16] = "0.0.0.0";
    captive_portal_get_sta_ip(sta_ip, sizeof(sta_ip));
    printf("# BEGIN WIFI\n");
    printf("sta_connected=%d\nsta_ip=%s\nssid=%s\n",
           captive_portal_is_sta_connected() ? 1 : 0, sta_ip, s.ssid);
    printf("# END WIFI\n");
    return 0;
}

/* ---------- webcheck: 本机回环自检 SoftAP 页面服务(不依赖 STA 信号) ---------- */
/**
 * @brief webcheck 命令: 用本机回环自检 SoftAP 的 HTTP 服务(不依赖 STA 信号)
 * @param argc 未使用
 * @param argv 未使用
 * @return 0 恒成功(单条请求失败只体现为 err= 行)
 * @note 两条路径各测一次: "/" gzip、"/api/state" identity; 最后一条 gz=0 是对照组
 * @note 首字节 head 可以验证压缩是否生效: gzip 应为 1f8b
 * @note 每条请求超时 5s 且关闭自动重定向, 避免被 302 带到别的地址而误判为通过
 */
static int cmd_webcheck(int argc, char **argv)
{
    (void)argc; (void)argv;
    /* 本机回环只测 gzip 首页(11.6KB): 片上同时充当客户端与服务端,
     * 若再收 37.5KB 原文会瞬间吃掉两倍堆导致自检自身 OOM(真实手机不受影响) */
    const char *paths[] = {"/", "/api/state", "/api/state"};
    const int gzs[] = {1, 1, 0};
    printf("# BEGIN WEBCHECK\n");
    for (int i = 0; i < 3; i++)
    {
        {
            const int gz = gzs[i];
            esp_http_client_config_t cfg = {
                .host = "192.168.4.1",
                .port = 80,
                .path = paths[i],
                .method = HTTP_METHOD_GET,
                .timeout_ms = 5000,
                .disable_auto_redirect = true,
            };
            esp_http_client_handle_t c = esp_http_client_init(&cfg);
            if (!c)
            {
                printf("path=%s gz=%d err=init\n", paths[i], gz);
                continue;
            }
            esp_http_client_set_header(c, "Accept-Encoding", gz ? "gzip" : "identity");
            int64_t t0 = esp_timer_get_time();
            esp_err_t e = esp_http_client_open(c, 0);
            if (e == ESP_OK)
            {
                int64_t hdr_ms = (esp_timer_get_time() - t0) / 1000;
                int len = esp_http_client_fetch_headers(c);
                int status = esp_http_client_get_status_code(c);
                int cl = esp_http_client_get_content_length(c);
                char buf[512];
                int total = 0;
                int got;
                uint8_t head[2] = {0, 0};
                while ((got = esp_http_client_read(c, buf, sizeof(buf))) > 0)
                {
                    if (total == 0)
                    {
                        head[0] = (uint8_t)buf[0];
                        head[1] = got > 1 ? (uint8_t)buf[1] : 0;
                    }
                    total += got;
                }
                int64_t total_ms = (esp_timer_get_time() - t0) / 1000;
                printf("path=%s gz=%d status=%d len=%d cl=%d hdr_ms=%lld total_ms=%lld head=%02x%02x\n",
                       paths[i], gz, status, len, cl,
                       (long long)hdr_ms, (long long)total_ms, head[0], head[1]);
            }
            else
            {
                printf("path=%s gz=%d err=%s\n", paths[i], gz, esp_err_to_name(e));
            }
            esp_http_client_cleanup(c);
        }
    }
    printf("# END WEBCHECK\n");
    return 0;
}

/* ---------- raw: 雷达原始帧与校准状态 ---------- */
/**
 * @brief raw 命令: 输出 LD2420 原始帧与校准状态(# BEGIN RADAR .. # END RADAR)
 * @param argc 未使用
 * @param argv 未使用
 * @return 0 恒成功
 * @note 与 state 里的"配置值"不同, 这里全是运行态, 用于判断雷达是否真的在出帧
 *       (data_age_ms 持续增大即说明没有新帧)
 */
static int cmd_raw(int argc, char **argv)
{
    (void)argc; (void)argv;
    sensor_radar_info_t ri;
    sensor_radar_cal_info_t ci;
    sensor_radar_info(&ri);
    sensor_radar_cal_info(&ci);
    printf("# BEGIN RADAR\n");
    printf("ready=%u\npresent=%u\nstate=%u\nraw_state=%u\n"
           "presence_ratio=%u\ndistance_cm=%u\npeak_energy=%u\n"
           "peak_gate=%u\ndata_age_ms=%u\n"
           "cal_state=%u\ncal_left=%u\ncal_backup=%u\ncal_fail=%u\n",
           (unsigned)(ri.ready ? 1 : 0), (unsigned)(ri.present ? 1 : 0),
           (unsigned)ri.state, (unsigned)ri.raw_state,
           (unsigned)ri.presence_ratio, (unsigned)ri.distance_cm,
           (unsigned)ri.peak_energy, (unsigned)ri.peak_gate,
           (unsigned)ri.data_age_ms,
           (unsigned)ci.state, (unsigned)ci.left_s,
           (unsigned)(ci.backup_valid ? 1 : 0), (unsigned)ci.fail_phase);
    /* 16 门能量与环境学习底噪(按门号 0..15, 每门约 0.7m) */
    printf("gates=");
    for (int i = 0; i < SENSOR_RADAR_GATE_NUM; i++)
        printf("%s%u", i ? "," : "", (unsigned)ri.gate_energy[i]);
    printf("\nbase=");
    for (int i = 0; i < SENSOR_RADAR_GATE_NUM; i++)
        printf("%s%u", i ? "," : "", (unsigned)ri.gate_base[i]);
    printf("\n# END RADAR\n");
    return 0;
}

/* ---------- 注册 ---------- */
/* 业务命令注册简写: 省掉 esp_console_cmd_t 的样板初始化(错误码被丢弃) */
#define REG_CMD(_cmd, _fn, _hlp)                        \
    do {                                                \
        const esp_console_cmd_t c = {                   \
            .command = (_cmd),                          \
            .help = (_hlp),                             \
            .func = (_fn),                              \
        };                                              \
        esp_console_cmd_register(&c);                    \
    } while (0)

/**
 * @brief 初始化串口 REPL 并注册系统/NVS/夜灯全部命令(可重复调用)
 * @param hooks 业务钩子(extra_state / event_log 等); 传 NULL 表示沿用上次的设置
 * @return ESP_OK 成功; 否则为 esp_console_new_repl_stdio / esp_console_start_repl 的错误码
 * @note 幂等: 已启动过就直接返回 ESP_OK, 但 hooks 仍会被更新
 * @note 挂在工程已有的 stdio(USB Serial/JTAG)上, 不额外占用 UART 引脚
 * @note 启动失败会把 s_started 复位, 允许调用方重试
 * @note 必须在 nvs_flash 初始化之后调用, 否则注册的 nvs_* 命令一执行就报 NVS 错误
 * @note 任务参数: 栈 6144B、优先级 2、命令行最长 256; 栈小是本文件到处用 static 缓冲的原因
 */
esp_err_t debug_console_init(const debug_console_hooks_t *hooks)
{
    static bool s_started = false;
    if (hooks)
        s_hooks = *hooks;
    if (s_started)
        return ESP_OK;
    s_started = true;

    /* 关闭转义序列, 保证 Python pyserial / AI 发纯文本命令时无 ANSI 干扰 */
    linenoiseSetDumbMode(1);

    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "nl3>";
    repl_config.max_cmdline_length = 256;
    repl_config.task_stack_size = 6144;
    repl_config.task_priority = 2;

    /* 官方系统/NVS 命令 */
    esp_console_register_help_command();
    register_system_common();
    register_nvs();

    /* 夜灯业务命令 */
    REG_CMD("state",  cmd_state,      "Dump all settings + runtime state (key=value)");
    REG_CMD("log",    cmd_log,        "log [list N|date YYYY-MM-DD|today|json N|csv N|stats|clear|flush]");
    REG_CMD("on",     cmd_power_on,   "Turn light ON (manual)");
    REG_CMD("off",    cmd_power_off,  "Turn light OFF (manual)");
    REG_CMD("bright", cmd_bright,     "Set brightness 20..100 (%)");
    REG_CMD("ct",     cmd_ct,         "Set color temp 0..100 (0=warm,100=cool)");
    REG_CMD("th",     cmd_th,         "Set ambient AD threshold 0..4095");
    REG_CMD("idle",   cmd_idle,       "Set no-presence off delay 5..600 (s)");
    REG_CMD("sens",   cmd_sens,       "Set radar sensitivity 0..100 (50=base, applies to 16 gates)");
    REG_CMD("cfg",    cmd_cfg,        "Set any cp setting key: cfg <key> <value>");
    REG_CMD("radar",  cmd_radar,      "Enable/disable LD2420 radar 0|1");
    REG_CMD("pir",    cmd_pir,        "Enable/disable PIR 0|1");
    REG_CMD("bio",    cmd_bio,        "Circadian rhythm: bio <0|1> [strength 0..100]");
    REG_CMD("now",    cmd_now,        "Show synced time, weekday, today's sunrise/sunset");
    REG_CMD("geo",    cmd_geo,        "Set location: geo <lat*100> <lon*100> (e.g. 3990 11640)");
    REG_CMD("timer",  cmd_timer,      "timer [list|next|point|range|day|night|del|en|dis|set|clear]");
    REG_CMD("cd",     cmd_cd,         "Countdown: cd <min> <0=off|1=on> | cd stop");
    REG_CMD("scene",  cmd_scene,      "Start scene 0..8 (0=exit)");
    REG_CMD("cal",    cmd_cal,        "Radar calibration: cal <start [sec]|undo|factory>");
    REG_CMD("ota",    cmd_ota,        "HTTP OTA: ota <http://.../firmware.bin>");
    REG_CMD("wifi",   cmd_wifi,       "Show WiFi STA status");
    REG_CMD("webcheck", cmd_webcheck, "Self-test SoftAP HTTP root/gzip/state (loopback)");
    REG_CMD("raw",    cmd_raw,        "Dump raw LD2420 radar frame + calibration state");

    ESP_LOGI(TAG, "串口调试命令就绪: 输入 help 查看命令; state 输出全量 key=value 状态");

    /* 挂在工程已有 stdio(USB Serial/JTAG), 不占用额外 UART 引脚 */
    esp_err_t err = esp_console_new_repl_stdio(&repl_config, &repl);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_console_new_repl_stdio failed: %s", esp_err_to_name(err));
        s_started = false;
        return err;
    }
    err = esp_console_start_repl(repl);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_console_start_repl failed: %s", esp_err_to_name(err));
        s_started = false;
        return err;
    }
    return ESP_OK;
}
