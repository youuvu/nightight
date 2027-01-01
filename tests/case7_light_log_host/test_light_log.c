/**
 * @file test_light_log.c
 * @brief 测试案例 7: 灯光日志(light_log)主机侧测试(不需要开发板)
 *
 * 用内存 NVS(单 blob) + 可控 esp_timer + 空信号量桩, 驱动真实 light_log.c:
 * 覆盖 环形缓冲写入/覆盖、字段换算、倒序读取、延迟合并落盘(3s)、累计 4 条即落盘、
 *      手动 flush、clear、重启后从 NVS 恢复、recent/csv/json/text/stats 输出。
 *
 * 编译运行: 见同目录 run.bat / run.sh
 * 预期结果: 末尾打印 "RESULT: PASS (N checks)" 且退出码为 0
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "freertos/semphr.h"
#include "nvs.h"
#include "esp_timer.h"

#include "light_log.h"

/* ==================== 断言宏 ==================== */

static int s_checks = 0;
static int s_failed = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        s_checks++;                                                        \
        if (!(cond)) {                                                     \
            s_failed++;                                                    \
            printf("  [FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);     \
        }                                                                  \
    } while (0)

#define CHECK_EQ(got, want)                                                \
    do {                                                                   \
        long _g = (long)(got), _w = (long)(want);                          \
        s_checks++;                                                        \
        if (_g != _w) {                                                    \
            s_failed++;                                                    \
            printf("  [FAIL] %s:%d  %s = %ld, 期望 %ld\n", __FILE__, __LINE__, \
                   #got, _g, _w);                                          \
        }                                                                  \
    } while (0)

/* ==================== 桩实现: NVS / 定时器 / 信号量 ==================== */

#define FAKE_NVS_MAX 8192
static uint8_t g_blob[FAKE_NVS_MAX];
static size_t  g_blob_len = 0;
static int     g_set_calls = 0;
static int     g_commit_calls = 0;

static int64_t g_now_ms = 0;

void fake_nvs_reset(void)
{
    memset(g_blob, 0, sizeof(g_blob));
    g_blob_len = 0;
    g_set_calls = 0;
    g_commit_calls = 0;
}

esp_err_t nvs_open(const char *ns, nvs_open_mode_t mode, nvs_handle_t *out)
{
    (void)ns;
    (void)mode;
    if (out)
        *out = 1;
    return ESP_OK;
}

esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *out, size_t *len)
{
    (void)h;
    (void)key;
    if (!len)
        return ESP_ERR_INVALID_ARG;
    if (g_blob_len == 0)
        return ESP_ERR_NVS_NOT_FOUND;
    if (*len < g_blob_len)
    {
        *len = g_blob_len;
        return ESP_ERR_INVALID_SIZE;
    }
    memcpy(out, g_blob, g_blob_len);
    *len = g_blob_len;
    return ESP_OK;
}

esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *val, size_t len)
{
    (void)h;
    (void)key;
    if (len > FAKE_NVS_MAX)
        return ESP_ERR_INVALID_SIZE;
    memcpy(g_blob, val, len);
    g_blob_len = len;
    g_set_calls++;
    return ESP_OK;
}

esp_err_t nvs_commit(nvs_handle_t h)
{
    (void)h;
    g_commit_calls++;
    return ESP_OK;
}

int64_t esp_timer_get_time(void)
{
    return g_now_ms * 1000;
}

const char *esp_err_to_name(esp_err_t err)
{
    return (err == ESP_OK) ? "ESP_OK" : "ESP_ERR";
}

struct fake_sem
{
    int dummy;
};
static struct fake_sem s_sem;

SemaphoreHandle_t xSemaphoreCreateMutex(void) { return &s_sem; }
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *buf)
{
    (void)buf;
    return &s_sem;
}
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t wait)
{
    (void)s;
    (void)wait;
    return pdTRUE;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t s)
{
    (void)s;
    return pdTRUE;
}

/* ==================== 测试项 ==================== */

static void test_fresh_and_fields(void)
{
    printf("[TEST] 初始化/写入字段换算/倒序读取/摘要\n");
    fake_nvs_reset();
    g_now_ms = 1000;
    light_log_init();
    CHECK_EQ(light_log_count(), 0);

    char buf[512];
    light_log_recent_str(buf, sizeof(buf), 10);
    CHECK(strcmp(buf, "") == 0);
    light_log_entry_t e;
    CHECK(!light_log_get(0, &e));
    CHECK(!light_log_get(0, NULL));

    /* ON: 距离 250cm -> 25(0.1m 单位), pir 非 0 -> 1 */
    light_log_add(LIGHT_LOG_ON, LIGHT_LOG_SRC_CLI, LIGHT_LOG_AMB_DARK, 250, 1234, 80, 7);
    /* OFF: 距离 0 -> 未知(255) */
    light_log_add(LIGHT_LOG_OFF, LIGHT_LOG_SRC_MANUAL, LIGHT_LOG_AMB_DARK, 0, 1200, 0, 0);
    /* PRESENT: 距离 >2540cm -> 未知(255), 环境光明亮 */
    light_log_add(LIGHT_LOG_PRESENT, LIGHT_LOG_SRC_RADAR, LIGHT_LOG_AMB_BRIGHT, 3000, 800, 0, 0);

    CHECK_EQ(light_log_count(), 3);

    CHECK(light_log_get(0, &e)); /* 最新 = PRESENT */
    CHECK_EQ(e.type, LIGHT_LOG_PRESENT);
    CHECK_EQ(e.src, LIGHT_LOG_SRC_RADAR);
    CHECK_EQ(e.amb, LIGHT_LOG_AMB_BRIGHT);
    CHECK_EQ(e.dist_dm, LIGHT_LOG_DIST_UNK);
    CHECK_EQ(e.ad_raw, 800);
    CHECK(e.epoch > 1700000000u);

    CHECK(light_log_get(1, &e)); /* OFF */
    CHECK_EQ(e.type, LIGHT_LOG_OFF);
    CHECK_EQ(e.dist_dm, LIGHT_LOG_DIST_UNK);
    CHECK_EQ(e.src, LIGHT_LOG_SRC_MANUAL);

    CHECK(light_log_get(2, &e)); /* 最早 = ON */
    CHECK_EQ(e.type, LIGHT_LOG_ON);
    CHECK_EQ(e.src, LIGHT_LOG_SRC_CLI);
    CHECK_EQ(e.amb, LIGHT_LOG_AMB_DARK);
    CHECK_EQ(e.dist_dm, 25);
    CHECK_EQ(e.ad_raw, 1234);
    CHECK_EQ(e.bright, 80);
    CHECK_EQ(e.pir, 1);

    CHECK(!light_log_get(3, &e));

    light_log_recent_str(buf, sizeof(buf), 10);
    CHECK(strstr(buf, "有人(环境光：明亮)") != NULL);
    CHECK(strstr(buf, "关灯（手动触发）") != NULL);
    CHECK(strstr(buf, "开灯（命令行触发）") != NULL);
    /* 最新在前: 有人 早于 开灯 */
    CHECK(strstr(buf, "有人") < strstr(buf, "开灯"));

    light_log_recent_str(buf, sizeof(buf), 1);
    CHECK(strstr(buf, "有人") != NULL);
    CHECK(strchr(buf, '|') == NULL);
}

static void test_ring_overflow(void)
{
    printf("[TEST] 环形缓冲满后覆盖最旧\n");
    fake_nvs_reset();
    light_log_init();
    for (int i = 0; i < LIGHT_LOG_MAX; i++)
        light_log_add(LIGHT_LOG_ABSENT, LIGHT_LOG_SRC_RADAR, LIGHT_LOG_AMB_DARK, 0, 0, 0, 0);
    CHECK_EQ(light_log_count(), LIGHT_LOG_MAX);

    /* 再写一条 ON: 覆盖最旧, 总数保持上限, 最新是 ON, 最旧仍是 ABSENT */
    light_log_add(LIGHT_LOG_ON, LIGHT_LOG_SRC_CLI, LIGHT_LOG_AMB_DARK, 250, 100, 50, 0);
    CHECK_EQ(light_log_count(), LIGHT_LOG_MAX);
    light_log_entry_t e;
    CHECK(light_log_get(0, &e));
    CHECK_EQ(e.type, LIGHT_LOG_ON);
    CHECK(light_log_get(LIGHT_LOG_MAX - 1, &e));
    CHECK_EQ(e.type, LIGHT_LOG_ABSENT);
    CHECK(!light_log_get(LIGHT_LOG_MAX, &e));
}

static void test_flush_policy(void)
{
    printf("[TEST] 延迟合并落盘: 3s 窗口 / 累计 4 条即写 / 手动 flush / clear\n");
    fake_nvs_reset();
    g_now_ms = 10000;
    light_log_init();
    g_set_calls = 0;
    g_commit_calls = 0;

    /* 关键事件标脏, 不立即写 flash */
    light_log_add(LIGHT_LOG_ON, LIGHT_LOG_SRC_CLI, LIGHT_LOG_AMB_DARK, 200, 500, 100, 0);
    CHECK_EQ(g_set_calls, 0);

    light_log_poll();
    CHECK_EQ(g_set_calls, 0);
    g_now_ms += 2999;
    light_log_poll();
    CHECK_EQ(g_set_calls, 0);
    g_now_ms += 1; /* 满 3000ms */
    light_log_poll();
    CHECK_EQ(g_set_calls, 1);
    CHECK_EQ(g_commit_calls, 1);
    CHECK_EQ(light_log_count(), 1);

    /* 计时从"首个未落盘事件"起算, 后续事件不顺延 */
    g_now_ms += 1000;
    light_log_add(LIGHT_LOG_OFF, LIGHT_LOG_SRC_CLI, LIGHT_LOG_AMB_DARK, 0, 500, 0, 0);
    g_now_ms += 1000;
    light_log_add(LIGHT_LOG_ON, LIGHT_LOG_SRC_CLI, LIGHT_LOG_AMB_DARK, 0, 500, 100, 0);
    light_log_poll(); /* 距首条 2000ms, 未到 */
    CHECK_EQ(g_set_calls, 1);
    g_now_ms += 2000; /* 距首条 3000ms */
    light_log_poll();
    CHECK_EQ(g_set_calls, 2);

    /* 未落盘累计 4 条(即使是有人/无人等非关键事件)直接落盘 */
    for (int i = 0; i < 4; i++)
        light_log_add(LIGHT_LOG_PRESENT, LIGHT_LOG_SRC_RADAR, LIGHT_LOG_AMB_DARK, 0, 0, 0, 0);
    CHECK_EQ(g_set_calls, 3);

    /* 手动 flush 立即写 */
    light_log_add(LIGHT_LOG_ON, LIGHT_LOG_SRC_CLI, LIGHT_LOG_AMB_DARK, 0, 0, 50, 0);
    CHECK_EQ(g_set_calls, 3);
    light_log_flush();
    CHECK_EQ(g_set_calls, 4);

    /* clear: 清 RAM 并写回空日志 */
    light_log_clear();
    CHECK_EQ(light_log_count(), 0);
    CHECK_EQ(g_set_calls, 5);
    CHECK(light_log_get(0, &(light_log_entry_t){0}) == false);
}

static void test_persistence(void)
{
    printf("[TEST] 落盘后模拟重启, 从 NVS 恢复\n");
    fake_nvs_reset();
    light_log_init();
    light_log_clear();
    light_log_add(LIGHT_LOG_ON, LIGHT_LOG_SRC_CLI, LIGHT_LOG_AMB_DARK, 250, 321, 60, 1);
    light_log_add(LIGHT_LOG_OFF, LIGHT_LOG_SRC_WEB, LIGHT_LOG_AMB_DARK, 0, 300, 0, 0);
    light_log_flush();

    /* 重新 init 等价于重启: 清 RAM 后从 fake NVS 读回 */
    light_log_init();
    CHECK_EQ(light_log_count(), 2);
    light_log_entry_t e;
    CHECK(light_log_get(0, &e));
    CHECK_EQ(e.type, LIGHT_LOG_OFF);
    CHECK_EQ(e.src, LIGHT_LOG_SRC_WEB);
    CHECK(light_log_get(1, &e));
    CHECK_EQ(e.type, LIGHT_LOG_ON);
    CHECK_EQ(e.ad_raw, 321);
    CHECK_EQ(e.bright, 60);
    CHECK_EQ(e.dist_dm, 25);
    CHECK_EQ(e.pir, 1);
}

static void test_exports(void)
{
    printf("[TEST] csv / json / text 导出与 stats 统计\n");
    fake_nvs_reset();
    light_log_init();
    light_log_clear();
    light_log_add(LIGHT_LOG_ON, LIGHT_LOG_SRC_CLI, LIGHT_LOG_AMB_DARK, 250, 1234, 80, 1);
    light_log_add(LIGHT_LOG_PRESENT, LIGHT_LOG_SRC_RADAR, LIGHT_LOG_AMB_BRIGHT, 140, 700, 0, 0);

    char date[16];
    light_log_date_of((time_t)time(NULL), date, sizeof(date));
    CHECK(strlen(date) == 10);
    CHECK(date[4] == '-' && date[7] == '-');

    char out[1024];
    /* 当天: 最新在前, 2 条 */
    uint16_t n = light_log_csv(date, out, sizeof(out), 10);
    CHECK_EQ(n, 2);
    CHECK(strstr(out, ",1,8,1,25,250,1234,80,1") != NULL);  /* ON CLI DARK dist_dm25 dist_cm250 ad1234 b80 pir1 */
    CHECK(strstr(out, ",3,2,2,14,140,700,0,0") != NULL);    /* PRESENT RADAR BRIGHT 14 ->140cm */

    /* 其他日期: 0 条, CSV 为空串, JSON 为 "[]" */
    n = light_log_csv("1999-01-01", out, sizeof(out), 10);
    CHECK_EQ(n, 0);
    CHECK(strcmp(out, "") == 0);
    n = light_log_json("1999-01-01", out, sizeof(out), 10);
    CHECK_EQ(n, 0);
    CHECK(strcmp(out, "[]") == 0);

    /* 不过滤(NULL): 全部导出; JSON 可解析出字段 */
    n = light_log_json(NULL, out, sizeof(out), 10);
    CHECK_EQ(n, 2);
    CHECK(out[0] == '[' && out[strlen(out) - 1] == ']');
    CHECK(strstr(out, "\"e\":1") != NULL);
    CHECK(strstr(out, "\"pir\":1") != NULL);

    n = light_log_text(date, out, sizeof(out), 10);
    CHECK_EQ(n, 2);
    CHECK(strstr(out, "开灯（命令行触发）  ad=1234 bright=80%") != NULL);
    CHECK(strstr(out, "有人(环境光：明亮)  ad=700 距离=1.4m") != NULL);

    /* max_items 限制 */
    n = light_log_csv(NULL, out, sizeof(out), 1);
    CHECK_EQ(n, 1);

    /* 统计 */
    light_log_stats(out, sizeof(out));
    CHECK(strstr(out, "count=2\n") != NULL);
    CHECK(strstr(out, "on=1\n") != NULL);
    CHECK(strstr(out, "off=0\n") != NULL);
    CHECK(strstr(out, "present=1\n") != NULL);
    CHECK(strstr(out, "absent=0\n") != NULL);
    CHECK(strstr(out, "newest=") != NULL && strstr(out, "oldest=") != NULL);

    /* 空缓冲/NULL 安全 */
    light_log_csv(NULL, NULL, 0, 5);
    light_log_recent_str(NULL, 10, 5);
    light_log_stats(NULL, 10);
}

int main(void)
{
    printf("===== case7: light_log host tests =====\n");
    test_fresh_and_fields();
    test_ring_overflow();
    test_flush_policy();
    test_persistence();
    test_exports();

    if (s_failed == 0)
    {
        printf("RESULT: PASS (%d checks)\n", s_checks);
        return 0;
    }
    printf("RESULT: FAIL (%d/%d checks failed)\n", s_failed, s_checks);
    return 1;
}
