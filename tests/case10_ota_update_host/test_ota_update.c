/**
 * @file test_ota_update.c
 * @brief 测试案例 10: HTTP OTA 升级 (ota_update) 主机侧测试 (不需要开发板)
 *
 * 用 HTTP 客户端桩(可注入响应码/长度/读取错误) + OTA 分区/写入桩(可注入各步失败)
 * + 任务桩驱动真实 ota_update.c 的升级任务:
 * 覆盖 参数校验、启动拒绝与任务创建失败、成功路径(分块下载/进度/校验/切分区/重启)、
 *      chunked 未知长度、镜像魔数拦截、各类 HTTP/分区/写 flash/校验/切分区失败
 *      的原因文案、回滚清理(abort 时机、close/cleanup、失败回调)、失败后可重试。
 *
 * 编译运行: 见同目录 run.bat / run.sh
 * 预期结果: 末尾打印 "RESULT: PASS (N checks)" 且退出码为 0
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_http_client.h"
#include "esp_ota_ops.h"
#include "esp_system.h"

#include "ota_update.h"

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
            printf("  [FAIL] %s:%d  %s = %ld, want %ld\n", __FILE__,       \
                   __LINE__, #got, _g, _w);                                \
        }                                                                  \
    } while (0)

#define CHECK_STR(got, want)                                               \
    do {                                                                   \
        const char *_g = (got), *_w = (want);                              \
        s_checks++;                                                        \
        if (_g == NULL || strcmp(_g, _w) != 0) {                           \
            s_failed++;                                                    \
            printf("  [FAIL] %s:%d  %s = \"%s\", want \"%s\"\n", __FILE__, \
                   __LINE__, #got, _g ? _g : "(null)", _w);                \
        }                                                                  \
    } while (0)

#define CHECK_STRSTR(got, sub)                                             \
    do {                                                                   \
        const char *_g = (got), *_s = (sub);                               \
        s_checks++;                                                        \
        if (_g == NULL || strstr(_g, _s) == NULL) {                        \
            s_failed++;                                                    \
            printf("  [FAIL] %s:%d  %s = \"%s\", want contain \"%s\"\n",   \
                   __FILE__, __LINE__, #got, _g ? _g : "(null)", _s);      \
        }                                                                  \
    } while (0)

/* ==================== 任务桩 ==================== */

static TaskFunction_t s_task_fn;
static void *s_task_arg;
static int s_task_created;
static int s_task_create_fail;
static int s_delay_calls;
static int s_delay_ticks[16];
static int s_task_deleted;
static int s_restart_calls;
static jmp_buf s_restart_esc;

BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack, void *arg,
                       UBaseType_t prio, TaskHandle_t *out)
{
    (void)name;
    (void)stack;
    (void)prio;
    (void)out;
    if (s_task_create_fail)
        return pdFAIL;
    s_task_fn = fn;
    s_task_arg = arg;
    s_task_created++;
    return pdPASS;
}

void vTaskDelay(TickType_t ticks)
{
    if (s_delay_calls < 16)
        s_delay_ticks[s_delay_calls] = (int)ticks;
    s_delay_calls++;
}

void vTaskDelete(TaskHandle_t t)
{
    (void)t;
    s_task_deleted++;
}

void esp_restart(void)
{
    s_restart_calls++;
    longjmp(s_restart_esc, 1);
}

/* 运行由 ota_update_start 创建的任务; 返回 1 表示走了成功路径的 esp_restart */
static int run_task(void)
{
    s_restart_calls = 0;
    s_task_deleted = 0;
    s_delay_calls = 0;
    if (setjmp(s_restart_esc) == 0)
    {
        s_task_fn(s_task_arg);
        return 0;
    }
    return 1;
}

/* ==================== HTTP 客户端桩 ==================== */

static int s_fake_http;

#define FAKE_HTTP ((esp_http_client_handle_t)&s_fake_http)

static int s_http_init_calls, s_http_init_fail;
static int s_http_open_calls, s_http_fetch_calls, s_http_status_calls, s_http_cl_calls;
static int s_http_read_calls, s_http_close_calls, s_http_cleanup_calls;
static char s_http_url[256];
static int s_http_timeout_ms;
static int s_http_keepalive;
static esp_err_t (*s_http_event_handler)(esp_http_client_event_t *evt);
static esp_err_t s_http_open_err, s_http_fetch_ret;
static int s_http_status, s_http_content_len;
static int s_http_write_len;

static unsigned char s_body[16384];
static int s_body_len;
static int s_read_pos;
static int s_read_err_at; /* >=0: 读到该偏移时返回 -1 */
static int s_pct_hist[16];
static int s_pct_hist_n;
static int s_busy_seen;

esp_http_client_handle_t esp_http_client_init(const esp_http_client_config_t *config)
{
    s_http_init_calls++;
    snprintf(s_http_url, sizeof(s_http_url), "%s", config->url ? config->url : "(null)");
    s_http_timeout_ms = config->timeout_ms;
    s_http_keepalive = config->keep_alive_enable ? 1 : 0;
    s_http_event_handler = config->event_handler;
    return s_http_init_fail ? NULL : FAKE_HTTP;
}

esp_err_t esp_http_client_open(esp_http_client_handle_t client, int write_len)
{
    (void)client;
    s_http_open_calls++;
    s_http_write_len = write_len;
    return s_http_open_err;
}

int64_t esp_http_client_fetch_headers(esp_http_client_handle_t client)
{
    (void)client;
    s_http_fetch_calls++;
    return (int64_t)s_http_fetch_ret;
}

int esp_http_client_get_status_code(esp_http_client_handle_t client)
{
    (void)client;
    s_http_status_calls++;
    return s_http_status;
}

int64_t esp_http_client_get_content_length(esp_http_client_handle_t client)
{
    (void)client;
    s_http_cl_calls++;
    return (int64_t)s_http_content_len;
}

int esp_http_client_read(esp_http_client_handle_t client, char *buffer, int buffer_size)
{
    (void)client;
    s_http_read_calls++;
    /* 记录读取时上层可见的进度与 busy 状态 */
    if (s_pct_hist_n < 16)
        s_pct_hist[s_pct_hist_n++] = ota_update_percent();
    if (ota_update_busy())
        s_busy_seen = 1;
    if (s_read_err_at >= 0 && s_read_pos >= s_read_err_at)
        return -1;
    int avail = s_body_len - s_read_pos;
    if (avail <= 0)
        return 0;
    int n = avail < buffer_size ? avail : buffer_size;
    memcpy(buffer, s_body + s_read_pos, (size_t)n);
    s_read_pos += n;
    return n;
}

esp_err_t esp_http_client_close(esp_http_client_handle_t client)
{
    (void)client;
    s_http_close_calls++;
    return ESP_OK;
}

esp_err_t esp_http_client_cleanup(esp_http_client_handle_t client)
{
    (void)client;
    s_http_cleanup_calls++;
    return ESP_OK;
}

/* ==================== OTA 分区/写入桩 ==================== */

static esp_partition_t s_part = {.label = "ota_0", .address = 0x10000, .size = 0x1E0000};
static int s_part_exists;
static int s_ota_begin_calls, s_ota_write_calls, s_ota_end_calls, s_ota_abort_calls, s_setboot_calls;
static int s_ota_begin_fail, s_ota_write_fail, s_ota_end_fail, s_setboot_fail;
static size_t s_ota_begin_size;
static int s_ota_wrote;
static int s_ota_write_size[16];
static int s_ota_write_n;
static const esp_partition_t *s_setboot_part;
static uint32_t s_ota_abort_handle;
static int s_ota_open; /* begin 成功且尚未 end/abort */

const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *start_from)
{
    (void)start_from;
    return s_part_exists ? &s_part : NULL;
}

esp_err_t esp_ota_begin(const esp_partition_t *partition, size_t image_size, esp_ota_handle_t *out_handle)
{
    (void)partition;
    s_ota_begin_calls++;
    s_ota_begin_size = image_size;
    if (s_ota_begin_fail)
        return ESP_FAIL;
    if (out_handle)
        *out_handle = 0x1234;
    s_ota_wrote = 0;
    s_ota_open = 1;
    return ESP_OK;
}

esp_err_t esp_ota_write(esp_ota_handle_t handle, const void *data, size_t size)
{
    (void)handle;
    (void)data;
    s_ota_write_calls++;
    if (s_ota_write_fail)
        return ESP_FAIL;
    if (s_ota_write_n < 16)
        s_ota_write_size[s_ota_write_n++] = (int)size;
    s_ota_wrote += (int)size;
    return ESP_OK;
}

esp_err_t esp_ota_end(esp_ota_handle_t handle)
{
    (void)handle;
    s_ota_end_calls++;
    s_ota_open = 0; /* 真实实现: 无论成败都释放句柄 */
    if (s_ota_end_fail || s_ota_wrote == 0)
        return ESP_FAIL;
    return ESP_OK;
}

esp_err_t esp_ota_abort(esp_ota_handle_t handle)
{
    s_ota_abort_calls++;
    s_ota_abort_handle = handle;
    s_ota_open = 0;
    return ESP_OK;
}

esp_err_t esp_ota_set_boot_partition(const esp_partition_t *partition)
{
    s_setboot_calls++;
    s_setboot_part = partition;
    return s_setboot_fail ? ESP_FAIL : ESP_OK;
}

/* ==================== 辅助 ==================== */

static int s_done_cb_calls;

static void on_done(void)
{
    s_done_cb_calls++;
}

static void stub_reset(void)
{
    s_task_fn = NULL;
    s_task_arg = NULL;
    s_task_created = 0;
    s_task_create_fail = 0;
    s_delay_calls = 0;
    s_task_deleted = 0;
    s_restart_calls = 0;

    s_http_init_calls = s_http_init_fail = 0;
    s_http_open_calls = s_http_fetch_calls = s_http_status_calls = s_http_cl_calls = 0;
    s_http_read_calls = s_http_close_calls = s_http_cleanup_calls = 0;
    s_http_url[0] = '\0';
    s_http_timeout_ms = 0;
    s_http_keepalive = 0;
    s_http_event_handler = NULL;
    s_http_open_err = ESP_OK;
    s_http_fetch_ret = 0;
    s_http_status = 200;
    s_http_content_len = 0;
    s_http_write_len = -1;
    s_body_len = 0;
    s_read_pos = 0;
    s_read_err_at = -1;
    s_pct_hist_n = 0;
    s_busy_seen = 0;

    s_part_exists = 1;
    s_ota_begin_calls = s_ota_write_calls = s_ota_end_calls = s_ota_abort_calls = s_setboot_calls = 0;
    s_ota_begin_fail = s_ota_write_fail = s_ota_end_fail = s_setboot_fail = 0;
    s_ota_begin_size = 0;
    s_ota_wrote = 0;
    s_ota_write_n = 0;
    s_setboot_part = NULL;
    s_ota_abort_handle = 0;
    s_ota_open = 0;

    s_done_cb_calls = 0;
}

/* 构造响应体: 首字节 0xE9(合法镜像魔数), 其余为递增字节 */
static void set_body(int len, int first_byte)
{
    s_body_len = len;
    for (int i = 0; i < len; i++)
        s_body[i] = (unsigned char)(i & 0xFF);
    if (len > 0)
        s_body[0] = (unsigned char)first_byte;
}

/* 校验一次失败场景的公共收尾: 状态/清理/回调 */
static void expect_fail(const char *reason, int abort_called)
{
    CHECK_STR(ota_update_state_str(), "fail");
    /* 失败原因缓冲 64 字节, 过长的中文文案会被截断, 因此按关键子串校验 */
    CHECK_STRSTR(ota_update_fail_reason(), reason);
    CHECK(!ota_update_busy());
    CHECK_EQ(s_done_cb_calls, 1);
    CHECK_EQ(s_restart_calls, 0);
    CHECK_EQ(s_ota_abort_calls, abort_called);
    if (abort_called)
        CHECK_EQ(s_ota_abort_handle, 0x1234u);
    if (s_http_init_calls > 0 && !s_http_init_fail)
    {
        CHECK_EQ(s_http_close_calls, 1);
        CHECK_EQ(s_http_cleanup_calls, 1);
    }
    else
    {
        CHECK_EQ(s_http_close_calls, 0);
        CHECK_EQ(s_http_cleanup_calls, 0);
    }
    CHECK_EQ(s_ota_open, 0); /* 不允许遗留未关闭的 OTA 句柄 */
}

/* 发起一次升级并执行任务, 返回 run_task 结果(1=重启) */
static int start_and_run(const char *url)
{
    int r = ota_update_start(url);
    CHECK_EQ(r, ESP_OK);
    return run_task();
}

/* ==================== 用例 ==================== */

static void test_initial_and_args(void)
{
    printf("[1] 初始状态与参数校验\n");
    stub_reset();

    CHECK_STR(ota_update_state_str(), "idle");
    CHECK(!ota_update_busy());
    CHECK_EQ(ota_update_percent(), -1);
    CHECK_STR(ota_update_fail_reason(), "");

    CHECK_EQ(ota_update_start(NULL), ESP_ERR_INVALID_ARG);
    CHECK_EQ(ota_update_start(""), ESP_ERR_INVALID_ARG);
    CHECK_EQ(s_task_created, 0);
    CHECK_STR(ota_update_state_str(), "idle");
}

static void test_task_create_fail(void)
{
    printf("[2] 任务创建失败与重试\n");
    stub_reset();
    ota_update_set_done_cb(on_done);
    s_task_create_fail = 1;

    CHECK_EQ(ota_update_start("http://host:8080/fw.bin"), ESP_ERR_NO_MEM);
    CHECK_EQ(s_task_created, 0);
    CHECK_STR(ota_update_state_str(), "fail");
    CHECK_STR(ota_update_fail_reason(), "任务创建失败");
    CHECK(!ota_update_busy());
    CHECK_EQ(s_done_cb_calls, 1);
    s_done_cb_calls = 0; /* 下一阶段单独计数 */

    /* 失败后可重试: 新一次 start 清空上次失败原因并回到 downloading */
    s_task_create_fail = 0;
    CHECK_EQ(ota_update_start("http://host:8080/fw.bin"), ESP_OK);
    CHECK_EQ(s_task_created, 1);
    CHECK_STR(ota_update_state_str(), "downloading");
    CHECK_STR(ota_update_fail_reason(), "");
    CHECK(ota_update_busy());
    CHECK_EQ(ota_update_percent(), -1);

    /* 升级中再次 start 被拒绝 */
    CHECK_EQ(ota_update_start("http://host:8080/other.bin"), ESP_ERR_INVALID_STATE);
    CHECK_EQ(s_task_created, 1);

    /* 让它以失败收尾(无 OTA 分区), 便于后续用例 */
    s_part_exists = 0;
    set_body(100, 0xE9);
    s_http_content_len = 100;
    s_http_fetch_ret = 100;
    CHECK_EQ(run_task(), 0);
    expect_fail("无 OTA 分区", 0);
    ota_update_set_done_cb(NULL);
}

static void test_success(void)
{
    printf("[9] 成功路径: 分块下载/进度/校验/切分区/重启\n");
    stub_reset();
    ota_update_set_done_cb(on_done);
    set_body(10000, 0xE9);
    s_http_content_len = 10000;
    s_http_fetch_ret = 10000;

    int restarted = start_and_run("http://host:8080/fw.bin");
    CHECK_EQ(restarted, 1);
    CHECK_EQ(s_restart_calls, 1);
    CHECK_EQ(s_done_cb_calls, 0); /* 成功不回调 done_cb */

    /* HTTP 配置与调用序列 */
    CHECK_EQ(s_http_init_calls, 1);
    CHECK_STR(s_http_url, "http://host:8080/fw.bin");
    CHECK_EQ(s_http_timeout_ms, 15000);
    CHECK_EQ(s_http_keepalive, 1);
    CHECK(s_http_event_handler != NULL);
    CHECK_EQ(s_http_open_calls, 1);
    CHECK_EQ(s_http_write_len, 0);
    CHECK_EQ(s_http_fetch_calls, 1);
    CHECK_EQ(s_http_status_calls, 1);
    CHECK_EQ(s_http_cl_calls, 1);
    CHECK_EQ(s_http_read_calls, 4); /* 4096 + 4096 + 1808 + 0 */
    CHECK_EQ(s_http_close_calls, 1);
    CHECK_EQ(s_http_cleanup_calls, 1);

    /* 事件回调恒返回 ESP_OK */
    esp_http_client_event_t ev = {.event_id = HTTP_EVENT_ERROR};
    CHECK_EQ(s_http_event_handler(&ev), ESP_OK);
    ev.event_id = HTTP_EVENT_ON_FINISH;
    CHECK_EQ(s_http_event_handler(&ev), ESP_OK);

    /* 分区与写入 */
    CHECK_EQ(s_ota_begin_calls, 1);
    CHECK_EQ(s_ota_begin_size, 10000u);
    CHECK_EQ(s_ota_write_calls, 3);
    CHECK_EQ(s_ota_write_n, 3);
    CHECK_EQ(s_ota_write_size[0], 4096);
    CHECK_EQ(s_ota_write_size[1], 4096);
    CHECK_EQ(s_ota_write_size[2], 1808);
    CHECK_EQ(s_ota_wrote, 10000);
    CHECK_EQ(s_ota_end_calls, 1);
    CHECK_EQ(s_ota_abort_calls, 0);
    CHECK_EQ(s_setboot_calls, 1);
    CHECK(s_setboot_part == &s_part);

    /* 每次写后 vTaskDelay(2ms) 让电源恢复, 成功后 1s 再重启 */
    CHECK_EQ(s_delay_calls, 4);
    CHECK_EQ(s_delay_ticks[0], 2);
    CHECK_EQ(s_delay_ticks[1], 2);
    CHECK_EQ(s_delay_ticks[2], 2);
    CHECK_EQ(s_delay_ticks[3], 1000);

    /* 进度: 读取入口处观察到的 percent 为 -1 → 40 → 81 → 100, busy 恒为真 */
    CHECK_EQ(s_pct_hist_n, 4);
    CHECK_EQ(s_pct_hist[0], -1);
    CHECK_EQ(s_pct_hist[1], 40);
    CHECK_EQ(s_pct_hist[2], 81);
    CHECK_EQ(s_pct_hist[3], 100);
    CHECK_EQ(s_busy_seen, 1);

    CHECK_STR(ota_update_state_str(), "done");
    CHECK(ota_update_busy());
    CHECK_EQ(ota_update_percent(), 100);
    CHECK_STR(ota_update_fail_reason(), "");

    /* done 状态(等待重启)拒绝新的升级请求 */
    CHECK_EQ(ota_update_start("http://host:8080/fw2.bin"), ESP_ERR_INVALID_STATE);
    CHECK_EQ(s_task_created, 1);
    ota_update_set_done_cb(NULL);
}

static void test_magic_and_http_failures(void)
{
    printf("[4] 魔数拦截与 HTTP 各阶段失败\n");
    ota_update_set_done_cb(on_done);

    /* 非固件内容(HTML 错误页) */
    stub_reset();
    set_body(5000, '<');
    s_http_content_len = 5000;
    s_http_fetch_ret = 5000;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("服务器返回的不是固件", 1);
    CHECK_STRSTR(ota_update_fail_reason(), "HTML 错误页");
    CHECK_EQ(s_ota_begin_calls, 1);
    CHECK_EQ(s_ota_begin_size, 5000u);
    CHECK_EQ(s_ota_write_calls, 0);
    CHECK_EQ(s_ota_end_calls, 0);
    CHECK_EQ(s_setboot_calls, 0);
    CHECK_EQ(s_http_read_calls, 1);
    CHECK_EQ(ota_update_percent(), -1);
    CHECK_EQ(s_pct_hist_n, 1);

    /* HTTP 客户端初始化失败 */
    stub_reset();
    s_http_init_fail = 1;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("http 初始化失败", 0);
    CHECK_EQ(s_http_open_calls, 0);
    CHECK_EQ(s_ota_begin_calls, 0);

    /* 连接失败 */
    stub_reset();
    s_http_open_err = ESP_FAIL;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("http 连接失败(未连路由器? 地址错误?)", 0);
    CHECK_EQ(s_http_open_calls, 1);
    CHECK_EQ(s_http_fetch_calls, 0);

    /* 响应头读取失败 */
    stub_reset();
    s_http_fetch_ret = -1;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("读取 HTTP 响应头失败/超时", 0);
    CHECK_EQ(s_http_fetch_calls, 1);
    CHECK_EQ(s_http_status_calls, 0);

    /* HTTP 404: 错误页不能当固件写 */
    stub_reset();
    set_body(5000, '<');
    s_http_status = 404;
    s_http_content_len = 5000;
    s_http_fetch_ret = 5000;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("HTTP 404(链接失效/需重定向/无权限)", 0);
    CHECK_EQ(s_http_status_calls, 1);
    CHECK_EQ(s_ota_begin_calls, 0);
    CHECK_EQ(s_http_read_calls, 0);

    /* HTTP 302 同样拦截(手动 open/read 不自动跟随重定向) */
    stub_reset();
    s_http_status = 302;
    s_http_content_len = 0;
    s_http_fetch_ret = 0;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("HTTP 302(链接失效/需重定向/无权限)", 0);
    CHECK_EQ(s_ota_begin_calls, 0);
}

static void test_partition_failures(void)
{
    printf("[5] 分区获取/写入启动失败\n");
    ota_update_set_done_cb(on_done);

    /* 无 OTA 分区 */
    stub_reset();
    s_part_exists = 0;
    set_body(1000, 0xE9);
    s_http_content_len = 1000;
    s_http_fetch_ret = 1000;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("无 OTA 分区", 0);
    CHECK_EQ(s_ota_begin_calls, 0);
    CHECK_EQ(s_http_read_calls, 0);

    /* esp_ota_begin 失败 */
    stub_reset();
    s_ota_begin_fail = 1;
    set_body(1000, 0xE9);
    s_http_content_len = 1000;
    s_http_fetch_ret = 1000;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("写分区启动失败(空间不足?)", 0);
    CHECK_EQ(s_ota_begin_calls, 1);
    CHECK_EQ(s_ota_begin_size, 1000u);
    CHECK_EQ(s_ota_write_calls, 0);
}

static void test_transfer_failures(void)
{
    printf("[6] 下载中断/空响应/下载不完整/写 flash 失败\n");
    ota_update_set_done_cb(on_done);

    /* 读到一半出错 */
    stub_reset();
    set_body(10000, 0xE9);
    s_http_content_len = 10000;
    s_http_fetch_ret = 10000;
    s_read_err_at = 5000; /* 第二块(偏移 4096)尚可读完, 第三次读报错 */
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("下载中断", 1);
    CHECK_EQ(s_http_read_calls, 3);
    CHECK_EQ(s_ota_write_calls, 2);
    CHECK_EQ(s_ota_wrote, 8192);
    CHECK_EQ(s_ota_end_calls, 0);
    CHECK_EQ(s_setboot_calls, 0);

    /* 空响应(0 字节) */
    stub_reset();
    set_body(0, 0);
    s_http_content_len = 0;
    s_http_fetch_ret = 0;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("服务器未返回任何固件数据", 1);
    CHECK_EQ(s_ota_begin_calls, 1);
    CHECK_EQ(s_ota_begin_size, (size_t)OTA_SIZE_UNKNOWN);
    CHECK_EQ(s_ota_write_calls, 0);
    CHECK_EQ(s_ota_end_calls, 0);
    CHECK_EQ(s_http_read_calls, 1);

    /* 实际字节少于 Content-Length */
    stub_reset();
    set_body(5000, 0xE9);
    s_http_content_len = 6000;
    s_http_fetch_ret = 6000;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    CHECK_STR(ota_update_state_str(), "fail");
    CHECK_STRSTR(ota_update_fail_reason(), "下载不完整");
    CHECK_STRSTR(ota_update_fail_reason(), "(5000/6000");
    CHECK_EQ(s_done_cb_calls, 1);
    CHECK_EQ(s_ota_abort_calls, 1);
    CHECK_EQ(s_ota_end_calls, 0);
    CHECK_EQ(s_setboot_calls, 0);
    CHECK_EQ(s_ota_wrote, 5000);
    CHECK_EQ(ota_update_percent(), 83); /* 5000*100/6000 */
    CHECK_EQ(s_http_close_calls, 1);
    CHECK_EQ(s_http_cleanup_calls, 1);
    CHECK_EQ(s_ota_open, 0);

    /* 写 flash 失败 */
    stub_reset();
    set_body(5000, 0xE9);
    s_http_content_len = 5000;
    s_http_fetch_ret = 5000;
    s_ota_write_fail = 1;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("写 flash 失败", 1);
    CHECK_EQ(s_ota_write_calls, 1);
    CHECK_EQ(s_ota_end_calls, 0);
    CHECK_EQ(s_setboot_calls, 0);
}

static void test_verify_and_setboot_failures(void)
{
    printf("[7] 固件校验失败与切启动分区失败\n");
    ota_update_set_done_cb(on_done);

    /* esp_ota_end 失败: 内部已释放句柄, 不得再 abort */
    stub_reset();
    set_body(5000, 0xE9);
    s_http_content_len = 5000;
    s_http_fetch_ret = 5000;
    s_ota_end_fail = 1;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("固件校验失败", 0);
    CHECK_STRSTR(ota_update_fail_reason(), "SHA256");
    CHECK_EQ(s_ota_end_calls, 1);
    CHECK_EQ(s_ota_abort_calls, 0);
    CHECK_EQ(s_setboot_calls, 0);
    CHECK_EQ(ota_update_percent(), 100);

    /* set_boot_partition 失败 */
    stub_reset();
    set_body(5000, 0xE9);
    s_http_content_len = 5000;
    s_http_fetch_ret = 5000;
    s_setboot_fail = 1;
    CHECK_EQ(start_and_run("http://h/fw.bin"), 0);
    expect_fail("设置启动分区失败", 0);
    CHECK_EQ(s_ota_end_calls, 1);
    CHECK_EQ(s_setboot_calls, 1);
    CHECK_EQ(s_setboot_part, &s_part);
    CHECK_EQ(s_ota_abort_calls, 0);
}

static void test_chunked_unknown_length(void)
{
    printf("[8] chunked 未知长度: 分区按未知大小申请, 进度保持 -1\n");
    stub_reset();
    ota_update_set_done_cb(on_done);
    set_body(5000, 0xE9);
    s_http_content_len = -1; /* 无 Content-Length */
    s_http_fetch_ret = 0;    /* 头读取成功但长度未知 */
    s_read_err_at = 4096;    /* 第二块读取时报错 */

    CHECK_EQ(start_and_run("http://h/fw-chunked.bin"), 0);
    expect_fail("下载中断", 1);
    CHECK_EQ(s_ota_begin_calls, 1);
    CHECK_EQ(s_ota_begin_size, (size_t)OTA_SIZE_UNKNOWN);
    CHECK_EQ(s_ota_write_calls, 1);
    CHECK_EQ(s_ota_write_size[0], 4096);
    CHECK_EQ(s_ota_end_calls, 0);
    CHECK_EQ(s_setboot_calls, 0);
    CHECK_EQ(s_http_read_calls, 2);
    /* 长度未知期间 percent 始终 -1(不会按截断值乱报进度) */
    CHECK_EQ(s_pct_hist_n, 2);
    CHECK_EQ(s_pct_hist[0], -1);
    CHECK_EQ(s_pct_hist[1], -1);
    CHECK_EQ(ota_update_percent(), -1);
}

int main(void)
{
    printf("case10: ota_update host test\n");
    test_initial_and_args();
    test_task_create_fail();
    test_magic_and_http_failures();
    test_partition_failures();
    test_transfer_failures();
    test_verify_and_setboot_failures();
    test_chunked_unknown_length();
    test_success(); /* 成功路径会把状态留在 done(等待重启), 必须最后跑 */

    if (s_failed == 0)
    {
        printf("RESULT: PASS (%d checks)\n", s_checks);
        return 0;
    }
    printf("RESULT: FAIL (%d/%d checks failed)\n", s_failed, s_checks);
    return 1;
}
