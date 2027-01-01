/**
 * @file test_mqtt_app.c
 * @brief 测试案例 9: MQTT 客户端封装 (mqtt_app) 主机侧测试 (不需要开发板)
 *
 * 用 esp-mqtt 客户端桩(记录配置/启动/订阅/发布调用, 可注入失败)驱动真实 mqtt_app.c:
 * 覆盖 默认配置与运行时覆盖、重复启动拒绝、启动失败回滚(init/register/start)、
 *      事件分发(CONNECTED 自动订阅+上线回调 / DATA 非 NUL 结尾载荷 / ERROR 等)、
 *      订阅主题拷贝与 128 字节截断、publish 参数校验与未启动拒绝、stop 清理与重启。
 *
 * 编译运行: 见同目录 run.bat / run.sh
 * 预期结果: 末尾打印 "RESULT: PASS (N checks)" 且退出码为 0
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "mqtt_client.h"
#include "esp_crt_bundle.h"

#include "mqtt_app.h"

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

/* ==================== esp-mqtt 桩 ==================== */

static int s_fake_client_obj;
#define FAKE_CLIENT ((esp_mqtt_client_handle_t)&s_fake_client_obj)

static esp_mqtt_client_config_t s_cfg;
static int s_init_calls;
static int s_init_fail;
static int s_reg_calls;
static esp_err_t s_reg_err;
static int s_start_calls;
static esp_err_t s_start_err;
static int s_stop_calls;
static int s_destroy_calls;
static esp_mqtt_event_id_t s_reg_event;
static esp_event_handler_t s_handler;
static void *s_handler_arg;
static char s_seq[64];

static int s_sub_calls;
static char s_sub_topic[256];
static int s_sub_qos;
static int s_sub_ret;

static int s_pub_calls;
static char s_pub_topic[128];
static char s_pub_data[256];
static int s_pub_len;
static int s_pub_qos;
static int s_pub_retain;
static int s_pub_ret;

static void seq_add(const char *tag)
{
    if (s_seq[0])
        strncat(s_seq, ">", sizeof(s_seq) - strlen(s_seq) - 1);
    strncat(s_seq, tag, sizeof(s_seq) - strlen(s_seq) - 1);
}

static void stub_reset(void)
{
    memset(&s_cfg, 0, sizeof(s_cfg));
    s_init_calls = s_reg_calls = s_start_calls = s_stop_calls = s_destroy_calls = 0;
    s_init_fail = 0;
    s_reg_err = ESP_OK;
    s_start_err = ESP_OK;
    s_reg_event = MQTT_EVENT_ANY;
    s_handler = NULL;
    s_handler_arg = NULL;
    s_seq[0] = '\0';
    s_sub_calls = 0;
    s_sub_topic[0] = '\0';
    s_sub_qos = -1;
    s_sub_ret = 77;
    s_pub_calls = 0;
    s_pub_topic[0] = '\0';
    s_pub_data[0] = '\0';
    s_pub_len = -99;
    s_pub_qos = -1;
    s_pub_retain = -1;
    s_pub_ret = 5;
}

esp_mqtt_client_handle_t esp_mqtt_client_init(const esp_mqtt_client_config_t *cfg)
{
    s_init_calls++;
    seq_add("init");
    if (cfg)
        s_cfg = *cfg;
    return s_init_fail ? NULL : FAKE_CLIENT;
}

esp_err_t esp_mqtt_client_register_event(esp_mqtt_client_handle_t client, esp_mqtt_event_id_t event,
                                         esp_event_handler_t handler, void *arg)
{
    (void)client;
    s_reg_calls++;
    seq_add("register");
    s_reg_event = event;
    s_handler = handler;
    s_handler_arg = arg;
    return s_reg_err;
}

esp_err_t esp_mqtt_client_start(esp_mqtt_client_handle_t client)
{
    (void)client;
    s_start_calls++;
    seq_add("start");
    return s_start_err;
}

esp_err_t esp_mqtt_client_stop(esp_mqtt_client_handle_t client)
{
    (void)client;
    s_stop_calls++;
    seq_add("stop");
    return ESP_OK;
}

esp_err_t esp_mqtt_client_destroy(esp_mqtt_client_handle_t client)
{
    (void)client;
    s_destroy_calls++;
    seq_add("destroy");
    return ESP_OK;
}

int esp_mqtt_client_subscribe(esp_mqtt_client_handle_t client, const char *topic, int qos)
{
    (void)client;
    s_sub_calls++;
    snprintf(s_sub_topic, sizeof(s_sub_topic), "%s", topic ? topic : "(null)");
    s_sub_qos = qos;
    return s_sub_ret;
}

int esp_mqtt_client_publish(esp_mqtt_client_handle_t client, const char *topic, const char *data,
                            int len, int qos, int retain)
{
    (void)client;
    s_pub_calls++;
    snprintf(s_pub_topic, sizeof(s_pub_topic), "%s", topic ? topic : "(null)");
    if (data && len > 0 && len < (int)sizeof(s_pub_data))
        memcpy(s_pub_data, data, (size_t)len);
    s_pub_data[len > 0 && len < (int)sizeof(s_pub_data) ? len : 0] = '\0';
    s_pub_len = len;
    s_pub_qos = qos;
    s_pub_retain = retain;
    return s_pub_ret;
}

esp_err_t esp_crt_bundle_attach(void *conf)
{
    (void)conf;
    return ESP_OK;
}

/* semaphore / task stubs needed by FreeRTOS headers */
static struct fake_sem { int dummy; } g_sem;
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return &g_sem; }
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

/* 触发事件: 直接调用 mqtt_app 注册的事件处理函数 */
static void fire_event(int32_t id, esp_mqtt_event_t *ev)
{
    if (s_handler)
        s_handler(s_handler_arg, "MQTT_EVENTS", id, ev);
}

/* ==================== 回调记录 ==================== */

static int s_data_calls;
static char s_cb_topic[64];
static int s_cb_topic_len;
static char s_cb_data[64];
static int s_cb_data_len;
static void *s_cb_ctx;
static int s_conn_calls;
static void *s_conn_ctx;

static void on_data(const char *topic, int topic_len, const char *data, int data_len, void *ctx)
{
    s_data_calls++;
    int tl = topic_len < (int)sizeof(s_cb_topic) - 1 ? topic_len : (int)sizeof(s_cb_topic) - 1;
    if (topic && tl > 0)
        memcpy(s_cb_topic, topic, (size_t)tl);
    s_cb_topic[tl] = '\0';
    s_cb_topic_len = topic_len;
    int dl = data_len < (int)sizeof(s_cb_data) - 1 ? data_len : (int)sizeof(s_cb_data) - 1;
    if (data && dl > 0)
        memcpy(s_cb_data, data, (size_t)dl);
    s_cb_data[dl] = '\0';
    s_cb_data_len = data_len;
    s_cb_ctx = ctx;
}

static void on_connected(void *ctx)
{
    s_conn_calls++;
    s_conn_ctx = ctx;
}

static void reset_cb(void)
{
    s_data_calls = s_conn_calls = 0;
    s_cb_topic[0] = s_cb_data[0] = '\0';
    s_cb_topic_len = s_cb_data_len = -1;
    s_cb_ctx = s_conn_ctx = NULL;
}

/* ==================== 用例 ==================== */

static void test_start_defaults(void)
{
    printf("[1] 默认配置启动\n");
    stub_reset();
    reset_cb();

    CHECK_EQ(mqtt_app_start(NULL), ESP_OK);
    CHECK_EQ(s_init_calls, 1);
    CHECK_STR(s_cfg.broker.address.uri, "mqtt://broker.test:1883");
    CHECK_STR(s_cfg.credentials.client_id, "default-client");
    CHECK(s_cfg.broker.verification.crt_bundle_attach == esp_crt_bundle_attach);
    CHECK_EQ(s_cfg.network.reconnect_timeout_ms, 3000);
    CHECK_EQ(s_cfg.task.stack_size, 8 * 1024);

    CHECK_EQ(s_reg_calls, 1);
    CHECK_EQ(s_reg_event, MQTT_EVENT_ANY);
    CHECK(s_handler != NULL);
    CHECK(s_handler_arg == NULL);
    CHECK_EQ(s_start_calls, 1);
    CHECK_STR(s_seq, "init>register>start");
    CHECK(mqtt_app_get_client() == FAKE_CLIENT);
    CHECK_EQ(s_destroy_calls, 0);

    /* 默认订阅主题: CONNECTED 时自动订阅 */
    esp_mqtt_event_t ev = {.client = FAKE_CLIENT};
    fire_event(MQTT_EVENT_CONNECTED, &ev);
    CHECK_EQ(s_sub_calls, 1);
    CHECK_STR(s_sub_topic, "default/topic");
    CHECK_EQ(s_sub_qos, 0);

    /* 重复启动: 直接拒绝且不重新初始化 */
    CHECK_EQ(mqtt_app_start(NULL), ESP_ERR_INVALID_STATE);
    CHECK_EQ(s_init_calls, 1);
    CHECK_EQ(s_start_calls, 1);

    mqtt_app_stop();
    CHECK_EQ(s_stop_calls, 1);
    CHECK_EQ(s_destroy_calls, 1);
    CHECK_STR(s_seq, "init>register>start>stop>destroy");
    CHECK(mqtt_app_get_client() == NULL);
}

static void test_runtime_override(void)
{
    printf("[2] 运行时覆盖 broker/client_id/订阅主题与回调\n");
    stub_reset();
    reset_cb();

    /* 配置字符串放在栈上, 返回后立刻覆盖: 组件内部必须拷贝订阅主题 */
    char topic[32];
    snprintf(topic, sizeof(topic), "%s", "user/topic/1");
    mqtt_app_config_t cfg = {
        .broker_uri = "mqtt://custom.host:8883",
        .client_id = "cid-42",
        .subscribe_topic = topic,
        .on_data = on_data,
        .on_connected = on_connected,
        .user_ctx = (void *)0x1234,
    };
    CHECK_EQ(mqtt_app_start(&cfg), ESP_OK);
    memset(topic, 'X', sizeof(topic) - 1);
    topic[sizeof(topic) - 1] = '\0';

    CHECK_STR(s_cfg.broker.address.uri, "mqtt://custom.host:8883");
    CHECK_STR(s_cfg.credentials.client_id, "cid-42");

    /* CONNECTED: 自动订阅(用拷贝后的主题), 并回调上线 */
    esp_mqtt_event_t ev = {.client = FAKE_CLIENT};
    fire_event(MQTT_EVENT_CONNECTED, &ev);
    CHECK_EQ(s_sub_calls, 1);
    CHECK_STR(s_sub_topic, "user/topic/1");
    CHECK_EQ(s_conn_calls, 1);
    CHECK(s_conn_ctx == (void *)0x1234);

    /* 重连再次 CONNECTED: 再订阅一次并再通知业务层 */
    fire_event(MQTT_EVENT_CONNECTED, &ev);
    CHECK_EQ(s_sub_calls, 2);
    CHECK_EQ(s_conn_calls, 2);

    mqtt_app_stop();
}

static void test_empty_topic_and_long_topic(void)
{
    printf("[3] 空主题关闭订阅 / 超长主题 128 字节截断\n");
    stub_reset();
    reset_cb();

    /* 非 NULL 空串 = 明确关闭自动订阅(覆盖 Kconfig 默认值), 上线回调仍触发 */
    mqtt_app_config_t cfg = {
        .subscribe_topic = "",
        .on_connected = on_connected,
        .user_ctx = (void *)0x55,
    };
    CHECK_EQ(mqtt_app_start(&cfg), ESP_OK);
    esp_mqtt_event_t ev = {.client = FAKE_CLIENT};
    fire_event(MQTT_EVENT_CONNECTED, &ev);
    CHECK_EQ(s_sub_calls, 0);
    CHECK_EQ(s_conn_calls, 1);
    CHECK(s_conn_ctx == (void *)0x55);

    /* 只有 on_connected 的配置: 回调置空后不崩溃 */
    mqtt_app_stop();
    reset_cb();

    /* 主题为 NULL = 用 Kconfig 缺省; 传入 200 字符则截断到 128 */
    char long_topic[201];
    memset(long_topic, 'a', 200);
    long_topic[200] = '\0';
    mqtt_app_config_t cfg2 = {.subscribe_topic = long_topic};
    CHECK_EQ(mqtt_app_start(&cfg2), ESP_OK);
    fire_event(MQTT_EVENT_CONNECTED, &ev);
    CHECK_EQ(s_sub_calls, 1);
    CHECK_EQ(strlen(s_sub_topic), 128);
    CHECK(strncmp(s_sub_topic, long_topic, 128) == 0);

    /* stop 后主题清空, 再次 start(NULL) 恢复 Kconfig 默认主题 */
    mqtt_app_stop();
    stub_reset();
    CHECK_EQ(mqtt_app_start(NULL), ESP_OK);
    fire_event(MQTT_EVENT_CONNECTED, &ev);
    CHECK_STR(s_sub_topic, "default/topic");
    mqtt_app_stop();
}

static void test_events(void)
{
    printf("[4] 事件分发: DATA 非 NUL 结尾载荷 / 各类状态事件 / 错误事件\n");
    stub_reset();
    reset_cb();

    /* 先验证无回调时收到 DATA/错误事件不会崩溃 */
    CHECK_EQ(mqtt_app_start(NULL), ESP_OK);
    char t0[8] = {'l', 'e', 'd', '0', '0', '2', 'Z', 'Z'};
    char d0[8] = {'o', 'n', 'X', 'X', 'X', 'X', 'X', 'X'};
    esp_mqtt_event_t ev0 = {.client = FAKE_CLIENT, .topic = t0, .topic_len = 6,
                            .data = d0, .data_len = 2};
    fire_event(MQTT_EVENT_DATA, &ev0);
    CHECK_EQ(s_data_calls, 0);
    mqtt_app_stop();
    stub_reset();

    /* 带回调启动 */
    mqtt_app_config_t cfg = {.on_data = on_data, .user_ctx = (void *)0xBEEF};
    CHECK_EQ(mqtt_app_start(&cfg), ESP_OK);

    /* DATA: 载荷不带 '\0', 必须按长度传递 */
    char topic[12] = {'l', 'e', 'd', '0', '0', '2', ' ', ' ', ' ', ' ', ' ', ' '};
    char data[12] = {'o', 'n', ',', '6', '0', 'X', 'X', 'X', 'X', 'X', 'X', 'X'};
    esp_mqtt_event_t ev = {.client = FAKE_CLIENT, .msg_id = 9,
                           .topic = topic, .topic_len = 6,
                           .data = data, .data_len = 5};
    fire_event(MQTT_EVENT_DATA, &ev);
    CHECK_EQ(s_data_calls, 1);
    CHECK_EQ(s_cb_topic_len, 6);
    CHECK_STR(s_cb_topic, "led002");
    CHECK_EQ(s_cb_data_len, 5);
    CHECK_STR(s_cb_data, "on,60");
    CHECK(s_cb_ctx == (void *)0xBEEF);

    /* 零长度载荷也转发 */
    ev.data_len = 0;
    fire_event(MQTT_EVENT_DATA, &ev);
    CHECK_EQ(s_data_calls, 2);
    CHECK_EQ(s_cb_data_len, 0);

    /* 其他事件(含 SUBSCRIBED 需要读 *event->data 返回码)不触发业务回调 */
    char rc = 0;
    esp_mqtt_event_t sub = {.client = FAKE_CLIENT, .msg_id = 3, .data = &rc, .data_len = 1};
    fire_event(MQTT_EVENT_DISCONNECTED, &ev);
    fire_event(MQTT_EVENT_SUBSCRIBED, &sub);
    fire_event(MQTT_EVENT_UNSUBSCRIBED, &ev);
    fire_event(MQTT_EVENT_PUBLISHED, &ev);
    fire_event((int32_t)MQTT_EVENT_BEFORE_CONNECT, &ev);
    fire_event(999, &ev);
    CHECK_EQ(s_data_calls, 2);

    esp_mqtt_error_codes_t errs = {
        .error_type = MQTT_ERROR_TYPE_TCP_TRANSPORT,
        .esp_tls_last_esp_err = 0x1234,
        .esp_tls_stack_err = 5,
        .esp_transport_sock_errno = 104,
    };
    esp_mqtt_event_t eerr = {.client = FAKE_CLIENT, .error_handle = &errs};
    fire_event(MQTT_EVENT_ERROR, &eerr);
    errs.error_type = MQTT_ERROR_TYPE_CONNECTION_REFUSED;
    errs.connect_return_code = 5;
    fire_event(MQTT_EVENT_ERROR, &eerr);
    errs.error_type = MQTT_ERROR_TYPE_NONE;
    fire_event(MQTT_EVENT_ERROR, &eerr);
    CHECK_EQ(s_data_calls, 2);

    /* stop 后回调被清空, 即使外部再触发事件也不再进业务回调 */
    reset_cb();
    mqtt_app_stop();
    fire_event(MQTT_EVENT_DATA, &ev);
    fire_event(MQTT_EVENT_CONNECTED, &ev);
    CHECK_EQ(s_data_calls, 0);
    /* 注意: 停止后 s_sub_topic 清空, 即使误触发 CONNECTED 也不会订阅 */
    CHECK_EQ(s_sub_calls, 0);
}

static void test_publish(void)
{
    printf("[5] publish 参数校验与转发\n");
    stub_reset();

    /* 未启动 */
    CHECK_EQ(mqtt_app_publish("t", "d", 1), ESP_ERR_INVALID_STATE);
    CHECK_EQ(s_pub_calls, 0);

    CHECK_EQ(mqtt_app_start(NULL), ESP_OK);

    /* topic 为 NULL */
    CHECK_EQ(mqtt_app_publish(NULL, "d", 1), ESP_ERR_INVALID_ARG);
    CHECK_EQ(s_pub_calls, 0);

    /* 正常 QoS0 发布 */
    CHECK_EQ(mqtt_app_publish("led002", "on,60", 5), ESP_OK);
    CHECK_EQ(s_pub_calls, 1);
    CHECK_STR(s_pub_topic, "led002");
    CHECK_STR(s_pub_data, "on,60");
    CHECK_EQ(s_pub_len, 5);
    CHECK_EQ(s_pub_qos, 0);
    CHECK_EQ(s_pub_retain, 0);

    /* data 为 NULL: 长度强制为 0, 仍转发 */
    CHECK_EQ(mqtt_app_publish("led002", NULL, 99), ESP_OK);
    CHECK_EQ(s_pub_calls, 2);
    CHECK_EQ(s_pub_len, 0);

    /* 载荷不要求 NUL 结尾: 中间含 0 字节按 len 原样传 */
    const char bin[4] = {'a', '\0', 'b', 'c'};
    CHECK_EQ(mqtt_app_publish("t", bin, 4), ESP_OK);
    CHECK_EQ(s_pub_calls, 3);
    CHECK_EQ(s_pub_len, 4);
    CHECK(s_pub_data[1] == '\0' && s_pub_data[2] == 'b' && s_pub_data[3] == 'c');

    /* 客户端拒绝入队(msg_id < 0) -> ESP_FAIL */
    s_pub_ret = -1;
    CHECK_EQ(mqtt_app_publish("t", "x", 1), ESP_FAIL);
    CHECK_EQ(s_pub_calls, 4);

    /* msg_id == 0 视为成功 */
    s_pub_ret = 0;
    CHECK_EQ(mqtt_app_publish("t", "x", 1), ESP_OK);

    mqtt_app_stop();
    CHECK_EQ(mqtt_app_publish("t", "x", 1), ESP_ERR_INVALID_STATE);
    CHECK_EQ(s_pub_calls, 5);
}

static void test_start_failures(void)
{
    printf("[6] 启动失败回滚与重试\n");
    stub_reset();

    /* init 失败 -> ESP_FAIL, 不注册不启动 */
    s_init_fail = 1;
    CHECK_EQ(mqtt_app_start(NULL), ESP_FAIL);
    CHECK_EQ(s_reg_calls, 0);
    CHECK_EQ(s_start_calls, 0);
    CHECK(mqtt_app_get_client() == NULL);
    CHECK_EQ(s_destroy_calls, 0);

    /* 恢复后重试成功 */
    s_init_fail = 0;
    CHECK_EQ(mqtt_app_start(NULL), ESP_OK);
    CHECK(mqtt_app_get_client() == FAKE_CLIENT);
    mqtt_app_stop();
    stub_reset();

    /* register 失败 -> 销毁回滚, 返回原始错误码 */
    s_reg_err = ESP_ERR_INVALID_ARG;
    CHECK_EQ(mqtt_app_start(NULL), ESP_ERR_INVALID_ARG);
    CHECK_EQ(s_start_calls, 0);
    CHECK_EQ(s_destroy_calls, 1);
    CHECK_STR(s_seq, "init>register>destroy");
    CHECK(mqtt_app_get_client() == NULL);
    CHECK_EQ(mqtt_app_publish("t", "d", 1), ESP_ERR_INVALID_STATE);

    /* 回滚后可以再次启动 */
    s_reg_err = ESP_OK;
    CHECK_EQ(mqtt_app_start(NULL), ESP_OK);
    CHECK(mqtt_app_get_client() == FAKE_CLIENT);
    mqtt_app_stop();
    stub_reset();

    /* start 失败 -> 销毁回滚, 返回原始错误码 */
    s_start_err = ESP_FAIL;
    CHECK_EQ(mqtt_app_start(NULL), ESP_FAIL);
    CHECK_EQ(s_destroy_calls, 1);
    CHECK_STR(s_seq, "init>register>start>destroy");
    CHECK(mqtt_app_get_client() == NULL);
    s_start_err = ESP_OK;
    CHECK_EQ(mqtt_app_start(NULL), ESP_OK);
    mqtt_app_stop();
}

static void test_stop_idempotent(void)
{
    printf("[7] stop 可重复调用、未启动无副作用、可重启\n");
    stub_reset();

    /* 从未启动: 不调用 stop/destroy */
    mqtt_app_stop();
    CHECK_EQ(s_stop_calls, 0);
    CHECK_EQ(s_destroy_calls, 0);

    CHECK_EQ(mqtt_app_start(NULL), ESP_OK);
    mqtt_app_stop();
    CHECK_EQ(s_stop_calls, 1);
    CHECK_EQ(s_destroy_calls, 1);
    mqtt_app_stop();
    CHECK_EQ(s_stop_calls, 1);
    CHECK_EQ(s_destroy_calls, 1);

    /* 重启后再 stop 仍正常 */
    CHECK_EQ(mqtt_app_start(NULL), ESP_OK);
    CHECK_EQ(s_init_calls, 2);
    CHECK_EQ(mqtt_app_start(NULL), ESP_ERR_INVALID_STATE);
    mqtt_app_stop();
    CHECK_EQ(s_destroy_calls, 2);
    CHECK(mqtt_app_get_client() == NULL);
}

int main(void)
{
    printf("case9: mqtt_app host test\n");
    test_start_defaults();
    test_runtime_override();
    test_empty_topic_and_long_topic();
    test_events();
    test_publish();
    test_start_failures();
    test_stop_idempotent();

    if (s_failed == 0)
    {
        printf("RESULT: PASS (%d checks)\n", s_checks);
        return 0;
    }
    printf("RESULT: FAIL (%d/%d checks failed)\n", s_failed, s_checks);
    return 1;
}
