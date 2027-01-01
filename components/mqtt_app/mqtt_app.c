/**
 * @file mqtt_app.c
 * @brief MQTT 客户端封装实现
 *
 * @par 职责边界
 * 只封装客户端生命周期与事件分发;收到数据后做什么由 on_data 回调决定,
 * 何时启动由调用方决定(如应用层在 STA 联网后调用 mqtt_app_start)。
 */

#include <inttypes.h>
#include <string.h>

#include "esp_log.h"
#include "esp_check.h"
#include "sdkconfig.h"

#include "mqtt_client.h"
#include "esp_crt_bundle.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "mqtt_app.h"

#define MQTT_APP_TAG "mqtt_app"

#if CONFIG_MQTT_APP_BROKER_CERT_OVERRIDDEN
/* 运行时覆盖的 broker CA: Kconfig 里只给裸 base64 正文, 这里补上 PEM 头尾 */
static const char cert_override_pem[] =
    "-----BEGIN CERTIFICATE-----\n" CONFIG_MQTT_APP_BROKER_CERT_OVERRIDE "\n"
    "-----END CERTIFICATE-----";
#endif

#if CONFIG_MQTT_APP_CERT_VALIDATE_MOSQUITTO_CA
/**
 * @brief 内置的 Mosquitto CA certificate (mosquitto.org) 首/尾符号
 * @note 由 CMakeLists 的 EMBED_TXTFILES "mosquitto.org.crt" 生成,
 *       指向只读段里该 PEM 文件的首/尾地址; 传给 esp-mqtt 时只认首地址
 */
extern const uint8_t mosquitto_org_crt_start[] asm("_binary_mosquitto_org_crt_start");
extern const uint8_t mosquitto_org_crt_end[] asm("_binary_mosquitto_org_crt_end");
#endif

#define MQTT_APP_MAX_SUB_TOPIC_LEN 128

/* 客户端句柄; NULL = 未启动。生命周期由 s_lock 保护 */
static esp_mqtt_client_handle_t s_client = NULL;
/* 业务数据回调, 可为 NULL; 在 MQTT 客户端任务上下文被调用 */
static mqtt_app_data_cb_t s_data_cb = NULL;
/* 连接成功回调(每次 CONNECTED, 含自动重连), 可为 NULL */
static mqtt_app_connected_cb_t s_connected_cb = NULL;
/* 透传给 s_data_cb / s_connected_cb 的用户上下文 */
static void *s_user_ctx = NULL;
/* 自动订阅主题:组件内部保存副本——订阅发生在异步 CONNECTED 事件里,
 * 调用方传入字符串的存活期不受保证(可能是栈变量) */
static char s_sub_topic_buf[MQTT_APP_MAX_SUB_TOPIC_LEN + 1];
static const char *s_sub_topic = NULL; /* NULL = 不自动订阅 */
/* app_main 在 IP 事件与设置变更两处都会调用 mqtt_app_start/stop,
 * 必须串行化客户端生命周期, 否则一处 destroy 后另一处解引用 config 会崩溃 */
static SemaphoreHandle_t s_lock = NULL;
static portMUX_TYPE s_lock_init_mux = portMUX_INITIALIZER_UNLOCKED;

/**
 * @brief 懒创建并返回"客户端生命周期互斥量"
 * @return 互斥量句柄; 内存不足时返回 NULL(调用方仍须判空后继续, 此时降级为无锁)
 * @note 双检锁: 用 portMUX 临界区保护"首次创建", 避免两个任务同时
 *       xSemaphoreCreateMutex 造成泄漏/重复覆盖。
 *       临界区内只做赋值, 不 take 信号量(portMUX 临界区里不能阻塞)。
 */
static SemaphoreHandle_t mqtt_lock_get(void)
{
    portENTER_CRITICAL(&s_lock_init_mux);
    if (s_lock == NULL)
    {
        s_lock = xSemaphoreCreateMutex();
    }
    SemaphoreHandle_t lock = s_lock;
    portEXIT_CRITICAL(&s_lock_init_mux);
    return lock;
}

/**
 * @brief MQTT 事件分发: 组件只负责日志与"把数据交给业务层"
 * @param handler_args 注册时传入的参数(本组件传 NULL)
 * @param base         事件基(未使用)
 * @param event_id     事件 ID, 见 esp_mqtt_event_id_t
 * @param event_data   esp_mqtt_event_handle_t
 * @note 连接/重连/订阅均由客户端库自动处理; 订阅只在 CONNECTED 里发起一次,
 *       因为每次重连成功都会重新收到 CONNECTED。
 * @note 运行在 MQTT 客户端任务上下文(栈 8KB, 见 mqtt_app_start 里的说明),
 *       s_data_cb 也在这里同步执行, 回调里不要长时间阻塞。
 * @note MQTT_EVENT_DATA 的 topic/data 不带 '\0' 结尾, 长度分别在
 *       topic_len/data_len, 用 %.*s 或按长度拷贝。
 */
static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;
    esp_mqtt_client_handle_t client = event->client;
    int msg_id;

    switch ((esp_mqtt_event_id_t)event_id)
    {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(MQTT_APP_TAG, "MQTT_EVENT_CONNECTED");
        if (s_sub_topic && s_sub_topic[0] != '\0')
        {
            msg_id = esp_mqtt_client_subscribe(client, s_sub_topic, 0);
            ESP_LOGI(MQTT_APP_TAG, "subscribed '%s', msg_id=%d", s_sub_topic, msg_id);
        }
        /* 参考 ESPHome/Tasmota 的上线状态上报: 每次连上(含断线重连)通知业务层
         * 补发当前灯/占用状态, 避免服务器重启或离线期间 App 显示状态滞留。
         * 只置标志, 真正的 publish 交给业务任务, 避免与 mqtt_app_stop 死锁。 */
        if (s_connected_cb)
            s_connected_cb(s_user_ctx);
        break;
    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGI(MQTT_APP_TAG, "MQTT_EVENT_DISCONNECTED");
        break;
    case MQTT_EVENT_SUBSCRIBED:
        ESP_LOGI(MQTT_APP_TAG, "MQTT_EVENT_SUBSCRIBED, msg_id=%d, return code=0x%02x",
                 event->msg_id, (uint8_t)*event->data);
        break;
    case MQTT_EVENT_UNSUBSCRIBED:
        ESP_LOGI(MQTT_APP_TAG, "MQTT_EVENT_UNSUBSCRIBED, msg_id=%d", event->msg_id);
        break;
    case MQTT_EVENT_PUBLISHED:
        ESP_LOGI(MQTT_APP_TAG, "MQTT_EVENT_PUBLISHED, msg_id=%d", event->msg_id);
        break;
    case MQTT_EVENT_DATA:
        ESP_LOGI(MQTT_APP_TAG, "MQTT_EVENT_DATA: TOPIC=%.*s DATA=%.*s",
                 event->topic_len, event->topic, event->data_len, event->data);
        if (s_data_cb)
        {
            s_data_cb(event->topic, event->topic_len, event->data, event->data_len,
                      s_user_ctx);
        }
        break;
    case MQTT_EVENT_ERROR:
        ESP_LOGI(MQTT_APP_TAG, "MQTT_EVENT_ERROR");
        if (event->error_handle->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT)
        {
            ESP_LOGI(MQTT_APP_TAG, "Last error code reported from esp-tls: 0x%x",
                     event->error_handle->esp_tls_last_esp_err);
            ESP_LOGI(MQTT_APP_TAG, "Last tls stack error number: 0x%x",
                     event->error_handle->esp_tls_stack_err);
            ESP_LOGI(MQTT_APP_TAG, "Last captured errno : %d",
                     event->error_handle->esp_transport_sock_errno);
        }
        else if (event->error_handle->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED)
        {
            ESP_LOGI(MQTT_APP_TAG, "Connection refused error: 0x%x",
                     event->error_handle->connect_return_code);
        }
        else
        {
            ESP_LOGW(MQTT_APP_TAG, "Unknown error type: 0x%x",
                     event->error_handle->error_type);
        }
        break;
    default:
        ESP_LOGI(MQTT_APP_TAG, "Other event id:%d", event->event_id);
        break;
    }
}

/**
 * @brief 创建并启动 MQTT 客户端(已在运行则直接返回)
 * @param cfg 启动参数; NULL 表示全部用 Kconfig 缺省值, 且不注册回调
 * @return ESP_OK 已启动; ESP_ERR_INVALID_STATE 表示已有客户端在跑;
 *         ESP_FAIL 客户端创建失败; 其他为 esp_mqtt_client_register_event/
 *         esp_mqtt_client_start 的原始错误码(已回滚销毁客户端)
 * @note 字符串字段处理: broker_uri/client_id 空串视为"用 Kconfig";
 *       subscribe_topic 传非 NULL 空串 = 明确关闭自动订阅, 传 NULL = 用 Kconfig。
 *       订阅主题会 strlcpy 进组件内部缓冲, 因为真正订阅发生在异步的
 *       CONNECTED 事件里, 调用方的字符串那时可能已失效(比如是栈变量)。
 * @note 整个生命周期由 s_lock 串行化: app_main 的 IP 事件与设置变更两处都会
 *       调 start/stop, 不串行化会出现一处 destroy 后另一处解引用旧 config 崩溃。
 * @note subscribe_topic 不要超过 MQTT_APP_MAX_SUB_TOPIC_LEN(128) 字节:
 *       超出部分会被 strlcpy 静默截断, 变成一个订阅不到任何消息的主题
 */
esp_err_t mqtt_app_start(const mqtt_app_config_t *cfg)
{
    SemaphoreHandle_t lock = mqtt_lock_get();
    if (lock) xSemaphoreTake(lock, portMAX_DELAY);
    if (s_client != NULL)
    {
        if (lock) xSemaphoreGive(lock);
        ESP_LOGW(MQTT_APP_TAG, "already started");
        return ESP_ERR_INVALID_STATE;
    }

    const char *uri = (cfg && cfg->broker_uri && cfg->broker_uri[0])
                          ? cfg->broker_uri
                          : CONFIG_MQTT_APP_BROKER_URI;
    const char *client_id = (cfg && cfg->client_id && cfg->client_id[0])
                                ? cfg->client_id
                                : CONFIG_MQTT_APP_CLIENT_ID;
    /* 运行时显式传空串 = 关闭自动订阅;未指定则用 Kconfig。
     * 拷贝进组件内部缓冲,调用方字符串无需在本函数返回后继续有效 */
    const char *topic = (cfg && cfg->subscribe_topic != NULL)
                            ? cfg->subscribe_topic
                            : CONFIG_MQTT_APP_SUB_TOPIC;
    s_sub_topic = NULL;
    if (topic != NULL && topic[0] != '\0')
    {
        strlcpy(s_sub_topic_buf, topic, sizeof(s_sub_topic_buf));
        s_sub_topic = s_sub_topic_buf;
    }
    s_data_cb = cfg ? cfg->on_data : NULL;
    s_connected_cb = cfg ? cfg->on_connected : NULL;
    s_user_ctx = cfg ? cfg->user_ctx : NULL;

    const esp_mqtt_client_config_t mqtt_cfg = {
        .broker = {
            .address.uri = uri,
#if CONFIG_MQTT_APP_BROKER_CERT_OVERRIDDEN
            .verification.certificate = cert_override_pem,
#elif CONFIG_MQTT_APP_CERT_VALIDATE_MOSQUITTO_CA
            .verification.certificate = (const char *)mosquitto_org_crt_start,
#else
            .verification.crt_bundle_attach = esp_crt_bundle_attach,
#endif
        },
        .credentials = {
            .client_id = client_id,
        },
        /* 本工程的客户端在 BLE 初始化之前就启动(见 app_main 的 MQTT 预启动):
         * 那一刻可能还没拿到 IP, 首次连接必然失败, 默认 10s 的重连间隔会让巴法云
         * 上线太慢, 这里缩到 3s */
        .network = {
            .reconnect_timeout_ms = 3000,
        },
        /* mqtt 任务栈: 组件默认 6KB 不够 —— 事件回调 on_data 在本任务里执行,
         * 它会调 light_ctl 决策链(apply_light/定时/场景/LED 驱动/队列),
         * 总深度曾刚好打穿 6KB(栈溢出, smpipe_push_item 处 load access fault) */
        .task = {
            .stack_size = 8 * 1024,
        },
    };

    s_client = esp_mqtt_client_init(&mqtt_cfg);
    if (s_client == NULL)
    {
        if (lock) xSemaphoreGive(lock);
        return ESP_FAIL;
    }
    esp_err_t err = esp_mqtt_client_register_event(s_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    if (err == ESP_OK)
    {
        err = esp_mqtt_client_start(s_client);
    }
    if (err != ESP_OK)
    {
        esp_mqtt_client_destroy(s_client);
        s_client = NULL;
        if (lock) xSemaphoreGive(lock);
        return err;
    }
    ESP_LOGI(MQTT_APP_TAG, "started: broker=%s client_id=%s sub_topic='%s'",
             uri, client_id, (s_sub_topic && s_sub_topic[0]) ? s_sub_topic : "(none)");
    if (lock) xSemaphoreGive(lock);
    return ESP_OK;
}

/**
 * @brief 停止并销毁 MQTT 客户端, 清空回调与订阅主题
 * @note 可重复调用(未启动时只清状态); 内部先 stop 再 destroy,
 *       并持有 s_lock 防止与 mqtt_app_start/publish 交叉。
 * @note 会等待客户端任务退出, 不要在 MQTT 回调(客户端任务)内部调用,
 *       否则等自己退出会死锁。
 */
void mqtt_app_stop(void)
{
    SemaphoreHandle_t lock = mqtt_lock_get();
    if (lock) xSemaphoreTake(lock, portMAX_DELAY);
    if (s_client != NULL)
    {
        esp_mqtt_client_stop(s_client);
        esp_mqtt_client_destroy(s_client);
        s_client = NULL;
    }
    s_data_cb = NULL;
    s_connected_cb = NULL;
    s_user_ctx = NULL;
    s_sub_topic = NULL;
    if (lock) xSemaphoreGive(lock);
    ESP_LOGI(MQTT_APP_TAG, "stopped");
}

/**
 * @brief 发布一条 QoS0 消息
 * @param topic 主题, 不能为 NULL
 * @param data  载荷; 可为 NULL(此时强制按 len=0 发空消息)
 * @param len   载荷字节数(不是字符串长度, 不会自动补 '\0')
 * @return ESP_OK 已交给客户端; ESP_ERR_INVALID_STATE 未启动;
 *         ESP_ERR_INVALID_ARG topic 为 NULL; ESP_FAIL 客户端拒绝入队
 * @note QoS0 + retain=0: 返回 ESP_OK 只代表"已入队", 不保证对端收到;
 *       离线/断网时消息直接丢弃, 没有重传。
 * @note 持有 s_lock 调用 esp_mqtt_client_publish, 不要在高频路径里反复调用。
 */
esp_err_t mqtt_app_publish(const char *topic, const char *data, size_t len)
{
    SemaphoreHandle_t lock = mqtt_lock_get();
    if (lock) xSemaphoreTake(lock, portMAX_DELAY);
    esp_err_t ret;
    if (s_client == NULL)
    {
        ret = ESP_ERR_INVALID_STATE;
    }
    else if (topic == NULL)
    {
        ret = ESP_ERR_INVALID_ARG;
    }
    else
    {
        if (data == NULL) len = 0;
        int msg_id = esp_mqtt_client_publish(s_client, topic, data, (int)len, 0, 0);
        ret = (msg_id >= 0) ? ESP_OK : ESP_FAIL;
    }
    if (lock) xSemaphoreGive(lock);
    return ret;
}

/**
 * @brief 取底层客户端句柄(未启动返回 NULL)
 * @return esp_mqtt_client_handle_t; 客户端被 mqtt_app_stop 销毁后该指针即失效
 * @note 只读快照, 不持锁: 拿到句柄后不能假设它一直有效,
 *       也不要在外部对它 stop/destroy —— 生命周期归本组件管
 */
esp_mqtt_client_handle_t mqtt_app_get_client(void)
{
    return s_client;
}
