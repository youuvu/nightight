/*
 * mqtt_app — 可移植的 MQTT 客户端封装组件
 *
 * 职责:
 *   - 封装 espressif/mqtt 客户端:创建、事件分发、自动重连(库自带)
 *   - broker/client_id/订阅主题/证书校验方式由 Kconfig 缺省,运行时可覆盖
 *   - 把 MQTT 事件中的"业务数据"(收到的消息)通过回调交给应用层
 *
 * 边界:组件内不含业务逻辑;何时启动(如"连上 WiFi 之后")、
 * 收到数据后做什么,全部由应用层决定:
 *   应用层:  WiFi 拿到 IP → mqtt_app_start()  →  on_data 回调里处理消息
 */

#pragma once

#include <stddef.h>

#include "esp_err.h"
#include "mqtt_client.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 收到 MQTT 数据消息的回调(业务钩子)
 *
 * @note 在 MQTT 客户端任务上下文中调用,请勿长时间阻塞;
 *       建议投递队列或另起任务处理。
 */
typedef void (*mqtt_app_data_cb_t)(const char *topic, int topic_len,
                                   const char *data, int data_len,
                                   void *user_ctx);

/**
 * @brief MQTT 连接成功回调(每次 CONNECTED 都会触发, 含库自动重连)
 *
 * @note 运行在 MQTT 客户端任务上下文;只应做置标志/发通知等轻量动作,
 *       不要在此回调里调用 mqtt_app_publish()/mqtt_app_stop():
 *       它们要拿组件生命周期锁, 与 mqtt_app_stop() 等待本任务退出时会死锁。
 */
typedef void (*mqtt_app_connected_cb_t)(void *user_ctx);

/**
 * @brief MQTT 启动参数(NULL 字段用组件 Kconfig 缺省值)
 *
 * @note 字符串字段(broker_uri/client_id/subscribe_topic)在调用时由组件
 *       内部拷贝,调用方的字符串无需在 mqtt_app_start 返回后继续有效。
 */
typedef struct {
    const char *broker_uri;            /* NULL/空串 = 缺省值 */
    const char *client_id;             /* NULL/空串 = 缺省值 */
    const char *subscribe_topic;       /* NULL/空串 = 不自动订阅(覆盖 Kconfig) */
    mqtt_app_data_cb_t on_data;        /* 收到消息的回调(可为 NULL) */
    mqtt_app_connected_cb_t on_connected; /* 每次连接成功(含重连)的通知(可为 NULL) */
    void *user_ctx;                    /* 透传给上面两个回调 */
} mqtt_app_config_t;

/**
 * @brief 创建并启动 MQTT 客户端
 *
 * 连接/订阅/重连均由客户端库自动处理;连接成功后自动订阅订阅主题。
 * @param cfg 启动参数,可传 NULL(全用缺省值)
 * @note 建议在设备已联网(有 IP)之后调用
 */
esp_err_t mqtt_app_start(const mqtt_app_config_t *cfg);

/**
 * @brief 停止并销毁 MQTT 客户端
 */
void mqtt_app_stop(void);

/**
 * @brief 发布一条 QoS0 消息
 * @return ESP_OK 已加入发送队列;未启动时返回 ESP_ERR_INVALID_STATE
 */
esp_err_t mqtt_app_publish(const char *topic, const char *data, size_t len);

/**
 * @brief 获取底层客户端句柄(未启动返回 NULL)
 */
esp_mqtt_client_handle_t mqtt_app_get_client(void);

#ifdef __cplusplus
}
#endif
