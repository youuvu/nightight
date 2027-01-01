/*
 * SPDX-FileCopyrightText: 2021-2023 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

/**
 * @file dns_server.h
 * @brief 极简 DNS 服务器(配网劫持门户用): 把所有 A 查询解析到指定 IP 或网卡
 *
 * 来源: ESP-IDF examples/protocols/http_server/captive_portal。
 * 配网页所在 SoftAP 下, 手机访问任意域名都会被解析到本机, 从而自动弹出配置页。
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#ifndef DNS_SERVER_MAX_ITEMS
#define DNS_SERVER_MAX_ITEMS 1
#endif

/** @brief 便捷宏: 只配一条"域名 -> 网卡 IP"规则 */
#define DNS_SERVER_CONFIG_SINGLE(queried_name, netif_key)  {        \
        .num_of_entries = 1,                                        \
        .item = { { .name = queried_name, .if_key = netif_key } }   \
        }

/**
 * @brief 一条 DNS 规则: 域名 -> IP(或"用哪个网卡的 IP 应答")
 *
 * @note name 与 if_key 只保存指针、不做拷贝, 请使用字符串字面量,
 *       或保证它们在 DNS 服务器整个生命周期内有效。
 */
typedef struct dns_entry_pair {
    const char* name;       /**< 需应答的域名(精确匹配 DNS 查询的 name 字段) */
    const char* if_key;     /**< 用该网卡的 IP 应答; 为 NULL 时改用下面的静态 ip */
    esp_ip4_addr_t ip;      /**< 静态应答 IP(仅当 if_key == NULL 时有效) */
} dns_entry_pair_t;

/**
 * @brief DNS 服务器配置: 定义应答 A 类查询的规则集合
 *
 * @note 需要更多规则时, 在包含本头文件前定义 `DNS_SERVER_MAX_ITEMS`。
 * 示例: 两条静态 IP 规则
 * \code{.c}
 * #define DNS_SERVER_MAX_ITEMS 2
 * #include "dns_server.h"
 *
 * dns_server_config_t config = {
 *   .num_of_entries = 2,
 *   .item = { {.name = "my-esp32.com", .ip = { .addr = ESP_IP4TOADDR( 192, 168, 4, 1) } } ,
 *             {.name = "my-utils.com", .ip = { .addr = ESP_IP4TOADDR( 192, 168, 4, 100) } } } };
 * start_dns_server(&config);
 * \endcode
 */
typedef struct dns_server_config {
    int num_of_entries;                          /**< 配置中实际使用的规则条数 */
    dns_entry_pair_t item[DNS_SERVER_MAX_ITEMS]; /**< 规则数组 */
} dns_server_config_t;

/**
 * @brief DNS 服务器句柄
 */
typedef struct dns_server_handle *dns_server_handle_t;

/**
 * @brief 创建并启动一个极简 DNS 服务器
 *
 * 按配置规则应答所有 A 类(IPv4)查询; 每条规则给出 "域名 -> IPv4 地址" 或
 * "域名 -> 网卡 ID(用该网卡的 IPv4 地址应答)"。
 *
 * @param config 配置结构, 列出 (域名, IP/网卡 ID) 规则
 * @return 成功返回句柄; 失败返回 NULL
 */
dns_server_handle_t start_dns_server(dns_server_config_t *config);

/**
 * @brief 停止并销毁 DNS 服务器的任务与结构体
 * @param handle 待销毁的 DNS 服务器句柄
 */
void stop_dns_server(dns_server_handle_t handle);


#ifdef __cplusplus
}
#endif
