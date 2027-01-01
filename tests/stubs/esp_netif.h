/**
 * @file tests/stubs/esp_netif.h
 * @brief 主机侧测试用 esp_netif 桩(仅 IP 信息查询)
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

typedef struct
{
    uint32_t addr;
} esp_ip4_addr_t;

typedef struct
{
    esp_ip4_addr_t ip;
    esp_ip4_addr_t netmask;
    esp_ip4_addr_t gw;
} esp_netif_ip_info_t;

typedef void *esp_netif_t;

#define IPADDR_ANY ((uint32_t)0)

esp_netif_t esp_netif_get_handle_from_ifkey(const char *if_key);
esp_err_t esp_netif_get_ip_info(esp_netif_t netif, esp_netif_ip_info_t *ip_info);
