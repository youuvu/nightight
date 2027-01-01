/*
 * SPDX-FileCopyrightText: 2021-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

/**
 * @file dns_server.c
 * @brief 极简 DNS 服务器实现: 把 A 查询应答成指定 IP 或"某网卡的 IP"(劫持门户用)
 *
 * @par 来源
 * ESP-IDF 例程 examples/protocols/http_server/captive_portal/components/dns_server,
 * 接口说明见 include/dns_server.h。
 *
 * @par 行为
 * 监听 UDP 53 端口; 收到标准查询(OPCODE=0)且类型为 A(0x0001)时,
 * 按配置规则在报文尾部追加一条 A 记录应答。规则里的 if_key 非空则用该网卡
 * 当前的 IP 应答(captive_portal 传 "WIFI_AP_DEF", 于是任意域名都指向 SoftAP),
 * 否则用规则里写死的 ip。
 */

#include <sys/param.h>
#include <inttypes.h>

#include "esp_log.h"
#include "esp_system.h"
#include "esp_check.h"
#include "esp_netif.h"

#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include "lwip/netdb.h"
#include "dns_server.h"

#define DNS_PORT (53)
#define DNS_MAX_LEN (256)

#define OPCODE_MASK (0x7800)
#define QR_FLAG (1 << 7)
#define QD_TYPE_A (0x0001)
#define ANS_TTL_SEC (300)

static const char *TAG = "example_dns_redirect_server";

// DNS Header Packet
typedef struct __attribute__((__packed__))
{
    uint16_t id;
    uint16_t flags;
    uint16_t qd_count;
    uint16_t an_count;
    uint16_t ns_count;
    uint16_t ar_count;
} dns_header_t;

// DNS Question Packet
typedef struct
{
    uint16_t type;
    uint16_t class;
} dns_question_t;

// DNS Answer Packet
typedef struct __attribute__((__packed__))
{
    uint16_t ptr_offset;
    uint16_t type;
    uint16_t class;
    uint32_t ttl;
    uint16_t addr_len;
    uint32_t ip_addr;
} dns_answer_t;

// DNS server handle
struct dns_server_handle
{
    bool started;
    TaskHandle_t task;
    int num_of_entries;
    dns_entry_pair_t entry[];
};

/**
 * @brief 把 DNS 报文里的标签式域名(3www7example3com0)还原成点分域名(www.example.com)
 * @param raw_name            报文里名字的起始位置(指向第一个长度字节)
 * @param parsed_name         输出缓冲, 写入以 '\0' 结尾的点分域名
 * @param parsed_name_max_len parsed_name 的容量
 * @return 成功返回域名之后第一个字节的指针(即 QTYPE 的起点); 名字过长返回 NULL
 * @note 原英文说明: Parse the name from the packet from the DNS name format to a
 *       regular .-seperated name, returns the pointer to the next part of the packet
 * @note 不处理报文内的压缩指针(0xC0 xx): 长度字节会被当成 192 这样的超长标签,
 *       解出的名字必然超长并返回 NULL(问题区的域名通常不会压缩, 故实际影响小)
 * @note 长度字节按 char 读入, 遇到 >127 的字节会变成负数, 本函数对此没有保护
 */
static char *parse_dns_name(char *raw_name, char *parsed_name, size_t parsed_name_max_len)
{

    char *label = raw_name;
    char *name_itr = parsed_name;
    int name_len = 0;

    do
    {
        int sub_name_len = *label;
        // (len + 1) since we are adding  a '.'
        name_len += (sub_name_len + 1);
        if (name_len > parsed_name_max_len)
        {
            return NULL;
        }

        // Copy the sub name that follows the the label
        memcpy(name_itr, label + 1, sub_name_len);
        name_itr[sub_name_len] = '.';
        name_itr += (sub_name_len + 1);
        label += sub_name_len + 1;
    } while (*label != 0);

    // Terminate the final string, replacing the last '.'
    parsed_name[name_len - 1] = '\0';
    // Return pointer to first char after the name
    return label + 1;
}

/**
 * @brief 解析一条 DNS 查询, 就地拼出应答报文
 * @param req             收到的原始查询报文
 * @param req_len         查询报文长度
 * @param dns_reply       输出缓冲, 内容 = 原查询 + 尾部追加的应答记录
 * @param dns_reply_max_len 输出缓冲容量
 * @param h               DNS 服务器句柄, 用其中的规则表决定应答哪个 IP
 * @return >0 应答报文长度(可直接 sendto); 0/负数 表示不应答(调用方只打印错误)
 *
 * @note 收包缓冲只有 128B, 这里的长度检查(> dns_reply_max_len 直接 -1)是最后一道防线
 * @note 报文头是网络字节序, 读 flags/qd_count/type/class 必须 ntohs, 写回必须 htons
 * @note 应答记录里的 ptr_offset 用 0xC000 | 问题名偏移 的压缩指针指回问题区,
 *       所以应答体可以不带域名原文
 * @note 已知取舍: 多个问题共用同一段应答区(cur_ans_ptr 不向后推进), 只有单问题
 *       查询的应答是正确的; 且 an_count 直接按 qd_count 填, 未命中规则时
 *       会出现"声称有答案但没有答案体"的畸形包(单问题 A 查询场景下客户端可容忍)
 */
static int parse_dns_request(char *req, size_t req_len, char *dns_reply, size_t dns_reply_max_len, dns_server_handle_t h)
{
    if (req_len > dns_reply_max_len)
    {
        return -1;
    }

    // Prepare the reply
    memset(dns_reply, 0, dns_reply_max_len);
    memcpy(dns_reply, req, req_len);

    // Endianness of NW packet different from chip
    dns_header_t *header = (dns_header_t *)dns_reply;
    ESP_LOGD(TAG, "DNS query with header id: 0x%X, flags: 0x%X, qd_count: %d",
             ntohs(header->id), ntohs(header->flags), ntohs(header->qd_count));

    // Not a standard query (flags 是网络字节序, 必须先 ntohs 再取 OPCODE 位;
    // 旧代码直接对未转换的 uint16_t 做 & 0x7800, 在小端芯片上恒为 0, 非标准查询也会被回包)
    if ((ntohs(header->flags) & OPCODE_MASK) != 0)
    {
        return 0;
    }

    // Set question response flag
    header->flags |= QR_FLAG;

    uint16_t qd_count = ntohs(header->qd_count);
    header->an_count = htons(qd_count);

    int reply_len = qd_count * sizeof(dns_answer_t) + req_len;
    if (reply_len > dns_reply_max_len)
    {
        return -1;
    }

    // Pointer to current answer and question
    char *cur_ans_ptr = dns_reply + req_len;
    char *cur_qd_ptr = dns_reply + sizeof(dns_header_t);
    char name[128];

    // Respond to all questions based on configured rules
    for (int qd_i = 0; qd_i < qd_count; qd_i++)
    {
        char *name_end_ptr = parse_dns_name(cur_qd_ptr, name, sizeof(name));
        if (name_end_ptr == NULL)
        {
            ESP_LOGE(TAG, "Failed to parse DNS question: %s", cur_qd_ptr);
            return -1;
        }

        dns_question_t *question = (dns_question_t *)(name_end_ptr);
        uint16_t qd_type = ntohs(question->type);
        uint16_t qd_class = ntohs(question->class);

        ESP_LOGD(TAG, "Received type: %d | Class: %d | Question for: %s", qd_type, qd_class, name);

        if (qd_type == QD_TYPE_A)
        {
            esp_ip4_addr_t ip = {.addr = IPADDR_ANY};
            // Check the configured rules to decide whether to answer this question or not
            for (int i = 0; i < h->num_of_entries; ++i)
            {
                // check if the name either corresponds to the entry, or if we should answer to all queries ("*")
                if (strcmp(h->entry[i].name, "*") == 0 || strcmp(h->entry[i].name, name) == 0)
                {
                    if (h->entry[i].if_key)
                    {
                        esp_netif_ip_info_t ip_info;
                        esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey(h->entry[i].if_key), &ip_info);
                        ip.addr = ip_info.ip.addr;
                        break;
                    }
                    else if (h->entry[i].ip.addr != IPADDR_ANY)
                    {
                        ip.addr = h->entry[i].ip.addr;
                        break;
                    }
                }
            }
            if (ip.addr == IPADDR_ANY)
            { // no rule applies, continue with another question
                continue;
            }
            dns_answer_t *answer = (dns_answer_t *)cur_ans_ptr;

            answer->ptr_offset = htons(0xC000 | (cur_qd_ptr - dns_reply));
            answer->type = htons(qd_type);
            answer->class = htons(qd_class);
            answer->ttl = htonl(ANS_TTL_SEC);

            ESP_LOGD(TAG, "Answer with PTR offset: 0x%" PRIX16 " and IP 0x%" PRIX32, ntohs(answer->ptr_offset), ip.addr);

            answer->addr_len = htons(sizeof(ip.addr));
            answer->ip_addr = ip.addr;
        }
    }
    return reply_len;
}

/**
 * @brief DNS 服务器主任务: 建 UDP socket -> bind 53 -> 循环收包/回包
 * @param pvParameters dns_server_handle_t, 由 start_dns_server() 传入
 *
 * @note 原英文说明: Sets up a socket and listen for DNS queries,
 *       replies to all type A queries with the IP of the softAP
 * @note 每次 recvfrom 都阻塞且没有超时, 因此句柄里的 started 只在两次收包之间被检查;
 *       停止是靠 stop_dns_server() 直接 vTaskDelete 打断阻塞
 * @note bind 失败只打日志不退出: 代码会继续在未绑定的 socket 上 recvfrom,
 *       于是 53 端口被占用时表现为"收不到包"而不是任务退出
 * @note 本任务在 started=false 时应走到函数尾 vTaskDelete(NULL) 自删,
 *       但 stop_dns_server() 同时也会 vTaskDelete(handle->task),
 *       两条路径存在竞态(句柄可能已释放)
 * @note 栈 4096B, 优先级 5; 缓冲都在栈上: rx 128B + reply 256B
 */
void dns_server_task(void *pvParameters)
{
    char rx_buffer[128];
    char addr_str[128];
    int addr_family;
    int ip_protocol;
    dns_server_handle_t handle = pvParameters;

    while (handle->started)
    {

        struct sockaddr_in dest_addr;
        dest_addr.sin_addr.s_addr = htonl(INADDR_ANY);
        dest_addr.sin_family = AF_INET;
        dest_addr.sin_port = htons(DNS_PORT);
        addr_family = AF_INET;
        ip_protocol = IPPROTO_IP;
        inet_ntoa_r(dest_addr.sin_addr, addr_str, sizeof(addr_str) - 1);

        int sock = socket(addr_family, SOCK_DGRAM, ip_protocol);
        if (sock < 0)
        {
            ESP_LOGE(TAG, "Unable to create socket: errno %d", errno);
            break;
        }
        ESP_LOGI(TAG, "Socket created");

        int err = bind(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
        if (err < 0)
        {
            ESP_LOGE(TAG, "Socket unable to bind: errno %d", errno);
        }
        ESP_LOGI(TAG, "Socket bound, port %d", DNS_PORT);

        while (handle->started)
        {
            ESP_LOGI(TAG, "Waiting for data");
            struct sockaddr_in6 source_addr; // Large enough for both IPv4 or IPv6
            socklen_t socklen = sizeof(source_addr);
            int len = recvfrom(sock, rx_buffer, sizeof(rx_buffer) - 1, 0, (struct sockaddr *)&source_addr, &socklen);

            // Error occurred during receiving
            if (len < 0)
            {
                ESP_LOGE(TAG, "recvfrom failed: errno %d", errno);
                close(sock);
                break;
            }
            // Data received
            else
            {
                // Get the sender's ip address as string
                if (source_addr.sin6_family == PF_INET)
                {
                    inet_ntoa_r(((struct sockaddr_in *)&source_addr)->sin_addr.s_addr, addr_str, sizeof(addr_str) - 1);
                }
                else if (source_addr.sin6_family == PF_INET6)
                {
                    inet6_ntoa_r(source_addr.sin6_addr, addr_str, sizeof(addr_str) - 1);
                }

                // Null-terminate whatever we received and treat like a string...
                rx_buffer[len] = 0;

                char reply[DNS_MAX_LEN];
                int reply_len = parse_dns_request(rx_buffer, len, reply, DNS_MAX_LEN, handle);

                ESP_LOGI(TAG, "Received %d bytes from %s | DNS reply with len: %d", len, addr_str, reply_len);
                if (reply_len <= 0)
                {
                    ESP_LOGE(TAG, "Failed to prepare a DNS reply");
                }
                else
                {
                    int err = sendto(sock, reply, reply_len, 0, (struct sockaddr *)&source_addr, sizeof(source_addr));
                    if (err < 0)
                    {
                        ESP_LOGE(TAG, "Error occurred during sending: errno %d", errno);
                        break;
                    }
                }
            }
        }

        if (sock != -1)
        {
            ESP_LOGE(TAG, "Shutting down socket");
            shutdown(sock, 0);
            close(sock);
        }
    }
    vTaskDelete(NULL);
}

/**
 * @brief 创建 DNS 服务器句柄并把规则表拷进句柄, 然后起任务
 * @param config 规则表(num_of_entries + item[]), 不可为 NULL
 * @return 成功返回句柄; calloc 失败返回 NULL
 * @note 句柄是"结构体 + 变长规则数组"一次 calloc, 所以规则内容被深拷贝,
 *       调用返回后 config 可以释放(但 config->item 里的 name/if_key 仍只是指针)
 * @note xTaskCreate 的返回值没有检查: 任务创建失败时句柄依旧返回, 只是没有人收包
 * @note 任务一创建就开始 bind 53, 必须在 esp_netif/lwIP 就绪(AP 已启动)之后调用
 */
dns_server_handle_t start_dns_server(dns_server_config_t *config)
{
    dns_server_handle_t handle = calloc(1, sizeof(struct dns_server_handle) + config->num_of_entries * sizeof(dns_entry_pair_t));
    ESP_RETURN_ON_FALSE(handle, NULL, TAG, "Failed to allocate dns server handle");

    handle->started = true;
    handle->num_of_entries = config->num_of_entries;
    memcpy(handle->entry, config->item, config->num_of_entries * sizeof(dns_entry_pair_t));

    xTaskCreate(dns_server_task, "dns_server", 4096, handle, 5, &handle->task);
    return handle;
}

/**
 * @brief 停止 DNS 服务器并释放句柄
 * @param handle start_dns_server() 返回的句柄; 传 NULL 时什么也不做
 * @note 置 started=false 后直接 vTaskDelete: 任务此时通常阻塞在 recvfrom 上,
 *       socket 由任务自己关闭, 因此这里不会显式 close(重启前不必等端口释放)
 * @note 调用返回后句柄内存已被 free, 不能再次使用/重复 stop
 */
void stop_dns_server(dns_server_handle_t handle)
{
    if (handle)
    {
        handle->started = false;
        vTaskDelete(handle->task);
        free(handle);
    }
}
