/**
 * @file test_dns_server.c
 * @brief 测试案例 11: 配网 DNS 劫持服务器 (dns_server) 主机侧测试 (不需要开发板)
 *
 * 用 BSD socket 桩(可排队收包、记录发包/绑定/关闭) + esp_netif 桩驱动真实 dns_server.c:
 * 覆盖 DNS 查询解析与应答拼装(压缩指针/类型/类/TTL/4 字节 IP)、通配与精确域名规则、
 *      网卡 IP 应答与静态 IP 应答、规则跳过(IP 为 0)、非 A 查询、qd=0、非标准 OPCODE、
 *      多问题已知限制、畸形长标签健壮性、IPv4/IPv6 来源地址日志、socket/bind/recv/send
 *      失败处理、句柄深拷贝与停止释放。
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
#include "esp_netif.h"
#include "lwip/sockets.h"

#include "dns_server.h"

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

#define CHECK_MEM(got, want, n)                                            \
    do {                                                                   \
        const void *_g = (got), *_w = (want);                              \
        int _n = (int)(n);                                                 \
        s_checks++;                                                        \
        if (memcmp(_g, _w, (size_t)_n) != 0) {                             \
            s_failed++;                                                    \
            printf("  [FAIL] %s:%d  memcmp(%s) failed\n", __FILE__,        \
                   __LINE__, #got);                                        \
        }                                                                  \
    } while (0)

/* ==================== 报文构造/解析辅助 ==================== */

static void put16_be(unsigned char *p, uint16_t v)
{
    p[0] = (unsigned char)(v >> 8);
    p[1] = (unsigned char)(v & 0xFF);
}

static uint16_t get16_be(const unsigned char *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static uint32_t get32_be(const unsigned char *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

/* 编码域名: www.example.com -> 3www7example3com0 */
static int put_name(unsigned char *p, const char *name)
{
    int n = 0;
    const char *s = name;
    while (*s)
    {
        const char *dot = strchr(s, '.');
        int len = dot ? (int)(dot - s) : (int)strlen(s);
        p[n++] = (unsigned char)len;
        memcpy(p + n, s, (size_t)len);
        n += len;
        s = dot ? dot + 1 : s + len;
    }
    p[n++] = 0;
    return n;
}

/* 构造标准查询报文; types 为每个问题的 QTYPE(可传 NULL 用 A) */
static int build_query(unsigned char *buf, uint16_t id, uint16_t flags, int qd,
                       const char *const *names, const uint16_t *types)
{
    memset(buf, 0, 12);
    put16_be(buf + 0, id);
    put16_be(buf + 2, flags);
    put16_be(buf + 4, (uint16_t)qd);
    int n = 12;
    for (int i = 0; i < qd; i++)
    {
        n += put_name(buf + n, names[i]);
        put16_be(buf + n, types ? types[i] : 0x0001);
        n += 2;
        put16_be(buf + n, 0x0001); /* QCLASS IN */
        n += 2;
    }
    return n;
}

/* ==================== 桩状态 ==================== */

typedef struct
{
    unsigned char data[200];
    int len;
    int is_err;
    uint16_t family;
} rx_pkt_t;

static rx_pkt_t s_rx[8];
static int s_rx_head, s_rx_tail;
static int s_rx_calls;

static int s_socket_calls, s_socket_fail;
static int s_sock_domain, s_sock_type, s_sock_proto;
static int s_bind_calls, s_bind_fail, s_bind_port, s_bind_family;
static uint32_t s_bind_addr;
static int s_close_calls, s_shutdown_calls;
static int s_send_calls, s_send_fail;
static unsigned char s_sent[512];
static int s_sent_len;
static int s_sent_family;
static socklen_t s_sent_dest_len;

static int s_ntoa_calls, s_nto6_calls;

static TaskFunction_t s_task_fn;
static void *s_task_arg;
static int s_task_bad_arg;
static int s_task_created;
static char s_task_name[32];
static int s_task_stack, s_task_prio;
static int s_delete_calls;
static void *s_delete_arg;
static int s_task_handle_slot;

static int s_ifkey_calls;
static char s_ifkey[32];
static int s_ipinfo_calls;
static uint32_t s_netif_ip; /* 已是网络字节序数值(htonl 后) */

static jmp_buf s_esc;

/* ---- esp_netif 桩 ---- */
esp_netif_t esp_netif_get_handle_from_ifkey(const char *if_key)
{
    s_ifkey_calls++;
    snprintf(s_ifkey, sizeof(s_ifkey), "%s", if_key ? if_key : "(null)");
    return (esp_netif_t)0x77;
}

esp_err_t esp_netif_get_ip_info(esp_netif_t netif, esp_netif_ip_info_t *ip_info)
{
    (void)netif;
    s_ipinfo_calls++;
    memset(ip_info, 0, sizeof(*ip_info));
    ip_info->ip.addr = s_netif_ip;
    ip_info->netmask.addr = htonl(0xFFFFFF00u);
    ip_info->gw.addr = s_netif_ip;
    return ESP_OK;
}

/* ---- BSD socket 桩 ---- */
char *test_inet_ntoa_r(const void *addr, char *buf, int buflen)
{
    (void)addr;
    s_ntoa_calls++;
    snprintf(buf, (size_t)buflen, "192.168.4.2");
    return buf;
}

char *test_inet6_ntoa_r(const void *addr, char *buf, int buflen)
{
    (void)addr;
    s_nto6_calls++;
    snprintf(buf, (size_t)buflen, "fe80::1");
    return buf;
}

int socket(int domain, int type, int protocol)
{
    s_socket_calls++;
    s_sock_domain = domain;
    s_sock_type = type;
    s_sock_proto = protocol;
    return s_socket_fail ? -1 : 55;
}

int bind(int sockfd, const struct sockaddr *addr, socklen_t addrlen)
{
    (void)sockfd;
    (void)addrlen;
    s_bind_calls++;
    const struct sockaddr_in *in = (const struct sockaddr_in *)addr;
    s_bind_family = in->sin_family;
    s_bind_port = ntohs(in->sin_port);
    s_bind_addr = in->sin_addr.s_addr;
    return s_bind_fail ? -1 : 0;
}

int recvfrom(int sockfd, void *buf, size_t len, int flags,
             struct sockaddr *src_addr, socklen_t *addrlen)
{
    (void)sockfd;
    (void)flags;
    s_rx_calls++;
    if (s_rx_head >= s_rx_tail)
        longjmp(s_esc, 1); /* 无更多数据: 模拟阻塞, 跳回测试 */
    rx_pkt_t *p = &s_rx[s_rx_head++];
    struct sockaddr_in6 *sa = (struct sockaddr_in6 *)src_addr;
    memset(sa, 0, sizeof(*sa));
    sa->sin6_family = p->family;
    if (addrlen)
        *addrlen = (socklen_t)sizeof(struct sockaddr_in6);
    if (p->is_err)
        return -1;
    int n = p->len < (int)len ? p->len : (int)len;
    memcpy(buf, p->data, (size_t)n);
    return n;
}

int sendto(int sockfd, const void *buf, size_t len, int flags,
           const struct sockaddr *dest_addr, socklen_t addrlen)
{
    (void)sockfd;
    (void)flags;
    s_send_calls++;
    if (!s_send_fail)
    {
        int n = (int)len < (int)sizeof(s_sent) ? (int)len : (int)sizeof(s_sent);
        memcpy(s_sent, buf, (size_t)n);
        s_sent_len = (int)len;
    }
    if (dest_addr)
        s_sent_family = ((const struct sockaddr_in6 *)dest_addr)->sin6_family;
    s_sent_dest_len = addrlen;
    return s_send_fail ? -1 : (int)len;
}

int shutdown(int sockfd, int how)
{
    (void)sockfd;
    (void)how;
    s_shutdown_calls++;
    return 0;
}

int close(int fd)
{
    (void)fd;
    s_close_calls++;
    return 0;
}

/* ---- FreeRTOS 任务桩 ---- */
BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack,
                       void *arg, UBaseType_t prio, TaskHandle_t *out)
{
    s_task_fn = fn;
    s_task_arg = arg;
    s_task_bad_arg = (arg == NULL);
    s_task_created++;
    snprintf(s_task_name, sizeof(s_task_name), "%s", name ? name : "(null)");
    s_task_stack = (int)stack;
    s_task_prio = (int)prio;
    if (out)
        *out = (TaskHandle_t)&s_task_handle_slot;
    return pdPASS;
}

void vTaskDelete(TaskHandle_t t)
{
    s_delete_calls++;
    s_delete_arg = t;
}

void vTaskDelay(TickType_t ticks)
{
    (void)ticks;
}

/* ==================== 测试辅助 ==================== */

static void stub_clear(void)
{
    s_rx_head = s_rx_tail = s_rx_calls = 0;
    s_socket_calls = s_socket_fail = 0;
    s_sock_domain = s_sock_type = s_sock_proto = -1;
    s_bind_calls = s_bind_fail = 0;
    s_bind_port = -1;
    s_bind_family = -1;
    s_bind_addr = 0xDEADBEEF;
    s_close_calls = s_shutdown_calls = 0;
    s_send_calls = s_send_fail = 0;
    s_sent_len = 0;
    s_sent_family = -1;
    s_sent_dest_len = 0;
    memset(s_sent, 0, sizeof(s_sent));
    s_ntoa_calls = s_nto6_calls = 0;
    s_task_fn = NULL;
    s_task_arg = NULL;
    s_task_bad_arg = 0;
    s_task_created = 0;
    s_task_name[0] = '\0';
    s_task_stack = s_task_prio = 0;
    s_delete_calls = 0;
    s_delete_arg = NULL;
    s_ifkey_calls = s_ipinfo_calls = 0;
    s_ifkey[0] = '\0';
    s_netif_ip = htonl(0xC0A80401u); /* 192.168.4.1 */
}

static void queue_pkt(const unsigned char *data, int len, uint16_t family)
{
    rx_pkt_t *p = &s_rx[s_rx_tail++];
    memset(p, 0, sizeof(*p));
    memcpy(p->data, data, (size_t)len);
    p->len = len;
    p->family = family;
}

static void queue_err(uint16_t family)
{
    rx_pkt_t *p = &s_rx[s_rx_tail++];
    memset(p, 0, sizeof(*p));
    p->is_err = 1;
    p->family = family;
}

/* 运行 dns_server_task 直到 recvfrom 队列排空(被 longjmp 带回) */
static int task_step(void)
{
    if (setjmp(s_esc) == 0)
    {
        s_task_fn(s_task_arg);
        return 0;
    }
    return 1;
}

typedef struct
{
    uint16_t id;
    uint16_t flags;
    uint16_t qd;
    uint16_t an;
    uint16_t ns;
    uint16_t ar;
} hdr_t;

static hdr_t parse_hdr(const unsigned char *p)
{
    hdr_t h;
    h.id = get16_be(p + 0);
    h.flags = get16_be(p + 2);
    h.qd = get16_be(p + 4);
    h.an = get16_be(p + 6);
    h.ns = get16_be(p + 8);
    h.ar = get16_be(p + 10);
    return h;
}

/* 校验应答报文尾部追加的一条 A 记录 */
static void expect_answer(const unsigned char *reply, int req_len, const uint8_t ip[4])
{
    const unsigned char *a = reply + req_len;
    CHECK_EQ(get16_be(a + 0), 0xC00Cu); /* 压缩指针 -> 问题名偏移 12 */
    CHECK_EQ(get16_be(a + 2), 0x0001u); /* TYPE A */
    CHECK_EQ(get16_be(a + 4), 0x0001u); /* CLASS IN */
    CHECK_EQ(get32_be(a + 6), 300u);    /* TTL */
    CHECK_EQ(get16_be(a + 10), 4u);     /* RDLENGTH */
    CHECK_MEM(a + 12, ip, 4);
}

static void expect_zero_answer(const unsigned char *reply, int req_len)
{
    static const unsigned char zero[16] = {0};
    CHECK_MEM(reply + req_len, zero, 16);
}

/* 单条规则构造 */
static dns_server_config_t cfg_one(const char *name, const char *if_key, uint32_t ip_net_order)
{
    dns_server_config_t c;
    memset(&c, 0, sizeof(c));
    c.num_of_entries = 1;
    c.item[0].name = name;
    c.item[0].if_key = if_key;
    c.item[0].ip.addr = ip_net_order;
    return c;
}

/* ==================== 用例 ==================== */

static void test_wildcard_ifkey_answer(void)
{
    printf("[1] 通配规则 + 网卡 IP 应答: 报文格式/压缩指针/TTL/来源地址\n");
    stub_clear();

    unsigned char req[128];
    const char *names[1] = {"www.example.com"};
    int req_len = build_query(req, 0x1234, 0x0100, 1, names, NULL);

    /* 配置放栈上, start 后立刻改掉, 验证句柄深拷贝 */
    dns_server_config_t cfg = cfg_one("*", "WIFI_AP_DEF", 0);
    dns_server_handle_t h = start_dns_server(&cfg);
    CHECK(h != NULL);
    CHECK_EQ(s_task_created, 1);
    CHECK(!s_task_bad_arg);
    CHECK(strcmp(s_task_name, "dns_server") == 0);
    CHECK_EQ(s_task_stack, 4096);
    CHECK_EQ(s_task_prio, 5);
    CHECK(s_task_arg == h);
    cfg.item[0].if_key = NULL;
    cfg.item[0].ip.addr = htonl(0x0A090909u);
    cfg.num_of_entries = 0;

    queue_pkt(req, req_len, PF_INET);
    CHECK_EQ(task_step(), 1); /* 处理完队列后阻塞在 recvfrom */

    CHECK_EQ(s_socket_calls, 1);
    CHECK_EQ(s_sock_domain, AF_INET);
    CHECK_EQ(s_sock_type, SOCK_DGRAM);
    CHECK_EQ(s_sock_proto, IPPROTO_IP);
    CHECK_EQ(s_bind_calls, 1);
    CHECK_EQ(s_bind_family, AF_INET);
    CHECK_EQ(s_bind_port, 53);
    CHECK_EQ(s_bind_addr, INADDR_ANY);
    CHECK_EQ(s_rx_calls, 2); /* 1 个数据包 + 1 次空队列跳出 */

    CHECK_EQ(s_send_calls, 1);
    CHECK_EQ(s_sent_len, req_len + 16);
    CHECK_EQ(s_sent_dest_len, (int)sizeof(struct sockaddr_in6));
    CHECK_EQ(s_sent_family, PF_INET);
    /* 每轮外层循环先对绑定地址调一次 inet_ntoa_r, 收到包后再对来源地址调一次 */
    CHECK_EQ(s_ntoa_calls, 2);
    CHECK_EQ(s_nto6_calls, 0);

    /* 头部: 原 ID 保留、QR=1、问题/应答计数 */
    hdr_t hd = parse_hdr(s_sent);
    CHECK_EQ(hd.id, 0x1234);
    CHECK_EQ(hd.flags, 0x8100);
    CHECK_EQ(hd.qd, 1);
    CHECK_EQ(hd.an, 1);
    CHECK_EQ(hd.ns, 0);
    CHECK_EQ(hd.ar, 0);
    /* 问题区原样回显 */
    CHECK_MEM(s_sent + 12, req + 12, req_len - 12);

    /* 规则走 if_key: 盘查网卡句柄与 IP, 应答 192.168.4.1 */
    CHECK_EQ(s_ifkey_calls, 1);
    CHECK(strcmp(s_ifkey, "WIFI_AP_DEF") == 0);
    CHECK_EQ(s_ipinfo_calls, 1);
    static const uint8_t ap_ip[4] = {192, 168, 4, 1};
    expect_answer(s_sent, req_len, ap_ip);

    stop_dns_server(h);
    CHECK_EQ(s_delete_calls, 1);
    CHECK(s_delete_arg == (void *)&s_task_handle_slot);
    stop_dns_server(NULL); /* 空句柄无操作 */
    CHECK_EQ(s_delete_calls, 1);
}

static void test_exact_and_static_rules(void)
{
    printf("[2] 精确域名 + 静态 IP 与未命中行为\n");
    stub_clear();

    unsigned char req[128];
    const char *q1[1] = {"led.local"};
    int l1 = build_query(req, 1, 0x0100, 1, q1, NULL);

    /* 精确规则 led.local -> 10.0.0.1(DNS_SERVER_MAX_ITEMS 默认 1, 只配一条) */
    dns_server_config_t cfg = cfg_one("led.local", NULL, htonl(0x0A000001u));
    dns_server_handle_t h = start_dns_server(&cfg);

    /* 精确匹配 led.local 命中第一条静态规则 */
    queue_pkt(req, l1, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_send_calls, 1);
    static const uint8_t ip1[4] = {10, 0, 0, 1};
    expect_answer(s_sent, l1, ip1);
    CHECK_EQ(s_ifkey_calls, 0); /* 未走网卡规则 */
    CHECK_EQ(s_ntoa_calls, 2); /* 绑定地址 1 次 + 来源地址 1 次 */

    /* 同进程再起一个只有通配规则的服务器: 查询 other.local 命中通配 */
    stop_dns_server(h);
    stub_clear();
    const char *q2[1] = {"other.local"};
    int l2 = build_query(req, 2, 0x0100, 1, q2, NULL);
    dns_server_config_t cfg_wild = cfg_one("*", "WIFI_AP_DEF", 0);
    h = start_dns_server(&cfg_wild);
    queue_pkt(req, l2, PF_INET);
    CHECK_EQ(task_step(), 1);
    static const uint8_t ap_ip[4] = {192, 168, 4, 1};
    expect_answer(s_sent, l2, ap_ip);
    stop_dns_server(h);

    /* 只有精确规则时: 域名大小写不同/不匹配 -> 不应答 IP(答案区全 0), 但仍回包 */
    stub_clear();
    const char *q3[1] = {"LED.local"};
    int l3 = build_query(req, 3, 0x0100, 1, q3, NULL);
    dns_server_config_t cfg_exact = cfg_one("led.local", NULL, htonl(0x0A000001u));
    h = start_dns_server(&cfg_exact);
    queue_pkt(req, l3, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_send_calls, 1);
    CHECK_EQ(s_sent_len, l3 + 16);
    hdr_t hd = parse_hdr(s_sent);
    CHECK_EQ(hd.an, 1); /* 已知取舍: an_count 按 qd_count 填 */
    expect_zero_answer(s_sent, l3);
    /* 同一配置再查完全匹配的 led.local */
    int l4 = build_query(req, 4, 0x0100, 1, q1, NULL);
    s_rx_head = s_rx_tail = 0;
    queue_pkt(req, l4, PF_INET);
    CHECK_EQ(task_step(), 1);
    static const uint8_t ip1b[4] = {10, 0, 0, 1};
    expect_answer(s_sent, l4, ip1b);
    stop_dns_server(h);
}

static void test_rule_skip_cases(void)
{
    printf("[3] 规则跳过(静态/网卡 IP 为 0)与非 A 查询\n");
    stub_clear();

    unsigned char req[128];
    const char *q[1] = {"anything.example"};
    int l = build_query(req, 0x10, 0x0100, 1, q, NULL);

    /* 通配规则但静态 IP 为 0.0.0.0 -> 视为未命中, 答案区为 0 */
    dns_server_config_t cfg = cfg_one("*", NULL, 0);
    dns_server_handle_t h = start_dns_server(&cfg);
    queue_pkt(req, l, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_send_calls, 1);
    CHECK_EQ(s_sent_len, l + 16);
    expect_zero_answer(s_sent, l);
    CHECK_EQ(s_ifkey_calls, 0);
    stop_dns_server(h);

    /* 通配规则 if_key 存在但网卡 IP 为 0 -> 同样跳过 */
    stub_clear();
    s_netif_ip = 0;
    dns_server_config_t cfg2 = cfg_one("*", "WIFI_AP_DEF", 0);
    h = start_dns_server(&cfg2);
    queue_pkt(req, l, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_send_calls, 1);
    expect_zero_answer(s_sent, l);
    CHECK_EQ(s_ifkey_calls, 1);
    CHECK_EQ(s_ipinfo_calls, 1);
    stop_dns_server(h);

    /* 静态 IP 规则优先于 if_key(if_key 为 NULL 时不查网卡) */
    stub_clear();
    dns_server_config_t cfg3 = cfg_one("*", NULL, htonl(0x08080808u));
    h = start_dns_server(&cfg3);
    queue_pkt(req, l, PF_INET);
    CHECK_EQ(task_step(), 1);
    static const uint8_t ip8[4] = {8, 8, 8, 8};
    expect_answer(s_sent, l, ip8);
    CHECK_EQ(s_ifkey_calls, 0);
    stop_dns_server(h);

    /* AAAA 查询(非 A): 不写答案, 但头部 an_count 仍为 1 且回包 */
    stub_clear();
    uint16_t types[1] = {0x001C};
    int lq = build_query(req, 0x11, 0x0100, 1, q, types);
    dns_server_config_t cfg4 = cfg_one("*", NULL, htonl(0x0A000002u));
    h = start_dns_server(&cfg4);
    queue_pkt(req, lq, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_send_calls, 1);
    CHECK_EQ(s_sent_len, lq + 16);
    hdr_t hd = parse_hdr(s_sent);
    CHECK_EQ(hd.an, 1);
    expect_zero_answer(s_sent, lq);
    stop_dns_server(h);

    /* MX 等其他类型同样不写答案 */
    stub_clear();
    uint16_t mx[1] = {0x000F};
    int lm = build_query(req, 0x12, 0x0100, 1, q, mx);
    h = start_dns_server(&cfg4);
    queue_pkt(req, lm, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_send_calls, 1);
    expect_zero_answer(s_sent, lm);
    stop_dns_server(h);
}

static void test_header_edge_cases(void)
{
    printf("[4] qd_count=0 / 非标准 OPCODE / 多问题限制 / 畸形标签\n");
    stub_clear();

    unsigned char req[128];
    /* qd_count = 0: 仅头部, 回包 12 字节且 an_count=0 */
    memset(req, 0, 12);
    put16_be(req, 0x20);
    put16_be(req + 2, 0x0100);
    dns_server_config_t cfg = cfg_one("*", "WIFI_AP_DEF", 0);
    dns_server_handle_t h = start_dns_server(&cfg);
    queue_pkt(req, 12, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_send_calls, 1);
    CHECK_EQ(s_sent_len, 12);
    hdr_t hd = parse_hdr(s_sent);
    CHECK_EQ(hd.id, 0x20);
    CHECK_EQ(hd.flags, 0x8100);
    CHECK_EQ(hd.qd, 0);
    CHECK_EQ(hd.an, 0);
    CHECK_EQ(s_ifkey_calls, 0);

    /* 非标准 OPCODE(如 UPDATE 0x2800): 静默丢弃, 不回包
     * (回归: flags 为网络字节序, 旧的未 ntohs 判断在小端机上会误回包) */
    const char *q[1] = {"www.example.com"};
    int l = build_query(req, 0x21, 0x2800, 1, q, NULL);
    s_rx_head = s_rx_tail = 0;
    queue_pkt(req, l, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_send_calls, 1); /* 未增加 */
    stop_dns_server(h);

    /* 多问题(qd=2): 已知限制——两个答案共用同一段应答区, 第二个写回同一位置,
     * 后 16 字节保持全 0, 且应答里指针都指向偏移 12 */
    stub_clear();
    const char *q2[2] = {"a.com", "b.com"};
    int l2 = build_query(req, 0x22, 0x0100, 2, q2, NULL);
    h = start_dns_server(&cfg);
    queue_pkt(req, l2, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_send_calls, 1);
    CHECK_EQ(s_sent_len, l2 + 32);
    hd = parse_hdr(s_sent);
    CHECK_EQ(hd.qd, 2);
    CHECK_EQ(hd.an, 2);
    static const uint8_t ap_ip[4] = {192, 168, 4, 1};
    expect_answer(s_sent, l2, ap_ip);
    expect_zero_answer(s_sent, l2 + 16);
    stop_dns_server(h);

    /* 畸形超长标签: 标签长度 127 但报文远不足 127 字节
     * (应答缓冲已整体清 0, 解析在缓冲内越读但不会越界, 类型字段为 0 非 A -> 不回答案) */
    stub_clear();
    memset(req, 0, sizeof(req));
    put16_be(req, 0x23);
    put16_be(req + 2, 0x0100);
    put16_be(req + 4, 1);
    req[12] = 127; /* 标签长度 127, 后面只有 4 字节数据 */
    req[13] = 'a';
    req[14] = 'b';
    req[15] = 'c';
    req[16] = 'd';
    h = start_dns_server(&cfg);
    queue_pkt(req, 17, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_send_calls, 1);
    CHECK_EQ(s_sent_len, 17 + 16);
    hd = parse_hdr(s_sent);
    CHECK_EQ(hd.an, 1);
    expect_zero_answer(s_sent, 17);
    stop_dns_server(h);
}

static void test_source_families(void)
{
    printf("[5] 来源地址 IPv4/IPv6/未知族\n");
    stub_clear();

    unsigned char req[128];
    const char *q[1] = {"x.y"};
    int l = build_query(req, 0x30, 0x0100, 1, q, NULL);
    dns_server_config_t cfg = cfg_one("*", NULL, htonl(0x0A000001u));
    dns_server_handle_t h = start_dns_server(&cfg);

    /* IPv6 来源 */
    queue_pkt(req, l, PF_INET6);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_nto6_calls, 1);
    CHECK_EQ(s_ntoa_calls, 1); /* 仅绑定地址那次 */
    CHECK_EQ(s_send_calls, 1);
    CHECK_EQ(s_sent_family, PF_INET6);

    /* 未知地址族: 两个转换函数都不调, 但仍正常回包 */
    s_rx_head = s_rx_tail = 0;
    queue_pkt(req, l, 99);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_nto6_calls, 1); /* 未知族不再增加 */
    CHECK_EQ(s_ntoa_calls, 2); /* 新一轮外层循环的绑定地址调用 */
    CHECK_EQ(s_send_calls, 2);
    CHECK_EQ(s_sent_family, 99);
    static const uint8_t ip1[4] = {10, 0, 0, 1};
    expect_answer(s_sent, l, ip1);
    stop_dns_server(h);
}

static void test_socket_error_paths(void)
{
    printf("[6] socket/bind/recv/send 失败路径\n");
    stub_clear();

    unsigned char req[128];
    const char *q[1] = {"x.y"};
    int l = build_query(req, 0x40, 0x0100, 1, q, NULL);
    dns_server_config_t cfg = cfg_one("*", NULL, htonl(0x0A000001u));

    /* socket() 失败: 外层循环直接 break, 任务自删退出(不再回包) */
    s_socket_fail = 1;
    dns_server_handle_t h = start_dns_server(&cfg);
    CHECK_EQ(task_step(), 0); /* 正常返回而非阻塞 */
    CHECK_EQ(s_socket_calls, 1);
    CHECK_EQ(s_bind_calls, 0);
    CHECK(s_delete_calls >= 1);
    stop_dns_server(h);
    s_delete_calls = 0;

    /* bind() 失败: 仅打日志, 继续在未绑定 socket 上收包并回包 */
    stub_clear();
    s_bind_fail = 1;
    h = start_dns_server(&cfg);
    queue_pkt(req, l, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_bind_calls, 1);
    CHECK_EQ(s_rx_calls, 2);
    CHECK_EQ(s_send_calls, 1);
    static const uint8_t ip1[4] = {10, 0, 0, 1};
    expect_answer(s_sent, l, ip1);
    stop_dns_server(h);

    /* recvfrom() 返回负值: close + 跳出内层 -> shutdown/close -> 外层重建 socket */
    stub_clear();
    h = start_dns_server(&cfg);
    queue_err(PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_socket_calls, 2); /* 第一次 + 出错后外层重建 */
    CHECK_EQ(s_rx_calls, 2);
    CHECK_EQ(s_shutdown_calls, 1);
    CHECK_EQ(s_close_calls, 2); /* 内层出错 close 一次 + 底部 shutdown 后 close 一次 */
    CHECK_EQ(s_send_calls, 0);
    stop_dns_server(h);

    /* sendto() 失败: 跳出内层, 关闭 socket, 外层重建后再等收包 */
    stub_clear();
    s_send_fail = 1;
    h = start_dns_server(&cfg);
    queue_pkt(req, l, PF_INET);
    CHECK_EQ(task_step(), 1);
    CHECK_EQ(s_send_calls, 1);
    CHECK_EQ(s_shutdown_calls, 1);
    CHECK_EQ(s_close_calls, 1);
    CHECK_EQ(s_socket_calls, 2);
    CHECK_EQ(s_rx_calls, 2);
    stop_dns_server(h);
}

int main(void)
{
    printf("case11: dns_server host test\n");
    test_wildcard_ifkey_answer();
    test_exact_and_static_rules();
    test_rule_skip_cases();
    test_header_edge_cases();
    test_source_families();
    test_socket_error_paths();

    if (s_failed == 0)
    {
        printf("RESULT: PASS (%d checks)\n", s_checks);
        return 0;
    }
    printf("RESULT: FAIL (%d/%d checks failed)\n", s_failed, s_checks);
    return 1;
}
