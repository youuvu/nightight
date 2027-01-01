/**
 * @file tests/stubs/lwip/sockets.h
 * @brief 主机侧测试用 lwIP BSD socket 桩(仅 dns_server.c 用到的类型/常量/函数)
 * @note 主机为小端时 htons/htonl 做真实字节序翻转, 测试可直接按网络字节序核对报文
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

typedef uint16_t sa_family_t;
typedef uint32_t socklen_t;

#ifndef AF_INET
#define AF_INET 2
#define AF_INET6 10
#endif
#ifndef PF_INET
#define PF_INET AF_INET
#define PF_INET6 AF_INET6
#endif
#define SOCK_DGRAM 2
#define IPPROTO_IP 0
#define INADDR_ANY ((uint32_t)0)

struct in_addr
{
    uint32_t s_addr;
};

struct in6_addr
{
    uint8_t s6_addr[16];
};

struct sockaddr
{
    uint16_t sa_family;
    char sa_data[14];
};

struct sockaddr_in
{
    uint16_t sin_family;
    uint16_t sin_port;
    struct in_addr sin_addr;
    char sin_zero[8];
};

struct sockaddr_in6
{
    uint16_t sin6_family;
    uint16_t sin6_port;
    uint32_t sin6_flowinfo;
    struct in6_addr sin6_addr;
    uint32_t sin6_scope_id;
};

static inline uint16_t nl_htons(uint16_t x) { return __builtin_bswap16(x); }
static inline uint16_t nl_ntohs(uint16_t x) { return __builtin_bswap16(x); }
static inline uint32_t nl_htonl(uint32_t x) { return __builtin_bswap32(x); }
static inline uint32_t nl_ntohl(uint32_t x) { return __builtin_bswap32(x); }

#define htons(x) nl_htons((uint16_t)(x))
#define ntohs(x) nl_ntohs((uint16_t)(x))
#define htonl(x) nl_htonl((uint32_t)(x))
#define ntohl(x) nl_ntohl((uint32_t)(x))

/* 与 ESP-IDF lwip/inet.h 相同的宏形态: 对参数取地址, 兼容 struct in_addr 与 uint32 */
char *test_inet_ntoa_r(const void *addr, char *buf, int buflen);
char *test_inet6_ntoa_r(const void *addr, char *buf, int buflen);
#define inet_ntoa_r(addr, buf, buflen) test_inet_ntoa_r((const void *)&(addr), (buf), (buflen))
#define inet6_ntoa_r(addr, buf, buflen) test_inet6_ntoa_r((const void *)&(addr), (buf), (buflen))

int socket(int domain, int type, int protocol);
int bind(int sockfd, const struct sockaddr *addr, socklen_t addrlen);
int recvfrom(int sockfd, void *buf, size_t len, int flags,
             struct sockaddr *src_addr, socklen_t *addrlen);
int sendto(int sockfd, const void *buf, size_t len, int flags,
           const struct sockaddr *dest_addr, socklen_t addrlen);
int shutdown(int sockfd, int how);
int close(int fd);
