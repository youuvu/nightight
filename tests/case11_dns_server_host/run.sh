#!/bin/sh
# case11: 配网 DNS 劫持服务器 dns_server 主机侧测试(需要 gcc)
set -e
cd "$(dirname "$0")"
gcc -std=c11 -Wall -Wextra -I../stubs -I../../components/dns_server/include \
    ../../components/dns_server/dns_server.c test_dns_server.c -o test_dns_server
./test_dns_server
rm -f test_dns_server
