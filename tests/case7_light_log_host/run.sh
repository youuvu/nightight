#!/bin/sh
# case7: 灯光日志 light_log 主机侧测试(需要 gcc)
set -e
cd "$(dirname "$0")"
gcc -std=c11 -Wall -Wextra -include ../stubs/time_compat.h -I../stubs -I../../components/light_log/include \
    ../../components/light_log/light_log.c test_light_log.c -o test_light_log
./test_light_log
rm -f test_light_log
