#!/bin/sh
# case1: 主机侧单元测试(不需要开发板, 需要 gcc)
set -e
cd "$(dirname "$0")"
gcc -std=c11 -Wall -Wextra -I../../components/light_core/include \
    ../../components/light_core/light_core.c test_light_core.c -lm -o test_light_core
./test_light_core
rm -f test_light_core
