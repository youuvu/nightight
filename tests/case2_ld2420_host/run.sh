#!/bin/sh
# case2: LD2420 雷达驱动主机侧测试(需要 gcc)
set -e
cd "$(dirname "$0")"
gcc -std=c11 -Wall -Wextra -I../../components/ld2420/include \
    ../../components/ld2420/src/ld2420.c test_ld2420.c -o test_ld2420
./test_ld2420
rm -f test_ld2420
