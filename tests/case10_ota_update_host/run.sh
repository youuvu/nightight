#!/bin/sh
# case10: HTTP OTA 升级 ota_update 主机侧测试(需要 gcc)
set -e
cd "$(dirname "$0")"
gcc -std=gnu11 -Wall -Wextra -I../stubs -I../../components/ota_update/include \
    ../../components/ota_update/ota_update.c test_ota_update.c -o test_ota_check
./test_ota_check
rm -f test_ota_check
