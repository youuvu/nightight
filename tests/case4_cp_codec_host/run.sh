#!/bin/sh
# case4: 配网定时列表编解码主机侧测试(需要 gcc)
set -e
cd "$(dirname "$0")"
gcc -std=c11 -Wall -Wextra -I../stubs -I../../components/captive_portal/include \
    ../../components/captive_portal/cp_timers_codec.c test_cp_timers.c -o test_cp_timers
./test_cp_timers
rm -f test_cp_timers
