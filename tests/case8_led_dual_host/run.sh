#!/bin/sh
# case8: 双色温 LED 驱动 led_dual 主机侧测试(需要 gcc)
set -e
cd "$(dirname "$0")"
gcc -std=c11 -Wall -Wextra -DCONFIG_NIGHT_LIGHT_PWM_FREQ=16000 -I../stubs -I../../components/led_dual/include \
    ../../components/led_dual/led_dual.c test_led_dual.c -o test_led_dual
./test_led_dual
rm -f test_led_dual
