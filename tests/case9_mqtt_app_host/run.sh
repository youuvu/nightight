#!/bin/sh
# case9: MQTT 客户端封装 mqtt_app 主机侧测试(需要 gcc)
set -e
cd "$(dirname "$0")"
gcc -std=c11 -Wall -Wextra -include ../stubs/strlcpy_compat.h -I../stubs -I../../components/mqtt_app/include \
    ../../components/mqtt_app/mqtt_app.c test_mqtt_app.c -o test_mqtt_app
./test_mqtt_app
rm -f test_mqtt_app
