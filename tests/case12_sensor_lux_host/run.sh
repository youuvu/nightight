#!/bin/sh
# case12: 光敏 ADC 采集 sensor_lux 主机侧测试(需要 g++)
set -e
cd "$(dirname "$0")"
g++ -std=c++17 -Wall -Wextra -I../stubs -I../../components/sensor_lux/include \
    ../../components/sensor_lux/sensor_lux.cpp test_sensor_lux.cpp -o test_sensor_lux
./test_sensor_lux
rm -f test_sensor_lux
