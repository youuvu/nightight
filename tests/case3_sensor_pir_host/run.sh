#!/bin/sh
# case3: PIR 驱动主机侧测试(需要 gcc)
set -e
cd "$(dirname "$0")"
gcc -std=c11 -Wall -Wextra -I../stubs -I../../components/sensor_pir/include \
    ../../components/sensor_pir/sensor_pir.c test_sensor_pir.c -o test_sensor_pir
./test_sensor_pir
rm -f test_sensor_pir
