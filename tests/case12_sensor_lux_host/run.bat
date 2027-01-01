@echo off
rem case12: 光敏 ADC 采集 sensor_lux 主机侧测试(不需要开发板, 需要 g++)
setlocal
cd /d "%~dp0"
g++ -std=c++17 -Wall -Wextra -I..\stubs -I..\..\components\sensor_lux\include ^
    ..\..\components\sensor_lux\sensor_lux.cpp test_sensor_lux.cpp -o test_sensor_lux.exe
if errorlevel 1 (
    echo RESULT: FAIL ^(compile error^)
    exit /b 1
)
test_sensor_lux.exe
if errorlevel 1 exit /b 1
del /q test_sensor_lux.exe 2>nul
exit /b 0
