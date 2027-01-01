@echo off
rem case9: MQTT 客户端封装 mqtt_app 主机侧测试(不需要开发板, 需要 gcc)
setlocal
cd /d "%~dp0"
gcc -std=c11 -Wall -Wextra -include ..\stubs\strlcpy_compat.h -I..\stubs -I..\..\components\mqtt_app\include ^
    ..\..\components\mqtt_app\mqtt_app.c test_mqtt_app.c -o test_mqtt_app.exe
if errorlevel 1 (
    echo RESULT: FAIL ^(compile error^)
    exit /b 1
)
test_mqtt_app.exe
if errorlevel 1 exit /b 1
del /q test_mqtt_app.exe 2>nul
exit /b 0
