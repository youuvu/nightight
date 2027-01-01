@echo off
rem case8: 双色温 LED 驱动 led_dual 主机侧测试(不需要开发板, 需要 gcc)
setlocal
cd /d "%~dp0"
gcc -std=c11 -Wall -Wextra -DCONFIG_NIGHT_LIGHT_PWM_FREQ=16000 -I..\stubs -I..\..\components\led_dual\include ^
    ..\..\components\led_dual\led_dual.c test_led_dual.c -o test_led_dual.exe
if errorlevel 1 (
    echo RESULT: FAIL ^(compile error^)
    exit /b 1
)
test_led_dual.exe
if errorlevel 1 exit /b 1
del /q test_led_dual.exe 2>nul
exit /b 0
