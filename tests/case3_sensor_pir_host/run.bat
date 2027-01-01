@echo off
rem case3: PIR 驱动主机侧测试(不需要开发板, 需要 gcc)
setlocal
cd /d "%~dp0"
gcc -std=c11 -Wall -Wextra -I..\stubs -I..\..\components\sensor_pir\include ^
    ..\..\components\sensor_pir\sensor_pir.c test_sensor_pir.c -o test_sensor_pir.exe
if errorlevel 1 (
    echo RESULT: FAIL ^(compile error^)
    exit /b 1
)
test_sensor_pir.exe
if errorlevel 1 exit /b 1
del /q test_sensor_pir.exe 2>nul
exit /b 0
