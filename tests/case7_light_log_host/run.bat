@echo off
rem case7: 灯光日志 light_log 主机侧测试(不需要开发板, 需要 gcc)
setlocal
cd /d "%~dp0"
gcc -std=c11 -Wall -Wextra -include ..\stubs\time_compat.h -I..\stubs -I..\..\components\light_log\include ^
    ..\..\components\light_log\light_log.c test_light_log.c -o test_light_log.exe
if errorlevel 1 (
    echo RESULT: FAIL ^(compile error^)
    exit /b 1
)
test_light_log.exe
if errorlevel 1 exit /b 1
del /q test_light_log.exe 2>nul
exit /b 0
