@echo off
rem case4: 配网定时列表编解码主机侧测试(不需要开发板, 需要 gcc)
setlocal
cd /d "%~dp0"
gcc -std=c11 -Wall -Wextra -I..\stubs -I..\..\components\captive_portal\include ^
    ..\..\components\captive_portal\cp_timers_codec.c test_cp_timers.c -o test_cp_timers.exe
if errorlevel 1 (
    echo RESULT: FAIL ^(compile error^)
    exit /b 1
)
test_cp_timers.exe
if errorlevel 1 exit /b 1
del /q test_cp_timers.exe 2>nul
exit /b 0
