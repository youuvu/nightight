@echo off
rem case10: HTTP OTA 升级 ota_update 主机侧测试(不需要开发板, 需要 gcc)
setlocal
cd /d "%~dp0"
gcc -std=gnu11 -Wall -Wextra -I..\stubs -I..\..\components\ota_update\include ^
    ..\..\components\ota_update\ota_update.c test_ota_update.c -o test_ota_check.exe
if errorlevel 1 (
    echo RESULT: FAIL ^(compile error^)
    exit /b 1
)
test_ota_check.exe
if errorlevel 1 exit /b 1
del /q test_ota_check.exe 2>nul
exit /b 0
