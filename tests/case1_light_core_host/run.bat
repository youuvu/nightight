@echo off
rem case1: 主机侧单元测试(不需要开发板, 需要 gcc 在 PATH 中)
setlocal
cd /d "%~dp0"
gcc -std=c11 -Wall -Wextra -I..\..\components\light_core\include ^
    ..\..\components\light_core\light_core.c test_light_core.c -lm -o test_light_core.exe
if errorlevel 1 (
    echo RESULT: FAIL ^(compile error^)
    exit /b 1
)
test_light_core.exe
if errorlevel 1 exit /b 1
del /q test_light_core.exe 2>nul
exit /b 0
