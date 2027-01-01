@echo off
rem case2: LD2420 雷达驱动主机侧测试(不需要开发板, 需要 gcc)
setlocal
cd /d "%~dp0"
gcc -std=c11 -Wall -Wextra -I..\..\components\ld2420\include ^
    ..\..\components\ld2420\src\ld2420.c test_ld2420.c -o test_ld2420.exe
if errorlevel 1 (
    echo RESULT: FAIL ^(compile error^)
    exit /b 1
)
test_ld2420.exe
if errorlevel 1 exit /b 1
del /q test_ld2420.exe 2>nul
exit /b 0
