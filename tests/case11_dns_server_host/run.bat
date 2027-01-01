@echo off
rem case11: 配网 DNS 劫持服务器 dns_server 主机侧测试(不需要开发板, 需要 gcc)
setlocal
cd /d "%~dp0"
gcc -std=c11 -Wall -Wextra -I..\stubs -I..\..\components\dns_server\include ^
    ..\..\components\dns_server\dns_server.c test_dns_server.c -o test_dns_server.exe
if errorlevel 1 (
    echo RESULT: FAIL ^(compile error^)
    exit /b 1
)
test_dns_server.exe
if errorlevel 1 exit /b 1
del /q test_dns_server.exe 2>nul
exit /b 0
