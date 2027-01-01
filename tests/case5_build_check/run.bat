@echo off
rem case5: 固件构建 + 产物检查(需要已安装 ESP-IDF 并在其命令行环境中运行)
setlocal
cd /d "%~dp0\..\.."
where idf.py >nul 2>nul
if errorlevel 1 (
    echo [SKIP] 未找到 idf.py: 请先在 "ESP-IDF 命令行" ^(运行 export.bat^) 或 ESP-IDF PowerShell 中执行本脚本
    exit /b 2
)
if not exist build\project_description.json (
    echo [STEP] 首次构建: idf.py set-target esp32c3
    idf.py set-target esp32c3
    if errorlevel 1 exit /b 1
)
echo [STEP] idf.py build
idf.py build
if errorlevel 1 exit /b 1
echo [STEP] python check_build.py
python "%~dp0check_build.py"
exit /b %errorlevel%
