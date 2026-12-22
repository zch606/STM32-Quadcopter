@echo off
setlocal
cd /d "%~dp0" || exit /b 1
chcp 65001 >nul
echo 只读导出。请先拆桨、断开动力与执行器信号，仅连接一个 J-Link。
python -X utf8 -B "tools\fault_log.py" read
set "result=%errorlevel%"
if not "%result%"=="0" echo 读取或报告生成失败，请检查导出目录和 jlink.txt。
pause
exit /b %result%
