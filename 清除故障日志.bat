@echo off
setlocal
cd /d "%~dp0" || exit /b 1
chcp 65001 >nul
echo 仅供无动力维护。先拆桨，断开动力和执行器信号，仅连接一个 J-Link，保持主控稳定供电。
echo 此操作将备份并请求清除历史日志。只想查看时请退出，使用读取故障日志.bat。
choice /C YN /N /T 30 /D N /M "确认已隔离动力并开始备份？[Y/N] "
if not "%errorlevel%"=="1" exit /b 1
python -X utf8 -B "tools\fault_clear.py"
set "result=%errorlevel%"
pause
exit /b %result%
