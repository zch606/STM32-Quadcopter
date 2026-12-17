@echo off
cd /d "%~dp0"
chcp 65001 >nul
echo SWD read only. Disconnect actuator power and signals before connecting.
python -X utf8 -B "tools\fault_log.py" read
pause
