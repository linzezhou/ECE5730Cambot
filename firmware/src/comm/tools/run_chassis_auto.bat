@echo off
cd /d "%~dp0"
echo [run] python version:
python --version
python chassis_auto.py COM8 > chassis_auto_console.txt 2>&1
type chassis_auto_console.txt
echo [run] finished, exit code %ERRORLEVEL%
timeout /t 5
