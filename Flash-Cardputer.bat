@echo off
setlocal
cd /d "%~dp0"
echo ESP32-JAMMER - Cardputer ADV. Keep USB connected until DONE.
python -X utf8 -u flash_cardputer.py --log
set "result=%ERRORLEVEL%"
if not "%result%"=="0" echo Installation did not complete. See flash.log and build_arduino\arduino-cli.log
pause
exit /b %result%
