@echo off
setlocal
cd /d "%~dp0"
echo ESP32-JAMMER - install the packaged image. Keep one Cardputer ADV connected until DONE.
python -X utf8 -u flash_cardputer.py --log --ready
set "result=%ERRORLEVEL%"
if not "%result%"=="0" echo Installation did not complete. See flash-ready.log
pause
exit /b %result%
