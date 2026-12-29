@echo off
setlocal
cd /d "%~dp0"
python build_windows.py %*
if errorlevel 1 goto failed
echo Build complete. The board has not been flashed.
pause
exit /b 0
:failed
echo No new firmware is available.
pause
exit /b 1
