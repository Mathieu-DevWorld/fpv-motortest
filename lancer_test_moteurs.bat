@echo off
cd /d "%~dp0"
python motortest.py --gui
if errorlevel 1 (
    echo.
    echo Verifiez que Python et pyserial sont installes : pip install pyserial
    pause
)
