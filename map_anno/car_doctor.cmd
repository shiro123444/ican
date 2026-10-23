@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo.
echo   车端连接自检 car_doctor
echo.
python car_doctor.py %*
echo.
pause
