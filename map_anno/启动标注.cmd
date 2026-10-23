@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo.
echo   本地标注 / 地图管理   http://127.0.0.1:8099
echo   关掉这个窗口就停服务。
echo.
start "" /min cmd /c "timeout /t 2 >nul & explorer http://127.0.0.1:8099/"
python -u serve.py
pause
