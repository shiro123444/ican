@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo.
echo   本地控制台   http://127.0.0.1:8090
echo   关掉这个窗口就停服务。
echo   想用手机打开：python local_console.py --host 0.0.0.0
echo.
start "" /min cmd /c "timeout /t 2 >nul & explorer http://127.0.0.1:8090/"
python -u local_console.py %*
pause
