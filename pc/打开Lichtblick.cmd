@echo off
chcp 65001 >nul
cd /d "%~dp0"
if not exist "lichtblick\index.html" (
  echo.
  echo   找不到 lichtblick\index.html
  echo   这是从 ghcr.io/lichtblick-suite/lichtblick 抽出来的静态包，不入库。
  echo.
  pause
  exit /b 1
)
echo.
echo   Lichtblick（浏览器版 RViz）  http://127.0.0.1:8080
echo   连接：Open connection -^> Rosbridge (ROS 2) -^> ws://^<车IP^>:9090
echo   关掉这个窗口就停服务。
echo.
start "" /min cmd /c "timeout /t 2 >nul & explorer http://127.0.0.1:8080/"
python -m http.server 8080 --bind 127.0.0.1 --directory "%~dp0lichtblick"
pause
