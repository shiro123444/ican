@echo off
setlocal
set "RCC_PY=python"
if exist "%~dp0.venv\Scripts\python.exe" set "RCC_PY=%~dp0.venv\Scripts\python.exe"
"%RCC_PY%" -I -X utf8 "%~dp0rcc\__main__.py" %*
exit /b %errorlevel%
