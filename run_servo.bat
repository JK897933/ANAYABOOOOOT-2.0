@echo off
chcp 65001 >nul
set PYTHONUTF8=1
title Control de Servo SG90 (GPIO 7) - Robot 3 GDL
cd /d "%~dp0"
set PY_CMD=python
if exist "%~dp0.venv\Scripts\python.exe" set "PY_CMD=%~dp0.venv\Scripts\python.exe"
if "%~1"=="" (
    "%PY_CMD%" "%~dp0app\gui_efector.py"
) else (
    "%PY_CMD%" "%~dp0app\servo_control.py" --angle %1
    pause
)
