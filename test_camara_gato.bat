@echo off
chcp 65001 >nul
set PYTHONUTF8=1
title Test de Camara y Logica del Gato - Robot 3 GDL
cd /d "%~dp0"
set PY_CMD=python
if exist "%~dp0.venv\Scripts\python.exe" (
    set "PY_CMD=%~dp0.venv\Scripts\python.exe"
) else (
    where python >nul 2>&1
    if %ERRORLEVEL% NEQ 0 (
        where py >nul 2>&1
        if %ERRORLEVEL% EQU 0 set PY_CMD=py
    )
)
"%PY_CMD%" tests\test_camara_gato.py
if %ERRORLEVEL% NEQ 0 (
    echo.
    echo [ERROR] No se pudo iniciar test_camara_gato.py. Ejecuta primero 'instalar_dependencias.bat'.
)
pause
