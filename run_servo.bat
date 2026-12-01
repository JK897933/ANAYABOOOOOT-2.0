@echo off
rem -------------------------------------------------
rem  run_servo.bat  –  Ejecutar servo_control.py
rem  Uso:  run_servo.bat <joint> <angle>
rem -------------------------------------------------
if "%~2"=="" (
    echo Uso: %~n0 ^<joint^> ^<angle^>
    echo   joint : 1=Base, 2=Shoulder, 3=Elbow
    echo   angle : grados dentro del rango permitido
    exit /b 1
)
python "%~dp0servo_control.py" --joint %1 --angle %2
pause
