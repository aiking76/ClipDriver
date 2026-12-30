@echo off
setlocal
cd /d "%~dp0"
where py >nul 2>nul
if not errorlevel 1 (
  set "MOTOR_PYTHON=py -3"
) else (
  where python >nul 2>nul
  if errorlevel 1 (
    echo Python 3 is required. Install Python with tkinter from python.org.
    pause
    exit /b 1
  )
  set "MOTOR_PYTHON=python"
)
%MOTOR_PYTHON% -c "import serial, bleak, cryptography" >nul 2>nul
if errorlevel 1 (
  %MOTOR_PYTHON% -m pip install -r requirements.txt
  if errorlevel 1 (
    pause
    exit /b 1
  )
)
%MOTOR_PYTHON% motor_gui.py
if errorlevel 1 pause
