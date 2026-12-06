@echo off
REM ---------------------------------------------------------------------------
REM  Launch the AMR live dashboard (pc_app\dashboard.py).
REM
REM    run_dashboard.cmd            -> COM10 (HC-04 Bluetooth), 115200
REM    run_dashboard.cmd COM7       -> explicit port
REM    run_dashboard.cmd --sim      -> synthetic moving robot, no hardware
REM
REM  READ-ONLY: the dashboard never writes to the serial port.  It is the
REM  offline visualisation the brief allows; the control loop stays on the car.
REM ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0"

if /I "%~1"=="--sim" (
  py -3 -c "import numpy, PIL, tkinter" >nul 2>nul
  if errorlevel 1 (
    echo [ERROR] needs Python 3 with numpy + Pillow + tkinter.
    pause
    exit /b 1
  )
  py -3 dashboard.py --sim %2 %3 %4 %5
  if errorlevel 1 pause
  exit /b 0
)

set PORT=COM10
if not "%~1"=="" set PORT=%~1

py -3 -c "import serial, numpy, PIL, tkinter" >nul 2>nul
if errorlevel 1 (
  echo [ERROR] needs Python 3 with pyserial + numpy + Pillow + tkinter:
  echo     py -3 -m pip install pyserial numpy pillow
  pause
  exit /b 1
)

py -3 dashboard.py --port %PORT% %2 %3 %4 %5
if errorlevel 1 pause
