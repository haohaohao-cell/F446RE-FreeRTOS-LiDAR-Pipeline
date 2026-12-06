@echo off
REM ---------------------------------------------------------------------------
REM  AMR web dashboard (light card UI, http://127.0.0.1:8471)
REM
REM    run_web.cmd             COM10 telemetry + COM8 debug console
REM    run_web.cmd COM7        explicit telemetry port
REM    run_web.cmd COM7 COM9   telemetry + debug port
REM    run_web.cmd --sim       synthetic robot, no hardware
REM
REM  Opens the browser.  Bench commands are OFF by default; the page has to
REM  enable them explicitly (not for the scored run).
REM ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0"
set HTTP=8471

if /I "%~1"=="--sim" (
  py -3 -c "import numpy, PIL" >nul 2>nul
  if errorlevel 1 (
    echo [ERROR] needs Python 3 with numpy + Pillow.
    pause
    exit /b 1
  )
  py -3 web_dash.py --sim --http %HTTP%
  if errorlevel 1 pause
  exit /b 0
)

set PORT=COM10
if not "%~1"=="" set PORT=%~1
set DBG=COM8
if not "%~2"=="" set DBG=%~2

py -3 -c "import serial, numpy, PIL" >nul 2>nul
if errorlevel 1 (
  echo [ERROR] needs Python 3 with pyserial + numpy + Pillow:
  echo     py -3 -m pip install pyserial numpy pillow
  pause
  exit /b 1
)

py -3 web_dash.py --port %PORT% --debug-port %DBG% --http %HTTP%
if errorlevel 1 pause
