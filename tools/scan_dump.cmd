@echo off
REM ---------------------------------------------------------------------------
REM Wrapper for scan_dump.py so the invocation is the same everywhere.
REM
REM Uses the "py -3" launcher rather than bare "python": on Windows the name
REM "python.exe" is often the Microsoft Store stub, which exits silently without
REM running anything, and a diagnostic that prints nothing is worse than one
REM that prints an error.
REM
REM Usage:
REM     tools\scan_dump.cmd
REM     tools\scan_dump.cmd --port COM10 --frames 8 --sectors 24
REM ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0"

set PY=py -3
%PY% -c "import serial" >nul 2>nul
if errorlevel 1 (
  echo [ERROR] pyserial is missing for this interpreter. Install it with:
  echo     py -3 -m pip install pyserial
  exit /b 1
)

%PY% "%~dp0scan_dump.py" %*
exit /b %ERRORLEVEL%
