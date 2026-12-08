@echo off
REM Zero the pose and run continuous navigation to a cell. Bare uses the saved exit.
setlocal
cd /d "%~dp0"
set PS=%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe
if "%~1"=="" (
  "%PS%" -NoProfile -ExecutionPolicy Bypass -Command "& '%~dp0bt_run.ps1' -Maze"
) else (
  "%PS%" -NoProfile -ExecutionPolicy Bypass -Command "& '%~dp0bt_run.ps1' -Maze -Target '%*'"
)
if errorlevel 1 pause
