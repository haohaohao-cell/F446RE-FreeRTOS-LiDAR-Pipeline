@echo off
REM ---------------------------------------------------------------------------
REM  ONE command for a maze run: zero the pose, then let flood_nav plan to a CELL.
REM
REM    maze_run.cmd "2 1"      north arm   (0, 1400) mm
REM    maze_run.cmd "1 2"      west arm    (-700, 700) mm
REM    maze_run.cmd "3 2"      east arm    (700, 700) mm
REM    maze_run.cmd            bare = compiled default goal (north arm)
REM
REM  Why a separate launcher and not "bt_run.cmd -Maze": bt_run.cmd quotes its
REM  whole argument list on purpose (so a target like "-700 700" survives being
REM  parsed as a parameter), which would turn "-Maze" into part of the target
REM  string.  A dedicated wrapper keeps both cases honest instead of making one
REM  script guess what the other meant.
REM
REM  Numbers are CELLS (col, row), 1-based, not millimetres.  The firmware plans
REM  one cell centre at a time and the LiDAR guard may refuse the motion; if it
REM  does, the car stops and COM8 prints why.
REM ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0"
set PS=%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe
if "%~1"=="" (
  "%PS%" -NoProfile -ExecutionPolicy Bypass -Command "& '%~dp0bt_run.ps1' -Maze -Target '2 1'"
) else (
  "%PS%" -NoProfile -ExecutionPolicy Bypass -Command "& '%~dp0bt_run.ps1' -Maze -Target '%*'"
)
if errorlevel 1 pause
