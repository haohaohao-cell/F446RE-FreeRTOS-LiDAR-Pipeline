@echo off
REM  Demo 5: maze run to the WEST arm, planned by flood_nav.
REM  Cell (col 1, row 2) of the 3x3 x 700 mm cross = (-700, 700) mm.
REM  Same route shape as demo_2 (straight, then one 90 deg left turn) - but this
REM  one is PLANNED from the grid instead of being two hard-coded legs, so the
REM  two runs are a direct side-by-side comparison on the same field.
setlocal
set PS=%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe
"%PS%" -NoProfile -ExecutionPolicy Bypass -Command "& '%~dp0..\tools\bt_run.ps1' -Maze -Target '1 2'"
echo.
echo   Maze run: goal cell 1,2 (west arm). Carry the car back to the start mark first.
pause
