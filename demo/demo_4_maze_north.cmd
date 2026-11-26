@echo off
REM  Demo 4: maze run to the NORTH arm, planned by flood_nav.
REM  Cell (col 2, row 1) of the 3x3 x 700 mm cross = (0, 1400) mm.
REM  The route is planned one cell centre at a time and every motion is gated
REM  by lidar_guard: if the LiDAR is off or something is in the way, the car
REM  refuses to move (and COM8 says why).
REM  Double-click me AFTER carrying the car back to the start mark.
setlocal
set PS=%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe
"%PS%" -NoProfile -ExecutionPolicy Bypass -Command "& '%~dp0..\tools\bt_run.ps1' -Maze -Target '2 1'"
echo.
echo   Maze run: goal cell 2,1 (north arm). Carry the car back to the start mark first.
pause
