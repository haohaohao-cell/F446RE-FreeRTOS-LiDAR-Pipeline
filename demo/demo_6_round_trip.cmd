@echo off
REM  Demo 6: the ROUND TRIP - Start -> Exit, then back to Start on the same map.
REM
REM  This is the one that answers "return to origin / use the map to come back"
REM  (brief 5b) and both legs are timed for the benchmark (brief 7.2).
REM
REM  IMPORTANT: the script zeroes the pose ONCE, at the start, and deliberately
REM  does NOT zero between the legs - a 'Z' in the middle would drop the maze map
REM  and the way home would be a second exploration from scratch.
REM
REM  Put the car in the START cell (5x5 MAZE5 preset: cell 1,5) facing the maze,
REM  then double-click.  Watch COM8 for the two "[maze] map:" lines: the second
REM  must say "carried over from the previous run".
setlocal
set PS=%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe
"%PS%" -NoProfile -ExecutionPolicy Bypass -Command "& '%~dp0..\tools\maze_trip.ps1'"
echo.
echo   Round trip: Start (1,5) -> Exit (5,1) -> Start.  Both legs timed.
echo   COM8 must show "map: ... carried over" for the second leg.
pause
