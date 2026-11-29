@echo off
REM ---------------------------------------------------------------------------
REM  ROUND TRIP: Start -> Exit -> Start, both legs timed, map kept for the way
REM  back (brief 5b and 7.2).  Over Bluetooth only; the pose stream is how the
REM  script knows a leg has finished.
REM
REM    maze_trip.cmd                 5x5 MAZE5: exit 5,1 then home to 1,5
REM    maze_trip.cmd 5 1              exit 5,1 then home to the default start 1,5
REM    maze_trip.cmd 5 1 1 5          exit 5,1 then home to 1,5
REM    maze_trip.cmd 2 1 2 3          the 3x3 cross: north arm, then home
REM
REM  PUT THE CAR IN THE START CELL FACING THE MAZE FIRST.  The script zeroes the
REM  pose itself; it does NOT zero between the legs, because that is what would
REM  throw the map away and turn the return into a second exploration.
REM
REM  Two numbers = the exit cell only.  Four numbers = exit cell, then start cell.
REM  (It is written this way because a person types "5 1", not "'5 1'".)
REM
REM  -Command (not -File) with the pairs in single quotes: same reason as
REM  bt_run.cmd - a token that starts with a minus sign must not be parsed as a
REM  parameter name, and the pair has to survive one level of quoting.
REM ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0"
set PS=%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe

if "%~1"=="" goto :defaults
if "%~3"=="" goto :exitpair

"%PS%" -NoProfile -ExecutionPolicy Bypass -Command "& '%~dp0maze_trip.ps1' '%~1 %~2' '%~3 %~4'"
goto :done

:exitpair
"%PS%" -NoProfile -ExecutionPolicy Bypass -Command "& '%~dp0maze_trip.ps1' '%~1 %~2'"
goto :done

:defaults
"%PS%" -NoProfile -ExecutionPolicy Bypass -Command "& '%~dp0maze_trip.ps1'"

:done
if errorlevel 1 pause
