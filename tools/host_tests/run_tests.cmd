@echo off
setlocal
rem ---------------------------------------------------------------------------
rem Host-side unit tests for the pure logic in the Part 2 firmware.
rem
rem These need ANY host C compiler (the firmware toolchain cannot run on the PC,
rem so arm-none-eabi-gcc is useless here).  MinGW-w64 gcc is used on this machine.
rem
rem What is covered, and what is NOT:
rem   covered : bt_parse_line / bt_error_text   (protocol grammar + bounds, incl. 'M')
rem             path_generate_line / path_track_step / path_arrived (geometry)
rem             path_smooth: line of sight, corner arcs, horizon, pursuit law
rem             pose_update sign conventions               (odometry)
rem             continuous A* / OGM lifecycle / the guard mapping (adapter)
rem             ogm_update / log-odds thresholds / scan policies (occupancy grid)
rem             lidar_guard's component suite
rem   NOT     : anything that touches the HAL, DMA, the RTOS or the real panel.
rem             Those are hardware items - see Docs\HANDOVER.md 7.1.
rem ---------------------------------------------------------------------------
cd /d "%~dp0"

set CC=gcc
where %CC% >nul 2>nul
if errorlevel 1 (
  echo [ERROR] no host compiler on PATH. Install MinGW-w64 or edit CC= in this script.
  exit /b 1
)

set INC=-I hostinc -I ..\..\Core\Inc -I ..\..\navigation\lidar_guard
set FLAGS=-std=gnu11 -Wall -Wextra -O1
set FAILED=0

echo === test_bt_protocol ===
%CC% %FLAGS% %INC% test_bt_protocol.c ..\..\Core\Src\bt_protocol.c -o test_bt_protocol.exe || goto :fail
test_bt_protocol.exe || set FAILED=1

echo === test_path ===
%CC% %FLAGS% %INC% test_path.c ..\..\Core\Src\path.c -o test_path.exe -lm || goto :fail
test_path.exe || set FAILED=1

echo === test_pose ===
%CC% %FLAGS% %INC% test_pose.c ..\..\Core\Src\pose.c -o test_pose.exe -lm || goto :fail
test_pose.exe || set FAILED=1

echo === test_imu_fault (I2C faults, restart, heading continuity) ===
%CC% %FLAGS% %INC% test_imu_fault.c ..\..\Core\Src\imu.c ..\..\Core\Src\pose.c ^
  ..\..\Core\Src\sensor_filter.c -o test_imu_fault.exe -lm || goto :fail
test_imu_fault.exe || set FAILED=1

echo === test_maze (adapter: pose<->map, continuous A*, OGM, guard) ===
%CC% %FLAGS% %INC% test_maze.c ..\..\Core\Src\maze.c ..\..\Core\Src\path.c ^
  ..\..\Core\Src\path_smooth.c ..\..\Core\Src\ogm.c ..\..\Core\Src\astar.c ^
  ..\..\navigation\lidar_guard\lidar_guard.c ^
  -o test_maze.exe -lm || goto :fail
test_maze.exe || set FAILED=1

echo === test_path_smooth (A* path smoothing, pursuit law, speed limits, closed loop) ===
%CC% %FLAGS% %INC% test_path_smooth.c ..\..\Core\Src\path_smooth.c ..\..\Core\Src\path.c ^
  ..\..\Core\Src\astar.c ..\..\Core\Src\ogm.c -o test_path_smooth.exe -lm || goto :fail
test_path_smooth.exe || set FAILED=1

echo === test_ui (map parameters: ui_config + menu editor) ===
%CC% %FLAGS% %INC% test_ui.c ..\..\Core\Src\ui_config.c ..\..\Core\Src\menu.c ..\..\Core\Src\maze.c ..\..\Core\Src\ogm.c ..\..\Core\Src\astar.c ..\..\Core\Src\path_smooth.c ..\..\Core\Src\path.c ..\..\navigation\lidar_guard\lidar_guard.c -o test_ui.exe -lm || goto :fail
test_ui.exe || set FAILED=1

echo === test_ogm (occupancy grid: rays, log-odds, policies, export) ===
%CC% %FLAGS% %INC% test_ogm.c ..\..\Core\Src\ogm.c -o test_ogm.exe -lm || goto :fail
test_ogm.exe || set FAILED=1

echo === test_astar (A* on the planning grid, vs an independent Dijkstra) ===
%CC% %FLAGS% %INC% test_astar.c ..\..\Core\Src\astar.c ..\..\Core\Src\ogm.c -o test_astar.exe -lm || goto :fail
test_astar.exe || set FAILED=1

echo === test_icp (point-to-point ICP, Kabsch, fusion gates) ===
%CC% %FLAGS% %INC% test_icp.c ..\..\Core\Src\icp.c -o test_icp.exe -lm || goto :fail
test_icp.exe || set FAILED=1

echo === test_sensor_filter (LiDAR spike filter + IIR low-pass) ===
%CC% %FLAGS% %INC% test_sensor_filter.c ..\..\Core\Src\sensor_filter.c -o test_sensor_filter.exe -lm || goto :fail
test_sensor_filter.exe || set FAILED=1

echo === test_safety (health gate, stall, battery, latches) ===
%CC% %FLAGS% %INC% test_safety.c ..\..\Core\Src\safety.c -o test_safety.exe || goto :fail
test_safety.exe || set FAILED=1

echo === test_wdg (check-in gate for the IWDG feed) ===
%CC% %FLAGS% %INC% test_resume.c ..\..\Core\Src\resume.c ..\..\Core\Src\ogm.c ^
  ..\..\Core\Src\maze.c ..\..\Core\Src\astar.c ..\..\Core\Src\path_smooth.c ^
  ..\..\Core\Src\path.c ..\..\navigation\lidar_guard\lidar_guard.c -o test_resume.exe -lm || goto :fail
test_resume.exe || set FAILED=1
%CC% %FLAGS% %INC% -DWDG_HOST_TEST test_wdg.c ..\..\Core\Src\wdg.c -o test_wdg.exe || goto :fail
test_wdg.exe || set FAILED=1

echo === lidar_guard component suite (navigation\lidar_guard\tests) ===
%CC% %FLAGS% %INC% ..\..\navigation\lidar_guard\tests\test_lidar_guard.c ^
  ..\..\navigation\lidar_guard\lidar_guard.c -o test_lidar_guard.exe -lm || goto :fail
test_lidar_guard.exe || set FAILED=1

if "%FAILED%"=="1" (
  echo.
  echo SOME TESTS FAILED
  exit /b 1
)
echo.
echo ALL HOST TESTS PASSED
exit /b 0

:fail
echo.
echo BUILD FAILED
exit /b 1
