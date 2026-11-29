# Host-side unit tests (Part 2 pure logic)

These tests exist because the firmware can only be *compiled* without hardware - it
cannot be run.  Everything here is deliberately free of HAL, DMA and RTOS
dependencies, so the same source file that ships in the firmware is compiled for the
PC and exercised against real cases.

```cmd
tools\host_tests\run_tests.cmd
```

Requires any host C compiler on `PATH` (MinGW-w64 `gcc` is used on the development
machine).  `arm-none-eabi-gcc` cannot run on the PC, so it is not used here.

## What is covered

| Test | Module under test | What it proves |
|---|---|---|
| `test_bt_protocol.c` | `Core/Src/bt_protocol.c` | The command grammar: `G/M/S/P/Z/?`, case-insensitivity, repeated spaces, `\r\n`, missing parameters (including `M` without a row), glued tokens, trailing junk, `\n`-then-junk, +/-`NAV_MAX_MM` boundary, maze cells 1..32 (0 and 33 rejected), 21-digit input cannot overflow int32, NULL arguments, and that `*out` is untouched when parsing fails. |
| `test_path.c` | `Core/Src/path.c` | Waypoint generation (count, exact final point, `PATH_FLAG_FINAL`, monotonic progress, step size, capacity refusal) and the tracking law (equal wheel targets when straight, in-place turn drives the wheels in opposite directions and symmetrically, yaw clamp, no NaN on a zero-length bearing). |
| `test_pose.c` | `Core/Src/pose.c` | Sign conventions: forward = +y, reverse = -y, gyro heading offset of +90 deg, wheel-difference fallback direction, turning in place does not translate, heading stays wrapped, `pose_reset()`, and no floating-point explosion on `period_ms = 0`. |
| `test_maze.c` | `Core/Src/maze.c` | The adapter: pose→map→cell and the 45 mm body-centre/axle shift (through the waypoints it emits), the 3x3 cross field (legal route, goal detection, `NO_PATH` when the LiDAR closes the only corridor), mid-cell targets, the edge observer's voting (it must not overwrite the field layout, must not guess from a stale scan), wheel RPM → mm/s + deg/s, and the guard mapping (ALLOW / OBSTACLE / STALE / argument error, verdict age). Plus, since 2026-11-29: **the map across runs** - a closed-loop two-trip simulation (plan → guard refuses a leg or the leg completes) in which the return leg inherits the outward leg's map and never drives into a known wall, the control run without the map that has to re-learn them, which config changes drop the map, and the "arrived but still braking" WAIT case at the goal centre. |
| `test_ui.c` | `Core/Src/ui_config.c`, `Core/Src/menu.c` | The map-parameter layer: both presets, every rejection rule (0/33 columns, 299 mm cell, exit outside the grid, start == exit, heading 4, stale CRC), that a refused edit leaves the live config untouched, that an edited config is relabelled CUSTOM, and the editor itself - the exact 21-column strings, scrolling of the 7 fields in a 5-row window, OK/long-OK semantics and the error text on row 6. |
| `test_flood_nav.c` (component suite) | `navigation/flood_nav` | 55 895 checks: four headings, 1x1/rectangular maps, unknown edges, no path, two-way wall sync, dynamic wall discovery, 100 random maps against an independent reference BFS, 32x32 and a 1023-step snake corridor. |
| `test_lidar_guard.c` (component suite) | `navigation/lidar_guard` | 3 682 checks: offset body front/rear, turning sweep, reversal inertia, all 360 bearings missing/stale, illegal values, and 120 integrated braking trajectories. |

The two component suites live in `navigation/*/tests/` and are run through the same
runner, so one command covers the modules, the adapter and the firmware logic.
Their own `run_tests.ps1` scripts use stricter flags (`-Wconversion -Werror`); this
machine's MinGW gcc 8.1 reports one `-Wfloat-conversion` inside `lidar_guard.c`'s
`isfinite()` call (a compiler-version quirk, not a code problem), which is why the
shared runner uses the repository's `-Wall -Wextra`.

## What is NOT covered (and cannot be, here)

* Every HAL call, DMA stream, NVIC priority and I2C timing.
* The SSD1306 itself, the MPU-6500, the encoders, the motors.
* RTOS scheduling, queue blocking, mutex behaviour.
* **Whether the LiDAR's beam 0 really points forward**, whether a no-echo bearing
  is really empty, and whether the guard is fast enough on the MCU.  Those are
  assumptions listed in the root `README.md` under "Known limitations".

Those are on the "TBD on hardware" list in `Docs/HANDOVER.md` section 7.1.  A green
run here means **the logic is self-consistent**, not that the car works.

## Stub headers

`hostinc/` shadows `Core/Inc/board_pins.h` (only the wheel diameter / track width /
counts-per-rev constants, with the same unverified values) plus no-op
`FreeRTOS.h` / `task.h`.  The `-I hostinc` comes first so the real headers are never
pulled in.  Nothing in this directory is compiled into the firmware.
