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
| `test_maze.c` | `Core/Src/maze.c` | The adapter: pose→map→cell and the 45 mm body-centre/axle shift (through the waypoints it emits), the 3x3 cross field (legal route, goal detection, `NO_PATH` when the LiDAR closes the only corridor), mid-cell targets, the edge observer's voting (it must not overwrite the field layout, must not guess from a stale scan), wheel RPM → mm/s + deg/s, and the guard mapping (ALLOW / OBSTACLE / STALE / argument error, verdict age). Plus, since 2026-11-29: **the map across runs** - a closed-loop two-trip simulation (plan → guard refuses a leg or the leg completes) in which the return leg inherits the outward leg's map and never drives into a known wall, the control run without the map that has to re-learn them, which config changes drop the map, and the "arrived but still braking" WAIT case at the goal centre. Since 2026-12-06: **the OGM window** (start and exit inside, 4 m for the 3.5 m field, identical on a re-begin, clipped for a 22 m field) and the goal point in the pose frame. |
| `test_ogm.c` | `Core/Src/ogm.c` | The occupancy grid: lifecycle (same window keeps the map for the return leg, a different window or forget() clears it), one ray in both handedness settings, log-odds saturation, the no-echo / self-return / stale policies, the thresholds against the probability they represent, and a **synthetic 360-ray box room against an analytic ground truth** (no occupied cell more than 1.5 cells from a wall, no free cell outside the room, all four walls found). Plus PGM orientation/value convention and the ASCII export. |
| `test_astar.c` | `Core/Src/astar.c` | The A* planner: grid API, straight and L-shaped paths, a wall with a gap (detour, every sampled point in a free cell), no path, outside/argument errors, truncation to `max_points`, the unknown-cell cost trade-off, **30 random 40x40 weighted grids against an independent Dijkstra** (same reachability and same optimal cost), and the OGM bridge (2x2 pooling, 150 mm inflation, an empty map still plans optimistically). |
| `test_icp.c` | `Core/Src/icp.c` | Point-to-point ICP: decimation/handedness/policies, known rigid motions (5-10 deg, with and without 5 mm noise, 30% of the current cloud missing), the **seed-matters** case (an identity seed aliases on a 5 deg scan-to-scan rotation), degenerate/no-overlap rejections, every fusion gate (n, RMSE, correction, snap, alpha), angle wrapping at +-180, and a synthetic scan round-trip. |
| `test_sensor_filter.c` | `Core/Src/sensor_filter.c` | The map feed filter: clean scan passthrough, one-bin phantom/through-wall spikes removed and the hole filled from the neighbours, one-bin dropouts filled only when the neighbours agree, no cascade over two holes, range/quality/stale/no-return policies and counters, the bin-0 wrap, idempotence, `sensor_median3`, and the first-order low-pass (priming, step response, clamping, swing reduction). |
| `test_safety.c` | `Core/Src/safety.c` | The supervision layer: armed/unarmed behaviour, the four liveness windows, failed samples not refreshing, live faults clearing and event faults latching, per-wheel stall (40% floor, 500 ms window, one jammed wheel while the other spins), battery 1 s window, e-stop latch, explicit clear restarting the timers, rising-edge counters, watchdog-feed rule, and the fault text. |
| `test_ui.c` | `Core/Src/ui_config.c`, `Core/Src/menu.c` | The map-parameter layer: both presets, every rejection rule (0/33 columns, 299 mm cell, exit outside the grid, start == exit, heading 4, stale CRC), that a refused edit leaves the live config untouched, that an edited config is relabelled CUSTOM, and the editor itself - the exact 21-column strings, scrolling of the 7 fields in a 5-row window, OK/long-OK semantics and the error text on row 6. |
| `test_flood_nav.c` (component suite) | `navigation/flood_nav` | 55 895 checks: four headings, 1x1/rectangular maps, unknown edges, no path, two-way wall sync, dynamic wall discovery, 100 random maps against an independent reference BFS, 32x32 and a 1023-step snake corridor. |
| `test_lidar_guard.c` (component suite) | `navigation/lidar_guard` | 3 682 checks: offset body front/rear, turning sweep, reversal inertia, all 360 bearings missing/stale, illegal values, and 120 integrated braking trajectories. |

The two component suites live in `navigation/*/tests/` and are run through the same
runner, so one command covers the modules, the adapter and the firmware logic.
Their own `run_tests.ps1` scripts use stricter flags (`-Wconversion -Werror`); this
machine's MinGW gcc 8.1 reports one `-Wfloat-conversion` inside `lidar_guard.c`'s
`isfinite()` call (a compiler-version quirk, not a code problem), which is why the
shared runner uses the repository's `-Wall -Wextra`.

Current counts (2026-12-06): **65 / 196 / 18 / 141 / 48 / 90 / 113 / 64 / 42 / 44 /
55 895 / 3 682 = 60 403 checks**.

## Reference-simulation comparison (not part of `run_tests.cmd`)

The OGM acceptance in the plan is "the same scan produces the same picture as the
course reference simulation".  That needs Python + numpy + the course materials,
which are outside this repository, so it is a separate two-step tool:

```cmd
:: from the repository root
mkdir build\ogm_compare
gcc -std=gnu11 -O1 -I tools\host_tests\hostinc -I Core\Inc ^
    tools\host_tests\ogm_dump.c Core\Src\ogm.c -o tools\host_tests\ogm_dump.exe -lm
tools\host_tests\ogm_dump.exe build\ogm_compare
python tools\host_tests\ref_ogm_compare.py build\ogm_compare
```

`ogm_dump` writes the C map (`ogm_box_c.pgm`) and the exact rays it used
(`ogm_box_scan.csv`); `ref_ogm_compare.py` replays them through
`embedded_algorithm.update_ogm()` and diffs the occupied sets within a one-cell
tolerance.  Last run: **1 cell outside the tolerance** (a half-cell float-boundary
convention difference), 4.28 % exact mismatch, side-by-side PNG written.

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
