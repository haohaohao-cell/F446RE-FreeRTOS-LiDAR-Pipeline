# EBU6470U Team Project — Fully Embedded 2D-LiDAR Autonomous Mobile Robot (AMR)

**Final goal**: run the complete **Sense → Think → Act** pipeline on a NUCLEO-F446RE
(STM32F446RE) — LiDAR perception, localisation, mapping, planning, obstacle
avoidance and closed-loop motor control **all on the board**, with no PC in the
runtime loop — and drive a **5×5 maze of 70 cm cells** autonomously,
**Start → Exit → Start**.

| Item | Detail |
|---|---|
| Marking | **80 % qualitative** (CDIO: Conceive 10 / Design 10 / Implement 20 / Operate 40 / Reflection 10 / Teamwork 10) + **20 % quantitative** (benchmark) |
| Benchmark (§7.2) | Each run **≤120 s**; **≤30 s** is full credit. `P = clamp(100·(120−T)/90, 0, 100)`, `S_bench = 0.5·(P_exit + P_return)` |
| Deliverables (§8) | ≤20-page technical documentation · ≤10-minute product video · unedited time-trial video · code ZIP (with this README) · weekly progress logs |
| Hard constraints | the map is **unknown**, Start/Exit coordinates are **given**; every claimed requirement needs **observable evidence** |

**Where the project stands**: chassis, real-time architecture, LiDAR pipeline,
closed-loop control and "grid planning + LiDAR guard + on-car map parameters" are
implemented, with measured numbers and host tests behind them. The **cognition
layer (ICP / OGM / A\* / DWA / two-way mission) has not started**, and that is
the bulk of the 40-point Operate criterion. Requirement-by-requirement status is
in §2; the full plan is [`Docs/AMR_Project_Plan_CN.md`](Docs/AMR_Project_Plan_CN.md)
(Chinese).

*中文版：[README.md](README.md)*

---

## 1. What the brief asks for (section 5, in plain words)

| Group | Requirement | What it means here |
|---|---|---|
| **a Sense** | 2D LiDAR over UART (with filtering/pre-processing); encoders via Timer (odometry + closed loop); MPU-6500 over I2C (with filtering) | sensor data must be **observable**, not merely connected |
| **b Think** | pose `(x,y,θ)` + **ICP scan matching** against drift; a **2D occupancy grid map** (resolution / memory / bounds); **A\* on the OGM**; **local avoidance (DWA or equivalent)**; **Start→Exit** through an unknown maze, then **Exit→Start** using the map | this is the 40-point Operate criterion |
| **c Act** | MC520 + AT8236 PWM differential drive; wheel-speed closed loop + trajectory tracking | |
| **d Real time** | integrated Sense→Think→Act; interrupts + DMA; FreeRTOS tasks/priorities/queues/synchronisation | needs **measured** numbers, not "it uses FreeRTOS" |
| **e UI** | OLED over I2C; **push buttons via ADC** (start / return / e-stop / mode); **potentiometers**; Bluetooth telemetry | every part must be demonstrated |
| **f Safety** | fault detection, safe stop, emergency stop, controlled shutdown | sensing / motion / navigation / comms failures |
| **g Validation** | verify §5 item by item; monitoring tools such as a logic analyser | "no evidence = not implemented" |

---

## 2. Status against section 5

Legend: ✅ implemented **with evidence**　⚠️ partial　❌ not started

| §5 | Requirement | State | Evidence / gap |
|---|---|---|---|
| a | LiDAR over UART + pre-processing | ✅ | `lidar.c`: ping-pong DMA, 5-byte frame check, invalid/no-return counters, 360-bin map + **per-beam timestamp**. Gap: no outlier/median filter, quality unused |
| a | Encoders + odometry + closed loop | ✅ | TIM1/TIM8 **hardware QEP** + 3 µs filter; `pose.c`; dual PID in `motor.c`. The report justifies QEP instead of input capture |
| a | MPU-6500 + filtering | ⚠️ | DLPF configured (CONFIG=0x03), gyro Z drives heading; **no bias calibration or software low-pass** |
| b | pose + **ICP scan matching** | ❌ | only gyro heading + wheel odometry today |
| b | **OGM occupancy grid** | ❌ | only the 360-bin polar map + four edges around the current cell |
| b | **A\* on the OGM** | ❌ | `flood_nav` is a cell-graph BFS (55 895 checks) — not A\*, not on an OGM |
| b | local avoidance (DWA or equivalent) | ⚠️ | `lidar_guard` is a **safety gate** (allow/stop), not trajectory sampling |
| b | unknown maze Start→Exit→Start | ❌ | the map is seeded from the known 3×3 cross and re-initialised per run; no return leg |
| c | PWM differential drive | ✅ | TIM2/TIM4 H-bridges (driver chip part number to be confirmed) |
| c | wheel-speed loop + trajectory tracking | ✅ | 10 ms period, measured WCET **11 µs** |
| d | Sense→Think→Act integrated | ✅ | 8 tasks / 3 queues / 4 event bits, see §4 |
| d | interrupts + DMA | ✅ | USART3 LiDAR ping-pong DMA, UART5 Bluetooth RX DMA, USART2 log TX DMA, TIM6 IRQ→semaphore |
| d | FreeRTOS tasks/priorities/queues/sync | ✅ | priority order asserted at compile time; priority inheritance **measured 11→13** |
| e | OLED over I2C | ✅ | paged status screen; the config page refreshes per page to bound the bus hold |
| e | buttons (start / e-stop / mode) + **map parameter entry** | ⚠️ | **implemented**: four polled keys, config page, flash storage (`buttons.c`/`menu.c`/`ui_config*.c`, 48 host checks). **Not verified on the car**; "return to origin" not wired yet |
| e | potentiometer | ❌ | pin reserved (PA7/ADC1_IN7), not implemented |
| e | Bluetooth telemetry | ✅ | 7.5 kB/s binary frames + PC console |
| f | fault detection + safe stop | ⚠️ | have: guard veto, `S`/`Z`, leg timeout, stream watchdog, stack/malloc hooks, counters. Missing: IWDG, stall detection, battery monitoring, physical e-stop; **the guard is armed in maze mode only** |
| g | V&V + monitoring | ⚠️ | have: 7 host suites, 1 Hz diagnostics, DWT timing, bench tools. Missing: verification of the cognition layer, 0 maze runs on the car, no logic-analyser evidence in the repo |
| §7.2 | 5×5 / 70 cm / ≤120 s | ❌ | the field is the 3×3 tape cross; cruise is 120 mm/s; no return leg; no timing data |

**In one sentence**: **a / c / d are deliverable**, the e-group buttons and config
are usable, and **the whole b-group is still empty** — which is exactly the
Operate 40 points and all of the remaining work.

---

## 3. What the car can do today (demonstrable)

### 3.1 Three command sources, one pipeline

```
BT text commands (G/M/S/Z)   --+
panel keys (start/stop/conf) --+-> Q_Cmd -> PathGen -> Q_Path -> PID+Motor -> PWM
console keys (s/g/f/b/l/r/x/c/e/i/d/k/m/h) --+
```

| Command | Effect | Example |
|---|---|---|
| `G <x_mm> <y_mm>` | axis-aligned (y then x) to an absolute point | `G -700 700` |
| `M [<col> <row>]` | let `flood_nav` plan to a cell; **no arguments = use the stored map parameters** | `M 2 1` |
| `S` / `Z` | stop / stop + zero the pose | `S` |
| panel `OK` (short) | start a run with the stored parameters | — |
| panel `SEL` (short) | emergency stop (same as `S`) | — |
| panel `OK` (hold) | open the map-parameter editor | — |

### 3.2 On-car map parameters (OLED + four keys)

The field geometry is no longer compiled in: grid size, cell size, start cell,
initial heading and exit cell are edited on the panel, stored in flash and
survive a power cycle. A bare `M` runs that stored configuration, so **the panel
and the radio share one path**.

```
+---------------------+
|CFG MAZE5 5x5        |  row 0: preset + grid
|>PRESET MAZE5        |  rows 1-5: scrolling window, '>' is the selection
| COLS   5            |
| ROWS   5            |
| CELL   700mm        |
| START  1,5          |
|SEL  -/+  OK=GO      |  row 7: permanent key legend
+---------------------+
```

- **Parameters only, never walls**: the brief says the map is unknown and must be
  explored, so walls can only come from the LiDAR at run time.
- The key order does not have to be known in advance: the console key `k` prints
  `[btn] raw 1111 pressed: none | stable 1111`, so pressing each key identifies
  which pad is which without unscrewing the module.
- The configuration lives in an **append-only log** in the spare last flash
  sector (24 B + CRC32 per record): a save writes six words, and the 128 KB
  sector is erased only once every ~5400 saves instead of on every save (which
  would stall the whole system for 1–2 s).

### 3.3 Other things worth showing

- **1 Hz diagnostics** (7 lines, §8): period/jitter/WCET, queue depth, stack
  headroom, failure counters.
- **Priority inheritance demo**: press `i`; the holder's priority is measured at
  11→13 with the mutex versus 11 with a binary semaphore.
- **Bench tools**: `bench_p0 -Test symmetry/battery`, `bt_link_check` (proves the
  link by byte rate), `nav_run`.
- **PC side**: point-cloud viewer (`pc_app/`) and drive console
  (`demo\demo_ui.cmd`) — **visualisation only, never in the control loop**.

---

## 4. Architecture

```
   BT COM10 --"G 0 1400\n"--> UART5 --DMA1_S0--> bt_rx.c --semaphore--> BT RX task
   panel keys --polled (50 ms)--> buttons.c --> menu.c --validate/store--> Q_Cmd (8 B)
                                                                          | Q_Cmd (4x8B, overwrite oldest)
                                                                          v
                                                                    PathGen task
                                                    G: hard-coded legs | M: flood_nav plans
                                                                          | Q_Path (16x8B, producer blocks)
                                                                          v
  TIM1/TIM8 hardware QEP --> Pose task -----------------------------> PID+Motor task (10 ms)
  MPU-6500 --I2C1 (mutex)--> imu.c gyro --> pose.c                        | guard gate: no ALLOW, no motor write
                                                                          v
                                                              TIM4 / TIM2 H-bridges --> wheels

  RPLidar C1 --USART3 + DMA (circular 2x1024 B)--> lidar.c --> Q_Lidar (8x12B, drop) --> LiDAR task
                                                  | 360-bin map + per-beam timestamps
                                                  v  once per block (~22 ms, maze mode only)
                                            lidar_guard_evaluate -> verdict + timestamp
  Telemetry and OLED/keys: 50 ms tasks; 1 Hz block, binary frames, paged display, config page (<=3 pages/slot)
```

**Why the guard is evaluated in the LiDAR task and the control task only reads a
verdict**: `lidar_guard_evaluate()` sweeps 360 bearings in double precision, and
this FPU is single-precision only, so doubles are software. The control task is
11 µs inside a 10 ms period; putting that sweep in it would trade a **measured**
margin for an **unmeasured** one. The LiDAR task already owns the 360-bin map (no
critical section needed for the snapshot), runs every ~22 ms, and publishes one
32-bit verdict plus its timestamp; the 10 ms task reads it every cycle and treats
**an old verdict exactly like a refusal: stop**.

**Eight tasks** (on Cortex-M a larger number is a lower priority; `app_rtos.h` is
the authoritative copy):

| # | Task | Prio | Stack | Period / trigger | Job |
|---|---|---|---|---|---|
| 1 | `pidMotor` | 40 | 1024 | 10 ms | PID + motor output + guard gate |
| 2 | `imuAcq` | 37 | 1024 | TIM6 semaphore | MPU-6500 sampling (task context, across the bus mutex) |
| 3 | `pose` | 36 | 768 | 10 ms | odometry + gyro heading |
| 4 | `lidarProc` | 34 | 2048 | `Q_Lidar` (100 ms guard) | parse 360 beams + guard verdict |
| 5 | `pathGen` | 30 | 1536 | `Q_Cmd` / end of leg | waypoints / maze planning / mission |
| 6 | `btRx` | 28 | 768 | UART5 semaphore | Bluetooth command parsing |
| 7 | `btTx` | 22 | 1024 | 50 ms | telemetry + console keys |
| 8 | `oled` | 20 | 2048 | 50 ms | display, key polling, config page, 1 Hz block |

**Three queues, each with a different overflow policy** (plus four event bits:
`STOP` / `NEW_PATH` / `LEG_DONE` / `BLOCKED`):

| Queue | Depth | Message | When full |
|---|---|---|---|
| `Q_Lidar` | 8 | 12 B block descriptor | **drop**, count `ql` |
| `Q_Cmd` | 4 | 8 B command | **overwrite oldest**, count `qc` |
| `Q_Path` | 16 | 8 B waypoint | **producer blocks** 50 ms, count `qpt` |

**How planning and the guard were wired in** (two pure-C11 modules from a
teammate, **not modified**):

```
navigation/flood_nav     grid pathfinding (<=32x32, BFS distance field + lookahead)
navigation/lidar_guard   360-beam collision verdict (envelope + braking + freshness)
        |  exactly one adapter layer
Core/Src/maze.c          pose<->grid transform, the 45 mm body/axle shift, edge observation, guard input
Core/Src/ui_config.c     map parameters (presets/validation/CRC); ui_config_store.c owns flash
```

The adapter has no HAL and no RTOS, which is why `maze.c`, `menu.c` and
`ui_config.c` are all testable on a PC — that is what makes "replaceable
components" and "verifiable logic" true at the same time.

---

## 5. Implemented subsystems and engineering evidence

### 5.1 Measured numbers (Part 2 phase, still valid)

Raw logs in [`tools/logs/`](tools/logs); every number below is greppable there.

| Metric | Measured | Field |
|---|---|---|
| Motor task period / jitter / WCET | **10.00 ms / 42 µs / 11 µs** (budget 700 µs) | `M: per/jit/wc` |
| Periodic-task overruns | **0** | `ov m0 p0` |
| IMU sample rate | **100 /s** (TIM6 IRQ → semaphore) | `IMU:` |
| Longest I2C hold | **2.4 ms** with the panel (1.5 ms without) | `hold` |
| LiDAR pipeline | **24–25 blocks/s**, `Q_Lidar` peak 0/8 | `blk` / `q` |
| Heap used | **17 104 / 32 768 B** | `H:` |
| Bluetooth link | **7486–7527 B/s** over 60 s, no gaps | `bt_link_check -Loop` |
| Wheel symmetry | R/L **1.03 / 1.14** (1.80 / 4.74 before the encoder-filter fix) | `bench_p0 -Test symmetry` |
| Priority inheritance | holder **11 → 13** (mutex) / **11** (binary semaphore) | `i` key |
| Image | `text 124 128 / data 128 / bss 67 000` (of 128 KB RAM) | `arm-none-eabi-size` |

> These are **platform capability** evidence (group d and the Implement 20), not
> the project benchmark result — that needs the two-way mission (§9).

### 5.2 Host tests (no hardware, one command)

```cmd
tools\host_tests\run_tests.cmd
```

| Suite | Checks | Coverage |
|---|---|---|
| protocol | 65 | `G/M/S/P/Z/?` grammar, bounds, glued tokens, maze cells 1..32 |
| path | 196 | waypoint geometry, tracking law, capacity refusal |
| odometry | 18 | sign conventions, gyro fallback, pivot without translation |
| navigation adapter | 57 | pose↔grid, the 45 mm shift, edge-observation voting, guard mapping |
| map parameters / menu | 48 | presets, ten rejection rules, the exact screen text, scrolling, actions |
| `flood_nav` component | **55 895** | 100 random maps against an independent BFS, 21 online runs, 32×32 |
| `lidar_guard` component | **3 682** | offset body, turning sweep, per-beam missing/stale, 120 braking trajectories |

### 5.3 Eight bugs that will come back if this is rewritten

Each was located on the real board; drop the fix and it returns. Full write-ups in
the Part 2 report §11.

| # | Symptom | Root cause | Fix |
|---|---|---|---|
| A | seven banners print, then the car freezes while TIM7 keeps ticking | the stack-overflow hook sets BASEPRI=0x50, which cannot mask priority-0 TIM7 | stacks 512→1024, 1024→2048 |
| B | `G` generates waypoints but the car never moves | `osEventFlagsWait` returns `0xFFFFFFFD` for "no event"; `& 1` read that as STOP | test `flags & 0x80000000` first |
| C | right wheel spins backwards, car pivots on the spot | the motor is on PB6/PB7 but fitted on the right, polarity inverted | swap the two groups in `board_pins.h`, keep `RIGHT_INVERT` |
| D | 28 % of the commanded speed | integral clamp 120×ki0.15 = 2 % of the output | retune kp/ki/clamp together |
| E | the queue is empty right after `G` | the test script's late `S` cleared the fresh path | let the command arrive before closing the port |
| F | right wheel 0.5× forward, 4.7× reverse | QEP input filter 190 ns, brush noise counted as edges | 3 µs filter in `encoder.c` |
| G | a 1.4 m run "completed" after 1.2 s | `PATH: g/r` is cumulative since boot, not per run | `QP == 0` plus pose-at-target |
| H | cold start prints `imu=-1`, heading falls back to the wheels, `iw` climbs at 10/s | the IMU init window was 5×20 ms and the MPU-6500 needs ~100 ms of stable supply | retry for ~1 s; always start TIM6 |

### 5.4 The two components from the collaborator (unchanged)

| Component | Contents | Verification |
|---|---|---|
| `navigation/flood_nav` | grid pathfinding: `init/observe/set_location/next`; perimeter walls, unknown interior, lookahead target, bounded BFS (≤1024 dequeues) | 55 895 own checks; **source untouched** |
| `navigation/lidar_guard` | 360-beam verdict: `ALLOW/STOP_OBSTACLE/STOP_COVERAGE/STOP_STALE/ERR_ARGUMENT`, with reaction time and braking distance | 3 682 own checks; **source untouched** |

Both arrived as "compiles, tests, but is not in any build" modules (see their own
`README.md` and `README_NEW.md` in the git history). Integration did three things:
**put them in the build**, **write the adapter**, and **teach the controller their
semantics**.

---

## 6. Build

`make` is not on `PATH`; add CubeIDE's toolchain first:

```powershell
$env:PATH = "D:\CubeIDE\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.100.202601091506\tools\bin;D:\CubeIDE\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin;" + $env:PATH
```

```cmd
make -C Debug -j8 all
```

Must be **0 warnings / 0 errors**. Current image:

```
text    data     bss
124128   128   67000
```

`navigation/` is part of the build (two source entries and two include paths in
both Debug and Release; the `tests` subfolders are excluded with
`excluding="tests"` because each has a `main`). Verified with a headless CubeIDE
build: the regenerated `sources.mk` lists only the two module folders, and the
image is the same 124 128 B.

---

## 7. Run it

### 7.1 Look at the board first

```cmd
tools\banner.cmd            :: SWD reset + print the boot lines (no flashing)
tools\flash_and_monitor.cmd :: flash + verify + 15 s capture
tools\serial_console.cmd    :: live 1 Hz console, keys s/g/f/b/l/r/x/c/e/i/d/k/m/h
```

Three boot lines must be checked:

```
[drive] frame: REVERSED (drives wheels-first)      <- how the car is placed
[ui] cfg CROSS3 3x3 700mm start 2,3 exit 2,1 heading 0 (preset)   <- where the parameters came from
Block4.5 Part2 ready imu=0 oled=0 i2c=0 bt=0 log=0                <- driver status
```

`(preset)` = compiled-in preset; `(flash)` = parameters stored from the panel.

### 7.2 Drive it

```cmd
:: one window for the whole session (holds COM10)
demo\demo_ui.cmd

:: one double-click per run (hard-coded G route)
demo\demo_1_straight.cmd      :: zero, then G 0 1400
demo\demo_2_left.cmd          :: zero, then G -700 700
demo\demo_3_right.cmd         :: zero, then G 700 700

:: maze mode (flood_nav plans, lidar_guard gates)
demo\demo_4_maze_north.cmd    :: zero, then M 2 1
demo\demo_5_maze_west.cmd     :: zero, then M 1 2

:: panel: OK = start, SEL = emergency stop, hold OK = config page
```

Command line equivalents:

```cmd
tools\bt_run.cmd "0 1400"      :: zero + drive (quote negative targets)
tools\maze_run.cmd "2 1"       :: zero + maze mode to cell (2,1)
tools\bt_send.cmd "M 3 2"      :: single command (no Z: continues from the current pose)
tools\bt_link_check.cmd        :: prove the link (prints bytes/s, 0 B/s = dead)
```

Frame convention: **+y is forward (currently the driven-wheel end), +x is the
car's right**, millimetres, ±5000. Every `G`/`M` is preceded by `Z` (pose and path
zeroed), so the car must stand at the start point with its **driven-wheel end
facing north**. `M` takes **cell numbers** (`M <col> <row>`, 1-based), not
millimetres.

### 7.3 Three symptoms worth knowing

| On COM8 | Meaning | Action |
|---|---|---|
| `[maze] no LiDAR verdict after 1000 ms` + `guard veto: result 3` | LiDAR not spinning / data stale | wait a second, re-issue |
| `guard veto: result 2` | insufficient coverage; check `nr` inside `mz(...)` on the `CNT:` line | clear the area or check the sensor |
| `guard veto: result 1` | something inside the envelope (~275 mm + 150 mm body allowance at 120 mm/s) | clear the area; do not loosen the guard to make it move |

---

## 8. Reading the 1 Hz block

```
[1s] L: blk24 q0/8 p2435 | M: per10.00 jit42 wc11 | C: q0/4 | G: 0/0
[1s] P: eh90.0 ex0 ey0 | QP: 0 | PATH: g0 r0 | MZ: - 2,1 l0
[1s] I2C: ok2516 err0 hold2.4ms | H: 17104/32768 | WD: 0 | IMU: 100/s
[1s] STK: 680 504 464 1280 768 576 636 1096
[1s] T10: m10.00/42/11 p11.38/1383/12 | ov m0 p0
[1s] T50: b51.26/1266/1116 o51.11/1114/17374 | ov b0 o0
[1s] CNT: ql0 qc0 qpt0 imu0 bt(s0 r0 o0 u0) log0 iw0 mz(b0 s0 o0 nr0)
```

| Line | Meaning |
|---|---|
| 1 | LiDAR block rate / `Q_Lidar` peak / worst parse time; motor period, jitter, WCET; `Q_Cmd` depth; **guard evaluation time and latest verdict** (0 = ALLOW) |
| 2 | pose `eh`(0.1°)/`ex`/`ey`; `Q_Path` depth; cumulative waypoints; **maze state letter**, goal cell, legs planned |
| 3 | I2C ok/err/longest hold; heap; watchdog (off); measured IMU rate |
| 4 | free stack of the eight tasks (fixed order) |
| 5–6 | period/jitter/WCET and overruns of the four periodic tasks |
| 7 | failure counters — **all zero is healthy**; `mz(...)` is the maze's blocked / vetoed / observed / no-echo counts |

Read it as: `q` (is parsing keeping up) → `M: wc` (period budget) → `I2C: hold`
(over 3 ms?) → `STK` (stack headroom) → `CNT` (any silent failure).

---

## 9. What is still missing (roadmap)

The full breakdown (work packages, acceptance criteria, memory and real-time
budgets, risks and fallbacks) is in
[`Docs/AMR_Project_Plan_CN.md`](Docs/AMR_Project_Plan_CN.md). Summary:

| WP | Content | Estimate | Risk |
|---|---|---|---|
| WP0 | calibration: wheel diameter/track measured, gyro bias, LiDAR zero angle, **braking distance → replace the guard's placeholder**, speed up to 200–250 mm/s | 4–5 days | medium |
| WP1 | **OGM**: 5 cm mapping + 10 cm planning grid, ray casting + log-odds | 5–6 | low |
| WP2 | **ICP scan matching** (correlative coarse search + point-to-grid refinement, single precision, 5–10 Hz) | 8–12 | **high** |
| WP3 | **A\* on the planning grid** (inflation + smoothing), keeping `flood_nav` for comparison | 3–4 | low |
| WP4 | **two-way mission**: Start→Exit→Start, map kept across runs, dead-end memory | 5–6 | medium |
| WP5 | DWA-lite local avoidance (reusing the guard envelope as the feasibility test) | 4–5 | medium-low |
| WP6 | panel completion: potentiometer, read-only map view, key order confirmed on the car | 2–3 | low |
| WP7 | safety: IWDG (health-gated), stall detection, battery, physical e-stop, guard armed in every mode | 3 | low |
| WP8 | build the 5×5 maze, integrate the two-way mission, time it (target 45–70 s; 30 s as a stretch) | 5–6 | medium |
| WP9 | deliverables: 20-page document, 10-minute video, time-trial video, ZIP, weekly logs | 8–10 | medium |

**ICP is the critical path**: get a prototype working in week 2 or take the
documented fallback (heading-only correction / landmark relocalisation) — do not
let it drift into week 6. The fallback triggers are in the plan's risk table.

---

## 10. Known limitations

Listed deliberately, so nothing here reads as better than it is.

| Item | State |
|---|---|
| **Cognition layer (ICP/OGM/A\*/DWA/two-way)** | **not started** - the bulk of Operate 40 |
| **Maze runs on the car** | **0**; planning, observation and the guard are host-verified only |
| **Benchmark result** | none; the 5×5 field is not built yet |
| **LiDAR zero angle** | assumed "beam 0 = straight ahead", **uncalibrated**; flip `MAZE_LIDAR_CW` if left and right are swapped |
| **No echo = 2 m free** | an **assumption**, not a measurement; dark, tilted or low obstacles may not return |
| **The Part 2 field is tape** | a 2-D LiDAR cannot see tape; the project maze has real foam walls |
| **Key wiring** | assumed four discrete switches to GND; confirm with the `k` probe mode |
| **Config storage** | 48 host checks pass, **not verified on the car**; trust it once the boot banner says `(flash)` |
| **Guard evaluation time** | not measured on the MCU; the `G:` field exists for it, and above ~2 ms the evaluation should run once every N blocks |
| **Wheel track / diameter** | `130 mm` / `65 mm` are **assumptions**, never caliper-measured — the dominant term in the turning error |
| **IWDG / stall / battery** | not implemented (`WD: 0` is deliberate) |
| **Bluetooth downlink** | no acknowledgements for `G`/`S`/`M`; the link is command-down, telemetry-up |
| **Heading source** | the gyro zero is taken at power-up, so the car must stand still for 1–2 s |
| **Driver chip** | `board_pins.h` only names the H-bridge pins; confirm AT8236 |

Two physical facts, stated up front:

- **The dead band grows with load**: 20–30 % duty does not turn the wheels
  unloaded, and 40 % cannot move the car with a weak pack. The navigation loop is
  closed so it copes; the open-loop jog keys do not.
- **Translation during a pivot is not modelled**: the pose assumes rotation about
  the axle centre without translating. Friction and the unverified track width
  break that by tens of millimetres — exactly the residual the tape measures on
  turning runs.

---

## 11. Repository layout

```
Core/Src/app_rtos.c        8 tasks, 3 queues, 4 event bits, 1 Hz block, maze runs, UI page scheduling
Core/Src/app.c             boot order, NVIC table, HAL dispatch, config load
Core/Src/maze.c            adapter: pose<->grid, 45 mm shift, edge observation, guard input (no HAL)
Core/Src/menu.c            config page state machine + 8x21 text (no HAL)
Core/Src/ui_config.c       map parameters: presets/validation/CRC (no HAL)
Core/Src/ui_config_store.c the only file that writes flash (sector 7 append log)
Core/Src/buttons.c         four keys: polling, debounce, long press, event queue, `k` probe
Core/Src/path.c            axis-aligned waypoints + heading law
Core/Src/motor.c           TIM4/TIM2 PWM + dual PID + drive-frame mapping
Core/Src/encoder.c         TIM1/TIM8 hardware QEP (3 us input filter)
Core/Src/pose.c            odometry + gyro heading
Core/Src/imu.c             MPU-6500 sampling in task context
Core/Src/i2c_bus.c         sole owner of I2C1 (priority-inheritance mutex)
Core/Src/oled.c            SSD1306 driver, 16-byte chunks
Core/Src/lidar.c           RPLidar C1 parser + 360-bin map + per-beam timestamps
Core/Src/telemetry.c       UART5 binary frames, DMA1_Stream7
Core/Inc/board_pins.h      single source of truth: pins/timers/DMA/NVIC/keys
navigation/flood_nav/      grid pathfinding component (pure C11, 55 895 own checks)
navigation/lidar_guard/    collision-guard component (pure C11, 3 682 own checks)
tools/                     banner / drive_ui / bt_run / maze_run / bench_p0 / nav_run / host tests
demo/                      double-click launchers
Docs/                      design report, demo material, standards, handover, project plan
pc_app/                    PC point-cloud viewer (Python + matplotlib, visualisation only)
```

## 12. Documentation

| Document | Contents |
|---|---|
| [`Docs/AMR_Project_Plan_CN.md`](Docs/AMR_Project_Plan_CN.md) | **project plan**: requirement breakdown, work packages, schedule, risks, verification, deliverable outline |
| [`navigation/flood_nav/README.md`](navigation/flood_nav/README.md) | flood fill: interface, coordinate contract, lookahead semantics, bounded execution |
| [`navigation/lidar_guard/README.md`](navigation/lidar_guard/README.md) | the guard: envelope, braking distance, 360-beam state, return values |
| [`Core/Inc/maze.h`](Core/Inc/maze.h) | adapter contract: transforms, the 45 mm shift, observation and gating |
| [`Core/Inc/ui_config.h`](Core/Inc/ui_config.h) | map parameters: presets, validation rules, storage format |
| [`Docs/Block4.5_Part2_Design_Report_CN.docx`](Docs/Block4.5_Part2_Design_Report_CN.docx) | Part 2 design report (architecture argument, measured numbers, bug post-mortems) - evidence for Implement and Operate |
| [`Docs/CODING_STANDARDS.md`](Docs/CODING_STANDARDS.md) | the rules this code was written against |
| [`Docs/HANDOVER.md`](Docs/HANDOVER.md) | on-hardware record: failure scenes, debugging technique |
| [`Docs/NEXT_SESSION.md`](Docs/NEXT_SESSION.md) | handover: current state, open items |

## 13. Third-party components

- FreeRTOS 10.3.1 + ST's CMSIS-RTOS v2 wrapper
- STM32F4 HAL
- `pc_app/`: PC point-cloud viewer (Python + matplotlib, decodes the binary telemetry)

The two modules under `navigation/` were provided by a teammate (pure C11, no
external dependencies, with their own tests); **their source is unmodified**.
Course example code and lecture material are **not** part of this repository.
