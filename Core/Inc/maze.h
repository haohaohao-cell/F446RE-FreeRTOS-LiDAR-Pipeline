/* -----------------------------------------------------------------------------
 * maze.h - the adapter that puts the two staged navigation components
 *          (navigation/flood_nav, navigation/lidar_guard) on this chassis.
 *
 * WHY THIS FILE EXISTS (CODING_STANDARDS 9.1, the abstraction seam)
 * ---------------------------------------------------------------
 * flood_nav and lidar_guard were delivered as pure C11 modules: no HAL, no
 * RTOS, no pose, no LiDAR driver, no motor.  That is what made them testable
 * on a PC, and it is also why they do exactly nothing on the car until
 * something bridges them.  This file is that bridge, and it is the ONLY place
 * where the three interfaces meet:
 *
 *   transform  pose (x right / y forward / heading from +x) <-> map (east/north)
 *   decision   flood_nav_next() -> a target cell centre -> Q_Path waypoints
 *   veto       lidar_guard_evaluate() -> ALLOW / STOP -> PID+Motor task
 *
 * WHY THE ADAPTER IS NOT INSIDE EITHER MODULE: an adapter that lived in
 * flood_nav.c would force the planner to know about the LiDAR map, and one in
 * lidar_guard.c would force a safety check to know about waypoints.  Keeping it
 * here means the modules stay replaceable and the seams stay testable: this
 * file has no HAL and no FreeRTOS call, so tools/host_tests can link it.
 *
 * COORDINATE CONTRACT (read before changing any number)
 * -----------------------------------------------------
 *   pose  (pose.h)  x + right, y + forward, heading + counter-clockwise from
 *                   the +x axis.  The origin is the AXLE MIDPOINT (= LiDAR
 *                   origin) at power-up, after 'Z'.
 *   map   (flood_nav.h)  +east / +north, cells are (col, row) with (1,1) at
 *                   the top-left, col grows east, row grows SOUTH.
 *   bridge  the pose frame at power-up is rotated onto the map by
 *                   initial_heading, and the pose origin IS the centre of the
 *                   start cell.  Place the car so that the axle midpoint sits
 *                   on that centre line, not the body centre.
 *   offset  the controller steers the axle; flood_nav names CELL CENTRES that
 *                   the BODY centre should pass.  The body centre is 45 mm IN
 *                   FRONT of the axle (confirmed geometry), so every target is
 *                   shifted back by 45 mm along the direction of travel before
 *                   it becomes a waypoint: P_axle = C_cell - 45 * f.
 *
 * STATUS: this adapter is wired into the firmware build.  What is measured and
 * what is still an assumption is listed in README.md ("迷宫模式").  In
 * particular the LiDAR mounting zero angle and the wheel geometry are
 * unverified, and the acceptance field is tape on the floor, which a 2-D LiDAR
 * cannot see.
 * -------------------------------------------------------------------------- */

#ifndef MAZE_H
#define MAZE_H

#include <stdint.h>

#include "pose.h"
#include "path.h"
#include "path_smooth.h"
#include "ogm.h"
#include "flood_nav.h"
#include "lidar_guard.h"

/* ========================================================================== */
/* 1. The teaching field                                                      */
/* ========================================================================== */
/* The acceptance field (Block 4.5 Part 2, slide 3) is a cross of tape on the
 * floor: a north arm 1400 mm long, and a west/east pair that starts 700 mm up.
 * With 700 mm cells that is exactly the five cells below, in a 3x3 grid:
 *
 *        row 1   |   (2,1) north goal  (0, +1400)
 *        row 2   | (1,2) west goal -- (2,2) crossing -- (3,2) east goal
 *        row 3   |   (2,3) START  (0, 0)  = pose origin
 *                    col 1        col 2          col 3
 *
 * The four corner cells are outside the tape, so maze_seed_field() walls off
 * every edge that leaves the cross.  Nothing else about the field is assumed:
 * the corridor edges stay UNKNOWN until the LiDAR confirms them, which is why
 * the first leg is reported READY_UNVERIFIED and every later one READY.
 *
 * CHANGE THE FIELD HERE, in one place.  A different grid size also needs
 * maze_seed_field() adjusted - it only pretends to know the cross. */
#define MAZE_DEFAULT_COLS        3U
#define MAZE_DEFAULT_ROWS        3U
#define MAZE_CELL_MM             700U
#define MAZE_LOOKAHEAD_MM        700U   /* one cell: re-plan at every centre  */
#define MAZE_START_COL           2U
#define MAZE_START_ROW           3U
#define MAZE_DEFAULT_GOAL_COL    2U     /* bare 'M' drives the north arm      */
#define MAZE_DEFAULT_GOAL_ROW    1U
#define MAZE_INITIAL_HEADING     FLOOD_NAV_NORTH
/* Column and row of the crossing between the arms (see the picture). */
#define MAZE_CROSS_COL           MAZE_START_COL
#define MAZE_CROSS_ROW           (MAZE_START_ROW - 1U)

/* ========================================================================== */
/* 2. Chassis geometry and tolerances                                         */
/* ========================================================================== */
/* Confirmed on the real chassis: round body, radius 100 mm, body centre 45 mm
 * in front of the axle midpoint (= the LiDAR origin = the pose reference). */
#define MAZE_BODY_RADIUS_MM      100.0f
#define MAZE_CENTER_FORWARD_MM    45.0f

/* "At the cell centre" for flood_nav's FINISHED rule.  Same 30 mm the
 * controller uses for a waypoint, so "arrived" means the same thing in both
 * layers instead of two tolerances that disagree. */
#define MAZE_CENTER_TOL_MM        PATH_ARRIVE_MM
/* "Stopped": below this the car has finished braking.  The PID task stops the
 * motor on the final waypoint, so this is a coast-down test, not a control
 * target. */
#define MAZE_STOPPED_MM_S          5.0f
#define MAZE_STOPPED_DPS          10.0f

/* A leg that produces no new target for this long is a stuck car, not a slow
 * one: 120 mm/s over 700 mm is under 6 s. */
#define MAZE_LEG_TIMEOUT_MS     20000U

/* ========================================================================== */
/* 3. LiDAR guard policy                                                      */
/* ========================================================================== */
/* The guard needs a verdict for EVERY one of the 360 bins, so two policies have
 * to be settled here, not inside the module (the module refuses to guess):
 *
 * (a) A bin with no return at all.  The RPLidar C1 reports distance 0 when it
 *     got no echo - which can mean "nothing within 12 m" or "a dark, tilted or
 *     absorbing surface".  Treating that as MISSING would make the guard
 *     refuse motion in any real room, so a no-return bin is fed in as CLEAR
 *     with an ASSUMED free range.  The assumption is bounded, is visible in the
 *     'nr' counter of the 1 Hz line, and is the price of a first working
 *     version: a black chair leg inside MAZE_NORETURN_FREE_MM defeats it.
 * (b) A bin older than MAZE_GUARD_MAX_AGE_MS is STALE.  The 360-bin map is
 *     rolling, so a bin keeps its last distance; only the per-bin timestamp
 *     (lidar_get_scan_aged) makes the difference between "fresh" and "left
 *     over from two turns ago" observable.
 */
#define MAZE_NORETURN_FREE_MM   2000.0f  /* ASSUMPTION, see (a) above          */
/* LiDAR handedness: 1 = the RPLidar's bin angle grows CLOCKWISE (measured
 * 2026-11-28).  One value for every consumer: guard, observer, OGM, ICP. */
#define MAZE_LIDAR_CW_FLAG      1U
#define MAZE_SCAN_MAX_AGE_MS     200U    /* one revolution at 10 Hz is 100 ms  */
#define MAZE_GUARD_MAX_AGE_MS    150U    /* verdict older than this = no trust */

/* Envelope tuning of lidar_guard (2026-12-06, host closed-loop sweep).
 *
 * WHY THE GUARD COULD NOT DRIVE THE MAZE
 * --------------------------------------
 * Self-occlusion was fixed on 11-28 (MAZE_SELF_RANGE_MM).  What stopped the
 * guarded 12-06 run ("giving up after 12 refused legs", body still ~290 mm
 * from every wall) was the envelope itself: reaction 200 ms + scan age
 * 200 ms with a 200 mm/s^2 / 180 deg/s^2 brake turns a 70 deg/s rolling turn
 * into ~160 mm of yaw padding, and with the 40 + 40 mm margin of that morning
 * the envelope reached both walls of a 700 mm corridor.  Host sweep
 * (test_maze.c, guard ENFORCED, MAZE5 Start->Exit, 240 mm/s):
 *   margin 40+40, react 200, brake 200/180 : never finishes (382 vetoes)
 *   margin 20+30, react 200, brake 200/180 : 40.6 s, 5 vetoes
 *   margin 30+30, react 160, brake 300/180 : 34.2 s, 3 vetoes
 *   margin 30+30, react 160, brake 400/270 : 32.8 s, 2 vetoes   <- chosen
 *   margin 30+30, react 160, brake 600/360 : 32.6 s, 2 vetoes
 *   margin 40+40, react 160, brake 400/270 : never finishes
 *
 * WHERE THE NUMBERS COME FROM
 *   reaction 160 ms  = MAZE_GUARD_MAX_AGE_MS (the PID task accepts a verdict
 *                      that old) + one 10 ms PID period.  Not a guess: it is
 *                      the worst case the firmware allows.
 *   scan age 200 ms  = MAZE_SCAN_MAX_AGE_MS, unchanged.
 *   margin 30 + 30   = above the module's reference 20 + 30 (150 mm envelope
 *                      -> 160 mm), below the 40 + 40 that cannot turn.
 *   brake 400 mm/s^2, 270 deg/s^2: STILL PLACEHOLDERS - 2x the module default,
 *                      i.e. 240 mm/s stops in 0.6 s / 72 mm.  Measure them with
 *                      the console brake test ('w' straight, 'q' pivot) and put
 *                      the measured value x 0.7 here. */
#ifndef MAZE_GUARD_CLEARANCE_MM
#define MAZE_GUARD_CLEARANCE_MM  30.0f
#endif
#ifndef MAZE_GUARD_RANGE_ERR_MM
#define MAZE_GUARD_RANGE_ERR_MM  30.0f
#endif
#ifndef MAZE_GUARD_REACTION_MS
#define MAZE_GUARD_REACTION_MS   ((float)MAZE_GUARD_MAX_AGE_MS + 10.0f)
#endif
#ifndef MAZE_GUARD_BRAKE_MM_S2
#define MAZE_GUARD_BRAKE_MM_S2   400.0f   /* PLACEHOLDER until 'w' is measured */
#endif
#ifndef MAZE_GUARD_BRAKE_DEG_S2
#define MAZE_GUARD_BRAKE_DEG_S2  270.0f   /* PLACEHOLDER until 'q' is measured */
#endif
#ifndef MAZE_GUARD_SCAN_AGE_MS
#define MAZE_GUARD_SCAN_AGE_MS   MAZE_SCAN_MAX_AGE_MS
#endif
/* How long a run waits for the guard's first fresh verdict before it starts
 * moving.  One LiDAR revolution is ~100 ms; this is the "sensor is alive" test,
 * and if it expires the first leg is refused (no data = no permission). */
#define MAZE_GUARD_WARMUP_MS    1000U
/* The guard is evaluated by the LiDAR task once per DMA block (~22 ms).  At
 * 120 mm/s that is 2.6 mm of travel between two checks, i.e. well inside the
 * 200 ms reaction budget the module already debits. */

/* ========================================================================== */
/* 4. Types                                                                   */
/* ========================================================================== */
typedef enum
{
  MAZE_STATE_IDLE = 0,   /* no run has been started                        */
  MAZE_STATE_RUNNING,    /* a run owns the waypoint stream                 */
  MAZE_STATE_DONE,       /* goal cell centre reached and stopped           */
  MAZE_STATE_BLOCKED,    /* the guard refused motion; car is stopped       */
  MAZE_STATE_NO_PATH,    /* the map has no route to the goal               */
  MAZE_STATE_TIMEOUT,    /* a leg stopped making progress                  */
  MAZE_STATE_ERROR       /* refused configuration or lost location         */
} maze_state_t;

typedef enum
{
  MAZE_LEG_PATH = 0,     /* n > 0 waypoints were written                   */
  MAZE_LEG_FINISHED,     /* goal centre reached, car stopped               */
  MAZE_LEG_WAIT,         /* at the goal centre but still rolling: retry    */
  MAZE_LEG_NO_PATH,
  MAZE_LEG_NEED_LOCATION,
  MAZE_LEG_ERROR = -1
} maze_leg_result_t;

typedef struct
{
  uint32_t runs;            /* maze runs started                           */
  uint32_t runs_done;       /* runs that reached the goal                  */
  uint32_t legs;            /* planning steps that produced waypoints      */
  uint32_t run_legs;        /* of those, in the run that is (or was) current */
  uint32_t edges_known;     /* cell edges in the map right now             */
  uint32_t map_inherited_edges; /* how many the last run started with     */
  uint32_t no_path;         /* flood_nav reported NO_PATH                  */
  uint32_t blocked;         /* PID task refused a motion (guard veto)      */
  uint32_t timeouts;        /* stuck on a leg                              */
  uint32_t observations;    /* cell edges confirmed by the LiDAR           */
  uint32_t walls_seen;      /* of those, WALL                              */
  uint32_t guard_checks;    /* lidar_guard_evaluate() calls                */
  uint32_t guard_stops;     /* of those, anything but ALLOW                */
  uint32_t guard_us_max;    /* worst-case guard evaluation, measured       */
  uint32_t no_return_bins;  /* no-echo bins in the last evaluation         */
  int32_t  guard_result;    /* last lidar_guard_evaluate() value           */
  uint32_t guard_age_ms;    /* age of that verdict when last read          */
  uint8_t  state;           /* maze_state_t                                */
  uint8_t  map_carried;     /* the last run started on a carried-over map  */
  uint8_t  goal_col;
  uint8_t  goal_row;
} maze_stats_t;

/* ========================================================================== */
/* 5. Planner side - called from the PathGen task only                        */
/* ========================================================================== */
/* Clear all adapter state.  Call once from app_rtos_init(), before the
 * scheduler starts. */
void maze_init(void);

/* Start a run: validate the config, init flood_nav, wall off everything that
 * leaves the cross, and remember the goal.  Does NOT touch the waypoint queue.
 * Returns 0 on success, negative if flood_nav rejected the configuration.
 *
 * THE MAP SURVIVES A RUN - THAT IS WHAT MAKES Exit->Start POSSIBLE
 * ---------------------------------------------------------------
 * Brief section 5b asks for "Start->Exit, then use the map to return".  The
 * planner's goal is fixed by flood_nav_init(), so a second run to a different
 * cell needs a new init, and a new init wipes the planner's map.  This file
 * therefore keeps its own copy of every edge it has ever confirmed (2 bits per
 * cell edge, 1 KB) and REPLAYS it after the init.
 *
 * A run therefore inherits the map when, and only when, the map is still in the
 * same frame as the pose:
 *   - the previous run used the same cols/rows/cell_mm/start cell/heading, and
 *   - the pose has not been zeroed since (a zero moves the origin, so the whole
 *     map would have to be re-registered; maze_forget_map() is called from the
 *     'Z' / 'c' path instead - see app_rtos.c).
 * Anything else starts empty, exactly like before this existed.  Changing only
 * the goal keeps the map, which is the return leg.
 *
 * The traversed-edge record and the per-cell refusal counts belong to the same
 * map, so they are carried with it (they are the strongest evidence in it, and
 * dropping them on the way back would let one noisy scan re-wall the corridor
 * the car has just driven through). */
int maze_begin(const flood_nav_config_t *cfg);

/* Throw the map away: the pose origin has moved (a 'Z'), or the field was
 * reconfigured.  The next maze_begin() then starts from an empty map.
 *
 * THREAD: PathGen task only, like every other writer of the planner's map.  In
 * particular do NOT call it from the command sink, which runs in the BT RX task
 * and could be preempted mid-update by the planner. */
void maze_forget_map(void);

/* How many cell edges the map currently has an opinion about (0 until a run has
 * learned something).  For the console log and the 1 Hz line. */
uint32_t maze_map_edges(void);

/* The pose-frame window the OGM should cover for the field maze_begin() was
 * last given.  Padding outside the outer walls so the walls themselves are
 * inside the map.  A field too large for the OGM budget is clipped (the start
 * corner is kept) and *clipped is set; `clipped` may be NULL.
 *
 * Called from PathGen right after maze_begin(), before the guard is armed, so
 * the LiDAR task cannot be updating the grid while it is being reconfigured.
 * Returns 0, or -1 when no field has been configured. */
#define MAZE_OGM_MARGIN_MM  250
int maze_ogm_window(ogm_config_t *out, uint8_t *clipped);

/* Centre of the goal cell in the POSE frame (millimetres).  For the 5x5 with
 * start (1,5) and heading N that is (2800, 2800).  Used by the A* probe: the
 * planner works in the pose frame, not in maze cells.  Returns 0, or -1 when no
 * field is configured. */
int maze_goal_point(float *x_mm, float *y_mm);

/* ---- planner switch (decision D3, revised 2026-12-06) -------------------- *
 * 0 = flood_nav legs, 1 = A* legs, 2 = continuous (MAZE_PLANNER_*, section 7).
 * Default since 2026-12-06: 2, at the operator's request.  Every mode keeps a
 * fallback: A* legs fall back to flood_nav per leg when the OGM is not usable,
 * and the continuous run falls back to the flood_nav leg loop when the OGM is
 * not configured or A* has found no route for MAZE_CONT_NO_PATH_LIMIT plans.
 *
 * Toggled by console 'p' (cycles 2 -> 0 -> 1 -> 2).  It is a single byte
 * written from the console task and read by PathGen: the store is atomic, and
 * the worst case is one step planned with the previous choice. */
void maze_set_planner(uint8_t astar_on);
uint8_t maze_planner(void);

/* Leave RUNNING for `reason` (IDLE when the caller cancelled).  Does not touch
 * the waypoint queue or the motor - the caller owns those. */
void maze_stop(maze_state_t reason);

/* One planning step: pose -> map -> flood_nav_next -> waypoints.
 *
 * Writes at most `max_points` waypoints into `pts` (path_gen's own array, so
 * nothing is copied twice) and returns how many.  *kind says what happened,
 * including "nothing to drive" cases, so the caller never has to inspect a
 * flood_nav enum itself.
 *
 * MAZE_LEG_WAIT also covers "in the goal cell, at the goal centre, still
 * rolling": the car has arrived, it just has not finished braking.  Without
 * that case the coast-down read as "not finished yet, drive another
 * millimetre" - the 2026-11-28 log has 29 consecutive
 * "leg -> 2756,2793 (1 waypoints)" lines at the exit inside the space of one
 * second, with the axle creeping 16 mm, before the goal was declared.
 *
 * Thread: PathGen task only.  flood_nav is single-owner and not reentrant. */
int maze_plan_leg(const pose_t *pose, path_point_t *pts, uint16_t max_points,
                  maze_leg_result_t *kind);

/* Confirm the cell edges around the current cell from one LiDAR snapshot.
 * Only edges with at least MAZE_OBS_MIN_VOTES independent rays are submitted;
 * everything else is left UNKNOWN, because a guess in the map is a wrong turn
 * the guard cannot catch.  Returns the number of edges submitted.
 *
 * Only edges the field layout left UNKNOWN are eligible: the four corridor
 * edges.  Any edge that leaves the cross is already decided, and a long ray
 * over the open floor beyond the tape must not be able to "confirm" it open.
 *
 * The buffers are the ones lidar_get_scan_aged() fills: dist_mm[360] (0 when
 * the sensor reported no echo), age_ms[360], has_return[360]. */
uint16_t maze_observe_scan(const pose_t *pose, const uint16_t *dist_mm,
                           const uint32_t *age_ms, const uint8_t *has_return);

/* What the LAST maze_observe_scan() actually decided, for the console.
 *
 * Why this exists: on 2026-11-28 the car drove one perfect leg and then stopped
 * with "no route", because the same run's observations had walled four edges.
 * Nothing in the log said WHICH edges or why, so the next field session could
 * only guess.  Direction bit d is flood_nav's (0=N, 1=E, 2=S, 3=W); the masks
 * are the edges this scan wrote as WALL / OPEN, and `votes` is how many rays
 * were counted in total.  Returns 0 when nothing has been observed yet. */
uint8_t maze_observe_last(uint8_t *col, uint8_t *row,
                          uint8_t *wall_mask, uint8_t *open_mask);

/* Minimum agreeing rays before an edge is written into the map. */
#define MAZE_OBS_MIN_VOTES      3U
/* A return within this band of the edge plane counts as "the edge is a wall";
 * outside it, in front of the plane is a wall inside the cell and behind it is
 * proof the beam got through. */
#define MAZE_OBS_BAND_MM        120.0f
/* Lateral limit: a ray whose crossing point is further than this from the edge
 * midpoint is measuring a corner or a neighbouring edge, not this one. */
#define MAZE_OBS_HALF_WIDTH     0.40f   /* fraction of one cell width          */

/* ========================================================================== */
/* 6. Guard side - called from the LiDAR task, read from the PID task         */
/* ========================================================================== */
/* Conversion the guard needs and path.c does not expose: the controller emits
 * wheel RPM, the guard thinks in mm/s and deg/s.  Same wheel geometry as
 * path.c (BOARD_*), so there is one source of truth. */
void maze_motion_from_rpm(int16_t rpm_l, int16_t rpm_r,
                         float *v_mm_s, float *w_dps);

/* Arm/disarm the veto.  Disarmed (default) the guard is not evaluated at all,
 * so the G/S/P path behaves exactly as before this file existed.  Only a maze
 * run arms it. */
void maze_guard_arm(uint8_t on);
uint8_t maze_guard_armed(void);

/* Evaluate one snapshot and publish the verdict for the PID task.
 * Returns the lidar_guard_result_t value (0 = ALLOW).  The verdict carries a
 * timestamp: an OLD verdict is not permission, it is silence, and the PID task
 * treats silence as STOP. */
int32_t maze_guard_evaluate(const pose_t *pose, float req_v_mm_s,
                           float req_w_dps, const uint16_t *dist_mm,
                           const uint32_t *age_ms, const uint8_t *has_return,
                           uint32_t now_ms);

/* Latest verdict + its age.  Double-reads the timestamp so a verdict cannot be
 * paired with the wrong moment (the writer stores the value first). */
int32_t maze_guard_last(uint32_t now_ms, uint32_t *age_ms);

/* Bookkeeping from the two tasks that own the events. */
void maze_note_blocked(void);       /* PID task refused a motion          */
void maze_note_guard_us(uint32_t us); /* measured evaluation time          */

/* Refusals from the same cell that seal it (see maze_abandon_leg). */
#define MAZE_FAIL_LIMIT  3U

/* How many times one run may have a leg refused before giving up.  Each refusal
 * adds one wall to the map, so the number is bounded by the map, not by the
 * batteries; this cap only stops a pathological ping-pong. */
#define MAZE_MAX_ABANDONS  12U

/* Returns closer than this are the robot itself, not the world.
 *
 * MEASURED, not derived.  tools/scan_dump.cmd on the real chassis returns
 * 81-142 mm from the robot's own bracket, screws and ribbon cable, and a
 * rotation test (car turned 62.6 deg with its position unchanged, closest
 * return stayed in the same bin) proved those returns are body-fixed.  The
 * value is the measured maximum rounded up: 150 mm.
 *
 * The first attempt used 120 (= body radius 100 + clearance 20), on the theory
 * that anything inside the body radius must be the chassis.  That theory was
 * wrong for this build: the sensor is not at the geometric centre of the
 * chassis, so its own structure extends past the nominal 100 mm radius.  With
 * 120 the gate still vetoed, because a turn-in-place inflates the envelope
 * (padding grows with yaw) to ~200 mm and caught the 140 mm returns.
 *
 * Consequence, recorded on purpose: a GENUINE external obstacle closer than
 * 150 mm is invisible to the gate.  That is tolerable only because the gate
 * decides at ~150-200 mm and stops the car before anything is that close - and
 * it is a blind zone, so it belongs in the documentation rather than in
 * someone's memory.  Raising the LiDAR above the chassis remains the clean fix
 * and removes the blind zone entirely. */
#define MAZE_SELF_RANGE_MM  150.0f

/* A leg was abandoned because the collision guard refused the motion.  Records
 * that edge as a wall so the next plan routes around it, and counts refusals per
 * cell.  Returns 1 when this refusal sealed the cell (all four edges walled), so
 * the caller can say so on the console.
 *
 * CALLED FROM THE PATHGEN TASK ONLY: it feeds flood_nav, whose owner is that
 * task.  The PID task's maze_note_blocked() above deliberately only counts. */
uint8_t maze_abandon_leg(void);

/* The leg just completed: the edge the planner crossed is OPEN, with the
 * strongest evidence there is (the chassis fitted through it).  Recorded in
 * both directions and protected from being overwritten by a later scan.
 * CALLED FROM THE PATHGEN TASK ONLY. */
void maze_note_traversed(void);

void maze_get_stats(maze_stats_t *out);

/* ========================================================================== */
/* 7. Continuous mode: A* on the OGM + smoothed path + receding horizon        */
/* ========================================================================== */
/* 【中文】连续模式：每 MAZE_CONT_PERIOD_MS 一次，从当前位姿到终点格用 A* 在
 * OGM 上规划整条路 -> 视线简化 + 拐角圆弧 + 60 mm 重采样 -> 只把前方 16 个点
 * （约 0.96 m）发进 Q_Path。车不在格心停，边走边转。
 * 只有三种情况停：A* 无路、防撞门否决、到终点。
 *
 * HYSTERESIS - why the car does not flip between two equal routes
 * ----------------------------------------------------------------
 * A 4-neighbour grid has many equal-cost paths, and a fresh plan every 200 ms
 * would pick a different one whenever a single OGM cell changes.  The path the
 * car is on is therefore KEPT unless
 *   - it is blocked on the current grid (psm_cost == PSM_COST_BLOCKED), or
 *   - the car is more than MAZE_CONT_OFFPATH_MM away from it, or
 *   - the new plan is cheaper by MAZE_CONT_SWITCH_PCT percent AND by
 *     MAZE_CONT_SWITCH_MM (both, so neither a long nor a short path flips on
 *     noise).
 * Costs are A*-consistent (psm_cost: unknown samples weighted x3).
 *
 * PROGRESS - why the projection is windowed
 * -----------------------------------------
 * The car's position on the path is the nearest point within the next
 * MAZE_CONT_PROJ_WINDOW points after the last one.  A path that runs into a
 * dead end and back passes the same floor twice; an unwindowed nearest-point
 * search would jump the car onto its own return leg. */
#define MAZE_PLANNER_FLOOD      0U   /* flood_nav, one leg at a time (11-28)   */
#define MAZE_PLANNER_ASTAR      1U   /* A* legs, stop-and-go                    */
#define MAZE_PLANNER_CONT       2U   /* A* + smoothing + horizon (default)      */

#define MAZE_CONT_PERIOD_MS     200U   /* re-plan period, 待实测 (A* cost)      */
#define MAZE_CONT_HORIZON       Q_PATH_CAPACITY
#define MAZE_CONT_REFILL_AT     8U     /* re-send when Q_Path holds fewer       */
#define MAZE_CONT_PROJ_WINDOW   20U    /* 1.2 m of path ahead                   */
#define MAZE_CONT_OFFPATH_MM    200.0f
#define MAZE_CONT_SWITCH_PCT    15U
#define MAZE_CONT_SWITCH_MM     150U
#define MAZE_CONT_ASTAR_POINTS  64U    /* turn points per plan                  */
#define MAZE_CONT_NO_PATH_LIMIT 10U    /* consecutive NO_PATH (2 s) -> fall back */
#define MAZE_CONT_STUCK_MS      8000U  /* no 50 mm of progress -> refused       */
#define MAZE_CONT_REFUSE_WAIT_MS 300U  /* after a veto: let the OGM absorb it   */
/* Refusals (guard vetoes / stuck) after which a continuous run hands over to
 * the stop-and-go leg planner, which pivots at cell centres - the geometry
 * the guard has room for.  Host closed loop with the PLACEHOLDER guard model:
 * continuous mode stalls at the first tight turn (test_maze.c, measurement). */
#define MAZE_CONT_REFUSE_HANDOVER 4U

/* CONFIRMED WALLS ARE PERMANENT IN THE PLANNING GRID (2026-12-06, field log)
 * --------------------------------------------------------------------------
 * The OGM forgets: pose drift repaints a wall 50-100 mm away, a few free rays
 * decay its cells, and A* - which only sees the OGM - re-discovers the same
 * "short cut" through a wall the edge map has known for minutes.  Field run:
 * (1,3)-east and (2,4)-north were WALL in the edge map, yet the car kept
 * turning back towards them instead of exploring (1,2).
 *
 * So every edge that has ever been recorded WALL (maze_map_observe) is kept in
 * a sticky bitmap and painted into the A* grid after every
 * astar_grid_from_ogm(): the whole edge, both corners included (a capsule
 * around the segment).  Only driving through the edge (maze_note_traversed)
 * or a new map (maze_forget_map) removes it - an OGM-based "OPEN" vote does
 * not, because that vote is exactly the evidence that keeps flipping.
 *
 *   MAZE_WALL_CORE_MM     always blocked: > half a 100 mm planning cell, so the
 *                         painted line has no 4-neighbour gap
 *   MAZE_WALL_PAINT_MM    full inflation: OGM inflation (150 mm) + half an OGM
 *                         cell, i.e. what a real occupied wall cell produces
 *   MAZE_WALL_NEAR_CAR_MM inside this radius of the car only the core is
 *                         painted, so a drifted pose next to a wall can still
 *                         back away from it (A* releases only the start cell) */
#define MAZE_WALL_CORE_MM        60.0f
#define MAZE_WALL_PAINT_MM       175.0f
#define MAZE_WALL_NEAR_CAR_MM    150.0f

/* DEBOUNCE WHEN THE KEPT PATH IS BLOCKED
 * --------------------------------------
 * A blocked kept path used to be replaced on the very same plan, whatever the
 * replacement looked like.  When the replacement points the other way (a
 * U-turn), one noisy OGM frame is enough to make the car pivot 180 deg, and
 * the next frame - block gone - pivots it back; every pivot adds heading
 * error.  Two rules:
 *   - a fresh plan whose first MAZE_CONT_DIR_PROBE_MM leave the car more than
 *     ~120 deg (cos < MAZE_CONT_REVERSE_COS) from the kept path's direction
 *     replaces a BLOCKED kept path only after MAZE_CONT_FLIP_CONFIRM
 *     consecutive plans agree; until then the call returns MAZE_CONT_HOLD and
 *     the car waits;
 *   - after such a switch the point where the old path was blocked is tabu for
 *     MAZE_CONT_TABU_PLANS plans: a fresh plan that passes within
 *     MAZE_CONT_TABU_RADIUS_MM of it is charged MAZE_CONT_TABU_PENALTY_MM extra
 *     in the hysteresis, so the car does not turn straight back. */
#define MAZE_CONT_FLIP_CONFIRM    3U      /* 3 plans = 600 ms                  */
#define MAZE_CONT_REVERSE_COS     (-0.5f)
#define MAZE_CONT_DIR_PROBE_MM    150.0f
#define MAZE_CONT_TABU_PLANS      25U     /* 5 s at MAZE_CONT_PERIOD_MS        */
#define MAZE_CONT_TABU_RADIUS_MM  250.0f
#define MAZE_CONT_TABU_PENALTY_MM 5000U

typedef enum
{
  MAZE_CONT_DRIVE = 0,     /* pts[] holds the horizon to send               */
  MAZE_CONT_FINISHED,      /* body at the goal centre and stopped           */
  MAZE_CONT_WAIT,          /* at the goal centre, still braking             */
  MAZE_CONT_NO_PATH,       /* A* found nothing and no kept path is usable   */
  MAZE_CONT_FALLBACK,      /* no OGM / goal outside it: use the leg mode    */
  MAZE_CONT_HOLD,          /* kept path blocked, a reversal is being
                            * confirmed: stop and call again next period    */
  MAZE_CONT_ERROR = -1
} maze_cont_result_t;

typedef struct
{
  uint8_t        changed;       /* a new path was adopted this call        */
  uint8_t        ends_at_goal;  /* the path reaches the goal (not truncated)*/
  uint16_t       path_points;
  uint16_t       progress;      /* index of the car's projection           */
  uint32_t       remaining_mm;  /* path length from the projection         */
  uint32_t       cost_kept;     /* cost of the kept path (or BLOCKED)      */
  uint32_t       cost_new;      /* cost of the fresh plan (or BLOCKED)     */
  int32_t        astar;         /* astar_result_t of the fresh plan        */
  uint16_t       expanded;
  uint16_t       arcs;
  float          offpath_mm;
  uint16_t       walls_painted; /* sticky WALL edges painted into the grid */
  uint8_t        hold;          /* reversal confirmations so far (HOLD)     */
  uint8_t        tabu;          /* fresh plan charged the tabu penalty      */
} maze_cont_info_t;

typedef struct
{
  uint32_t plans;      /* maze_plan_continuous() calls that ran A*      */
  uint32_t switches;   /* new path adopted                              */
  uint32_t kept;       /* fresh plan rejected by the hysteresis         */
  uint32_t no_path;
  uint32_t refused;    /* guard vetoes / stuck in continuous mode       */
  uint32_t holds;      /* plans answered MAZE_CONT_HOLD                 */
  uint32_t tabu_kept;  /* switches prevented only by the tabu penalty   */
} maze_cont_stats_t;

/* Sticky WALL edges currently known (painted into every continuous plan). */
uint32_t maze_sticky_walls(void);

/* Planner mode, see MAZE_PLANNER_*.  maze_set_planner(1) keeps its old meaning
 * (A* legs); values above 2 are clamped to MAZE_PLANNER_CONT. */
uint8_t maze_planner_letter(void);   /* 'F' / 'A' / 'C' for the 1 Hz line */

/* One continuous step.  Writes up to `cap` Q_Path messages into pts and their
 * count into *n (only for MAZE_CONT_DRIVE).  PathGen task only. */
maze_cont_result_t maze_plan_continuous(const pose_t *pose, path_point_t *pts,
                                        uint16_t cap, uint16_t *n,
                                        maze_cont_info_t *info);

/* Drop the kept path: the next call adopts whatever A* returns (after a guard
 * veto, a stuck timeout, or at the start of a run). */
void maze_cont_reset(void);

/* The kept path, for the dashboard / tests.  Returns its point count. */
uint16_t maze_cont_path(const psm_point_t **pts);

void maze_cont_get_stats(maze_cont_stats_t *out);
void maze_cont_note_refused(void);

/* Speed governor (0.1..1): scales the cruise cap of every horizon.  The run
 * lowers it after a guard veto and raises it back while no veto follows, so a
 * guard envelope that is too wide for 240 mm/s slows the car instead of
 * stopping it over and over. */
void maze_cont_set_speed_scale(float scale);

#endif /* MAZE_H */
