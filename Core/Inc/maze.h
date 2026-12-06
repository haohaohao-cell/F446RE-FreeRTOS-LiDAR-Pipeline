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
#define MAZE_SCAN_MAX_AGE_MS     200U    /* one revolution at 10 Hz is 100 ms  */
#define MAZE_GUARD_MAX_AGE_MS    150U    /* verdict older than this = no trust */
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

/* ---- planner switch (decision D3) ---------------------------------------- *
 * Default 0: flood_nav.  1: A* on the live OGM.  The switch exists so the two
 * planners can be compared on the same field without rebuilding, and so the
 * proven 2/2 single trip keeps its default.  When A* is on but the OGM is not
 * configured (or the start/goal is outside it), maze_plan_leg falls back to
 * flood_nav for that leg rather than refusing to move.
 *
 * Toggled by console 'p'.  It is a single byte written from the console task
 * and read by PathGen: the store is atomic, and the worst case is one leg
 * planned with the previous choice. */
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

#endif /* MAZE_H */
