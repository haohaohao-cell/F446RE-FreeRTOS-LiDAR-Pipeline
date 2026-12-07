/* Host-side unit test for maze.c - the adapter between the two navigation
 * components and this chassis.
 *
 * WHAT IS CHECKED (pure logic, no hardware):
 *   - pose -> map -> cell, and the 45 mm body-centre/axle shift, through the
 *     waypoints that maze_plan_leg() emits;
 *   - the 3x3 cross field: legal route, goal detection, NO_PATH when the LiDAR
 *     confirms a wall on the only corridor;
 *   - the edge observer's voting (it must not overwrite the field layout, and
 *     must not guess an edge from too little evidence);
 *   - the LiDAR guard mapping: ALLOW / OBSTACLE / STALE / argument errors;
 *   - wheel RPM -> mm/s, deg/s (what the guard is fed).
 *
 * WHAT IS NOT CHECKED: any real pose, any real scan, and whether the numbers
 * mean anything until the chassis is calibrated.  Those are hardware items.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "maze.h"

static int failures;
static int checks;

static void check(int cond, const char *what)
{
  checks++;
  if (!cond)
  {
    printf("FAIL  %s\n", what);
    failures++;
  }
}

/* ------------------------------------------------------------------------- */
/* helpers                                                                    */
/* ------------------------------------------------------------------------- */
static pose_t make_pose(float x, float y, float heading_deg, float v, float w)
{
  pose_t p;

  memset(&p, 0, sizeof(p));
  p.x_mm = x;
  p.y_mm = y;
  p.heading_deg = heading_deg;
  p.v_mm_s = v;
  p.w_dps = w;
  p.valid = 1U;
  return p;
}

static void default_cfg(flood_nav_config_t *cfg, uint16_t goal_col,
                        uint16_t goal_row)
{
  memset(cfg, 0, sizeof(*cfg));
  cfg->cols = (uint16_t)MAZE_DEFAULT_COLS;
  cfg->rows = (uint16_t)MAZE_DEFAULT_ROWS;
  cfg->cell_mm = (uint16_t)MAZE_CELL_MM;
  cfg->lookahead_mm = (uint16_t)MAZE_LOOKAHEAD_MM;
  cfg->start.col = (uint16_t)MAZE_START_COL;
  cfg->start.row = (uint16_t)MAZE_START_ROW;
  cfg->goal.col = goal_col;
  cfg->goal.row = goal_row;
  cfg->initial_heading = (flood_nav_direction_t)MAZE_INITIAL_HEADING;
}

static uint16_t scan_dist[LIDAR_GUARD_BINS];
static uint32_t scan_age[LIDAR_GUARD_BINS];
static uint8_t  scan_ret[LIDAR_GUARD_BINS];

static void fill_scan(uint16_t range_mm, uint8_t has_return, uint32_t age_ms)
{
  uint16_t i;

  for (i = 0U; i < LIDAR_GUARD_BINS; i++)
  {
    scan_dist[i] = range_mm;
    scan_ret[i] = has_return;
    scan_age[i] = age_ms;
  }
}

static const char *kind_name(maze_leg_result_t kind)
{
  switch (kind)
  {
    case MAZE_LEG_PATH:          return "PATH";
    case MAZE_LEG_FINISHED:      return "FINISHED";
    case MAZE_LEG_WAIT:          return "WAIT";
    case MAZE_LEG_NO_PATH:       return "NO_PATH";
    case MAZE_LEG_NEED_LOCATION: return "NEED_LOCATION";
    default:                     return "ERROR";
  }
}

/* ------------------------------------------------------------------------- */
/* 1. north arm: two legs, then the goal centre                             */
/* ------------------------------------------------------------------------- */
static void test_north_run(void)
{
  flood_nav_config_t cfg;
  path_point_t pts[Q_PATH_CAPACITY];
  maze_leg_result_t kind = MAZE_LEG_ERROR;
  pose_t pose;
  int n;

  default_cfg(&cfg, 2U, 1U);
  check(maze_begin(&cfg) == 0, "3x3 cross config accepted");

  pose = make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f);
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  printf("leg 1: n=%d kind=%s last=(%d,%d)\n", n, kind_name(kind),
         (n > 0) ? (int)pts[n - 1].x_mm : 0, (n > 0) ? (int)pts[n - 1].y_mm : 0);
  check(kind == MAZE_LEG_PATH, "leg 1 is a path");
  check(n == 7, "700 mm at 100 mm steps is 7 points");
  check((pts[n - 1].x_mm == 0) && (pts[n - 1].y_mm == 655),
        "leg 1 ends 45 mm short of the crossing centre (body centre, not axle)");
  check((pts[n - 1].flags & PATH_FLAG_FINAL) != 0, "leg 1 last point is final");

  pose = make_pose(0.0f, 655.0f, 90.0f, 0.0f, 0.0f);
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  printf("leg 2: n=%d kind=%s last=(%d,%d)\n", n, kind_name(kind),
         (n > 0) ? (int)pts[n - 1].x_mm : 0, (n > 0) ? (int)pts[n - 1].y_mm : 0);
  check(kind == MAZE_LEG_PATH, "leg 2 is a path");
  check(n == 7, "leg 2 is another 700 mm, 7 points");
  check((pts[n - 1].x_mm == 0) && (pts[n - 1].y_mm == 1355),
        "leg 2 ends 45 mm short of the north goal centre");

  /* Body centre at (0,1400) = the goal cell centre, standing still. */
  pose = make_pose(0.0f, 1355.0f, 90.0f, 0.0f, 0.0f);
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check(kind == MAZE_LEG_FINISHED, "goal centre + stopped -> FINISHED");
  check(n == 0, "FINISHED emits no waypoints");

  /* Same place, still rolling: the planner must wait, not declare victory. */
  pose = make_pose(0.0f, 1355.0f, 90.0f, 60.0f, 0.0f);
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check(kind == MAZE_LEG_WAIT, "goal centre but still moving -> WAIT");
  check(n == 0, "WAIT emits no waypoints");
}

/* ------------------------------------------------------------------------- */
/* 2. west arm: the 45 mm shift follows the new direction of travel         */
/* ------------------------------------------------------------------------- */
static void test_west_run(void)
{
  flood_nav_config_t cfg;
  path_point_t pts[Q_PATH_CAPACITY];
  maze_leg_result_t kind = MAZE_LEG_ERROR;
  pose_t pose;
  int n;

  default_cfg(&cfg, 1U, 2U);
  check(maze_begin(&cfg) == 0, "west goal accepted");

  pose = make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f);
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check((kind == MAZE_LEG_PATH) && (n == 7), "west run: first leg is still the +y leg");

  pose = make_pose(0.0f, 655.0f, 90.0f, 0.0f, 0.0f);
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  printf("west leg 2: n=%d kind=%s last=(%d,%d)\n", n, kind_name(kind),
         (n > 0) ? (int)pts[n - 1].x_mm : 0, (n > 0) ? (int)pts[n - 1].y_mm : 0);
  check(kind == MAZE_LEG_PATH, "west run: second leg is a path");
  check(n == 7, "656 mm to the shifted west centre is 7 points");
  check((pts[n - 1].x_mm >= -658) && (pts[n - 1].x_mm <= -652),
        "x target is the cell centre shifted back 45 mm");
  check((pts[n - 1].y_mm >= 694) && (pts[n - 1].y_mm <= 700),
        "y target stays on the corridor line");
}

/* ------------------------------------------------------------------------- */
/* 3. a target seen from mid-cell, not from a centre                        */
/* ------------------------------------------------------------------------- */
static void test_mid_cell(void)
{
  flood_nav_config_t cfg;
  path_point_t pts[Q_PATH_CAPACITY];
  maze_leg_result_t kind = MAZE_LEG_ERROR;
  pose_t pose;
  int n;

  default_cfg(&cfg, 1U, 2U);
  check(maze_begin(&cfg) == 0, "mid-cell config accepted");

  /* 300 mm east of the crossing centre, i.e. still inside cell (2,2). */
  pose = make_pose(-300.0f, 700.0f, 90.0f, 0.0f, 0.0f);
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  printf("mid-cell: n=%d kind=%s last=(%d,%d)\n", n, kind_name(kind),
         (n > 0) ? (int)pts[n - 1].x_mm : 0, (n > 0) ? (int)pts[n - 1].y_mm : 0);
  check(kind == MAZE_LEG_PATH, "mid-cell planning works");
  check(n == 4, "355 mm to the shifted west centre is 4 points");
  check((pts[n - 1].x_mm == -655) && (pts[n - 1].y_mm == 700),
        "mid-cell target is the shifted west cell centre");
}

/* ------------------------------------------------------------------------- */
/* 4. the observer must not invent edges, and must not overwrite the field  */
/* ------------------------------------------------------------------------- */
static void test_observe(void)
{
  flood_nav_config_t cfg;
  path_point_t pts[Q_PATH_CAPACITY];
  maze_leg_result_t kind = MAZE_LEG_ERROR;
  pose_t pose;
  uint16_t submitted;
  int n;

  /* (a) open floor: only the one corridor edge of the start cell is
   *     observable, because the other three leave the field. */
  default_cfg(&cfg, 2U, 1U);
  check(maze_begin(&cfg) == 0, "observe: config accepted");
  pose = make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f);
  fill_scan(5000U, 1U, 0U);
  submitted = maze_observe_scan(&pose, scan_dist, scan_age, scan_ret);
  printf("observe (open): submitted=%u\n", (unsigned)submitted);
  check(submitted == 1U, "only the corridor edge is observable from the start cell");
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check((kind == MAZE_LEG_PATH) && (n == 7), "an OPEN corridor edge keeps the route");

  /* (b) something 400 mm ahead closes that edge: the north arm is gone. */
  default_cfg(&cfg, 2U, 1U);
  check(maze_begin(&cfg) == 0, "observe: config accepted again");
  fill_scan(400U, 1U, 0U);
  submitted = maze_observe_scan(&pose, scan_dist, scan_age, scan_ret);
  printf("observe (wall ahead): submitted=%u\n", (unsigned)submitted);
  check(submitted == 1U, "a wall ahead closes exactly the corridor edge");
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check(kind == MAZE_LEG_NO_PATH, "a confirmed wall on the only corridor is NO_PATH");

  /* (c) stale scan: no observation at all. */
  default_cfg(&cfg, 2U, 1U);
  check(maze_begin(&cfg) == 0, "observe: config accepted a third time");
  fill_scan(400U, 1U, 5000U);
  submitted = maze_observe_scan(&pose, scan_dist, scan_age, scan_ret);
  check(submitted == 0U, "a stale scan confirms nothing");

  /* (d) too little evidence: three rays are the minimum, keep it that way. */
  default_cfg(&cfg, 2U, 1U);
  check(maze_begin(&cfg) == 0, "observe: config accepted a fourth time");
  fill_scan(5000U, 0U, 0U);   /* no returns at all: open, but far */
  submitted = maze_observe_scan(&pose, scan_dist, scan_age, scan_ret);
  check(submitted == 1U, "no-return bins beyond the cell still confirm OPEN");
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check((kind == MAZE_LEG_PATH) && (n == 7), "route still exists after an OPEN vote");

  /* (e) the robot's own chassis must vote NOTHING.  2026-11-28: a 94 mm
   * self-return in front of the start cell's only exit was voted WALL, which
   * walled the exit off and made maze_run() report "no route" before the car
   * had moved a millimetre. */
  default_cfg(&cfg, 2U, 1U);
  check(maze_begin(&cfg) == 0, "observe: config accepted fifth time");
  fill_scan(95U, 1U, 0U);
  submitted = maze_observe_scan(&pose, scan_dist, scan_age, scan_ret);
  printf("observe (self returns only): submitted=%u\n", (unsigned)submitted);
  check(submitted == 0U, "returns inside the body shell vote nothing");
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check((kind == MAZE_LEG_PATH) && (n == 7),
        "the corridor edge survives a scan that only sees the robot itself");
}

/* ------------------------------------------------------------------------- */
/* 4b. the field the project actually runs in: 5x5, 700 mm, real walls      */
/* ------------------------------------------------------------------------- */
/* The shipped 3x3 cross is a teaching field whose walls are pre-seeded from
 * MAZE_CROSS_COL/ROW.  A 5x5 is a DIFFERENT field: nothing is pre-seeded, and
 * every edge has to come from the LiDAR.  These checks exist because the
 * observer used to gate on "is this cell on the cross?", which is a property of
 * the 3x3 layout only - so a 5x5 could not learn its map at all. */
static void five_by_five_cfg(flood_nav_config_t *cfg)
{
  memset(cfg, 0, sizeof(*cfg));
  cfg->cols = 5U;
  cfg->rows = 5U;
  cfg->cell_mm = (uint16_t)MAZE_CELL_MM;
  cfg->lookahead_mm = (uint16_t)MAZE_LOOKAHEAD_MM;
  cfg->start.col = 1U;
  cfg->start.row = 5U;
  cfg->goal.col = 5U;
  cfg->goal.row = 1U;
  cfg->initial_heading = FLOOD_NAV_NORTH;
}

static void test_observe_5x5(void)
{
  flood_nav_config_t cfg;
  pose_t pose;
  uint16_t submitted;

  /* Cell (4,4) is neither on column 2 nor on row 2, i.e. outside the old
   * "cross".  With start (1,5) and heading N, map (east,north) == pose (x,y):
   *   east = (4-1)*700 = 2100, north = (5-4)*700 = 700. */
  five_by_five_cfg(&cfg);
  check(maze_begin(&cfg) == 0, "5x5 config accepted");

  pose = make_pose(2100.0f, 700.0f, 90.0f, 0.0f, 0.0f);

  /* A wall right in front of a cell that is nowhere near the old cross. */
  fill_scan(350U, 1U, 0U);
  submitted = maze_observe_scan(&pose, scan_dist, scan_age, scan_ret);
  printf("5x5 observe (wall in a corner cell): submitted=%u\n", (unsigned)submitted);
  check(submitted > 0U, "5x5: an edge outside the old cross is observable at all");

  /* Open floor must be learnable in the same place: without it the planner can
   * never grow a route beyond the pre-seeded 3x3 shape. */
  five_by_five_cfg(&cfg);
  check(maze_begin(&cfg) == 0, "5x5 config accepted again");
  fill_scan(5000U, 1U, 0U);
  submitted = maze_observe_scan(&pose, scan_dist, scan_age, scan_ret);
  printf("5x5 observe (open, same cell): submitted=%u\n", (unsigned)submitted);
  check(submitted > 0U, "5x5: a free edge is observable outside the old cross");
}

/* ------------------------------------------------------------------------- */
/* 4c. a refused leg becomes a wall (what turns "one wall ends the run" into  */
/*     exploration), and a cell that keeps being refused gets sealed.        */
/* ------------------------------------------------------------------------- */
static int first_step_dir(const pose_t *pose, const path_point_t *p0)
{
  float dx = (float)p0->x_mm - pose->x_mm;
  float dy = (float)p0->y_mm - pose->y_mm;

  if (fabsf(dy) >= fabsf(dx))
  {
    return (dy > 0.0f) ? 0 : 2;   /* N : S */
  }
  return (dx > 0.0f) ? 1 : 3;     /* E : W */
}

static void test_abandon(void)
{
  flood_nav_config_t cfg;
  path_point_t pts[Q_PATH_CAPACITY];
  maze_leg_result_t kind = MAZE_LEG_ERROR;
  pose_t pose;
  uint8_t sealed = 0U;
  int n;
  int d1;
  int d2;
  unsigned i;

  five_by_five_cfg(&cfg);
  check(maze_begin(&cfg) == 0, "abandon: 5x5 accepted");
  /* Cell (3,3), not a corner: a corner has only two usable edges, so it runs
   * out of route before MAZE_FAIL_LIMIT refusals can be reached. */
  pose = make_pose(1400.0f, 1400.0f, 90.0f, 0.0f, 0.0f);

  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check((n > 0) && (kind == MAZE_LEG_PATH), "abandon: a leg is planned");
  d1 = first_step_dir(&pose, &pts[0]);
  printf("abandon: first leg heads %c\n", "NESW"[d1]);

  sealed = maze_abandon_leg();
  check(sealed == 0U, "abandon: one refusal does not seal the cell");

  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check((n > 0) && (kind == MAZE_LEG_PATH), "abandon: a route still exists");
  d2 = first_step_dir(&pose, &pts[0]);
  printf("abandon: after one refusal it heads %c\n", "NESW"[d2]);
  check(d2 != d1, "abandon: the refused direction is not proposed again");

  /* Two more refusals reach MAZE_FAIL_LIMIT and seal the cell. */
  for (i = 0U; i < 2U; i++)
  {
    n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
    if (n > 0)
    {
      sealed = maze_abandon_leg();
    }
  }
  check(sealed == 1U, "abandon: MAZE_FAIL_LIMIT refusals seal the cell");

  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check(kind == MAZE_LEG_NO_PATH, "abandon: a sealed start cell has no route");
}

/* ------------------------------------------------------------------------- */
/* 5. wheel RPM -> the units the guard speaks                               */
/* ------------------------------------------------------------------------- */
static void test_motion(void)
{
  const float circ = (float)(3.14159265 * 65.0);
  float v = 0.0f;
  float w = 0.0f;

  maze_motion_from_rpm(35, 35, &v, &w);
  check(fabsf(v - (35.0f * circ / 60.0f)) < 0.01f, "equal RPM -> v = rpm*circ/60");
  check(fabsf(w) < 0.01f, "equal RPM -> no yaw");

  maze_motion_from_rpm(-35, -35, &v, &w);
  check(v < -100.0f, "reverse RPM -> negative speed");

  maze_motion_from_rpm(20, 40, &v, &w);
  check(fabsf(v - (30.0f * circ / 60.0f)) < 0.01f, "mean RPM -> speed");
  check(fabsf(w - 30.0f) < 0.05f, "differential RPM -> 30 deg/s at 130 mm track");

  maze_motion_from_rpm(40, 20, &v, &w);
  check(w < -29.9f, "the other differential direction gives the other sign");
}

/* ------------------------------------------------------------------------- */
/* 6. the guard mapping                                                     */
/* ------------------------------------------------------------------------- */
static void test_guard(void)
{
  pose_t pose = make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f);
  int32_t r;
  uint32_t age = 0U;

  maze_init();
  check(maze_guard_armed() == 0U, "the guard is disarmed until a maze run arms it");

  fill_scan(5000U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1000U);
  check(r == (int32_t)LIDAR_GUARD_ALLOW, "5 m of clear space -> ALLOW");

  fill_scan(200U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1001U);
  check(r == (int32_t)LIDAR_GUARD_STOP_OBSTACLE, "wall 200 mm ahead -> STOP_OBSTACLE");

  fill_scan(0U, 0U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1002U);
  check(r == (int32_t)LIDAR_GUARD_ALLOW, "no echoes -> ALLOW (bounded free-range assumption)");

  fill_scan(5000U, 1U, 500U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1003U);
  check(r == (int32_t)LIDAR_GUARD_STOP_STALE, "old scan -> STOP_STALE");

  fill_scan(5000U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 5000.0f, 0.0f, scan_dist, scan_age, scan_ret, 1004U);
  check(r == (int32_t)LIDAR_GUARD_ERR_ARGUMENT, "a request above the speed limit is rejected");

  /* ---- self-occlusion pre-filter (2026-11-28) ---------------------------
   * The sensor sees the robot's own bracket at 81-94 mm.  Those returns are
   * inside MAZE_BODY_RADIUS_MM, so feeding them as obstacles vetoed every
   * motion in every direction and the car could not drive at all. */
  fill_scan(90U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1005U);
  check(r == (int32_t)LIDAR_GUARD_ALLOW,
        "own chassis at 90 mm -> ALLOW (inside the body shell, not an obstacle)");

  fill_scan(119U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1006U);
  check(r == (int32_t)LIDAR_GUARD_ALLOW, "119 mm is still inside the self shell");

  fill_scan(200U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1007U);
  check(r == (int32_t)LIDAR_GUARD_STOP_OBSTACLE,
        "a real 200 mm obstacle still stops the car (the filter is not a bypass)");

  /* The next block below deliberately reuses the scan left in the buffers, so
   * restore the clear one this test arrived with. */
  fill_scan(5000U, 1U, 0U);

  /* The last call published nothing usable; publish an ALLOW and read it. */
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 2000U);
  check(r == (int32_t)LIDAR_GUARD_ALLOW, "clear scan -> ALLOW again");
  r = maze_guard_last(2050U, &age);
  check(r == (int32_t)LIDAR_GUARD_ALLOW, "the published verdict is readable");
  check(age == 50U, "verdict age is 50 ms");

  r = maze_guard_last(9000U, &age);
  check(age == 7000U, "verdict age keeps growing (the PID task checks it)");
}

/* ------------------------------------------------------------------------- */
/* 7. configuration rejection and run lifecycle                             */
/* ------------------------------------------------------------------------- */
static void test_config(void)
{
  flood_nav_config_t cfg;
  maze_stats_t st;

  default_cfg(&cfg, 2U, 1U);
  cfg.cols = 0U;
  check(maze_begin(&cfg) == -1, "0 columns is rejected");
  check(maze_plan_leg(&(pose_t){0}, NULL, 0U, NULL) == -1, "null arguments are rejected");

  default_cfg(&cfg, 9U, 9U);
  check(maze_begin(&cfg) == -1, "a goal outside the grid is rejected");

  default_cfg(&cfg, 2U, 1U);
  check(maze_begin(&cfg) == 0, "the default field is still accepted after a rejection");

  maze_stop(MAZE_STATE_DONE);
  maze_get_stats(&st);
  check(st.state == (uint8_t)MAZE_STATE_DONE, "state is DONE after maze_stop(DONE)");
  check(st.runs_done >= 1U, "a finished run is counted");

  maze_init();
  maze_get_stats(&st);
  check(st.state == (uint8_t)MAZE_STATE_IDLE, "maze_init() clears the state");
  check(st.runs == 0U, "maze_init() clears the counters");
}

/* ------------------------------------------------------------------------- */
/* 8. the map across runs: Exit->Start without re-exploring (brief 5b)       */
/* ------------------------------------------------------------------------- */
/* WHY A SIMULATION, AND WHAT IT DOES NOT PROVE
 * --------------------------------------------
 * The field needs both legs end to end, but a host test cannot move the car.
 * What it CAN do is close the same loop the firmware closes (maze_run in
 * app_rtos.c):
 *
 *     plan_leg -> collision guard says yes/no -> LEG_DONE or a refused leg
 *
 * The guard is replaced by a world map the test owns: a leg is refused when the
 * edge the planner picked is a wall there, and completed (with
 * maze_note_traversed()) when it is not.  No scan is synthesised, so this says
 * nothing about the observer - it tests the PLANNER + ADAPTER, which is where
 * the return leg lives.  The observer has its own tests above.
 *
 * The claim being tested is the one that matters for the benchmark: a second
 * run over the same field inherits the first run's map, so it does not have to
 * drive into walls to learn where they are. */
#define WORLD_CELLS 5U

typedef struct
{
  uint8_t wall[WORLD_CELLS + 2U][WORLD_CELLS + 2U][4];
} world_t;

static void world_clear(world_t *w)
{
  memset(w, 0, sizeof(*w));
}

static void world_add_wall(world_t *w, uint8_t col, uint8_t row, unsigned int d)
{
  static const int8_t de[4] = { 0, 1, 0, -1 };
  static const int8_t dn[4] = { 1, 0, -1, 0 };
  int nc = (int)col + (int)de[d & 3U];
  int nr = (int)row + (int)dn[d & 3U];

  w->wall[row][col][d & 3U] = 1U;
  if ((nc >= 1) && (nc <= (int)WORLD_CELLS) &&
      (nr >= 1) && (nr <= (int)WORLD_CELLS))
  {
    w->wall[nr][nc][(d + 2U) & 3U] = 1U;
  }
}

static uint8_t world_has_wall(const world_t *w, uint8_t col, uint8_t row,
                              unsigned int d)
{
  return w->wall[row][col][d & 3U];
}

/* For this world's geometry (700 mm cells, start (1,5), heading north at
 * power-up) the pose frame IS the map frame, which is why these two helpers can
 * be this short. */
static void cell_from_pose(float x, float y, uint8_t *col, uint8_t *row)
{
  *col = (uint8_t)(1 + lroundf(x / 700.0f));
  *row = (uint8_t)(5 - lroundf(y / 700.0f));
}

static float heading_for_dir(unsigned int d)
{
  static const float hd[4] = { 90.0f, 0.0f, -90.0f, 180.0f };

  return hd[d & 3U];
}

static unsigned int dir_from_delta(float dx, float dy)
{
  if (fabsf(dy) >= fabsf(dx))
  {
    return (dy > 0.0f) ? 0U : 2U;
  }
  return (dx > 0.0f) ? 1U : 3U;
}

typedef struct
{
  uint32_t legs;      /* legs driven                                  */
  uint32_t refused;   /* legs the "guard" refused (walls it hit)      */
  pose_t   end;
  uint8_t  finished;
  uint8_t  no_path;
} trip_t;

/* One trip = the maze_run loop, with the guard replaced by the world. */
static trip_t drive_trip(const world_t *w, pose_t start, uint32_t max_steps)
{
  path_point_t      pts[Q_PATH_CAPACITY];
  maze_leg_result_t kind;
  trip_t            t;

  memset(&t, 0, sizeof(t));
  t.end = start;

  while ((t.legs + t.refused) < max_steps)
  {
    uint8_t col = 0U;
    uint8_t row = 0U;
    unsigned int d;
    int n;

    kind = MAZE_LEG_ERROR;
    n = maze_plan_leg(&t.end, pts, Q_PATH_CAPACITY, &kind);
    if (n < 0) { t.no_path = 1U; break; }
    if (kind == MAZE_LEG_FINISHED) { t.finished = 1U; break; }
    if (kind == MAZE_LEG_NO_PATH) { t.no_path = 1U; break; }
    if (kind == MAZE_LEG_NEED_LOCATION) { break; }
    if (kind == MAZE_LEG_WAIT)
    {
      /* The model car is always stopped, so this must not happen; if it does,
       * do not spin here (the firmware bounds it with MAZE_LEG_TIMEOUT_MS). */
      t.end.v_mm_s = 0.0f;
      t.end.w_dps = 0.0f;
      t.refused++;
      continue;
    }
    if ((kind != MAZE_LEG_PATH) || (n <= 0))
    {
      break;
    }

    cell_from_pose(t.end.x_mm, t.end.y_mm, &col, &row);
    d = dir_from_delta((float)pts[n - 1].x_mm - t.end.x_mm,
                       (float)pts[n - 1].y_mm - t.end.y_mm);

    if (world_has_wall(w, col, row, d) != 0U)
    {
      /* The guard saw the wall and refused; the adapter turns one refusal into
       * one wall and the planner tries again. */
      (void)maze_abandon_leg();
      t.refused++;
    }
    else
    {
      t.end = make_pose((float)pts[n - 1].x_mm, (float)pts[n - 1].y_mm,
                        heading_for_dir(d), 0.0f, 0.0f);
      maze_note_traversed();
      t.legs++;
    }
  }
  return t;
}

/* The walls of the test maze: one that the direct route hits first (so run 1
 * has to learn it the hard way) and one in the east corridor. */
static void return_leg_world(world_t *w)
{
  world_clear(w);
  world_add_wall(w, 1U, 5U, (unsigned int)FLOOD_NAV_NORTH);
  world_add_wall(w, 3U, 5U, (unsigned int)FLOOD_NAV_EAST);
}

static void test_return_leg(void)
{
  flood_nav_config_t cfg;
  maze_stats_t       st;
  world_t            world;
  trip_t             out;
  trip_t             back;
  float              dx;
  float              dy;

  maze_forget_map();
  return_leg_world(&world);
  five_by_five_cfg(&cfg);
  check(maze_begin(&cfg) == 0, "return: 5x5 field accepted");

  /* ---- leg 1: Start (1,5) -> Exit (5,1), exploring ---------------------- */
  out = drive_trip(&world, make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f), 200U);
  printf("return: leg 1 -> %u legs, %u refused, finished=%u\n",
         (unsigned)out.legs, (unsigned)out.refused, (unsigned)out.finished);
  check(out.finished == 1U, "return: leg 1 reaches the exit");
  check(out.refused > 0U, "return: leg 1 has to hit a wall to learn it");
  check((out.end.x_mm > 2700.0f) && (out.end.y_mm > 2700.0f),
        "return: leg 1 ends at the exit cell");

  maze_stop(MAZE_STATE_DONE);
  maze_get_stats(&st);
  check(st.map_inherited_edges == 0U, "return: leg 1 started on an empty map");

  /* ---- leg 2: Exit (5,1) -> Start (1,5), on the map leg 1 built -------- */
  cfg.goal.col = 1U;
  cfg.goal.row = 5U;
  check(maze_begin(&cfg) == 0, "return: the second run is accepted");
  maze_get_stats(&st);
  printf("return: leg 2 inherits %u edges (carried=%u)\n",
         (unsigned)st.map_inherited_edges, (unsigned)st.map_carried);
  check(st.map_carried == 1U, "return: leg 2 carries the map over");
  check(st.map_inherited_edges > 0U, "return: leg 2 inherits the known edges");

  back = drive_trip(&world, out.end, 200U);
  printf("return: leg 2 -> %u legs, %u refused, finished=%u, end=(%d,%d)\n",
         (unsigned)back.legs, (unsigned)back.refused, (unsigned)back.finished,
         (int)back.end.x_mm, (int)back.end.y_mm);
  check(back.finished == 1U, "return: leg 2 reaches the start cell");
  check(back.refused == 0U, "return: leg 2 never drives into a known wall");
  /* The leg count alone is the route length on both legs (8 cells across a
   * 5x5), so the honest claim is about the PLANNING STEPS: leg 1 pays for the
   * walls it has to hit, leg 2 pays for the route only.  On the real field the
   * same mechanism shows up as 41 legs out and ~8-16 back, because there a leg
   * also ends at every cell centre where the observer re-plans. */
  check((back.legs + back.refused) < (out.legs + out.refused),
        "return: the return trip needs fewer planning steps than the outward one");
  check(back.legs <= out.legs, "return: leg 2 drives no more cells than leg 1");

  /* Within 100 mm of the start cell centre (X = 0, Y = 0): the acceptance
   * criterion the handover asks for on the real field. */
  dx = back.end.x_mm;
  dy = back.end.y_mm;
  printf("return: end of leg 2 is %.0f mm from the start cell centre\n",
         sqrt((double)((dx * dx) + (dy * dy))));
  check(sqrt((double)((dx * dx) + (dy * dy))) <= 100.0,
        "return: leg 2 stops within 100 mm of the start cell centre");

  /* ---- control: forget the map and the same trip explores again -------- */
  maze_forget_map();
  check(maze_begin(&cfg) == 0, "return: control run accepted");
  maze_get_stats(&st);
  check((st.map_carried == 0U) && (st.map_inherited_edges == 0U),
        "return: after maze_forget_map() nothing is carried over");
  back = drive_trip(&world, out.end, 200U);
  check(back.refused > 0U,
        "return: without the map the same return leg has to re-learn walls");
}

/* Which begins keep the map.  Same field + a moved goal is the return leg; a
 * moved origin (start cell / heading / cell size / grid) is not. */
static void test_map_policy(void)
{
  flood_nav_config_t cfg;
  maze_stats_t       st;
  pose_t             pose = make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f);

  maze_forget_map();
  five_by_five_cfg(&cfg);
  check(maze_begin(&cfg) == 0, "policy: 5x5 accepted");

  /* Learn one edge: a wall 350 mm straight ahead of the start cell. */
  fill_scan(5000U, 1U, 0U);
  {
    uint16_t b;

    for (b = 0U; b < 10U; b++)
    {
      scan_dist[b] = 350U;
    }
  }
  (void)maze_observe_scan(&pose, scan_dist, scan_age, scan_ret);
  check(maze_map_edges() > 0U, "policy: an observation is recorded in the map");
  check(maze_map_edges() <= 4U, "policy: only the four edges of one cell can change");

  cfg.goal.col = 1U;
  cfg.goal.row = 5U;
  check(maze_begin(&cfg) == 0, "policy: different goal accepted");
  maze_get_stats(&st);
  check((st.map_carried == 1U) && (st.map_inherited_edges > 0U),
        "policy: only the goal changed, so the map is carried");

  cfg.cols = 6U;
  check(maze_begin(&cfg) == 0, "policy: a wider grid is accepted");
  maze_get_stats(&st);
  check((st.map_carried == 0U) && (st.map_inherited_edges == 0U),
        "policy: a different grid drops the map");
  cfg.cols = 5U;

  cfg.cell_mm = 600U;
  check(maze_begin(&cfg) == 0, "policy: a smaller cell is accepted");
  maze_get_stats(&st);
  check(st.map_carried == 0U, "policy: a different cell size drops the map");
  cfg.cell_mm = (uint16_t)MAZE_CELL_MM;

  cfg.start.col = 2U;
  check(maze_begin(&cfg) == 0, "policy: a moved start cell is accepted");
  maze_get_stats(&st);
  check(st.map_carried == 0U, "policy: a moved pose origin drops the map");
  cfg.start.col = 1U;

  cfg.initial_heading = FLOOD_NAV_EAST;
  check(maze_begin(&cfg) == 0, "policy: a different heading is accepted");
  maze_get_stats(&st);
  check(st.map_carried == 0U, "policy: a different heading drops the map");
  cfg.initial_heading = FLOOD_NAV_NORTH;

  /* Back to the known field: the map was dropped by the runs above, so this is
   * a fresh one - which is the safe direction. */
  check(maze_begin(&cfg) == 0, "policy: the original field is accepted again");
  maze_get_stats(&st);
  check(st.map_carried == 0U, "policy: after a dropped map nothing comes back");
}

/* ------------------------------------------------------------------------- */
/* 9. the goal settle: arrived is not the same as finished braking            */
/* ------------------------------------------------------------------------- */
static void test_goal_settle(void)
{
  flood_nav_config_t cfg;
  path_point_t       pts[Q_PATH_CAPACITY];
  maze_leg_result_t  kind;
  pose_t             rolling;
  pose_t             still;
  pose_t             yawing;
  pose_t             short_of_goal;
  pose_t             off_centre;
  int n;

  maze_forget_map();
  five_by_five_cfg(&cfg);
  check(maze_begin(&cfg) == 0, "settle: 5x5 accepted");

  /* The goal centre is (2800, 2800); the axle stops 45 mm short of it, so the
   * measured end pose of the 2026-11-28 run was (2746, 2790) - body centre
   * (2791, 2794), i.e. well inside the 30 mm tolerance, but the car was still
   * rolling when the planner looked. */
  rolling = make_pose(2746.0f, 2790.0f, 5.3f, 40.0f, 0.0f);
  still = make_pose(2746.0f, 2790.0f, 5.3f, 0.0f, 0.0f);
  /* `stopped` is BOTH v and w: a car that has finished translating but is still
   * yawing after the final turn is not finished either. */
  yawing = make_pose(2746.0f, 2790.0f, 5.3f, 0.0f, 40.0f);
  short_of_goal = make_pose(2600.0f, 2790.0f, 5.3f, 0.0f, 0.0f);
  off_centre = make_pose(2450.0f, 2790.0f, 5.3f, 40.0f, 0.0f);

  kind = MAZE_LEG_ERROR;
  n = maze_plan_leg(&rolling, pts, Q_PATH_CAPACITY, &kind);
  check((kind == MAZE_LEG_WAIT) && (n == 0),
        "settle: at the goal centre and still rolling -> WAIT, not another leg");

  kind = MAZE_LEG_ERROR;
  n = maze_plan_leg(&yawing, pts, Q_PATH_CAPACITY, &kind);
  check((kind == MAZE_LEG_WAIT) && (n == 0),
        "settle: at the goal centre and still yawing -> WAIT as well");

  kind = MAZE_LEG_ERROR;
  n = maze_plan_leg(&still, pts, Q_PATH_CAPACITY, &kind);
  check((kind == MAZE_LEG_FINISHED) && (n == 0),
        "settle: the same pose at rest is FINISHED");

  /* Not at the centre yet: it must still drive. */
  kind = MAZE_LEG_ERROR;
  n = maze_plan_leg(&short_of_goal, pts, Q_PATH_CAPACITY, &kind);
  check((kind == MAZE_LEG_PATH) && (n > 0),
        "settle: short of the goal centre it still emits a path");

  /* In the goal CELL but far from its centre, and rolling: still a path.  The
   * WAIT shortcut must key on the centre, not on the cell. */
  kind = MAZE_LEG_ERROR;
  n = maze_plan_leg(&off_centre, pts, Q_PATH_CAPACITY, &kind);
  check((kind == MAZE_LEG_PATH) && (n > 0),
        "settle: in the goal cell but off its centre still drives");
}

/* The OGM window is the bridge between the maze geometry and the map, so it is
 * checked here (maze.c owns the pose<->map transform) rather than in test_ogm. */
static void test_ogm_window(void)
{
  flood_nav_config_t cfg;
  ogm_config_t oc;
  ogm_config_t again;
  uint8_t clipped;

  five_by_five_cfg(&cfg);
  check(maze_begin(&cfg) == 0, "ogm window: 5x5 begins");
  clipped = 0xFFU;
  check(maze_ogm_window(&oc, &clipped) == 0, "ogm window: computed");
  check(clipped == 0U, "ogm window: a 5x5 field fits the 80x80 budget");
  check(oc.lidar_cw == 1U, "ogm window: the C1 handedness is passed through");
  check((oc.window.cols <= OGM_MAX_COLS) && (oc.window.rows <= OGM_MAX_ROWS),
        "ogm window: inside the OGM capacity");
  {
    int32_t x0 = oc.window.min_x_mm;
    int32_t y0 = oc.window.min_y_mm;
    int32_t x1 = x0 + (int32_t)oc.window.cols * OGM_RES_MM;
    int32_t y1 = y0 + (int32_t)oc.window.rows * OGM_RES_MM;

    /* Start cell centre (pose origin) and exit cell centre (5,1): with start
     * (1,5), heading N, east/north == pose x/y, so the exit is (2800,2800). */
    check((0 >= x0) && (0 < x1) && (0 >= y0) && (0 < y1),
          "ogm window: the start is inside");
    check((2800 >= x0) && (2800 < x1) && (2800 >= y0) && (2800 < y1),
          "ogm window: the 5x5 exit is inside");
    check(((x1 - x0) / OGM_RES_MM == 80) && ((y1 - y0) / OGM_RES_MM == 80),
          "ogm window: 4 m covers the 3.5 m field plus margin");
  }

  /* The A* probe needs the goal in the pose frame: (5,1) from (1,5) is four
   * cells east and four north, i.e. (2800, 2800) mm. */
  {
    float gx = 0.0f;
    float gy = 0.0f;

    check(maze_goal_point(&gx, &gy) == 0, "goal point: computed");
    check((fabsf(gx - 2800.0f) < 1.0f) && (fabsf(gy - 2800.0f) < 1.0f),
          "goal point: the (5,1) cell centre is at (2800,2800)");
  }

  /* Deterministic: the return leg relies on the same window keeping the grid. */
  check(maze_ogm_window(&again, NULL) == 0, "ogm window: recomputed");
  check((again.window.min_x_mm == oc.window.min_x_mm) &&
        (again.window.min_y_mm == oc.window.min_y_mm) &&
        (again.window.cols == oc.window.cols) &&
        (again.window.rows == oc.window.rows),
        "ogm window: same field -> identical window");

  /* The teaching cross also fits. */
  default_cfg(&cfg, 2U, 1U);
  check(maze_begin(&cfg) == 0, "ogm window: 3x3 begins");
  clipped = 0xFFU;
  check(maze_ogm_window(&oc, &clipped) == 0, "ogm window: 3x3 computed");
  check(clipped == 0U, "ogm window: the 3x3 cross fits");

  /* A 32x32 field is 22 m: the map cannot cover it.  The start must still be
   * inside and the caller must be told the map is partial. */
  memset(&cfg, 0, sizeof(cfg));
  cfg.cols = 32U;
  cfg.rows = 32U;
  cfg.cell_mm = 700U;
  cfg.lookahead_mm = (uint16_t)MAZE_LOOKAHEAD_MM;
  cfg.start.col = 1U;
  cfg.start.row = 32U;
  cfg.goal.col = 32U;
  cfg.goal.row = 1U;
  cfg.initial_heading = FLOOD_NAV_NORTH;
  check(maze_begin(&cfg) == 0, "ogm window: 32x32 begins");
  clipped = 0U;
  check(maze_ogm_window(&oc, &clipped) == 0, "ogm window: 32x32 computed");
  check(clipped == 1U, "ogm window: a 22 m field is reported as clipped");
  check((0 >= oc.window.min_x_mm) &&
        (0 < oc.window.min_x_mm + (int32_t)oc.window.cols * OGM_RES_MM),
        "ogm window: the clipped map still covers the start");
  check(oc.window.cols == OGM_MAX_COLS, "ogm window: clipped to the full budget");
}

/* The planner switch (D3): default flood_nav, A* as a parallel option, and a
 * per-leg fallback when the OGM is not usable.  The OGM here is deliberately
 * empty (all unknown) - A* must still produce an optimistic leg, which is the
 * "unknown is traversable" policy the plan chose. */
static void test_astar_planner(void)
{
  flood_nav_config_t cfg;
  pose_t pose;
  path_point_t pts[Q_PATH_CAPACITY];
  maze_leg_result_t kind;
  ogm_config_t oc;
  uint8_t clipped;
  int n;

  five_by_five_cfg(&cfg);
  check(maze_begin(&cfg) == 0, "astar switch: 5x5 begins");

  /* A* selected but no OGM configured: the leg must fall back to flood_nav. */
  ogm_init();
  maze_set_planner(1U);
  check(maze_planner() == 1U, "astar switch: on");
  pose = make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f);
  kind = MAZE_LEG_ERROR;
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check((n > 0) && (kind == MAZE_LEG_PATH),
        "astar switch: no OGM -> flood_nav still plans");

  /* Configure the OGM window; with an empty map A* plans optimistically. */
  check(maze_ogm_window(&oc, &clipped) == 0, "astar switch: window");
  check(ogm_begin(&oc) == 0, "astar switch: OGM configured");
  kind = MAZE_LEG_ERROR;
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check((n > 0) && (kind == MAZE_LEG_PATH), "astar switch: A* emits a leg");
  check((pts[n - 1].flags & PATH_FLAG_FINAL) != 0, "astar switch: last point is final");
  {
    /* The exact exit centre is (2800,2800); the axle target is pulled back
     * 45 mm along the final approach, so the Manhattan gap is ~45 mm. */
    float gx = 2800.0f - (float)pts[n - 1].x_mm;
    float gy = 2800.0f - (float)pts[n - 1].y_mm;
    float gap = ((gx < 0.0f) ? -gx : gx) + ((gy < 0.0f) ? -gy : gy);

    printf("astar switch: %d points, final axle target %d,%d (gap %.0f mm)\n",
           n, (int)pts[n - 1].x_mm, (int)pts[n - 1].y_mm, (double)gap);
    check((gap > 40.0f) && (gap < 50.0f),
          "astar switch: the body centre target is the exit cell centre");
  }

  /* Back to the default planner. */
  maze_set_planner(0U);
  check(maze_planner() == 0U, "astar switch: off");
  kind = MAZE_LEG_ERROR;
  n = maze_plan_leg(&pose, pts, Q_PATH_CAPACITY, &kind);
  check((n > 0) && (kind == MAZE_LEG_PATH), "astar switch: flood_nav is back");
}

/* OGM-based edge decision (2026-12-06): a wall is any occupied sample in the
 * middle 60% band; an open edge needs every sample free.  The synthetic OGM is
 * built by feeding the observer-side OGM one scan, so the test exercises the
 * real query path, not a stub. */
static void test_observe_ogm(void)
{
  flood_nav_config_t cfg;
  pose_t pose;
  ogm_config_t oc;
  uint8_t clipped;
  uint8_t oc_col = 0U;
  uint8_t oc_row = 0U;
  uint8_t ow = 0U;
  uint8_t oo = 0U;

  five_by_five_cfg(&cfg);
  check(maze_begin(&cfg) == 0, "OGM observe: 5x5 begins");
  check(maze_ogm_window(&oc, &clipped) == 0, "OGM observe: window");

  /* A wall exactly on the north edge (y = +350 mm): one ray, the rest stale. */
  ogm_init();
  check(ogm_begin(&oc) == 0, "OGM observe: map configured");
  pose = make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f);
  fill_scan(0U, 0U, 0xFFFFFFFFU);
  scan_dist[0] = 350U;
  scan_age[0] = 0U;
  scan_ret[0] = 1U;
  ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);
  ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);
  check(maze_observe_scan(&pose, scan_dist, scan_age, scan_ret) > 0U,
        "OGM observe: wrote an edge");
  check(maze_observe_last(&oc_col, &oc_row, &ow, &oo) == 1U, "OGM observe: last is valid");
  check((ow & 0x01U) != 0U, "OGM observe: north wall detected");
  check((oo & 0x01U) == 0U, "OGM observe: north is not also open");

  /* A no-echo scan from the same pose frees the whole disc, including the
   * middle of the north edge.  Two passes reach p <= 0.35. */
  ogm_init();
  check(ogm_begin(&oc) == 0, "OGM observe: map reconfigured");
  fill_scan(0U, 0U, 0U);
  ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);
  ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);
  check(maze_observe_scan(&pose, scan_dist, scan_age, scan_ret) > 0U,
        "OGM observe: open edge written");
  check(maze_observe_last(&oc_col, &oc_row, &ow, &oo) == 1U, "OGM observe: open last is valid");
  check((oo & 0x01U) != 0U, "OGM observe: north open detected");
  check((ow & 0x01U) == 0U, "OGM observe: north is not also a wall");

  /* OGM valid but EMPTY (exactly the state right after a Z): the OGM observer
   * submits nothing, so the observer must fall back to the raw ray vote.  The
   * planner treats UNKNOWN as traversable, and without this fallback the first
   * leg after Z drove north into the start cell's wall on 2026-12-06. */
  ogm_init();
  check(ogm_begin(&oc) == 0, "OGM observe: empty map configured");
  fill_scan(0U, 0U, 0xFFFFFFFFU);
  /* The ray vote needs MAZE_OBS_MIN_VOTES (3); give it four beams on the wall. */
  for (int b = 0; b < 3; b++)
  {
    scan_dist[b] = 350U;
    scan_age[b] = 0U;
    scan_ret[b] = 1U;
  }
  scan_dist[359] = 350U;
  scan_age[359] = 0U;
  scan_ret[359] = 1U;
  check(maze_observe_scan(&pose, scan_dist, scan_age, scan_ret) > 0U,
        "OGM observe: empty map falls back to the ray vote");
  check(maze_observe_last(&oc_col, &oc_row, &ow, &oo) == 1U, "OGM observe: fallback last valid");
  check((ow & 0x01U) != 0U, "OGM observe: fallback sees the north wall");

  /* Leave no OGM configured, so the ray-vote tests (if reordered) stay on the
   * old path and the A* test starts from a known state. */
  ogm_init();
}

/* ------------------------------------------------------------------------- */
/* Continuous mode, closed loop on the MAZE5 field (2026-12-06)              */
/* ------------------------------------------------------------------------- */
/* The world is the 5x5 / 700 mm maze with the corridor the 11-28 run took:
 *   (1,5) E E E E (5,5) N (5,4) N (5,3) N (5,2)=dead end
 *                        (5,3) W (4,3) N (4,2) N (4,1) E (5,1) = exit
 * Every other internal edge is a wall.  A ray-cast LiDAR (360 bins, CW, 10 Hz,
 * 4 m) feeds the real OGM; the real maze_plan_continuous() plans every 200 ms;
 * the PID task's waypoint loop + path_track_step_rate() + a unicycle drive.
 * Odometry is PERFECT here - drift is the field's problem, not this test's. */
typedef struct { float x0, y0, x1, y1; } wall_t;

static wall_t s_walls[80];
static int    s_nwalls;

static int edge_open(int c, int r, int c2, int r2)
{
  static const int open[][4] = {
    {1,5,2,5},{2,5,3,5},{3,5,4,5},{4,5,5,5},{5,5,5,4},{5,4,5,3},{5,3,5,2},
    {5,3,4,3},{4,3,4,2},{4,2,4,1},{4,1,5,1}
  };
  unsigned i;

  for (i = 0; i < sizeof(open) / sizeof(open[0]); i++)
  {
    if ((open[i][0] == c && open[i][1] == r && open[i][2] == c2 && open[i][3] == r2) ||
        (open[i][0] == c2 && open[i][1] == r2 && open[i][2] == c && open[i][3] == r))
    {
      return 1;
    }
  }
  return 0;
}

static void add_wall(float x0, float y0, float x1, float y1)
{
  s_walls[s_nwalls].x0 = x0; s_walls[s_nwalls].y0 = y0;
  s_walls[s_nwalls].x1 = x1; s_walls[s_nwalls].y1 = y1;
  s_nwalls++;
}

static void build_world(int (*open_fn)(int, int, int, int))
{
  int c;
  int r;

  s_nwalls = 0;
  /* Outer boundary: x in [-350, 3150], y in [-350, 3150]. */
  add_wall(-350, -350, 3150, -350);
  add_wall(-350, 3150, 3150, 3150);
  add_wall(-350, -350, -350, 3150);
  add_wall(3150, -350, 3150, 3150);
  for (r = 1; r <= 5; r++)
  {
    for (c = 1; c <= 5; c++)
    {
      float cx = (float)(c - 1) * 700.0f;
      float cy = (float)(5 - r) * 700.0f;

      if (c < 5 && !open_fn(c, r, c + 1, r))
      {
        add_wall(cx + 350, cy - 350, cx + 350, cy + 350);   /* east edge */
      }
      if (r > 1 && !open_fn(c, r, c, r - 1))
      {
        add_wall(cx - 350, cy + 350, cx + 350, cy + 350);   /* north edge */
      }
    }
  }
}

static void build_maze5_world(void)
{
  build_world(edge_open);
}

static float ray_cast(float x, float y, float ang_rad)
{
  float dx = cosf(ang_rad);
  float dy = sinf(ang_rad);
  float best = 1.0e9f;
  int i;

  for (i = 0; i < s_nwalls; i++)
  {
    float ex = s_walls[i].x1 - s_walls[i].x0;
    float ey = s_walls[i].y1 - s_walls[i].y0;
    float den = dx * ey - dy * ex;
    float t;
    float u;

    if (fabsf(den) < 1e-9f) continue;
    t = ((s_walls[i].x0 - x) * ey - (s_walls[i].y0 - y) * ex) / den;
    u = ((s_walls[i].x0 - x) * dy - (s_walls[i].y0 - y) * dx) / den;
    if (t > 0.0f && u >= 0.0f && u <= 1.0f && t < best) best = t;
  }
  return best;
}

static float wall_clearance(float x, float y)
{
  float best = 1.0e9f;
  int i;

  for (i = 0; i < s_nwalls; i++)
  {
    float vx = s_walls[i].x1 - s_walls[i].x0;
    float vy = s_walls[i].y1 - s_walls[i].y0;
    float l2 = vx * vx + vy * vy;
    float t = ((x - s_walls[i].x0) * vx + (y - s_walls[i].y0) * vy) / l2;
    float d;

    t = (t < 0.0f) ? 0.0f : ((t > 1.0f) ? 1.0f : t);
    d = hypotf(x - (s_walls[i].x0 + t * vx), y - (s_walls[i].y0 + t * vy));
    if (d < best) best = d;
  }
  return best;
}

static void sim_scan(const pose_t *p)
{
  int b;

  for (b = 0; b < (int)LIDAR_GUARD_BINS; b++)
  {
    float ang = (p->heading_deg - (float)b) * 0.0174532925f;   /* CW bins */
    float d = ray_cast(p->x_mm, p->y_mm, ang);

    scan_age[b] = 0U;
    if (d < 4000.0f)
    {
      scan_dist[b] = (uint16_t)lroundf(d);
      scan_ret[b] = 1U;
    }
    else
    {
      scan_dist[b] = 0U;
      scan_ret[b] = 0U;
    }
  }
}

typedef struct
{
  int      finished;
  float    time_s;
  float    min_clear;
  float    path_mm;
  uint32_t plans;
  uint32_t switches;
  uint32_t no_path;
  int      pivot_cycles;
  uint16_t max_expanded;
  uint32_t guard_checks;
  uint32_t guard_vetoes;
} cont_run_t;

static cont_run_t run_continuous(float x0, float y0, float h0, int max_s, int verbose,
                                 int enforce)
{
  static path_point_t q[Q_PATH_CAPACITY];
  path_point_t h[Q_PATH_CAPACITY];
  maze_cont_stats_t cs0;
  maze_cont_stats_t cs1;
  cont_run_t res;
  path_tracker_t tr;
  path_point_t wp;
  pose_t pose;
  int qn = 0;
  int qi = 0;
  int have = 0;
  int k;
  int scale_pct = 100;
  int calm_k = 0;
  const float circ = 3.14159265f * 65.0f;

  memset(&res, 0, sizeof(res));
  maze_cont_set_speed_scale(1.0f);
  res.min_clear = 1.0e9f;
  pose = make_pose(x0, y0, h0, 0.0f, 0.0f);
  path_tracker_reset(&tr);
  maze_cont_reset();
  maze_cont_get_stats(&cs0);

  sim_scan(&pose);
  ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);
  ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);

  for (k = 0; k < max_s * 100; k++)
  {
    /* LiDAR, 10 Hz. */
    if (k % 10 == 0)
    {
      sim_scan(&pose);
      ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);
    }

    /* Planner, MAZE_CONT_PERIOD_MS. */
    if (k % (int)(MAZE_CONT_PERIOD_MS / 10U) == 0)
    {
      maze_cont_info_t info;
      uint16_t n = 0U;
      maze_cont_result_t rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);

      if (info.expanded > res.max_expanded) res.max_expanded = info.expanded;
      if (rr == MAZE_CONT_FINISHED)
      {
        res.finished = 1;
        break;
      }
      if (rr == MAZE_CONT_DRIVE && (info.changed || (qn - qi) < (int)MAZE_CONT_REFILL_AT))
      {
        memcpy(q, h, sizeof(h[0]) * n);
        qn = n;
        qi = 0;
        have = 0;
        if (verbose && info.changed)
        {
          printf("  t=%5.1f plan: %u pts, %lu mm left, kept %lu new %lu, goal %u\n",
                 k * 0.01, info.path_points, (unsigned long)info.remaining_mm,
                 (unsigned long)info.cost_kept, (unsigned long)info.cost_new,
                 info.ends_at_goal);
        }
      }
      else if (rr == MAZE_CONT_NO_PATH || rr == MAZE_CONT_ERROR || rr == MAZE_CONT_FALLBACK ||
               rr == MAZE_CONT_HOLD)
      {
        qn = qi = 0;
        have = 0;
        if (verbose) printf("  t=%5.1f result %d\n", k * 0.01, (int)rr);
      }
    }

    /* PID task. */
    {
      int16_t l = 0;
      int16_t r = 0;
      float v = 0.0f;
      float w = 0.0f;
      float hr;

      if (have && path_arrived(&pose, &wp))
      {
        have = 0;
      }
      while (!have && qi < qn)
      {
        wp = q[qi++];
        if (!path_arrived(&pose, &wp)) { have = 1; break; }
      }
      if (have)
      {
        float vl;
        float vr;

        path_track_step_rate(&tr, &pose, &wp, &l, &r);
        vl = (float)l * circ / 60.0f;
        vr = (float)r * circ / 60.0f;
        v = 0.5f * (vl + vr);
        w = (vr - vl) / 130.0f;
        if (fabsf(v) < 1.0f && fabsf(w) > 0.01f) res.pivot_cycles++;
      }
      else
      {
        path_tracker_reset(&tr);
      }
      hr = pose.heading_deg * 0.0174532925f;
      pose.x_mm += v * cosf(hr) * 0.01f;
      pose.y_mm += v * sinf(hr) * 0.01f;
      pose.heading_deg += w * 57.2957795f * 0.01f;
      pose.v_mm_s = v;
      pose.w_dps = w * 57.2957795f;
      res.path_mm += fabsf(v) * 0.01f;
      /* Shadow guard: what the real lidar_guard (maze.c config) would say
       * about this motion, at the scan rate.  Reported, not enforced: the
       * point is to measure how often 240 mm/s trips the placeholder brake
       * model (reaction 200 ms, 200 mm/s^2) on a clean corridor. */
      if (k % 10 == 5)
      {
        int32_t g = maze_guard_evaluate(&pose, v, w * 57.2957795f,
                                        scan_dist, scan_age, scan_ret, 0U);
        res.guard_checks++;
        if (g != (int32_t)LIDAR_GUARD_ALLOW)
        {
          res.guard_vetoes++;
          if (getenv("GUARD_DEBUG") != NULL && res.guard_vetoes <= 12U)
          {
            printf("  veto %lu: g=%ld pose %.0f,%.0f h%.0f v%.0f w%.0f clear %.0f\n",
                   (unsigned long)res.guard_vetoes, (long)g, pose.x_mm, pose.y_mm,
                   pose.heading_deg, v, w * 57.2957795f,
                   wall_clearance(pose.x_mm + 45.0f * cosf(hr), pose.y_mm + 45.0f * sinf(hr)));
          }
          if (enforce)
          {
            /* What maze_run_continuous() does on BLOCKED: the PID task has
             * stopped the car and cleared Q_Path; drop the kept path, slow
             * down, wait 300 ms, re-plan. */
            qn = qi = 0;
            have = 0;
            pose.v_mm_s = 0.0f;
            pose.w_dps = 0.0f;
            path_tracker_reset(&tr);
            maze_cont_reset();
            scale_pct = (scale_pct * 60) / 100;
            if (scale_pct < 40) scale_pct = 40;
            maze_cont_set_speed_scale((float)scale_pct / 100.0f);
            calm_k = k;
            k += (int)(MAZE_CONT_REFUSE_WAIT_MS / 10U);
            continue;
          }
        }
      }
      if (enforce && scale_pct < 100 && (k - calm_k) > 200)
      {
        scale_pct += 10;
        if (scale_pct > 100) scale_pct = 100;
        maze_cont_set_speed_scale((float)scale_pct / 100.0f);
        calm_k = k;
      }
      {
        float bx = pose.x_mm + 45.0f * cosf(hr);
        float by = pose.y_mm + 45.0f * sinf(hr);
        float cl = wall_clearance(bx, by);
        if (cl < res.min_clear) res.min_clear = cl;
      }
    }
  }
  res.time_s = (float)k * 0.01f;
  maze_cont_get_stats(&cs1);
  res.plans = cs1.plans - cs0.plans;
  res.switches = cs1.switches - cs0.switches;
  res.no_path = cs1.no_path - cs0.no_path;
  if (verbose)
  {
    printf("  end pose %.0f,%.0f h%.0f\n", pose.x_mm, pose.y_mm, pose.heading_deg);
  }
  return res;
}

static void test_continuous(void)
{
  flood_nav_config_t cfg;
  ogm_config_t oc;
  uint8_t clipped;
  cont_run_t r1;
  cont_run_t r2;
  path_point_t h[Q_PATH_CAPACITY];
  uint16_t n = 0U;
  maze_cont_info_t info;
  pose_t pose;

  build_maze5_world();
  five_by_five_cfg(&cfg);
  maze_forget_map();
  check(maze_begin(&cfg) == 0, "continuous: 5x5 begins");

  /* No OGM -> the run must fall back to the leg mode, not refuse to move. */
  ogm_init();
  pose = make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f);
  check(maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info) == MAZE_CONT_FALLBACK,
        "continuous: no OGM -> FALLBACK");
  check(maze_plan_continuous(NULL, h, Q_PATH_CAPACITY, &n, &info) == MAZE_CONT_ERROR,
        "continuous: NULL pose -> ERROR");

  check(maze_ogm_window(&oc, &clipped) == 0, "continuous: window");
  check(ogm_begin(&oc) == 0, "continuous: OGM configured");

  /* Outward: Start -> Exit on an unknown map. */
  printf("continuous Start->Exit:\n");
  r1 = run_continuous(0.0f, 0.0f, 90.0f, 120, 1, 0);
  printf("continuous out: finished=%d t=%.1fs driven=%.0f mm plans=%lu switches=%lu no_path=%lu "
         "min_clear=%.0f mm pivot=%.2fs expanded<=%u\n",
         r1.finished, r1.time_s, r1.path_mm, (unsigned long)r1.plans,
         (unsigned long)r1.switches, (unsigned long)r1.no_path, r1.min_clear,
         r1.pivot_cycles * 0.01, r1.max_expanded);
  check(r1.finished == 1, "continuous: Start->Exit finishes on the MAZE5 corridor");
  check(r1.min_clear > (float)MAZE_BODY_RADIUS_MM, "continuous: the body never touches a wall");
  check(r1.time_s < 60.0f, "continuous: Start->Exit under 60 s at a 240 mm/s cruise");
  printf("continuous out: shadow guard (placeholder brake model) would veto %lu of %lu checks\n",
         (unsigned long)r1.guard_vetoes, (unsigned long)r1.guard_checks);

  /* Return: Exit -> Start on the SAME OGM (no Z between legs). */
  cfg.goal.col = 1U;
  cfg.goal.row = 5U;
  check(maze_begin(&cfg) == 0, "continuous: return leg begins");
  check(ogm_valid() == 1U, "continuous: the OGM survives into the return leg");
  {
    float gx = 0.0f;
    float gy = 0.0f;
    pose_t end;
    (void)maze_goal_point(&gx, &gy);
    /* The car stopped with its body on the exit centre, facing east-ish. */
    end = make_pose(2800.0f - 45.0f, 2800.0f, 0.0f, 0.0f, 0.0f);
    printf("continuous Exit->Start (goal %.0f,%.0f):\n", gx, gy);
    r2 = run_continuous(end.x_mm, end.y_mm, end.heading_deg, 120, 1, 0);
  }
  printf("continuous back: finished=%d t=%.1fs driven=%.0f mm plans=%lu switches=%lu "
         "min_clear=%.0f mm pivot=%.2fs\n",
         r2.finished, r2.time_s, r2.path_mm, (unsigned long)r2.plans,
         (unsigned long)r2.switches, r2.min_clear, r2.pivot_cycles * 0.01);
  check(r2.finished == 1, "continuous: Exit->Start finishes on the kept map");
  check(r2.min_clear > (float)MAZE_BODY_RADIUS_MM, "continuous: return leg never touches a wall");
  check(r2.path_mm <= r1.path_mm * 1.05f,
        "continuous: the return leg drives no more than 5% further than the outward one");
  check(r2.switches <= 5U, "continuous: the return leg plans on the kept map (few re-routes)");

  /* The same outward run with the guard ENFORCED, exactly like the firmware
   * loop (veto -> stop, drop the path, 60 % speed, 300 ms, re-plan; +10 % per
   * 2 s calm).  The guard runs on the PLACEHOLDER brake model (reaction
   * 200 ms, 200 mm/s^2) - the number this measures is "how much the
   * unmeasured guard costs", which is why WP0's braking table matters. */
  {
    cont_run_t r3;

    cfg.goal.col = 5U;
    cfg.goal.row = 1U;
    maze_forget_map();
    check(maze_begin(&cfg) == 0, "continuous+guard: begins");
    ogm_init();
    check(ogm_begin(&oc) == 0, "continuous+guard: fresh OGM");
    r3 = run_continuous(0.0f, 0.0f, 90.0f, 180, 0, 1);
    /* MEASUREMENT, NOT A PASS CRITERION (2026-12-06).  With the placeholder
     * guard model the car stalls at the (5,3)->(4,3) turn at every cruise
     * speed tried (120/180/240 mm/s) and with any smoothing clearance
     * (50-120 mm): the 0.4 s delay term and the 180 mm static radius leave no
     * room for a rolling turn in a 700 mm corridor.  The field runs with the
     * guard bypassed ('u') today; before it is re-enabled the WP0 braking
     * table must replace reaction_ms / brake_mm_s2 (lidar_guard defaults) and
     * this line must be re-read.  The firmware hands such a run over to the
     * leg planner after MAZE_CONT_REFUSE_HANDOVER refusals. */
    printf("continuous out + guard ENFORCED: finished=%d t=%.1fs "
           "vetoes=%lu min_clear=%.0f mm  [brake rates are placeholders, maze.h]\n",
           r3.finished, r3.time_s, (unsigned long)r3.guard_vetoes, r3.min_clear);
    check(r3.guard_checks > 0U, "continuous+guard: the guard was evaluated");
    /* Regression for the 12-06 guarded field run (gave up after 12 refusals):
     * with the maze.h envelope the guarded car must get through the maze. */
    check(r3.finished == 1, "continuous+guard: Start->Exit finishes with the guard ENFORCED");
    check(r3.min_clear > (float)MAZE_BODY_RADIUS_MM, "continuous+guard: the body never touches a wall");
    check(r3.time_s < 60.0f, "continuous+guard: under 60 s");
  }

  ogm_init();
  maze_set_planner(MAZE_PLANNER_CONT);
}

/* ------------------------------------------------------------------------- */
/* Regression: both short cuts are walled (field run 2026-12-06)             */
/* ------------------------------------------------------------------------- */
/* The edge map knew (1,3)-east and (2,4)-north were walls, the OGM had lost
 * them (pose drift / decay), and A* - planning on the OGM alone - kept sending
 * the car back at them instead of exploring (1,2).
 *
 * World (5x5, 700 mm, start (1,5), goal (3,3)):
 *   (1,5)-(1,4)  (1,4)-(2,4)  (1,4)-(1,3)  (1,3)-(1,2)  (1,2)-(2,2)
 *   (2,2)-(3,2)  (3,2)-(3,3)  (2,3)-(3,3)                 everything else wall
 * (2,3) touches the goal, so (1,4)->(2,4)->(2,3)->(3,3) and
 * (1,4)->(1,3)->(2,3)->(3,3) are 3 cells, the real route via (1,2) is 5.
 * The edge map learns the two walls from ray votes in the TRUE world; the OGM
 * is then rebuilt in a world WITHOUT them, which is what the drifted map
 * looked like. */
static int s_drop_shortcut_walls;

static int twowall_open(int c, int r, int c2, int r2)
{
  static const int open[][4] = {
    {1,5,1,4},{1,4,2,4},{1,4,1,3},{1,3,1,2},{1,2,2,2},{2,2,3,2},{3,2,3,3},{2,3,3,3}
  };
  static const int shortcut[][4] = { {1,3,2,3},{2,4,2,3} };
  unsigned i;

  for (i = 0; i < sizeof(open) / sizeof(open[0]); i++)
  {
    if ((open[i][0] == c && open[i][1] == r && open[i][2] == c2 && open[i][3] == r2) ||
        (open[i][0] == c2 && open[i][1] == r2 && open[i][2] == c && open[i][3] == r))
    {
      return 1;
    }
  }
  if (s_drop_shortcut_walls)
  {
    for (i = 0; i < 2U; i++)
    {
      if ((shortcut[i][0] == c && shortcut[i][1] == r && shortcut[i][2] == c2 && shortcut[i][3] == r2) ||
          (shortcut[i][0] == c2 && shortcut[i][1] == r2 && shortcut[i][2] == c && shortcut[i][3] == r))
      {
        return 1;
      }
    }
  }
  return 0;
}

/* Proper segment intersection (touching counts). */
static int seg_cross(float ax, float ay, float bx, float by,
                     float cx, float cy, float dx, float dy)
{
  float d1 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx);
  float d2 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx);
  float d3 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
  float d4 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax);

  return ((d1 * d2) <= 0.0f) && ((d3 * d4) <= 0.0f);
}

static int path_crosses(const psm_point_t *p, uint16_t n,
                        float cx, float cy, float dx, float dy)
{
  uint16_t i;

  for (i = 0U; i + 1U < n; i++)
  {
    if (seg_cross(p[i].x_mm, p[i].y_mm, p[i + 1U].x_mm, p[i + 1U].y_mm, cx, cy, dx, dy))
    {
      return 1;
    }
  }
  return 0;
}

static int path_near(const psm_point_t *p, uint16_t n, float x, float y, float r)
{
  uint16_t i;

  for (i = 0U; i < n; i++)
  {
    if (hypotf((float)p[i].x_mm - x, (float)p[i].y_mm - y) <= r)
    {
      return 1;
    }
  }
  return 0;
}

static void ogm_fill(const float (*cells)[2], int ncells, int reps)
{
  int i;
  int k;

  for (i = 0; i < ncells; i++)
  {
    pose_t p = make_pose(cells[i][0], cells[i][1], 90.0f, 0.0f, 0.0f);

    for (k = 0; k < reps; k++)
    {
      sim_scan(&p);
      ogm_update(&p, scan_dist, scan_age, scan_ret, 0U);
    }
  }
}

static void test_cont_two_walls(void)
{
  static const float learn_at[][2] = { {0.0f, 1400.0f}, {700.0f, 700.0f} };   /* (1,3), (2,4) */
  static const float scan_at[][2] = {
    {0.0f, 0.0f}, {0.0f, 700.0f}, {700.0f, 700.0f}, {0.0f, 1400.0f}, {700.0f, 1400.0f},
    {0.0f, 2100.0f}, {700.0f, 2100.0f}, {1400.0f, 2100.0f}, {1400.0f, 1400.0f}
  };
  flood_nav_config_t cfg;
  ogm_config_t oc;
  uint8_t clipped;
  path_point_t h[Q_PATH_CAPACITY];
  maze_cont_info_t info;
  maze_cont_result_t rr;
  const psm_point_t *pp = NULL;
  uint16_t pn;
  uint16_t n = 0U;
  pose_t pose;
  int i;
  int crossed;

  five_by_five_cfg(&cfg);
  cfg.goal.col = 3U;
  cfg.goal.row = 3U;
  maze_forget_map();
  check(maze_begin(&cfg) == 0, "two walls: 5x5 begins, goal (3,3)");
  check(maze_sticky_walls() == 0U, "two walls: a forgotten map has no sticky walls");

  /* 1. The edge map learns the true walls (ray vote: no OGM configured). */
  ogm_init();
  s_drop_shortcut_walls = 0;
  build_world(twowall_open);
  for (i = 0; i < 2; i++)
  {
    pose = make_pose(learn_at[i][0], learn_at[i][1], 90.0f, 0.0f, 0.0f);
    sim_scan(&pose);
    (void)maze_observe_scan(&pose, scan_dist, scan_age, scan_ret);
  }
  check(maze_sticky_walls() >= 4U, "two walls: (1,3)E and (2,4)N recorded as sticky walls (both sides)");

  /* 2. The OGM no longer has them. */
  check(maze_ogm_window(&oc, &clipped) == 0, "two walls: window");
  check(ogm_begin(&oc) == 0, "two walls: fresh OGM");
  s_drop_shortcut_walls = 1;
  build_world(twowall_open);
  ogm_fill(scan_at, (int)(sizeof(scan_at) / sizeof(scan_at[0])), 3);

  /* 3. Plan from (1,4). */
  pose = make_pose(0.0f, 700.0f, 90.0f, 0.0f, 0.0f);
  maze_cont_reset();
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  pn = maze_cont_path(&pp);
  check(rr == MAZE_CONT_DRIVE, "two walls: continuous plan drives");
  check(info.walls_painted >= 2U, "two walls: the sticky walls were painted into the A* grid");
  crossed = path_crosses(pp, pn, 350.0f, 1050.0f, 350.0f, 1750.0f) ||
            path_crosses(pp, pn, 350.0f, 1050.0f, 1050.0f, 1050.0f);
  check(!crossed, "two walls: the path crosses neither (1,3)E nor (2,4)N");
  check(path_near(pp, pn, 0.0f, 2100.0f, 250.0f),
        "two walls: the path explores via (1,2)");
  printf("two walls: %u path points, %lu mm, %u walls painted, crossed=%d\n",
         pn, (unsigned long)info.remaining_mm, info.walls_painted, crossed);

  /* 4. A traversal of an edge takes it out of the sticky set again (the
   *    chassis outranks the scan).  Not driven here: just the forget path. */
  maze_forget_map();
  check(maze_sticky_walls() == 0U, "two walls: maze_forget_map clears the sticky walls");

  s_drop_shortcut_walls = 0;
  ogm_init();
}

/* ------------------------------------------------------------------------- */
/* Debounce + tabu when the kept path is blocked                             */
/* ------------------------------------------------------------------------- */
/* Ring world: only the outer ring of cells is open.  The car sits at (1,3)
 * facing north; the goal (5,1) is 6 cells away going north, 10 going south.
 * A block across (1,2)-(1,1) turns the only fresh plan into a U-turn. */
static int s_ring_block;

static int ring_open(int c, int r, int c2, int r2)
{
  if (c == c2)   /* vertical edge: open on column 1 and 5 */
  {
    if (c == 1 && s_ring_block && ((r == 2 && r2 == 1) || (r == 1 && r2 == 2)))
    {
      return 0;
    }
    return (c == 1 || c == 5);
  }
  return (r == 1 || r == 5);   /* horizontal edge: open on row 1 and 5 */
}

static void ring_ogm(const ogm_config_t *oc, int fresh)
{
  float cells[16][2];
  int nc = 0;
  int c;
  int r;

  for (r = 1; r <= 5; r++)
  {
    for (c = 1; c <= 5; c++)
    {
      if (c == 1 || c == 5 || r == 1 || r == 5)
      {
        cells[nc][0] = (float)(c - 1) * 700.0f;
        cells[nc][1] = (float)(5 - r) * 700.0f;
        nc++;
      }
    }
  }
  if (fresh)
  {
    ogm_init();
    (void)ogm_begin(oc);
  }
  build_world(ring_open);
  ogm_fill((const float (*)[2])cells, nc, 3);
}

static float path_dir_y(void)
{
  const psm_point_t *pp = NULL;
  uint16_t pn = maze_cont_path(&pp);
  uint16_t i;

  for (i = 0U; i < pn; i++)
  {
    if (hypotf((float)pp[i].x_mm - 0.0f, (float)pp[i].y_mm - 1400.0f) >= 150.0f)
    {
      return (float)pp[i].y_mm - 1400.0f;
    }
  }
  return 0.0f;
}

static void block_from_car(const pose_t *pose)
{
  int k;

  s_ring_block = 1;
  build_world(ring_open);
  for (k = 0; k < 6; k++)
  {
    sim_scan(pose);
    ogm_update(pose, scan_dist, scan_age, scan_ret, 0U);
  }
}

static void test_cont_debounce(void)
{
  flood_nav_config_t cfg;
  ogm_config_t oc;
  uint8_t clipped;
  path_point_t h[Q_PATH_CAPACITY];
  maze_cont_info_t info;
  maze_cont_result_t rr;
  maze_cont_stats_t s0;
  maze_cont_stats_t s1;
  uint16_t n = 0U;
  pose_t pose;
  uint32_t k;
  uint32_t switched_after = 0U;

  five_by_five_cfg(&cfg);
  maze_forget_map();
  check(maze_begin(&cfg) == 0, "debounce: 5x5 begins, goal (5,1)");
  check(maze_ogm_window(&oc, &clipped) == 0, "debounce: window");
  s_ring_block = 0;
  ring_ogm(&oc, 1);
  maze_cont_get_stats(&s0);

  pose = make_pose(0.0f, 1400.0f, 90.0f, 0.0f, 0.0f);
  maze_cont_reset();
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  check(rr == MAZE_CONT_DRIVE && info.changed == 1U, "debounce: first plan adopted");
  check(path_dir_y() > 100.0f, "debounce: first plan heads north (the short way)");

  /* A one-frame block: HOLD, then the block is gone and the path is kept. */
  block_from_car(&pose);
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  check(rr == MAZE_CONT_HOLD && info.hold == 1U, "debounce: blocked + U-turn plan -> HOLD 1");
  check(path_dir_y() > 100.0f, "debounce: the kept path is not replaced while holding");
  s_ring_block = 0;
  ring_ogm(&oc, 1);
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  check(rr == MAZE_CONT_DRIVE && info.changed == 0U,
        "debounce: block gone on the next frame -> no U-turn at all");
  check(path_dir_y() > 100.0f, "debounce: still heading north");

  /* A persistent block: HOLD for FLIP_CONFIRM-1 plans, then the U-turn. */
  block_from_car(&pose);
  for (k = 1U; k < (uint32_t)MAZE_CONT_FLIP_CONFIRM; k++)
  {
    rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
    check(rr == MAZE_CONT_HOLD && info.hold == (uint8_t)k, "debounce: persistent block held");
  }
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  check(rr == MAZE_CONT_DRIVE && info.changed == 1U,
        "debounce: U-turn adopted after MAZE_CONT_FLIP_CONFIRM plans");
  check(path_dir_y() < -100.0f, "debounce: the adopted path heads south (round the ring)");

  /* The block disappears (OGM artefact).  The way north is 2800 mm shorter,
   * but it runs through the tabu point: kept for the tabu window, and only
   * then does the ordinary hysteresis turn the car back. */
  s_ring_block = 0;
  ring_ogm(&oc, 1);
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  check(rr == MAZE_CONT_DRIVE && info.changed == 0U && info.tabu == 1U,
        "debounce: the cheaper way back through the blocked spot is tabu");
  check(path_dir_y() < -100.0f, "debounce: still heading south under the tabu");
  for (k = 2U; k <= (uint32_t)MAZE_CONT_TABU_PLANS + 3U; k++)
  {
    rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
    if (rr == MAZE_CONT_DRIVE && info.changed == 1U)
    {
      switched_after = k;
      break;
    }
  }
  check(switched_after >= (uint32_t)MAZE_CONT_TABU_PLANS - 1U,
        "debounce: no switch back while the tabu is active");
  check(switched_after != 0U, "debounce: the tabu expires and the short way is taken again");
  maze_cont_get_stats(&s1);
  printf("debounce: holds=%lu tabu_kept=%lu switched back after %lu plans\n",
         (unsigned long)(s1.holds - s0.holds), (unsigned long)(s1.tabu_kept - s0.tabu_kept),
         (unsigned long)switched_after);

  s_ring_block = 0;
  ogm_init();
  maze_forget_map();
}

int main(void)
{
  test_north_run();
  test_west_run();
  test_mid_cell();
  test_observe();
  test_observe_5x5();
  test_abandon();
  test_motion();
  test_guard();
  test_return_leg();
  test_map_policy();
  test_goal_settle();
  test_config();
  test_ogm_window();
  test_astar_planner();
  test_observe_ogm();
  test_continuous();
  test_cont_two_walls();
  test_cont_debounce();
  printf("\n%s: %d checks, %d failures\n",
         (failures == 0) ? "PASS" : "FAIL", checks, failures);
  return (failures == 0) ? 0 : 1;
}
