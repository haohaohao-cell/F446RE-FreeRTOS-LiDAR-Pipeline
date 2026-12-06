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
  printf("\n%s: %d checks, %d failures\n",
         (failures == 0) ? "PASS" : "FAIL", checks, failures);
  return (failures == 0) ? 0 : 1;
}
