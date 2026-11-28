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
  test_config();

  printf("\n%s: %d checks, %d failures\n",
         (failures == 0) ? "PASS" : "FAIL", checks, failures);
  return (failures == 0) ? 0 : 1;
}
