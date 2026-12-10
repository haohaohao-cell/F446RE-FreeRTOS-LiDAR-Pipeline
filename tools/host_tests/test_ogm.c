/* Host-side unit test for ogm.c - the 50 mm log-odds occupancy grid.
 *
 * WHAT IS CHECKED
 *   - lifecycle: window validation, "same window keeps the map" (the return
 *     leg), a different window / forget() clearing it;
 *   - one ray: cells before the endpoint free, the endpoint occupied, the
 *     handedness flag moving the ray to the correct side, saturation, the
 *     "no echo" and "own body" and "stale" policies;
 *   - a synthetic 360-ray box room with an ANALYTIC ground truth: every cell
 *     the map calls occupied must be within one cell of a real wall, every cell
 *     it calls free must really be inside the room, and the four walls must be
 *     found.  This is the "synthetic scan vs truth <= 1 cell" acceptance from
 *     Docs/AMR_Project_Plan_CN.md WP1;
 *   - the PGM export: header, dimensions, orientation (north at the top),
 *     value convention (205/254/0), and that it agrees cell-for-cell with
 *     ogm_cell_state().
 *
 * WHAT IS NOT CHECKED: the update cost on the F446 (measured on the board, see
 * the 1 Hz MAP field) and whether a real C1 scan looks like the box room.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ogm.h"
#include "sensor_filter.h"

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

#define BINS 360U

/* -------------------------------------------------------------------------- */
/* helpers                                                                    */
/* -------------------------------------------------------------------------- */
static pose_t pose_at(float x_mm, float y_mm, float heading_deg)
{
  pose_t p;

  (void)memset(&p, 0, sizeof(p));
  p.x_mm = x_mm;
  p.y_mm = y_mm;
  p.heading_deg = heading_deg;
  p.valid = 1U;
  return p;
}

/* A scan where every bin is stale, so a test only integrates the rays it sets. */
static void scan_clear(uint16_t *dist, uint32_t *age, uint8_t *has)
{
  uint16_t b;

  for (b = 0U; b < BINS; b++)
  {
    dist[b] = 0U;
    age[b] = 0xFFFFFFFFU;
    has[b] = 0U;
  }
}

static void scan_ray(uint16_t *dist, uint32_t *age, uint8_t *has,
                     uint16_t bin, uint16_t mm)
{
  dist[bin] = mm;
  age[bin] = 0U;
  has[bin] = 1U;
}

static int cell_is(const ogm_window_t *w, int col, int row, ogm_cell_t want)
{
  (void)w;
  return ogm_cell_state((uint16_t)col, (uint16_t)row) == want;
}

static pose_t deskew_pose;

static int deskew_pose_at(uint32_t stamp_ms, pose_t *out)
{
  if (stamp_ms != deskew_pose.stamp_ms || out == NULL) { return 0; }
  *out = deskew_pose;
  return 1;
}

/* Window used by most tests: 80 x 80 cells at 50 mm starting at the origin. */
static void window_default(ogm_config_t *cfg)
{
  cfg->window.min_x_mm = 0;
  cfg->window.min_y_mm = 0;
  cfg->window.cols = OGM_MAX_COLS;
  cfg->window.rows = OGM_MAX_ROWS;
  cfg->lidar_cw = 1U;
}

/* -------------------------------------------------------------------------- */
/* lifecycle                                                                  */
/* -------------------------------------------------------------------------- */
static void test_lifecycle(void)
{
  ogm_config_t cfg;
  ogm_window_t w;
  ogm_stats_t  st;
  pose_t       p;
  uint16_t     dist[BINS];
  uint32_t     age[BINS];
  uint8_t      has[BINS];

  ogm_init();
  check(ogm_valid() == 0U, "init leaves the map unconfigured");
  check(ogm_stream_armed() == 0U, "init leaves the stream off");
  ogm_stream_arm(1U);
  check(ogm_stream_armed() == 1U, "the stream gate can be armed independently");
  ogm_stream_arm(0U);
  check(ogm_stream_armed() == 0U, "the stream gate can be disarmed");

  window_default(&cfg);
  check(ogm_begin(NULL) == -1, "NULL config rejected");

  cfg.window.cols = 0U;
  check(ogm_begin(&cfg) == -3, "0 columns rejected");
  cfg.window.cols = (uint16_t)(OGM_MAX_COLS + 1U);
  check(ogm_begin(&cfg) == -3, "window wider than capacity rejected");
  window_default(&cfg);
  cfg.window.min_x_mm = -2000000;
  check(ogm_begin(&cfg) == -2, "absurd window origin rejected");
  window_default(&cfg);

  check(ogm_begin(&cfg) == 0, "80x80 window accepted");
  check(ogm_valid() == 1U, "window is now valid");
  w = *ogm_get_window();
  check((w.cols == OGM_MAX_COLS) && (w.rows == OGM_MAX_ROWS), "window size stored");

  /* One hit at (40, 40) -> (40, 50): cell 50 on column 40 must be occupied. */
  scan_clear(dist, age, has);
  scan_ray(dist, age, has, 0U, 500U);
  p = pose_at(2025.0f, 2025.0f, 90.0f);
  {
    /* heading 90 = +y.  Put the robot so that (40,40) is its cell: x = 2025,
     * y = 2025 -> cell (40,40).  A 500 mm ray forward ends at y = 2525 ->
     * cell row 50. */
    ogm_update(&p, dist, age, has, 0U);
  }
  check(cell_is(&w, 40, 50, OGM_OCCUPIED), "one forward ray marks its endpoint occupied");
  check(ogm_logodds(40U, 45U) == OGM_L_FREE,
        "cells before the endpoint get one l_free (-0.4)");
  check(cell_is(&w, 40, 45, OGM_UNKNOWN), "one l_free is not yet p<=0.35");
  check(cell_is(&w, 40, 51, OGM_UNKNOWN), "cells past the endpoint stay unknown");

  /* A second identical scan is what makes the traversed cells FREE. */
  ogm_update(&p, dist, age, has, 0U);
  check(cell_is(&w, 40, 45, OGM_FREE), "two traversals make a cell free");

  ogm_get_stats(&st);
  check(st.valid == 1U, "stats say the map is valid");
  check(st.updates == 2U, "two integrated updates counted");
  check(st.rays == 2U, "two integrated rays counted");
  check(st.skipped_stale == 2U * (BINS - 1U), "the other 359 stale bins are counted");

  /* Same window again: the map must survive (Exit -> Start relies on it). */
  check(ogm_begin(&cfg) == 0, "re-begin with the same window accepted");
  check(cell_is(&w, 40, 50, OGM_OCCUPIED), "same window keeps the map");
  ogm_get_stats(&st);
  check(st.updates == 2U, "counters survive a re-begin too");

  /* A moved window means the cells describe other places: clear. */
  cfg.window.min_x_mm = -1000;
  check(ogm_begin(&cfg) == 0, "moved window accepted");
  check(cell_is(&w, 40, 50, OGM_UNKNOWN), "a moved window starts empty");

  /* forget() clears but keeps the window. */
  scan_clear(dist, age, has);
  scan_ray(dist, age, has, 0U, 500U);
  p = pose_at(2025.0f, 2025.0f, 90.0f);
  ogm_update(&p, dist, age, has, 0U);
  check(ogm_valid() == 1U, "map valid before forget");
  ogm_forget();
  check(ogm_valid() == 1U, "forget keeps the window configured");
  check(cell_is(&w, 40, 50, OGM_UNKNOWN), "forget clears the cells");
  ogm_get_stats(&st);
  check(st.rays == 0U, "forget clears the ray counter");
  check(ogm_version() == 0U, "forget resets the version");
}

/* -------------------------------------------------------------------------- */
/* one ray, handedness, saturation, policies                                  */
/* -------------------------------------------------------------------------- */
static void test_single_ray(void)
{
  ogm_config_t cfg;
  ogm_window_t w;
  ogm_stats_t  st;
  pose_t       p;
  uint16_t     dist[BINS];
  uint32_t     age[BINS];
  uint8_t      has[BINS];

  /* Clockwise: bin 90 is 90 deg to the RIGHT of forward (+y -> +x). */
  ogm_init();
  window_default(&cfg);   /* lidar_cw = 1 */
  (void)ogm_begin(&cfg);
  scan_clear(dist, age, has);
  scan_ray(dist, age, has, 90U, 1000U);
  p = pose_at(2000.0f, 1000.0f, 90.0f);   /* cell (40, 20) */
  ogm_update(&p, dist, age, has, 0U);
  check(cell_is(&w, 60, 20, OGM_OCCUPIED), "CW: bin 90 points +x (right)");
  check(ogm_logodds(50U, 20U) == OGM_L_FREE, "CW: the ray's path gets l_free");
  check(cell_is(&w, 20, 20, OGM_UNKNOWN), "CW: nothing behind the car");

  /* Counter-clockwise: bin 180 is 180 deg from forward (+y -> -y). */
  ogm_init();
  window_default(&cfg);
  cfg.lidar_cw = 0U;
  (void)ogm_begin(&cfg);
  scan_clear(dist, age, has);
  scan_ray(dist, age, has, 180U, 1000U);
  p = pose_at(2000.0f, 2000.0f, 90.0f);   /* cell (40, 40) */
  ogm_update(&p, dist, age, has, 0U);
  check(cell_is(&w, 40, 20, OGM_OCCUPIED), "CCW: bin 180 points -y (left)");
  check(ogm_logodds(40U, 30U) == OGM_L_FREE, "CCW: the ray's path gets l_free");

  /* Saturation: 20 hits cannot exceed +4.0, 30 frees cannot go below -4.0. */
  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  scan_clear(dist, age, has);
  scan_ray(dist, age, has, 0U, 500U);
  p = pose_at(2000.0f, 2000.0f, 90.0f);
  {
    int i;

    for (i = 0; i < 20; i++)
    {
      ogm_update(&p, dist, age, has, 0U);
    }
  }
  check(ogm_logodds(40U, 50U) == OGM_L_MAX, "log-odds saturate at +4.0");
  check(ogm_logodds(40U, 45U) == OGM_L_MIN, "free space saturates at -4.0");
  check(ogm_logodds(40U, 51U) == 0, "an untouched cell stays at 0");

  /* No echo provides no evidence anywhere along the ray. */
  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  scan_clear(dist, age, has);
  age[0] = 0U;
  p = pose_at(1000.0f, 500.0f, 90.0f);
  ogm_update(&p, dist, age, has, 0U);
  check(ogm_logodds(20U, 60U) == 0, "no echo leaves space unknown");
  check(ogm_version() == 0U, "no echo adds no map evidence");

  /* A rejected return must leave the existing wall and cells behind it alone. */
  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  scan_clear(dist, age, has);
  scan_ray(dist, age, has, 0U, 500U);
  p = pose_at(2000.0f, 2000.0f, 90.0f);
  ogm_update(&p, dist, age, has, 0U);
  dist[0] = 0U;
  has[0] = SCAN_DISCARDED;
  ogm_update(&p, dist, age, has, 0U);
  ogm_get_stats(&st);
  check(st.skipped_invalid == 1U, "discarded returns are counted");
  check(ogm_logodds(40U, 50U) == OGM_L_OCC, "discarded return leaves wall unchanged");
  check(ogm_logodds(40U, 51U) == 0, "discarded return does not free space behind wall");

  /* Own body: a 100 mm return is dropped, not painted. */
  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  scan_clear(dist, age, has);
  scan_ray(dist, age, has, 0U, 100U);
  p = pose_at(2000.0f, 2000.0f, 90.0f);
  ogm_update(&p, dist, age, has, 0U);
  ogm_get_stats(&st);
  check(st.skipped_self == 1U, "a 100 mm return is counted as self");
  check(st.rays == 0U, "a self return integrates nothing");
  check(ogm_logodds(40U, 40U) == 0, "a self return does not even free the origin");
  check(ogm_logodds(40U, 42U) == 0, "a self return does not paint a fake obstacle");

  /* Stale evidence is ignored. */
  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  scan_clear(dist, age, has);
  dist[0] = 500U;
  age[0] = OGM_STALE_MS + 1U;
  has[0] = 1U;
  p = pose_at(2000.0f, 2000.0f, 90.0f);
  ogm_update(&p, dist, age, has, 0U);
  ogm_get_stats(&st);
  check(st.skipped_stale == BINS, "evidence older than OGM_STALE_MS is ignored");
  check(ogm_logodds(40U, 50U) == 0, "a stale ray paints nothing");

  /* A robot outside the window learns nothing (and is counted). */
  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  scan_clear(dist, age, has);
  scan_ray(dist, age, has, 0U, 500U);
  p = pose_at(-500.0f, -500.0f, 90.0f);
  ogm_update(&p, dist, age, has, 0U);
  ogm_get_stats(&st);
  check(st.skipped_invalid == 1U, "a pose outside the window is counted");
  check(st.updates == 0U, "a pose outside the window integrates nothing");

  /* pose->valid is the boot guard. */
  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  p = pose_at(2000.0f, 2000.0f, 90.0f);
  p.valid = 0U;
  ogm_update(&p, dist, age, has, 0U);
  ogm_get_stats(&st);
  check(st.updates == 0U, "an invalid pose is ignored");
}

/* -------------------------------------------------------------------------- */
/* log-odds thresholds                                                        */
/* -------------------------------------------------------------------------- */
static void test_thresholds(void)
{
  ogm_config_t cfg;
  ogm_window_t w;
  pose_t       p;
  uint16_t     dist[BINS];
  uint32_t     age[BINS];
  uint8_t      has[BINS];

  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  p = pose_at(2000.0f, 2000.0f, 90.0f);

  /* One hit: +17 >= +13 -> occupied immediately (p = 0.76). */
  scan_clear(dist, age, has);
  scan_ray(dist, age, has, 0U, 500U);
  ogm_update(&p, dist, age, has, 0U);
  check(cell_is(&w, 40, 50, OGM_OCCUPIED), "one hit is already occupied (p>=0.65)");
  check(ogm_logodds(40U, 50U) == OGM_L_OCC, "one hit adds exactly +0.85");
  check(ogm_logodds(40U, 49U) == 0, "the approach cell beside a hit stays unchanged");

  /* One free traversal: -8 -> p = 0.40, still NOT free (needs -13). */
  check(cell_is(&w, 40, 45, OGM_UNKNOWN), "one free traversal is not yet free");
  /* Two: -16 -> p = 0.18 -> free. */
  ogm_update(&p, dist, age, has, 0U);
  check(cell_is(&w, 40, 45, OGM_FREE), "two free traversals are free");

  /* Five clear traversals leave two previous hits unknown. Six confirm free. */
  scan_clear(dist, age, has);
  {
    /* Put the robot on the other side of (40,50) so the ray crosses it, but
     * aim it away so the endpoint is somewhere else. */
    pose_t q = pose_at(2000.0f, 3000.0f, 90.0f);   /* cell (40, 60) */
    uint16_t d2[BINS];
    uint32_t a2[BINS];
    uint8_t  h2[BINS];

    scan_clear(d2, a2, h2);
    scan_ray(d2, a2, h2, 180U, 1500U);            /* -y, straight down */
    {
      int k;

      for (k = 0; k < 5; k++)
      {
        ogm_update(&q, d2, a2, h2, 0U);
      }
    }
    check(cell_is(&w, 40, 50, OGM_UNKNOWN), "five traversals do not clear two hits");
    ogm_update(&q, d2, a2, h2, 0U);
  }
  check(cell_is(&w, 40, 50, OGM_FREE), "six clear traversals confirm an opening after two hits");

  /* Thresholds are not magic numbers: compare against the probability that
   * the log-odds value represents. */
  {
    float p_occ = 1.0f / (1.0f + expf(-((float)OGM_OCC_LOGODDS * 0.05f)));
    float p_free = 1.0f / (1.0f + expf(-((float)OGM_FREE_LOGODDS * 0.05f)));

    check(p_occ >= 0.65f, "occupied threshold really is p >= 0.65");
    check(p_free <= 0.35f, "free threshold really is p <= 0.35");
  }
}

/* -------------------------------------------------------------------------- */
/* synthetic box room: 360 perfect rays vs an analytic truth                  */
/* -------------------------------------------------------------------------- */
#define BOX_HALF_MM 1750.0f

static float ray_box_distance(float deg)
{
  float rad = deg * 3.14159265358979f / 180.0f;
  float dx = cosf(rad);
  float dy = sinf(rad);
  float tx = (fabsf(dx) < 1e-6f) ? 1e9f : (BOX_HALF_MM / fabsf(dx));
  float ty = (fabsf(dy) < 1e-6f) ? 1e9f : (BOX_HALF_MM / fabsf(dy));

  return (tx < ty) ? tx : ty;
}

static void test_box_room(void)
{
  ogm_config_t cfg;
  pose_t       p;
  uint16_t     dist[BINS];
  uint32_t     age[BINS];
  uint8_t      has[BINS];
  int          col;
  int          row;
  int          occupied = 0;
  int          free_cells = 0;
  int          unknown_inside = 0;
  int          bad_occupied = 0;
  int          bad_free = 0;
  int          wall_cells[4] = { 0, 0, 0, 0 };   /* N, E, S, W bands */

  ogm_init();
  window_default(&cfg);
  cfg.window.min_x_mm = -2000;
  cfg.window.min_y_mm = -2000;
  (void)ogm_begin(&cfg);

  p = pose_at(0.0f, 0.0f, 90.0f);   /* centre, forward +y */
  scan_clear(dist, age, has);
  {
    uint16_t b;

    for (b = 0U; b < BINS; b++)
    {
      /* CW mounting: bearing = heading - b = 90 - b. */
      float deg = 90.0f - (float)b;
      uint16_t mm = (uint16_t)lroundf(ray_box_distance(deg));

      dist[b] = mm;
      age[b] = 0U;
      has[b] = 1U;
    }
  }
  ogm_update(&p, dist, age, has, 0U);
  /* One revolution gives every traversed cell l_free once (p = 0.40); the
   * reference simulation's "free" needs p <= 0.35, i.e. two traversals.  The
   * acceptance test is therefore the map after TWO scans, which is also what
   * the moving car produces in 200 ms. */
  ogm_update(&p, dist, age, has, 0U);

  for (row = 0; row < (int)OGM_MAX_ROWS; row++)
  {
    for (col = 0; col < (int)OGM_MAX_COLS; col++)
    {
      float x = -2000.0f + ((float)col + 0.5f) * (float)OGM_RES_MM;
      float y = -2000.0f + ((float)row + 0.5f) * (float)OGM_RES_MM;
      float m = (fabsf(x) > fabsf(y)) ? fabsf(x) : fabsf(y);
      ogm_cell_t s = ogm_cell_state((uint16_t)col, (uint16_t)row);

      if (s == OGM_OCCUPIED)
      {
        occupied++;
        /* The truth: the wall is the plane at +-1750, so an occupied cell must
         * be within one 50 mm cell of it.  Anything deeper inside is a phantom. */
        if (m < BOX_HALF_MM - 1.5f * (float)OGM_RES_MM)
        {
          bad_occupied++;
        }
        if (fabsf(y) > BOX_HALF_MM - 60.0f)
        {
          wall_cells[(y > 0.0f) ? 0 : 2]++;
        }
        if (fabsf(x) > BOX_HALF_MM - 60.0f)
        {
          wall_cells[(x > 0.0f) ? 1 : 3]++;
        }
      }
      else if (s == OGM_FREE)
      {
        free_cells++;
        /* Free space must really be inside the room. */
        if (m > BOX_HALF_MM)
        {
          bad_free++;
        }
      }
      else if (m + 2.0f * (float)OGM_RES_MM < BOX_HALF_MM)
      {
        unknown_inside++;
      }
    }
  }

  printf("box room: occupied=%d free=%d unknown_inside=%d walls=%d/%d/%d/%d\n",
         occupied, free_cells, unknown_inside,
         wall_cells[0], wall_cells[1], wall_cells[2], wall_cells[3]);

  check(bad_occupied == 0, "no occupied cell is further than 1.5 cells from a wall");
  check(bad_free == 0, "no free cell lies outside the room");
  /* The free-space rays are traced from the CENTRE of the origin cell, while the
   * beam starts at the robot's true position inside it (a half-cell offset at
   * most).  On a perfect 45-degree synthetic scan that offset leaves a one-cell
   * stripe unknown along the exact diagonals - the same artefact the reference
   * simulation's Bresenham has.  Real scans dither, and the car moves, which
   * fills it; for planning an unknown cell is traversable at a higher cost, so
   * this is a coverage statistic, not a correctness one.  Bound it, do not hide
   * it. */
  check(unknown_inside <= 40, "at most 0.5% of the interior is left unknown");
  check(wall_cells[0] > 50, "the north wall was found");
  check(wall_cells[1] > 50, "the east wall was found");
  check(wall_cells[2] > 50, "the south wall was found");
  check(wall_cells[3] > 50, "the west wall was found");

  /* The centre cell and the cells around it must be free, not occupied: the
   * robot's own footprint is inside OGM_SELF_RANGE_MM and is never painted. */
  {
    uint16_t c;
    uint16_t r;

    (void)ogm_world_to_cell(0.0f, 0.0f, &c, &r);
    check(cell_is(NULL, c, r, OGM_FREE), "the cell under the robot is free");
    check(cell_is(NULL, c, (uint16_t)(r + 1), OGM_FREE), "100 mm ahead is free");
  }

  /* A second scan of the same room must not flip a cell between free and
   * occupied; it may only add evidence (unknown -> known). */
  {
    static uint8_t before[OGM_MAX_ROWS][OGM_MAX_COLS];
    int flips = 0;
    int known_before = 0;
    int known_after = 0;
    ogm_stats_t st1;

    for (row = 0; row < (int)OGM_MAX_ROWS; row++)
    {
      for (col = 0; col < (int)OGM_MAX_COLS; col++)
      {
        before[row][col] = (uint8_t)ogm_cell_state((uint16_t)col, (uint16_t)row);
        if (before[row][col] != (uint8_t)OGM_UNKNOWN)
        {
          known_before++;
        }
      }
    }

    ogm_update(&p, dist, age, has, 0U);
    ogm_get_stats(&st1);

    for (row = 0; row < (int)OGM_MAX_ROWS; row++)
    {
      for (col = 0; col < (int)OGM_MAX_COLS; col++)
      {
        ogm_cell_t now = ogm_cell_state((uint16_t)col, (uint16_t)row);

        if (now != (ogm_cell_t)before[row][col])
        {
          if (((now == OGM_OCCUPIED) && (before[row][col] == (uint8_t)OGM_FREE)) ||
              ((now == OGM_FREE) && (before[row][col] == (uint8_t)OGM_OCCUPIED)))
          {
            flips++;
          }
        }
        if (now != OGM_UNKNOWN)
        {
          known_after++;
        }
      }
    }
    check(flips == 0, "a repeated scan never flips free<->occupied");
    check(known_after >= known_before, "a repeated scan never loses knowledge");
    check(st1.known >= (uint32_t)known_before, "stats know-count is consistent");
  }
}

/* Four 90-ray slices must add up to exactly the same grid as one 360-ray
 * update: the firmware uses the sliced form so a block never pays the full
 * sweep, and the map must not depend on the slicing. */
static void test_sliced(void)
{
  ogm_config_t cfg;
  ogm_stats_t  stats;
  pose_t       p;
  uint16_t     dist[BINS];
  uint32_t     age[BINS];
  uint8_t      has[BINS];
  static int8_t full[OGM_MAX_ROWS][OGM_MAX_COLS];
  int          b;
  int          c;
  int          r;
  int          same = 1;

  (void)memset(dist, 0, sizeof(dist));
  (void)memset(age, 0, sizeof(age));
  (void)memset(has, 0, sizeof(has));
  for (b = 0; b < (int)BINS; b++)
  {
    dist[b] = (uint16_t)(800 + ((b * 37) % 2200));
    has[b] = 1U;
  }
  p = pose_at(2025.0f, 2025.0f, 37.0f);

  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  ogm_update(&p, dist, age, has, 0U);
  for (r = 0; r < (int)OGM_MAX_ROWS; r++)
  {
    for (c = 0; c < (int)OGM_MAX_COLS; c++)
    {
      full[r][c] = ogm_logodds((uint16_t)c, (uint16_t)r);
    }
  }

  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  for (b = 0; b < 4; b++)
  {
    ogm_update_sliced(&p, dist, age, has, 100U, (uint8_t)b, 4U);
  }
  for (r = 0; r < (int)OGM_MAX_ROWS; r++)
  {
    for (c = 0; c < (int)OGM_MAX_COLS; c++)
    {
      if (ogm_logodds((uint16_t)c, (uint16_t)r) != full[r][c])
      {
        same = 0;
      }
    }
  }
  check(same == 1, "four 90-ray slices equal one 360-ray update");
  ogm_get_stats(&stats);
  check(stats.rays == 360U, "one sweep contributes 360 rays");
  for (b = 0; b < (int)BINS; b++)
  {
    age[b] = 50U;
  }
  ogm_update_sliced(&p, dist, age, has, 150U, 0U, 4U);
  ogm_get_stats(&stats);
  check(stats.rays == 360U, "the same rolling bins at a later tick are deduplicated");
  ogm_update_sliced(&p, dist, age, has, 151U, 0U, 4U);
  ogm_get_stats(&stats);
  check(stats.rays == 450U, "a new timestamp contributes fresh evidence");
  age[0] = 0U;

  /* A slice index beyond the slice count wraps instead of reading out of range. */
  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  ogm_update_sliced(&p, dist, age, has, 100U, 9U, 4U);
  check(ogm_version() != 0U, "an out-of-range slice number wraps and still updates");
}

/* A rolling scan sees the same static east wall while the car turns 8 degrees
 * in place. Mapping all returns from the newest pose shifts the wall endpoints
 * sideways. Acquisition-pose mapping keeps them on the physical wall. */
static void test_sliced_deskewed(void)
{
  ogm_config_t cfg;
  pose_t current;
  uint16_t dist[BINS];
  uint32_t age[BINS];
  uint8_t has[BINS];
  uint16_t true_col, true_row;
  uint16_t shifted_col, shifted_row;

  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  scan_clear(dist, age, has);
  deskew_pose = pose_at(1000.0f, 1000.0f, 90.0f);
  deskew_pose.stamp_ms = 1000U;
  deskew_pose.heading_src = 0U;
  current = pose_at(1000.0f, 1000.0f, 82.0f);
  current.stamp_ms = 1100U;
  current.heading_src = 0U;

  for (uint16_t b = 87U; b <= 93U; b++)
  {
    float angle = (90.0f - (float)b) * 0.01745329252f;
    float distance = (3500.0f - deskew_pose.x_mm) / cosf(angle);
    dist[b] = (uint16_t)lroundf(distance);
    age[b] = 100U;
    has[b] = SCAN_RETURN;
  }
  for (uint8_t slice = 0U; slice < 4U; slice++)
  {
    ogm_update_sliced_deskewed(&current, dist, age, has, 1100U, slice, 4U,
                               deskew_pose_at);
  }
  check(ogm_world_to_cell(3500.0f, 1000.0f, &true_col, &true_row) &&
        ogm_cell_state(true_col, true_row) == OGM_OCCUPIED,
        "deskewed turning scan places the return on the static wall");
  check(ogm_world_to_cell(3475.0f, 652.0f, &shifted_col, &shifted_row) &&
        ogm_cell_state(shifted_col, shifted_row) == OGM_UNKNOWN,
        "deskewing leaves the turn-induced false wall location unknown");

  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  ogm_update(&current, dist, age, has, 1100U);
  check(ogm_world_to_cell(3500.0f, 1000.0f, &true_col, &true_row) &&
        ogm_cell_state(true_col, true_row) == OGM_UNKNOWN,
        "current-pose projection misses the wall at its true location");
  check(ogm_world_to_cell(3475.0f, 652.0f, &shifted_col, &shifted_row) &&
        ogm_cell_state(shifted_col, shifted_row) == OGM_OCCUPIED,
        "current-pose projection reproduces the turn-shifted return");

  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  deskew_pose.stamp_ms = 700U;   /* unavailable history must add no map evidence */
  ogm_update_sliced_deskewed(&current, dist, age, has, 1100U, 1U, 4U,
                             deskew_pose_at);
  check(ogm_version() == 0U, "missing acquisition pose adds neither hit nor free evidence");
}

/* -------------------------------------------------------------------------- */
/* export                                                                     */
/* -------------------------------------------------------------------------- */
typedef struct
{
  char   buf[40000];
  size_t len;
} sink_t;

static void sink_write(void *ctx, const char *text)
{
  sink_t *s = (sink_t *)ctx;

  while ((*text != '\0') && (s->len < (sizeof(s->buf) - 1U)))
  {
    s->buf[s->len] = *text;
    s->len++;
    text++;
  }
  s->buf[s->len] = '\0';
}

/* Minimal P2 reader: skips '#' comment lines, then reads the two dimensions,
 * the max value and every sample.  Returns the sample count, or -1. */
static int pgm_parse(const char *text, int *out_w, int *out_h, int *out_max,
                     int *samples, int cap)
{
  const char *q = text;
  int n = 0;

  if (strncmp(q, "P2", 2) != 0)
  {
    return -1;
  }
  q += 2;

  /* magic, then dimensions, then max */
  {
    int got = 0;

    while (got < 3)
    {
      while ((*q == ' ') || (*q == '\t') || (*q == '\r') || (*q == '\n'))
      {
        q++;
      }
      if (*q == '#')
      {
        while ((*q != '\0') && (*q != '\n'))
        {
          q++;
        }
        continue;
      }
      {
        char *end;
        long v = strtol(q, &end, 10);

        if (end == q)
        {
          return -1;
        }
        if (got == 0)
        {
          *out_w = (int)v;
        }
        else if (got == 1)
        {
          *out_h = (int)v;
        }
        else
        {
          *out_max = (int)v;
        }
        got++;
        q = end;
      }
    }
  }

  while (n < cap)
  {
    char *end;
    long v;

    while ((*q == ' ') || (*q == '\t') || (*q == '\r') || (*q == '\n'))
    {
      q++;
    }
    if (*q == '\0')
    {
      break;
    }
    if (*q == '#')
    {
      while ((*q != '\0') && (*q != '\n'))
      {
        q++;
      }
      continue;
    }
    v = strtol(q, &end, 10);
    if (end == q)
    {
      break;
    }
    samples[n] = (int)v;
    n++;
    q = end;
  }
  return n;
}

static void test_export(void)
{
  ogm_config_t cfg;
  pose_t       p;
  uint16_t     dist[BINS];
  uint32_t     age[BINS];
  uint8_t      has[BINS];
  sink_t       sink;
  static int   samples[OGM_MAX_COLS * OGM_MAX_ROWS];
  int          w = 0;
  int          h = 0;
  int          maxv = 0;
  int          count = 0;

  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);

  /* One ray straight ahead from (525, 525) -> an occupied cell at (10, 50). */
  scan_clear(dist, age, has);
  scan_ray(dist, age, has, 0U, 2000U);
  p = pose_at(525.0f, 525.0f, 90.0f);   /* cell (10, 10) */
  ogm_update(&p, dist, age, has, 0U);
  ogm_update(&p, dist, age, has, 0U);   /* two traversals -> p <= 0.35 */

  (void)memset(&sink, 0, sizeof(sink));
  check(ogm_export_pgm(sink_write, &sink) == 0, "PGM export succeeds");
  check(strncmp(sink.buf, "P2\n", 3) == 0, "PGM starts with the P2 magic");

  count = pgm_parse(sink.buf, &w, &h, &maxv, samples,
                    (int)(OGM_MAX_COLS * OGM_MAX_ROWS));
  check(count == (int)(OGM_MAX_COLS * OGM_MAX_ROWS), "PGM has one sample per cell");
  check((w == (int)OGM_MAX_COLS) && (h == (int)OGM_MAX_ROWS), "PGM dimensions are the window");
  check(maxv == 255, "PGM max value is 255");
  check(samples[0] == 205, "PGM north-west corner is unknown (205)");

  /* Orientation: the occupied cell is at pose y=2525, i.e. row 50; the image
   * row is rows-1-50 = 29.  PGM row 0 is the north edge. */
  {
    int image_row = (int)(OGM_MAX_ROWS - 1U) - 50;
    int image_col = 10;

    check(samples[image_row * (int)OGM_MAX_COLS + image_col] == 0,
          "PGM north-up orientation and 0=occupied convention");
    /* The same cell in the ASCII map, which also prints north first. */
  }

  (void)memset(&sink, 0, sizeof(sink));
  check(ogm_export_ascii(sink_write, &sink, 1U) == 0, "ASCII export succeeds");
  check(strstr(sink.buf, "# OGM 80x80") != NULL, "ASCII header names the window");
  check(strchr(sink.buf, '#') != NULL, "ASCII map has an occupied cell");
  check(strchr(sink.buf, '.') != NULL, "ASCII map has free cells");
  check(ogm_export_ascii(sink_write, &sink, 0U) == 0, "ASCII step 0 is clamped, not refused");
}

/* -------------------------------------------------------------------------- */
/* queries                                                                    */
/* -------------------------------------------------------------------------- */
static void test_queries(void)
{
  ogm_config_t cfg;
  ogm_window_t w;
  uint16_t     col = 0xFFFFU;
  uint16_t     row = 0xFFFFU;

  ogm_init();
  window_default(&cfg);
  (void)ogm_begin(&cfg);
  w = *ogm_get_window();

  check(ogm_world_to_cell(0.0f, 0.0f, &col, &row) == 1U, "corner (0,0) maps");
  check((col == 0U) && (row == 0U), "corner (0,0) is cell (0,0)");
  check(ogm_world_to_cell(49.9f, 49.9f, &col, &row) == 1U, "inside the first cell");
  check((col == 0U) && (row == 0U), "49.9 mm is still column 0");
  check(ogm_world_to_cell(50.0f, 50.0f, &col, &row) == 1U, "50 mm is the next cell");
  check((col == 1U) && (row == 1U), "50 mm maps to cell (1,1)");
  check(ogm_world_to_cell(-1.0f, 0.0f, &col, &row) == 0U, "-1 mm is outside");
  check(ogm_world_to_cell(4000.0f, 0.0f, &col, &row) == 0U, "past the last column is outside");

  check(ogm_is_free(100.0f, 100.0f) == 0U, "an unknown cell is not free");

  /* clearance: paint an occupied cell at (10,10) using a ray, then ask around. */
  {
    pose_t   p = pose_at(10.0f * 50.0f + 25.0f, 10.0f * 50.0f + 25.0f, 90.0f);
    uint16_t dist[BINS];
    uint32_t age[BINS];
    uint8_t  has[BINS];

    scan_clear(dist, age, has);
    scan_ray(dist, age, has, 0U, 50U);
    /* 50 mm is inside OGM_SELF_RANGE_MM, so use 200 mm and put the hit two
     * cells away. */
    dist[0] = 200U;
    ogm_update(&p, dist, age, has, 0U);
    check(cell_is(&w, 10, 14, OGM_OCCUPIED), "clearance fixture: hit at +4 rows");
    check(ogm_clearance_cells(10U, 10U, 10U) == 4U, "clearance is 4 cells");
    check(ogm_clearance_cells(70U, 70U, 10U) == 10U, "nothing near -> max_cells");
  }
}

/* -------------------------------------------------------------------------- */
int main(void)
{
  test_lifecycle();
  test_single_ray();
  test_thresholds();
  test_box_room();
  test_sliced();
  test_sliced_deskewed();
  test_export();
  test_queries();

  printf("\nPASS: %d checks, %d failures\n", checks, failures);
  return (failures == 0) ? 0 : 1;
}
