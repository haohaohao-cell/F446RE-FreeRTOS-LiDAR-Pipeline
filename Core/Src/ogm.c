/* -----------------------------------------------------------------------------
 * ogm.c - 50 mm log-odds occupancy grid.  See ogm.h for the contract.
 *
 * EVERYTHING HERE IS INTEGER.  The F446 has a single-precision FPU and a
 * 168 MHz core; the only floats in this file are the pose inputs and the one
 * floor() per queried point.  The per-ray trigonometry uses a 1-degree Q15
 * sine table with linear interpolation, because 720 libm calls per DMA block
 * (24 blocks/s) would cost more than the rest of the mapping put together:
 * 1 degree of quantisation at 4 m would be 70 mm, i.e. more than one cell, so
 * the table is interpolated to 0.01 degree instead of rounded.
 *
 * Each measured return adds occupancy at its endpoint and free evidence
 * before the endpoint margin. Empty and rejected beams add no evidence.
 * -------------------------------------------------------------------------- */

#include "ogm.h"
#include "sensor_filter.h"

#include <math.h>
#include <string.h>

/* Planner hot path (every scan + every re-plan): optimised even in the -O0
 * Debug build.  Breakpoints in this file may skip lines. */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O2")
#endif
/* ========================================================================== */
/* State                                                                      */
/* ========================================================================== */
static int8_t       s_grid[OGM_MAX_ROWS][OGM_MAX_COLS];
/* Keep attributable endpoint evidence apart from ordinary log-odds.
 * Sparse records are indexed by cell in a small bounded table. */
#define OGM_OWNED_HITS 512U
typedef struct { uint16_t cell, owner; } ogm_owned_hit_t;
static uint8_t s_owned_cells[OGM_MAX_ROWS][(OGM_MAX_COLS + 7U) / 8U];
static ogm_owned_hit_t s_owned[OGM_OWNED_HITS];
static uint32_t     s_integrated_stamp[360];
static ogm_window_t s_win;
static ogm_stats_t  s_stats;      /* counters only; occupied/free are computed  */
static uint8_t      s_cw;
static uint8_t      s_stream;     /* maze run asked for updates (not the guard) */

/* ========================================================================== */
/* Small helpers                                                              */
/* ========================================================================== */
static uint8_t ogm_cell_in_window(int32_t col, int32_t row)
{
  return ((col >= 0) && (row >= 0) &&
          (col < (int32_t)s_win.cols) && (row < (int32_t)s_win.rows)) ? 1U : 0U;
}

/* -------------------------------------------------------------------------- */
/* Q15 sine at exactly `deg` degrees, using a 0..90 degree table and symmetry. */
/* -------------------------------------------------------------------------- */
static const int16_t s_sin_q15[91] = {
       0,    572,   1144,   1715,   2286,   2856,
    3425,   3993,   4560,   5126,   5690,   6252,
    6813,   7371,   7927,   8481,   9032,   9580,
   10126,  10668,  11207,  11743,  12275,  12803,
   13328,  13848,  14364,  14876,  15383,  15886,
   16383,  16876,  17364,  17846,  18323,  18794,
   19260,  19720,  20173,  20621,  21062,  21497,
   21925,  22347,  22762,  23170,  23571,  23964,
   24351,  24730,  25101,  25465,  25821,  26169,
   26509,  26841,  27165,  27481,  27788,  28087,
   28377,  28659,  28932,  29196,  29451,  29697,
   29934,  30162,  30381,  30591,  30791,  30982,
   31163,  31335,  31498,  31650,  31794,  31927,
   32051,  32165,  32269,  32364,  32448,  32523,
   32587,  32642,  32687,  32722,  32747,  32762,
   32767
};

static int32_t ogm_sin_deg_q15(int32_t deg)
{
  int32_t d = deg;

  /* The callers only pass -269..449, so one correction is enough; `% 360`
   * here was two hardware divisions per ray for no reason. */
  if (d >= 360)
  {
    d -= 360;
  }
  if (d < 0)
  {
    d += 360;
  }
  if (d <= 90)
  {
    return (int32_t)s_sin_q15[d];
  }
  if (d <= 180)
  {
    return (int32_t)s_sin_q15[180 - d];
  }
  if (d <= 270)
  {
    return -(int32_t)s_sin_q15[d - 180];
  }
  return -(int32_t)s_sin_q15[360 - d];
}

/* Sine/cosine at `milli` hundredths of a degree (0 <= milli < 36000). */
static int32_t ogm_sin_milli_q15(int32_t milli)
{
  int32_t deg;
  int32_t frac;
  int32_t s0;
  int32_t s1;

  deg = milli / 100;
  frac = milli % 100;
  s0 = ogm_sin_deg_q15(deg);
  s1 = ogm_sin_deg_q15(deg + 1);
  return s0 + (((s1 - s0) * frac) / 100);
}

static int32_t ogm_cos_milli_q15(int32_t milli)
{
  int32_t m = milli + 9000;

  if (m >= 36000)
  {
    m -= 36000;
  }
  return ogm_sin_milli_q15(m);
}

static int32_t ogm_floor_cell(int32_t mm, int32_t min_mm)
{
  int32_t rel = mm - min_mm;

  if (rel >= 0)
  {
    return rel / (int32_t)OGM_RES_MM;
  }
  return -(((-rel) + (int32_t)OGM_RES_MM - 1) / (int32_t)OGM_RES_MM);
}

/* Q15 multiply.  |a*b| <= 32767^2 = 1.07e9, which fits int32; the two products
 * in the angle-addition sum are bounded by 32767^2 as well (they equal
 * sin(a+b)*32767^2), so no 64-bit arithmetic is needed - important on an M4,
 * where int64 division is a library call. */
static int32_t ogm_mul_q15(int32_t a, int32_t b)
{
  return (a * b) >> 15;
}

static int32_t ogm_offset_mm(int32_t mm, int32_t sin_q15)
{
  /* |mm| <= 4000 and |sin| <= 32767, so the product fits int32 with a factor 4
   * to spare.  ROUNDED division: truncation would shorten every 45/90 degree
   * ray by one count, which is one whole cell at 50 mm (/32768 * 500 = 499). */
  int32_t num = mm * sin_q15;

  return (num + ((num >= 0) ? 16384 : -16384)) / 32768;
}

static int8_t ogm_combined(uint16_t col, uint16_t row)
{
  int8_t base = s_grid[row][col];
  return (s_owned_cells[row][col >> 3] & (1U << (col & 7U))) && base < OGM_L_OCC ?
         OGM_L_OCC : base;
}

static void ogm_owned_mark(uint16_t cell)
{
  uint16_t row = cell / OGM_MAX_COLS, col = cell % OGM_MAX_COLS;
  s_owned_cells[row][col >> 3] |= (uint8_t)(1U << (col & 7U));
}

static void ogm_owned_rebuild(void)
{
  memset(s_owned_cells, 0, sizeof(s_owned_cells));
  for (unsigned i = 0; i < OGM_OWNED_HITS; i++)
  {
    if (s_owned[i].owner) { ogm_owned_mark(s_owned[i].cell); }
  }
}

/* ========================================================================== */
/* Lifecycle                                                                  */
/* ========================================================================== */
void ogm_init(void)
{
  (void)memset(s_grid, 0, sizeof(s_grid));
  (void)memset(s_owned, 0, sizeof(s_owned));
  (void)memset(s_owned_cells, 0, sizeof(s_owned_cells));
  (void)memset(s_integrated_stamp, 0, sizeof(s_integrated_stamp));
  (void)memset(&s_win, 0, sizeof(s_win));
  (void)memset(&s_stats, 0, sizeof(s_stats));
  s_cw = 1U;
  s_stream = 0U;
}

int ogm_begin(const ogm_config_t *cfg)
{
  if (cfg == NULL)
  {
    return -1;
  }
  if ((cfg->window.cols == 0U) || (cfg->window.rows == 0U) ||
      (cfg->window.cols > OGM_MAX_COLS) || (cfg->window.rows > OGM_MAX_ROWS))
  {
    return -3;
  }
  /* Reject a window that cannot be represented; 2^31 mm is 2000 km, so this is
   * really a "did the caller multiply by 1000 by mistake" check. */
  if ((cfg->window.min_x_mm < -1000000) || (cfg->window.min_x_mm > 1000000) ||
      (cfg->window.min_y_mm < -1000000) || (cfg->window.min_y_mm > 1000000))
  {
    return -2;
  }

  /* Same window: KEEP the cells.  This is what lets the return leg plan on the
   * outward leg's map (brief 5b).  Different window: the old cells describe
   * different places, so they are worthless. */
  if ((s_stats.valid == 0U) ||
      (cfg->window.min_x_mm != s_win.min_x_mm) ||
      (cfg->window.min_y_mm != s_win.min_y_mm) ||
      (cfg->window.cols != s_win.cols) ||
      (cfg->window.rows != s_win.rows))
  {
    (void)memset(s_grid, 0, sizeof(s_grid));
    (void)memset(s_owned, 0, sizeof(s_owned));
    (void)memset(s_owned_cells, 0, sizeof(s_owned_cells));
    (void)memset(s_integrated_stamp, 0, sizeof(s_integrated_stamp));
    s_stats.rays = 0U;
    s_stats.updates = 0U;
    s_stats.skipped_stale = 0U;
    s_stats.skipped_self = 0U;
    s_stats.skipped_invalid = 0U;
    s_stats.us_max = 0U;
    s_stats.version = 0U;
    s_stats.clipped = 0U;
  }

  s_win = cfg->window;
  s_cw = (cfg->lidar_cw != 0U) ? 1U : 0U;
  s_stats.cols = cfg->window.cols;
  s_stats.rows = cfg->window.rows;
  s_stats.valid = 1U;
  return 0;
}

void ogm_forget(void)
{
  (void)memset(s_grid, 0, sizeof(s_grid));
  (void)memset(s_owned, 0, sizeof(s_owned));
  (void)memset(s_owned_cells, 0, sizeof(s_owned_cells));
  (void)memset(s_integrated_stamp, 0, sizeof(s_integrated_stamp));
  s_stats.rays = 0U;
  s_stats.updates = 0U;
  s_stats.skipped_stale = 0U;
  s_stats.skipped_self = 0U;
  s_stats.skipped_invalid = 0U;
  s_stats.us_max = 0U;
  s_stats.version = 0U;
}

uint8_t ogm_valid(void)
{
  return s_stats.valid;
}

int ogm_export(ogm_image_t *im)
{
  if (!im || !s_stats.valid || !s_stats.version) return 0;
  im->cfg.window = s_win;
  im->cfg.lidar_cw = s_cw;
  im->version = s_stats.version;
  memcpy(im->cells, s_grid, sizeof(s_grid));
  return 1;
}

int ogm_restore(const ogm_image_t *im, const ogm_config_t *expected)
{
  if (!im || !expected || s_stream || !im->version ||
      memcmp(&im->cfg.window, &expected->window, sizeof(s_win)) ||
      im->cfg.lidar_cw != expected->lidar_cw || ogm_begin(expected)) return 0;
  memcpy(s_grid, im->cells, sizeof(s_grid));
  memset(s_owned, 0, sizeof(s_owned));
  ogm_owned_rebuild();
  memset(s_integrated_stamp, 0, sizeof(s_integrated_stamp)); /* new boot clock */
  s_stats.version = im->version;
  return 1;
}

void ogm_stream_arm(uint8_t on)
{
  s_stream = (on != 0U) ? 1U : 0U;
}

uint8_t ogm_stream_armed(void)
{
  return s_stream;
}

/* ========================================================================== */
/* Mapping                                                                    */
/* ========================================================================== */
/* Inline cell update.  At -O0 the previous per-cell function call dominated the
 * update (about 14 400 calls per sweep, measured 10-24 ms per block on the
 * board), which preempted the 50 ms tasks.  The macro is the same logic with
 * the call removed. */
#define OGM_LOGODDS_AT(c_, r_, delta_)                                        \
  do {                                                                        \
    int32_t _c = (c_);                                                        \
    int32_t _r = (r_);                                                        \
    if ((_c >= 0) && (_r >= 0) &&                                             \
        (_c < (int32_t)s_win.cols) && (_r < (int32_t)s_win.rows))             \
    {                                                                         \
      int32_t _v = (int32_t)s_grid[_r][_c] + (delta_);                        \
      if (_v > OGM_L_MAX) { _v = OGM_L_MAX; }                                 \
      if (_v < OGM_L_MIN) { _v = OGM_L_MIN; }                                 \
      s_grid[_r][_c] = (int8_t)_v;                                            \
    }                                                                         \
  } while (0)

static void ogm_update_range(const pose_t *pose, const uint16_t *dist_mm,
                             const uint32_t *age_ms, const uint8_t *has_return,
                             const uint32_t *scan_ms, uint16_t first, uint16_t count,
                             const uint8_t *skip_return, const uint16_t *owners)
{
  int32_t  x0_mm;
  int32_t  y0_mm;
  int32_t  c0;
  int32_t  r0;
  int32_t  sin_h;
  int32_t  cos_h;
  uint16_t b;
  uint32_t integrated = 0U;

  if ((s_stats.valid == 0U) || (pose == NULL) || (dist_mm == NULL) ||
      (age_ms == NULL) || (has_return == NULL) || (pose->valid == 0U))
  {
    return;
  }

  x0_mm = (int32_t)lroundf(pose->x_mm);
  y0_mm = (int32_t)lroundf(pose->y_mm);
  c0 = ogm_floor_cell(x0_mm, s_win.min_x_mm);
  r0 = ogm_floor_cell(y0_mm, s_win.min_y_mm);

  /* The car outside its own map: every ray would start out of bounds, and the
   * window is meaningless.  Count it and do nothing rather than paint a border. */
  if (ogm_cell_in_window(c0, r0) == 0U)
  {
    s_stats.skipped_invalid++;
    return;
  }

  /* The heading's sine/cosine is computed ONCE per update, not once per ray.
   * Each bin then uses the angle-addition identity
   *   sin(h + d) = sin h cos d + cos h sin d
   * with d the integer bin angle, so the ray loop has no libm call, no
   * interpolation and no division. */
  {
    int32_t h_milli = (int32_t)lroundf(pose->heading_deg * 100.0f) % 36000;

    if (h_milli < 0)
    {
      h_milli += 36000;
    }
    sin_h = ogm_sin_milli_q15(h_milli);
    cos_h = ogm_cos_milli_q15(h_milli);
  }

  for (b = first; b < (uint16_t)(first + count); b++)
  {
    int32_t  sin_q15;
    int32_t  cos_q15;
    int32_t  range_mm;
    int32_t  x1_mm;
    int32_t  y1_mm;
    int32_t  c1;
    int32_t  r1;
    int32_t  c;
    int32_t  r;
    int32_t  dx;
    int32_t  dy;
    int32_t  sx;
    int32_t  sy;
    int32_t  err;
    int32_t  steps;
    uint8_t  hit;

    if (skip_return != NULL && skip_return[b] != 0U) { continue; }

    if (age_ms[b] > OGM_STALE_MS)
    {
      s_stats.skipped_stale++;
      continue;
    }

    if (has_return[b] != SCAN_RETURN || dist_mm[b] == 0U)
    {
      if (has_return[b] != SCAN_NO_ECHO)
      {
        s_stats.skipped_invalid++;
      }
      continue;
    }
    if (dist_mm[b] < OGM_SELF_RANGE_MM)
    {
      s_stats.skipped_self++;
      continue;
    }
    if (scan_ms != NULL)
    {
      uint32_t stamp = *scan_ms - age_ms[b];

      if ((stamp == 0U) || (stamp == s_integrated_stamp[b]))
      {
        continue;
      }
      s_integrated_stamp[b] = stamp;
    }
    hit = (dist_mm[b] <= OGM_MAX_RANGE_MM) ? 1U : 0U;
    range_mm = hit ? (int32_t)dist_mm[b] : OGM_MAX_RANGE_MM;

    /* Beam 0 looks along the car's forward axis (`heading_deg`, CCW from +x in
     * the pose frame).  Bin b is b degrees CW or CCW from there, and the
     * heading's sin/cos was computed once above. */
    {
      int32_t bdeg = (s_cw != 0U) ? -(int32_t)b : (int32_t)b;
      int32_t sin_d = ogm_sin_deg_q15(bdeg);
      int32_t cos_d = ogm_sin_deg_q15(bdeg + 90);

      sin_q15 = ogm_mul_q15(sin_h, cos_d) + ogm_mul_q15(cos_h, sin_d);
      cos_q15 = ogm_mul_q15(cos_h, cos_d) - ogm_mul_q15(sin_h, sin_d);
      if (sin_q15 > 32767)  { sin_q15 = 32767; }
      if (sin_q15 < -32767) { sin_q15 = -32767; }
      if (cos_q15 > 32767)  { cos_q15 = 32767; }
      if (cos_q15 < -32767) { cos_q15 = -32767; }
    }
    x1_mm = x0_mm + ogm_offset_mm(range_mm, cos_q15);
    y1_mm = y0_mm + ogm_offset_mm(range_mm, sin_q15);

    c1 = ogm_floor_cell(x1_mm, s_win.min_x_mm);
    r1 = ogm_floor_cell(y1_mm, s_win.min_y_mm);

    /* Leave a one-cell band before the return for pose and range error. */
    c = c0;
    r = r0;
    dx = (c1 > c0) ? (c1 - c0) : (c0 - c1);
    dy = -((r1 > r0) ? (r1 - r0) : (r0 - r1));
    sx = (c0 < c1) ? 1 : -1;
    sy = (r0 < r1) ? 1 : -1;
    err = dx + dy;
    steps = 0;

    for (;;)
    {
      uint8_t last = ((c == c1) && (r == r1)) ? 1U : 0U;

      if ((last != 0U) && (hit != 0U))
      {
        if (owners == NULL || owners[b] == 0U)
        {
          OGM_LOGODDS_AT(c, r, OGM_L_OCC);
        }
        else if (ogm_cell_in_window(c, r))
        {
          uint16_t cell = (uint16_t)(r * OGM_MAX_COLS + c);
          unsigned slot = (cell * 31U + owners[b]) % OGM_OWNED_HITS;
          uint16_t old = s_owned[slot].cell;
          uint8_t replaced = s_owned[slot].owner && old != cell;
          s_owned[slot] = (ogm_owned_hit_t){cell, owners[b]};
          if (replaced)
          {
            uint16_t row = old / OGM_MAX_COLS, col = old % OGM_MAX_COLS;
            s_owned_cells[row][col >> 3] &= (uint8_t)~(1U << (col & 7U));
            for (unsigned i = 0; i < OGM_OWNED_HITS; i++)
            {
              if (s_owned[i].owner && s_owned[i].cell == old)
              {
                ogm_owned_mark(old);
                break;
              }
            }
          }
          ogm_owned_mark(cell);
        }
      }
      else if ((c < c1 - 1) || (c > c1 + 1) ||
               (r < r1 - 1) || (r > r1 + 1))
      {
        OGM_LOGODDS_AT(c, r, OGM_L_FREE);
      }

      if (last != 0U)
      {
        break;
      }
      if (++steps > ((int32_t)OGM_MAX_COLS + (int32_t)OGM_MAX_ROWS))
      {
        break;   /* cannot happen with a clipped endpoint; keeps it bounded */
      }

      {
        int32_t e2 = 2 * err;

        if (e2 >= dy)
        {
          err += dy;
          c += sx;
        }
        if (e2 <= dx)
        {
          err += dx;
          r += sy;
        }
      }
    }

    integrated++;
  }

  if (integrated != 0U)
  {
    s_stats.updates++;
    s_stats.rays += integrated;
    s_stats.version++;
  }
}

void ogm_update(const pose_t *pose, const uint16_t *dist_mm,
                const uint32_t *age_ms, const uint8_t *has_return,
                uint32_t now_ms)
{
  (void)now_ms;
  ogm_update_range(pose, dist_mm, age_ms, has_return, NULL, 0U, 360U, NULL, NULL);
}

void ogm_update_sliced(const pose_t *pose, const uint16_t *dist_mm,
                       const uint32_t *age_ms, const uint8_t *has_return,
                       uint32_t now_ms, uint8_t slice, uint8_t slices)
{
  ogm_update_sliced_filtered(pose, dist_mm, age_ms, has_return, now_ms, slice, slices, NULL);
}

static void ogm_update_slice(const pose_t *pose, const uint16_t *dist_mm,
                             const uint32_t *age_ms, const uint8_t *has_return,
                             uint32_t now_ms, uint8_t slice, uint8_t slices,
                             const uint8_t *skip_return, const uint16_t *owners)
{
  if (slices == 0U) { slices = 1U; }
  slice = (uint8_t)(slice % slices);
  uint16_t first = (uint16_t)((360U * slice) / slices);
  uint16_t end = (uint16_t)((360U * (slice + 1U)) / slices);
  ogm_update_range(pose, dist_mm, age_ms, has_return, &now_ms, first,
                   (uint16_t)(end - first), skip_return, owners);
}

void ogm_update_sliced_filtered(const pose_t *pose, const uint16_t *dist_mm,
                                const uint32_t *age_ms, const uint8_t *has_return,
                                uint32_t now_ms, uint8_t slice, uint8_t slices,
                                const uint8_t *skip_return)
{
  ogm_update_slice(pose, dist_mm, age_ms, has_return, now_ms, slice, slices, skip_return, NULL);
}

void ogm_update_sliced_owned(const pose_t *pose, const uint16_t *dist_mm,
                             const uint32_t *age_ms, const uint8_t *has_return,
                             uint32_t now_ms, uint8_t slice, uint8_t slices,
                             const uint16_t *owners)
{
  ogm_update_slice(pose, dist_mm, age_ms, has_return, now_ms, slice, slices, NULL, owners);
}

void ogm_retire_wall_hits(uint16_t owner)
{
  for (unsigned i = 0; i < OGM_OWNED_HITS; i++)
  {
    if (s_owned[i].owner == owner) { s_owned[i].owner = 0U; }
  }
  ogm_owned_rebuild();
}

void ogm_note_wall_update(void)
{
  s_stats.version++;
}

void ogm_note_update_us(uint32_t us)
{
  if (us > s_stats.us_max)
  {
    s_stats.us_max = us;
  }
}

void ogm_note_clipped(uint8_t clipped)
{
  s_stats.clipped = (clipped != 0U) ? 1U : 0U;
}

uint32_t ogm_version(void)
{
  return s_stats.version;
}

uint16_t ogm_clear_near_segment(float x0_mm, float y0_mm, float x1_mm,
                                float y1_mm, float radius_mm)
{
  uint16_t cleared = 0U;
  float dx = x1_mm - x0_mm;
  float dy = y1_mm - y0_mm;
  float len2 = dx * dx + dy * dy;
  int32_t c0 = (int32_t)floorf((fminf(x0_mm, x1_mm) - radius_mm - (float)s_win.min_x_mm) / OGM_RES_MM);
  int32_t c1 = (int32_t)floorf((fmaxf(x0_mm, x1_mm) + radius_mm - (float)s_win.min_x_mm) / OGM_RES_MM);
  int32_t r0 = (int32_t)floorf((fminf(y0_mm, y1_mm) - radius_mm - (float)s_win.min_y_mm) / OGM_RES_MM);
  int32_t r1 = (int32_t)floorf((fmaxf(y0_mm, y1_mm) + radius_mm - (float)s_win.min_y_mm) / OGM_RES_MM);

  if (c0 < 0) c0 = 0;
  if (r0 < 0) r0 = 0;
  if (c1 >= s_win.cols) c1 = (int32_t)s_win.cols - 1;
  if (r1 >= s_win.rows) r1 = (int32_t)s_win.rows - 1;
  for (int32_t r = r0; r <= r1; r++)
  {
    for (int32_t c = c0; c <= c1; c++)
    {
      float x = (float)s_win.min_x_mm + ((float)c + 0.5f) * OGM_RES_MM;
      float y = (float)s_win.min_y_mm + ((float)r + 0.5f) * OGM_RES_MM;
      float t = (len2 > 0.0f) ? (((x - x0_mm) * dx + (y - y0_mm) * dy) / len2) : 0.0f;
      float ex, ey;
      if (t < 0.0f) t = 0.0f;
      if (t > 1.0f) t = 1.0f;
      ex = x - (x0_mm + t * dx);
      ey = y - (y0_mm + t * dy);
      if (ex * ex + ey * ey <= radius_mm * radius_mm)
      {
        if (s_grid[r][c] > 0)
        {
          s_grid[r][c] = 0;
          cleared++;
        }
      }
    }
  }
  return cleared;
}

/* ========================================================================== */
/* Queries                                                                    */
/* ========================================================================== */
ogm_cell_t ogm_cell_state(uint16_t col, uint16_t row)
{
  int32_t v;

  if (ogm_cell_in_window((int32_t)col, (int32_t)row) == 0U)
  {
    return OGM_UNKNOWN;
  }
  v = (int32_t)ogm_combined(col, row);
  if (v >= OGM_OCC_LOGODDS)
  {
    return OGM_OCCUPIED;
  }
  if (v <= OGM_FREE_LOGODDS)
  {
    return OGM_FREE;
  }
  return OGM_UNKNOWN;
}

int8_t ogm_logodds(uint16_t col, uint16_t row)
{
  if (ogm_cell_in_window((int32_t)col, (int32_t)row) == 0U)
  {
    return 0;
  }
  return ogm_combined(col, row);
}

const int8_t *ogm_row(uint16_t row)
{
  if ((s_stats.valid == 0U) || (row >= s_win.rows))
  {
    return NULL;
  }
  return &s_grid[row][0];
}

uint8_t ogm_world_to_cell(float x_mm, float y_mm, uint16_t *col, uint16_t *row)
{
  int32_t c;
  int32_t r;

  if (s_stats.valid == 0U)
  {
    return 0U;
  }
  c = (int32_t)floorf((x_mm - (float)s_win.min_x_mm) / (float)OGM_RES_MM);
  r = (int32_t)floorf((y_mm - (float)s_win.min_y_mm) / (float)OGM_RES_MM);
  if (ogm_cell_in_window(c, r) == 0U)
  {
    return 0U;
  }
  if (col != NULL)
  {
    *col = (uint16_t)c;
  }
  if (row != NULL)
  {
    *row = (uint16_t)r;
  }
  return 1U;
}

uint8_t ogm_is_free(float x_mm, float y_mm)
{
  uint16_t col;
  uint16_t row;

  if (ogm_world_to_cell(x_mm, y_mm, &col, &row) == 0U)
  {
    return 0U;
  }
  return (ogm_cell_state(col, row) == OGM_FREE) ? 1U : 0U;
}

uint16_t ogm_clearance_cells(uint16_t col, uint16_t row, uint16_t max_cells)
{
  int32_t d;

  for (d = 0; d <= (int32_t)max_cells; d++)
  {
    int32_t dc;
    int32_t dr;

    for (dr = -d; dr <= d; dr++)
    {
      for (dc = -d; dc <= d; dc++)
      {
        int32_t c;
        int32_t r;
        int32_t adc = (dc < 0) ? -dc : dc;
        int32_t adr = (dr < 0) ? -dr : dr;

        if ((adc != d) && (adr != d))
        {
          continue;   /* interior of the ring: already searched */
        }
        c = (int32_t)col + dc;
        r = (int32_t)row + dr;
        if (ogm_cell_in_window(c, r) == 0U)
        {
          continue;
        }
        if (ogm_cell_state((uint16_t)c, (uint16_t)r) == OGM_OCCUPIED)
        {
          return (uint16_t)d;
        }
      }
    }
  }
  return max_cells;
}

void ogm_get_stats(ogm_stats_t *out)
{
  uint32_t occupied = 0U;
  uint32_t free_cells = 0U;
  uint16_t c;
  uint16_t r;

  if (out == NULL)
  {
    return;
  }
  for (r = 0U; r < s_win.rows; r++)
  {
    for (c = 0U; c < s_win.cols; c++)
    {
      /* Direct int8 read, no ogm_cell_state() call: at -O0 the function call +
       * bounds checks turned this 6 400-cell walk into ~25 ms, which stretched
       * the 50 ms tasks and produced false SAFE stale events on the board. */
      int32_t v = (int32_t)ogm_combined(c, r);

      if (v >= OGM_OCC_LOGODDS)
      {
        occupied++;
      }
      else if (v <= OGM_FREE_LOGODDS)
      {
        free_cells++;
      }
    }
  }
  *out = s_stats;
  out->occupied = occupied;
  out->free = free_cells;
  out->known = occupied + free_cells;
}

const ogm_window_t *ogm_get_window(void)
{
  return &s_win;
}

/* ========================================================================== */
/* Export                                                                     */
/* ========================================================================== */
static void ogm_emit_u32(ogm_write_fn fn, void *ctx, uint32_t v)
{
  char     buf[12];
  uint32_t n = 0U;

  if (v == 0U)
  {
    fn(ctx, "0");
    return;
  }
  while ((v != 0U) && (n < sizeof(buf)))
  {
    buf[n] = (char)('0' + (v % 10U));
    v /= 10U;
    n++;
  }
  while (n > 0U)
  {
    char one[2];

    n--;
    one[0] = buf[n];
    one[1] = '\0';
    fn(ctx, one);
  }
}

int ogm_export_pgm(ogm_write_fn fn, void *ctx)
{
  uint16_t r;

  if ((fn == NULL) || (s_stats.valid == 0U))
  {
    return -1;
  }

  /* Header.  P2 = ASCII PGM, so the same sink can be a file or a console.  The
   * comment line carries no digits on purpose: a naive PGM reader (including
   * the one in the host test) would otherwise mistake them for samples. */
  fn(ctx, "P2\n# ogm\n");
  ogm_emit_u32(fn, ctx, s_win.cols);
  fn(ctx, " ");
  ogm_emit_u32(fn, ctx, s_win.rows);
  fn(ctx, "\n255\n");

  /* PGM rows run top-down; the pose frame's +y runs up.  Row 0 of the image is
   * therefore the highest row index. */
  for (r = s_win.rows; r > 0U; r--)
  {
    uint16_t c;

    for (c = 0U; c < s_win.cols; c++)
    {
      ogm_cell_t state = ogm_cell_state(c, (uint16_t)(r - 1U));

      fn(ctx, (state == OGM_OCCUPIED) ? "0" : ((state == OGM_FREE) ? "254" : "205"));
      fn(ctx, (c + 1U < s_win.cols) ? " " : "\n");
    }
  }
  return 0;
}

int ogm_export_ascii(ogm_write_fn fn, void *ctx, uint8_t step)
{
  uint16_t r;
  uint16_t s;

  if ((fn == NULL) || (s_stats.valid == 0U))
  {
    return -1;
  }
  if (step == 0U)
  {
    step = 1U;
  }

  fn(ctx, "# OGM ");
  ogm_emit_u32(fn, ctx, s_win.cols);
  fn(ctx, "x");
  ogm_emit_u32(fn, ctx, s_win.rows);
  fn(ctx, " res=");
  ogm_emit_u32(fn, ctx, OGM_RES_MM);
  fn(ctx, "mm min=");
  {
    int32_t mx = s_win.min_x_mm;
    int32_t my = s_win.min_y_mm;

    if (mx < 0)
    {
      fn(ctx, "-");
      mx = -mx;
    }
    ogm_emit_u32(fn, ctx, (uint32_t)mx);
    fn(ctx, ",");
    if (my < 0)
    {
      fn(ctx, "-");
      my = -my;
    }
    ogm_emit_u32(fn, ctx, (uint32_t)my);
    fn(ctx, "\n");
  }

  for (r = s_win.rows; r > 0U; r -= step)
  {
    for (s = 0U; s < s_win.cols; s += step)
    {
      ogm_cell_t state = ogm_cell_state(s, (uint16_t)(r - 1U));

      fn(ctx, (state == OGM_OCCUPIED) ? "#" : ((state == OGM_FREE) ? "." : " "));
    }
    fn(ctx, "\n");
  }
  return 0;
}
