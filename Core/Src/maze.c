/* Continuous OGM navigation and LiDAR collision-gate adapter. */

#include "maze.h"
#include "astar.h"
#include "board_pins.h"
#include "sensor_filter.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Planner hot path (observation + every 200 ms re-plan): optimised even in the
 * -O0 Debug build.  Breakpoints in this file may skip lines. */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O2")
#endif

/* Collision-gate tuning lives in maze.h (MAZE_GUARD_*); the host closed loop
 * sweeps it with -D, hence #ifndef there. */
#define MAZE_RAD_PER_DEG  0.01745329251994329577
#define MAZE_DEG_PER_RAD  57.29577951308232088

/* The RPLidar family spins CLOCKWISE seen from above, so the reported angle
 * grows clockwise while lidar_guard (and the map here) measure angles
 * counter-clockwise.  MAZE_LIDAR_CW = 1 feeds bin b to the guard as bin
 * (360 - b) and rotates observations by -b degrees; if a scan with a known
 * object on the left ends up on the right, this constant is the whole fix. */
#define MAZE_LIDAR_CW      ((int)MAZE_LIDAR_CW_FLAG)

/* ========================================================================== */
/* internal state                                                             */
/* ========================================================================== */
typedef struct
{
  maze_field_t cfg;
  uint8_t            initialized;
  maze_state_t       state;
} maze_int_t;

static maze_int_t  s_maze;
static maze_stats_t s_stats;

static const int8_t MAZE_DIR_E[4] = {0, 1, 0, -1};
static const int8_t MAZE_DIR_N[4] = {1, 0, -1, 0};
static lidar_guard_config_t s_guard_cfg;
static lidar_guard_scan_t s_guard_scan;
static uint8_t s_guard_cfg_ready;
static volatile uint8_t s_guard_armed;
/* Veto diagnostics (maze_guard_diag): written by the LiDAR task inside
 * maze_guard_evaluate(), read by the PID task.  seq is written last. */
static int32_t            s_guard_prev = 0;       /* last verdict (capture on change) */
static maze_guard_diag_t  s_guard_diag[2];
static volatile uint32_t  s_guard_diag_seq;

/* 0 unknown, 1 candidate, 2 locked, >2 locked with contradictory evidence. */
static uint8_t s_wall_state[MAZE_WALL_EDGE_LIMIT];
static uint16_t s_wall_count;
static volatile uint8_t s_wall_review;
static uint32_t s_wall_scan;
static uint8_t s_wall_scan_seen;
static uint32_t s_wall_motion_bad_ms;
static uint8_t s_wall_motion_bad;
static uint16_t s_wall_beam[LIDAR_GUARD_BINS];

/* ========================================================================== */
/* small helpers                                                              */
/* ========================================================================== */
static float maze_abs(float v)
{
  return (v < 0.0f) ? -v : v;
}

/* The pose frame's +x (right) and +y (forward) axes, expressed in the map.
 * At power-up the car's forward axis is the configured initial heading, and
 * "right" is one clockwise compass step from it. */
static void maze_axes_f(float *fux, float *fuy, float *fvx, float *fvy)
{
  uint8_t a = (uint8_t)s_maze.cfg.initial_heading;
  uint8_t right = (uint8_t)((a + 1U) & 3U);

  *fux = (float)MAZE_DIR_E[right];
  *fuy = (float)MAZE_DIR_N[right];
  *fvx = (float)MAZE_DIR_E[a];
  *fvy = (float)MAZE_DIR_N[a];
}

static void maze_xy_to_map(float x, float y, float *east, float *north)
{
  float fux;
  float fuy;
  float fvx;
  float fvy;

  maze_axes_f(&fux, &fuy, &fvx, &fvy);
  *east = (x * fux) + (y * fvx);
  *north = (x * fuy) + (y * fvy);
}

static void maze_pose_to_map(const pose_t *pose, float *east, float *north)
{
  maze_xy_to_map(pose->x_mm, pose->y_mm, east, north);
}

/* The transform is a rotation, so the inverse is the transpose. */
static void maze_map_to_pose(float east, float north, float *x, float *y)
{
  float fux;
  float fuy;
  float fvx;
  float fvy;

  maze_axes_f(&fux, &fuy, &fvx, &fvy);
  *x = (east * fux) + (north * fuy);
  *y = (east * fvx) + (north * fvy);
}

/* pose heading -> compass index.  pose heading 90 deg is "straight ahead at
 * power-up" = initial_heading; turning counter-clockwise (positive heading)
 * walks the compass BACKWARDS, hence (initial - steps). */
/* 浣嶅Э鏈濆悜 -> 缃楃洏鏂瑰悜锛圢/E/S/W锛岀紪鍙?0..3锛夈€?
 * pose 鐨?heading=90掳 琛ㄧず"涓婄數鏃剁殑杞﹀ご鏂瑰悜"锛屼篃灏辨槸閰嶇疆閲岀殑 initial_heading銆?
 * 浠庤繖閲屽紑濮嬶紝姣忛€嗘椂閽堣浆 90掳锛坔eading 澧炲姞 90锛夌綏鐩樻柟鍚戝氨瑕?鍊掗€€涓€鏍?锛?
 * 鎵€浠ユ槸 (initial - steps)銆傜綏鐩樼紪鍙峰拰閫嗘椂閽堟柟鍚戠浉鍙嶏紝杩欐槸鏈嚱鏁板敮涓€鐨勯毦鐐广€?*/
static uint8_t maze_cell_of(float east, float north, maze_cell_t *cell)
{
  float cell_mm = (float)s_maze.cfg.cell_mm;
  int32_t col = (int32_t)s_maze.cfg.start.col + (int32_t)lroundf(east / cell_mm);
  int32_t row = (int32_t)s_maze.cfg.start.row - (int32_t)lroundf(north / cell_mm);

  if ((col < 1) || (col > (int32_t)s_maze.cfg.cols) ||
      (row < 1) || (row > (int32_t)s_maze.cfg.rows))
  {
    return 0U;
  }
  cell->col = (uint16_t)col;
  cell->row = (uint16_t)row;
  return 1U;
}

static uint8_t maze_same_field(const maze_field_t *a,
                               const maze_field_t *b)
{
  return ((a->cols == b->cols) && (a->rows == b->rows) &&
          (a->cell_mm == b->cell_mm) &&
          (a->start.col == b->start.col) && (a->start.row == b->start.row) &&
          (a->initial_heading == b->initial_heading)) ? 1U : 0U;
}

/* The pose-frame window the OGM should cover for the current field.
 *
 * The OGM is anchored to the pose frame, not to maze cells, so the window is
 * the field's outer rectangle (cell centres +- half a cell) transformed to the
 * pose frame and padded by MAZE_OGM_MARGIN_MM.  Snapped outward to whole
 * 50 mm cells.  A field too large for the 80x80 budget is clipped at the start
 * end (the map then covers the start and as much of the field as fits) and
 * *clipped is set so the log can say the map is partial instead of implying it
 * covers the whole field.
 *
 * Recomputing it is deterministic, which is what makes ogm_begin() keep the
 * map on the return leg: same field -> identical window -> the cells survive. */
int maze_ogm_window(ogm_config_t *out, uint8_t *clipped)
{
  float e0;
  float e1;
  float n0;
  float n1;
  float xs[4];
  float ys[4];
  float minx = 0.0f;
  float maxx = 0.0f;
  float miny = 0.0f;
  float maxy = 0.0f;
  float cell;
  float half;
  uint16_t i;

  if ((out == NULL) || (s_maze.initialized == 0U))
  {
    return -1;
  }
  if (clipped != NULL)
  {
    *clipped = 0U;
  }

  cell = (float)s_maze.cfg.cell_mm;
  half = 0.5f * cell;

  /* Outer walls of the field, in the field frame. */
  e0 = ((1.0f - (float)s_maze.cfg.start.col) * cell) - half;
  e1 = (((float)s_maze.cfg.cols - (float)s_maze.cfg.start.col) * cell) + half;
  n0 = (((float)s_maze.cfg.start.row - (float)s_maze.cfg.rows) * cell) - half;
  n1 = (((float)s_maze.cfg.start.row - 1.0f) * cell) + half;

  maze_map_to_pose(e0, n0, &xs[0], &ys[0]);
  maze_map_to_pose(e0, n1, &xs[1], &ys[1]);
  maze_map_to_pose(e1, n0, &xs[2], &ys[2]);
  maze_map_to_pose(e1, n1, &xs[3], &ys[3]);

  for (i = 0U; i < 4U; i++)
  {
    if (i == 0U)
    {
      minx = maxx = xs[0];
      miny = maxy = ys[0];
    }
    if (xs[i] < minx) { minx = xs[i]; }
    if (xs[i] > maxx) { maxx = xs[i]; }
    if (ys[i] < miny) { miny = ys[i]; }
    if (ys[i] > maxy) { maxy = ys[i]; }
  }

  minx -= (float)MAZE_OGM_MARGIN_MM;
  maxx += (float)MAZE_OGM_MARGIN_MM;
  miny -= (float)MAZE_OGM_MARGIN_MM;
  maxy += (float)MAZE_OGM_MARGIN_MM;

  /* Snap outward to whole cells. */
  {
    int32_t gx0 = (int32_t)floorf(minx / (float)OGM_RES_MM) * (int32_t)OGM_RES_MM;
    int32_t gy0 = (int32_t)floorf(miny / (float)OGM_RES_MM) * (int32_t)OGM_RES_MM;
    int32_t gx1 = (int32_t)ceilf(maxx / (float)OGM_RES_MM) * (int32_t)OGM_RES_MM;
    int32_t gy1 = (int32_t)ceilf(maxy / (float)OGM_RES_MM) * (int32_t)OGM_RES_MM;
    int32_t span_x = gx1 - gx0;
    int32_t span_y = gy1 - gy0;

    if ((span_x / (int32_t)OGM_RES_MM) > (int32_t)OGM_MAX_COLS)
    {
      span_x = (int32_t)OGM_MAX_COLS * (int32_t)OGM_RES_MM;
      if (clipped != NULL) { *clipped = 1U; }
    }
    if ((span_y / (int32_t)OGM_RES_MM) > (int32_t)OGM_MAX_ROWS)
    {
      span_y = (int32_t)OGM_MAX_ROWS * (int32_t)OGM_RES_MM;
      if (clipped != NULL) { *clipped = 1U; }
    }

    out->window.min_x_mm = gx0;
    out->window.min_y_mm = gy0;
    out->window.cols = (uint16_t)(span_x / (int32_t)OGM_RES_MM);
    out->window.rows = (uint16_t)(span_y / (int32_t)OGM_RES_MM);
    if (out->window.cols == 0U) { out->window.cols = 1U; }
    if (out->window.rows == 0U) { out->window.rows = 1U; }
  }
  out->lidar_cw = (uint8_t)MAZE_LIDAR_CW;
  return 0;
}

int maze_goal_point(float *x_mm, float *y_mm)
{
  float east;
  float north;

  if ((x_mm == NULL) || (y_mm == NULL) || (s_maze.initialized == 0U))
  {
    return -1;
  }
  /* Cell centres are offsets of whole cells from the start cell centre. */
  east = ((float)s_maze.cfg.goal.col - (float)s_maze.cfg.start.col) *
         (float)s_maze.cfg.cell_mm;
  north = ((float)s_maze.cfg.start.row - (float)s_maze.cfg.goal.row) *
          (float)s_maze.cfg.cell_mm;
  maze_map_to_pose(east, north, x_mm, y_mm);
  return 0;
}

#define MAZE_WALL_MATCH_MM 70.0f
#define MAZE_WALL_SPAN_MM 180.0f
#define MAZE_WALL_SCAN_MS 175U
#define MAZE_WALL_REFUTE_MM 100.0f
#define MAZE_WALL_REFUTE_EDGE_MM 60.0f
#define MAZE_WALL_REFUTE_SCANS 3U
#define MAZE_WALL_MAX_V_MM_S 85.0f
#define MAZE_WALL_MAX_W_DPS 8.0f
#define MAZE_WALL_NORMAL_SLOPE 0.176327f /* tan(10 degrees) */

void maze_walls_clear(void)
{
  memset(s_wall_state, 0, sizeof(s_wall_state));
  s_wall_count = 0U;
  s_wall_scan_seen = 0U;
  s_wall_motion_bad = 0U;
  s_wall_review = 0U;
}

static uint16_t maze_vertical_total(void)
{
  return (uint16_t)((s_maze.cfg.cols + 1U) * s_maze.cfg.rows);
}

static uint16_t maze_wall_edge_total(void)
{
  return (uint16_t)(maze_vertical_total() + s_maze.cfg.cols * (s_maze.cfg.rows + 1U));
}

static void maze_wall_edge(uint16_t index, float *x0, float *y0, float *x1, float *y1)
{
  uint16_t vertical_count = maze_vertical_total();
  float cell = (float)s_maze.cfg.cell_mm;
  float east, north;

  if (index < vertical_count)
  {
    uint16_t col = (uint16_t)(index / s_maze.cfg.rows);
    uint16_t row = (uint16_t)(index % s_maze.cfg.rows);
    east = ((float)col - s_maze.cfg.start.col + 0.5f) * cell;
    north = ((float)s_maze.cfg.start.row - row - 0.5f) * cell;
    maze_map_to_pose(east, north, x0, y0);
    maze_map_to_pose(east, north - cell, x1, y1);
  }
  else
  {
    uint16_t offset = (uint16_t)(index - vertical_count);
    uint16_t stride = (uint16_t)(s_maze.cfg.rows + 1U);
    east = ((float)(offset / stride) - s_maze.cfg.start.col + 0.5f) * cell;
    north = ((float)s_maze.cfg.start.row - (offset % stride) - 0.5f) * cell;
    maze_map_to_pose(east, north, x0, y0);
    maze_map_to_pose(east + cell, north, x1, y1);
  }
}

/* Pose and LiDAR origins coincide on this chassis. These board-frame offsets
 * allow the same projection to be used if the sensor mount changes. */
void maze_walls_export(uint8_t bits[MAZE_WALL_BITMAP_BYTES])
{
  memset(bits, 0, MAZE_WALL_BITMAP_BYTES);
  for (uint16_t e = 0; e < maze_wall_edge_total(); ++e)
  {
    if (s_wall_state[e] >= 2U) { bits[e >> 3] |= (uint8_t)(1U << (e & 7U)); }
  }
}

int maze_walls_restore(const uint8_t bits[MAZE_WALL_BITMAP_BYTES])
{
  uint16_t count = maze_wall_edge_total();
  for (uint16_t e = count; e < MAZE_WALL_BITMAP_BYTES * 8U; ++e)
  {
    if (bits[e >> 3] & (1U << (e & 7U))) { return 0; }
  }
  maze_walls_clear();
  for (uint16_t e = 0; e < count; ++e)
  {
    if (bits[e >> 3] & (1U << (e & 7U)))
    {
      s_wall_state[e] = 2U;
      s_wall_count++;
    }
  }
  return 1;
}

void maze_walls_rasterize(uint8_t rows[OGM_MAX_ROWS][(OGM_MAX_COLS + 7U) / 8U])
{
  memset(rows, 0, OGM_MAX_ROWS * ((OGM_MAX_COLS + 7U) / 8U));
  if (!s_maze.initialized) { return; }
  for (uint16_t e = 0; e < maze_wall_edge_total(); ++e)
  {
    if (s_wall_state[e] < 2U) { continue; }
    float x0, y0, x1, y1;
    maze_wall_edge(e, &x0, &y0, &x1, &y1);
    unsigned steps = (2U * s_maze.cfg.cell_mm + OGM_RES_MM - 1U) / OGM_RES_MM;
    for (unsigned i = 0; i <= steps; ++i)
    {
      float t = (float)i / (float)steps;
      uint16_t col, row;
      if (ogm_world_to_cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0), &col, &row))
      {
        rows[row][col >> 3] |= (uint8_t)(1U << (col & 7U));
      }
    }
  }
}

uint8_t maze_walls_need_review(void) { return s_wall_review; }

static void maze_scan_origin(const pose_t *pose, float *x, float *y)
{
  float a = pose->heading_deg * (float)MAZE_RAD_PER_DEG;
  float c = cosf(a), s = sinf(a);
  *x = pose->x_mm + BOARD_LIDAR_FORWARD_MM * c + BOARD_LIDAR_RIGHT_MM * s;
  *y = pose->y_mm + BOARD_LIDAR_FORWARD_MM * s - BOARD_LIDAR_RIGHT_MM * c;
}

static uint16_t maze_edge_at(float east, float north, uint8_t vertical)
{
  const float cell = (float)s_maze.cfg.cell_mm;
  float col = east / cell + s_maze.cfg.start.col - 1.0f;
  float row = s_maze.cfg.start.row - 1.0f - north / cell;
  int c = (int)floorf(col + (vertical ? 1.0f : 0.5f));
  int r = (int)floorf(row + (vertical ? 0.5f : 1.0f));
  float normal_error = vertical ? col - (c - 0.5f) : row - (r - 0.5f);

  if (fabsf(normal_error) * cell > MAZE_WALL_MATCH_MM || c < 0 || r < 0 ||
      c >= s_maze.cfg.cols + (int)vertical ||
      r >= s_maze.cfg.rows + (int)(!vertical))
  {
    return 0U;
  }
  return (uint16_t)(1U + (vertical ? c * s_maze.cfg.rows + r :
                     (int)maze_vertical_total() + c * ((int)s_maze.cfg.rows + 1) + r));
}

static uint8_t maze_wall_point_usable(uint16_t b, const uint16_t *dist,
                                     const uint32_t *age, const uint8_t *returns,
                                     const uint16_t *turns, uint16_t turn)
{
  return returns[b] == SCAN_RETURN && dist[b] >= SCAN_MIN_RANGE_MM &&
         dist[b] <= OGM_MAX_RANGE_MM && age[b] <= MAZE_WALL_SCAN_MS &&
         (turns == NULL || turns[b] == turn);
}

/* Classify contiguous observed lines once, for both votes and OGM ownership.
 * A point near two perpendicular edges needs an unambiguous line direction.
 * Parallel edges are >=300 mm apart and the association band is +/-70 mm. */
static uint16_t maze_classify_walls(const pose_t *pose, const uint16_t *dist,
                                    const uint32_t *age, const uint8_t *returns,
                                    const uint16_t *turns, uint16_t turn,
                                    uint16_t *owners, uint8_t vote)
{
  static float east[LIDAR_GUARD_BINS], north[LIDAR_GUARD_BINS];
  static uint8_t valid[LIDAR_GUARD_BINS];
  static uint8_t voted[(MAZE_WALL_EDGE_LIMIT + 7U) / 8U];
  uint16_t locked = 0U;
  float x, y;
  maze_scan_origin(pose, &x, &y);
  memset(voted, 0, sizeof(voted));
  for (uint16_t b = 0; b < LIDAR_GUARD_BINS; b++)
  {
    valid[b] = maze_wall_point_usable(b, dist, age, returns, turns, turn);
    owners[b] = 0U;
    if (!valid[b]) { continue; }
    float a = (pose->heading_deg - (float)b) * (float)MAZE_RAD_PER_DEG;
    maze_xy_to_map(x + cosf(a) * dist[b], y + sinf(a) * dist[b], &east[b], &north[b]);
  }

  /* Use a short chord to determine local wall direction. Group only adjacent
   * agreeing chords, and use the measured extent on each physical edge. */
  for (uint16_t b = 2U; b + 2U < LIDAR_GUARD_BINS; b++)
  {
    if (!valid[b - 2U] || !valid[b - 1U] || !valid[b] ||
        !valid[b + 1U] || !valid[b + 2U]) { continue; }
    float de = fabsf(east[b + 2U] - east[b - 2U]);
    float dn = fabsf(north[b + 2U] - north[b - 2U]);
    uint8_t vertical = dn > de;
    float along = vertical ? dn : de;
    if (along < 12.0f || along > 320.0f ||
        (vertical ? de : dn) > MAZE_WALL_NORMAL_SLOPE * along) { continue; }
    if ((uint32_t)abs((int)dist[b - 2U] - (int)dist[b]) > 170U ||
        (uint32_t)abs((int)dist[b + 2U] - (int)dist[b]) > 170U) { continue; }
    owners[b] = maze_edge_at(east[b], north[b], vertical);
  }

  for (uint16_t first = 2U; first + 2U < LIDAR_GUARD_BINS;)
  {
    uint16_t end = (uint16_t)(first + 1U);
    uint16_t owner = owners[first];
    if (owner == 0U) { first = end; continue; }
    while (end < LIDAR_GUARD_BINS && owners[end] == owner) { end++; }
    uint16_t last = (uint16_t)(end - 1U);
    float span = fmaxf(fabsf(east[last] - east[first]), fabsf(north[last] - north[first]));
    uint16_t edge = (uint16_t)(owner - 1U);
    if (end - first < 4 || span < fmaxf(MAZE_WALL_SPAN_MM, 0.45f * s_maze.cfg.cell_mm))
    {
      for (uint16_t b = first; b < end; ++b) { owners[b] = 0U; }
    }
    else if (vote)
    {
      uint8_t bit = (uint8_t)(1U << (edge & 7U));
      if (!(voted[edge >> 3] & bit))
      {
        voted[edge >> 3] |= bit;
        if (s_wall_state[edge] >= 2U)
        {
          s_wall_state[edge] = 2U;
        }
        else if (++s_wall_state[edge] == 2U)
        {
          s_wall_count++;
          locked++;
          ogm_retire_wall_hits(owner);
        }
      }
    }
    first = end;
  }
  return locked;
}

uint16_t maze_walls_observe(const pose_t *pose, const uint16_t *dist_mm,
                            const uint32_t *age_ms, const uint8_t *has_return,
                            uint32_t scan_id, uint8_t reliable)
{
  if (!reliable || !pose->valid || !s_maze.initialized ||
      (s_wall_scan_seen && (int32_t)(scan_id - s_wall_scan) <= 0))
  {
    return 0U;
  }
  s_wall_scan = scan_id;
  s_wall_scan_seen = 1U;
  return maze_classify_walls(pose, dist_mm, age_ms, has_return, NULL, 0U, s_wall_beam, 1U);
}

uint8_t maze_wall_count(void) { return (s_wall_count > 255U) ? 255U : (uint8_t)s_wall_count; }

uint8_t maze_wall_segment(uint8_t index, float *x0, float *y0, float *x1, float *y1)
{
  if (x0 == NULL || y0 == NULL || x1 == NULL || y1 == NULL) { return 0U; }
  for (uint16_t e = 0U; e < maze_wall_edge_total(); e++)
  {
    if (s_wall_state[e] >= 2U && index-- == 0U)
    {
      maze_wall_edge(e, x0, y0, x1, y1);
      return 1U;
    }
  }
  return 0U;
}

/* Apply the same circular-body clearance as path smoothing. The bitmap uses
 * an orientation-independent centre test and leaves directed motion tests
 * to A* and the smoother. PathGen consumes a coherent locked-edge snapshot. */
void maze_walls_apply_grid(astar_grid_t *grid)
{
  if (grid == NULL) { return; }
  for (uint16_t e = 0U; e < maze_wall_edge_total(); e++)
  {
    if (s_wall_state[e] < 2U) { continue; }
    float x0, y0, x1, y1;
    maze_wall_edge(e, &x0, &y0, &x1, &y1);
    astar_grid_add_wall(grid, x0, y0, x1, y1);
  }
}

static uint8_t maze_ray_crosses_wall(float x, float y, float dx, float dy,
                                     uint8_t *evidence)
{
  /* A 4 m ray crosses at most 15 grid lines per axis. The crossed edge is
   * selected by its along-coordinate, without walking the full wall table. */
  float e0, n0, e1, n1;
  maze_xy_to_map(x, y, &e0, &n0);
  maze_xy_to_map(x + dx, y + dy, &e1, &n1);
  const float cell = (float)s_maze.cfg.cell_mm;
  float range = evidence ? hypotf(dx, dy) : 0.0f;
  for (uint8_t vertical = 0; vertical <= 1; vertical++)
  {
    float start = vertical ? e0 : n0;
    float end = vertical ? e1 : n1;
    float offset = vertical ? (0.5f - s_maze.cfg.start.col) * cell :
                             (s_maze.cfg.start.row - s_maze.cfg.rows - 0.5f) * cell;
    if (fabsf(end - start) < 0.01f) { continue; }
    int lo = (int)ceilf((fminf(start, end) - offset) / cell);
    int hi = (int)floorf((fmaxf(start, end) - offset) / cell);
    for (int k = lo; k <= hi; k++)
    {
      float line = offset + k * cell;
      float t = (line - start) / (end - start);
      if (t <= 0.0f || t > 1.0f) { continue; }
      float east = vertical ? line : e0 + t * (e1 - e0);
      float north = vertical ? n0 + t * (n1 - n0) : line;
      /* Test both incident segments when the ray crosses a maze vertex. */
      for (int side = -1; side <= 1; side += 2)
      {
        uint16_t owner = maze_edge_at(east + (vertical ? 0.0f : side * 0.1f),
                                      north + (vertical ? side * 0.1f : 0.0f), vertical);
        if (!owner || s_wall_state[owner - 1U] < 2U) { continue; }
        if (!evidence) { return 1U; }

        float along = vertical ? north : east;
        float center = roundf(along / cell) * cell;
        if (fabsf(along - center) <= 0.5f * cell - MAZE_WALL_REFUTE_EDGE_MM &&
            fabsf(end - start) >= 0.5f * range &&
            (1.0f - t) * range >= MAZE_WALL_REFUTE_MM)
        {
          uint16_t edge = (uint16_t)(owner - 1U);
          uint8_t shift = (uint8_t)(2U * (edge & 3U));
          uint8_t *count = &evidence[edge >> 2];
          if (((*count >> shift) & 3U) < 3U) { *count += (uint8_t)(1U << shift); }
          break;
        }

      }
    }
  }
  return 0U;
}

/* Legacy filter entry also serves the host tools. Runtime supplies classified
 * owners and uses the identical ray/lock policy for each mapping slice. */
uint8_t maze_walls_filter_scan(const pose_t *pose, const uint16_t *dist_mm,
                               uint32_t scan_id, uint8_t *include)
{
  uint16_t removed = 0U;
  (void)scan_id;
  if (!s_maze.initialized || !s_wall_count) { return 0U; }
  float x, y;
  maze_scan_origin(pose, &x, &y);
  for (uint16_t b = 0U; b < LIDAR_GUARD_BINS; b++)
  {
    if (include[b] != SCAN_RETURN) { continue; }
    float a = (pose->heading_deg - (float)b) * (float)MAZE_RAD_PER_DEG;
    float d = fminf(dist_mm[b], OGM_MAX_RANGE_MM);
    if (maze_ray_crosses_wall(x, y, cosf(a) * d, sinf(a) * d, NULL))
    {
      include[b] = SCAN_DISCARDED;
      removed++;
    }
  }
  return (removed > 255U) ? 255U : (uint8_t)removed;
}

void maze_wall_map_scan(const pose_t *pose, const uint16_t *dist, const uint32_t *age,
                        uint8_t *returns, const uint16_t *turns, uint16_t completed,
                        uint32_t now, uint32_t map_start, uint8_t slice, uint8_t slices,
                        uint8_t motion_valid)
{
  static uint16_t previous_turn;
  static uint16_t owners[LIDAR_GUARD_BINS];
  uint16_t changed = 0U;
  uint8_t fresh_pose = pose->valid && now - pose->stamp_ms <= 30U;
  uint8_t stable = fresh_pose && motion_valid && pose->heading_src == 0U &&
                   fabsf(pose->v_mm_s) <= MAZE_WALL_MAX_V_MM_S &&
                   fabsf(pose->w_dps) <= MAZE_WALL_MAX_W_DPS;

  if (!stable)
  {
    s_wall_motion_bad = 1U;
    s_wall_motion_bad_ms = now;
  }
  if (!fresh_pose || !s_maze.initialized || pose->heading_src != 0U) { return; }
  if (completed && (!s_wall_scan_seen || completed != previous_turn))
  {
    previous_turn = completed;
    s_wall_scan_seen = 1U;
    /* Exclude all packets that predate the active frame, including a scan
     * straddling the start of this run. Runtime calls once per new DMA block. */
    uint8_t fresh_turn = stable &&
                         (!s_wall_motion_bad || now - s_wall_motion_bad_ms > MAZE_WALL_SCAN_MS);
    uint16_t count = 0U;
    for (uint16_t b = 0; b < LIDAR_GUARD_BINS; b++)
    {
      if (turns[b] != completed) { continue; }
      count++;
      if (returns[b] != SCAN_RETURN || dist[b] < SCAN_MIN_RANGE_MM) { continue; }
      if (age[b] > MAZE_WALL_SCAN_MS || (int32_t)(now - age[b] - map_start) < 0)
      {
        fresh_turn = 0U;
      }
    }
    if (fresh_turn && count >= 160U)
    {
      changed = maze_classify_walls(pose, dist, age, returns, turns, completed, s_wall_beam, 1U);
      if (s_wall_count)
      {
        static uint8_t evidence[(MAZE_WALL_EDGE_LIMIT + 3U) / 4U];
        float x, y;
        maze_scan_origin(pose, &x, &y);
        memset(evidence, 0, sizeof(evidence));
        for (uint16_t b = 0; b < LIDAR_GUARD_BINS; ++b)
        {
          if (!maze_wall_point_usable(b, dist, age, returns, turns, completed)) { continue; }
          float a = (pose->heading_deg - (float)b) * (float)MAZE_RAD_PER_DEG;
          (void)maze_ray_crosses_wall(x, y, cosf(a) * dist[b], sinf(a) * dist[b], evidence);
        }

        uint8_t review = 0U;
        for (uint16_t e = 0; e < maze_wall_edge_total(); ++e)
        {
          if (s_wall_state[e] < 2U) { continue; }
          uint8_t count = (uint8_t)((evidence[e >> 2] >> (2U * (e & 3U))) & 3U);
          if (count >= 3U)
          {
            if (s_wall_state[e] == 2U ||
                (fabsf(pose->v_mm_s) <= MAZE_STOPPED_MM_S &&
                 fabsf(pose->w_dps) <= MAZE_STOPPED_DPS))
            {
              if (++s_wall_state[e] == 2U + MAZE_WALL_REFUTE_SCANS)
              {
                s_wall_state[e] = 0U;
                s_wall_count--;
                changed++;
              }
            }
          }
          if (s_wall_state[e] > 2U) { review = 1U; }
        }
        s_wall_review = review;
      }

    }
  }

  /* Per-snapshot ownership uses a fresh, reliable pose. Tentative chords in
   * the OGM retain their owner until a complete, qualified line confirms it. */
  if (stable && (!s_wall_motion_bad || now - s_wall_motion_bad_ms > MAZE_WALL_SCAN_MS))
  {
    (void)maze_classify_walls(pose, dist, age, returns, NULL, 0U, owners, 0U);
  }
  else
  {
    memset(owners, 0, sizeof(owners));
  }
  for (uint16_t b = 0; b < LIDAR_GUARD_BINS; b++)
  {
    if (owners[b] && s_wall_state[owners[b] - 1U] >= 2U)
    {
      returns[b] = SCAN_DISCARDED;
    }
    if ((int32_t)(now - age[b] - map_start) < 0 || age[b] > OGM_STALE_MS)
    {
      returns[b] = SCAN_DISCARDED;
    }
  }
  (void)maze_walls_filter_scan(pose, dist, now, returns);
  float x, y;
  maze_scan_origin(pose, &x, &y);
  pose_t sensor_pose = *pose;
  sensor_pose.x_mm = x;
  sensor_pose.y_mm = y;
  ogm_update_sliced_owned(&sensor_pose, dist, age, returns, now, slice, slices, owners);
  if (changed) { ogm_note_wall_update(); }
}

static void maze_cont_forget(void);   /* continuous-mode section below */

void maze_init(void)
{
  memset(&s_maze, 0, sizeof(s_maze));
  memset(&s_stats, 0, sizeof(s_stats));
  s_stats.guard_result = (int32_t)LIDAR_GUARD_ALLOW;
  memset(s_guard_diag, 0, sizeof(s_guard_diag));
  s_guard_diag_seq = 0U;
  s_guard_prev = (int32_t)LIDAR_GUARD_ALLOW;
  maze_walls_clear();
}

maze_field_result_t maze_field_validate(const maze_field_t *cfg)
{
  if (cfg == NULL)
  {
    return MAZE_FIELD_NULL;
  }
  if ((cfg->cols == 0U) || (cfg->cols > MAZE_FIELD_MAX_CELLS) ||
      (cfg->rows == 0U) || (cfg->rows > MAZE_FIELD_MAX_CELLS))
  {
    return MAZE_FIELD_SIZE;
  }
  if ((cfg->cell_mm < MAZE_FIELD_MIN_MM) || (cfg->cell_mm > MAZE_FIELD_MAX_MM))
  {
    return MAZE_FIELD_CELL_SIZE;
  }
  if ((cfg->start.col == 0U) || (cfg->start.col > cfg->cols) ||
      (cfg->start.row == 0U) || (cfg->start.row > cfg->rows) ||
      (cfg->goal.col == 0U) || (cfg->goal.col > cfg->cols) ||
      (cfg->goal.row == 0U) || (cfg->goal.row > cfg->rows))
  {
    return MAZE_FIELD_CELL;
  }
  if (cfg->initial_heading > MAZE_WEST)
  {
    return MAZE_FIELD_HEADING;
  }
  return MAZE_FIELD_OK;
}

int maze_begin(const maze_field_t *cfg)
{
  if (maze_field_validate(cfg) != MAZE_FIELD_OK)
  {
    maze_stop(MAZE_STATE_ERROR);
    return -1;
  }
  if ((s_maze.initialized == 0U) || (maze_same_field(&s_maze.cfg, cfg) == 0U))
  {
    ogm_forget();
    maze_walls_clear();
  }
  s_maze.cfg = *cfg;
  s_maze.initialized = 1U;
  s_maze.state = MAZE_STATE_RUNNING;
  maze_cont_forget();
  return 0;
}

void maze_stop(maze_state_t reason)
{
  s_maze.state = reason;
}

/* ========================================================================== */
/* public: one planning step                                                  */
/* ========================================================================== */
/* Arrival is about the BODY centre, because that is what the
 * cell centre means.  The pose reference is the AXLE, 45 mm behind it, so the
 * test has to move the pose forward along the heading first - comparing the
 * axle directly would report "not at the centre" for ever, since the controller
 * deliberately stops 45 mm short. */
static uint8_t maze_at_goal_center(const pose_t *pose)
{
  float heading_rad = pose->heading_deg * (float)MAZE_RAD_PER_DEG;
  float body_x = pose->x_mm + (MAZE_CENTER_FORWARD_MM * cosf(heading_rad));
  float body_y = pose->y_mm + (MAZE_CENTER_FORWARD_MM * sinf(heading_rad));
  float body_east;
  float body_north;
  float goal_east = ((float)s_maze.cfg.goal.col - (float)s_maze.cfg.start.col)
                    * (float)s_maze.cfg.cell_mm;
  float goal_north = ((float)s_maze.cfg.start.row - (float)s_maze.cfg.goal.row)
                     * (float)s_maze.cfg.cell_mm;

  maze_xy_to_map(body_x, body_y, &body_east, &body_north);

  return ((maze_abs(body_east - goal_east) <= MAZE_CENTER_TOL_MM) &&
          (maze_abs(body_north - goal_north) <= MAZE_CENTER_TOL_MM)) ? 1U : 0U;
}

static uint8_t maze_stopped(const pose_t *pose)
{
  return ((maze_abs(pose->v_mm_s) <= MAZE_STOPPED_MM_S) &&
          (maze_abs(pose->w_dps) <= MAZE_STOPPED_DPS)) ? 1U : 0U;
}

/* continuous mode (maze.h section 7)                                         */
/* ========================================================================== */
/* All of it is PathGen-only state.  Static: ~4 KB together
 * with path_smooth's work array, none of it on the 1.5 KB PathGen stack. */
static astar_grid_t      s_cgrid;
static astar_point_t     s_capts[MAZE_CONT_ASTAR_POINTS];
static psm_point_t       s_cpath[PSM_MAX_POINTS];   /* the path the car is on */
static psm_point_t       s_ctmp[PSM_MAX_POINTS];    /* a fresh candidate      */
static uint16_t          s_cn;
static uint16_t          s_cidx;
static uint8_t           s_cvalid;
static uint8_t s_adjusting;
static path_point_t s_adjust_point;
static uint8_t           s_cgoal_end;
static float             s_cscale = 1.0f;
static maze_cont_stats_t s_cstats;

/* Debounce / tabu state (maze.h, "DEBOUNCE WHEN THE KEPT PATH IS BLOCKED"). */
static uint8_t           s_cflip;        /* consecutive reversal plans       */
static uint8_t           s_ctabu_left;   /* plans the tabu point stays active*/
static float             s_ctabu_x;
static float             s_ctabu_y;

static void maze_cont_forget(void)
{
  s_cflip = 0U;
  s_ctabu_left = 0U;
}

/* Unit direction of a path from point `from`: towards the first point at least
 * MAZE_CONT_DIR_PROBE_MM away from (x, y) (or the last point).  0 if the path
 * never leaves the car. */
static uint8_t maze_path_dir(const psm_point_t *p, uint16_t n, uint16_t from,
                             float x, float y, float *ux, float *uy)
{
  uint16_t i;
  float dx = 0.0f;
  float dy = 0.0f;
  float len;

  for (i = from; i < n; i++)
  {
    dx = (float)p[i].x_mm - x;
    dy = (float)p[i].y_mm - y;
    if (((dx * dx) + (dy * dy)) >= (MAZE_CONT_DIR_PROBE_MM * MAZE_CONT_DIR_PROBE_MM))
    {
      break;
    }
  }
  len = sqrtf((dx * dx) + (dy * dy));
  if (len < 1.0f)
  {
    return 0U;
  }
  *ux = dx / len;
  *uy = dy / len;
  return 1U;
}

static uint8_t maze_grid_blocked_xy(const astar_grid_t *g, float x, float y)
{
  float fc = (x - (float)g->min_x_mm) / (float)ASTAR_PLAN_MM;
  float fr = (y - (float)g->min_y_mm) / (float)ASTAR_PLAN_MM;

  if ((fc < 0.0f) || (fr < 0.0f))
  {
    return 1U;
  }
  return astar_grid_blocked(g, (uint16_t)fc, (uint16_t)fr);
}

/* Where the kept path is blocked: its first point outside PSM_EXEMPT_MM of the
 * car that lies in a blocked cell.  Falls back to the path point
 * MAZE_CONT_TABU_RADIUS_MM ahead (the sampling of psm_cost is finer than the
 * 60 mm path points, so the blocked sample may sit between two of them). */
static void maze_block_point(const astar_grid_t *g, const psm_point_t *p, uint16_t n,
                             uint16_t from, float x, float y, float *bx, float *by)
{
  uint16_t i;
  uint16_t ahead = from;

  for (i = from; i < n; i++)
  {
    float dx = (float)p[i].x_mm - x;
    float dy = (float)p[i].y_mm - y;
    float d2 = (dx * dx) + (dy * dy);

    if ((ahead == from) && (d2 >= (MAZE_CONT_TABU_RADIUS_MM * MAZE_CONT_TABU_RADIUS_MM)))
    {
      ahead = i;
    }
    if ((d2 > (PSM_EXEMPT_MM * PSM_EXEMPT_MM)) && (maze_grid_blocked_xy(g, (float)p[i].x_mm, (float)p[i].y_mm) != 0U))
    {
      *bx = (float)p[i].x_mm;
      *by = (float)p[i].y_mm;
      return;
    }
  }
  if (ahead >= n)
  {
    ahead = (n > 0U) ? (uint16_t)(n - 1U) : 0U;
  }
  *bx = (float)p[ahead].x_mm;
  *by = (float)p[ahead].y_mm;
}

/* Does the path pass within MAZE_CONT_TABU_RADIUS_MM of the tabu point? */
static uint8_t maze_path_hits_tabu(const psm_point_t *p, uint16_t n)
{
  uint16_t i;

  for (i = 0U; i < n; i++)
  {
    float dx = (float)p[i].x_mm - s_ctabu_x;
    float dy = (float)p[i].y_mm - s_ctabu_y;

    if (((dx * dx) + (dy * dy)) <= (MAZE_CONT_TABU_RADIUS_MM * MAZE_CONT_TABU_RADIUS_MM))
    {
      return 1U;
    }
  }
  return 0U;
}

void maze_cont_set_speed_scale(float scale)
{
  s_cscale = (scale < 0.1f) ? 0.1f : ((scale > 1.0f) ? 1.0f : scale);
}

void maze_cont_reset(void)
{
  s_cvalid = 0U;
  s_adjusting = 0U;
  s_cn = 0U;
  s_cidx = 0U;
  s_cgoal_end = 0U;
  s_cflip = 0U;      /* the tabu point survives: a veto is not a new run */
}

uint16_t maze_cont_path(const psm_point_t **pts)
{
  if (pts != NULL)
  {
    *pts = s_cpath;
  }
  return (s_cvalid != 0U) ? s_cn : 0U;
}

void maze_cont_get_stats(maze_cont_stats_t *out)
{
  if (out != NULL)
  {
    *out = s_cstats;
  }
}

void maze_cont_note_refused(void)
{
  s_cstats.refused++;
}

/* Move the end of a smoothed path so the BODY centre (45 mm ahead of the
 * axle) ends on the goal centre.  The approach direction is taken from the
 * path itself over its last ~150 mm - that is the heading the car will have
 * when it gets there.  Points that would now lie past the new end are
 * dropped.  Returns the new point count (>= 1). */
static uint16_t maze_cont_pull_back(psm_point_t *p, uint16_t n)
{
  float gx;
  float gy;
  float dx = 0.0f;
  float dy = 0.0f;
  float len;
  float tx;
  float ty;
  int32_t k;

  if (n < 2U)
  {
    return n;
  }
  gx = (float)p[n - 1U].x_mm;
  gy = (float)p[n - 1U].y_mm;
  for (k = (int32_t)n - 2; k >= 0; k--)
  {
    dx = gx - (float)p[k].x_mm;
    dy = gy - (float)p[k].y_mm;
    if (((dx * dx) + (dy * dy)) >= (150.0f * 150.0f))
    {
      break;
    }
  }
  len = sqrtf((dx * dx) + (dy * dy));
  if (len <= MAZE_CENTER_FORWARD_MM)
  {
    return n;   /* the whole path is shorter than the offset: leave it */
  }
  dx /= len;
  dy /= len;
  tx = gx - (MAZE_CENTER_FORWARD_MM * dx);
  ty = gy - (MAZE_CENTER_FORWARD_MM * dy);

  /* Drop every point at or beyond the new target along the approach. */
  while (n > 1U)
  {
    float ax = (float)p[n - 2U].x_mm - tx;
    float ay = (float)p[n - 2U].y_mm - ty;

    if (((ax * dx) + (ay * dy)) < -5.0f)
    {
      break;
    }
    n--;
  }
  p[n - 1U].x_mm = (int16_t)lroundf(tx);
  p[n - 1U].y_mm = (int16_t)lroundf(ty);
  return n;
}

const char *maze_why_text(uint8_t why)
{
  switch (why)
  {
    case MAZE_WHY_WALL_REVIEW: return "wall_review";
    case MAZE_WHY_ADJUST_BLOCKED: return "goal_adjustment_blocked";
    case MAZE_WHY_OK:             return "ok";
    case MAZE_WHY_MAP_EMPTY:      return "map_empty";
    case MAZE_WHY_POSE_INVALID:   return "pose_invalid";
    case MAZE_WHY_START_BLOCKED:  return "start_blocked";
    case MAZE_WHY_SEARCH_NO_PATH: return "search_no_path";
    case MAZE_WHY_PATH_REJECTED:  return "path_rejected";
    case MAZE_WHY_OUTSIDE:        return "outside";
    case MAZE_WHY_GRID_ERROR:     return "grid_error";
    default:                      return "?";
  }
}

/* Planning-grid (100 mm) cell of a pose-frame point: the OGM cell / 2, since
 * the grid starts at the OGM window origin (astar_grid_from_ogm).  -1 = outside. */
static void maze_plan_cell(float x_mm, float y_mm, int16_t *pc, int16_t *pr)
{
  uint16_t c = 0U;
  uint16_t r = 0U;

  if ((ogm_valid() != 0U) && (ogm_world_to_cell(x_mm, y_mm, &c, &r) != 0U))
  {
    *pc = (int16_t)(c / 2U);
    *pr = (int16_t)(r / 2U);
  }
  else
  {
    *pc = -1;
    *pr = -1;
  }
}

/* Every exit of maze_plan_continuous goes through here, so *info is always
 * fully written - no caller can print a value left over from a previous call. */
static maze_cont_result_t maze_cont_out(maze_cont_info_t *info, maze_cont_info_t *inf,
                                        maze_why_t why, maze_cont_result_t res)
{
  inf->why = (uint8_t)why;
  inf->ogm_version = ogm_version();
  if (info != NULL)
  {
    *info = *inf;
  }
  return res;
}

maze_cont_result_t maze_plan_continuous(const pose_t *pose, path_point_t *pts,
                                        uint16_t cap, uint16_t *n,
                                        maze_cont_info_t *info)
{
  maze_cont_info_t inf;
  maze_cell_t cell;
  float            east;
  float            north;
  float            gx = 0.0f;
  float            gy = 0.0f;
  float            px;
  float            py;
  uint32_t         cost_kept = PSM_COST_BLOCKED;
  uint32_t         cost_new = PSM_COST_BLOCKED;
  uint16_t         an = 0U;
  astar_stats_t    ast;
  astar_result_t   ar;
  int              nn = 0;
  uint8_t          new_goal_end = 0U;
  uint8_t          adopt = 0U;

  memset(&inf, 0, sizeof(inf));
  inf.astar = (int32_t)ASTAR_ERR_GRID;
  inf.start_blocked = 255U;
  inf.goal_blocked = 255U;
  inf.start_pc = -1;
  inf.start_pr = -1;
  inf.goal_pc = -1;
  inf.goal_pr = -1;
  if (n != NULL)
  {
    *n = 0U;
  }
  if ((pose == NULL) || (pts == NULL) || (n == NULL) || (cap == 0U) ||
      (s_maze.initialized == 0U))
  {
    return maze_cont_out(info, &inf, MAZE_WHY_GRID_ERROR, MAZE_CONT_ERROR);
  }
  if ((ogm_valid() == 0U))
  {
    return maze_cont_out(info, &inf, MAZE_WHY_MAP_EMPTY, MAZE_CONT_NO_PATH);
  }
  (void)maze_goal_point(&gx, &gy);
  maze_plan_cell(pose->x_mm, pose->y_mm, &inf.start_pc, &inf.start_pr);
  maze_plan_cell(gx, gy, &inf.goal_pc, &inf.goal_pr);

  if (pose->valid == 0U)
  {
    return maze_cont_out(info, &inf, MAZE_WHY_POSE_INVALID, MAZE_CONT_NO_PATH);
  }
  maze_pose_to_map(pose, &east, &north);
  if (maze_cell_of(east, north, &cell) == 0U)
  {
    return maze_cont_out(info, &inf, MAZE_WHY_OUTSIDE, MAZE_CONT_ERROR);
  }
  if (inf.goal_pc < 0)
  {
    return maze_cont_out(info, &inf, MAZE_WHY_OUTSIDE, MAZE_CONT_ERROR);
  }

  /* Arrival is measured at the body centre. */
  if (maze_at_goal_center(pose) != 0U)
  {
    return maze_cont_out(info, &inf, MAZE_WHY_OK,
                         (maze_stopped(pose) != 0U) ? MAZE_CONT_FINISHED : MAZE_CONT_WAIT);
  }

  if (maze_walls_need_review())
  {
    return maze_cont_out(info, &inf, MAZE_WHY_WALL_REVIEW, MAZE_CONT_HOLD);
  }

  if (ogm_version() == 0U && s_wall_count == 0U)
  {
    return maze_cont_out(info, &inf, MAZE_WHY_MAP_EMPTY, MAZE_CONT_NO_PATH);
  }
  if (astar_grid_from_ogm(&s_cgrid) != 0)
  {
    return maze_cont_out(info, &inf, MAZE_WHY_GRID_ERROR, MAZE_CONT_ERROR);
  }
  maze_walls_apply_grid(&s_cgrid);
  if (inf.goal_pc >= 0)
  {
    inf.goal_blocked = astar_grid_blocked(&s_cgrid, (uint16_t)inf.goal_pc, (uint16_t)inf.goal_pr);
  }
  px = pose->x_mm;
  py = pose->y_mm;
  (void)astar_grid_relax_start(&s_cgrid, (int32_t)lroundf(px), (int32_t)lroundf(py));
  if (psm_clear(&s_cgrid, px, py, cosf(pose->heading_deg * (float)MAZE_RAD_PER_DEG),
                sinf(pose->heading_deg * (float)MAZE_RAD_PER_DEG)) == 0U)
  {
    s_cvalid = 0U;
    inf.astar = ASTAR_ERR_BLOCKED;
    inf.start_blocked = 1U;
    return maze_cont_out(info, &inf, MAZE_WHY_START_BLOCKED, MAZE_CONT_NO_PATH);
  }
  inf.start_blocked = 0U;   /* free, possibly after the local release */

  /* A short final adjustment targets the axle using the actual heading.
   * Ordinary final waypoints keep their historical arrival radius. */
  if (s_adjusting || (maze_stopped(pose) &&
      hypotf(px - gx, py - gy) <= MAZE_CENTER_FORWARD_MM + PATH_ARRIVE_MM))
  {
    if (!s_adjusting || path_arrived(pose, &s_adjust_point))
    {
      float heading = pose->heading_deg * (float)MAZE_RAD_PER_DEG;
      float ux = cosf(heading), uy = sinf(heading);
      float tx = gx - MAZE_CENTER_FORWARD_MM * ux;
      float ty = gy - MAZE_CENTER_FORWARD_MM * uy;
      float distance = hypotf(tx - px, ty - py);
      unsigned steps = (unsigned)ceilf(distance / PSM_SAMPLE_MM);

      if (steps == 0U)
      {
        return maze_cont_out(info, &inf, MAZE_WHY_ADJUST_BLOCKED, MAZE_CONT_NO_PATH);
      }
      for (unsigned i = 0U; i <= steps; i++)
      {
        float fraction = (float)i / (float)steps;
        if (!psm_clear(&s_cgrid, px + fraction * (tx - px), py + fraction * (ty - py), ux, uy))
        {
          s_adjusting = 0U;
          return maze_cont_out(info, &inf, MAZE_WHY_ADJUST_BLOCKED, MAZE_CONT_NO_PATH);
        }
      }
      s_adjust_point = (path_point_t){
        .x_mm = (int16_t)lroundf(tx), .y_mm = (int16_t)lroundf(ty),
        .flags = PATH_FLAG_FINAL | PATH_FLAG_ADJUST, .v_cap = path_vcap_encode(PATH_V_MIN_MM_S)
      };
      s_adjusting = 1U;
      s_cvalid = 0U;
      inf.changed = 1U;
    }
    pts[0] = s_adjust_point;
    *n = 1U;
    inf.ends_at_goal = 1U;
    return maze_cont_out(info, &inf, MAZE_WHY_OK, MAZE_CONT_DRIVE);
  }

  /* 1. Where is the car on the path it is following, and is that path still
   *    good on today's grid? */
  if (s_cvalid != 0U)
  {
    float d = 0.0f;

    s_cidx = psm_project(s_cpath, s_cn, s_cidx, MAZE_CONT_PROJ_WINDOW, px, py, &d);
    inf.offpath_mm = d;
    if (d > MAZE_CONT_OFFPATH_MM)
    {
      s_cvalid = 0U;
    }
    else
    {
      cost_kept = psm_cost(&s_cgrid, s_cpath, s_cn, s_cidx, px, py);
    }
  }

  /* 2. A fresh plan from where the car is to the goal cell centre. */
  s_cstats.plans++;
  ar = astar_plan(&s_cgrid, (int32_t)lroundf(px), (int32_t)lroundf(py),
                  (int32_t)lroundf(gx), (int32_t)lroundf(gy),
                  s_capts, MAZE_CONT_ASTAR_POINTS, &an, &ast);
  inf.astar = (int32_t)ar;
  inf.expanded = ast.expanded;
  /* A* exempts a blocked start / goal cell; report whether it had to. */
  inf.goal_blocked = ast.goal_unblocked;

  if ((ar == ASTAR_OK) && (an >= 1U))
  {
    psm_stats_t st;

    /* The body-centre pull-back is applied AFTER smoothing (see
     * maze_cont_pull_back).  Applying it to A*'s last raw segment, as the leg
     * mode does, was wrong here: the goal centre (2800,2800) sits on a corner
     * of the 100 mm planning lattice, so that segment is a 50-70 mm stub in an
     * arbitrary direction.  Host sim, 120 mm/s: the car approached heading
     * east, the pull-back went south, the body stopped 47 mm east of the goal
     * centre, and the run deadlocked on an already-reached FINAL point. */
    for (unsigned attempt = 0U; attempt < 2U; attempt++)
    {
      nn = (attempt == 0U)
           ? psm_build(&s_cgrid, s_capts, an, s_ctmp, PSM_MAX_POINTS, &st)
           : psm_build_without_shortcuts(&s_cgrid, s_capts, an, s_ctmp, PSM_MAX_POINTS, &st);
      if (nn < 1 || (attempt == 0U && st.los_points < an && st.corners_sharp != 0U))
      {
        continue;
      }
      nn = (int)maze_cont_pull_back(s_ctmp, (uint16_t)nn);
      cost_new = psm_cost(&s_cgrid, s_ctmp, (uint16_t)nn, 0U, px, py);
      if (cost_new != PSM_COST_BLOCKED)
      {
        inf.arcs = st.arcs;
        new_goal_end = ((ast.truncated == 0U) && (st.truncated == 0U)) ? 1U : 0U;
        break;
      }
      nn = 0;
    }
  }
  inf.cost_kept = cost_kept;
  inf.cost_new = (nn >= 1) ? cost_new : PSM_COST_BLOCKED;

  /* 3. Hysteresis, with the debounce for a blocked kept path and the tabu
   *    penalty for the place an earlier path was blocked (maze.h). */
  if (s_ctabu_left > 0U)
  {
    s_ctabu_left--;
  }
  if (nn >= 1)
  {
    if (s_cvalid == 0U)
    {
      adopt = 1U;
      s_cflip = 0U;
    }
    else if (cost_kept == PSM_COST_BLOCKED)
    {
      float ku = 0.0f;
      float kv = 0.0f;
      float nu = 0.0f;
      float nv = 0.0f;
      uint8_t reverse = 0U;

      if ((maze_path_dir(s_cpath, s_cn, s_cidx, px, py, &ku, &kv) != 0U) &&
          (maze_path_dir(s_ctmp, (uint16_t)nn, 0U, px, py, &nu, &nv) != 0U) &&
          (((ku * nu) + (kv * nv)) < MAZE_CONT_REVERSE_COS))
      {
        reverse = 1U;
      }
      if (reverse == 0U)
      {
        adopt = 1U;      /* same general direction: nothing to debounce */
        s_cflip = 0U;
      }
      else if ((uint8_t)(s_cflip + 1U) >= (uint8_t)MAZE_CONT_FLIP_CONFIRM)
      {
        /* Confirmed U-turn.  Remember where the old path was blocked. */
        adopt = 1U;
        s_cflip = 0U;
        maze_block_point(&s_cgrid, s_cpath, s_cn, s_cidx, px, py, &s_ctabu_x, &s_ctabu_y);
        s_ctabu_left = (uint8_t)MAZE_CONT_TABU_PLANS;
      }
      else
      {
        /* Not yet: stop, keep the blocked path, look again next period.  A
         * one-frame artefact clears itself here instead of costing two
         * 180-degree pivots. */
        s_cflip++;
        s_cstats.holds++;
        inf.hold = s_cflip;
        inf.cost_kept = cost_kept;
        inf.cost_new = cost_new;
        return maze_cont_out(info, &inf, MAZE_WHY_OK, MAZE_CONT_HOLD);
      }
    }
    else
    {
      uint32_t cost_cmp = cost_new;

      s_cflip = 0U;
      if ((s_ctabu_left > 0U) && (maze_path_hits_tabu(s_ctmp, (uint16_t)nn) != 0U))
      {
        cost_cmp = cost_new + (uint32_t)MAZE_CONT_TABU_PENALTY_MM;
        inf.tabu = 1U;
      }
      if (((cost_cmp * 100U) < (cost_kept * (100U - MAZE_CONT_SWITCH_PCT))) &&
          (cost_cmp < cost_kept) && ((cost_kept - cost_cmp) > MAZE_CONT_SWITCH_MM))
      {
        adopt = 1U;
      }
      else
      {
        s_cstats.kept++;
        if ((inf.tabu != 0U) &&
            ((cost_new * 100U) < (cost_kept * (100U - MAZE_CONT_SWITCH_PCT))) &&
            (cost_new < cost_kept) && ((cost_kept - cost_new) > MAZE_CONT_SWITCH_MM))
        {
          s_cstats.tabu_kept++;   /* would have turned back without the tabu */
        }
      }
    }
  }
  else
  {
    s_cflip = 0U;
  }

  if (adopt != 0U)
  {
    memcpy(s_cpath, s_ctmp, (size_t)nn * sizeof(s_cpath[0]));
    s_cn = (uint16_t)nn;
    s_cidx = 0U;
    s_cvalid = 1U;
    s_cgoal_end = new_goal_end;
    inf.changed = 1U;
    s_cstats.switches++;
  }
  else if ((s_cvalid == 0U) || (cost_kept == PSM_COST_BLOCKED))
  {
    /* Nothing usable: no fresh plan, and the kept one is gone or blocked. */
    s_cvalid = 0U;
    s_cstats.no_path++;
    if (ar == ASTAR_NO_PATH)
    {
      return maze_cont_out(info, &inf, MAZE_WHY_SEARCH_NO_PATH, MAZE_CONT_NO_PATH);
    }
    if (ar == ASTAR_OK)
    {
      /* A* answered but the smoothed path came out empty / unusable. */
      return maze_cont_out(info, &inf, MAZE_WHY_PATH_REJECTED, MAZE_CONT_NO_PATH);
    }
    return maze_cont_out(info, &inf,
                         (ar == ASTAR_ERR_OUTSIDE) ? MAZE_WHY_OUTSIDE : MAZE_WHY_GRID_ERROR,
                         MAZE_CONT_ERROR);
  }

  /* 4. The horizon. */
  *n = psm_horizon(s_cpath, s_cn, s_cidx, s_cgoal_end, s_cscale, pts, cap);
  inf.ends_at_goal = s_cgoal_end;
  inf.path_points = s_cn;
  inf.progress = s_cidx;
  inf.remaining_mm = psm_length(s_cpath, s_cn, s_cidx);

  return maze_cont_out(info, &inf, MAZE_WHY_OK, (*n > 0U) ? MAZE_CONT_DRIVE : MAZE_CONT_WAIT);
}

void maze_motion_from_rpm(int16_t rpm_l, int16_t rpm_r,
                         float *v_mm_s, float *w_dps)
{
  static const float circ_mm = BOARD_PI_F * BOARD_WHEEL_DIAMETER_MM;

  if ((v_mm_s == NULL) || (w_dps == NULL))
  {
    return;
  }

  /* mm/s = rpm * circumference / 60.  The guard wants the speed of the AXLE
   * (what pose measures and what the differential drive produces), not the
   * individual wheels. */
  *v_mm_s = (((float)rpm_l + (float)rpm_r) * 0.5f) * circ_mm / 60.0f;
  *w_dps = (((float)rpm_r - (float)rpm_l) * circ_mm / 60.0f)
           / BOARD_TRACK_WIDTH_MM * (float)MAZE_DEG_PER_RAD;
}

/* Check the quantized wheel command in world coordinates. Called by the
 * LiDAR task, which owns both map layers. */
static uint8_t maze_motion_clear(const pose_t *pose, int16_t left, int16_t right)
{
  if (!pose->valid || !ogm_valid()) { return 0U; }
  float v, w;
  maze_motion_from_rpm(left, right, &v, &w);
  w *= (float)MAZE_RAD_PER_DEG;
  float initial = pose->heading_deg * (float)MAZE_RAD_PER_DEG;
  float duration = (float)MAZE_GUARD_MAX_AGE_MS / 1000.0f +
                   fmaxf(fabsf(v) / MAZE_GUARD_BRAKE_MM_S2,
                         fabsf(w) / (MAZE_GUARD_BRAKE_DEG_S2 * (float)MAZE_RAD_PER_DEG)) * 0.5f;
  unsigned steps = 1U + (unsigned)(duration * (fabsf(v) + MAZE_CENTER_FORWARD_MM * fabsf(w)) / 10.0f);
  for (unsigned i = 0U; i <= steps; ++i)
  {
    float t = duration * (float)i / (float)steps;
    float heading = initial + w * t;
    float ux = cosf(heading), uy = sinf(heading);
    float x, y;
    if (fabsf(w) < 0.001f)
    {
      x = pose->x_mm + v * t * ux;
      y = pose->y_mm + v * t * uy;
    }
    else
    {
      x = pose->x_mm + v / w * (uy - sinf(initial));
      y = pose->y_mm + v / w * (cosf(initial) - ux);
    }
    if (!psm_clear(NULL, x, y, ux, uy)) { return 0U; }

    float cx = x + MAZE_CENTER_FORWARD_MM * ux;
    float cy = y + MAZE_CENTER_FORWARD_MM * uy;
    for (uint16_t e = 0; e < maze_wall_edge_total(); ++e)
    {
      if (s_wall_state[e] < 2U) { continue; }
      float x0, y0, x1, y1;
      maze_wall_edge(e, &x0, &y0, &x1, &y1);
      float dx = fmaxf(fmaxf(fminf(x0, x1) - cx, cx - fmaxf(x0, x1)), 0.0f);
      float dy = fmaxf(fmaxf(fminf(y0, y1) - cy, cy - fmaxf(y0, y1)), 0.0f);
      if (dx * dx + dy * dy < PSM_WALL_MM * PSM_WALL_MM) { return 0U; }
    }
  }
  return 1U;
}

uint8_t maze_motion_select(const pose_t *pose, nav_motion_t *candidate, nav_motion_t shorter)
{
  if (maze_motion_clear(pose, candidate->left_rpm, candidate->right_rpm)) { return 1U; }
  if ((shorter.left_rpm || shorter.right_rpm) &&
      shorter.epoch == candidate->epoch &&
      maze_motion_clear(pose, shorter.left_rpm, shorter.right_rpm))
  {
    *candidate = shorter;
    return 1U;
  }
  return 0U;
}

void maze_guard_arm(uint8_t on)
{
  s_guard_armed = (on != 0U) ? 1U : 0U;
  s_guard_prev = (int32_t)LIDAR_GUARD_ALLOW;   /* a new run captures its first veto */
}

uint8_t maze_guard_armed(void)
{
  return (s_guard_armed != 0U) ? 1U : 0U;
}

/* ---- field-log diagnostics (2026-12-08) ------------------------------------ */
static uint16_t maze_side_min(const uint16_t *dist_mm, const uint32_t *age_ms,
                              const uint8_t *has_return, int32_t centre_deg,
                              int32_t half_deg)
{
  int32_t a;
  uint16_t best = 0U;

  for (a = centre_deg - half_deg; a <= centre_deg + half_deg; a++)
  {
    /* guard bin (CCW, 0 = forward) -> sensor bin: the same mirror as below */
    uint32_t gun = (uint32_t)(((a % 360) + 360) % 360);
    uint32_t i = (MAZE_LIDAR_CW != 0) ? ((LIDAR_GUARD_BINS - gun) % LIDAR_GUARD_BINS) : gun;

    if ((has_return[i] != 0U) && (dist_mm[i] != 0U) &&
        ((float)dist_mm[i] >= SCAN_MIN_RANGE_MM) &&
        (age_ms[i] <= (uint32_t)MAZE_GUARD_SCAN_AGE_MS) &&
        ((best == 0U) || (dist_mm[i] < best)))
    {
      best = dist_mm[i];
    }
  }
  return best;
}

void maze_side_ranges(const uint16_t *dist_mm, const uint32_t *age_ms,
                      const uint8_t *has_return, maze_sides_t *out)
{
  if (out == NULL)
  {
    return;
  }
  out->left_mm = 0U;
  out->right_mm = 0U;
  out->front_mm = 0U;
  if ((dist_mm == NULL) || (age_ms == NULL) || (has_return == NULL))
  {
    return;
  }
  out->left_mm = maze_side_min(dist_mm, age_ms, has_return, 90, MAZE_SIDE_HALF_DEG);
  out->right_mm = maze_side_min(dist_mm, age_ms, has_return, -90, MAZE_SIDE_HALF_DEG);
  out->front_mm = maze_side_min(dist_mm, age_ms, has_return, 0, MAZE_FRONT_HALF_DEG);
}

static void maze_guard_capture(int32_t result, int16_t bin, const lidar_guard_motion_t *m,
                               const uint16_t *dist_mm, const uint32_t *age_ms,
                               const uint8_t *has_return, uint32_t now_ms)
{
  maze_guard_diag_t d;

  (void)memset(&d, 0, sizeof(d));
  d.t_ms = now_ms;
  d.result = result;
  d.beam_deg = -999;
  if (bin >= 0)
  {
    d.beam_deg = (int16_t)((bin > 180) ? (bin - 360) : bin);
    d.beam_mm = (uint16_t)((s_guard_scan.range_mm[bin] > 65535.0f) ? 65535.0f
                                                                     : s_guard_scan.range_mm[bin]);
    d.beam_age_ms = s_guard_scan.age_ms[bin];
  }
  d.req_v_mm_s = m->requested_linear_mm_s;
  d.req_w_dps = m->requested_angular_deg_s;
  d.meas_v_mm_s = m->measured_linear_mm_s;
  d.meas_w_dps = m->measured_angular_deg_s;
  maze_side_ranges(dist_mm, age_ms, has_return, &d.sides);
  d.seq = s_guard_diag_seq + 1U;
  /* Double buffer: the reader (PID task, higher priority) can preempt this
   * task but never the reverse, so writing the buffer it is NOT reading and
   * then flipping seq gives it a consistent copy without a lock. */
  s_guard_diag[d.seq & 1U] = d;
  s_guard_diag_seq = d.seq;      /* published last */
}

void maze_guard_diag(maze_guard_diag_t *out)
{
  uint32_t seq;

  if (out == NULL)
  {
    return;
  }
  seq = s_guard_diag_seq;
  *out = s_guard_diag[seq & 1U];
  out->seq = seq;
}

int32_t maze_guard_evaluate(const pose_t *pose, float req_v_mm_s,
                           float req_w_dps, const uint16_t *dist_mm,
                           const uint32_t *age_ms, const uint8_t *has_return,
                           uint32_t now_ms)
{
  lidar_guard_motion_t motion;
  uint32_t i;
  uint32_t no_return = 0U;
  int32_t result;

  if ((pose == NULL) || (dist_mm == NULL) || (age_ms == NULL) ||
      (has_return == NULL))
  {
    return (int32_t)LIDAR_GUARD_ERR_ARGUMENT;
  }

  if (s_guard_cfg_ready == 0U)
  {
    lidar_guard_default_config(&s_guard_cfg);
    /* Replace every CONFIRMED value, keep the module's engineering PLACEHOLDERS
     * (clearance, range error, reaction, brake rates) - see maze.h. */
    s_guard_cfg.body_radius_mm = MAZE_BODY_RADIUS_MM;
    s_guard_cfg.center_forward_mm = MAZE_CENTER_FORWARD_MM;
    s_guard_cfg.max_age_ms = MAZE_SCAN_MAX_AGE_MS;
    /* Margins, delay and braking: maze.h MAZE_GUARD_* (sweep and reasoning
     * there).  This has NO effect while the field runs on the 'u' bypass. */
    s_guard_cfg.clearance_mm = MAZE_GUARD_CLEARANCE_MM;
    s_guard_cfg.range_error_mm = MAZE_GUARD_RANGE_ERR_MM;
    s_guard_cfg.reaction_ms = MAZE_GUARD_REACTION_MS;
    s_guard_cfg.brake_mm_s2 = MAZE_GUARD_BRAKE_MM_S2;
    s_guard_cfg.brake_deg_s2 = MAZE_GUARD_BRAKE_DEG_S2;
    s_guard_cfg.max_age_ms = MAZE_GUARD_SCAN_AGE_MS;
    /* The module's own speed bounds (1000 mm/s, 360 deg/s) are left alone: they
     * are sanity limits, not tuning, and narrowing them to the controller's
     * clamps would turn a noisy pose reading into a spurious ERR_ARGUMENT veto
     * that ends the run for the wrong reason. */
    s_guard_cfg_ready = 1U;
  }

  /* 鎶?360 鏍奸浄杈惧浘缈昏瘧鎴?guard 鐨勮緭鍏ワ紝涓ゅ"棰勫鐞?蹇呴』鍜岃娴嬩繚鎸佸悓涓€濂楄鍒欙細
   *   (a) 椤烘椂閽?>閫嗘椂閽堥暅鍍忥細RPLidar 鐨勮搴︽槸椤烘椂閽堝澶х殑锛?
   *       guard 鐨?0 鍙?bin 鏄鍓嶆柟銆侀€嗘椂閽堝澶э紝鎵€浠?bin 瑕佹槧灏勬垚 (360-i)%360锛?
   *   (b) 鑷溅鍥炴尝杩囨护锛氳窛绂?< 150 mm 鐨勫洖娉㈡潵鑷溅浣撴湰韬紝鎸?鏃犲洖娉?澶勭悊锛?
   *       鍚﹀垯 guard 浼氬湪姣忎釜鏂瑰悜閮界湅鍒伴殰纰嶇墿銆佸姝ラ毦琛屻€?*/
  for (i = 0U; i < LIDAR_GUARD_BINS; i++)
  {
    /* i is the SENSOR's bin (its angle grows clockwise on the RPLidar);
     * `gun` is the guard's bin (counter-clockwise).  Mirroring here is the
     * one-line fix if a left-hand obstacle is reported as a right-hand one. */
    uint32_t gun = (MAZE_LIDAR_CW != 0) ? ((LIDAR_GUARD_BINS - i) % LIDAR_GUARD_BINS) : i;

    if ((has_return[i] != 0U) && (dist_mm[i] != 0U) &&
        ((float)dist_mm[i] >= SCAN_MIN_RANGE_MM))
    {
      s_guard_scan.state[gun] = (uint8_t)LIDAR_GUARD_HIT;
      s_guard_scan.range_mm[gun] = (float)dist_mm[i];
    }
    else
    {
      s_guard_scan.state[gun] = (uint8_t)LIDAR_GUARD_MISSING;
      s_guard_scan.range_mm[gun] = 0.0f;
      no_return++;
    }
    s_guard_scan.age_ms[gun] = age_ms[i];
  }

  motion.measured_linear_mm_s = pose->v_mm_s;
  motion.measured_angular_deg_s = pose->w_dps;
  motion.requested_linear_mm_s = req_v_mm_s;
  motion.requested_angular_deg_s = req_w_dps;

  int16_t bin;
  result = (int32_t)lidar_guard_evaluate_detail(&s_guard_cfg, &s_guard_scan, &motion, &bin);

  /* First veto of an episode, or the reason changed: record why, BEFORE the
   * verdict is published, so the PID task that acts on it finds the matching
   * snapshot.  Repeats of the same verdict every ~22 ms are not re-captured. */
  if ((result != (int32_t)LIDAR_GUARD_ALLOW) && (result != s_guard_prev))
  {
    maze_guard_capture(result, bin, &motion, dist_mm, age_ms, has_return, now_ms);
  }
  s_guard_prev = result;

  s_stats.guard_checks++;
  if (result != (int32_t)LIDAR_GUARD_ALLOW)
  {
    s_stats.guard_stops++;
  }
  s_stats.no_return_bins = no_return;
  s_stats.guard_result = result;

  return result;
}

void maze_note_blocked(void)
{
  s_stats.blocked++;
}

void maze_note_guard_us(uint32_t us)
{
  if (us > s_stats.guard_us_max)
  {
    s_stats.guard_us_max = us;
  }
}

void maze_get_stats(maze_stats_t *out)
{
  if (out == NULL)
  {
    return;
  }
  memcpy(out, &s_stats, sizeof(*out));
  out->state = (uint8_t)s_maze.state;
  out->goal_col = (uint8_t)s_maze.cfg.goal.col;
  out->goal_row = (uint8_t)s_maze.cfg.goal.row;
}

