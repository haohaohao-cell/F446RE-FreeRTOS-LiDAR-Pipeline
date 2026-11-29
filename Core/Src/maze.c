/* -----------------------------------------------------------------------------
 * maze.c - pose <-> map transform, flood_nav planning, LiDAR edge observation
 *          and the lidar_guard veto.  See maze.h for the contract.
 *
 * DELIBERATELY DEPENDENT ON: pose.h (a plain struct), path.h (waypoint type),
 * board_pins.h (wheel geometry - the host tests substitute their own copy).
 * DELIBERATELY INDEPENDENT OF: HAL, FreeRTOS, the LiDAR driver, the motor.
 * The firmware calls into here with snapshots; nothing here blocks, allocates
 * or touches hardware, which is why tools/host_tests can link the real file.
 * -------------------------------------------------------------------------- */

#include "maze.h"
#include "board_pins.h"

#include <math.h>
#include <string.h>

#define MAZE_RAD_PER_DEG  0.01745329251994329577
#define MAZE_DEG_PER_RAD  57.29577951308232088

/* Direction unit vectors in the map's (east, north) frame, indexed exactly like
 * flood_nav_direction_t: NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3. */
static const int8_t MAZE_DIR_E[4] = { 0, 1, 0, -1 };
static const int8_t MAZE_DIR_N[4] = { 1, 0, -1, 0 };

/* The RPLidar family spins CLOCKWISE seen from above, so the reported angle
 * grows clockwise while lidar_guard (and the map here) measure angles
 * counter-clockwise.  MAZE_LIDAR_CW = 1 feeds bin b to the guard as bin
 * (360 - b) and rotates observations by -b degrees; if a scan with a known
 * object on the left ends up on the right, this constant is the whole fix. */
#define MAZE_LIDAR_CW      1

/* ========================================================================== */
/* internal state                                                             */
/* ========================================================================== */
typedef struct
{
  flood_nav_config_t cfg;
  uint8_t            initialized;
  maze_state_t       state;
  uint8_t            goal_col;
  uint8_t            goal_row;
} maze_int_t;

static maze_int_t  s_maze;
static maze_stats_t s_stats;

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
static flood_nav_direction_t maze_heading_from_pose(const pose_t *pose)
{
  int32_t steps = (int32_t)lroundf((pose->heading_deg - 90.0f) / 90.0f);
  int32_t a = (int32_t)s_maze.cfg.initial_heading;
  int32_t d = (a - steps) % 4;

  if (d < 0)
  {
    d += 4;
  }
  return (flood_nav_direction_t)d;
}

static uint8_t maze_cell_of(float east, float north, flood_nav_cell_t *cell)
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

static uint8_t maze_neighbor(flood_nav_cell_t cell, unsigned int direction,
                            flood_nav_cell_t *out)
{
  *out = cell;
  switch (direction)
  {
    case (unsigned int)FLOOD_NAV_NORTH:
      if (cell.row == 1U) { return 0U; }
      out->row--;
      return 1U;
    case (unsigned int)FLOOD_NAV_EAST:
      if (cell.col == s_maze.cfg.cols) { return 0U; }
      out->col++;
      return 1U;
    case (unsigned int)FLOOD_NAV_SOUTH:
      if (cell.row == s_maze.cfg.rows) { return 0U; }
      out->row++;
      return 1U;
    case (unsigned int)FLOOD_NAV_WEST:
      if (cell.col == 1U) { return 0U; }
      out->col--;
      return 1U;
    default:
      return 0U;
  }
}

/* ========================================================================== */
/* field seeding                                                              */
/* ========================================================================== */
static uint8_t maze_in_cross(flood_nav_cell_t cell)
{
  return ((cell.col == MAZE_CROSS_COL) || (cell.row == MAZE_CROSS_ROW)) ? 1U : 0U;
}

/* One bit per (row, direction, column): row -> 4 bytes, one byte per direction,
 * bit (col - 1) inside it.  32 x 32 x 4 bits = 128 bytes.
 *
 * WHY A BITMAP AND NOT "IS THE CELL ON THE CROSS"
 * -----------------------------------------------
 * The observer used to skip every edge whose two cells were not both on the
 * cross, as a way of protecting the pre-seeded field layout from a 5 m ray that
 * would otherwise "confirm OPEN" over the open floor beyond the tape.  That
 * test is a property of the 3x3 teaching field: MAZE_CROSS_COL/ROW are literal
 * 2s, so on the 5x5 the project actually runs in, every edge outside column 2
 * and row 2 was silently dropped and the map could never be learned at all
 * (tools/host_tests/test_maze.c: test_observe_5x5()).
 *
 * So the gate is now exactly what it always meant: "the field layout already
 * decided this edge".  Nothing else is protected, and a grid that seeds nothing
 * (any size other than the shipped cross) can learn every edge it sees.
 *
 * The column has to be in the index, not just the row: a first version kept 4
 * bits per row and immediately marked the start cell's corridor edge too,
 * because some other cell in the same row was seeded.  That is what
 * test_observe() caught. */
static uint8_t s_seeded_edge[FLOOD_NAV_MAX_ROWS][4];

/* ---- abandoned legs (2026-11-28) -----------------------------------------
 * The collision guard only vetoes motion; it never says "this edge is a wall".
 * Without recording that somewhere, a run ends at the first veto - which on an
 * unknown map means the very first wall the planner optimistically drove at.
 * maze_abandon_leg() turns one veto into one piece of map evidence, and a cell
 * that keeps getting refused into a cell that is not worth trying again.
 *
 * Ownership: the last-leg record is written by maze_plan_leg() and read by
 * maze_abandon_leg(); both are called from the PathGen task.  flood_nav_observe
 * is only ever called from that task, which is the same rule the rest of this
 * file follows. */
static flood_nav_cell_t s_last_cell;
static uint8_t          s_last_dir;
static uint8_t          s_last_valid;
static uint8_t          s_cell_fail[FLOOD_NAV_MAX_ROWS][FLOOD_NAV_MAX_COLS];

static void maze_seed_mark(flood_nav_cell_t cell, unsigned int d){
  if ((cell.row < 1U) || (cell.row > FLOOD_NAV_MAX_ROWS) ||
      (cell.col < 1U) || (cell.col > FLOOD_NAV_MAX_COLS) || (d > 3U))
  {
    return;
  }
  s_seeded_edge[cell.row - 1U][d] |= (uint8_t)(1U << (cell.col - 1U));
}

static uint8_t maze_seed_marked(flood_nav_cell_t cell, unsigned int d)
{
  if ((cell.row < 1U) || (cell.row > FLOOD_NAV_MAX_ROWS) ||
      (cell.col < 1U) || (cell.col > FLOOD_NAV_MAX_COLS) || (d > 3U))
  {
    return 0U;
  }
  return ((s_seeded_edge[cell.row - 1U][d] & (uint8_t)(1U << (cell.col - 1U))) != 0U) ? 1U : 0U;
}

/* Edges the car has actually DRIVEN ACROSS, same layout as s_seeded_edge.
 *
 * WHY (2026-11-28, first field session)
 * -------------------------------------
 * After a successful leg the run reported, at the cell it had just reached,
 * "west is a wall" - about the very edge it had crossed a second earlier.  The
 * contradiction sealed the path back, and the next cell then came out with
 * three walls, so the planner reported NO_PATH after two perfect legs.
 *
 * Driving across an edge is the strongest evidence that exists about it: the
 * chassis physically fitted through.  A single scan is comparatively weak - the
 * car stops 45 mm short of the cell centre and its heading carries a few
 * degrees of residue, which is enough to aim rays at the wrong edge.  So a
 * traversed edge is recorded as OPEN and the observer is not allowed to
 * overwrite it, exactly like the pre-seeded edges. */
static uint8_t s_traversed_edge[FLOOD_NAV_MAX_ROWS][4];

static uint8_t maze_traversed_marked(flood_nav_cell_t cell, unsigned int d)
{
  if ((cell.row < 1U) || (cell.row > FLOOD_NAV_MAX_ROWS) ||
      (cell.col < 1U) || (cell.col > FLOOD_NAV_MAX_COLS) || (d > 3U))
  {
    return 0U;
  }
  return ((s_traversed_edge[cell.row - 1U][d] & (uint8_t)(1U << (cell.col - 1U))) != 0U) ? 1U : 0U;
}

static void maze_traversed_mark(flood_nav_cell_t cell, unsigned int d)
{
  if ((cell.row < 1U) || (cell.row > FLOOD_NAV_MAX_ROWS) ||
      (cell.col < 1U) || (cell.col > FLOOD_NAV_MAX_COLS) || (d > 3U))
  {
    return;
  }
  s_traversed_edge[cell.row - 1U][d] |= (uint8_t)(1U << (cell.col - 1U));
}

/* ---- the map that outlives one run (2026-11-29) ---------------------------
 * WHY THIS EXISTS
 * ---------------
 * Brief section 5b: explore Start->Exit, then use THAT MAP to drive back.  The
 * planner's goal is fixed by flood_nav_init() and cannot be changed, so the
 * return leg needs a second init, and a second init resets the whole map to
 * "perimeter WALL, everything else UNKNOWN" (flood_nav.c: flood_nav_init).
 *
 * So the map is kept here, in the one file that already owns every write to the
 * planner: two bits per cell edge, all 32x32 of them, 1 KB.  Every confirmation
 * goes through maze_map_observe() below, which records it in this copy as well;
 * maze_edge_replay() then feeds the copy back into a freshly initialised
 * planner.
 *
 * WHY BOTHER - could the observer not just re-learn it?
 * ----------------------------------------------------
 * Not for free: re-learning costs the exploration of the first run.  On the
 * 2026-11-28 field run the first leg was 41 planning steps and ~70 s; the return
 * has every edge already known, so the planner picks a route on the first call.
 * That is the whole point of the requirement.
 *
 * WHAT INVALIDATES IT: a moved pose origin ('Z' / 'c' / power cycle) or a
 * changed field geometry - see maze_begin().  The map is anchored to the cell
 * grid the pose origin sits in, so once the origin moves, every edge in here is
 * in the wrong place and must be dropped, not reinterpreted. */
#define MAZE_EDGE_SLOTS   (FLOOD_NAV_MAX_COLS * FLOOD_NAV_MAX_ROWS * 4U)

static uint8_t  s_edge_bits[(MAZE_EDGE_SLOTS + 3U) / 4U];   /* 2 bits per edge  */
static uint32_t s_edge_known;                               /* edges with a value */

static uint8_t maze_edge_slot_valid(flood_nav_cell_t cell, unsigned int d)
{
  return ((cell.row >= 1U) && (cell.row <= FLOOD_NAV_MAX_ROWS) &&
          (cell.col >= 1U) && (cell.col <= FLOOD_NAV_MAX_COLS) &&
          (d <= 3U)) ? 1U : 0U;
}

/* Slot layout is fixed at the maximum grid size so the packing does not depend
 * on the configured field: same index for the same edge in every run. */
static uint32_t maze_edge_slot(flood_nav_cell_t cell, unsigned int d)
{
  return ((((uint32_t)cell.row - 1U) * FLOOD_NAV_MAX_COLS) +
          ((uint32_t)cell.col - 1U)) * 4U + d;
}

static flood_nav_edge_t maze_edge_get(flood_nav_cell_t cell, unsigned int d)
{
  uint32_t slot;

  if (maze_edge_slot_valid(cell, d) == 0U)
  {
    return FLOOD_NAV_UNKNOWN;
  }
  slot = maze_edge_slot(cell, d);
  return (flood_nav_edge_t)((s_edge_bits[slot >> 2U] >>
                             (uint8_t)((slot & 3U) * 2U)) & 3U);
}

static void maze_edge_put(flood_nav_cell_t cell, unsigned int d,
                          flood_nav_edge_t edge)
{
  uint32_t slot;
  uint8_t  shift;
  uint8_t *byte;

  if (maze_edge_slot_valid(cell, d) == 0U)
  {
    return;
  }
  slot = maze_edge_slot(cell, d);
  shift = (uint8_t)((slot & 3U) * 2U);
  byte = &s_edge_bits[slot >> 2U];

  if ((maze_edge_get(cell, d) == FLOOD_NAV_UNKNOWN) &&
      (edge != FLOOD_NAV_UNKNOWN))
  {
    s_edge_known++;
  }
  *byte = (uint8_t)((*byte & (uint8_t)~(uint8_t)(3U << shift)) |
                    (uint8_t)(((uint8_t)edge & 3U) << shift));
}

/* One confirmed edge: the planner, and the copy that survives the next init.
 * flood_nav_observe() mirrors an edge to its neighbour (its own invariant), so
 * the copy mirrors too - that is what makes a replay idempotent. */
static flood_nav_result_t maze_map_observe(flood_nav_cell_t cell,
                                           unsigned int d,
                                           flood_nav_edge_t edge)
{
  flood_nav_result_t result = flood_nav_observe(cell, (flood_nav_direction_t)d,
                                               edge);

  if (result == FLOOD_NAV_READY)
  {
    flood_nav_cell_t neighbour;

    maze_edge_put(cell, d, edge);
    if (maze_neighbor(cell, d, &neighbour) != 0U)
    {
      maze_edge_put(neighbour, (d + 2U) & 3U, edge);
    }
  }
  return result;
}

/* After flood_nav_init(): put the kept map back.  Plain flood_nav_observe() is
 * used on purpose - the copy is already the source of truth here, so this must
 * not count or reshape it. */
static void maze_edge_replay(void)
{
  uint16_t row;
  uint16_t col;

  for (row = 1U; row <= s_maze.cfg.rows; row++)
  {
    for (col = 1U; col <= s_maze.cfg.cols; col++)
    {
      flood_nav_cell_t cell;
      unsigned int d;

      cell.col = col;
      cell.row = row;
      for (d = 0U; d < 4U; d++)
      {
        flood_nav_edge_t edge = maze_edge_get(cell, d);

        if (edge == FLOOD_NAV_UNKNOWN)
        {
          continue;
        }
        (void)flood_nav_observe(cell, (flood_nav_direction_t)d, edge);
      }
    }
  }
}

/* Is the kept map still in the frame the pose is in?  Only the GOAL may change
 * between the two legs of a round trip, so it is deliberately not compared. */
static uint8_t maze_same_field(const flood_nav_config_t *a,
                               const flood_nav_config_t *b)
{
  return ((a->cols == b->cols) && (a->rows == b->rows) &&
          (a->cell_mm == b->cell_mm) &&
          (a->start.col == b->start.col) && (a->start.row == b->start.row) &&
          (a->initial_heading == b->initial_heading)) ? 1U : 0U;
}

void maze_forget_map(void)
{
  memset(s_edge_bits, 0, sizeof(s_edge_bits));
  s_edge_known = 0U;
  memset(s_traversed_edge, 0, sizeof(s_traversed_edge));
  memset(s_cell_fail, 0, sizeof(s_cell_fail));
  s_last_valid = 0U;
}

uint32_t maze_map_edges(void)
{
  return s_edge_known;
}

/* Wall off every edge that leaves the cross, so the planner cannot cut a
 * diagonal across the four corner cells - which are outside the tape and lead
 * straight off the field.  Corridor edges are left UNKNOWN on purpose: the
 * first leg then reports READY_UNVERIFIED and only the LiDAR can turn it into
 * READY, which is exactly the hand-off the component documents.
 *
 * This pretends to know ONE field.  For a different grid, change maze.h and
 * replace this function - it is the only place that encodes the cross. */
static void maze_seed_field(void)
{
  uint16_t row;
  uint16_t col;

  /* Nothing is protected until this function says so.  A grid other than the
   * shipped cross therefore leaves the bitmap empty and every edge observable,
   * which is what a real maze needs. */
  memset(s_seeded_edge, 0, sizeof(s_seeded_edge));

  if ((s_maze.cfg.cols != MAZE_DEFAULT_COLS) ||
      (s_maze.cfg.rows != MAZE_DEFAULT_ROWS) ||
      (s_maze.cfg.start.col != MAZE_START_COL) ||
      (s_maze.cfg.start.row != MAZE_START_ROW))
  {
    return;   /* not the shipped field: seed nothing, let the LiDAR decide */
  }

  for (row = 1U; row <= s_maze.cfg.rows; row++)
  {
    for (col = 1U; col <= s_maze.cfg.cols; col++)
    {
      flood_nav_cell_t cell;
      unsigned int d;

      cell.col = col;
      cell.row = row;

      if (maze_in_cross(cell) == 0U)
      {
        continue;
      }

      for (d = 0U; d < 4U; d++)
      {
        flood_nav_cell_t neighbour;

        if (maze_neighbor(cell, d, &neighbour) == 0U)
        {
          continue;   /* perimeter: flood_nav already walls it            */
        }
        if (maze_in_cross(neighbour) == 0U)
        {
          (void)maze_map_observe(cell, d, FLOOD_NAV_WALL);
          /* BOTH sides: the observer walks every cell and every direction, so
           * marking only the inside would let the outside cell rewrite the
           * edge on the very next scan. */
          maze_seed_mark(cell, d);
          maze_seed_mark(neighbour, (d + 2U) & 3U);
        }
      }
    }
  }
}

/* ========================================================================== */
/* public: lifecycle                                                          */
/* ========================================================================== */
void maze_init(void)
{
  memset(&s_maze, 0, sizeof(s_maze));
  memset(&s_stats, 0, sizeof(s_stats));
  memset(s_seeded_edge, 0, sizeof(s_seeded_edge));
  maze_forget_map();
  s_maze.state = MAZE_STATE_IDLE;
  s_maze.goal_col = (uint8_t)MAZE_DEFAULT_GOAL_COL;
  s_maze.goal_row = (uint8_t)MAZE_DEFAULT_GOAL_ROW;
  s_stats.goal_col = s_maze.goal_col;
  s_stats.goal_row = s_maze.goal_row;
  s_stats.guard_result = (int32_t)LIDAR_GUARD_ALLOW;
}

int maze_begin(const flood_nav_config_t *cfg)
{
  uint8_t keep;

  if (cfg == NULL)
  {
    return -1;
  }
  if (cfg->initial_heading > FLOOD_NAV_WEST)
  {
    return -1;
  }

  /* flood_nav_init() validates the rest and leaves its previous state intact
   * when the config is bad, so a rejected run cannot destroy a good one. */
  if (flood_nav_init(cfg) != FLOOD_NAV_READY)
  {
    s_maze.state = MAZE_STATE_ERROR;
    return -1;
  }

  /* Decide BEFORE s_maze.cfg is replaced: maze_same_field() asks whether the
   * kept map still describes the grid the new run is going to use.  Same field
   * and a moved goal is the return leg, and that is exactly when the map must
   * survive. */
  keep = ((s_maze.initialized != 0U) &&
          (maze_same_field(&s_maze.cfg, cfg) != 0U)) ? 1U : 0U;

  s_maze.cfg = *cfg;
  s_maze.initialized = 1U;
  s_maze.state = MAZE_STATE_RUNNING;
  s_maze.goal_col = (uint8_t)cfg->goal.col;
  s_maze.goal_row = (uint8_t)cfg->goal.row;

  s_stats.runs++;
  s_stats.run_legs = 0U;
  s_stats.state = (uint8_t)MAZE_STATE_RUNNING;
  s_stats.goal_col = s_maze.goal_col;
  s_stats.goal_row = s_maze.goal_row;

  if (keep != 0U)
  {
    maze_edge_replay();
  }
  else
  {
    /* A new field, or the pose origin moved: the old edges are in the wrong
     * places, and a wrong wall is worse than no wall (the planner would route
     * around a corridor that is actually open).  Forget, do not translate. */
    maze_forget_map();
  }

  /* "Carried" means the run inherited knowledge, not merely that the frame
   * matched: an emptied map has nothing to hand over.  Set before the field
   * seeding below, which adds edges of its own. */
  s_stats.map_carried = ((keep != 0U) && (s_edge_known > 0U)) ? 1U : 0U;
  s_stats.map_inherited_edges = s_edge_known;

  maze_seed_field();
  return 0;
}

/* Called by the run loop when a leg completes: the edge the planner crossed is
 * now known OPEN with the strongest evidence available (the chassis went
 * through it).  Recorded in both directions, because flood_nav stores an edge
 * once per side. */
void maze_note_traversed(void)
{
  flood_nav_cell_t neighbour;

  if (s_last_valid == 0U)
  {
    return;
  }
  if (maze_neighbor(s_last_cell, s_last_dir, &neighbour) == 0U)
  {
    return;
  }
  maze_traversed_mark(s_last_cell, s_last_dir);
  maze_traversed_mark(neighbour, (s_last_dir + 2U) & 3U);
  (void)maze_map_observe(s_last_cell, s_last_dir, FLOOD_NAV_OPEN);
  (void)maze_map_observe(neighbour, (s_last_dir + 2U) & 3U, FLOOD_NAV_OPEN);
}

void maze_stop(maze_state_t reason)
{
  s_maze.state = reason;
  s_stats.state = (uint8_t)reason;

  switch (reason)
  {
    case MAZE_STATE_DONE:
      s_stats.runs_done++;
      break;
    case MAZE_STATE_NO_PATH:
      s_stats.no_path++;
      break;
    case MAZE_STATE_TIMEOUT:
      s_stats.timeouts++;
      break;
    default:
      /* BLOCKED / IDLE / ERROR are counted where they happen. */
      break;
  }
}

/* ========================================================================== */
/* public: one planning step                                                  */
/* ========================================================================== */
/* flood_nav's FINISHED rule is about the BODY centre, because that is what the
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

int maze_plan_leg(const pose_t *pose, path_point_t *pts, uint16_t max_points,
                  maze_leg_result_t *kind)
{
  flood_nav_location_t location;
  flood_nav_step_t     step;
  flood_nav_result_t   result;
  flood_nav_cell_t     cell;
  float east;
  float north;
  float target_x;
  float target_y;
  float dx;
  float dy;
  float len;
  float fx;
  float fy;
  int n;

  if ((pose == NULL) || (pts == NULL) || (kind == NULL))
  {
    return -1;
  }
  *kind = MAZE_LEG_ERROR;

  if (s_maze.initialized == 0U)
  {
    return -1;
  }

  maze_pose_to_map(pose, &east, &north);

  if (maze_cell_of(east, north, &cell) == 0U)
  {
    /* Dead reckoning says we left the map: no map entry can be trusted after
     * that, so refuse instead of picking an edge cell. */
    return -1;
  }

  memset(&location, 0, sizeof(location));
  location.cell = cell;
  location.heading = maze_heading_from_pose(pose);
  location.east_mm = (int32_t)lroundf(east);
  location.north_mm = (int32_t)lroundf(north);
  location.at_goal_center = maze_at_goal_center(pose);
  location.stopped = maze_stopped(pose);

  if (flood_nav_set_location(&location) != FLOOD_NAV_READY)
  {
    return -1;
  }

  result = flood_nav_next(&step);
  switch (result)
  {
    case FLOOD_NAV_READY:
    case FLOOD_NAV_READY_UNVERIFIED:
      /* In the goal cell, at the goal centre, but still rolling.  flood_nav's
       * FINISHED rule also needs `stopped`, so this case fell through to
       * "drive to the goal centre" - a target about 45 mm ahead - and the next
       * cycle did the same thing again.
       *
       * MEASURED, from tools/logs/console_20261128_185544.txt: the 2026-11-28
       * run emitted "leg -> 2756,2793 (1 waypoints)" 29 times in a row at the
       * exit, and the whole burst lasted one second (seven lines of the 1 Hz
       * block, i.e. one block, sit inside it).  The axle crept 16 mm over those
       * 29 legs.  Note it was NOT the 30 mm centre tolerance that failed: at
       * (2746,2790) with the body centre 45 mm ahead, the body was ~10 mm from
       * the goal centre.  What failed was `stopped`, and every re-plan then
       * commanded 40 mm/s at a target 45 mm ahead - a loop that feeds itself.
       *
       * Nothing has to be driven: the previous leg's last waypoint has already
       * been reached, so the controller is braking.  Report WAIT, let it settle,
       * and the next call is FINISHED. */
      if ((cell.col == s_maze.cfg.goal.col) &&
          (cell.row == s_maze.cfg.goal.row) &&
          (location.at_goal_center != 0U))
      {
        *kind = MAZE_LEG_WAIT;
        return 0;
      }
      break;

    case FLOOD_NAV_FINISHED:
      *kind = MAZE_LEG_FINISHED;
      return 0;

    case FLOOD_NAV_NO_PATH:
      *kind = MAZE_LEG_NO_PATH;
      return 0;

    case FLOOD_NAV_NEED_LOCATION:
      *kind = MAZE_LEG_NEED_LOCATION;
      return 0;

    default:
      return -1;
  }

  /* Remember what the planner asked for, so a leg the collision guard refuses
   * can be recorded as a wall in the direction it was going (see
   * maze_abandon_leg).  Both writers live in the PathGen task, so no lock. */
  s_last_cell = cell;
  s_last_dir = (uint8_t)step.direction;
  s_last_valid = 1U;

  /* flood_nav names a CELL CENTRE for the BODY centre, in map millimetres
   * relative to the start cell centre.  Two conversions are needed before it
   * can be a waypoint the controller understands. */
  maze_map_to_pose((float)step.east_mm, (float)step.north_mm, &target_x, &target_y);

  dx = target_x - pose->x_mm;
  dy = target_y - pose->y_mm;
  len = sqrtf((dx * dx) + (dy * dy));

  if (len > 1.0f)
  {
    fx = dx / len;
    fy = dy / len;
  }
  else
  {
    /* Degenerate: use the direction of the first hop of the route. */
    float fux;
    float fuy;
    float fvx;
    float fvy;
    uint8_t d = (uint8_t)step.direction;

    maze_axes_f(&fux, &fuy, &fvx, &fvy);
    fx = ((float)MAZE_DIR_E[d] * fux) + ((float)MAZE_DIR_N[d] * fuy);
    fy = ((float)MAZE_DIR_E[d] * fvx) + ((float)MAZE_DIR_N[d] * fvy);
  }

  /* SAME SHIFT AS IN maze.h: P_axle = C_cell - 45 mm * f. */
  target_x -= MAZE_CENTER_FORWARD_MM * fx;
  target_y -= MAZE_CENTER_FORWARD_MM * fy;

  n = path_generate_line((int16_t)lroundf(pose->x_mm), (int16_t)lroundf(pose->y_mm),
                         (int16_t)lroundf(target_x), (int16_t)lroundf(target_y),
                         pts, max_points);
  if (n < 0)
  {
    return -1;
  }
  if (n == 0)
  {
    /* Already standing on the target: nothing to drive, ask the caller to wait
     * and re-plan (this is the coast-down case at the goal centre). */
    *kind = MAZE_LEG_WAIT;
    return 0;
  }

  *kind = MAZE_LEG_PATH;
  s_stats.legs++;
  s_stats.run_legs++;
  return n;
}

/* ========================================================================== */
/* public: confirm cell edges from one LiDAR snapshot                         */
/* ========================================================================== */
/* What the last observation wrote, so the console can say which edges it
 * decided and the next field session does not have to guess (see maze.h). */
static uint16_t s_obs_col;
static uint16_t s_obs_row;
static uint8_t  s_obs_wall;
static uint8_t  s_obs_open;
static uint8_t  s_obs_valid;

uint16_t maze_observe_scan(const pose_t *pose, const uint16_t *dist_mm,
                           const uint32_t *age_ms, const uint8_t *has_return)
{
  flood_nav_cell_t cell;
  float east;
  float north;
  float cell_mm;
  float forward_deg;
  uint8_t wall_mask = 0U;
  uint8_t open_mask = 0U;
  uint16_t submitted = 0U;
  unsigned int d;

  if ((pose == NULL) || (dist_mm == NULL) || (age_ms == NULL) ||
      (has_return == NULL) || (s_maze.initialized == 0U))
  {
    return 0U;
  }

  maze_pose_to_map(pose, &east, &north);
  if (maze_cell_of(east, north, &cell) == 0U)
  {
    return 0U;
  }

  cell_mm = (float)s_maze.cfg.cell_mm;

  /* Map angle (CCW from east) of the car's forward axis.  At power-up the
   * forward axis is the initial heading, whose angle is 90 - 90*initial
   * (N = 90, E = 0, S = -90, W = 180), and every degree of counter-clockwise
   * body rotation adds one degree to that map angle.  Beam 0 is assumed to look
   * straight ahead, so beam b points at forward_deg -/+ b degrees. */
  forward_deg = (90.0f - (90.0f * (float)s_maze.cfg.initial_heading)) +
                (pose->heading_deg - 90.0f);

  for (d = 0U; d < 4U; d++)
  {
    flood_nav_cell_t neighbour;
    float ne = (float)MAZE_DIR_E[d];
    float nn = (float)MAZE_DIR_N[d];
    float te = nn;      /* tangent = normal rotated -90 deg in (east, north) */
    float tn = -ne;
    float mx;
    float my;
    uint16_t wall = 0U;
    uint16_t open = 0U;
    uint16_t b;

    if (maze_neighbor(cell, d, &neighbour) == 0U)
    {
      continue;   /* perimeter edge: no cell behind it to confirm */
    }
    if ((maze_seed_marked(cell, d) != 0U) || (maze_traversed_marked(cell, d) != 0U))
    {
      /* Decided already, by the field layout or by driving through it.  A 5 m
       * ray over open floor would happily "confirm" the first kind OPEN, and a
       * scan with a few degrees of heading residue would flip the second kind
       * to WALL and seal the path the car just used.  Both win over the scan.
       * See s_seeded_edge and s_traversed_edge. */
      continue;
    }
    /* Midpoint of this edge, relative to the start cell centre (the frame
     * flood_nav uses). */
    mx = (((float)cell.col - (float)s_maze.cfg.start.col) * cell_mm) +
         (0.5f * cell_mm * ne);
    my = (((float)s_maze.cfg.start.row - (float)cell.row) * cell_mm) +
         (0.5f * cell_mm * nn);

    for (b = 0U; b < LIDAR_GUARD_BINS; b++)
    {
      float angle_sign = (MAZE_LIDAR_CW != 0) ? -1.0f : 1.0f;
      float angle_deg;
      float angle_rad;
      float dx;
      float dy;
      float denom;
      float t_edge;
      float px;
      float py;
      float lateral;

      if (age_ms[b] > MAZE_SCAN_MAX_AGE_MS)
      {
        continue;   /* no evidence: this is how a rolling map lies */
      }

      angle_deg = forward_deg + (angle_sign * (float)b);
      angle_rad = angle_deg * (float)MAZE_RAD_PER_DEG;
      dx = cosf(angle_rad);
      dy = sinf(angle_rad);

      /* Ray/plane intersection: a ray nearly parallel to the edge says nothing
       * about that edge. */
      denom = (dx * ne) + (dy * nn);
      if (maze_abs(denom) < 0.2f)
      {
        continue;
      }
      t_edge = (((mx - east) * ne) + ((my - north) * nn)) / denom;
      if (t_edge <= 0.0f)
      {
        continue;   /* the edge is behind this beam */
      }

      px = east + (dx * t_edge);
      py = north + (dy * t_edge);
      lateral = ((px - mx) * te) + ((py - my) * tn);
      if (maze_abs(lateral) > (MAZE_OBS_HALF_WIDTH * cell_mm))
      {
        continue;   /* corner or a neighbouring edge, not this one */
      }

      if ((has_return[b] != 0U) && ((float)dist_mm[b] < MAZE_SELF_RANGE_MM))
      {
        /* The robot's own chassis (see MAZE_SELF_RANGE_MM): this ray never
         * left the body, so it says nothing about the edge either way.
         *
         * Without this the observer treats a 94 mm self-return as "an echo
         * before the 350 mm edge plane" and votes WALL - which, on 2026-11-28,
         * walled off the start cell's only exit and made maze_run() report
         * "no route to 5,1" before the car had moved a millimetre.
         * The guard applies the same rule; the two paths must agree. */
        continue;
      }

      if (has_return[b] != 0U)
      {
        float range = (float)dist_mm[b];

        if (range < (t_edge - MAZE_OBS_BAND_MM))
        {
          wall++;          /* echo before the edge: something is in the way */
        }
        else if (range > (t_edge + MAZE_OBS_BAND_MM))
        {
          open++;          /* the beam got past the edge */
        }
        else
        {
          wall++;          /* echo right at the edge plane */
        }
      }
      else if (t_edge <= MAZE_NORETURN_FREE_MM)
      {
        open++;            /* no echo and the edge is inside the assumed free
                            * range - same assumption the guard makes */
      }
      else
      {
        /* too far to claim anything */
      }
    }

    /* MAJORITY, not "any dissent vetoes" (2026-11-28, first field session).
     *
     * The old rule was: OPEN needs three votes and ZERO wall votes.  On the
     * real maze that turned a clearly open edge into a wall - 68 rays said the
     * beam got past the edge and 8 said it did not, and the 8 won.  Those 8
     * were corner returns landing within MAZE_OBS_BAND_MM of the edge plane
     * (walls of the neighbouring cell, seen past the corner), which happen on
     * every real edge and are not evidence that the edge is closed.
     *
     * A pure majority still keeps the asymmetry that matters: a tie writes
     * nothing, so a genuinely ambiguous edge stays UNKNOWN and the planner has
     * to treat it as unverified rather than trusting it. */
    if ((wall >= MAZE_OBS_MIN_VOTES) && (wall > open))
    {
      if (maze_map_observe(cell, d, FLOOD_NAV_WALL) == FLOOD_NAV_READY)
      {
        submitted++;
        s_stats.walls_seen++;
        wall_mask |= (uint8_t)(1U << d);
      }
    }
    else if ((open >= MAZE_OBS_MIN_VOTES) && (open > wall))
    {
      if (maze_map_observe(cell, d, FLOOD_NAV_OPEN) == FLOOD_NAV_READY)
      {
        submitted++;
        open_mask |= (uint8_t)(1U << d);
      }
    }
    else
    {
      /* not enough evidence: leave the edge UNKNOWN */
    }
  }

  if (submitted > 0U)
  {
    s_obs_col = cell.col;
    s_obs_row = cell.row;
    s_obs_wall = wall_mask;
    s_obs_open = open_mask;
    s_obs_valid = 1U;
  }

  s_stats.observations += submitted;
  return submitted;
}

uint8_t maze_observe_last(uint8_t *col, uint8_t *row,
                          uint8_t *wall_mask, uint8_t *open_mask)
{
  if (s_obs_valid == 0U)
  {
    return 0U;
  }
  if (col != NULL)       { *col = (uint8_t)s_obs_col; }
  if (row != NULL)       { *row = (uint8_t)s_obs_row; }
  if (wall_mask != NULL) { *wall_mask = s_obs_wall; }
  if (open_mask != NULL) { *open_mask = s_obs_open; }
  return 1U;
}

/* ========================================================================== */
/* public: abandoned legs                                                     */
/* ========================================================================== */
uint8_t maze_abandon_leg(void)
{
  flood_nav_cell_t cell;
  unsigned int d;
  uint8_t sealed = 0U;

  if (s_last_valid == 0U)
  {
    return 0U;   /* nothing planned yet: no direction to blame */
  }

  cell = s_last_cell;

  /* The motion the planner asked for was refused, so that edge is not free.
   * This is weaker evidence than a LiDAR vote - the obstacle may be an
   * obstacle rather than a wall - but flood_nav only has two states, and
   * "do not drive into it again" is the useful one. */
  (void)maze_map_observe(cell, s_last_dir, FLOOD_NAV_WALL);

  if ((cell.row >= 1U) && (cell.row <= FLOOD_NAV_MAX_ROWS) &&
      (cell.col >= 1U) && (cell.col <= FLOOD_NAV_MAX_COLS))
  {
    uint8_t *fails = &s_cell_fail[cell.row - 1U][cell.col - 1U];

    if (*fails < 255U)
    {
      (*fails)++;
    }

    if (*fails >= (uint8_t)MAZE_FAIL_LIMIT)
    {
      /* Refused MAZE_FAIL_LIMIT times from the same cell: stop spending the
       * battery on it.  Sealing all four edges makes flood_nav route around it
       * instead of oscillating between two equally bad choices. */
      for (d = 0U; d < 4U; d++)
      {
        (void)maze_map_observe(cell, d, FLOOD_NAV_WALL);
      }
      sealed = 1U;
    }
  }

  s_stats.blocked++;
  s_last_valid = 0U;   /* one refusal, one wall: do not reuse it */
  return sealed;
}

/* ========================================================================== */
/* public: guard                                                              */
/* ========================================================================== */
static lidar_guard_config_t s_guard_cfg;
static lidar_guard_scan_t   s_guard_scan;
static uint8_t              s_guard_cfg_ready;
static volatile uint32_t    s_guard_armed;
static volatile uint32_t    s_guard_value;      /* lidar_guard_result_t */
static volatile uint32_t    s_guard_stamp_ms;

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

void maze_guard_arm(uint8_t on)
{
  s_guard_armed = (on != 0U) ? 1U : 0U;
}

uint8_t maze_guard_armed(void)
{
  return (s_guard_armed != 0U) ? 1U : 0U;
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
    /* The module's own speed bounds (1000 mm/s, 360 deg/s) are left alone: they
     * are sanity limits, not tuning, and narrowing them to the controller's
     * clamps would turn a noisy pose reading into a spurious ERR_ARGUMENT veto
     * that ends the run for the wrong reason. */
    s_guard_cfg_ready = 1U;
  }

  for (i = 0U; i < LIDAR_GUARD_BINS; i++)
  {
    /* i is the SENSOR's bin (its angle grows clockwise on the RPLidar);
     * `gun` is the guard's bin (counter-clockwise).  Mirroring here is the
     * one-line fix if a left-hand obstacle is reported as a right-hand one. */
    uint32_t gun = (MAZE_LIDAR_CW != 0) ? ((LIDAR_GUARD_BINS - i) % LIDAR_GUARD_BINS) : i;

    if ((has_return[i] != 0U) && (dist_mm[i] != 0U) &&
        ((float)dist_mm[i] >= MAZE_SELF_RANGE_MM))
    {
      s_guard_scan.state[gun] = (uint8_t)LIDAR_GUARD_HIT;
      s_guard_scan.range_mm[gun] = (float)dist_mm[i];
    }
    else
    {
      /* No echo, OR an echo from inside the shell the robot already occupies.
       *
       * WHY THE SECOND CASE IS GROUPED WITH "NO ECHO" (2026-11-28)
       * ---------------------------------------------------------
       * The sensor sits inside the chassis and sees its own bracket, screws and
       * ribbon cable at 81-94 mm.  Those returns are closer than
       * MAZE_BODY_RADIUS_MM (100), i.e. they come from inside the volume the
       * robot already fills, so they carry nothing a collision gate can act on:
       * by the time something external is that close, contact has happened.
       * Feeding them as HIT made the guard veto EVERY motion in EVERY
       * direction, and the car could not drive at all.
       *
       * They are therefore handled exactly like a no-return bin - CLEAR with
       * the assumed free range of maze.h section 3a - so the component keeps
       * its normal behaviour for everything the robot can actually hit.  This
       * is scan pre-processing (brief section 5a) in the ADAPTER; do not "fix"
       * it by widening body_radius and do not edit lidar_guard. */
      s_guard_scan.state[gun] = (uint8_t)LIDAR_GUARD_CLEAR;
      s_guard_scan.range_mm[gun] = MAZE_NORETURN_FREE_MM;
      no_return++;
    }
    s_guard_scan.age_ms[gun] = age_ms[i];
  }

  motion.measured_linear_mm_s = pose->v_mm_s;
  motion.measured_angular_deg_s = pose->w_dps;
  motion.requested_linear_mm_s = req_v_mm_s;
  motion.requested_angular_deg_s = req_w_dps;

  result = (int32_t)lidar_guard_evaluate(&s_guard_cfg, &s_guard_scan, &motion);

  s_stats.guard_checks++;
  if (result != (int32_t)LIDAR_GUARD_ALLOW)
  {
    s_stats.guard_stops++;
  }
  s_stats.no_return_bins = no_return;
  s_stats.guard_result = result;

  /* Publish value first, timestamp second: a reader that sees a new timestamp
   * sees the matching value. */
  s_guard_value = (uint32_t)result;
  s_guard_stamp_ms = now_ms;   /* 0 means "never" - do not publish a zero tick */

  return result;
}

int32_t maze_guard_last(uint32_t now_ms, uint32_t *age_ms)
{
  uint32_t stamp_a = s_guard_stamp_ms;
  int32_t  value = (int32_t)s_guard_value;
  uint32_t stamp_b = s_guard_stamp_ms;

  if (stamp_a != stamp_b)
  {
    /* The writer got a word in between; take the pair that matches. */
    stamp_a = stamp_b;
    value = (int32_t)s_guard_value;
  }

  if (age_ms != NULL)
  {
    *age_ms = (stamp_a == 0U) ? 0xFFFFFFFFU : (now_ms - stamp_a);
  }
  return value;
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
  out->goal_col = s_maze.goal_col;
  out->goal_row = s_maze.goal_row;
  out->edges_known = s_edge_known;
}
