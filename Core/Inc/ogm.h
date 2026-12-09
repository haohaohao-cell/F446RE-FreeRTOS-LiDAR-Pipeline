/* -----------------------------------------------------------------------------
 * ogm.h - the 2-D occupancy grid map (OGM): 360 LiDAR ranges -> log-odds cells.
 *
 * WHY THIS FILE EXISTS
 * --------------------
 * Brief section 5b names three things this project did not have: a 2-D occupancy
 * grid, A* on that grid, and ICP scan matching.  Until now the firmware kept a
 * 360-bin polar scan and a four-edge-per-cell boolean in flood_nav - enough to
 * drive a corridor, not enough to be called a map.  This module is the map.
 *
 * WHAT IT IS
 * ----------
 * A fixed-window, 50 mm, int8 log-odds occupancy grid in the POSE frame
 * (pose.h: +x right, +y forward, origin = the axle/LiDAR origin at power-up).
 * One ray from one bearing:
 *   - each valid return adds l_free before its one-cell endpoint margin,
 *   - a hit in range adds l_occ to the endpoint cell,
 *   - a no-echo or discarded beam leaves the grid untouched.
 * Values saturate, so a cell that is seen many times cannot overflow, and one
 * noisy scan cannot flip a wall that has been confirmed repeatedly.
 *
 * MEMORY AND RESOLUTION (design decision D1, Docs/AMR_Project_Plan_CN.md)
 * ----------------------------------------------------------------------
 * 80 x 80 x 1 byte = 6 400 B, i.e. 4.0 m x 4.0 m at 50 mm.  The alternative
 * (the reference simulation's 30 mm) would be 20 KB+ for the same field and is
 * not affordable: bss is already 69 352 B of the 128 KB on this part.  50 mm is
 * still 1/14 of a 700 mm corridor, so a corridor and the wall beside it cannot
 * share a cell.
 *
 * WHY 0.05 LOG-ODDS UNITS: the parameters from the reference simulation
 * (l_occ +0.85, l_free -0.4, clamp +-4.0) are exact multiples of 0.05, so they
 * are stored as +17 / -8 / +-80 with no rounding error at all.  p >= 0.65
 * (occupied) is log-odds >= +0.619, i.e. >= +13 in these units; p <= 0.35 is
 * <= -13.  int8 halves the memory of an int16 grid and costs nothing here.
 *
 * COORDINATES
 * -----------
 * The window is given by its lower-left corner and size, both in the POSE frame.
 * Cell (0,0) covers [min_x, min_x+50) x [min_y, min_y+50); cell (c,r) is at
 * min + c*50, min + r*50.  Nothing in this file knows about maze cells,
 * flood_nav, heading presets or the chassis: the caller supplies the window and
 * the LiDAR handedness.  That is what keeps it host-testable (CODING_STANDARDS
 * 9.1) and what lets A* reuse it without a second map.
 *
 * OWNERSHIP / THREADING
 * ---------------------
 * One writer: the LiDAR task (app_rtos.c), inside the maze-run window only.
 * Readers: the A-star planner from the PathGen task, the 1 Hz statistics line,
 * and the host tests.  A reader may observe a half-updated grid (one int8 at a time is
 * torn-free, but a whole scan is not atomic).  That is acceptable for planning -
 * the collision guard, not the map, is what stops the car - and ogm_version()
 * lets a caller detect that the grid moved while it was planning.
 *
 * WHAT IS NOT HERE: A* (astar.c), ICP (icp.c), LiDAR filtering (scan_filter.c),
 * and anything that talks to a UART, DMA, RTOS or the HAL.
 * -------------------------------------------------------------------------- */

#ifndef OGM_H
#define OGM_H

#include <stdint.h>

#include "pose.h"

/* ========================================================================== */
/* 1. Geometry and tuning (all of it reasoned, none of it measured on the car) */
/* ========================================================================== */

/* Cell size.  Fixed at compile time on purpose: every array below is sized for
 * it, and a runtime resolution would turn a 6.4 KB budget into a memory question
 * the compiler cannot answer.  Change it and the RAM budget in README section 9
 * changes with it. */
#define OGM_RES_MM              50

/* Window capacity.  OGM_MAX_COLS * OGM_MAX_ROWS * 1 byte = 6 400 B of .bss.
 * 80 cells = 4.0 m per side; the 5x5 / 700 mm field is 3.5 m outer-wall to
 * outer-wall, so this holds the field plus a 250 mm margin on each side.  A
 * field that does not fit is clipped (ogm_stats_t.clipped) rather than silently
 * mis-registered. */
#define OGM_MAX_COLS            80U
#define OGM_MAX_ROWS            80U

/* Log-odds in 0.05 units.  See the header comment for why these are exact. */
#define OGM_L_OCC               17      /* +0.85 per hit                     */
#define OGM_L_FREE             (-8)     /* -0.40 per cell traversed           */
#define OGM_L_MIN              (-80)    /* -4.00                              */
#define OGM_L_MAX                80     /* +4.00                              */
#define OGM_OCC_LOGODDS          13     /* p >= 0.65  (0.619 rounds up)       */
#define OGM_FREE_LOGODDS       (-13)    /* p <= 0.35                          */

/* A return closer than this is the robot's own bracket, screws and ribbon
 * cable, not the world: the same measured 150 mm the collision gate uses
 * (maze.h MAZE_SELF_RANGE_MM).  Such a ray is dropped entirely - it must not
 * paint an occupied cell around the robot, and it must not paint free space
 * either, because the ray never left the body. */
#define OGM_SELF_RANGE_MM      150

/* Cap the work for a valid return. A farther measured hit contributes free
 * evidence up to the capped endpoint margin. */
#define OGM_MAX_RANGE_MM       4000

/* Evidence older than this is not integrated.  One LiDAR revolution is 100 ms
 * and the parser task runs every ~22 ms, so 250 ms is "two revolutions stale";
 * the collision guard uses a stricter 200 ms for the same reason. */
#define OGM_STALE_MS           250U

/* ========================================================================== */
/* 2. Types                                                                   */
/* ========================================================================== */
typedef enum
{
  OGM_UNKNOWN = 0,
  OGM_FREE = 1,
  OGM_OCCUPIED = 2
} ogm_cell_t;

/* The rectangle the map covers, in the pose frame, in millimetres. */
typedef struct
{
  int32_t  min_x_mm;   /* pose-frame x of the left edge of column 0          */
  int32_t  min_y_mm;   /* pose-frame y of the bottom edge of row 0           */
  uint16_t cols;       /* 1..OGM_MAX_COLS                                    */
  uint16_t rows;       /* 1..OGM_MAX_ROWS                                    */
} ogm_window_t;

typedef struct
{
  ogm_window_t window;
  uint8_t      lidar_cw; /* 1 = bin index grows CLOCKWISE (the RPLidar C1 as
                          * mounted: measured twice, README "known limits").
                          * Beam 0 is assumed to look along the car's forward
                          * axis (+y of the pose frame). */
} ogm_config_t;

typedef struct
{
  uint32_t updates;       /* ogm_update() calls that integrated anything     */
  uint32_t rays;          /* rays integrated, summed over all updates        */
  uint32_t skipped_stale; /* rays dropped for age                            */
  uint32_t skipped_self;  /* rays dropped for OGM_SELF_RANGE_MM              */
  uint32_t skipped_invalid;/* rays dropped for a bad distance / no window    */
  uint32_t occupied;      /* cells at OGM_OCCUPIED right now                 */
  uint32_t free;          /* cells at OGM_FREE right now                     */
  uint32_t known;         /* occupied + free                                 */
  uint32_t us_max;        /* worst caller-measured ogm_update() cost         */
  uint32_t version;       /* bumps after every integrated update             */
  uint16_t cols;
  uint16_t rows;
  uint8_t  valid;         /* a window is configured                         */
  uint8_t  clipped;       /* the requested field did not fit the window      */
} ogm_stats_t;

/* ========================================================================== */
/* 3. Lifecycle                                                               */
/* ========================================================================== */
/* Zero everything.  Call once from app_rtos_init() (or any host test). */
void ogm_init(void);

/* Configure the window.  Returns 0 on success.
 *
 * THE MAP SURVIVES A RUN, exactly like the planner's edge map (maze.c): if the
 * window is identical to the current one the grid is KEPT, so the return leg
 * (Exit -> Start) plans on the map the outward leg built.  A different window
 * clears the grid, because the cells no longer mean the same places.
 *
 * Errors: -1 NULL, -2 empty/invalid window, -3 window area over capacity. */
int ogm_begin(const ogm_config_t *cfg);

/* Throw the map away.  Called from the same places that call
 * maze_forget_map(): 'Z', console 'c', power-up, or a field reconfiguration.
 * The window stays configured, the cells go back to OGM_UNKNOWN. */
void ogm_forget(void);
uint16_t ogm_clear_near_segment(float x0_mm, float y0_mm, float x1_mm,
                                float y1_mm, float radius_mm);
/* Single-writer snapshot: export in the lidar task, restore with stream off. */
typedef struct {
  ogm_config_t cfg;
  uint32_t version;
  int8_t cells[OGM_MAX_ROWS][OGM_MAX_COLS];
} ogm_image_t;
int ogm_export(ogm_image_t *im);
int ogm_restore(const ogm_image_t *im, const ogm_config_t *expected);

uint8_t ogm_valid(void);

/* Stream gate, independent of the collision guard.  A maze run turns this on
 * after ogm_begin() and off when it ends; the LiDAR task integrates a scan only
 * while it is on.  It exists because the field currently needs the 'u' guard
 * BYPASS (self-occlusion) - tying the map to the guard would mean no map at
 * all on the only configuration the car can drive today. */
void    ogm_stream_arm(uint8_t on);
uint8_t ogm_stream_armed(void);

/* ========================================================================== */
/* 4. Mapping                                                                 */
/* ========================================================================== */
/* Integrate one 360-bin snapshot.  dist_mm/age_ms/has_return are exactly the
 * arrays lidar_get_scan_aged() fills (0 mm + has_return 0 = no echo),
 * or the filtered arrays. SCAN_DISCARDED from sensor_filter.h skips the ray.
 *
 * `now_ms` is accepted for symmetry with the rest of the firmware; the age
 * array is already relative to "now", so it is not used to reject anything and
 * exists so the signature does not change if per-bin stamps are needed later.
 *
 * Single writer (LiDAR task), and only while a maze run owns the car. */
void ogm_update(const pose_t *pose, const uint16_t *dist_mm,
                const uint32_t *age_ms, const uint8_t *has_return,
                uint32_t now_ms);

/* Same update, but only bearings [slice, slice+1) of `slices` (360/slices of
 * them). Pass the exact snapshot tick used to compute age_ms; the same
 * timestamp at a bearing contributes only once. The board measured 10-24 ms for a full 360-ray sweep at -O0, which
 * preempted the 50 ms tasks; the firmware now calls slice 0..3 on consecutive
 * blocks, so each block pays ~1/4 and a full sweep still finishes in four
 * blocks (~165 ms, 20 mm of travel at 120 mm/s).  Tests and any caller that
 * wants the whole sweep use ogm_update(). */
void ogm_update_sliced(const pose_t *pose, const uint16_t *dist_mm,
                       const uint32_t *age_ms, const uint8_t *has_return,
                       uint32_t now_ms, uint8_t slice, uint8_t slices);
void ogm_update_sliced_filtered(const pose_t *pose, const uint16_t *dist_mm,
                                const uint32_t *age_ms, const uint8_t *has_return,
                                uint32_t now_ms, uint8_t slice, uint8_t slices,
                                const uint8_t *skip_return);

void ogm_update_sliced_owned(const pose_t *pose, const uint16_t *dist_mm,
                             const uint32_t *age_ms, const uint8_t *has_return,
                             uint32_t now_ms, uint8_t slice, uint8_t slices,
                             const uint16_t *owners);
void ogm_retire_wall_hits(uint16_t owner);
void ogm_note_wall_update(void);

/* Caller-measured cost of the last update (DWT on the board), for the 1 Hz
 * line.  Kept out of ogm_update() so the module stays free of cycle counters. */
void ogm_note_update_us(uint32_t us);

/* The caller built a window smaller than the field (a 32x32 field at 700 mm is
 * 22 m and cannot fit 80 cells).  Set this so the 1 Hz line and the report can
 * say the map is partial instead of implying it covers the whole field. */
void ogm_note_clipped(uint8_t clipped);

uint32_t ogm_version(void);

/* ========================================================================== */
/* 5. Queries                                                                 */
/* ========================================================================== */
ogm_cell_t ogm_cell_state(uint16_t col, uint16_t row);
int8_t     ogm_logodds(uint16_t col, uint16_t row);

/* Pose-frame millimetres -> cell.  Returns 0 when outside the window. */
uint8_t ogm_world_to_cell(float x_mm, float y_mm, uint16_t *col, uint16_t *row);

/* 1 when the cell containing (x,y) is OGM_FREE (p <= 0.35). */
uint8_t ogm_is_free(float x_mm, float y_mm);

/* Chebyshev clearance in cells from (col,row) to the nearest OCCUPIED cell,
 * searched up to max_cells.  Returns max_cells when nothing is that close.
 * O(n^2) on purpose: it is a diagnostic / test helper, A* uses a one-pass
 * inflation instead (astar.c). */
uint16_t ogm_clearance_cells(uint16_t col, uint16_t row, uint16_t max_cells);

void ogm_get_stats(ogm_stats_t *out);
const ogm_window_t *ogm_get_window(void);

/* Read-only pointer to one row of raw log-odds (OGM_MAX_COLS entries, only
 * the first window.cols meaningful), or NULL outside the window.  For bulk
 * readers (astar_grid_from_ogm): one call per row instead of one
 * ogm_cell_state() call per cell, which at -O0 was most of a re-plan. */
const int8_t *ogm_row(uint16_t row);

/* ========================================================================== */
/* 6. Host/field export (no stdio: the caller owns the sink)                  */
/* ========================================================================== */
/* A write sink.  The host test passes a FILE*; the firmware can pass a UART
 * logger.  `text` is NUL-terminated and may contain newlines.  Return value of
 * the callbacks is ignored. */
typedef void (*ogm_write_fn)(void *ctx, const char *text);

/* PGM (P2, ASCII) so the map can be looked at with any image viewer and
 * compared side by side with the reference simulation.  Row 0 of the image is
 * the NORTH edge (the PGM's y axis grows down, the pose frame's grows up), so
 * the picture has the same orientation as the field.  205 = unknown,
 * 254 = free, 0 = occupied (the ROS map_server convention). */
int ogm_export_pgm(ogm_write_fn fn, void *ctx);

/* One character per `step` cells, plus a header line with the window.  ' ' unknown,
 * '.' free, '#' occupied.  For a serial console where a PGM is not an option. */
int ogm_export_ascii(ogm_write_fn fn, void *ctx, uint8_t step);

#endif /* OGM_H */
