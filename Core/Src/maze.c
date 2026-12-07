/* =============================================================================
 * 銆愪腑鏂囧璇汇€憁aze.c 鈥斺€?瀵艰埅閫傞厤灞傦細浣嶅Э <-> 鍦板浘銆佽竟瑙傛祴銆侀槻鎾為棬閫傞厤
 *
 * 杩欎釜鏂囦欢鑷繁涓?鍙戞槑"绠楁硶锛屽畠鏄妸鍑犱釜鐙珛妯″潡绮樿捣鏉ョ殑閭ｄ竴灞傦紝
 * 浣嗛」鐩噷鏈€闅剧殑宸ョ▼闂鍑犱箮閮藉湪杩欓噷锛?
 *
 * 1) 涓ゅ鍧愭爣绯荤殑鎹㈢畻
 *    浣嶅Э绯伙細+x 鍚戝彸銆?y 鍚戣溅澶淬€佽搴︿粠 +x 閫嗘椂閽堬紙鏁板鎯緥锛夈€?
 *    鍦板浘绯伙細涓?E)/鍖?N) 涓鸿酱锛屾牸瀛愮敤 (鍒?col, 琛?row) 缂栧彿锛岃鍙峰悜鍗楀澶с€?
 *    涓婄數鏃惰溅澶存湞鍚戠敱閰嶇疆 initial_heading 缁欏畾锛屼簬鏄?浣嶅Э"鍜?鍦板浘"涔嬮棿
 *    鍙樊涓€涓棆杞煩闃碘€斺€攎aze_axes_f() 灏辨槸閭ｄ釜鐭╅樀銆?
 *
 * 2) 杞村績 vs 杞︿綋涓績锛堝樊 45 mm锛?
 *    浣嶅Э鏉ヨ嚜杞酱锛岃€?鏍间腑蹇?鎸囩殑鏄溅浣撲腑蹇冿紝鎺у埗鍣ㄥ張鏁呮剰鍋滃湪绂荤洰鏍?
 *    45 mm 澶勶紙缁欏埞杞︾暀璺濈锛夈€傛墍浠ュ垽鏂?鍒版病鍒版牸涓績"蹇呴』鍏堟妸浣嶅Э娌?
 *    杞﹀ご鏂瑰悜鍓嶇Щ 45 mm锛屽惁鍒欐案杩滀笉鍒扳€斺€旇繖涓?45 鍦?maze.h 鍜?path.c 閲?
 *    蹇呴』涓€鑷达紝鏄吀鍨嬬殑"涓€涓父鏁颁袱澶勭敤銆佽皝鏀硅皝璐熻矗"銆?
 *
 * 3) 鐢ㄤ竴甯?360掳 鎵弿鍒ゅ畾褰撳墠鏍肩殑鍥涙潯杈癸紙maze_observe_scan锛?
 *    瀵规瘡鏉¤竟鍙栦腑鐐癸紝鎶?360 鏉熼€愪竴鍜?杈规墍鍦ㄧ洿绾?姹備氦锛?
 *      鍥炴尝璺濈 < 浜ょ偣璺濈 - 瀹瑰樊  -> 澧欏湪杈瑰墠闈?  -> 鎶?WALL
 *      鍥炴尝璺濈 > 浜ょ偣璺濈 + 瀹瑰樊  -> 鍏夋潫瓒婅繃浜嗚竟 -> 鎶?OPEN
 *      宸笉澶?                    -> 澧欏氨鍦ㄨ竟骞抽潰涓?-> 鎶?WALL
 *    鐒跺悗鍋?澶氭暟鎶曠エ"锛氳嚦灏?3 绁ㄤ笖姣斿鏂瑰鎵嶅啓杩涘湴鍥俱€備负浠€涔堣澶氭暟鑰屼笉鏄?
 *    "涓€绁ㄥ惁鍐?锛氱湡瀹炲瑙掍細鍦ㄨ竟骞抽潰闄勮繎浜х敓灏戦噺鍋囧洖娉紝瀹炴祴 8 绁ㄥ亣澧?
 *    骞叉帀浜?68 绁ㄧ湡寮€鈥斺€旇繖鏉¤鍒欐槸 2026-11-28 瀹炶溅璺戝嚭鏉ョ殑鏁欒銆?
 *
 * 4) 涓夌璇佹嵁鐨勫彲淇″害鎺掑簭
 *    棰勭疆杈癸紙鏁欏鍦哄湴锛?> 瀹為檯寮€杩囧幓鐨勮竟锛堣溅閮界┛杩囧幓浜嗭紝鏈€寮猴級 > 闆疯揪瑙傛祴銆?
 *    鍓嶄袱绉嶄竴鏃︽爣璁帮紝瑙傛祴灏变笉璁告敼鍐欙紝鍚﹀垯涓€娆″櫔澹版壂鎻忓氨鑳芥妸璧拌繃鐨勮矾灏佹銆?
 *
 * 5) 璺ㄤ袱瓒熺殑鍦板浘锛坰_edge_bits锛? bit/杈癸紝32x32x4 杈?= 1 KB锛?
 *    绗竴瓒?Start->Exit 寤哄浘锛岀浜岃稛 Exit->Start 鐩存帴澶嶇敤锛涘彧鏈?
 *    鍦哄湴鍙傛暟鍙樹簡鎴栦綅濮垮師鐐硅娓呴浂('Z')鎵嶄細涓㈠純銆?
 *
 * 6) 闃叉挒闂ㄩ€傞厤锛坢aze_guard_evaluate锛?
 *    - 闆疯揪椤烘椂閽堛€乬uard 閫嗘椂閽堬紝闀滃儚涓€娆★紙MAZE_LIDAR_CW锛夛紱
 *    - 灏忎簬 150 mm 鐨勫洖娉㈡槸杞︿綋鑷繁锛堟敮鏋?绾跨紗锛夛紝褰撴垚"鏃犲洖娉?锛?
 *    - 绠楀畬鎶婂垽瀹氬拰鏃跺埢鍙戝竷鍑哄幓锛屾帶鍒朵换鍔″彧璇荤粨璁猴紝涓嶅湪杩欓噷绠椼€?
 * ========================================================================== */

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
#include "astar.h"
#include "board_pins.h"

#include <math.h>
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

/* Direction unit vectors in the map's (east, north) frame, indexed exactly like
 * flood_nav_direction_t: NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3. */
static const int8_t MAZE_DIR_E[4] = { 0, 1, 0, -1 };
static const int8_t MAZE_DIR_N[4] = { 1, 0, -1, 0 };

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
  flood_nav_config_t cfg;
  uint8_t            initialized;
  maze_state_t       state;
  uint8_t            goal_col;
  uint8_t            goal_row;
} maze_int_t;

static maze_int_t  s_maze;
static maze_stats_t s_stats;

/* Planner mode, MAZE_PLANNER_* (maze.h section 7).  Default since 2026-12-06:
 * continuous.  Only the PathGen task reads it while planning; the console
 * writes one byte. */
static uint8_t s_astar_planner = (uint8_t)MAZE_PLANNER_CONT;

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

/* 鍦板浘姣背鍧愭爣 -> 鏍煎瓙缂栧彿銆?
 * 鍘熺偣(0,0)鏄?璧风偣鏍间腑蹇?锛屾墍浠?east/cell 鍥涜垗浜斿叆灏辨槸"寰€涓滆法浜嗗嚑鏍?锛?
 * 琛屽彿鍒欑浉鍙嶏細鍖椾负姝ｃ€佽鍙峰悜鍗楀澶э紝鍥犳鏄?start.row - north/cell銆?
 * 瓒婄晫杩斿洖 0锛氫綅濮夸竴鏃﹁窇鍑哄湴鍥撅紝浠讳綍鏍煎瓙鍒ゆ柇閮戒笉鍙俊锛屽畞鍙嫆缁濄€?*/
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

/* ---- sticky walls (2026-12-06) --------------------------------------------
 * Every edge that has ever been recorded WALL, one bit per (row, direction,
 * column) - uint32_t so all 32 columns fit.  Painted into the continuous
 * planner's A* grid on every plan (maze_cont_paint_walls); see maze.h,
 * "CONFIRMED WALLS ARE PERMANENT".  Unlike s_edge_bits, a later OPEN vote does
 * NOT clear a bit here: only a traversal or a forgotten map does. */
static uint32_t s_wall_sticky[FLOOD_NAV_MAX_ROWS][4];
static uint32_t s_wall_sticky_n;
/* Set while maze_abandon_leg() writes its walls: a guard veto is weaker
 * evidence than a scan (it may be a box, or a whole cell sealed after
 * MAZE_FAIL_LIMIT refusals, including the edge the car came in by), so it
 * steers flood_nav but is not made permanent in the A* grid. */
static uint8_t  s_sticky_off;

static uint8_t maze_sticky_get(flood_nav_cell_t cell, unsigned int d)
{
  if (maze_edge_slot_valid(cell, d) == 0U)
  {
    return 0U;
  }
  return ((s_wall_sticky[cell.row - 1U][d] & (1UL << (cell.col - 1U))) != 0UL) ? 1U : 0U;
}

static void maze_sticky_put(flood_nav_cell_t cell, unsigned int d, uint8_t on)
{
  uint32_t bit;

  if (maze_edge_slot_valid(cell, d) == 0U)
  {
    return;
  }
  bit = 1UL << (cell.col - 1U);
  if (on != 0U)
  {
    if ((s_wall_sticky[cell.row - 1U][d] & bit) == 0UL)
    {
      s_wall_sticky_n++;
    }
    s_wall_sticky[cell.row - 1U][d] |= bit;
  }
  else
  {
    if ((s_wall_sticky[cell.row - 1U][d] & bit) != 0UL)
    {
      s_wall_sticky_n--;
    }
    s_wall_sticky[cell.row - 1U][d] &= ~bit;
  }
}

uint32_t maze_sticky_walls(void)
{
  return s_wall_sticky_n;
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
    uint8_t has_neighbour = maze_neighbor(cell, d, &neighbour);

    maze_edge_put(cell, d, edge);
    if (has_neighbour != 0U)
    {
      maze_edge_put(neighbour, (d + 2U) & 3U, edge);
    }
    /* Sticky: a WALL is remembered for the A* grid even if a later vote says
     * OPEN.  A traversed edge is never made sticky - the chassis went through
     * it, which outranks any scan (same rule as the observers). */
    if ((edge == FLOOD_NAV_WALL) && (s_sticky_off == 0U) &&
        (maze_traversed_marked(cell, d) == 0U))
    {
      maze_sticky_put(cell, d, 1U);
      if (has_neighbour != 0U)
      {
        maze_sticky_put(neighbour, (d + 2U) & 3U, 1U);
      }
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
  memset(s_wall_sticky, 0, sizeof(s_wall_sticky));
  s_wall_sticky_n = 0U;
  memset(s_cell_fail, 0, sizeof(s_cell_fail));
  s_last_valid = 0U;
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

  /* Outer walls of the field, in the flood_nav map frame. */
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
static void maze_cont_forget(void);   /* continuous-mode section below */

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

  maze_cont_forget();   /* a tabu point belongs to the run that set it */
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
  /* Driven through: whatever made it sticky was wrong. */
  maze_sticky_put(s_last_cell, s_last_dir, 0U);
  maze_sticky_put(neighbour, (s_last_dir + 2U) & 3U, 0U);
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

/* ---- the A* branch of the planner switch (D3) ---------------------------- *
 * Runs ONLY when maze_set_planner(1) selected it.  Returns 1 when it handled
 * the leg (kind is set), 0 when the caller must fall back to flood_nav (no OGM,
 * start/goal outside the map, or an argument error).  A genuine NO_PATH is a
 * handled leg - it is an answer, not a fallback.
 *
 * Coordinate note: A* plans the AXLE from pose to the goal CELL CENTRE, while
 * the controller and maze_at_goal_center() talk about the BODY centre, 45 mm
 * ahead.  The last waypoint is therefore pulled back 45 mm along the final
 * approach, exactly like flood_nav's targets (maze.h, coordinate contract). */
static uint8_t maze_plan_leg_astar(const pose_t *pose, const flood_nav_cell_t *cell,
                                   path_point_t *pts, uint16_t max_points,
                                   maze_leg_result_t *kind, int *out_n)
{
  astar_point_t apts[Q_PATH_CAPACITY];
  astar_stats_t ast;
  uint16_t      n = 0U;
  uint16_t      cap;
  float         gx = 0.0f;
  float         gy = 0.0f;
  uint16_t      i;
  astar_result_t r;

  if ((ogm_valid() == 0U) || (maze_goal_point(&gx, &gy) != 0))
  {
    return 0U;
  }
  *out_n = 0;
  if ((cell->col == s_maze.cfg.goal.col) && (cell->row == s_maze.cfg.goal.row) &&
      (maze_at_goal_center(pose) != 0U))
  {
    *kind = (maze_stopped(pose) != 0U) ? MAZE_LEG_FINISHED : MAZE_LEG_WAIT;
    return 1U;
  }

  cap = (max_points < (uint16_t)Q_PATH_CAPACITY) ? max_points : (uint16_t)Q_PATH_CAPACITY;
  r = astar_plan_ogm((int32_t)lroundf(pose->x_mm), (int32_t)lroundf(pose->y_mm),
                     (int32_t)lroundf(gx), (int32_t)lroundf(gy),
                     apts, cap, &n, &ast);
  if (r == ASTAR_NO_PATH)
  {
    *kind = MAZE_LEG_NO_PATH;
    return 1U;
  }
  if ((r != ASTAR_OK) || (n == 0U))
  {
    return 0U;   /* fall back: the OGM is not usable this cycle */
  }

  /* Pull the final axle target back so the BODY centre reaches the cell centre. */
  if (n >= 2U)
  {
    float dx = (float)(apts[n - 1U].x_mm - apts[n - 2U].x_mm);
    float dy = (float)(apts[n - 1U].y_mm - apts[n - 2U].y_mm);
    float len = sqrtf((dx * dx) + (dy * dy));

    if (len > MAZE_CENTER_FORWARD_MM)
    {
      apts[n - 1U].x_mm -= (int32_t)lroundf(MAZE_CENTER_FORWARD_MM * dx / len);
      apts[n - 1U].y_mm -= (int32_t)lroundf(MAZE_CENTER_FORWARD_MM * dy / len);
    }
  }

  for (i = 0U; i < n; i++)
  {
    pts[i].x_mm = (int16_t)apts[i].x_mm;
    pts[i].y_mm = (int16_t)apts[i].y_mm;
    pts[i].flags = (i + 1U == n) ? (uint8_t)PATH_FLAG_FINAL : 0U;
    pts[i].v_cap = 0U;
    pts[i].index = i;
  }

  /* The abandon path needs "which way was the car trying to go" in map terms. */
  {
    float mdx = (float)(apts[0].x_mm - (int32_t)lroundf(pose->x_mm));
    float mdy = (float)(apts[0].y_mm - (int32_t)lroundf(pose->y_mm));
    float east;
    float north;

    maze_xy_to_map(mdx, mdy, &east, &north);
    s_last_cell = *cell;
    if (maze_abs(east) >= maze_abs(north))
    {
      s_last_dir = (east >= 0.0f) ? (uint8_t)FLOOD_NAV_EAST : (uint8_t)FLOOD_NAV_WEST;
    }
    else
    {
      s_last_dir = (north >= 0.0f) ? (uint8_t)FLOOD_NAV_NORTH : (uint8_t)FLOOD_NAV_SOUTH;
    }
    s_last_valid = 1U;
  }
  *kind = MAZE_LEG_PATH;
  *out_n = (int)n;
  return 1U;
}

void maze_set_planner(uint8_t astar_on)
{
  s_astar_planner = (astar_on > MAZE_PLANNER_CONT) ? (uint8_t)MAZE_PLANNER_CONT : astar_on;
}

uint8_t maze_planner(void)
{
  return s_astar_planner;
}

uint8_t maze_planner_letter(void)
{
  switch (s_astar_planner)
  {
    case MAZE_PLANNER_FLOOD: return (uint8_t)'F';
    case MAZE_PLANNER_ASTAR: return (uint8_t)'A';
    default:                 return (uint8_t)'C';
  }
}

/* ========================================================================== */
/* continuous mode (maze.h section 7)                                         */
/* ========================================================================== */
/* All of it is PathGen-only state, like flood_nav's.  Static: ~4 KB together
 * with path_smooth's work array, none of it on the 1.5 KB PathGen stack. */
static astar_grid_t      s_cgrid;
static astar_point_t     s_capts[MAZE_CONT_ASTAR_POINTS];
static psm_point_t       s_cpath[PSM_MAX_POINTS];   /* the path the car is on */
static psm_point_t       s_ctmp[PSM_MAX_POINTS];    /* a fresh candidate      */
static uint16_t          s_cn;
static uint16_t          s_cidx;
static uint8_t           s_cvalid;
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

/* Distance from (px, py) to the segment (ax, ay)-(bx, by). */
static float maze_seg_dist(float px, float py, float ax, float ay, float bx, float by)
{
  float vx = bx - ax;
  float vy = by - ay;
  float l2 = (vx * vx) + (vy * vy);
  float t = 0.0f;
  float dx;
  float dy;

  if (l2 > 0.0f)
  {
    t = (((px - ax) * vx) + ((py - ay) * vy)) / l2;
    t = (t < 0.0f) ? 0.0f : ((t > 1.0f) ? 1.0f : t);
  }
  dx = px - (ax + (t * vx));
  dy = py - (ay + (t * vy));
  return sqrtf((dx * dx) + (dy * dy));
}

/* Paint one segment (pose frame) into the grid as a capsule: MAZE_WALL_PAINT_MM
 * everywhere, only MAZE_WALL_CORE_MM within MAZE_WALL_NEAR_CAR_MM of the car. */
static void maze_paint_segment(astar_grid_t *g, float ax, float ay, float bx, float by,
                               float car_x, float car_y)
{
  const float r = MAZE_WALL_PAINT_MM;
  float lo_x = ((ax < bx) ? ax : bx) - r;
  float hi_x = ((ax > bx) ? ax : bx) + r;
  float lo_y = ((ay < by) ? ay : by) - r;
  float hi_y = ((ay > by) ? ay : by) + r;
  int32_t c0 = (int32_t)floorf((lo_x - (float)g->min_x_mm) / (float)ASTAR_PLAN_MM);
  int32_t c1 = (int32_t)floorf((hi_x - (float)g->min_x_mm) / (float)ASTAR_PLAN_MM);
  int32_t r0 = (int32_t)floorf((lo_y - (float)g->min_y_mm) / (float)ASTAR_PLAN_MM);
  int32_t r1 = (int32_t)floorf((hi_y - (float)g->min_y_mm) / (float)ASTAR_PLAN_MM);
  int32_t c;
  int32_t rr;

  if (c0 < 0) { c0 = 0; }
  if (r0 < 0) { r0 = 0; }
  if (c1 >= (int32_t)g->cols) { c1 = (int32_t)g->cols - 1; }
  if (r1 >= (int32_t)g->rows) { r1 = (int32_t)g->rows - 1; }

  for (rr = r0; rr <= r1; rr++)
  {
    for (c = c0; c <= c1; c++)
    {
      float cx = (float)g->min_x_mm + ((float)c * (float)ASTAR_PLAN_MM) + (0.5f * (float)ASTAR_PLAN_MM);
      float cy = (float)g->min_y_mm + ((float)rr * (float)ASTAR_PLAN_MM) + (0.5f * (float)ASTAR_PLAN_MM);
      float d = maze_seg_dist(cx, cy, ax, ay, bx, by);
      float ex = cx - car_x;
      float ey = cy - car_y;
      float lim = (((ex * ex) + (ey * ey)) < (MAZE_WALL_NEAR_CAR_MM * MAZE_WALL_NEAR_CAR_MM))
                  ? MAZE_WALL_CORE_MM : r;

      if (d <= lim)
      {
        (void)astar_grid_set(g, (uint16_t)c, (uint16_t)rr, 1U,
                             astar_grid_unknown(g, (uint16_t)c, (uint16_t)rr));
      }
    }
  }
}

/* Every sticky WALL edge, whole length and both corners, into the A* grid.
 * Returns the number of edges painted.  Each edge is stored on both sides, so
 * SOUTH/WEST are skipped when the neighbour's NORTH/EAST bit covers them. */
static uint16_t maze_cont_paint_walls(astar_grid_t *g, float car_x, float car_y)
{
  float cell_mm = (float)s_maze.cfg.cell_mm;
  float half = 0.5f * cell_mm;
  uint16_t painted = 0U;
  uint16_t row;
  uint16_t col;

  if (s_wall_sticky_n == 0U)
  {
    return 0U;
  }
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
        flood_nav_cell_t nb;
        float ne = (float)MAZE_DIR_E[d];
        float nn = (float)MAZE_DIR_N[d];
        float mx;
        float my;
        float ax;
        float ay;
        float bx;
        float by;

        if (maze_sticky_get(cell, d) == 0U)
        {
          continue;
        }
        if (((d == (unsigned int)FLOOD_NAV_SOUTH) || (d == (unsigned int)FLOOD_NAV_WEST)) &&
            (maze_neighbor(cell, d, &nb) != 0U) &&
            (maze_sticky_get(nb, (d + 2U) & 3U) != 0U))
        {
          continue;   /* painted from the other side */
        }
        mx = (((float)col - (float)s_maze.cfg.start.col) * cell_mm) + (half * ne);
        my = (((float)s_maze.cfg.start.row - (float)row) * cell_mm) + (half * nn);
        /* tangent = (nn, -ne); the segment runs corner to corner */
        maze_map_to_pose(mx + (half * nn), my - (half * ne), &ax, &ay);
        maze_map_to_pose(mx - (half * nn), my + (half * ne), &bx, &by);
        maze_paint_segment(g, ax, ay, bx, by, car_x, car_y);
        painted++;
      }
    }
  }
  return painted;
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

maze_cont_result_t maze_plan_continuous(const pose_t *pose, path_point_t *pts,
                                        uint16_t cap, uint16_t *n,
                                        maze_cont_info_t *info)
{
  maze_cont_info_t inf;
  flood_nav_cell_t cell;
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
  if (n != NULL)
  {
    *n = 0U;
  }
  if ((pose == NULL) || (pts == NULL) || (n == NULL) || (cap == 0U) ||
      (s_maze.initialized == 0U))
  {
    return MAZE_CONT_ERROR;
  }
  if ((ogm_valid() == 0U) || (maze_goal_point(&gx, &gy) != 0))
  {
    return MAZE_CONT_FALLBACK;
  }

  maze_pose_to_map(pose, &east, &north);
  if (maze_cell_of(east, north, &cell) == 0U)
  {
    return MAZE_CONT_ERROR;   /* dead reckoning left the field */
  }

  /* Arrived: the same rule as the leg mode, on the BODY centre. */
  if ((cell.col == s_maze.cfg.goal.col) && (cell.row == s_maze.cfg.goal.row) &&
      (maze_at_goal_center(pose) != 0U))
  {
    if (info != NULL)
    {
      *info = inf;
    }
    return (maze_stopped(pose) != 0U) ? MAZE_CONT_FINISHED : MAZE_CONT_WAIT;
  }

  if (astar_grid_from_ogm(&s_cgrid) != 0)
  {
    return MAZE_CONT_FALLBACK;
  }
  px = pose->x_mm;
  py = pose->y_mm;

  /* Confirmed walls, permanently (maze.h): the OGM may have lost them, the
   * edge map has not. */
  inf.walls_painted = maze_cont_paint_walls(&s_cgrid, px, py);

  /* Deadlock breaker: stopped at the end of the kept path but NOT at the goal
   * centre (pose noise, a nudge).  Its FINAL point is already "reached", so
   * re-sending it would never move the car; plan a fresh approach instead. */
  if ((s_cvalid != 0U) && (s_cn > 0U) && (maze_stopped(pose) != 0U))
  {
    float ex = (float)s_cpath[s_cn - 1U].x_mm - px;
    float ey = (float)s_cpath[s_cn - 1U].y_mm - py;

    if (((ex * ex) + (ey * ey)) <= (PATH_ARRIVE_MM * PATH_ARRIVE_MM))
    {
      s_cvalid = 0U;
    }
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
    nn = psm_build(&s_cgrid, s_capts, an, s_ctmp, PSM_MAX_POINTS, &st);
    if (nn >= 1)
    {
      nn = (int)maze_cont_pull_back(s_ctmp, (uint16_t)nn);
    }
    if (nn >= 1)
    {
      inf.arcs = st.arcs;
      new_goal_end = ((ast.truncated == 0U) && (st.truncated == 0U)) ? 1U : 0U;
      cost_new = psm_cost(&s_cgrid, s_ctmp, (uint16_t)nn, 0U, px, py);
      if (cost_new == PSM_COST_BLOCKED)
      {
        /* The smoothed path touches a cell A* would not enter only inside the
         * exempt start/goal cells; anything else is a smoothing defect, and
         * the raw A* polyline is never worse - but rather than trust either,
         * treat it as a valid plan with its own length as the cost. */
        cost_new = psm_length(s_ctmp, (uint16_t)nn, 0U);
      }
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
        if (info != NULL)
        {
          *info = inf;
        }
        return MAZE_CONT_HOLD;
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
    if (info != NULL)
    {
      *info = inf;
    }
    return ((ar == ASTAR_NO_PATH) || (ar == ASTAR_OK)) ? MAZE_CONT_NO_PATH
                                                       : MAZE_CONT_FALLBACK;
  }

  /* 4. The horizon. */
  *n = psm_horizon(s_cpath, s_cn, s_cidx, s_cgoal_end, s_cscale, pts, cap);
  inf.ends_at_goal = s_cgoal_end;
  inf.path_points = s_cn;
  inf.progress = s_cidx;
  inf.remaining_mm = psm_length(s_cpath, s_cn, s_cidx);

  /* For maze_abandon_leg / the dashboard: which way is the car heading. */
  if (*n > 0U)
  {
    float mdx = (float)pts[0].x_mm - px;
    float mdy = (float)pts[0].y_mm - py;
    float me;
    float mn;

    maze_xy_to_map(mdx, mdy, &me, &mn);
    s_last_cell = cell;
    if (maze_abs(me) >= maze_abs(mn))
    {
      s_last_dir = (me >= 0.0f) ? (uint8_t)FLOOD_NAV_EAST : (uint8_t)FLOOD_NAV_WEST;
    }
    else
    {
      s_last_dir = (mn >= 0.0f) ? (uint8_t)FLOOD_NAV_NORTH : (uint8_t)FLOOD_NAV_SOUTH;
    }
    s_last_valid = 1U;
  }

  if (info != NULL)
  {
    *info = inf;
  }
  return (*n > 0U) ? MAZE_CONT_DRIVE : MAZE_CONT_WAIT;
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

  /* Decision D3: A* is a parallel option, default off.  A helper return of 0
   * means "this cycle cannot use A*" (no OGM yet, start/goal outside it), and
   * the flood_nav path below handles the leg exactly as before. */
  if ((s_astar_planner == MAZE_PLANNER_ASTAR) &&
      (maze_plan_leg_astar(pose, &cell, pts, max_points, kind, &n) != 0U))
  {
    return n;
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

  /* 鎶?鏍间腑蹇?鐩爣鎹㈡垚"杞村績"鐩爣锛氳溅浣撲腑蹇冨湪杞村績鍓嶆柟 45 mm锛?
   * 鎵€浠ヨ酱蹇冭鍋滃湪鐩爣鐐瑰悗鏂?45 mm 澶勶紙鐩爣 - 45*f锛夈€?
   * 杩欎釜 45 涓?maze_at_goal_center() 閲屽墠绉荤殑 45 蹇呴』鏄悓涓€涓暟锛?
   * 鍚﹀垯"鍒颁簡"鍜?鍋滃湪鍝?浼氫簰鐩哥煕鐩俱€?*/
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

/* -------------------------------------------------------------------------- */
/* Edge decision from the OGM (the 2026-12-06 fix for the corner flip).       */
/*                                                                            */
/* The old path votes with every ray of ONE scan.  At a cell corner the 0.4-  */
/* cell lateral window mixes returns from the perpendicular wall and from the */
/* neighbouring opening, so the wall/open counts sit near 50/50 and tens of   */
/* millimetres of pose error flip the result: (5,4) voted wall=W/open=N on    */
/* 11-28 and wall=N/open=W on 12-06, and the car drove into the west wall.    */
/*                                                                            */
/* The OGM has the accumulated evidence of many scans.  This decision samples */
/* only the MIDDLE 60% of the edge (corners excluded), in a small band around */
/* the edge plane (+-25 mm, +50 mm into the neighbour):                       */
/*   any occupied sample        -> WALL                                       */
/*   every sample free          -> OPEN                                       */
/*   otherwise (unknown cells)  -> no vote (the edge stays UNKNOWN, exactly   */
/*                                 as before for an unobserved edge)          */
/* It is cheap (<= 4 edges x 7 x 4 queries) and it cannot flip on one noisy   */
/* frame.  When the OGM is not configured the old ray vote is used.           */
static uint16_t maze_observe_ogm(const flood_nav_cell_t *cell)
{
  float cell_mm = (float)s_maze.cfg.cell_mm;
  uint8_t wall_mask = 0U;
  uint8_t open_mask = 0U;
  uint16_t submitted = 0U;
  unsigned int d;

  for (d = 0U; d < 4U; d++)
  {
    flood_nav_cell_t neighbour;
    float ne = (float)MAZE_DIR_E[d];
    float nn = (float)MAZE_DIR_N[d];
    float te = nn;
    float tn = -ne;
    float mx;
    float my;
    int occ = 0;
    int free_c = 0;
    int unk = 0;
    int i;
    int off;

    if (maze_neighbor(*cell, d, &neighbour) == 0U)
    {
      continue;   /* perimeter edge: nothing behind it to confirm */
    }
    if ((maze_seed_marked(*cell, d) != 0U) || (maze_traversed_marked(*cell, d) != 0U))
    {
      continue;   /* decided by the field layout or by driving through it */
    }

    mx = (((float)cell->col - (float)s_maze.cfg.start.col) * cell_mm) +
         (0.5f * cell_mm * ne);
    my = (((float)s_maze.cfg.start.row - (float)cell->row) * cell_mm) +
         (0.5f * cell_mm * nn);

    for (i = -3; i <= 3; i++)          /* middle 60%: -0.3 .. +0.3 cell */
    {
      float s = 0.1f * cell_mm * (float)i;

      /* +-50 mm around the edge plane: one OGM cell on each side.  The wall is
       * painted where the (possibly biased) pose saw it, so a 50 mm pose error
       * must still land inside this band. */
      for (off = -50; off <= 50; off += 25)
      {
        float e = mx + (te * s) + (ne * (float)off);
        float n = my + (tn * s) + (nn * (float)off);
        float x;
        float y;
        uint16_t c = 0U;
        uint16_t r = 0U;

        maze_map_to_pose(e, n, &x, &y);
        if (ogm_world_to_cell(x, y, &c, &r) == 0U)
        {
          unk++;
          continue;
        }
        if (ogm_cell_state(c, r) == OGM_OCCUPIED)
        {
          occ++;
        }
        else if (ogm_cell_state(c, r) == OGM_FREE)
        {
          free_c++;
        }
        else
        {
          unk++;
        }
      }
    }

    if (occ > 0)
    {
      if (maze_map_observe(*cell, d, FLOOD_NAV_WALL) == FLOOD_NAV_READY)
      {
        submitted++;
        s_stats.walls_seen++;
        wall_mask |= (uint8_t)(1U << d);
      }
    }
    else if ((unk == 0) && (free_c > 0))
    {
      if (maze_map_observe(*cell, d, FLOOD_NAV_OPEN) == FLOOD_NAV_READY)
      {
        submitted++;
        open_mask |= (uint8_t)(1U << d);
      }
    }
  }

  if (submitted > 0U)
  {
    s_obs_col = cell->col;
    s_obs_row = cell->row;
    s_obs_wall = wall_mask;
    s_obs_open = open_mask;
    s_obs_valid = 1U;
  }
  s_stats.observations += submitted;
  return submitted;
}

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

  /* The OGM is the preferred evidence (see maze_observe_ogm): accumulated
   * scans, middle 60% of the edge, no single-frame flip.  But right after a Z
   * the OGM has been cleared and the first observation may find every sample
   * UNKNOWN, in which case it submits nothing.  Falling through to the raw
   * ray vote is essential: the planner treats an UNKNOWN edge as traversable,
   * so with no vote it would happily drive into the wall ahead (2026-12-06:
   * the first leg after Z went north into the start cell's north wall). */
  if (ogm_valid() != 0U)
  {
    uint16_t sub = maze_observe_ogm(&cell);

    if (sub > 0U)
    {
      return sub;
    }
  }

  cell_mm = (float)s_maze.cfg.cell_mm;

  /* Map angle (CCW from east) of the car's forward axis.  At power-up the
   * forward axis is the initial heading, whose angle is 90 - 90*initial
   * (N = 90, E = 0, S = -90, W = 180), and every degree of counter-clockwise
   * body rotation adds one degree to that map angle.  Beam 0 is assumed to look
   * straight ahead, so beam b points at forward_deg -/+ b degrees. */
  forward_deg = (90.0f - (90.0f * (float)s_maze.cfg.initial_heading)) +
                (pose->heading_deg - 90.0f);

  /* 瀵瑰綋鍓嶆牸鐨勪笢/鍗?瑗?鍖楀洓鏉¤竟鍚勬姇涓€娆＄エ銆?
   * ne/nn 鏄繖鏉¤竟鐨勫娉曠嚎锛堟寚鍚戦偦灞呮牸锛夛紝te/tn 鏄畠鐨勫垏绾挎柟鍚戯紝
   * 鍚庨潰鐢?妯悜鍋忕Щ"鍒ゆ柇涓€鏉熷厜鏄笉鏄湡鐨勬墦鍦ㄨ繖鏉¤竟涓婏紝鑰屼笉鏄殧澹佺殑杈广€?*/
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

      /* 灏勭嚎涓?杈规墍鍦ㄧ洿绾?姹備氦锛?
       *   denom = 灏勭嚎鏂瑰悜 路 杈规硶绾匡紝鎺ヨ繎 0 璇存槑鍑犱箮骞宠锛屼氦鐐瑰湪鏃犵┓杩滐紝
       *   杩欑鍏夋潫瀵硅繖鏉¤竟娌℃湁鍒ゅ埆鍔涳紝鐩存帴璺宠繃锛堣繖灏辨槸 |denom|<0.2 鐨勬剰涔夛級銆?
       *   t_edge 鏄?娌垮皠绾胯蛋澶氳繙纰板埌杩欐潯杈圭殑骞抽潰"銆?*/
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

      /* 浜ょ偣鏄惁钀藉湪杩欐潯杈圭殑瀹藉害鑼冨洿鍐咃紙鍗婁釜鏍煎 0.40 鐨勫宸級锛?
       * 钀藉湪澶栭潰鐨勫睘浜庢嫄瑙掓垨鐩搁偦杈癸紝涓嶈兘鐢ㄦ潵鍒ゅ畾杩欐潯杈广€?*/
      px = east + (dx * t_edge);
      py = north + (dy * t_edge);
      lateral = ((px - mx) * te) + ((py - my) * tn);
      if (maze_abs(lateral) > (MAZE_OBS_HALF_WIDTH * cell_mm))
      {
        continue;   /* corner or a neighbouring edge, not this one */
      }

      /* 灏忎簬 150 mm 鐨勫洖娉㈡槸杞︿綋鑷繁锛堥浄杈捐鍦ㄨ溅浣撳唴閮紝浼氱収鍒版敮鏋?绾跨紗锛夈€?
       * 涓嶆帓闄ゅ畠鐨勮瘽锛屾瘡涓€鏉熼兘浼?鍦ㄨ竟鍓嶉潰鐪嬪埌涓滆タ"锛屽洓鏉¤竟鍏ㄨ鍒ゆ垚澧欍€?*/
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

    /* 澶氭暟琛ㄥ喅锛屼笉鏄?鏈変竴绁ㄥ弽瀵瑰氨鍚﹀喅"锛?
     *   澧欑エ >= 3 涓斾弗鏍煎浜庡紑绁?-> WALL
     *   寮€绁?>= 3 涓斾弗鏍煎浜庡绁?-> OPEN
     *   骞崇エ/绁ㄦ暟涓嶅            -> 淇濇寔 UNKNOWN锛堣瑙勫垝鍣ㄧ煡閬?娌￠獙璇?锛?
     * 杩欐牱鏃笉浼氳灏戦噺澧欒鍋囧洖娉㈠甫鍋忥紝涔熶笉浼氬湪璇佹嵁涓嶈冻鏃朵贡鐚溿€?*/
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
  s_sticky_off = 1U;   /* weak evidence: flood_nav only, see s_sticky_off */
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

  s_sticky_off = 0U;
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

