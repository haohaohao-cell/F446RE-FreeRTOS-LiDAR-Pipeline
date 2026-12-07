/* Host profile of one continuous re-plan, -O0 like the firmware.
 * Builds the MAZE5 world, feeds a few scans into the real OGM from a few
 * poses along the 11-28 route, then times each stage of a plan. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <windows.h>

#include "maze.h"

typedef struct { float x0, y0, x1, y1; } wall_t;
static wall_t W[80];
static int NW;

static int edge_open(int c, int r, int c2, int r2)
{
  static const int o[][4] = {{1,5,2,5},{2,5,3,5},{3,5,4,5},{4,5,5,5},{5,5,5,4},{5,4,5,3},{5,3,5,2},
                             {5,3,4,3},{4,3,4,2},{4,2,4,1},{4,1,5,1}};
  for (unsigned i = 0; i < sizeof(o) / sizeof(o[0]); i++)
    if ((o[i][0]==c&&o[i][1]==r&&o[i][2]==c2&&o[i][3]==r2)||(o[i][0]==c2&&o[i][1]==r2&&o[i][2]==c&&o[i][3]==r)) return 1;
  return 0;
}
static void add(float a, float b, float c, float d) { W[NW].x0=a; W[NW].y0=b; W[NW].x1=c; W[NW].y1=d; NW++; }
static float cast(float x, float y, float a)
{
  float dx = cosf(a), dy = sinf(a), best = 1e9f;
  for (int i = 0; i < NW; i++) {
    float ex = W[i].x1-W[i].x0, ey = W[i].y1-W[i].y0, den = dx*ey-dy*ex;
    if (fabsf(den) < 1e-9f) continue;
    float t = ((W[i].x0-x)*ey-(W[i].y0-y)*ex)/den, u = ((W[i].x0-x)*dy-(W[i].y0-y)*dx)/den;
    if (t > 0 && u >= 0 && u <= 1 && t < best) best = t;
  }
  return best;
}
static uint16_t sd[360]; static uint32_t sa[360]; static uint8_t sr[360];

static double now_us(void)
{
  LARGE_INTEGER f, c; QueryPerformanceFrequency(&f); QueryPerformanceCounter(&c);
  return (double)c.QuadPart * 1e6 / (double)f.QuadPart;
}

int main(void)
{
  flood_nav_config_t cfg; ogm_config_t oc; uint8_t clipped; pose_t p;
  memset(&cfg, 0, sizeof(cfg));
  cfg.cols = 5; cfg.rows = 5; cfg.cell_mm = 700; cfg.lookahead_mm = 700;
  cfg.start.col = 1; cfg.start.row = 5; cfg.goal.col = 5; cfg.goal.row = 1; cfg.initial_heading = FLOOD_NAV_NORTH;
  add(-350,-350,3150,-350); add(-350,3150,3150,3150); add(-350,-350,-350,3150); add(3150,-350,3150,3150);
  for (int r = 1; r <= 5; r++) for (int c = 1; c <= 5; c++) {
    float cx = (c-1)*700.f, cy = (5-r)*700.f;
    if (c < 5 && !edge_open(c,r,c+1,r)) add(cx+350,cy-350,cx+350,cy+350);
    if (r > 1 && !edge_open(c,r,c,r-1)) add(cx-350,cy+350,cx+350,cy+350);
  }
  maze_init(); maze_begin(&cfg); maze_ogm_window(&oc, &clipped); ogm_begin(&oc);
  memset(&p, 0, sizeof(p)); p.valid = 1; p.heading_deg = 0;
  float route[][2] = {{0,0},{700,0},{1400,0},{2100,0},{2800,0},{2800,700}};
  for (unsigned k = 0; k < 6; k++) {
    p.x_mm = route[k][0]; p.y_mm = route[k][1];
    for (int b = 0; b < 360; b++) { float d = cast(p.x_mm, p.y_mm, (p.heading_deg - b) * 0.0174533f);
      sa[b] = 0; if (d < 4000) { sd[b] = (uint16_t)d; sr[b] = 1; } else { sd[b] = 0; sr[b] = 0; } }
    ogm_update(&p, sd, sa, sr, 0); ogm_update(&p, sd, sa, sr, 0);
    (void)maze_observe_scan(&p, sd, sa, sr);   /* edge map -> sticky walls get painted */
  }
  p.x_mm = 1400; p.y_mm = 0;   /* mid corridor */

  static astar_grid_t g; static astar_point_t pts[64]; static psm_point_t out[PSM_MAX_POINTS];
  astar_stats_t st; psm_stats_t ps; uint16_t n = 0; float gx, gy; maze_goal_point(&gx, &gy);
  const int N = 20; double t;

  t = now_us(); for (int i = 0; i < N; i++) astar_grid_from_ogm(&g); double t_grid = (now_us()-t)/N;
  t = now_us(); for (int i = 0; i < N; i++) astar_plan(&g, 1400, 0, (int)gx, (int)gy, pts, 64, &n, &st); double t_astar = (now_us()-t)/N;
  int nn = 0;
  t = now_us(); for (int i = 0; i < N; i++) nn = psm_build(&g, pts, n, out, PSM_MAX_POINTS, &ps); double t_build = (now_us()-t)/N;
  t = now_us(); for (int i = 0; i < N; i++) (void)psm_cost(&g, out, (uint16_t)nn, 0, 1400, 0); double t_cost = (now_us()-t)/N;
  path_point_t h[16]; uint16_t hn; maze_cont_info_t info;
  maze_cont_reset();
  t = now_us(); for (int i = 0; i < N; i++) maze_plan_continuous(&p, h, 16, &hn, &info); double t_all = (now_us()-t)/N;
  printf("A*: %u turn pts, %u expanded | path %d pts, %u los pts, %u arcs | sticky walls %lu, painted %u\n",
         n, st.expanded, nn, ps.los_points, ps.arcs, (unsigned long)maze_sticky_walls(), info.walls_painted);
  printf("grid_from_ogm %8.0f us\nastar_plan    %8.0f us\npsm_build     %8.0f us\npsm_cost      %8.0f us\nwhole plan    %8.0f us\n",
         t_grid, t_astar, t_build, t_cost, t_all);
  return 0;
}
