/* ogm_dump.c - host-only: run ogm.c over a synthetic box room and write the map.
 *
 * WHY: Docs/AMR_Project_Plan_CN.md WP1 accepts the OGM only if the same scan
 * produces the same picture as the course reference simulation.  This tool
 * makes that comparison mechanical:
 *
 *   ogm_dump <out_dir>
 *       <out_dir>/ogm_box_c.pgm      the C map (P2, north up, 205/254/0)
 *       <out_dir>/ogm_box_scan.csv   the exact rays fed to it: bearing_deg,mm
 *
 * tools/host_tests/ref_ogm_compare.py then replays the CSV through the
 * reference `update_ogm()` and diffs the two maps.  It is NOT part of
 * run_tests.cmd: it needs the course materials (outside this repository) and
 * Python with numpy, which the grading machine may not have.
 *
 * The scenario is a 3.5 m x 3.5 m box (walls at +-1750 mm), 360 perfect rays,
 * robot at the centre, two revolutions (the second one is what pushes a
 * traversed cell to p <= 0.35, exactly as on the car). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ogm.h"

#define BOX_HALF_MM 1750.0f
#define BINS 360U

static float ray_box_distance(float deg)
{
  float rad = deg * 3.14159265358979f / 180.0f;
  float dx = cosf(rad);
  float dy = sinf(rad);
  float tx = (fabsf(dx) < 1e-6f) ? 1e9f : (BOX_HALF_MM / fabsf(dx));
  float ty = (fabsf(dy) < 1e-6f) ? 1e9f : (BOX_HALF_MM / fabsf(dy));

  return (tx < ty) ? tx : ty;
}

static void sink_file(void *ctx, const char *text)
{
  (void)fputs(text, (FILE *)ctx);
}

int main(int argc, char **argv)
{
  ogm_config_t cfg;
  pose_t       pose;
  uint16_t     dist[BINS];
  uint32_t     age[BINS];
  uint8_t      has[BINS];
  char         path[512];
  FILE        *f;
  uint16_t     b;

  if (argc < 2)
  {
    (void)fprintf(stderr, "usage: %s <out_dir>\n", argv[0]);
    return 2;
  }

  ogm_init();
  cfg.window.min_x_mm = -2000;
  cfg.window.min_y_mm = -2000;
  cfg.window.cols = OGM_MAX_COLS;
  cfg.window.rows = OGM_MAX_ROWS;
  cfg.lidar_cw = 1U;
  if (ogm_begin(&cfg) != 0)
  {
    (void)fprintf(stderr, "ogm_begin failed\n");
    return 1;
  }

  (void)memset(&pose, 0, sizeof(pose));
  pose.heading_deg = 90.0f;   /* forward = +y */
  pose.valid = 1U;

  for (b = 0U; b < BINS; b++)
  {
    float deg = 90.0f - (float)b;   /* CW mounting */
    float mm = ray_box_distance(deg);

    dist[b] = (uint16_t)lroundf(mm);
    age[b] = 0U;
    has[b] = 1U;
  }
  ogm_update(&pose, dist, age, has, 0U);
  ogm_update(&pose, dist, age, has, 0U);

  (void)snprintf(path, sizeof(path), "%s/ogm_box_c.pgm", argv[1]);
  f = fopen(path, "wb");
  if (f == NULL)
  {
    (void)fprintf(stderr, "cannot open %s\n", path);
    return 1;
  }
  (void)ogm_export_pgm(sink_file, f);
  (void)fclose(f);

  (void)snprintf(path, sizeof(path), "%s/ogm_box_scan.csv", argv[1]);
  f = fopen(path, "wb");
  if (f == NULL)
  {
    (void)fprintf(stderr, "cannot open %s\n", path);
    return 1;
  }
  (void)fprintf(f, "bearing_deg,dist_mm\n");
  for (b = 0U; b < BINS; b++)
  {
    (void)fprintf(f, "%.2f,%u\n", 90.0f - (float)b, (unsigned)dist[b]);
  }
  (void)fclose(f);

  {
    ogm_stats_t st;

    ogm_get_stats(&st);
    (void)printf("wrote %s (+csv): occupied=%lu free=%lu known=%lu rays=%lu\n",
                 path, (unsigned long)st.occupied, (unsigned long)st.free,
                 (unsigned long)st.known, (unsigned long)st.rays);
  }
  return 0;
}
