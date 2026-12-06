/* Host-side unit test for icp.c - point-to-point scan matching.
 *
 * WHAT IS CHECKED
 *   - icp_points_from_scan(): decimation stride, handedness, and the four
 *     rejection policies (stale, no return, own body, beyond range);
 *   - the matcher recovers a KNOWN rigid motion: translation 100/50 mm and
 *     5-10 deg rotation, with and without 5 mm range noise, and with 30% of
 *     the current cloud missing (partial overlap);
 *   - the failure paths: too few points, a degenerate cloud, no shared
 *     geometry, null arguments;
 *   - the fusion rules from the plan: n<50, RMSE>50 mm, correction>200 mm/20 deg,
 *     the 20 mm/2 deg snap, the alpha=0.1 blend, and angle wrapping at +-180;
 *   - the text helpers.
 *
 * WHAT IS NOT CHECKED: the cost on the F446 (the plan's budget is 3 ms for a
 * 100 ms scan; that is a board measurement, R12) and two real scans of the same
 * corridor with real noise.  The hardware integration does not exist yet - see
 * the integration status in icp.h. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "icp.h"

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
#define BOX_HALF_MM 1750.0f

static icp_point_t ref_pts[ICP_MAX_POINTS];
static icp_point_t cur_pts[ICP_MAX_POINTS];
static icp_result_t res;
static uint16_t nref;
static uint16_t ncur;

/* -------------------------------------------------------------------------- */
/* synthetic room                                                             */
/* -------------------------------------------------------------------------- */
static float box_distance(float bearing_deg)
{
  float rad = bearing_deg * 3.14159265358979f / 180.0f;
  float dx = cosf(rad);
  float dy = sinf(rad);
  float tx = (fabsf(dx) < 1e-6f) ? 1e9f : (BOX_HALF_MM / fabsf(dx));
  float ty = (fabsf(dy) < 1e-6f) ? 1e9f : (BOX_HALF_MM / fabsf(dy));

  return (tx < ty) ? tx : ty;
}

static void scan_box(uint16_t *dist, uint32_t *age, uint8_t *has)
{
  uint16_t b;

  for (b = 0U; b < BINS; b++)
  {
    /* The C1 as mounted: bin b is b degrees CLOCKWISE of forward. */
    float bearing = 90.0f - (float)b;
    float mm = box_distance(bearing);

    dist[b] = (uint16_t)(mm + 0.5f);
    age[b] = 0U;
    has[b] = 1U;
  }
}

/* cur = R(-theta) * (ref - t): the cloud seen after the robot moved by (t, theta)
 * in the previous body frame.  icp_match() must recover (t, theta). */
static void move_cloud(const icp_point_t *in, icp_point_t *out, uint16_t n,
                       float tx, float ty, float theta_deg, float noise_mm,
                       uint32_t *rng)
{
  float rad = theta_deg * 3.14159265358979f / 180.0f;
  float c = cosf(rad);
  float s = sinf(rad);
  uint16_t i;

  for (i = 0U; i < n; i++)
  {
    float px = in[i].x_mm - tx;
    float py = in[i].y_mm - ty;
    float nx = 0.0f;
    float ny = 0.0f;

    if (noise_mm > 0.0f)
    {
      *rng = (*rng * 1664525U) + 1013904223U;
      nx = (((float)(int32_t)(*rng >> 16) / 32768.0f) - 1.0f) * noise_mm;
      *rng = (*rng * 1664525U) + 1013904223U;
      ny = (((float)(int32_t)(*rng >> 16) / 32768.0f) - 1.0f) * noise_mm;
    }
    out[i].x_mm = (c * px) + (s * py) + nx;
    out[i].y_mm = (-s * px) + (c * py) + ny;
  }
}

/* -------------------------------------------------------------------------- */
/* points                                                                     */
/* -------------------------------------------------------------------------- */
static void test_points(void)
{
  uint16_t dist[BINS];
  uint32_t age[BINS];
  uint8_t has[BINS];
  uint16_t n;

  (void)memset(dist, 0, sizeof(dist));
  (void)memset(age, 0, sizeof(age));
  (void)memset(has, 0, sizeof(has));

  /* All 360 at 1000 mm, clockwise: 120 points, every 3rd bin.  Bin 90 (90 deg
   * right of forward) must be at +x; bin 270 must be at -x. */
  {
    uint16_t b;

    for (b = 0U; b < BINS; b++)
    {
      dist[b] = 1000U;
      age[b] = 0U;
      has[b] = 1U;
    }
  }
  n = icp_points_from_scan(dist, age, has, 1U, cur_pts, ICP_MAX_POINTS);
  check(n == ICP_MAX_POINTS, "360 valid bins decimate to 120 points");
  check((fabsf(cur_pts[0].x_mm) < 1.0f) && (fabsf(cur_pts[0].y_mm - 1000.0f) < 1.0f),
        "bin 0 points forward (+y)");
  check((fabsf(cur_pts[30].x_mm - 1000.0f) < 1.0f) && (fabsf(cur_pts[30].y_mm) < 1.0f),
        "CW: bin 90 points right (+x)");

  n = icp_points_from_scan(dist, age, has, 0U, cur_pts, ICP_MAX_POINTS);
  check((fabsf(cur_pts[30].x_mm + 1000.0f) < 1.0f) && (fabsf(cur_pts[30].y_mm) < 1.0f),
        "CCW: bin 90 points left (-x)");

  /* Policies: stale, no echo, own body, beyond range.  Only bin 0 survives. */
  (void)memset(age, 0xFF, sizeof(age));
  (void)memset(has, 0, sizeof(has));
  dist[0] = 1000U;
  age[0] = 0U;
  has[0] = 1U;
  dist[3] = 1000U;   /* stale */
  has[3] = 1U;
  dist[6] = 0U;      /* no echo */
  age[6] = 0U;
  has[6] = 0U;
  dist[9] = 100U;    /* own body */
  age[9] = 0U;
  has[9] = 1U;
  dist[12] = 5000U;  /* beyond range */
  age[12] = 0U;
  has[12] = 1U;
  n = icp_points_from_scan(dist, age, has, 1U, cur_pts, ICP_MAX_POINTS);
  check(n == 1U, "only the valid bin survives the four policies");

  check(icp_points_from_scan(NULL, age, has, 1U, cur_pts, 10U) == 0U, "NULL scan -> 0");
  check(icp_points_from_scan(dist, age, has, 1U, cur_pts, 0U) == 0U, "max_points 0 -> 0");
}

/* -------------------------------------------------------------------------- */
/* known motion                                                               */
/* -------------------------------------------------------------------------- */
static void test_identity(void)
{
  check(icp_match(ref_pts, nref, ref_pts, nref, 0.0f, 0.0f, 0.0f, &res) == ICP_OK, "identical clouds fit");
  check(fabsf(res.dx_mm) < 0.5f, "identity dx");
  check(fabsf(res.dy_mm) < 0.5f, "identity dy");
  check(fabsf(res.dtheta_deg) < 0.05f, "identity dtheta");
  check(res.rmse_mm < 0.5f, "identity RMSE ~ 0");
  check(res.used >= ICP_MIN_POINTS, "identity uses enough correspondences");
  check(res.status == (uint8_t)ICP_OK, "identity status OK");
}

static void run_motion(const char *name, float tx, float ty, float th,
                       float noise, float frac, uint32_t *rng,
                       float tol_mm, float tol_deg)
{
  uint16_t n = (uint16_t)((float)nref * frac);
  icp_status_t st;

  if (n > nref)
  {
    n = nref;
  }
  move_cloud(ref_pts, cur_pts, n, tx, ty, th, noise, rng);
  /* Seed = the true motion plus a deliberate odometry error (25 mm, 1.2 deg).
   * That is what the Pose task would hand over: the encoder+gyro delta between
   * the two scans, close but not exact. */
  st = icp_match(ref_pts, nref, cur_pts, n,
                 tx + 25.0f, ty - 15.0f, th - 1.2f, &res);
  if (st != ICP_OK)
  {
    printf("  %s: status %s used %u rmse %.1f it %u -> dx %.2f dy %.2f dth %.2f\n", name,
           icp_status_text(st), (unsigned)res.used, (double)res.rmse_mm, (unsigned)res.iters,
           (double)res.dx_mm, (double)res.dy_mm, (double)res.dtheta_deg);
    check(0, name);
    return;
  }
  printf("  %s: dx %.2f dy %.2f dth %.2f (want %.1f %.1f %.1f) rmse %.2f it %u\n",
         name, (double)res.dx_mm, (double)res.dy_mm, (double)res.dtheta_deg,
         (double)tx, (double)ty, (double)th, (double)res.rmse_mm, (unsigned)res.iters);
  check(fabsf(res.dx_mm - tx) <= tol_mm, name);
  check(fabsf(res.dy_mm - ty) <= tol_mm, name);
  check(fabsf(res.dtheta_deg - th) <= tol_deg, name);
  check(res.rmse_mm <= 2.0f * noise + 2.0f, name);
}

static void test_known_motion(void)
{
  uint32_t rng = 0x0BADF00DU;

  run_motion("motion 100/50/5deg", 100.0f, 50.0f, 5.0f, 0.0f, 1.0f, &rng, 2.0f, 0.3f);
  run_motion("motion -80/120/-8deg", -80.0f, 120.0f, -8.0f, 0.0f, 1.0f, &rng, 2.0f, 0.3f);
  run_motion("motion 10deg", 30.0f, -20.0f, 10.0f, 0.0f, 1.0f, &rng, 3.0f, 0.5f);
  run_motion("motion + 5 mm noise", 60.0f, 0.0f, 3.0f, 5.0f, 1.0f, &rng, 6.0f, 0.8f);
  run_motion("motion + 30% points missing", 100.0f, 50.0f, 5.0f, 0.0f, 0.7f, &rng, 4.0f, 0.6f);
}

static void test_seed_matters(void)
{
  uint32_t rng = 7U;

  /* Same 5 deg motion, but with an identity seed: the 3-degree-decimated cloud
   * aliases against the wall, the nearest neighbour picks the wrong samples and
   * the iteration settles in a local minimum.  This is exactly why the seed is
   * part of the contract (icp.h) and why the caller must pass the odometry
   * delta.  If this ever starts succeeding, the comment in icp.h can relax. */
  move_cloud(ref_pts, cur_pts, nref, 100.0f, 50.0f, 5.0f, 0.0f, &rng);
  check(icp_match(ref_pts, nref, cur_pts, nref, 0.0f, 0.0f, 0.0f, &res) != ICP_OK,
        "an identity seed cannot resolve a 5 deg scan-to-scan rotation");
}

static void test_rejections(void)
{
  uint32_t rng = 1U;

  check(icp_match(ref_pts, nref, cur_pts, 2U, 0.0f, 0.0f, 0.0f, &res) == ICP_ERR_ARGUMENT,
        "two current points are an argument error");
  check(icp_match(NULL, nref, cur_pts, nref, 0.0f, 0.0f, 0.0f, &res) == ICP_ERR_ARGUMENT,
        "NULL ref is an argument error");
  check(icp_match(ref_pts, nref, cur_pts, nref, 0.0f, 0.0f, 0.0f, NULL) == ICP_ERR_ARGUMENT,
        "NULL result is an argument error");

  /* Degenerate: every point at the same place, right on top of a reference
   * point so the correspondence gate is not what rejects it. */
  {
    uint16_t i;

    for (i = 0U; i < 20U; i++)
    {
      cur_pts[i].x_mm = ref_pts[0].x_mm;
      cur_pts[i].y_mm = ref_pts[0].y_mm;
    }
    icp_status_t dst = icp_match(ref_pts, nref, cur_pts, 20U, 0.0f, 0.0f, 0.0f, &res);

    printf("  degenerate -> %s (used %u)\n", icp_status_text(dst), (unsigned)res.used);
    check(dst == ICP_REJECT_DEGENERATE, "a cloud with no spread is degenerate");
  }

  /* No shared geometry: the same room, moved 2 m. */
  move_cloud(ref_pts, cur_pts, nref, 2000.0f, 0.0f, 0.0f, 0.0f, &rng);
  check(icp_match(ref_pts, nref, cur_pts, nref, 0.0f, 0.0f, 0.0f, &res) != ICP_OK,
        "a 2 m jump shares no geometry");

  /* Fusion helper rejects everything the matcher rejects. */
  {
    icp_pose_t odom = { 0.0f, 0.0f, 0.0f };
    icp_pose_t icp = { 10.0f, 0.0f, 0.0f };
    icp_pose_t out;
    icp_result_t r;

    (void)memset(&r, 0, sizeof(r));
    r.used = 100U;
    r.rmse_mm = 10.0f;
    r.status = (uint8_t)ICP_OK;
    check(icp_fuse_pose(&odom, &icp, &r, &out) == ICP_FUSE_SNAP, "a good small fit snaps");

    r.status = (uint8_t)ICP_REJECT_RMSE;
    check(icp_fuse_pose(&odom, &icp, &r, &out) == ICP_FUSE_REJECT,
          "a rejected match is never fused");
  }
}

/* -------------------------------------------------------------------------- */
/* fusion rules                                                               */
/* -------------------------------------------------------------------------- */
static void test_fusion(void)
{
  icp_pose_t odom;
  icp_pose_t icp;
  icp_pose_t out;
  icp_result_t r;

  (void)memset(&r, 0, sizeof(r));
  r.used = 100U;
  r.rmse_mm = 10.0f;
  r.status = (uint8_t)ICP_OK;

  odom.x_mm = 1000.0f;
  odom.y_mm = 500.0f;
  odom.theta_deg = 10.0f;

  /* Below the snap gate: take ICP exactly. */
  icp = odom;
  icp.x_mm += 10.0f;
  icp.y_mm -= 5.0f;
  icp.theta_deg += 1.0f;
  check(icp_fuse_pose(&odom, &icp, &r, &out) == ICP_FUSE_SNAP, "10 mm/1 deg snap");
  check((out.x_mm == icp.x_mm) && (out.y_mm == icp.y_mm) &&
        (out.theta_deg == icp.theta_deg), "snap copies the ICP pose");

  /* Above the snap gate: 10% of the way. */
  icp = odom;
  icp.x_mm += 100.0f;
  check(icp_fuse_pose(&odom, &icp, &r, &out) == ICP_FUSE_BLEND, "100 mm blends");
  check(fabsf(out.x_mm - 1010.0f) < 0.01f, "blend moves 10% of 100 mm");
  check(fabsf(out.y_mm - 500.0f) < 0.01f, "blend leaves y alone");

  icp = odom;
  icp.theta_deg += 6.0f;
  check(icp_fuse_pose(&odom, &icp, &r, &out) == ICP_FUSE_BLEND, "6 deg blends");
  check(fabsf(out.theta_deg - 10.6f) < 0.01f, "blend moves 10% of 6 deg");

  /* Over the correction limits. */
  icp = odom;
  icp.x_mm += 250.0f;
  check(icp_fuse_pose(&odom, &icp, &r, &out) == ICP_FUSE_REJECT, "250 mm is rejected");
  icp = odom;
  icp.theta_deg += 25.0f;
  check(icp_fuse_pose(&odom, &icp, &r, &out) == ICP_FUSE_REJECT, "25 deg is rejected");

  /* Quality gates. */
  r.used = ICP_MIN_POINTS - 1U;
  check(icp_fuse_pose(&odom, &odom, &r, &out) == ICP_FUSE_REJECT, "49 points is rejected");
  r.used = 100U;
  r.rmse_mm = 60.0f;
  check(icp_fuse_pose(&odom, &odom, &r, &out) == ICP_FUSE_REJECT, "60 mm RMSE is rejected");
  r.rmse_mm = 10.0f;

  /* Angle wrap: 179.5 -> -179.5 is a 1 deg difference, not 359. */
  odom.theta_deg = 179.5f;
  icp = odom;
  icp.theta_deg = -179.5f;
  check(fabsf(icp_angle_diff_deg(-179.5f, 179.5f) - 1.0f) < 0.01f,
        "angle diff wraps across +-180");
  check(icp_fuse_pose(&odom, &icp, &r, &out) == ICP_FUSE_SNAP,
        "a 1 deg wrap is a snap, not a 359 deg rejection");

  /* BLEND wraps the output angle too. */
  odom.theta_deg = 179.0f;
  icp = odom;
  icp.theta_deg = -175.0f;   /* +6 deg across the wrap */
  check(icp_fuse_pose(&odom, &icp, &r, &out) == ICP_FUSE_BLEND, "wrap blend");
  check(fabsf(icp_angle_diff_deg(out.theta_deg, 179.6f)) < 0.05f,
        "blend across the wrap lands at 179.6");

  check(strcmp(icp_fuse_text(ICP_FUSE_BLEND), "BLEND") == 0, "fuse text");
  check(strcmp(icp_status_text(ICP_REJECT_POINTS), "REJECT_POINTS") == 0, "status text");
}

/* -------------------------------------------------------------------------- */
/* end to end: synthetic scan -> points -> match                              */
/* -------------------------------------------------------------------------- */
static void test_scan_roundtrip(void)
{
  uint16_t dist[BINS];
  uint32_t age[BINS];
  uint8_t has[BINS];
  uint32_t rng = 42U;

  scan_box(dist, age, has);
  nref = icp_points_from_scan(dist, age, has, 1U, ref_pts, ICP_MAX_POINTS);
  check(nref >= 100U, "the synthetic room yields a full cloud");

  move_cloud(ref_pts, cur_pts, nref, 100.0f, 0.0f, 0.0f, 4.0f, &rng);
  check(icp_match(ref_pts, nref, cur_pts, nref, 0.0f, 0.0f, 0.0f, &res) == ICP_OK,
        "scan-to-scan match from synthetic data");
  check(fabsf(res.dx_mm - 100.0f) < 8.0f, "scan-to-scan recovers a 100 mm move");
  check(fabsf(res.dtheta_deg) < 1.0f, "scan-to-scan sees no rotation");
  check(res.used >= ICP_MIN_POINTS, "scan-to-scan has enough pairs to fuse");
}

/* -------------------------------------------------------------------------- */
int main(void)
{
  uint16_t dist[BINS];
  uint32_t age[BINS];
  uint8_t has[BINS];

  scan_box(dist, age, has);
  nref = icp_points_from_scan(dist, age, has, 1U, ref_pts, ICP_MAX_POINTS);
  ncur = nref;

  test_points();
  test_identity();
  test_known_motion();
  test_seed_matters();
  test_rejections();
  test_fusion();
  test_scan_roundtrip();

  printf("\nPASS: %d checks, %d failures\n", checks, failures);
  return (failures == 0) ? 0 : 1;
}
