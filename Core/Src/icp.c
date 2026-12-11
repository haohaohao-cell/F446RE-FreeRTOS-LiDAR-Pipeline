/* -----------------------------------------------------------------------------
 * icp.c - point-to-point ICP with the 2D Kabsch closed form.  See icp.h.
 *
 * The loop is the reference simulation's: associate -> estimate -> transform ->
 * measure.  The differences are all embedded compromises, and each one is at
 * the place where it matters:
 *   - nearest neighbour is brute force O(n*m) with n,m <= 120.  A k-d tree
 *     would be faster asymptotically and much more code, and at this size the
 *     constant factor wins.
 *   - the correspondence gate (ICP_ASSOC_MAX_MM) is not in the reference.  It
 *     is what turns "no shared geometry" into a rejection instead of a slow
 *     drag towards a wrong answer.
 *   - the transform is accumulated explicitly (R_total, t_total) instead of a
 *     homogeneous matrix, so there is no 3x3 multiply and no matrix library.
 *
 * All maths is single precision: this FPU has no double, and the input
 * resolution (50 mm cells, 1 deg bins) makes double pointless.
 * -------------------------------------------------------------------------- */

#include "icp.h"
#include "angle_wrap.h"

#include <math.h>
#include <string.h>

/* 120 x 120 nearest-neighbour search per iteration: optimised even in the -O0
 * Debug build (same rule as the planner files). */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O2")
#endif
#define ICP_STALE_MS 150U

/* ========================================================================== */
/* Points                                                                     */
/* ========================================================================== */
uint16_t icp_points_from_scan(const uint16_t *dist_mm, const uint32_t *age_ms,
                              const uint8_t *has_return, uint8_t lidar_cw,
                              icp_point_t *out, uint16_t max_points)
{
  uint16_t stride;
  uint16_t b;
  uint16_t n = 0U;

  if ((dist_mm == NULL) || (age_ms == NULL) || (has_return == NULL) ||
      (out == NULL) || (max_points == 0U))
  {
    return 0U;
  }
  stride = (uint16_t)((360U + max_points - 1U) / max_points);
  if (stride == 0U)
  {
    stride = 1U;
  }

  for (b = 0U; (b < 360U) && (n < max_points); b = (uint16_t)(b + stride))
  {
    float bearing_deg;
    float rad;
    uint16_t d;

    if (age_ms[b] > ICP_STALE_MS)
    {
      continue;
    }
    if (has_return[b] == 0U)
    {
      continue;
    }
    d = dist_mm[b];
    if ((d < ICP_SELF_RANGE_MM) || (d >= 4000U))
    {
      continue;
    }

    /* Beam 0 is forward (+y).  With the C1 mounted clockwise, bin b is b
     * degrees to the right, i.e. bearing = 90 - b in the sensor frame. */
    bearing_deg = 90.0f - ((lidar_cw != 0U) ? (float)b : -(float)b);
    rad = bearing_deg * 0.01745329252f;
    out[n].x_mm = (float)d * cosf(rad);
    out[n].y_mm = (float)d * sinf(rad);
    n++;
  }
  return n;
}

/* ========================================================================== */
/* Kabsch in 2D                                                               */
/* ========================================================================== */
/* Best rigid transform (R, t) with R*q_i + t ~= r_i.  Returns 0, or -1 when the
 * geometry is degenerate (no spread / no covariance). */
static int icp_kabsch(const icp_point_t *q, const icp_point_t *r,
                      const uint16_t *idx, uint16_t n,
                      float *out_dx, float *out_dy, float *out_dth)
{
  float qx = 0.0f;
  float qy = 0.0f;
  float rx = 0.0f;
  float ry = 0.0f;
  float a = 0.0f;
  float bb = 0.0f;
  float spread = 0.0f;
  float th;
  float cth;
  float sth;
  uint16_t i;

  if (n < 3U)
  {
    return -1;
  }
  for (i = 0U; i < n; i++)
  {
    qx += q[i].x_mm;
    qy += q[i].y_mm;
    rx += r[idx[i]].x_mm;
    ry += r[idx[i]].y_mm;
  }
  qx /= (float)n;
  qy /= (float)n;
  rx /= (float)n;
  ry /= (float)n;

  for (i = 0U; i < n; i++)
  {
    float cx = q[i].x_mm - qx;
    float cy = q[i].y_mm - qy;
    float ex = r[idx[i]].x_mm - rx;
    float ey = r[idx[i]].y_mm - ry;

    a += (cx * ex) + (cy * ey);
    bb += (cx * ey) - (cy * ex);
    spread += (cx * cx) + (cy * cy);
  }
  if ((spread < 1.0f) || (((a * a) + (bb * bb)) < 1.0e-6f))
  {
    return -1;
  }

  th = atan2f(bb, a);
  cth = cosf(th);
  sth = sinf(th);
  /* R*q + t = r with R = [[c,-s],[s,c]]  =>  t = r_mean - R*q_mean */
  *out_dx = rx - ((cth * qx) - (sth * qy));
  *out_dy = ry - ((sth * qx) + (cth * qy));
  *out_dth = th;
  return 0;
}

/* ========================================================================== */
/* Match                                                                      */
/* ========================================================================== */
static float icp_rmse(const icp_point_t *q, const icp_point_t *r,
                      const uint16_t *idx, uint16_t n)
{
  float sum = 0.0f;
  uint16_t i;

  for (i = 0U; i < n; i++)
  {
    float dx = q[i].x_mm - r[idx[i]].x_mm;
    float dy = q[i].y_mm - r[idx[i]].y_mm;

    sum += (dx * dx) + (dy * dy);
  }
  return sqrtf(sum / (float)n);
}

icp_status_t icp_match(const icp_point_t *ref, uint16_t ref_n,
                       const icp_point_t *cur, uint16_t cur_n,
                       float init_dx_mm, float init_dy_mm, float init_dtheta_deg,
                       icp_result_t *out)
{
  static icp_point_t q[ICP_MAX_POINTS];   /* 960 B, not on the caller's stack */
  static uint16_t idx[ICP_MAX_POINTS];
  float total_th;
  float total_x;
  float total_y;
  float prev_rmse = 1.0e30f;
  uint8_t iter;
  uint16_t used = 0U;
  uint16_t active;   /* points still surviving the correspondence gate */

  if ((ref == NULL) || (cur == NULL) || (out == NULL) || (ref_n == 0U) || (cur_n == 0U) ||
      (ref_n > ICP_MAX_POINTS) || (cur_n > ICP_MAX_POINTS) || (cur_n < 3U))
  {
    return ICP_ERR_ARGUMENT;
  }
  (void)memset(out, 0, sizeof(*out));
  out->points = ref_n;

  /* Apply the seed to the working cloud.  Everything after this point sees q as
   * "current points already moved by the predicted motion". */
  total_th = init_dtheta_deg * 0.01745329252f;
  total_x = init_dx_mm;
  total_y = init_dy_mm;
  {
    float c = cosf(total_th);
    float s = sinf(total_th);
    uint16_t i;

    for (i = 0U; i < cur_n; i++)
    {
      q[i].x_mm = (c * cur[i].x_mm) - (s * cur[i].y_mm) + total_x;
      q[i].y_mm = (s * cur[i].x_mm) + (c * cur[i].y_mm) + total_y;
    }
  }
  active = cur_n;

  for (iter = 0U; iter < ICP_MAX_ITER; iter++)
  {
    float assoc2 = ICP_ASSOC_MAX_MM * ICP_ASSOC_MAX_MM;
    uint16_t i;

    used = 0U;
    for (i = 0U; i < active; i++)
    {
      uint16_t j;
      uint16_t best = 0U;
      float best_d2 = 1.0e30f;

      for (j = 0U; j < ref_n; j++)
      {
        float dx = q[i].x_mm - ref[j].x_mm;
        float dy = q[i].y_mm - ref[j].y_mm;
        float d2 = (dx * dx) + (dy * dy);

        if (d2 < best_d2)
        {
          best_d2 = d2;
          best = j;
        }
      }
      if (best_d2 <= assoc2)
      {
        idx[used] = best;
        /* Compact the pair into q[used] so q[0..used) are the matched points.
         * Copying now also preserves the positions used by Kabsch. */
        q[used] = q[i];
        used++;
      }
    }

    if (used < 3U)
    {
      out->used = used;
      out->status = (uint8_t)ICP_REJECT_POINTS;
      return ICP_REJECT_POINTS;
    }

    {
      float dx;
      float dy;
      float th;
      float cth;
      float sth;

      if (icp_kabsch(q, ref, idx, used, &dx, &dy, &th) != 0)
      {
        out->used = used;
        out->status = (uint8_t)ICP_REJECT_DEGENERATE;
        return ICP_REJECT_DEGENERATE;
      }
      cth = cosf(th);
      sth = sinf(th);

      /* Apply the increment to the working cloud. */
      for (i = 0U; i < used; i++)
      {
        float px = q[i].x_mm;
        float py = q[i].y_mm;

        q[i].x_mm = (cth * px) - (sth * py) + dx;
        q[i].y_mm = (sth * px) + (cth * py) + dy;
      }

      /* Compose with the total: T_inc(T_total(p)). */
      {
        float nx = (cth * total_x) - (sth * total_y) + dx;
        float ny = (sth * total_x) + (cth * total_y) + dy;

        total_x = nx;
        total_y = ny;
        total_th += th;
      }
      active = used;
    }

    {
      float rmse = icp_rmse(q, ref, idx, used);

      out->iters = (uint8_t)(iter + 1U);
      out->used = used;
      out->rmse_mm = rmse;
      if ((rmse <= ICP_CONVERGE_MM) || ((prev_rmse - rmse) <= ICP_CONVERGE_MM))
      {
        out->converged = 1U;
        break;
      }
      prev_rmse = rmse;
    }
  }

  /* Final association + RMSE, so the reported quality matches the reported
   * transform rather than the one from before the last step. */
  {
    float best_sum = 0.0f;
    uint16_t i;

    for (i = 0U; i < active; i++)
    {
      uint16_t j;
      float best_d2 = 1.0e30f;

      for (j = 0U; j < ref_n; j++)
      {
        float dx = q[i].x_mm - ref[j].x_mm;
        float dy = q[i].y_mm - ref[j].y_mm;
        float d2 = (dx * dx) + (dy * dy);

        if (d2 < best_d2)
        {
          best_d2 = d2;
        }
      }
      best_sum += best_d2;
    }
    out->used = active;
    out->rmse_mm = (active != 0U) ? sqrtf(best_sum / (float)active) : 0.0f;
  }

  total_th = angle_wrap180_cc(total_th * 57.2957795f) / 57.2957795f;
  out->dx_mm = total_x;
  out->dy_mm = total_y;
  out->dtheta_deg = total_th * 57.2957795f;

  if ((!isfinite(out->dx_mm)) || (!isfinite(out->dy_mm)) || (!isfinite(out->dtheta_deg)) ||
      (out->used < 3U))
  {
    out->status = (uint8_t)ICP_REJECT_DEGENERATE;
    return ICP_REJECT_DEGENERATE;
  }
  if (out->rmse_mm > ICP_MAX_RMSE_MM)
  {
    out->status = (uint8_t)ICP_REJECT_RMSE;
    return ICP_REJECT_RMSE;
  }
  out->status = (uint8_t)ICP_OK;
  return ICP_OK;
}

/* ========================================================================== */
/* Fusion                                                                     */
/* ========================================================================== */
float icp_angle_diff_deg(float a_deg, float b_deg)
{
  float d = fmodf((a_deg - b_deg) + 180.0f, 360.0f);

  if (d < 0.0f)
  {
    d += 360.0f;
  }
  return d - 180.0f;
}

icp_fuse_t icp_fuse_pose(const icp_pose_t *odom, const icp_pose_t *icp,
                         const icp_result_t *r, icp_pose_t *out)
{
  float dx;
  float dy;
  float dist;
  float drot;

  if ((odom == NULL) || (icp == NULL) || (r == NULL) || (out == NULL))
  {
    return ICP_FUSE_REJECT;
  }
  if ((r->used < ICP_MIN_POINTS) || (r->rmse_mm > ICP_MAX_RMSE_MM) ||
      (r->status != (uint8_t)ICP_OK))
  {
    return ICP_FUSE_REJECT;
  }

  dx = icp->x_mm - odom->x_mm;
  dy = icp->y_mm - odom->y_mm;
  dist = sqrtf((dx * dx) + (dy * dy));
  drot = fabsf(icp_angle_diff_deg(icp->theta_deg, odom->theta_deg));

  if ((dist > ICP_MAX_CORR_MM) || (drot > ICP_MAX_CORR_DEG))
  {
    return ICP_FUSE_REJECT;
  }
  /* SNAP was removed: small corrections are still noise, not truth. Blend with
   * alpha instead. Heading uses a smaller alpha (gyro is more reliable). */
  out->x_mm = odom->x_mm + (ICP_ALPHA * dx);
  out->y_mm = odom->y_mm + (ICP_ALPHA * dy);
  out->theta_deg = odom->theta_deg + (ICP_ALPHA_THETA * icp_angle_diff_deg(icp->theta_deg, odom->theta_deg));
  out->theta_deg = angle_wrap180_oc(out->theta_deg);
  return ICP_FUSE_BLEND;
}

const char *icp_status_text(icp_status_t s)
{
  switch (s)
  {
    case ICP_OK:                return "OK";
    case ICP_REJECT_POINTS:     return "REJECT_POINTS";
    case ICP_REJECT_RMSE:       return "REJECT_RMSE";
    case ICP_REJECT_DEGENERATE: return "REJECT_DEGENERATE";
    case ICP_REJECT_CORR:       return "REJECT_CORR";
    case ICP_ERR_ARGUMENT:      return "ERR_ARGUMENT";
    default:                    return "?";
  }
}

const char *icp_fuse_text(icp_fuse_t f)
{
  switch (f)
  {
    case ICP_FUSE_REJECT: return "REJECT";
    case ICP_FUSE_BLEND:  return "BLEND";
    case ICP_FUSE_SNAP:   return "SNAP";
    default:              return "?";
  }
}

/* ========================================================================== */
/* Tracker: consecutive scans -> pose correction (2026-12-06)                 */
/* ========================================================================== */
/* WHY POINT-TO-LINE HERE (not icp_match)
 * --------------------------------------
 * The 3-degree point-to-point matcher above is biased towards "no motion" on
 * real walls: consecutive samples on a wall 2 m away are 100 mm apart, so the
 * nearest neighbour of a moved point is usually the SAME sample it was before,
 * and the fit settles halfway (host probe: 40 mm true -> 19 mm matched, RMSE
 * 30 mm).  The tracker therefore uses point-to-line: the reference keeps one
 * point every ICP_REF_STRIDE degrees in a fixed angular grid, each with the
 * local wall normal from its neighbours, and the error is the distance of a
 * current point to the reference LINE, which does not care where along the
 * wall the samples fall.  The angular grid also bounds the nearest-neighbour
 * search to +-ICP_REF_WINDOW slots around the point's bearing.
 *
 * Frames.  The sensor frame is +x right, +y forward (icp_points_from_scan);
 * the pose frame measures heading from +x, and heading 90 = "forward at boot".
 * So a sensor point s seen from pose (px, py, h) is, in the pose frame,
 *     w = R(h - 90) * s + (px, py)
 * and the motion between two scans, expressed in the previous SENSOR frame,
 * is what the matcher returns (p_ref = R p_cur + t). */
#define ICP_REF_STRIDE    2U                       /* degrees per ref slot  */
#define ICP_REF_SLOTS     (360U / ICP_REF_STRIDE)
#define ICP_REF_WINDOW    8                        /* +-16 deg search       */
#define ICP_P2L_GATE_MM   80.0f                    /* point-to-line gate    */
#define ICP_NORMAL_GAP_MM 150.0f                   /* neighbours on one wall*/
#define ICP_NORMAL_WINDOW 3                        /* +-6 deg for normal    */

typedef struct
{
  float   x;
  float   y;
  float   nx;
  float   ny;
  uint8_t ok;      /* point present and a normal could be formed */
} icp_ref_slot_t;

static icp_ref_slot_t     s_trk_ref[ICP_REF_SLOTS];
static icp_point_t        s_trk_cur[ICP_MAX_POINTS];
static uint16_t           s_trk_ref_n;
static icp_pose_t         s_trk_ref_pose;
static uint8_t            s_trk_have_ref;
static icp_track_stats_t  s_trk;

static void icp_rot(float deg, float x, float y, float *ox, float *oy)
{
  float r = deg * 0.01745329252f;
  float c = cosf(r);
  float s = sinf(r);

  *ox = (c * x) - (s * y);
  *oy = (s * x) + (c * y);
}

/* Same bin -> point rule as icp_points_from_scan, into the angular grid. */
static uint16_t icp_ref_build(const uint16_t *dist_mm, const uint32_t *age_ms,
                              const uint8_t *has_return, uint8_t lidar_cw)
{
  uint16_t k;
  uint16_t n = 0U;

  for (k = 0U; k < ICP_REF_SLOTS; k++)
  {
    uint16_t b = (uint16_t)(k * ICP_REF_STRIDE);
    uint16_t d = dist_mm[b];
    float rad;

    s_trk_ref[k].ok = 0U;
    if ((age_ms[b] > ICP_STALE_MS) || (has_return[b] == 0U) ||
        (d < ICP_SELF_RANGE_MM) || (d >= 4000U))
    {
      continue;
    }
    rad = (90.0f - ((lidar_cw != 0U) ? (float)b : -(float)b)) * 0.01745329252f;
    s_trk_ref[k].x = (float)d * cosf(rad);
    s_trk_ref[k].y = (float)d * sinf(rad);
    s_trk_ref[k].ok = 2U;   /* point only, normal pending */
  }
  /* Normals from angular neighbours within NORMAL_WINDOW, only when neighbours
   * lie on the same surface. Using a wider window (±6°) for more stable normals
   * at close range. */
  for (k = 0U; k < ICP_REF_SLOTS; k++)
  {
    float tx = 0.0f;
    float ty = 0.0f;
    uint16_t w;
    uint16_t count = 0U;
    float len;

    if (s_trk_ref[k].ok == 0U)
    {
      continue;
    }
    for (w = 1U; w <= ICP_NORMAL_WINDOW; w++)
    {
      uint16_t a = (uint16_t)((k + ICP_REF_SLOTS - w) % ICP_REF_SLOTS);
      uint16_t c = (uint16_t)((k + w) % ICP_REF_SLOTS);
      float dx_a, dy_a, dx_c, dy_c;

      if (s_trk_ref[a].ok != 0U)
      {
        dx_a = s_trk_ref[k].x - s_trk_ref[a].x;
        dy_a = s_trk_ref[k].y - s_trk_ref[a].y;
        if (sqrtf((dx_a * dx_a) + (dy_a * dy_a)) <= ICP_NORMAL_GAP_MM)
        {
          tx -= dy_a;
          ty += dx_a;
          count++;
        }
      }
      if (s_trk_ref[c].ok != 0U)
      {
        dx_c = s_trk_ref[c].x - s_trk_ref[k].x;
        dy_c = s_trk_ref[c].y - s_trk_ref[k].y;
        if (sqrtf((dx_c * dx_c) + (dy_c * dy_c)) <= ICP_NORMAL_GAP_MM)
        {
          tx -= dy_c;
          ty += dx_c;
          count++;
        }
      }
    }
    if (count < 2U)
    {
      s_trk_ref[k].ok = 3U;
      continue;
    }
    len = sqrtf((tx * tx) + (ty * ty));
    if (len < 1.0f)
    {
      s_trk_ref[k].ok = 3U;
      continue;
    }
    s_trk_ref[k].nx = tx / len;
    s_trk_ref[k].ny = ty / len;
  }
  for (k = 0U; k < ICP_REF_SLOTS; k++)
  {
    if (s_trk_ref[k].ok == 2U)
    {
      s_trk_ref[k].ok = 1U;
      n++;
    }
    else
    {
      s_trk_ref[k].ok = 0U;
    }
  }
  return n;
}

/* Point-to-line Gauss-Newton on (tx, ty, theta).  Seed in, result in *out with
 * the same convention as icp_match (p_ref = R p_cur + t). */
static icp_status_t icp_match_p2l(const icp_point_t *cur, uint16_t cur_n,
                                  float sx, float sy, float sth, icp_result_t *out)
{
  float tx = sx;
  float ty = sy;
  float th = sth;
  uint8_t it;
  uint16_t used = 0U;
  float sse = 0.0f;

  (void)memset(out, 0, sizeof(*out));
  out->points = s_trk_ref_n;
  for (it = 0U; it < ICP_MAX_ITER; it++)
  {
    float a11 = 0.0f, a12 = 0.0f, a13 = 0.0f, a22 = 0.0f, a23 = 0.0f, a33 = 0.0f;
    float b1 = 0.0f, b2 = 0.0f, b3 = 0.0f;
    float c = cosf(th * 0.01745329252f);
    float s = sinf(th * 0.01745329252f);
    float det;
    float dx;
    float dy;
    float dth;
    uint16_t i;

    used = 0U;
    sse = 0.0f;
    for (i = 0U; i < cur_n; i++)
    {
      float px = (c * cur[i].x_mm) - (s * cur[i].y_mm) + tx;
      float py = (s * cur[i].x_mm) + (c * cur[i].y_mm) + ty;
      /* bearing of p in the ref sensor frame -> bin -> slot (inverse of the
       * build rule: bearing = 90 - b for a CW sensor) */
      float bearing = atan2f(py, px) * 57.2957795f;
      int32_t b = (int32_t)lroundf(90.0f - bearing);
      int32_t k0;
      int32_t w;
      int32_t best = -1;
      float bd = 1.0e12f;
      float r;
      float jx;
      float jy;
      float jt;

      b = ((b % 360) + 360) % 360;
      k0 = (b + (int32_t)(ICP_REF_STRIDE / 2U)) / (int32_t)ICP_REF_STRIDE;
      for (w = -ICP_REF_WINDOW; w <= ICP_REF_WINDOW; w++)
      {
        int32_t k = (k0 + w + (int32_t)ICP_REF_SLOTS) % (int32_t)ICP_REF_SLOTS;
        float ex;
        float ey;
        float d2;

        if (s_trk_ref[k].ok == 0U)
        {
          continue;
        }
        ex = px - s_trk_ref[k].x;
        ey = py - s_trk_ref[k].y;
        d2 = (ex * ex) + (ey * ey);
        if (d2 < bd)
        {
          bd = d2;
          best = k;
        }
      }
      if ((best < 0) || (bd > (ICP_ASSOC_MAX_MM * ICP_ASSOC_MAX_MM)))
      {
        continue;
      }
      r = (s_trk_ref[best].nx * (px - s_trk_ref[best].x)) +
          (s_trk_ref[best].ny * (py - s_trk_ref[best].y));
      if (fabsf(r) > ICP_P2L_GATE_MM)
      {
        continue;
      }
      /* d r / d(dtx, dty, dth[rad]) for p'' = R(dth) p' + dt */
      jx = s_trk_ref[best].nx;
      jy = s_trk_ref[best].ny;
      /* rotation about the ref origin, so p is taken relative to the origin */
      jt = (jx * (-py)) + (jy * px);
      a11 += jx * jx; a12 += jx * jy; a13 += jx * jt;
      a22 += jy * jy; a23 += jy * jt; a33 += jt * jt;
      b1 -= jx * r;   b2 -= jy * r;   b3 -= jt * r;
      sse += r * r;
      used++;
    }
    if (used < 3U)
    {
      out->used = used;
      out->status = (uint8_t)ICP_REJECT_POINTS;
      return ICP_REJECT_POINTS;
    }

    /* Reject near-degenerate geometry: check spread along and perpendicular to
     * the motion direction. A corridor with few cross points has spread in only
     * one direction, which makes the longitudinal fit unreliable. */
    {
      float spread_along = 0.0f;
      float spread_perp = 0.0f;
      float motion_len = sqrtf((sx * sx) + (sy * sy));
      float mx = 0.0f, my = 0.0f;
      float ux = 1.0f, uy = 0.0f;
      float vx = 0.0f, vy = 1.0f;
      uint16_t i;

      if (motion_len > 1.0f)
      {
        ux = sx / motion_len;
        uy = sy / motion_len;
        vx = -uy;
        vy = ux;
      }
      for (i = 0U; i < used; i++)
      {
        mx += cur[i].x_mm;
        my += cur[i].y_mm;
      }
      mx /= (float)used;
      my /= (float)used;
      for (i = 0U; i < used; i++)
      {
        float dx = cur[i].x_mm - mx;
        float dy = cur[i].y_mm - my;
        float proj_u = (dx * ux) + (dy * uy);
        float proj_v = (dx * vx) + (dy * vy);

        spread_along += proj_u * proj_u;
        spread_perp += proj_v * proj_v;
      }
      spread_along = sqrtf(spread_along / (float)used);
      spread_perp = sqrtf(spread_perp / (float)used);
      if ((spread_along < 150.0f) || (spread_perp < 150.0f))
      {
        out->used = used;
        out->status = (uint8_t)ICP_REJECT_DEGENERATE;
        return ICP_REJECT_DEGENERATE;
      }
    }

    /* 3x3 symmetric solve (Cramer).  A near-singular system means the walls
     * constrain only one direction (a straight corridor): refuse. */
    det = (a11 * ((a22 * a33) - (a23 * a23))) - (a12 * ((a12 * a33) - (a23 * a13))) +
          (a13 * ((a12 * a23) - (a22 * a13)));
    if (fabsf(det) < (1.0e-6f * (a11 + a22) * (a11 + a22) * a33 + 1.0e-9f))
    {
      out->used = used;
      out->status = (uint8_t)ICP_REJECT_DEGENERATE;
      return ICP_REJECT_DEGENERATE;
    }
    dx = ((b1 * ((a22 * a33) - (a23 * a23))) - (a12 * ((b2 * a33) - (a23 * b3))) +
          (a13 * ((b2 * a23) - (a22 * b3)))) / det;
    dy = ((a11 * ((b2 * a33) - (a23 * b3))) - (b1 * ((a12 * a33) - (a23 * a13))) +
          (a13 * ((a12 * b3) - (b2 * a13)))) / det;
    dth = ((a11 * ((a22 * b3) - (b2 * a23))) - (a12 * ((a12 * b3) - (b2 * a13))) +
           (b1 * ((a12 * a23) - (a22 * a13)))) / det;
    /* 2026-12-08: a nearly singular system (one wall + a few cross points, a
     * scan smeared by a turn) passes the det gate above and can return a huge
     * step.  Unchecked, that rotation reached an angle-wrap loop that never ends
     * (the likely cause of the 12-08 IWDG reset).  One Gauss-Newton step larger
     * than the whole allowed correction is a divergence, not a fit: refuse. */
    if (!isfinite(dx) || !isfinite(dy) || !isfinite(dth) ||
        (fabsf(dx) > ICP_MAX_CORR_MM) || (fabsf(dy) > ICP_MAX_CORR_MM) ||
        (fabsf(dth * 57.2957795f) > ICP_MAX_CORR_DEG))
    {
      out->used = used;
      out->status = (uint8_t)ICP_REJECT_CORR;
      return ICP_REJECT_CORR;
    }
    /* compose: p -> R(dth) (R p + t) + d */
    {
      float cd = cosf(dth);
      float sd = sinf(dth);
      float ntx = (cd * tx) - (sd * ty) + dx;
      float nty = (sd * tx) + (cd * ty) + dy;

      tx = ntx;
      ty = nty;
      th += dth * 57.2957795f;
    }
    out->iters = (uint8_t)(it + 1U);
    if ((fabsf(dx) < ICP_CONVERGE_MM) && (fabsf(dy) < ICP_CONVERGE_MM) &&
        (fabsf(dth * 57.2957795f) < 0.01f))
    {
      out->converged = 1U;
      break;
    }
  }
  out->dx_mm = tx;
  out->dy_mm = ty;
  out->dtheta_deg = th;
  out->used = used;
  out->rmse_mm = sqrtf(sse / (float)used);
  /* The sum of eight bounded steps can still wander: the total must stay a
   * correction of the seed, never a new pose from nowhere. */
  if (!isfinite(tx) || !isfinite(ty) || !isfinite(th) ||
      (fabsf(icp_angle_diff_deg(th, sth)) > ICP_MAX_CORR_DEG))
  {
    out->status = (uint8_t)ICP_REJECT_CORR;
    return ICP_REJECT_CORR;
  }
  out->status = (uint8_t)ICP_OK;
  return ICP_OK;
}

void icp_track_reset(void)
{
  s_trk_have_ref = 0U;
  s_trk_ref_n = 0U;
  (void)memset(&s_trk, 0, sizeof(s_trk));
}

void icp_track_get_stats(icp_track_stats_t *out)
{
  if (out != NULL)
  {
    *out = s_trk;
  }
}

icp_fuse_t icp_track_step(const uint16_t *dist_mm, const uint32_t *age_ms,
                          const uint8_t *has_return, uint8_t lidar_cw,
                          const icp_pose_t *odom, uint8_t apply,
                          icp_pose_t *corr)
{
  return icp_track_step_deskewed(dist_mm, age_ms, has_return, lidar_cw,
                                  NULL, NULL, odom, apply, corr);
}

icp_fuse_t icp_track_step_deskewed(const uint16_t *dist_mm, const uint32_t *age_ms,
                                    const uint8_t *has_return, uint8_t lidar_cw,
                                    const uint32_t *scan_ms,
                                    uint8_t (*pose_at)(uint32_t stamp_ms, icp_pose_t *out),
                                    const icp_pose_t *odom, uint8_t apply,
                                    icp_pose_t *corr)
{
  uint16_t     n;
  icp_result_t r;
  icp_pose_t   icp_pose;
  icp_pose_t   fused;
  icp_fuse_t   f = ICP_FUSE_REJECT;
  float        sx;
  float        sy;

  if ((odom == NULL) || (corr == NULL))
  {
    return ICP_FUSE_REJECT;
  }
  corr->x_mm = 0.0f;
  corr->y_mm = 0.0f;
  corr->theta_deg = 0.0f;

  /* Deskew: transform each bin to what it would be if measured from the current
   * pose. Uses full pose transform. Only applied when rotation is small (<5 deg);
   * during turns the angular approximation would cause misalignment.
   * Bins where pose history fails are marked stale. */
  if ((scan_ms != NULL) && (pose_at != NULL))
  {
    static uint16_t deskewed_dist[360];
    static uint32_t deskewed_age[360];
    uint16_t b;
    float max_rotation = 0.0f;

    /* Check maximum rotation to decide if deskew is safe. */
    for (b = 0U; b < 360U; b++)
    {
      icp_pose_t beam_pose;
      uint32_t stamp;
      float rot;

      if ((age_ms[b] > ICP_STALE_MS) || (has_return[b] == 0U) || (dist_mm[b] == 0U))
      {
        continue;
      }
      stamp = *scan_ms - age_ms[b];
      if ((pose_at(stamp, &beam_pose) == 0U) || (beam_pose.theta_deg < -360.0f))
      {
        continue;
      }
      rot = fabsf(icp_angle_diff_deg(odom->theta_deg, beam_pose.theta_deg));
      if (rot > max_rotation)
      {
        max_rotation = rot;
      }
    }

    if (max_rotation < 5.0f)
    {
      for (b = 0U; b < 360U; b++)
      {
        icp_pose_t beam_pose;
        uint32_t stamp;
        float wx, wy, lx, ly, r, bearing_world;

        deskewed_dist[b] = dist_mm[b];
        deskewed_age[b] = age_ms[b];

        if ((age_ms[b] > ICP_STALE_MS) || (has_return[b] == 0U) || (dist_mm[b] == 0U))
        {
          continue;
        }
        stamp = *scan_ms - age_ms[b];
        if ((pose_at(stamp, &beam_pose) == 0U) || (beam_pose.theta_deg < -360.0f))
        {
          deskewed_age[b] = ICP_STALE_MS + 1U;
          continue;
        }

        bearing_world = beam_pose.theta_deg - ((lidar_cw != 0U) ? (float)b : -(float)b);
        wx = beam_pose.x_mm + ((float)dist_mm[b] * cosf(bearing_world * 0.01745329252f));
        wy = beam_pose.y_mm + ((float)dist_mm[b] * sinf(bearing_world * 0.01745329252f));

        {
          float dx = wx - odom->x_mm;
          float dy = wy - odom->y_mm;
          float angle = -(odom->theta_deg - 90.0f) * 0.01745329252f;
          float c = cosf(angle);
          float s = sinf(angle);

          lx = (c * dx) - (s * dy);
          ly = (s * dx) + (c * dy);
        }

        r = sqrtf((lx * lx) + (ly * ly));
        if ((r < 150.0f) || (r >= 4000.0f))
        {
          deskewed_age[b] = ICP_STALE_MS + 1U;
          continue;
        }
        deskewed_dist[b] = (uint16_t)(r + 0.5f);
      }
      n = icp_points_from_scan(deskewed_dist, deskewed_age, has_return, lidar_cw,
                               s_trk_cur, (uint16_t)ICP_MAX_POINTS);
    }
    else
    {
      n = icp_points_from_scan(dist_mm, age_ms, has_return, lidar_cw,
                               s_trk_cur, (uint16_t)ICP_MAX_POINTS);
    }
  }
  else
  {
    n = icp_points_from_scan(dist_mm, age_ms, has_return, lidar_cw,
                             s_trk_cur, (uint16_t)ICP_MAX_POINTS);
  }

  if (n < ICP_MIN_POINTS)
  {
    s_trk.too_few++;
    s_trk_have_ref = 0U;
    return ICP_FUSE_REJECT;
  }

  if (s_trk_have_ref != 0U)
  {
    float dth = icp_angle_diff_deg(odom->theta_deg, s_trk_ref_pose.theta_deg);
    icp_status_t st;

    icp_rot(-(s_trk_ref_pose.theta_deg - 90.0f),
            odom->x_mm - s_trk_ref_pose.x_mm, odom->y_mm - s_trk_ref_pose.y_mm,
            &sx, &sy);
    s_trk.runs++;
    st = icp_match_p2l(s_trk_cur, n, sx, sy, dth, &r);
    s_trk.last = r;
    if (st == ICP_OK)
    {
      float wx;
      float wy;

      s_trk.matched++;
      icp_rot(s_trk_ref_pose.theta_deg - 90.0f, r.dx_mm, r.dy_mm, &wx, &wy);
      icp_pose.x_mm = s_trk_ref_pose.x_mm + wx;
      icp_pose.y_mm = s_trk_ref_pose.y_mm + wy;
      icp_pose.theta_deg = angle_wrap180_oc(s_trk_ref_pose.theta_deg + r.dtheta_deg);

      s_trk.last_dx_mm = icp_pose.x_mm - odom->x_mm;
      s_trk.last_dy_mm = icp_pose.y_mm - odom->y_mm;
      s_trk.last_dth_deg = icp_angle_diff_deg(icp_pose.theta_deg, odom->theta_deg);

      f = icp_fuse_pose(odom, &icp_pose, &r, &fused);
      if (f != ICP_FUSE_REJECT)
      {
        corr->x_mm = fused.x_mm - odom->x_mm;
        corr->y_mm = fused.y_mm - odom->y_mm;
        corr->theta_deg = icp_angle_diff_deg(fused.theta_deg, odom->theta_deg);
        s_trk.accepted++;
        s_trk.sum_abs_mm += sqrtf((corr->x_mm * corr->x_mm) + (corr->y_mm * corr->y_mm));
        s_trk.sum_abs_deg += fabsf(corr->theta_deg);
        if (apply != 0U)
        {
          s_trk.applied++;
        }
      }
      else
      {
        s_trk.fuse_rejected++;
      }
    }
    else
    {
      s_trk.match_rejected++;
    }
  }
  s_trk.last_fuse = (uint8_t)f;

  /* Build reference from the same deskewed scan if rotation was small. */
  if ((scan_ms != NULL) && (pose_at != NULL))
  {
    static uint16_t ref_dist[360];
    static uint32_t ref_age[360];
    uint16_t b;
    float max_rotation = 0.0f;

    for (b = 0U; b < 360U; b++)
    {
      icp_pose_t beam_pose;
      uint32_t stamp;
      float rot;

      if ((age_ms[b] > ICP_STALE_MS) || (has_return[b] == 0U) || (dist_mm[b] == 0U))
      {
        continue;
      }
      stamp = *scan_ms - age_ms[b];
      if ((pose_at(stamp, &beam_pose) == 0U) || (beam_pose.theta_deg < -360.0f))
      {
        continue;
      }
      rot = fabsf(icp_angle_diff_deg(odom->theta_deg, beam_pose.theta_deg));
      if (rot > max_rotation)
      {
        max_rotation = rot;
      }
    }

    if (max_rotation < 5.0f)
    {
      for (b = 0U; b < 360U; b++)
      {
        icp_pose_t beam_pose;
        uint32_t stamp;
        float wx, wy, lx, ly, r, bearing_world;

        ref_dist[b] = dist_mm[b];
        ref_age[b] = age_ms[b];

        if ((age_ms[b] > ICP_STALE_MS) || (has_return[b] == 0U) || (dist_mm[b] == 0U))
        {
          continue;
        }
        stamp = *scan_ms - age_ms[b];
        if ((pose_at(stamp, &beam_pose) == 0U) || (beam_pose.theta_deg < -360.0f))
        {
          ref_age[b] = ICP_STALE_MS + 1U;
          continue;
        }

        bearing_world = beam_pose.theta_deg - ((lidar_cw != 0U) ? (float)b : -(float)b);
        wx = beam_pose.x_mm + ((float)dist_mm[b] * cosf(bearing_world * 0.01745329252f));
        wy = beam_pose.y_mm + ((float)dist_mm[b] * sinf(bearing_world * 0.01745329252f));

        {
          float dx = wx - odom->x_mm;
          float dy = wy - odom->y_mm;
          float angle = -(odom->theta_deg - 90.0f) * 0.01745329252f;
          float c = cosf(angle);
          float s = sinf(angle);

          lx = (c * dx) - (s * dy);
          ly = (s * dx) + (c * dy);
        }

        r = sqrtf((lx * lx) + (ly * ly));
        if ((r < 150.0f) || (r >= 4000.0f))
        {
          ref_age[b] = ICP_STALE_MS + 1U;
          continue;
        }
        ref_dist[b] = (uint16_t)(r + 0.5f);
      }
      s_trk_ref_n = icp_ref_build(ref_dist, ref_age, has_return, lidar_cw);
    }
    else
    {
      s_trk_ref_n = icp_ref_build(dist_mm, age_ms, has_return, lidar_cw);
    }
  }
  else
  {
    s_trk_ref_n = icp_ref_build(dist_mm, age_ms, has_return, lidar_cw);
  }

  s_trk_ref_pose = *odom;
  if ((apply != 0U) && (f != ICP_FUSE_REJECT))
  {
    s_trk_ref_pose.x_mm += corr->x_mm;
    s_trk_ref_pose.y_mm += corr->y_mm;
    s_trk_ref_pose.theta_deg += corr->theta_deg;
  }
  s_trk_have_ref = (s_trk_ref_n >= ICP_MIN_POINTS) ? 1U : 0U;
  return f;
}
