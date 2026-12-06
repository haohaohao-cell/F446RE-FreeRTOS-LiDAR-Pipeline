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

#include <math.h>
#include <string.h>

#define ICP_STALE_MS 250U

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

  while (total_th > 3.14159265f)
  {
    total_th -= 6.28318531f;
  }
  while (total_th < -3.14159265f)
  {
    total_th += 6.28318531f;
  }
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
  if ((dist < ICP_SNAP_MM) && (drot < ICP_SNAP_DEG))
  {
    *out = *icp;
    return ICP_FUSE_SNAP;
  }

  out->x_mm = odom->x_mm + (ICP_ALPHA * dx);
  out->y_mm = odom->y_mm + (ICP_ALPHA * dy);
  out->theta_deg = odom->theta_deg + (ICP_ALPHA * icp_angle_diff_deg(icp->theta_deg, odom->theta_deg));
  while (out->theta_deg > 180.0f)
  {
    out->theta_deg -= 360.0f;
  }
  while (out->theta_deg <= -180.0f)
  {
    out->theta_deg += 360.0f;
  }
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
