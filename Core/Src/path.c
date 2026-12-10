/* =============================================================================
 * 【中文导读】path.c —— 从"位姿"到"左右轮转速"：路径生成 + 航向控制
 *
 * 这个文件是规划器（maze.c/flood_nav）和电机（motor.c）之间的接缝：
 * 输入是当前位姿和目标点，输出是左右轮的目标 rpm。
 *
 * 两件事：
 *   A. 生成航点（path_generate_*）
 *      - 直线：每 100 mm 一个点，最后一个点打上 FINAL 标记；
 *      - "L 形"（manhattan）：先整段 y、再整段 x，拐角是显式航点，
 *        这样控制器会在拐角做且只做一次 90° 原地转。
 *      - 为什么要每 100 mm 一个点而不是只给终点：车不是沿直线完美走的，
 *        频繁用小段纠偏比一次长直线更稳，且到点判定简单（只看当前航点）。
 *
 *   B. 跟踪航点（path_track_step）
 *      这是一个被简化成"航向 + 速度"的纯追踪（pure pursuit）：
 *        1) 到航点的方位角 bearing = atan2(dy, dx)
 *        2) 航向误差 err = wrap(bearing - heading)     <- 归一到 ±180°
 *        3) 角速度指令 w = KP * err，限幅 ±90 °/s
 *        4) 前进速度 v = VMAX * cos(err)，并夹在 [40, 120] mm/s；
 *           误差大于 45° 时 v = 0，原地转（横着开没有意义，还会撞墙）
 *        5) 差速逆运动学：
 *             v_left  = v - w * 轮距/2
 *             v_right = v + w * 轮距/2
 *        6) mm/s -> rpm（除以轮子周长乘 60），交给 motor.c
 *
 * 为什么只用 P 不用 PID：航向环的被控对象（轮速->角速度）本身已经有
 * motor.c 的转速闭环在里面了，外面再套积分容易和它打架；而且每个新增
 * 参数都需要实车整定，本科项目里"能稳、能解释"比"理论最优"重要。
 * ========================================================================== */

/* -----------------------------------------------------------------------------
 * path.c - straight-line waypoint generation + the heading controller.
 *
 * STATUS OF THIS FILE: the geometry and the control law are COMPLETE and
 * self-consistent, the numbers are NOT validated.  Everything in path.h tagged
 * 待上板整定 is a guess that must be tuned on the real chassis.  What is proven
 * today is only that the code compiles and that the maths has no division by
 * zero / atan2(0,0) traps on the degenerate cases.
 *
 * WHY ONLY A STRAIGHT LINE / AN L: a real planner (A*, ICP/OGM) belongs to the
 * final development block.  Part 2 asks for "Bluetooth target -> path -> PID",
 * and the three acceptance trials are three arms of a cross-shaped maze whose
 * corridors run along the world axes (Part 2 slides 2-3).  The honest minimum
 * is therefore: emit the two axis-aligned legs to the target, mark the last
 * point, and let the controller track them.  Replacing this function with a
 * planner does not touch the controller or the motor layer.
 *
 * THE CONTROL LAW (pure pursuit reduced to heading + speed):
 *   1. bearing to the waypoint = atan2(dy, dx)
 *   2. heading error = bearing - pose.heading, wrapped to +-180
 *   3. yaw rate demand = KP * error, clamped
 *   4. forward speed = V_MAX * cos(error), clamped to [V_MIN, V_MAX], and 0 when
 *      the error is large enough that turning in place is better
 *   5. differential drive inverse kinematics -> wheel speeds -> RPM
 * This is a P controller on heading with a speed schedule; it is deliberately
 * the simplest thing that can track a polyline, because every extra term is
 * another constant that cannot be tuned without hardware.
 * -------------------------------------------------------------------------- */

#include "path.h"
#include "angle_wrap.h"
#include "board_pins.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#define PATH_DEG_PER_RAD  57.2957795f
#define PATH_RAD_PER_DEG   0.0174533f

/* Wheel circumference in mm, from the same (unverified) diameter the odometry
 * uses.  RPM = mm/s / circumference * 60. */
#define PATH_WHEEL_CIRC_MM  (BOARD_PI_F * BOARD_WHEEL_DIAMETER_MM)

static path_stats_t s_stats;

/* Stats are written from two different tasks (PathGen and PID/Motor), so the
 * counters are updated under the same short memory-only critical section the
 * pose snapshot uses. */
static void stats_add(uint32_t *counter, uint32_t delta)
{
  taskENTER_CRITICAL();
  *counter += delta;
  taskEXIT_CRITICAL();
}

static float path_sqrt(float v)
{
  return sqrtf(v);
}

static float path_abs(float v)
{
  return (v < 0.0f) ? -v : v;
}

/* Wrap an angle to (-180, 180].  Constant time (angle_wrap.h): the old while
 * loops never ended for an inf or astronomically large input. */
static float wrap180(float deg)
{
  return angle_wrap180_oc(deg);
}

int path_generate_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                       path_point_t *out, uint16_t max_points)
{
  float dx = (float)(x1 - x0);
  float dy = (float)(y1 - y0);
  float dist = path_sqrt((dx * dx) + (dy * dy));
  float steps_f;
  uint16_t steps;
  uint16_t i;

  if ((out == NULL) || (max_points == 0U))
  {
    return -1;
  }

  if (dist < 0.5f)
  {
    /* Already there: no waypoints.  The caller must not leave the car thinking
     * it is tracking something. */
    return 0;
  }

  /* 分段数 = 距离 / 100 mm 向上取整。ceil 保证最后一点不会超过目标，
   * 再配合下面的 t=(i+1)/steps，最后一点恰好落在目标上（四舍五入误差 ≤0.5 mm）。 */
  steps_f = ceilf(dist / (float)PATH_STEP_MM);

  /* A pure ceil() can exceed what the caller can hold (dist > 16 * 100 mm). */
  if (steps_f > (float)max_points)
  {
    return -2;
  }
  steps = (uint16_t)steps_f;
  if (steps == 0U)
  {
    steps = 1U;
  }

  /* 线性插值：t 从 1/steps 走到 1，所以第一个点就在 100 mm 处，
   * 起点本身不会被当成航点（否则车会"到达"还没出发的地方）。 */
  for (i = 0U; i < steps; i++)
  {
    float t = (float)(i + 1U) / (float)steps;

    out[i].x_mm = (int16_t)lroundf((float)x0 + (dx * t));
    out[i].y_mm = (int16_t)lroundf((float)y0 + (dy * t));
    out[i].flags = (i == (uint16_t)(steps - 1U)) ? (uint8_t)PATH_FLAG_FINAL : 0U;
    out[i].v_cap = 0U;
    out[i].index = i;
  }

  /* Intentionally no stats update here: this is a pure geometry function, and
   * the caller already knows how many points it got (path_note_generated). */
  return (int)steps;
}

/* ---------------------------------------------------------------------------
 * Axis-aligned paths (see path.h).  Written as two legs so that the corner is
 * an explicit waypoint: the controller's "turn in place above 45 degrees" rule
 * then does exactly one 90 degree pivot at the junction and nothing else.
 * ------------------------------------------------------------------------ */

/* Append `steps` points along one axis, from (xa,ya) towards (xb,yb), starting
 * at out[first].  The last point is forced to the exact coordinate: rounding a
 * cumulative float can leave it a millimetre short, and a corner that is 1 mm
 * off is invisible in the log but ruins the tape-measure check. */
static uint16_t manhattan_leg(int16_t xa, int16_t ya, int16_t xb, int16_t yb,
                              uint16_t steps, path_point_t *out, uint16_t first)
{
  float fx = (float)(xb - xa);
  float fy = (float)(yb - ya);
  uint16_t i;

  for (i = 0U; i < steps; i++)
  {
    float t = (float)(i + 1U) / (float)steps;
    uint16_t k = (uint16_t)(first + i);

    out[k].x_mm = (int16_t)lroundf((float)xa + (fx * t));
    out[k].y_mm = (int16_t)lroundf((float)ya + (fy * t));
    out[k].flags = 0U;
    out[k].v_cap = 0U;
    out[k].index = k;
  }

  out[(uint16_t)(first + steps - 1U)].x_mm = xb;
  out[(uint16_t)(first + steps - 1U)].y_mm = yb;

  return steps;
}

int path_generate_manhattan(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                            path_point_t *out, uint16_t max_points)
{
  float dx = (float)(x1 - x0);
  float dy = (float)(y1 - y0);
  uint16_t n_y = 0U;
  uint16_t n_x = 0U;
  uint16_t total;

  if ((out == NULL) || (max_points == 0U))
  {
    return -1;
  }

  if ((path_abs(dx) < 0.5f) && (path_abs(dy) < 0.5f))
  {
    /* Already there. */
    return 0;
  }

  if (path_abs(dy) >= 0.5f)
  {
    n_y = (uint16_t)ceilf(path_abs(dy) / (float)PATH_STEP_MM);
  }
  if (path_abs(dx) >= 0.5f)
  {
    n_x = (uint16_t)ceilf(path_abs(dx) / (float)PATH_STEP_MM);
  }

  if (((uint32_t)n_y + (uint32_t)n_x) > (uint32_t)max_points)
  {
    return -2;
  }

  total = (uint16_t)(n_y + n_x);
  if (total == 0U)
  {
    return 0;
  }

  if (n_y != 0U)
  {
    (void)manhattan_leg(x0, y0, x0, y1, n_y, out, 0U);
  }
  if (n_x != 0U)
  {
    (void)manhattan_leg(x0, y1, x1, y1, n_x, out, n_y);
  }

  out[(uint16_t)(total - 1U)].flags = (uint8_t)PATH_FLAG_FINAL;

  return (int)total;
}

uint8_t path_vcap_encode(float v_mm_s)
{
  float c = v_mm_s / PATH_VCAP_UNIT_MM_S;

  if (!(c > 1.0f))
  {
    return 1U;            /* "stop here": the controller floors it to V_MIN */
  }
  if (c > 255.0f)
  {
    return 255U;
  }
  return (uint8_t)lroundf(c);
}

/* Runtime cruise speed, see path.h.  A float store is a single 32-bit write on
 * the M4, so the BT RX task may set it while the PID task and PathGen read it. */
static volatile float s_v_max_mm_s = PATH_V_MAX_MM_S;

float path_set_v_max(float v_mm_s)
{
  float v = v_mm_s;

  if (!(v >= PATH_V_SET_MIN_MM_S))   /* also catches NaN */
  {
    v = PATH_V_SET_MIN_MM_S;
  }
  if (v > PATH_V_SET_MAX_MM_S)
  {
    v = PATH_V_SET_MAX_MM_S;
  }
  s_v_max_mm_s = v;
  return v;
}

float path_get_v_max(void)
{
  return s_v_max_mm_s;
}

float path_vcap_decode(uint8_t v_cap)
{
  if (v_cap == 0U)
  {
    return path_get_v_max();
  }
  return (float)v_cap * PATH_VCAP_UNIT_MM_S;
}

static uint8_t path_is_pursuit(const path_point_t *wp)
{
  return (((wp->flags & (uint8_t)PATH_FLAG_PURSUIT) != 0U) &&
          ((wp->flags & (uint8_t)PATH_FLAG_FINAL) == 0U)) ? 1U : 0U;
}

uint8_t path_arrived(const pose_t *pose, const path_point_t *wp)
{
  float dx;
  float dy;
  float d;

  if ((pose == NULL) || (wp == NULL))
  {
    return 0U;
  }

  dx = (float)wp->x_mm - pose->x_mm;
  dy = (float)wp->y_mm - pose->y_mm;
  d = path_sqrt((dx * dx) + (dy * dy));

  if (path_is_pursuit(wp) != 0U)
  {
    float h = pose->heading_deg * PATH_RAD_PER_DEG;

    if (d <= PATH_LOOKAHEAD_MM)
    {
      return 1U;
    }
    /* Passed it: behind the axle and still close.  Without this a carrot the
     * car went by at more than one lookahead (a corner cut, a nudge from the
     * guard's stop) would make it turn round to collect a point it no longer
     * needs.  The 2x window keeps a genuinely-behind path (a U-turn, the start
     * facing the wrong way) from being swallowed whole. */
    if ((d <= (2.0f * PATH_LOOKAHEAD_MM)) &&
        (((dx * cosf(h)) + (dy * sinf(h))) < 0.0f))
    {
      return 1U;
    }
    return 0U;
  }

  float tolerance = (wp->flags & PATH_FLAG_ADJUST) ? PATH_ADJUST_TOL_MM : PATH_ARRIVE_MM;
  return (d <= tolerance) ? 1U : 0U;
}

uint8_t path_is_final(const path_point_t *wp)
{
  if (wp == NULL)
  {
    return 0U;
  }
  return ((wp->flags & (uint8_t)PATH_FLAG_FINAL) != 0U) ? 1U : 0U;
}

/* ---------------------------------------------------------------------------
 * The law, as (v mm/s, w deg/s).  Two steering modes, one set of speed limits.
 *
 * PLAIN waypoints (G paths, flood_nav legs, every FINAL point): heading P with
 * a cos(err) speed schedule and a pivot above PATH_TURN_ONLY_DEG - exactly the
 * law that drove the 11-28 runs.
 *
 * PURSUIT waypoints (the continuous planner): the arc through the carrot.  With
 * alpha the bearing error and d the distance, the circle tangent to the heading
 * that passes through the carrot has curvature kappa = 2 sin(alpha) / d, and
 * w = v * kappa follows it.  v is the cap, lowered until both the yaw clamp and
 * the lateral-acceleration limit hold, so a tight arc is driven slowly instead
 * of being clipped (clipping w would leave the arc and miss the corridor).
 *
 * Common limits, in order: the waypoint's v_cap (0 = PATH_V_MAX_MM_S), braking
 * into a FINAL point, the PATH_V_MIN_MM_S floor (below it the motors stall in
 * the dead band), and the per-wheel ceiling, which scales v and w together.
 * ------------------------------------------------------------------------ */
static float clampf(float v, float lo, float hi)
{
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void path_law(const pose_t *pose, const path_point_t *wp,
                     float *v_out, float *w_out)
{
  float dx;
  float dy;
  float d;
  float bearing_deg;
  float err_deg;
  float err_rad;
  float cap;
  float v_mm_s;
  float w_dps;

  dx = (float)wp->x_mm - pose->x_mm;
  dy = (float)wp->y_mm - pose->y_mm;
  d = path_sqrt((dx * dx) + (dy * dy));

  /* 第一步：算"我要往哪个方向走"。atan2(dy,dx) 返回 (-180°,180°] 的方位角，
   * 与 pose 的朝向同在一个坐标系里，才能直接相减。 */
  /* atan2(0,0) is defined as 0 by C, but "bearing to a point I am standing on"
   * is meaningless; the arrive test should have caught it.  Treat it as "keep
   * the current heading" instead of turning to an arbitrary direction. */
  if ((path_abs(dx) < 0.001f) && (path_abs(dy) < 0.001f))
  {
    bearing_deg = pose->heading_deg;
  }
  else
  {
    bearing_deg = atan2f(dy, dx) * PATH_DEG_PER_RAD;
  }

  /* 第二步：航向误差，必须 wrap 到 ±180°。否则从 179° 转向 -179° 会被算成
   * 358° 的误差，车会先原地转一整圈——这是角度控制最经典的坑。 */
  err_deg = wrap180(bearing_deg - pose->heading_deg);
  float direction = 1.0f;
  if ((wp->flags & PATH_FLAG_ADJUST) && path_abs(err_deg) > 90.0f)
  {
    err_deg = wrap180(err_deg + 180.0f);
    direction = -1.0f;
  }
  err_rad = err_deg * PATH_RAD_PER_DEG;

  /* Speed cap: the waypoint's own cap, then braking into a FINAL point so the
   * car stops on it rather than 100 mm past it at 240 mm/s. */
  cap = path_vcap_decode(wp->v_cap);
  if (cap > path_get_v_max())
  {
    cap = path_get_v_max();
  }
  if (path_is_final(wp) != 0U)
  {
    float room = d - ((wp->flags & PATH_FLAG_ADJUST) ? PATH_ADJUST_TOL_MM : PATH_ARRIVE_MM);
    float brake = path_sqrt(2.0f * PATH_DECEL_MM_S2 * ((room > 0.0f) ? room : 0.0f));

    if (brake < cap)
    {
      cap = brake;
    }
  }
  if (cap < PATH_V_MIN_MM_S)
  {
    cap = PATH_V_MIN_MM_S;
  }

  if (path_is_pursuit(wp) != 0U)
  {
    if (path_abs(err_deg) > PATH_PIVOT_DEG)
    {
      /* Carrot behind: pivot (start facing the wrong way, dead-end U-turn). */
      v_mm_s = 0.0f;
      w_dps = clampf(PATH_KP_HEADING * err_deg, -PATH_W_MAX_DPS, PATH_W_MAX_DPS);
    }
    else
    {
      float kappa = (2.0f * sinf(err_rad)) / ((d > 1.0f) ? d : 1.0f);   /* 1/mm */
      float ak = path_abs(kappa);

      v_mm_s = cap;
      if (ak > 1.0e-6f)
      {
        float v_yaw = (PATH_W_MAX_DPS * PATH_RAD_PER_DEG) / ak;
        float v_lat = path_sqrt(PATH_A_LAT_MM_S2 / ak);

        if (v_yaw < v_mm_s) { v_mm_s = v_yaw; }
        if (v_lat < v_mm_s) { v_mm_s = v_lat; }
      }
      if (v_mm_s < PATH_V_MIN_MM_S)
      {
        v_mm_s = PATH_V_MIN_MM_S;
      }
      w_dps = clampf(v_mm_s * kappa * PATH_DEG_PER_RAD, -PATH_W_MAX_DPS, PATH_W_MAX_DPS);
    }
  }
  else
  {
    /* 第三步：P 控制算角速度，限幅防止轮子差速过大打滑。 */
    w_dps = clampf(PATH_KP_HEADING * err_deg, -PATH_W_MAX_DPS, PATH_W_MAX_DPS);

    /* 第四步：速度调度。cos(err) 的意义是"把速度投影到目标方向上"：
     * 正对目标时 cos=1 全速，斜 60° 时只剩一半；超过 45° 干脆停下来原地转。
     * 下限 40 mm/s 是为了不让车在接近目标时慢到"爬"，摩擦会让它卡住。 */
    if (path_abs(err_deg) > PATH_TURN_ONLY_DEG)
    {
      /* Too far off to drive forward meaningfully: rotate on the spot. */
      v_mm_s = 0.0f;
    }
    else
    {
      v_mm_s = cap * cosf(err_rad);
      if (v_mm_s < PATH_V_MIN_MM_S)
      {
        v_mm_s = PATH_V_MIN_MM_S;
      }
    }
  }

  /* Per-wheel ceiling: scale v and w together, which keeps the curvature. */
  {
    float half_track = BOARD_TRACK_WIDTH_MM * 0.5f;
    float w_rad_s = w_dps * PATH_RAD_PER_DEG;
    float vl = path_abs(v_mm_s - (w_rad_s * half_track));
    float vr = path_abs(v_mm_s + (w_rad_s * half_track));
    float m = (vl > vr) ? vl : vr;

    if (m > PATH_WHEEL_MAX_MM_S)
    {
      float s = PATH_WHEEL_MAX_MM_S / m;

      v_mm_s *= s;
      w_dps *= s;
    }
  }

  *v_out = direction * v_mm_s;
  *w_out = w_dps;
}

/* 第五步：差速逆运动学。把"前进速度 v + 自转角速度 w"拆成两个轮子的
 * 线速度。w 用 rad/s，所以先换算。左转（w>0，逆时针）时左轮慢、右轮快，
 * 这个符号约定必须和 encoder.c/motor.c 的"左/右"定义一致。
 * 第六步：mm/s -> rpm。rpm = (mm/s) / 周长 * 60。 */
/* Differential drive inverse kinematics.
 *   v_left  = v - w * track/2
 *   v_right = v + w * track/2
 * with w in rad/s.  Positive w (counter-clockwise) slows the left wheel.
 * mm/s -> RPM here, in one place: the PID in motor.c speaks RPM. */
static void path_wheels(float v_mm_s, float w_dps, int16_t *rpm_left, int16_t *rpm_right)
{
  float w_rad_s = w_dps * PATH_RAD_PER_DEG;
  float half_track = BOARD_TRACK_WIDTH_MM * 0.5f;
  float v_left = v_mm_s - (w_rad_s * half_track);
  float v_right = v_mm_s + (w_rad_s * half_track);

  *rpm_left = (int16_t)lroundf((v_left / PATH_WHEEL_CIRC_MM) * 60.0f);
  *rpm_right = (int16_t)lroundf((v_right / PATH_WHEEL_CIRC_MM) * 60.0f);
}

void path_track_cmd(const pose_t *pose, const path_point_t *wp,
                    float *v_mm_s, float *w_dps)
{
  if ((pose == NULL) || (wp == NULL) || (v_mm_s == NULL) || (w_dps == NULL))
  {
    return;
  }
  path_law(pose, wp, v_mm_s, w_dps);
}

void path_track_step(const pose_t *pose, const path_point_t *wp,
                     int16_t *rpm_left, int16_t *rpm_right)
{
  float v_mm_s;
  float w_dps;

  if ((pose == NULL) || (wp == NULL) || (rpm_left == NULL) || (rpm_right == NULL))
  {
    return;
  }
  path_law(pose, wp, &v_mm_s, &w_dps);
  path_wheels(v_mm_s, w_dps, rpm_left, rpm_right);
}

void path_tracker_reset(path_tracker_t *t)
{
  if (t != NULL)
  {
    t->v_prev_mm_s = 0.0f;
  }
}

void path_track_step_rate(path_tracker_t *t, const pose_t *pose,
                          const path_point_t *wp,
                          int16_t *rpm_left, int16_t *rpm_right)
{
  float v_mm_s;
  float w_dps;
  float v_lim;

  if ((t == NULL) || (pose == NULL) || (wp == NULL) ||
      (rpm_left == NULL) || (rpm_right == NULL))
  {
    return;
  }
  path_law(pose, wp, &v_mm_s, &w_dps);

  /* Pivot entry while still rolling (2026-12-06): a re-plan that turns the
   * carrot BEHIND the car asks for v = 0 and full yaw in one step while the
   * wheels are still doing up to 240 mm/s.  Only for such a near-reversal
   * (|error| > PATH_PIVOT_STOP_DEG) is a stop commanded first; an ordinary
   * pivot (a 90 deg corner) starts at once, because stopping there costs time
   * on every corner and the motor anti-windup already handles the wheel that
   * has to reverse. */
  if ((v_mm_s == 0.0f) && (w_dps != 0.0f) &&
      ((pose->v_mm_s > PATH_PIVOT_ENTRY_MM_S) || (pose->v_mm_s < -PATH_PIVOT_ENTRY_MM_S)))
  {
    float dx = (float)wp->x_mm - pose->x_mm;
    float dy = (float)wp->y_mm - pose->y_mm;
    float err = wrap180((atan2f(dy, dx) * PATH_DEG_PER_RAD) - pose->heading_deg);

    if (path_abs(err) > PATH_PIVOT_STOP_DEG)
    {
      w_dps = 0.0f;
      t->pivot_holds++;
    }
  }

  /* Ramp up only; braking passes straight through. */
  float sign = v_mm_s < 0.0f ? -1.0f : 1.0f;
  v_lim = fmaxf(0.0f, sign * t->v_prev_mm_s) + (PATH_ACCEL_MM_S2 * PATH_DT_S);
  if (fabsf(v_mm_s) > v_lim)
  {
    float s = v_lim / fabsf(v_mm_s);

    /* A pursuit arc keeps its curvature; a plain-law turn keeps at least the
     * yaw it would have had standing still, so a ramp never delays a turn. */
    if ((wp->flags & (uint8_t)PATH_FLAG_PURSUIT) != 0U)
    {
      w_dps *= s;
    }
    v_mm_s = sign * v_lim;
  }
  t->v_prev_mm_s = v_mm_s;
  path_wheels(v_mm_s, w_dps, rpm_left, rpm_right);
}

/* ========================================================================== */
/* stats                                                                      */
/* ========================================================================== */
void path_note_generated(uint32_t count) { stats_add(&s_stats.generated, count); }
void path_note_reached(void)            { stats_add(&s_stats.reached, 1U); }
void path_note_finished(void)           { stats_add(&s_stats.finished, 1U); }
void path_note_put_timeout(void)        { stats_add(&s_stats.put_timeouts, 1U); }
void path_note_aborted(void)            { stats_add(&s_stats.aborted, 1U); }

void path_get_stats(path_stats_t *out)
{
  if (out == NULL)
  {
    return;
  }
  taskENTER_CRITICAL();
  memcpy(out, &s_stats, sizeof(*out));
  taskEXIT_CRITICAL();
}

/* ========================================================================== */
/* last planned leg (dashboard)                                               */
/* ========================================================================== */
static path_point_t s_plan[Q_PATH_CAPACITY];
static uint16_t     s_plan_n;

void path_note_plan(const path_point_t *pts, uint16_t n)
{
  if ((pts == NULL) || (n == 0U))
  {
    s_plan_n = 0U;
    return;
  }
  if (n > Q_PATH_CAPACITY)
  {
    n = Q_PATH_CAPACITY;
  }
  taskENTER_CRITICAL();
  memcpy(s_plan, pts, (size_t)n * sizeof(path_point_t));
  s_plan_n = n;
  taskEXIT_CRITICAL();
}

uint16_t path_last_plan(path_point_t *out, uint16_t capacity)
{
  uint16_t n;

  if ((out == NULL) || (capacity == 0U))
  {
    return 0U;
  }
  taskENTER_CRITICAL();
  n = s_plan_n;
  if (n > capacity)
  {
    n = capacity;
  }
  memcpy(out, s_plan, (size_t)n * sizeof(path_point_t));
  taskEXIT_CRITICAL();
  return n;
}
