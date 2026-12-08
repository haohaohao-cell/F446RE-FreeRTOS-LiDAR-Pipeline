/* -----------------------------------------------------------------------------
 * angle_wrap.h - bounded angle wrapping (2026-12-08).
 *
 * WHY: the firmware wrapped angles with
 *     while (a > 180.0f) a -= 360.0f;
 * which never ends once |a| >= 2^33 (a - 360 == a in float) or a is inf.  On
 * 12-08 a maze run froze and the IWDG reset the board; the most likely path is
 * a diverged ICP rotation reaching such a loop in the LiDAR task.  Some of the
 * same loops sit inside the pose critical section, where a spin would freeze the
 * whole scheduler.  These helpers do the same job in constant time.
 *
 * Values already in range are returned UNCHANGED (bit for bit), so behaviour
 * and host-test results for normal inputs are identical to the old loops.
 * A non-finite input returns 0 - a wrong-but-finite heading the rest of the
 * system can survive, instead of a hang or a NaN that poisons every later sum.
 * -------------------------------------------------------------------------- */
#ifndef ANGLE_WRAP_H
#define ANGLE_WRAP_H

#include <math.h>

/* Into (-180, 180].  Replaces: while (a > 180) a -= 360; while (a <= -180) a += 360; */
static inline float angle_wrap180_oc(float a)
{
  if (!isfinite(a))
  {
    return 0.0f;
  }
  if ((a > 180.0f) || (a <= -180.0f))
  {
    a = remainderf(a, 360.0f);     /* [-180, 180] */
    if (a <= -180.0f)
    {
      a += 360.0f;
    }
  }
  return a;
}

/* Into [-180, 180].  Replaces: while (a > 180) a -= 360; while (a < -180) a += 360; */
static inline float angle_wrap180_cc(float a)
{
  if (!isfinite(a))
  {
    return 0.0f;
  }
  if ((a > 180.0f) || (a < -180.0f))
  {
    a = remainderf(a, 360.0f);     /* [-180, 180] */
  }
  return a;
}

#endif /* ANGLE_WRAP_H */
