/* -----------------------------------------------------------------------------
 * safety.c - supervision state machine.  See safety.h for the contract.
 *
 * The implementation is deliberately small: four timestamps, two timing
 * windows, two latches and one edge-counter array.  Anything bigger would need
 * its own tests and its own RAM, and would still have to answer the same
 * question: "may the watchdog be fed right now?".
 * -------------------------------------------------------------------------- */

#include "safety.h"

#include <stdio.h>
#include <string.h>

#define SAFETY_NEVER 0xFFFFFFFFUL

static safety_stats_t s_safety;
/* Previous health mask, for the live-fault rising-edge counters.  Only
 * safety_health() touches it, as documented. */
static uint32_t s_last_health;

/* Supervisor state, see safety_supervise() (defined further down). */
static uint8_t  s_sup_was_active;
static uint8_t  s_sup_tripped;
static uint32_t s_sup_base;
static uint32_t s_sup_trips;

static void safety_latch_bit(safety_fault_t fault)
{
  uint32_t bit = SAFETY_FAULT_BIT(fault);

  if ((s_safety.latched & bit) == 0U)
  {
    s_safety.latched |= bit;
    s_safety.events[fault]++;
  }
}

/* Age of a stamp, in ms.  REFACTOR A2 (2026-12-07): this used to be a plain
 * `(uint32_t)(now - last)`.  A caller samples `now`, gets preempted by a
 * higher-priority task that stamps a NEWER tick, then subtracts: the unsigned
 * difference wraps to ~4.29e9 and reads as "stale for 49 days" - a false
 * control-stale fault that cut the motors mid-run.  A stamp newer than `now`
 * is simply fresh (age 0).  SAFETY_NEVER (never stamped) stays maximally old. */
static uint32_t safety_age(uint32_t now_ms, uint32_t last_ms)
{
  int32_t d;

  if (last_ms == SAFETY_NEVER)
  {
    return SAFETY_NEVER;
  }
  d = (int32_t)(now_ms - last_ms);
  return (d < 0) ? 0U : (uint32_t)d;
}

void safety_init(void)
{
  (void)memset(&s_safety, 0, sizeof(s_safety));
  s_safety.last_control_ms = SAFETY_NEVER;
  s_safety.last_pose_ms = SAFETY_NEVER;
  s_safety.last_lidar_ms = SAFETY_NEVER;
  s_safety.last_imu_ms = SAFETY_NEVER;
  s_safety.battery_mv_min = 0xFFFFU;
  s_safety.require_imu = 1U;
  s_last_health = 0U;
  s_sup_was_active = 0U;
  s_sup_tripped = 0U;
  s_sup_base = 0U;
  s_sup_trips = 0U;
}

void safety_arm(uint8_t on)
{
  s_safety.armed = (on != 0U) ? 1U : 0U;
}

uint8_t safety_armed(void)
{
  return s_safety.armed;
}

void safety_tick_control(uint32_t now_ms)
{
  s_safety.last_control_ms = now_ms;
}

void safety_tick_pose(uint32_t now_ms)
{
  s_safety.last_pose_ms = now_ms;
}

void safety_tick_lidar(uint32_t now_ms, uint8_t ok)
{
  if (ok != 0U)
  {
    s_safety.last_lidar_ms = now_ms;
  }
}

void safety_tick_imu(uint32_t now_ms, uint8_t ok)
{
  if (ok != 0U)
  {
    s_safety.last_imu_ms = now_ms;
  }
}

void safety_update_motion(int16_t rpm_l, int16_t rpm_r,
                          int16_t duty_l_pct, int16_t duty_r_pct,
                          uint32_t now_ms)
{
  int32_t rpm_l_abs = (rpm_l < 0) ? -(int32_t)rpm_l : (int32_t)rpm_l;
  int32_t rpm_r_abs = (rpm_r < 0) ? -(int32_t)rpm_r : (int32_t)rpm_r;
  int32_t duty_l_abs = (duty_l_pct < 0) ? -(int32_t)duty_l_pct : (int32_t)duty_l_pct;
  int32_t duty_r_abs = (duty_r_pct < 0) ? -(int32_t)duty_r_pct : (int32_t)duty_r_pct;
  uint8_t stalled_l;
  uint8_t stalled_r;

  /* Per wheel: a side with no duty is neither driving nor stalling.  Checking
   * the pair's MAXIMUM rpm would miss the common single-wheel jam (a wheel
   * against a chair leg with the other one spinning). */
  stalled_l = ((duty_l_abs >= (int32_t)SAFETY_STALL_DUTY_PCT) &&
               (rpm_l_abs < (int32_t)SAFETY_STALL_RPM)) ? 1U : 0U;
  stalled_r = ((duty_r_abs >= (int32_t)SAFETY_STALL_DUTY_PCT) &&
               (rpm_r_abs < (int32_t)SAFETY_STALL_RPM)) ? 1U : 0U;

  if ((stalled_l != 0U) || (stalled_r != 0U))
  {
    if (s_safety.stall_active == 0U)
    {
      s_safety.stall_active = 1U;
      s_safety.stall_since_ms = now_ms;
      s_safety.stall_ms = 0U;
    }
    else
    {
      s_safety.stall_ms = safety_age(now_ms, s_safety.stall_since_ms);
      if (s_safety.stall_ms >= SAFETY_STALL_MS)
      {
        safety_latch_bit(SAFETY_FAULT_STALL);
      }
    }
  }
  else
  {
    s_safety.stall_active = 0U;
    s_safety.stall_ms = 0U;
  }
}

void safety_update_battery(uint16_t mv, uint32_t now_ms)
{
  if (mv == 0U)
  {
    return;   /* no reading is not a low battery */
  }
  if (mv < s_safety.battery_mv_min)
  {
    s_safety.battery_mv_min = mv;
  }
  if (mv < (uint16_t)SAFETY_BATTERY_MIN_MV)
  {
    if (s_safety.battery_low_active == 0U)
    {
      s_safety.battery_low_active = 1U;
      s_safety.battery_low_ms = now_ms;
    }
    else if (safety_age(now_ms, s_safety.battery_low_ms) >= SAFETY_BATTERY_LOW_MS)
    {
      safety_latch_bit(SAFETY_FAULT_BATTERY);
    }
  }
  else
  {
    s_safety.battery_low_active = 0U;
    s_safety.battery_low_ms = 0U;
  }
}

void safety_latch(safety_fault_t fault, uint32_t now_ms)
{
  (void)now_ms;
  if ((uint32_t)fault < (uint32_t)SAFETY_FAULT_COUNT)
  {
    safety_latch_bit(fault);
  }
}

void safety_clear_latches(void)
{
  s_safety.latched = 0U;
  s_last_health = 0U;
  /* An operator reset restarts the event timers too.  If the condition is still
   * present (the wheel really is jammed), it latches again after a full window -
   * the car does not get permission from a single press while still stuck. */
  s_safety.stall_active = 0U;
  s_safety.stall_ms = 0U;
  s_safety.battery_low_active = 0U;
  s_safety.battery_low_ms = 0U;
}

void safety_require_imu(uint8_t on)
{
  s_safety.require_imu = (on != 0U) ? 1U : 0U;
}

/* The live (stamp-based) part of the health mask.  One implementation for
 * safety_health() and safety_peek(), which used to carry two copies. */
static uint32_t safety_live_mask(uint32_t now_ms)
{
  uint32_t h = 0U;

  if (s_safety.armed != 0U)
  {
    if (safety_age(now_ms, s_safety.last_control_ms) > SAFETY_CONTROL_STALE_MS)
    {
      h |= SAFETY_FAULT_BIT(SAFETY_FAULT_CONTROL);
    }
    if (safety_age(now_ms, s_safety.last_pose_ms) > SAFETY_POSE_STALE_MS)
    {
      h |= SAFETY_FAULT_BIT(SAFETY_FAULT_POSE);
    }
    if (safety_age(now_ms, s_safety.last_lidar_ms) > SAFETY_LIDAR_STALE_MS)
    {
      h |= SAFETY_FAULT_BIT(SAFETY_FAULT_LIDAR);
    }
    if ((s_safety.require_imu != 0U) &&
        (safety_age(now_ms, s_safety.last_imu_ms) > SAFETY_IMU_STALE_MS))
    {
      h |= SAFETY_FAULT_BIT(SAFETY_FAULT_IMU);
    }
  }
  return h;
}

uint32_t safety_health(uint32_t now_ms)
{
  uint32_t h = s_safety.latched | safety_live_mask(now_ms);
  uint32_t fresh;

  /* Count rising edges of LIVE faults only; latched ones were counted when they
   * latched, and counting them twice would make the log lie. */
  fresh = h & ~s_safety.latched & ~s_last_health;
  {
    uint32_t f;

    for (f = 0U; f < (uint32_t)SAFETY_FAULT_COUNT; f++)
    {
      if ((fresh & SAFETY_FAULT_BIT(f)) != 0U)
      {
        s_safety.events[f]++;
      }
    }
  }
  s_last_health = h;
  s_safety.health = h;
  return h;
}

uint8_t safety_watchdog_ok(uint32_t now_ms)
{
  if (s_safety.armed == 0U)
  {
    return 0U;
  }
  return (safety_health(now_ms) == 0U) ? 1U : 0U;
}

/* Same mask as safety_health(), without touching the edge counters: for the
 * supervisor, which runs at 20 Hz while safety_health() is the 1 Hz logger's. */
uint32_t safety_peek(uint32_t now_ms)
{
  return s_safety.latched | safety_live_mask(now_ms);
}

/* ---- supervisor (2026-12-06): state is declared at the top of the file --- */
uint32_t safety_supervise(uint8_t run_active, uint32_t now_ms)
{
  uint32_t mask;
  uint32_t fresh;

  if ((run_active != 0U) && (s_sup_was_active == 0U))
  {
    /* Starting a run is the operator's explicit reset of the event latches
     * (a stall from the previous run must not end this one), and whatever is
     * ALREADY wrong now is the baseline: the run was started knowingly, and a
     * fault that was present before the start cannot be what this run did. */
    safety_clear_latches();
    s_sup_base = safety_peek(now_ms) & SAFETY_ACT_MASK;
    s_sup_tripped = 0U;
  }
  s_sup_was_active = (run_active != 0U) ? 1U : 0U;
  if (run_active == 0U)
  {
    return 0U;
  }
  mask = safety_peek(now_ms) & SAFETY_ACT_MASK;
  fresh = mask & ~s_sup_base;
  if ((fresh != 0U) && (s_sup_tripped == 0U))
  {
    s_sup_tripped = 1U;   /* one stop per run, not one per call */
    s_sup_trips++;
    return fresh;
  }
  return 0U;
}

uint32_t safety_supervise_base(void)
{
  return s_sup_base;
}

uint32_t safety_supervise_trips(void)
{
  return s_sup_trips;
}

void safety_get_stats(safety_stats_t *out)
{
  if (out != NULL)
  {
    *out = s_safety;
  }
}

const char *safety_fault_name(safety_fault_t fault)
{
  switch (fault)
  {
    case SAFETY_FAULT_CONTROL: return "control-stale";
    case SAFETY_FAULT_POSE:    return "pose-stale";
    case SAFETY_FAULT_LIDAR:   return "lidar-stale";
    case SAFETY_FAULT_IMU:     return "imu-stale";
    case SAFETY_FAULT_STALL:   return "stall";
    case SAFETY_FAULT_BATTERY: return "battery-low";
    case SAFETY_FAULT_ESTOP:   return "estop";
    default:                   return "?";
  }
}

const char *safety_fault_text(uint32_t mask)
{
  static char buf[128];
  size_t n = 0U;
  uint32_t f;

  buf[0] = '\0';
  for (f = 0U; f < (uint32_t)SAFETY_FAULT_COUNT; f++)
  {
    if ((mask & SAFETY_FAULT_BIT(f)) != 0U)
    {
      int wrote = snprintf(&buf[n], sizeof(buf) - n, "%s%s",
                           (n == 0U) ? "" : ",", safety_fault_name((safety_fault_t)f));

      if (wrote > 0)
      {
        n += (size_t)wrote;
        if (n >= sizeof(buf))
        {
          break;
        }
      }
    }
  }
  if (n == 0U)
  {
    (void)snprintf(buf, sizeof(buf), "none");
  }
  return buf;
}
