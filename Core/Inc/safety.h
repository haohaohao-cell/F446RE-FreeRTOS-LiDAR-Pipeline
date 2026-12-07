/* -----------------------------------------------------------------------------
 * safety.h - fault detection and the health gate for a watchdog.
 *
 * WHY THIS FILE EXISTS
 * --------------------
 * Brief section 5f asks for fault detection, safe stop, an emergency stop and a
 * controlled shutdown across sensing, motion, navigation and communication.
 * The firmware already STOPS for several of those (the collision gate, 'S',
 * leg timeout, stream watchdog), but nothing watches the watchdog: if a task
 * stops running, the car is simply not controlled any more and nobody notices.
 * This module is the missing supervision layer.  Like maze.c and ui_config.c it
 * is pure C11 with no HAL and no RTOS, so every rule is exercised on the host.
 *
 * TWO KINDS OF FAULT
 * ------------------
 *   LIVE faults are a statement about now: "the 10 ms task has not ticked for
 *   100 ms", "the LiDAR has produced no block for 1 s".  They clear when the
 *   evidence comes back, because the next good sample really is evidence.
 *   LATCHED faults are events: a stall, a low battery, an emergency stop.  They
 *   stay latched until the operator explicitly clears them, because a car that
 *   resumes by itself after a brown-out or a jam is not safe.
 *
 * WHO CALLS WHAT
 * --------------
 *   the four task loops call safety_tick_*() from their own context (a store,
 *   no locking needed for a 32-bit timestamp);
 *   the PID task calls safety_update_motion() once per 10 ms;
 *   ONE task (the 1 Hz logger / watchdog feeder) calls safety_health() and
 *   safety_get_stats(), and that is the only caller of the edge counters.
 *
 * IWDG IS NOT IN THIS FILE ON PURPOSE: starting and refreshing the independent
 * watchdog is a HAL call and belongs in app.c.  The rule this file provides is
 * "feed it only while safety_watchdog_ok() returns 1".  It is compiled OFF
 * (SAFETY_IWDG_ENABLE 0) until the fault-injection session, because an IWDG
 * that resets the board during bring-up is worse than no IWDG.
 * -------------------------------------------------------------------------- */

#ifndef SAFETY_H
#define SAFETY_H

#include <stdint.h>

/* ---- timeouts (reasoned, not yet measured on the board) ------------------ */
#define SAFETY_CONTROL_STALE_MS   100U   /* 10 missed 10 ms cycles            */
#define SAFETY_POSE_STALE_MS      100U   /* same task rate                    */
#define SAFETY_LIDAR_STALE_MS     1000U  /* blocks arrive at ~24/s            */
#define SAFETY_IMU_STALE_MS       500U   /* samples at ~100/s                 */

/* ---- stall detection ----------------------------------------------------- */
/* The dead zone is 20-30 % on the bench and 40 % did not move a weak battery
 * pack, so 40 % is the lowest duty at which "PWM is on, the wheel is not
 * turning" is a fault rather than the dead zone.  rpm < 5 is ~1 % of the
 * 400 rpm working range. */
#define SAFETY_STALL_DUTY_PCT     40
#define SAFETY_STALL_RPM          5
#define SAFETY_STALL_MS           500U

/* ---- battery ------------------------------------------------------------- */
/* ASSUMPTION: a 2S pack, 3.2 V/cell cut-off.  The divider does not exist on
 * the current chassis, so safety_update_battery() is not called yet; the
 * threshold is the one to re-check when it is wired. */
#define SAFETY_BATTERY_MIN_MV     6400U
#define SAFETY_BATTERY_LOW_MS     1000U

typedef enum
{
  SAFETY_FAULT_CONTROL = 0,  /* the 10 ms PID+Motor task stopped              */
  SAFETY_FAULT_POSE,         /* the odometry task stopped                     */
  SAFETY_FAULT_LIDAR,        /* no LiDAR block: perception is blind           */
  SAFETY_FAULT_IMU,          /* no IMU sample                                 */
  SAFETY_FAULT_STALL,        /* duty applied, wheels not turning (latched)    */
  SAFETY_FAULT_BATTERY,      /* pack below the cut-off for 1 s (latched)      */
  SAFETY_FAULT_ESTOP,        /* emergency stop asserted (latched)             */
  SAFETY_FAULT_COUNT
} safety_fault_t;

#define SAFETY_FAULT_BIT(f)  (1UL << (uint32_t)(f))

typedef struct
{
  uint32_t health;          /* live + latched fault mask, 0 = healthy        */
  uint32_t latched;         /* event faults only                             */
  uint32_t last_control_ms;
  uint32_t last_pose_ms;
  uint32_t last_lidar_ms;
  uint32_t last_imu_ms;
  uint32_t stall_ms;        /* how long the stall condition has held         */
  uint32_t stall_since_ms;
  uint32_t battery_low_ms;
  uint32_t events[SAFETY_FAULT_COUNT];  /* rising-edge counts                */
  uint16_t battery_mv_min;
  uint8_t  armed;
  uint8_t  stall_active;
  uint8_t  battery_low_active;
  uint8_t  require_imu;     /* 1 = a missing IMU is a fault (default 1)      */
} safety_stats_t;

void safety_init(void);

/* Start/stop supervision.  Before arming, health() reports 0 (not watching is
 * not the same as healthy, but it also must not trip a watchdog at boot). */
void safety_arm(uint8_t on);
uint8_t safety_armed(void);

/* Per-task liveness notes.  `ok` lets a caller report a failed sample without
 * pretending the task is alive; ok=0 does not refresh the timestamp. */
void safety_tick_control(uint32_t now_ms);
void safety_tick_pose(uint32_t now_ms);
void safety_tick_lidar(uint32_t now_ms, uint8_t ok);
void safety_tick_imu(uint32_t now_ms, uint8_t ok);

/* One 10 ms motion sample: wheel rpm and applied duty in PERCENT (the caller
 * converts CCR counts; this module has no board constants).  A duty at or above
 * SAFETY_STALL_DUTY_PCT with both wheels below SAFETY_STALL_RPM for
 * SAFETY_STALL_MS latches a stall.  Call once per PID cycle even when idle:
 * a zero duty is what clears the stall timer. */
void safety_update_motion(int16_t rpm_l, int16_t rpm_r,
                          int16_t duty_l_pct, int16_t duty_r_pct,
                          uint32_t now_ms);

/* Battery voltage in millivolts.  0 means "no reading", ignored. */
void safety_update_battery(uint16_t mv, uint32_t now_ms);

/* Latch an event fault (emergency stop, external interlock). */
void safety_latch(safety_fault_t fault, uint32_t now_ms);

/* Explicit operator reset of every LATCHED fault.  Live faults are not
 * clearable - they clear when the evidence returns.  Does not touch timestamps,
 * so a task that is still dead stays dead. */
void safety_clear_latches(void);

/* Current fault mask.  Call from ONE task (the 1 Hz logger / watchdog feeder). */
uint32_t safety_health(uint32_t now_ms);

/* 1 when the IWDG may be fed: armed, no latched fault, no live fault. */
uint8_t safety_watchdog_ok(uint32_t now_ms);

/* Current fault mask WITHOUT updating the edge counters (any task). */
uint32_t safety_peek(uint32_t now_ms);

/* ---- supervisor: turns detection into a safe stop (2026-12-06) -----------
 * Call at a fixed rate (the firmware: 20 Hz, BT TX task) with run_active = 1
 * while the car is executing a run.  Returns the mask of faults the caller
 * must act on NOW (stop the run, motors off), at most once per run, else 0.
 *
 * Only faults that appear DURING the run count.  At the start of a run the
 * event latches are cleared (starting a run is the operator's reset) and the
 * faults already present become the baseline.  Reason: the 12-06 boards logged
 * lidar-stale / imu-stale continuously because of a clock mix-up (fixed the
 * same day, not yet re-verified on the board); acting on a fault that was
 * already there when the operator pressed Start would stop every run, while a
 * fault that APPEARS mid-run is exactly what this layer exists for.
 *
 * IMU loss is NOT acted on: the pose falls back to the wheels by design
 * (pose.c), which is a documented degraded mode, not a reason to stop. */
#define SAFETY_ACT_MASK  (SAFETY_FAULT_BIT(SAFETY_FAULT_CONTROL) | \
                          SAFETY_FAULT_BIT(SAFETY_FAULT_POSE)    | \
                          SAFETY_FAULT_BIT(SAFETY_FAULT_LIDAR)   | \
                          SAFETY_FAULT_BIT(SAFETY_FAULT_STALL)   | \
                          SAFETY_FAULT_BIT(SAFETY_FAULT_BATTERY) | \
                          SAFETY_FAULT_BIT(SAFETY_FAULT_ESTOP))
uint32_t safety_supervise(uint8_t run_active, uint32_t now_ms);
uint32_t safety_supervise_base(void);    /* faults ignored for this run   */
uint32_t safety_supervise_trips(void);   /* safe stops performed so far   */

/* Make the IMU optional (bring-up, or a documented degraded mode). */
void safety_require_imu(uint8_t on);

void safety_get_stats(safety_stats_t *out);
const char *safety_fault_name(safety_fault_t fault);
const char *safety_fault_text(uint32_t mask);

#endif /* SAFETY_H */
