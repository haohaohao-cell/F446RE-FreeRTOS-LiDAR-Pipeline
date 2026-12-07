/* Host-side unit test for safety.c - the supervision layer.
 *
 * WHAT IS CHECKED
 *   - before arming, the health gate reports nothing and the watchdog is never
 *     fed (booting is not running);
 *   - each of the four liveness windows: control, pose, LiDAR, IMU, including
 *     that a failed sample does not refresh its timestamp;
 *   - live faults clear when the evidence returns; latched faults (stall,
 *     battery, e-stop) survive until an explicit clear;
 *   - stall detection: per-wheel (a single jammed wheel is caught even with the
 *     other spinning), the 40 % duty floor, the 500 ms window, and that a zero
 *     duty resets the timer;
 *   - battery: two consecutive low readings 1 s apart latch, a healthy reading
 *     does not, and the minimum voltage is tracked;
 *   - rising-edge event counters do not count the same live fault every call;
 *   - watchdog_ok only when armed and healthy;
 *   - the fault names/text.
 *
 * WHAT IS NOT CHECKED: the IWDG itself (a HAL call, not in this module) and the
 * real thresholds - they are calibrated in the fault-injection session. */
#include <stdio.h>
#include <string.h>

#include "safety.h"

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

static void tick_all(uint32_t now)
{
  safety_tick_control(now);
  safety_tick_pose(now);
  safety_tick_lidar(now, 1U);
  safety_tick_imu(now, 1U);
}

#define BIT(f) SAFETY_FAULT_BIT(f)

/* -------------------------------------------------------------------------- */
static void test_boot_and_liveness(void)
{
  uint32_t h;

  safety_init();
  check(safety_armed() == 0U, "boot: not armed");
  check(safety_watchdog_ok(0U) == 0U, "boot: the watchdog is not fed");

  safety_arm(1U);
  h = safety_health(1000U);
  check((h & BIT(SAFETY_FAULT_CONTROL)) != 0U, "armed without ticks: control stale");
  check((h & BIT(SAFETY_FAULT_POSE)) != 0U, "armed without ticks: pose stale");
  check((h & BIT(SAFETY_FAULT_LIDAR)) != 0U, "armed without ticks: lidar stale");
  check((h & BIT(SAFETY_FAULT_IMU)) != 0U, "armed without ticks: imu stale");

  tick_all(2000U);
  check(safety_health(2010U) == 0U, "all four ticks -> healthy");
  check(safety_watchdog_ok(2010U) == 1U, "armed + healthy -> may feed");

  h = safety_health(2200U);
  check((h & BIT(SAFETY_FAULT_CONTROL)) != 0U, "200 ms without control tick: stale");
  check((h & BIT(SAFETY_FAULT_POSE)) != 0U, "200 ms without pose tick: stale");
  check((h & BIT(SAFETY_FAULT_LIDAR)) == 0U, "200 ms is fine for the LiDAR");
  check((h & BIT(SAFETY_FAULT_IMU)) == 0U, "200 ms is fine for the IMU");

  safety_tick_control(2200U);
  h = safety_health(2210U);
  check((h & BIT(SAFETY_FAULT_CONTROL)) == 0U, "a fresh control tick clears the live fault");
  check((h & BIT(SAFETY_FAULT_POSE)) != 0U, "the pose fault is independent");

  safety_tick_pose(2210U);
  check(safety_health(2220U) == 0U, "both tasks back -> healthy again");

  /* A failed sample must not refresh the timestamp. */
  safety_tick_lidar(2220U, 0U);
  h = safety_health(3300U);
  check((h & BIT(SAFETY_FAULT_LIDAR)) != 0U, "a failed LiDAR block does not refresh");

  /* IMU can be declared optional (bring-up / documented degraded mode). */
  safety_require_imu(0U);
  h = safety_health(3300U);
  check((h & BIT(SAFETY_FAULT_IMU)) == 0U, "require_imu(0) removes the IMU gate");
  safety_require_imu(1U);
  h = safety_health(3300U);
  check((h & BIT(SAFETY_FAULT_IMU)) != 0U, "require_imu(1) restores it");
}

/* -------------------------------------------------------------------------- */
static void test_events(void)
{
  safety_stats_t st;

  safety_init();
  safety_arm(1U);
  tick_all(1000U);
  (void)safety_health(1010U);
  (void)safety_health(1200U);   /* control + pose go stale */
  (void)safety_health(1210U);
  (void)safety_health(1220U);
  safety_get_stats(&st);
  check(st.events[SAFETY_FAULT_CONTROL] == 1U, "control-stale counted once, not every call");
  check(st.events[SAFETY_FAULT_POSE] == 1U, "pose-stale counted once");

  safety_tick_control(1220U);
  (void)safety_health(1230U);
  (void)safety_health(1400U);   /* control stale again -> second edge */
  safety_get_stats(&st);
  check(st.events[SAFETY_FAULT_CONTROL] == 2U, "a second stale episode is a second event");
}

/* -------------------------------------------------------------------------- */
static void test_stall(void)
{
  safety_stats_t st;
  uint32_t t;

  safety_init();
  safety_arm(1U);
  tick_all(5000U);

  /* Duty below the floor: not a stall, however long it lasts. */
  for (t = 5000U; t <= 5600U; t += 10U)
  {
    safety_update_motion(0, 0, 20, 20, t);
  }
  safety_get_stats(&st);
  check((st.latched & BIT(SAFETY_FAULT_STALL)) == 0U, "20 % duty is the dead zone, not a stall");

  /* 40 % duty, no movement: latches after 500 ms. */
  for (t = 6000U; t <= 6400U; t += 10U)
  {
    safety_update_motion(0, 0, 50, 50, t);
  }
  safety_get_stats(&st);
  check((st.latched & BIT(SAFETY_FAULT_STALL)) == 0U, "400 ms of stall is not enough");
  for (t = 6410U; t <= 6600U; t += 10U)
  {
    safety_update_motion(0, 0, 50, 50, t);
  }
  safety_get_stats(&st);
  check((st.latched & BIT(SAFETY_FAULT_STALL)) != 0U, "500 ms of 50 % duty at 0 rpm latches");
  check(st.events[SAFETY_FAULT_STALL] == 1U, "the stall event is counted once");
  check(safety_watchdog_ok(6600U) == 0U, "a latched stall blocks the watchdog feed");

  /* Motion resumes: the LATCH stays. */
  safety_update_motion(200, 200, 50, 50, 6610U);
  safety_get_stats(&st);
  check((st.latched & BIT(SAFETY_FAULT_STALL)) != 0U, "a latch survives the car moving again");

  /* One wheel jammed, the other spinning: still a stall. */
  safety_clear_latches();
  tick_all(7000U);
  for (t = 7000U; t <= 7600U; t += 10U)
  {
    safety_update_motion(0, 200, 50, 50, t);
  }
  safety_get_stats(&st);
  check((st.latched & BIT(SAFETY_FAULT_STALL)) != 0U, "a single jammed wheel is a stall");

  /* A zero duty resets the timer. */
  safety_clear_latches();
  tick_all(8000U);
  for (t = 8000U; t <= 8300U; t += 10U)
  {
    safety_update_motion(0, 0, 50, 50, t);
  }
  safety_update_motion(0, 0, 0, 0, 8310U);   /* let go */
  for (t = 8320U; t <= 8780U; t += 10U)      /* 460 ms, less than the window */
  {
    safety_update_motion(0, 0, 50, 50, t);
  }
  safety_get_stats(&st);
  check((st.latched & BIT(SAFETY_FAULT_STALL)) == 0U,
        "releasing the duty restarts the 500 ms window");
}

/* -------------------------------------------------------------------------- */
static void test_battery_and_estop(void)
{
  safety_stats_t st;

  safety_init();
  safety_arm(1U);
  tick_all(1000U);

  safety_update_battery(6300U, 1000U);
  safety_update_battery(6300U, 1500U);
  safety_get_stats(&st);
  check((st.latched & BIT(SAFETY_FAULT_BATTERY)) == 0U, "0.5 s low is not enough");
  safety_update_battery(6300U, 1999U);
  safety_update_battery(6300U, 2000U);
  safety_get_stats(&st);
  check((st.latched & BIT(SAFETY_FAULT_BATTERY)) != 0U, "1 s below the cut-off latches");
  check(st.battery_mv_min == 6300U, "the minimum voltage is tracked");

  safety_clear_latches();
  safety_update_battery(7000U, 2100U);
  safety_update_battery(7000U, 3100U);
  safety_get_stats(&st);
  check((st.latched & BIT(SAFETY_FAULT_BATTERY)) == 0U, "a healthy pack does not latch");
  check(st.battery_low_active == 0U, "a healthy pack resets the low flag");

  safety_update_battery(0U, 3200U);
  check(st.battery_mv_min == 6300U, "a missing reading is ignored");

  safety_latch(SAFETY_FAULT_ESTOP, 4000U);
  safety_get_stats(&st);
  check((st.latched & BIT(SAFETY_FAULT_ESTOP)) != 0U, "an e-stop latches");
  check(st.events[SAFETY_FAULT_ESTOP] == 1U, "the e-stop event is counted");
  check(safety_watchdog_ok(4000U) == 0U, "a latched e-stop blocks the feed");

  safety_clear_latches();
  tick_all(4010U);
  check(safety_health(4020U) == 0U, "clear + fresh ticks -> healthy");
  check(safety_watchdog_ok(4020U) == 1U, "clear + fresh ticks -> may feed");
}

/* -------------------------------------------------------------------------- */
static void test_text(void)
{
  check(strcmp(safety_fault_name(SAFETY_FAULT_STALL), "stall") == 0, "stall name");
  check(strcmp(safety_fault_name(SAFETY_FAULT_ESTOP), "estop") == 0, "estop name");
  check(strcmp(safety_fault_text(0U), "none") == 0, "no fault -> none");
  check(strcmp(safety_fault_text(BIT(SAFETY_FAULT_CONTROL) | BIT(SAFETY_FAULT_STALL)),
               "control-stale,stall") == 0, "two faults are listed");
}

/* -------------------------------------------------------------------------- */
/* supervisor: only faults that appear during a run are acted on              */
/* -------------------------------------------------------------------------- */
static void test_supervisor(void)
{
  uint32_t t = 10000U;
  uint32_t r;
  int k;

  safety_init();
  safety_arm(1U);
  tick_all(t);

  /* Idle: never acts, whatever is wrong. */
  check(safety_supervise(0U, t + 5000U) == 0U, "sup: idle never acts");

  /* Healthy run: nothing to do. */
  tick_all(t);
  check(safety_supervise(1U, t) == 0U, "sup: healthy run start");
  for (k = 1; k <= 20; k++)
  {
    tick_all(t + (uint32_t)k * 50U);
    check(safety_supervise(1U, t + (uint32_t)k * 50U) == 0U, "sup: healthy run continues");
  }
  t += 1000U;

  /* LiDAR stops mid-run -> one trip with exactly that fault, then silence. */
  safety_tick_control(t); safety_tick_pose(t); safety_tick_imu(t, 1U);
  for (k = 1; k <= 30; k++)
  {
    uint32_t now = t + (uint32_t)k * 50U;

    safety_tick_control(now); safety_tick_pose(now); safety_tick_imu(now, 1U);
    r = safety_supervise(1U, now);
    if (r != 0U)
    {
      break;
    }
  }
  check(r == BIT(SAFETY_FAULT_LIDAR), "sup: LiDAR lost mid-run -> trip on lidar-stale");
  check(k * 50 > (int)SAFETY_LIDAR_STALE_MS - 50 && k * 50 <= (int)SAFETY_LIDAR_STALE_MS + 100,
        "sup: trips right after the LiDAR window");
  check(safety_supervise(1U, t + 2000U) == 0U, "sup: one trip per run, not one per call");
  check(safety_supervise_trips() == 1U, "sup: trip counted");

  /* Run ends; a new run starts with the LiDAR STILL dead: baseline, no trip
   * (the 12-06 clock artefact case), but a NEW fault still trips. */
  t += 3000U;
  check(safety_supervise(0U, t) == 0U, "sup: run ended");
  safety_tick_control(t); safety_tick_pose(t); safety_tick_imu(t, 1U);
  check(safety_supervise(1U, t) == 0U, "sup: fault present at start is the baseline");
  check(safety_supervise_base() == BIT(SAFETY_FAULT_LIDAR), "sup: baseline = lidar-stale");
  for (k = 1; k <= 10; k++)
  {
    uint32_t now = t + (uint32_t)k * 50U;

    safety_tick_control(now); safety_tick_pose(now); safety_tick_imu(now, 1U);
    check(safety_supervise(1U, now) == 0U, "sup: baseline fault alone never trips");
  }
  /* The wheel jams: stall latches after 500 ms -> trip on stall only. */
  r = 0U;
  for (k = 1; k <= 20 && r == 0U; k++)
  {
    uint32_t now = t + 500U + (uint32_t)k * 50U;

    safety_tick_control(now); safety_tick_pose(now); safety_tick_imu(now, 1U);
    safety_update_motion(0, 60, 60, 60, now);
    r = safety_supervise(1U, now);
  }
  check(r == BIT(SAFETY_FAULT_STALL), "sup: a stall during the run trips (baseline not reported)");

  /* Next run: the stall latch is cleared by starting the run. */
  t += 5000U;
  (void)safety_supervise(0U, t);
  tick_all(t);
  safety_update_motion(0, 0, 0, 0, t);
  check(safety_supervise(1U, t) == 0U, "sup: starting a run clears the stall latch");
  check((safety_peek(t) & BIT(SAFETY_FAULT_STALL)) == 0U, "sup: stall no longer latched");

  /* IMU loss is a degraded mode, never a trip. */
  for (k = 1; k <= 30; k++)
  {
    uint32_t now = t + (uint32_t)k * 50U;

    safety_tick_control(now); safety_tick_pose(now); safety_tick_lidar(now, 1U);
    check(safety_supervise(1U, now) == 0U, "sup: IMU loss alone does not stop the run");
  }
  check((safety_peek(t + 1500U) & BIT(SAFETY_FAULT_IMU)) != 0U, "sup: ... but it is detected");

  /* Control task dead mid-run (the case the caller handles with a direct
   * PWM cut). */
  (void)safety_supervise(0U, t + 2000U);
  tick_all(t + 2000U);
  (void)safety_supervise(1U, t + 2000U);
  safety_tick_pose(t + 2200U); safety_tick_lidar(t + 2200U, 1U); safety_tick_imu(t + 2200U, 1U);
  r = safety_supervise(1U, t + 2200U);
  check((r & BIT(SAFETY_FAULT_CONTROL)) != 0U, "sup: dead control task trips");

  /* peek does not move the 1 Hz logger's edge counters. */
  {
    safety_stats_t a;
    safety_stats_t b;

    safety_get_stats(&a);
    (void)safety_peek(t + 9000U);
    (void)safety_peek(t + 9000U);
    safety_get_stats(&b);
    check(memcmp(a.events, b.events, sizeof(a.events)) == 0, "sup: peek leaves the event counters alone");
  }
}

/* -------------------------------------------------------------------------- */
/* REFACTOR A2 (2026-12-07): a stamp NEWER than the caller's `now` (the caller
 * was preempted between sampling the tick and the check, and a higher-priority
 * task stamped meanwhile) must read as fresh, not as 4.29e9 ms old. */
static void test_newer_stamp_is_fresh(void)
{
  safety_init();
  safety_arm(1U);
  safety_tick_control(5000U);
  safety_tick_pose(5000U);
  safety_tick_lidar(5000U, 1U);
  safety_tick_imu(5000U, 1U);
  check(safety_health(4998U) == 0U, "stamps 2 ms newer than now: healthy (no wrap)");
  check(safety_peek(4990U) == 0U, "peek with stamps 10 ms newer than now: healthy");
  check(safety_supervise(1U, 4998U) == 0U, "supervisor at run start, newer stamps: no trip");
  check(safety_supervise(1U, 4999U) == 0U, "supervisor during run, newer stamps: no trip");
  /* Genuinely old stamps still trip. */
  check((safety_peek(5000U + SAFETY_CONTROL_STALE_MS + 1U) & BIT(SAFETY_FAULT_CONTROL)) != 0U,
        "a really old control stamp is still stale");
  /* Tick counter wrap-around: stamp just before 2^32, now just after. */
  safety_init();
  safety_arm(1U);
  safety_tick_control(0xFFFFFFF0UL);
  safety_tick_pose(0xFFFFFFF0UL);
  safety_tick_lidar(0xFFFFFFF0UL, 1U);
  safety_tick_imu(0xFFFFFFF0UL, 1U);
  check(safety_health(0x00000010UL) == 0U, "32 ms across the 2^32 tick wrap: healthy");
}

int main(void)
{
  test_boot_and_liveness();
  test_events();
  test_stall();
  test_battery_and_estop();
  test_text();
  test_supervisor();
  test_newer_stamp_is_fresh();

  printf("\nPASS: %d checks, %d failures\n", checks, failures);
  return (failures == 0) ? 0 : 1;
}
