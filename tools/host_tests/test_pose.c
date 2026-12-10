/* Host-side unit test for pose.c: odometry integration and the heading source
 * switch.  The point is the SIGN conventions and the dead-reckoning fallback,
 * not the (uncalibrated) scale factors. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pose.h"
#include "encoder.h"
#include "imu.h"

/* ---- stubs controlled by the test ---------------------------------------- */
static int16_t stub_dl;
static int16_t stub_dr;
static imu_sample_t stub_imu;
static uint32_t stub_tick;

uint32_t HAL_GetTick(void) { return stub_tick; }

void encoder_init(void) { }
void encoder_zero(void) { }
int encoder_sample(uint32_t period_ms, int16_t *dl, int16_t *dr)
{
  (void)period_ms;
  if (dl) *dl = stub_dl;
  if (dr) *dr = stub_dr;
  return 0;
}
int16_t encoder_left_rpm(void) { return 0; }
int16_t encoder_right_rpm(void) { return 0; }
int32_t encoder_left_total(void) { return 0; }
int32_t encoder_right_total(void) { return 0; }

void imu_get(imu_sample_t *out) { *out = stub_imu; }
void imu_reset_heading(void) { stub_imu.heading_deg = 0.0f; }
static uint8_t stub_wheels_still = 0xFFU;
void imu_set_wheels_still(uint8_t still) { stub_wheels_still = still; }

/* ---- helpers ------------------------------------------------------------- */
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

static void step(int n, int16_t dl, int16_t dr)
{
  int i;
  stub_dl = dl;
  stub_dr = dr;
  for (i = 0; i < n; i++)
  {
    stub_tick += 10U;
    pose_update(10U);
  }
}

int main(void)
{
  pose_t p;
  const float mm_per_count = (3.14159265f * 65.0f) / 1320.0f;

  memset(&stub_imu, 0, sizeof(stub_imu));
  stub_imu.valid = 1U;          /* gyro present, zero rotation */

  pose_init();
  pose_get(&p);
  check(fabsf(p.heading_deg - 90.0f) < 0.01f, "boot heading is +90 deg (forward = +y)");
  check(p.x_mm == 0.0f && p.y_mm == 0.0f, "boot position is the origin");

  /* Forward: equal counts on both wheels. */
  pose_t anchor={.x_mm=139,.y_mm=2258,.heading_deg=87};
  stub_imu.heading_deg=13;
  check(pose_reanchor(&anchor),"relocalized pose accepted");
  step(1,0,0);
  pose_get(&p);
  check(p.x_mm==139 && p.y_mm==2258 && fabsf(p.heading_deg-87)<0.01f,
        "next absolute gyro update preserves the recovered map frame");
  pose_reset();
  step(10, 100, 100);
  pose_get(&p);
  printf("forward 10x100 counts: x=%.3f y=%.3f h=%.3f\n", p.x_mm, p.y_mm, p.heading_deg);
  check(p.x_mm > -0.01f && p.x_mm < 0.01f, "driving forward does not move x");
  check(fabsf(p.y_mm - (10.0f * 100.0f * mm_per_count)) < 0.5f,
        "driving forward advances +y by counts*mm_per_count");
  check(fabsf(p.heading_deg - 90.0f) < 0.01f, "heading unchanged while driving straight");

  /* Reverse: -y, still no rotation. */
  pose_reset();
  step(5, -100, -100);
  pose_get(&p);
  check(p.y_mm < 0.0f, "reverse drives -y");
  check(fabsf(p.heading_deg - 90.0f) < 0.01f, "reverse does not rotate");

  /* Gyro heading is absolute: 10 deg of gyro => 100 deg in the pose frame. */
  pose_reset();
  stub_imu.heading_deg = 10.0f;
  step(1, 0, 0);
  pose_get(&p);
  printf("gyro 10 deg -> pose heading %.3f\n", p.heading_deg);
  check(fabsf(p.heading_deg - 100.0f) < 0.01f, "gyro heading is offset by +90 deg");
  check(p.heading_src == 0U, "heading source reported as gyro");

  /* Gyro invalid: fall back to the wheel difference.  dr > dl => +yaw. */
  pose_reset();
  stub_imu.valid = 0U;
  stub_imu.heading_deg = 0.0f;
  step(1, 0, 100);
  pose_get(&p);
  printf("wheel fallback: h=%.3f src=%u\n", p.heading_deg, p.heading_src);
  check(p.heading_src == 1U, "heading source reported as wheel odometry");
  check(p.heading_deg > 90.0f, "right wheel faster turns counter-clockwise (+heading)");

  /* Backwards wheel difference. */
  pose_reset();
  step(1, 100, 0);
  pose_get(&p);
  check(p.heading_deg < 90.0f, "left wheel faster turns clockwise (-heading)");

  /* Turning in place must not translate. */
  pose_reset();
  step(1, 100, -100);
  pose_get(&p);
  printf("in-place turn: x=%.3f y=%.3f h=%.3f\n", p.x_mm, p.y_mm, p.heading_deg);
  check(fabsf(p.x_mm) < 0.01f && fabsf(p.y_mm) < 0.01f, "in-place turn keeps position");
  check(fabsf(p.heading_deg - 90.0f) > 0.01f, "in-place turn changes heading");

  /* Heading wraps and stays in (-180, 180]. */
  pose_reset();
  stub_imu.valid = 1U;
  {
    /* Gyro clipped (2026-12-06 field loss of control): the wheels must carry
     * the heading, and when the gyro comes back the IMU is re-synced to the
     * bridged heading instead of snapping back to its under-counted value. */
    float h_before;
    float h_bridge;

    stub_imu.heading_deg = 0.0f;
    stub_imu.saturated = 0U;
    step(1, 0, 0);
    pose_get(&p);
    h_before = p.heading_deg;
    stub_imu.saturated = 1U;
    stub_imu.heading_deg = 5.0f;          /* the clipped gyro under-counts */
    step(5, -100, 100);                    /* CCW in place, wheels say a lot */
    pose_get(&p);
    h_bridge = p.heading_deg;
    printf("saturated bridge: %.2f -> %.2f\n", h_before, h_bridge);
    check(p.heading_src == 1U, "saturated gyro: heading comes from the wheels");
    check(h_bridge - h_before > 20.0f, "saturated gyro: the wheel-bridged turn is counted");
    stub_imu.saturated = 0U;
    step(1, 0, 0);
    pose_get(&p);
    check(fabsf(p.heading_deg - h_bridge) < 0.5f, "re-sync does not jump the pose heading");
    step(3, 0, 0);
    pose_get(&p);
    check(fabsf(p.heading_deg - h_bridge) < 0.5f && p.heading_src == 0U,
          "after re-sync the gyro drives the heading again, without a jump");
    /* A stale IMU restarts its own integrator while the vehicle is stopped. */
    pose_reset();
    stub_imu.heading_deg = 0.0f;
    stub_imu.valid = 0U;
    step(5, -100, 100);
    pose_get(&p);
    h_bridge = p.heading_deg;
    stub_imu.valid = 1U;
    stub_imu.heading_deg = 0.0f;
    step(3, 0, 0);
    pose_get(&p);
    check(fabsf(p.heading_deg - h_bridge) < 0.5f,
          "after IMU restart the map heading stays at the stopped heading");
  }
  pose_reset();
  stub_imu.valid = 1U;
  stub_imu.heading_deg = 170.0f;
  step(1, 0, 0);
  pose_get(&p);
  check(p.heading_deg > -180.0f && p.heading_deg <= 180.0f, "heading stays wrapped");

  /* pose_reset clears position. */
  step(3, 50, 50);
  pose_reset();
  pose_get(&p);
  check(p.x_mm == 0.0f && p.y_mm == 0.0f, "pose_reset restores the origin");
  check(fabsf(p.heading_deg - 90.0f) < 0.01f, "pose_reset restores the boot heading");

  /* period_ms == 0 must not divide by zero. */
  {
    pose_t before;
    pose_get(&before);
    stub_dl = 10;
    stub_dr = 10;
    pose_update(0U);
    pose_get(&p);
    check(isfinite(p.v_mm_s) && isfinite(p.x_mm), "zero period does not produce inf/nan");
  }

  /* Wheels-still hint for the gyro ZUPT. */
  step(1, 0, 0);
  check(stub_wheels_still == 1U, "no encoder counts -> wheels still");
  step(1, 3, 0);
  check(stub_wheels_still == 0U, "one wheel moving -> not still");
  step(1, -2, 2);
  check(stub_wheels_still == 0U, "pivot -> not still");

  /* pose_correct (ICP): applied by the next update, and the heading part
   * survives the gyro branch, which ASSIGNS the heading every period. */
  {
    pose_stats_t ps0;
    pose_stats_t ps1;
    pose_t before;

    stub_imu.valid = 1U;
    stub_imu.saturated = 0U;
    stub_imu.heading_deg = 0.0f;
    pose_reset();
    step(2, 0, 0);
    pose_get(&before);
    pose_get_stats(&ps0);
    pose_correct(12.0f, -7.0f, 3.0f);
    pose_get(&p);
    check(p.x_mm == before.x_mm, "pose_correct only queues; the Pose task applies it");
    step(1, 0, 0);
    pose_get(&p);
    pose_get_stats(&ps1);
    check(fabsf(p.x_mm - (before.x_mm + 12.0f)) < 0.01f &&
          fabsf(p.y_mm - (before.y_mm - 7.0f)) < 0.01f, "pose_correct moves x/y");
    check(fabsf(p.heading_deg - 93.0f) < 0.01f, "pose_correct turns the heading");
    check(ps1.corrections == ps0.corrections + 1U, "correction counted");
    step(20, 0, 0);
    pose_get(&p);
    check(fabsf(p.heading_deg - 93.0f) < 0.01f, "heading correction is kept against the gyro");
    stub_imu.heading_deg = 10.0f;     /* the gyro then turns 10 deg */
    step(1, 0, 0);
    pose_get(&p);
    check(fabsf(p.heading_deg - 103.0f) < 0.01f, "later gyro rotation adds on top of the correction");
    pose_reset();
    stub_imu.heading_deg = 0.0f;
    step(1, 0, 0);
    pose_get(&p);
    check(fabsf(p.heading_deg - 90.0f) < 0.01f, "pose_reset drops the correction offset");
  }

  /* Rolling-scan deskew history: interpolate the 10 ms pose samples, wrap the
   * heading through +/-180 correctly, and invalidate samples across resets. */
  {
    pose_t at_sample;
    pose_t midpoint;
    uint32_t sample_ms;

    stub_imu.valid = 1U;
    stub_imu.saturated = 0U;
    stub_imu.heading_deg = 0.0f;
    pose_reset();
    step(2, 100, 100);
    pose_get(&p);
    sample_ms = stub_tick - 10U;
    check(pose_get_at(sample_ms, &at_sample) != 0, "history returns an exact sample");
    check(pose_get_at(sample_ms + 5U, &midpoint) != 0, "history interpolates between samples");
    check(fabsf(midpoint.y_mm - ((at_sample.y_mm + p.y_mm) * 0.5f)) < 0.1f,
          "interpolated position lies halfway between samples");

    stub_imu.heading_deg = 89.0f;
    step(1, 0, 0);
    uint32_t before_wrap_ms = stub_tick;
    stub_imu.heading_deg = 91.0f;
    step(1, 0, 0);
    check(pose_get_at(before_wrap_ms + 5U, &midpoint) != 0,
          "history interpolates across the heading wrap");
    check(fabsf(fabsf(midpoint.heading_deg) - 180.0f) < 0.1f,
          "wrapped interpolation takes the short turn across 180 degrees");

    pose_get(&at_sample);
    pose_correct(10.0f, -5.0f, 2.0f);
    step(1, 0, 0);
    check(pose_get_at(before_wrap_ms, &midpoint) != 0,
          "history remains available after an ICP correction");
    check(fabsf(midpoint.x_mm - (at_sample.x_mm + 10.0f)) < 0.1f &&
          fabsf(midpoint.y_mm - (at_sample.y_mm - 5.0f)) < 0.1f,
          "ICP correction shifts retained history into the corrected map frame");

    pose_reset();
    check(pose_get_at(before_wrap_ms, &midpoint) == 0,
          "pose reset discards old-frame history");
    stub_imu.valid = 0U;
    step(1, 0, 0);
    check(pose_get_at(stub_tick, &midpoint) == 0,
          "wheel-only pose is not used for reliable scan deskew");
  }

  printf("\n%d checks, %d failures\n", checks, failures);
  return failures ? 1 : 0;
}
