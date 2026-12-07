/* Host-side unit test for sensor_filter.c.
 *
 * WHAT IS CHECKED
 *   - a clean scan passes through untouched;
 *   - a one-bin phantom obstacle (glossy panel / wheel arch) is removed and the
 *     hole it leaves is filled from the two neighbours;
 *   - a one-bin through-the-wall return is removed;
 *   - one-bin dropouts are filled, but only when the neighbours agree, and two
 *     consecutive holes never cascade;
 *   - the range, quality, stale and no-return policies and their counters;
 *   - the circular wrap at bin 0;
 *   - idempotence: filtering a filtered scan changes nothing;
 *   - sensor_median3 and the first-order low-pass (passthrough, step response,
 *     clamping, first-sample priming).
 *
 * WHAT IS NOT CHECKED: whether the thresholds suit the real field (they are
 * reasoned from the 1-degree bin geometry, not measured) and the block-rate
 * cost on the F446.  Both are board items.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "sensor_filter.h"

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

static uint16_t dist[360];
static uint32_t age[360];
static uint8_t  has[360];
static uint8_t  qual[360];
static uint16_t out_dist[360];
static uint8_t  out_has[360];
static scan_filter_stats_t st;

static void clean_scan(uint16_t mm)
{
  uint16_t b;

  for (b = 0U; b < 360U; b++)
  {
    dist[b] = mm;
    age[b] = 0U;
    has[b] = 1U;
    qual[b] = 40U;
  }
}

/* -------------------------------------------------------------------------- */
static void test_clean(void)
{
  uint16_t b;
  int all = 1;

  clean_scan(1000U);
  scan_filter_apply(dist, age, has, qual, out_dist, out_has, &st);
  for (b = 0U; b < 360U; b++)
  {
    if ((out_has[b] != 1U) || (out_dist[b] != 1000U))
    {
      all = 0;
    }
  }
  check(all == 1, "a clean scan passes untouched");
  check(st.bins == 360U, "stats count 360 bins");
  check(st.in_valid == 360U, "stats count 360 valid returns");
  check(st.out_valid == 360U, "stats count 360 valid outputs");
  check((st.near_spikes == 0U) && (st.far_spikes == 0U) && (st.filled == 0U),
        "a clean scan has no spikes and no fills");
}

static void test_near_spike(void)
{
  clean_scan(1000U);
  dist[100] = 500U;   /* 500 mm closer than both neighbours */
  scan_filter_apply(dist, age, has, qual, out_dist, out_has, &st);
  check(st.near_spikes == 1U, "one near spike counted");
  check(st.filled == 1U, "the hole left by the spike is filled");
  check((out_has[100] == 1U) && (out_dist[100] == 1000U),
        "the phantom is replaced by the wall behind it");
  check(out_has[99] && out_has[101], "the neighbours are untouched");
}

static void test_far_spike(void)
{
  clean_scan(1000U);
  dist[200] = 3000U;   /* a ray through the wall */
  scan_filter_apply(dist, age, has, qual, out_dist, out_has, &st);
  check(st.far_spikes == 1U, "one far spike counted");
  check((out_has[200] == 1U) && (out_dist[200] == 1000U),
        "the through-the-wall return is replaced by the wall");
}

static void test_holes(void)
{
  /* One-bin hole between agreeing neighbours: filled. */
  clean_scan(1000U);
  has[50] = 0U;
  dist[50] = 0U;
  scan_filter_apply(dist, age, has, qual, out_dist, out_has, &st);
  check(st.filled == 1U, "a single dropout is filled");
  check((out_has[50] == 1U) && (out_dist[50] == 1000U), "the fill uses the neighbours");

  /* One-bin hole between disagreeing neighbours: not filled. */
  clean_scan(1000U);
  has[50] = 0U;
  dist[50] = 0U;
  dist[49] = 500U;
  dist[51] = 3000U;
  scan_filter_apply(dist, age, has, qual, out_dist, out_has, &st);
  check(out_has[50] == 0U, "a hole between disagreeing neighbours stays a hole");

  /* Two consecutive holes: never cascade. */
  clean_scan(1000U);
  has[50] = 0U;
  has[51] = 0U;
  dist[50] = 0U;
  dist[51] = 0U;
  scan_filter_apply(dist, age, has, qual, out_dist, out_has, &st);
  check((out_has[50] == 0U) && (out_has[51] == 0U),
        "two consecutive holes are not invented");
}

static void test_gates(void)
{
  clean_scan(1000U);
  dist[10] = 100U;      /* own body */
  dist[20] = 13000U;    /* beyond the C1 */
  qual[30] = 0U;        /* a distance with no signal */
  age[40] = SCAN_FILTER_STALE_MS + 1U;   /* stale */
  has[60] = 0U;
  dist[60] = 0U;        /* no echo */
  dist[70] = 100U;      /* own body, neighbours disagree -> cannot be filled */
  dist[69] = 500U;
  dist[71] = 3000U;

  scan_filter_apply(dist, age, has, qual, out_dist, out_has, &st);
  check(st.gated_range == 3U, "self and beyond-range returns are gated");
  check(st.gated_quality == 1U, "quality 0 is gated");
  check(st.stale == 1U, "stale bins are gated");
  check(st.no_return == 1U, "no-return bins are counted, not gated");
  /* A gated bin IS a hole, so the fill stage may put the wall behind it back:
   * that is the point of the filter (the distance was not evidence, the
   * neighbours' agreement is). */
  check((out_has[10] == 1U) && (out_dist[10] == 1000U),
        "own-body return is replaced by the wall behind it");
  check((out_has[20] == 1U) && (out_dist[20] == 1000U),
        "beyond-range return is replaced by the wall");
  check((out_has[30] == 1U) && (out_dist[30] == 1000U),
        "quality-0 return is replaced by the wall");
  check((out_has[40] == 1U) && (out_dist[40] == 1000U),
        "stale return is replaced by the fresh neighbours");
  check(out_has[70] == 0U, "a gated bin between disagreeing neighbours stays a hole");

  /* The quality gate is optional: with a NULL quality array the same scan keeps
   * bin 30 (the caller may not have the quality bytes). */
  clean_scan(1000U);
  qual[30] = 0U;
  scan_filter_apply(dist, age, has, NULL, out_dist, out_has, &st);
  check(st.gated_quality == 0U, "no quality array -> no quality gate");
  check(out_has[30] == 1U, "bin 30 survives without a quality gate");
}

static void test_wrap(void)
{
  clean_scan(1000U);
  dist[0] = 400U;
  scan_filter_apply(dist, age, has, qual, out_dist, out_has, &st);
  check(st.near_spikes == 1U, "a spike at bin 0 uses bin 359 as a neighbour");
  check((out_has[0] == 1U) && (out_dist[0] == 1000U), "the wrap fill is the wall");
}

static void test_idempotent(void)
{
  uint16_t b;
  int same = 1;

  clean_scan(1000U);
  dist[100] = 500U;
  has[200] = 0U;
  dist[300] = 3000U;
  scan_filter_apply(dist, age, has, qual, out_dist, out_has, &st);

  {
    uint16_t copy_dist[360];
    uint8_t  copy_has[360];

    (void)memcpy(copy_dist, out_dist, sizeof(copy_dist));
    (void)memcpy(copy_has, out_has, sizeof(copy_has));
    scan_filter_apply(copy_dist, age, copy_has, qual, out_dist, out_has, &st);
    for (b = 0U; b < 360U; b++)
    {
      if ((out_dist[b] != copy_dist[b]) || (out_has[b] != copy_has[b]))
      {
        same = 0;
      }
    }
  }
  check(same == 1, "filtering an already filtered scan changes nothing");
  check(st.filled == 0U, "a filtered scan has no holes left to fill");
}

static void test_median(void)
{
  check(sensor_median3(1U, 2U, 3U) == 2U, "median 1 2 3");
  check(sensor_median3(3U, 1U, 2U) == 2U, "median 3 1 2");
  check(sensor_median3(5U, 5U, 5U) == 5U, "median 5 5 5");
  check(sensor_median3(1U, 9U, 5U) == 5U, "median 1 9 5");
}

static void test_lpf(void)
{
  lpf_t f;
  int i;

  lpf_init(&f, 0.5f);
  check(lpf_step(&f, 10.0f) == 10.0f, "the first LPF sample is passed through");
  check(fabsf(lpf_step(&f, 20.0f) - 15.0f) < 0.001f, "second sample is half way");
  check(fabsf(lpf_step(&f, 20.0f) - 17.5f) < 0.001f, "third sample is 3/4 of the way");

  lpf_init(&f, 0.5f);
  (void)lpf_step(&f, 0.0f);
  for (i = 0; i < 20; i++)
  {
    (void)lpf_step(&f, 10.0f);
  }
  check(fabsf(f.y - 10.0f) < 0.01f, "the LPF converges to a constant input");

  lpf_init(&f, 1.0f);
  (void)lpf_step(&f, 1.0f);
  check(lpf_step(&f, 7.0f) == 7.0f, "alpha=1 is a passthrough");

  lpf_init(&f, -1.0f);
  check(f.alpha >= 0.01f, "alpha is clamped from below");
  lpf_init(&f, 2.0f);
  check(f.alpha == 1.0f, "alpha is clamped from above");

  /* Noise reduction: a square wave plus alternating noise, compare the output
   * swing with the input swing after the filter has primed. */
  {
    lpf_t g;
    float in_min = 1e9f;
    float in_max = -1e9f;
    float out_min = 1e9f;
    float out_max = -1e9f;

    lpf_init(&g, 0.2f);
    for (i = 0; i < 200; i++)
    {
      float base = ((i / 10) % 2 == 0) ? 0.0f : 100.0f;
      float noise = ((i % 2) == 0) ? 20.0f : -20.0f;
      float x = base + noise;
      float y = lpf_step(&g, x);

      if (i > 50)
      {
        if (x < in_min) { in_min = x; }
        if (x > in_max) { in_max = x; }
        if (y < out_min) { out_min = y; }
        if (y > out_max) { out_max = y; }
      }
    }
    printf("lpf: input swing %.1f, output swing %.1f\n",
           (double)(in_max - in_min), (double)(out_max - out_min));
    check((out_max - out_min) < (in_max - in_min), "the LPF reduces the swing");
  }
}

/* -------------------------------------------------------------------------- */
/* Gyro Z filter: median-3 spike rejection + ZUPT bias tracking (B5)          */
/* -------------------------------------------------------------------------- */
#define T_LSB  16.4f   /* +-2000 dps range; any positive scale works here */
#define T_DT   0.01f   /* 100 Hz IMU task */

static int16_t dps_to_raw(float dps)
{
  float r = dps * T_LSB;
  return (int16_t)((r >= 0.0f) ? (r + 0.5f) : (r - 0.5f));
}

static void test_gyro(void)
{
  gyro_filter_t f;
  float y;
  int i;

  /* Bad arguments are harmless. */
  check(gyro_filter_step(NULL, 100, T_LSB, 0U, T_DT) == 0.0f, "gyro: NULL filter -> 0");
  gyro_filter_init(&f, 0.0f);
  check(gyro_filter_step(&f, 100, 0.0f, 0U, T_DT) == 0.0f, "gyro: zero scale -> 0");

  /* Pass-through before three samples exist, bias subtracted. */
  gyro_filter_init(&f, 1.0f);
  y = gyro_filter_step(&f, dps_to_raw(11.0f), T_LSB, 0U, T_DT);
  check(fabsf(y - 10.0f) < 0.05f, "gyro: first sample passes, bias removed");

  /* A steady turn is reproduced exactly (median of equal samples). */
  gyro_filter_init(&f, 0.0f);
  for (i = 0; i < 10; i++)
  {
    y = gyro_filter_step(&f, dps_to_raw(90.0f), T_LSB, 0U, T_DT);
  }
  check(fabsf(y - 90.0f) < 0.05f, "gyro: steady 90 dps turn is kept");
  check(f.spikes == 0U, "gyro: a steady signal has no spikes");

  /* One corrupted read of +1800 dps while driving straight is removed. */
  {
    float heading = 0.0f;
    float heading_raw = 0.0f;

    gyro_filter_init(&f, 0.0f);
    for (i = 0; i < 50; i++)
    {
      int16_t raw = (i == 25) ? dps_to_raw(1800.0f) : 0;

      heading += gyro_filter_step(&f, raw, T_LSB, 0U, T_DT) * T_DT;
      heading_raw += ((float)raw / T_LSB) * T_DT;
    }
    printf("gyro: single spike -> heading error %.2f deg filtered, %.2f deg raw\n",
           (double)heading, (double)heading_raw);
    check(fabsf(heading) < 0.01f, "gyro: a single-sample spike does not reach the heading");
    check(heading_raw > 17.0f, "gyro: (reference) unfiltered spike costs ~18 deg");
    check(f.spikes >= 1U, "gyro: the spike is counted");
  }

  /* A real step into a turn is delayed by at most one sample, not lost. */
  gyro_filter_init(&f, 0.0f);
  (void)gyro_filter_step(&f, 0, T_LSB, 0U, T_DT);
  (void)gyro_filter_step(&f, 0, T_LSB, 0U, T_DT);
  y = gyro_filter_step(&f, dps_to_raw(60.0f), T_LSB, 0U, T_DT);
  check(fabsf(y) < 0.05f, "gyro: step edge held for one sample");
  y = gyro_filter_step(&f, dps_to_raw(60.0f), T_LSB, 0U, T_DT);
  check(fabsf(y - 60.0f) < 0.05f, "gyro: step passes on the second sample");

  /* ZUPT: parked with a residual bias of 0.5 dps.  Before GYRO_STILL_MS the
   * rate is integrated; after, the output is exactly 0 and the bias follows. */
  {
    float heading = 0.0f;
    int   n_before = (int)(GYRO_STILL_MS / 10U);

    gyro_filter_init(&f, 0.0f);
    for (i = 0; i < n_before - 2; i++)
    {
      y = gyro_filter_step(&f, dps_to_raw(0.5f), T_LSB, 1U, T_DT);
    }
    check(f.still == 0U, "gyro: ZUPT waits for GYRO_STILL_MS");
    check(fabsf(y - 0.5f) < 0.05f, "gyro: before ZUPT the residual is integrated");

    gyro_filter_init(&f, 0.0f);
    for (i = 0; i < 6000; i++)   /* 60 s parked */
    {
      heading += gyro_filter_step(&f, dps_to_raw(0.5f), T_LSB, 1U, T_DT) * T_DT;
    }
    printf("gyro: 60 s parked with 0.5 dps bias -> drift %.3f deg (raw would be 30 deg), bias %.3f\n",
           (double)heading, (double)f.bias_dps);
    check(f.still == 1U, "gyro: ZUPT active while parked");
    check(heading < 0.3f, "gyro: parked drift bounded by the ZUPT window");
    check(fabsf(f.bias_dps - 0.5f) < 0.02f, "gyro: bias converges to the parked rate");
    check(f.zupt_samples > 5000U, "gyro: ZUPT samples counted");

    /* Bias step is capped: one sample can never move it more than the cap. */
    {
      float before = f.bias_dps;

      (void)gyro_filter_step(&f, dps_to_raw(1.9f), T_LSB, 1U, T_DT);
      check(fabsf(f.bias_dps - before) <= GYRO_BIAS_STEP_MAX + 1e-6f, "gyro: bias step is capped");
    }
  }

  /* A slow turn while DRIVING is never absorbed into the bias. */
  {
    float heading = 0.0f;

    gyro_filter_init(&f, 0.0f);
    for (i = 0; i < 1000; i++)   /* 10 s at 1 dps, wheels moving */
    {
      heading += gyro_filter_step(&f, dps_to_raw(1.0f), T_LSB, 0U, T_DT) * T_DT;
    }
    /* Expected value uses the QUANTISED rate: 1 dps * 16.4 LSB rounds to 16
     * counts = 0.9756 dps, so 10 s integrates to 9.76 deg, not 10. */
    check(fabsf(heading - ((float)dps_to_raw(1.0f) / T_LSB) * 10.0f) < 0.05f,
          "gyro: slow turn while driving is integrated");
    check(f.bias_dps == 0.0f, "gyro: bias untouched while the wheels move");
    check(f.zupt_samples == 0U, "gyro: no ZUPT while driving");
  }

  /* Wheels still but the gyro sees a real rotation (car pushed/turned by hand,
   * or a pivot the encoders missed): above GYRO_STILL_DPS it is not zeroed. */
  gyro_filter_init(&f, 0.0f);
  for (i = 0; i < 200; i++)
  {
    y = gyro_filter_step(&f, dps_to_raw(5.0f), T_LSB, 1U, T_DT);
  }
  check(fabsf(y - 5.0f) < 0.05f, "gyro: a real rotation above the still band is kept");
  check(f.still == 0U, "gyro: no ZUPT above GYRO_STILL_DPS");
}

/* -------------------------------------------------------------------------- */
int main(void)
{
  test_clean();
  test_near_spike();
  test_far_spike();
  test_holes();
  test_gates();
  test_wrap();
  test_idempotent();
  test_median();
  test_lpf();
  test_gyro();

  printf("\nPASS: %d checks, %d failures\n", checks, failures);
  return (failures == 0) ? 0 : 1;
}
