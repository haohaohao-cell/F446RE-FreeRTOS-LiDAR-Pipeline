/* -----------------------------------------------------------------------------
 * sensor_filter.c - the scan filter and the low-pass primitive.  See the header
 * for what each stage is for; this file is the implementation and the reasons
 * that belong next to the code.
 * -------------------------------------------------------------------------- */

#include "sensor_filter.h"

#include <string.h>

typedef struct
{
  uint16_t dist;
  uint8_t  valid;
} scan_cand_t;

void scan_filter_apply(const uint16_t *dist, const uint32_t *age,
                       const uint8_t *has, const uint8_t *quality,
                       uint16_t *out_dist, uint8_t *out_has,
                       scan_filter_stats_t *stats)
{
  static scan_cand_t cand[SENSOR_FILTER_BINS];   /* 1 080 B: not on the stack */
  static uint8_t     spike[SENSOR_FILTER_BINS];
  scan_filter_stats_t st;
  uint16_t b;

  (void)memset(&st, 0, sizeof(st));
  if ((dist == NULL) || (age == NULL) || (has == NULL) ||
      (out_dist == NULL) || (out_has == NULL))
  {
    if (stats != NULL)
    {
      *stats = st;
    }
    return;
  }

  /* ---- stage 1-3: freshness, echo, range, quality ---------------------- */
  for (b = 0U; b < SENSOR_FILTER_BINS; b++)
  {
    uint16_t d = dist[b];

    st.bins++;
    cand[b].valid = 0U;
    cand[b].dist = 0U;

    if (age[b] > SCAN_FILTER_STALE_MS)
    {
      st.stale++;
      continue;
    }
    if ((has[b] == 0U) || (d == 0U))
    {
      st.no_return++;
      continue;
    }
    if ((d < SCAN_FILTER_MIN_MM) || (d > SCAN_FILTER_MAX_MM))
    {
      st.gated_range++;
      continue;
    }
    if ((quality != NULL) && (quality[b] < SCAN_FILTER_QUALITY_MIN))
    {
      st.gated_quality++;
      continue;
    }
    cand[b].valid = 1U;
    cand[b].dist = d;
    st.in_valid++;
  }

  /* ---- stage 4: isolated spikes ---------------------------------------- *
   * Only a return whose BOTH neighbours exist can be called isolated.  A real
   * one-bin object beside a hole is kept: absence of evidence is not agreement.
   * The circular edge is deliberate - bin 0 and bin 359 are neighbours. */
  (void)memset(spike, 0, sizeof(spike));
  for (b = 0U; b < SENSOR_FILTER_BINS; b++)
  {
    uint16_t prev = (b == 0U) ? (uint16_t)(SENSOR_FILTER_BINS - 1U) : (uint16_t)(b - 1U);
    uint16_t next = (b == (uint16_t)(SENSOR_FILTER_BINS - 1U)) ? 0U : (uint16_t)(b + 1U);
    uint16_t d;
    uint16_t lo;
    uint16_t hi;

    if (cand[b].valid == 0U)
    {
      continue;
    }
    if ((cand[prev].valid == 0U) || (cand[next].valid == 0U))
    {
      continue;
    }
    d = cand[b].dist;
    lo = (cand[prev].dist < cand[next].dist) ? cand[prev].dist : cand[next].dist;
    hi = (cand[prev].dist > cand[next].dist) ? cand[prev].dist : cand[next].dist;

    if ((d + SCAN_FILTER_NEAR_SPIKE_MM) < lo)
    {
      spike[b] = 1U;
      st.near_spikes++;
    }
    else if (d > (uint16_t)(hi + SCAN_FILTER_FAR_SPIKE_MM))
    {
      spike[b] = 1U;
      st.far_spikes++;
    }
  }

  /* ---- write the survivors --------------------------------------------- */
  for (b = 0U; b < SENSOR_FILTER_BINS; b++)
  {
    if ((cand[b].valid != 0U) && (spike[b] == 0U))
    {
      out_dist[b] = cand[b].dist;
      out_has[b] = 1U;
    }
    else
    {
      out_dist[b] = 0U;
      out_has[b] = 0U;
    }
  }

  /* ---- stage 5: fill one-bin holes ------------------------------------- *
   * A hole between two returns that agree within SCAN_FILTER_FILL_MM is almost
   * always a dropout on the same surface.  The fill is written from the
   * SURVIVOR array, so a run of two or more holes cannot cascade: each hole
   * needs two real neighbours in the output. */
  for (b = 0U; b < SENSOR_FILTER_BINS; b++)
  {
    uint16_t prev = (b == 0U) ? (uint16_t)(SENSOR_FILTER_BINS - 1U) : (uint16_t)(b - 1U);
    uint16_t next = (b == (uint16_t)(SENSOR_FILTER_BINS - 1U)) ? 0U : (uint16_t)(b + 1U);
    uint16_t a;
    uint16_t c;

    if (out_has[b] != 0U)
    {
      continue;
    }
    if ((out_has[prev] == 0U) || (out_has[next] == 0U))
    {
      continue;
    }
    a = out_dist[prev];
    c = out_dist[next];
    if (((a > c) ? (a - c) : (c - a)) > SCAN_FILTER_FILL_MM)
    {
      continue;
    }
    out_dist[b] = (uint16_t)((a + c) / 2U);
    out_has[b] = 1U;
    st.filled++;
  }

  for (b = 0U; b < SENSOR_FILTER_BINS; b++)
  {
    if (out_has[b] != 0U)
    {
      st.out_valid++;
    }
  }

  if (stats != NULL)
  {
    *stats = st;
  }
}

uint16_t sensor_median3(uint16_t a, uint16_t b, uint16_t c)
{
  if (a > b)
  {
    uint16_t t = a;

    a = b;
    b = t;
  }
  if (b > c)
  {
    b = c;
  }
  return (a > b) ? a : b;
}

void lpf_init(lpf_t *f, float alpha)
{
  if (f == NULL)
  {
    return;
  }
  f->y = 0.0f;
  f->primed = 0U;
  if (alpha < 0.01f)
  {
    alpha = 0.01f;
  }
  if (alpha > 1.0f)
  {
    alpha = 1.0f;
  }
  f->alpha = alpha;
}

float lpf_step(lpf_t *f, float x)
{
  if (f == NULL)
  {
    return x;
  }
  if (f->primed == 0U)
  {
    f->y = x;
    f->primed = 1U;
    return f->y;
  }
  f->y += f->alpha * (x - f->y);
  return f->y;
}

/* ========================================================================== */
/* Gyro Z filter (see sensor_filter.h)                                        */
/* ========================================================================== */
static int16_t gyro_median3(int16_t a, int16_t b, int16_t c)
{
  if (a > b) { int16_t t = a; a = b; b = t; }
  if (b > c) { int16_t t = b; b = c; c = t; }
  if (a > b) { int16_t t = a; a = b; b = t; }
  return b;
}

void gyro_filter_init(gyro_filter_t *f, float bias_dps)
{
  if (f == NULL)
  {
    return;
  }
  (void)memset(f, 0, sizeof(*f));
  f->bias_dps = bias_dps;
}

float gyro_filter_step(gyro_filter_t *f, int16_t raw, float lsb_per_dps,
                       uint8_t wheels_still, float dt_s)
{
  int16_t m;
  float   meas;
  float   rate;

  if ((f == NULL) || (lsb_per_dps <= 0.0f))
  {
    return 0.0f;
  }
  f->hist[0] = f->hist[1];
  f->hist[1] = f->hist[2];
  f->hist[2] = raw;
  if (f->n < 3U)
  {
    f->n++;
  }
  /* Until three samples exist the median is undefined: pass through. */
  m = (f->n < 3U) ? raw : gyro_median3(f->hist[0], f->hist[1], f->hist[2]);
  if (m != raw)
  {
    f->spikes++;
  }
  meas = (float)m / lsb_per_dps;
  rate = meas - f->bias_dps;

  if ((wheels_still != 0U) && (rate < GYRO_STILL_DPS) && (rate > -GYRO_STILL_DPS))
  {
    f->still_s += (dt_s > 0.0f) ? dt_s : 0.0f;
  }
  else
  {
    f->still_s = 0.0f;
  }

  if (f->still_s >= ((float)GYRO_STILL_MS / 1000.0f))
  {
    float step = GYRO_BIAS_GAIN * (meas - f->bias_dps);

    if (step > GYRO_BIAS_STEP_MAX)  { step = GYRO_BIAS_STEP_MAX; }
    if (step < -GYRO_BIAS_STEP_MAX) { step = -GYRO_BIAS_STEP_MAX; }
    f->bias_dps += step;
    f->still = 1U;
    f->zupt_samples++;
    return 0.0f;   /* known still: nothing to integrate */
  }
  f->still = 0U;
  return rate;
}
