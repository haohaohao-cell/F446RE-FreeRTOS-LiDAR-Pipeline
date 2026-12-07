/* -----------------------------------------------------------------------------
 * sensor_filter.h - the filtering/pre-processing layer brief section 5a asks for.
 *
 * WHY THIS FILE EXISTS
 * --------------------
 * The LiDAR driver already rejects malformed packets, counts no-returns and
 * timestamps every bearing, but it does not FILTER: one bin that sees a
 * reflection off a glossy panel, a dust mote or a wheel arch arrives as a real
 * return and becomes a phantom obstacle in the map.  "2D LiDAR via UART with
 * appropriate filtering or pre-processing" is the literal brief text, so this
 * file is that layer.  It is pure C11 with no HAL and no RTOS, so the same
 * source ships in the firmware and is exercised on the host.
 *
 * TWO CONSUMERS, TWO POLICIES - ON PURPOSE
 * ----------------------------------------
 *   the collision guard keeps the RAW scan.  A median filter erases an object
 *   that is one bin wide, and a safety gate must not erase obstacles.
 *   the map (OGM) and ICP get the FILTERED scan.  There, a phantom cell is
 *   worse than a missing one: it makes A* route around nothing, and it erases
 *   free space that has been driven through.
 * That split is a design decision, not an accident; it is argued in the report.
 *
 * WHAT THE FILTER DOES (in this order)
 *   1. drop stale bins (age > SCAN_FILTER_STALE_MS),
 *   2. drop no-returns and out-of-range returns (self < 150 mm, > 12 m),
 *   3. drop quality==0 returns (a distance with no signal),
 *   4. drop isolated spikes: a return that is >200 mm closer than BOTH
 *      neighbours (a phantom obstacle) or >500 mm farther than both (a ray
 *      that punched through a wall),
 *   5. fill a one-bin hole when both neighbours agree within 150 mm.  A dark
 *      or tilted surface drops single bins; assuming 2 m of free space there
 *      (what the guard does) is the unsafe direction for a map.
 *
 * IMU LOW-PASS
 * ------------
 * lpf_step() is a first-order IIR, the "software low-pass" section 5a asks for
 * on the MPU-6500 path.  It is deliberately NOT wired into the heading by
 * default: a 20-30 ms time constant costs 2-3 degrees of lag at the 90 deg/s
 * yaw limit, and the heading integral is part of the one field-proven run.  The
 * primitive is tested here and the integration point is documented in imu.c;
 * switching it on is an A/B on the board (drift and lag), listed in
 * Docs/NEXT_SESSION.md phase B.
 * -------------------------------------------------------------------------- */

#ifndef SENSOR_FILTER_H
#define SENSOR_FILTER_H

#include <stdint.h>

#define SENSOR_FILTER_BINS       360U

/* Bins closer than this are the robot's own body (same 150 mm as the guard and
 * the OGM); farther than the maximum is not a C1 return. */
#define SCAN_FILTER_MIN_MM       150U
#define SCAN_FILTER_MAX_MM       12000U

/* Same freshness rule as the OGM: 250 ms is two revolutions. */
#define SCAN_FILTER_STALE_MS     250U

/* A return closer than both neighbours by more than this is a phantom. */
#define SCAN_FILTER_NEAR_SPIKE_MM 200
/* A return farther than both neighbours by more than this punched through. */
#define SCAN_FILTER_FAR_SPIKE_MM  500
/* One-bin holes are filled only when the neighbours agree this well. */
#define SCAN_FILTER_FILL_MM       150

/* C1 quality is a 6-bit signal strength; a distance with zero signal is not
 * evidence of a surface.  Only exactly 0 is rejected - a weak but real return
 * from a dark wall must survive. */
#define SCAN_FILTER_QUALITY_MIN   1U

typedef struct
{
  uint32_t bins;          /* bins examined                                 */
  uint32_t in_valid;      /* returns that survived the gates                */
  uint32_t out_valid;     /* returns written (gates + fills)                */
  uint32_t no_return;     /* bins that reported no echo                     */
  uint32_t stale;         /* bins older than SCAN_FILTER_STALE_MS           */
  uint32_t gated_range;   /* too close / too far                            */
  uint32_t gated_quality; /* distance with quality 0                        */
  uint32_t near_spikes;   /* isolated phantom obstacles removed             */
  uint32_t far_spikes;    /* isolated through-the-wall returns removed      */
  uint32_t filled;        /* one-bin holes filled from the neighbours       */
} scan_filter_stats_t;

/* Filter one 360-bin snapshot.
 *
 * dist/age/has are the arrays lidar_get_scan_aged() fills.  `quality` may be
 * NULL (then the quality gate is skipped); otherwise it is the 360-byte array
 * lidar_get_scan() fills.  out_dist/out_has must be 360-element arrays and may
 * alias the inputs only if the caller accepts the in-place semantics - the
 * implementation reads its inputs into a candidate buffer first, so aliasing is
 * actually safe, but keeping them separate is clearer.
 *
 * stats may be NULL. */
void scan_filter_apply(const uint16_t *dist, const uint32_t *age,
                       const uint8_t *has, const uint8_t *quality,
                       uint16_t *out_dist, uint8_t *out_has,
                       scan_filter_stats_t *stats);

/* Median of three values; exposed because the spike rule is easier to test
 * through it than through a whole scan. */
uint16_t sensor_median3(uint16_t a, uint16_t b, uint16_t c);

/* ========================================================================== */
/* First-order low-pass                                                       */
/* ========================================================================== */
typedef struct
{
  float   y;       /* last output                                        */
  float   alpha;   /* 0 < alpha <= 1; smaller = smoother (more lag)      */
  uint8_t primed;  /* first sample is passed through unchanged           */
} lpf_t;

/* alpha is clamped to [0.01, 1.0].  alpha = 1 is a passthrough. */
void  lpf_init(lpf_t *f, float alpha);
float lpf_step(lpf_t *f, float x);

/* ========================================================================== */
/* Gyro Z: spike rejection + zero-velocity bias tracking (2026-12-06)         */
/* ========================================================================== */
/* Brief 5a asks for "appropriate filtering of inertial data".  Two stages,
 * both cheap enough for the 100 Hz IMU task:
 *
 *  1. Median of the last three raw samples.  A single corrupted I2C read
 *     (a spike of hundreds of deg/s for 10 ms) would otherwise be integrated
 *     straight into the heading; a median-3 removes it at the cost of one
 *     sample (10 ms) of delay and no steady-state error.
 *  2. ZUPT.  The boot calibration measures the bias once; it drifts with
 *     temperature.  Whenever the WHEELS say the car is not moving and the rate
 *     stays below GYRO_STILL_DPS for GYRO_STILL_MS, the car is known to be
 *     still: the bias follows the measured rate (GYRO_BIAS_GAIN per sample,
 *     each step capped) and the returned rate is exactly 0, so the heading
 *     does not creep while parked.  The wheel condition is what keeps a real
 *     slow turn while DRIVING from being absorbed into the bias.
 *
 * Returns the bias-corrected rate in deg/s that the caller integrates. */
#define GYRO_STILL_DPS        2.0f
#define GYRO_STILL_MS         500U
#define GYRO_BIAS_GAIN        0.02f
#define GYRO_BIAS_STEP_MAX    0.01f   /* deg/s per sample */

typedef struct
{
  int16_t  hist[3];
  uint8_t  n;           /* samples in hist (0..3)                         */
  float    bias_dps;
  float    still_s;     /* how long the still condition has held          */
  uint8_t  still;       /* 1 = ZUPT active on the last sample             */
  uint32_t spikes;      /* samples the median replaced                    */
  uint32_t zupt_samples;
} gyro_filter_t;

void  gyro_filter_init(gyro_filter_t *f, float bias_dps);
float gyro_filter_step(gyro_filter_t *f, int16_t raw, float lsb_per_dps,
                       uint8_t wheels_still, float dt_s);

#endif /* SENSOR_FILTER_H */
