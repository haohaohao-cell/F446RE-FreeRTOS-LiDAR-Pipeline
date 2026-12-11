/* -----------------------------------------------------------------------------
 * path.h - Q_Path message, waypoint generation and the tracking law.
 *
 * THIS IS THE ABSTRACTION SEAM (CODING_STANDARDS 9.1)
 * --------------------------------------------------
 * Q_Path carries WORLD COORDINATE waypoints, never "grid cells" or "the next
 * Bluetooth command".  Two consequences worth keeping in mind:
 *   - today PathGen produces an L-shaped (axis-aligned) path from the current
 *     pose to the target (no planner yet), and
 *   - the final product's maze solver can replace exactly that producer without
 *     touching the PID/motor task, because both speak Q_Path.
 * The PID/motor task therefore never asks where a waypoint came from.
 *
 * MESSAGE SIZE: 8 bytes, fixed, POD, no pointers (CODING_STANDARDS 2.1).
 * -------------------------------------------------------------------------- */

#ifndef PATH_H
#define PATH_H

#include <stdint.h>

#include "pose.h"

/* Capacity of Q_Path.  A 1 m move at PATH_STEP_MM = 100 mm needs 10 points, so
 * 16 leaves room for one command queued behind another.  The producer blocks
 * (with a timeout) rather than dropping points: a missing waypoint is a car that
 * stops in the wrong place (CODING_STANDARDS 2.2). */
#define Q_PATH_CAPACITY   16U

/* Waypoint spacing for the straight-line generator. */
#define PATH_STEP_MM      100

/* ---- tracking limits (first-order values, 待整定 under load) -------------- */
/* 2026-12-06: cruise raised 120 -> 240 mm/s at the operator's request (the
 * 11-28 single trip was speed-bound: 12 cells x 700 mm / 120 mm/s = 70 s, which
 * is the time that was measured).  240 mm/s is ~71 rpm at the wheel.
 * ASSUMPTION / 待实测: the loaded duty this needs.  The only loaded data point
 * (2026-11-17, weak pack) was ~0.1 rpm per PWM count, which would put 71 rpm
 * near 85 % duty - so a weak pack WILL NOT reach it, and the PID will simply
 * saturate at whatever the pack gives.  WP0 (bench current / slip / braking
 * table) is the measurement that confirms or lowers this number.
 *
 * Because 240 mm/s is no longer "slow enough to stop anywhere", three limits
 * now shape the speed instead of one constant (all of them 待实测):
 *   - PATH_DECEL_MM_S2: the speed is reduced to sqrt(2 a d) on the approach to
 *     a FINAL point, so the car stops at it instead of overshooting by ~100 mm;
 *   - PATH_ACCEL_MM_S2: the commanded speed rises at most this fast (rate
 *     limiter in path_track_step_rate), so a 0 -> 240 step does not spin the
 *     wheels and smear the odometry;
 *   - PATH_WHEEL_MAX_MM_S: if the outer wheel of a turn would exceed it, v and
 *     w are scaled down TOGETHER, i.e. the curvature is kept and the car slows
 *     down on the same arc instead of being pushed off it. */
#ifndef PATH_V_MAX_MM_S   /* host experiments may override with -D */
#define PATH_V_MAX_MM_S     288.0f   /* default cruise speed, mm/s           */
#endif
#define PATH_V_MIN_MM_S      40.0f   /* slowest forward speed while turning   */
#define PATH_KP_HEADING       2.0f   /* (deg/s) per deg of heading error      */
#define PATH_W_MAX_DPS       90.0f   /* yaw rate clamp                        */
#define PATH_ARRIVE_MM       30.0f   /* waypoint considered reached           */
#define PATH_TURN_ONLY_DEG   45.0f   /* turn in place above this error        */
#define PATH_DECEL_MM_S2    300.0f   /* ASSUMPTION 待实测: planned braking     */
#define PATH_ACCEL_MM_S2    400.0f   /* ASSUMPTION 待实测: speed ramp-up       */
#define PATH_WHEEL_MAX_MM_S 360.0f   /* per-wheel ceiling, mm/s               */

/* ---- runtime cruise speed (2026-12-08, for speed tests) --------------------
 * PATH_V_MAX_MM_S is the boot value.  The Bluetooth command "V <mm/s>" (and the
 * web page's speed box) changes it while the firmware runs, so a speed test does
 * not need a rebuild.  Not saved: every reset is back to PATH_V_MAX_MM_S.
 * Range: below 60 mm/s the wheels sit in the motor dead band; above the
 * per-wheel ceiling the tracker would scale every command back down anyway.
 * Every consumer of the cruise speed (tracking law, smoothed-path caps, the
 * brake test) reads path_get_v_max(), so one value governs the whole car. */
#define PATH_V_SET_MIN_MM_S   60.0f
#define PATH_V_SET_MAX_MM_S   PATH_WHEEL_MAX_MM_S
/* Clamps into [PATH_V_SET_MIN_MM_S, PATH_V_SET_MAX_MM_S]; returns the value set. */
float path_set_v_max(float v_mm_s);
float path_get_v_max(void);

/* ---- pursuit mode (PATH_FLAG_PURSUIT waypoints, the continuous planner) ---- *
 * A pursuit point is a pass-through point of a dense, smoothed path: it is
 * "reached" as soon as it is within PATH_LOOKAHEAD_MM, so the point the
 * controller steers at is always ~one lookahead ahead of the car - this is pure
 * pursuit with the path stored in Q_Path rather than inside the controller.
 * The steering law is the pure-pursuit arc  kappa = 2 sin(alpha) / d  through
 * that point, and the car turns while rolling; only an error above
 * PATH_PIVOT_DEG (start facing the wrong way, dead-end U-turn) pivots in place.
 * PATH_A_LAT_MM_S2 caps the speed on tight arcs (v <= sqrt(a / kappa)). */
#define PATH_LOOKAHEAD_MM   150.0f   /* carrot distance, 待整定                */
#define PATH_PIVOT_DEG       60.0f   /* pursuit: pivot in place above this     */
#define PATH_SLOW_TURN_DEG   90.0f   /* reduce pivot yaw rate on turns over 90° */
#define PATH_SLOW_TURN_SCALE  0.5f   /* slow high-angle pivots to half speed   */
#define PATH_A_LAT_MM_S2    250.0f   /* ASSUMPTION 待实测: lateral accel limit */

/* Control period the rate limiter integrates over (the PID task's period). */
#define PATH_DT_S             0.010f

typedef struct
{
  int16_t  x_mm;      /* + right                                     */
  int16_t  y_mm;      /* + forward                                   */
  uint8_t  flags;     /* PATH_FLAG_*                                 */
  uint8_t  v_cap;     /* speed cap, PATH_VCAP_UNIT_MM_S per count;
                       * 0 = no cap (every producer before 12-06)    */
  uint16_t index;     /* sequence number, for logs                   */
} path_point_t;

/* Final waypoint of a path: the PID task stops the car on reaching it. */
#define PATH_FLAG_FINAL   0x01U
/* Pass-through point of a smoothed path: lookahead arrival + pursuit law. */
#define PATH_FLAG_PURSUIT 0x02U

/* v_cap encoding: 2 mm/s per count, 1..255 = 2..510 mm/s. */
#define PATH_VCAP_UNIT_MM_S  2.0f
uint8_t path_vcap_encode(float v_mm_s);
float   path_vcap_decode(uint8_t v_cap);   /* 0 -> PATH_V_MAX_MM_S */

_Static_assert(sizeof(path_point_t) == 8U, "Q_Path message must stay 8 bytes");

typedef struct
{
  uint32_t generated;      /* waypoints produced                            */
  uint32_t reached;        /* waypoints consumed by the controller          */
  uint32_t finished;       /* paths completed                               */
  uint32_t put_timeouts;   /* Q_Path full for longer than the put timeout    */
  uint32_t aborted;        /* STOP commands that cleared a path             */
} path_stats_t;

/* Fill `out` with waypoints from (x0,y0) to (x1,y1), at most `max_points`.
 * Returns the number written (0 if the target is the start point), or a negative
 * value if it does not fit.  The last point is the exact target and carries
 * PATH_FLAG_FINAL. */
int path_generate_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                       path_point_t *out, uint16_t max_points);

/* Axis-aligned ("Manhattan") path: first the whole y leg, then the whole x leg.
 *
 * WHY THIS EXISTS: the acceptance trials are three arms of a cross-shaped
 * maze whose corridors run along the world axes (Block 4.5 Part 2, slide 3):
 * the car must drive straight up the +y corridor, THEN turn 90 degrees, THEN
 * drive up the +x/-x corridor.  A straight line to the same target would make
 * the car turn first and drive diagonally, which is not the demonstration the
 * marking scheme asks for.
 *
 *   leg 1: (x0,y0) -> (x0,y1)   along +y / -y   (no turn needed at the start)
 *   leg 2: (x0,y1) -> (x1,y1)   along +x / -x   (one 90 degree turn at the corner)
 *
 * The corner (x0,y1) is emitted exactly once, as the last point of leg 1.  The
 * controller turns in place there because the bearing to the first point of
 * leg 2 is 90 degrees away from the current heading (PATH_TURN_ONLY_DEG).
 *
 * A pure axial target degenerates to a single leg, so the (0, 1400) trial
 * produces exactly the same waypoints as path_generate_line().
 * Return codes are the same as path_generate_line(). */
int path_generate_manhattan(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                            path_point_t *out, uint16_t max_points);

/* Tracking law: given the pose and the active waypoint, produce wheel RPM
 * targets.  Pure function, no state, no hardware.
 *   - plain waypoint  : heading P + cos schedule, pivot above PATH_TURN_ONLY_DEG
 *   - PURSUIT waypoint: pure-pursuit arc, pivot only above PATH_PIVOT_DEG
 *   - both            : v_cap, FINAL approach braking, wheel-ceiling scaling. */
void path_track_step(const pose_t *pose, const path_point_t *wp,
                     int16_t *rpm_left, int16_t *rpm_right);

/* The same law as (v, w) instead of wheel RPM, for tests and the simulator. */
void path_track_cmd(const pose_t *pose, const path_point_t *wp,
                    float *v_mm_s, float *w_dps);

/* Stateful wrapper used by the PID task: identical law, plus the speed ramp
 * (PATH_ACCEL_MM_S2 over PATH_DT_S).  Braking is never rate-limited.  When the
 * ramp holds v back, w is scaled by the same factor so the arc is kept.
 * path_tracker_reset() must be called whenever the motors are stopped. */
typedef struct
{
  float    v_prev_mm_s;
  uint32_t pivot_holds;   /* cycles a pivot waited for the car to slow down */
} path_tracker_t;

/* A pivot (v = 0, yaw only) that needs MORE than PATH_PIVOT_STOP_DEG of turn
 * (a near U-turn) is not started while the measured speed is above
 * PATH_PIVOT_ENTRY_MM_S: the tracker commands a stop first.  Smaller pivots
 * start immediately.  See path_track_step_rate(). */
#define PATH_PIVOT_ENTRY_MM_S  40.0f
#define PATH_PIVOT_STOP_DEG   120.0f

void path_tracker_reset(path_tracker_t *t);
void path_track_step_rate(path_tracker_t *t, const pose_t *pose,
                          const path_point_t *wp,
                          int16_t *rpm_left, int16_t *rpm_right);

/* 1 if the waypoint is reached: within PATH_ARRIVE_MM for plain and FINAL
 * points; within PATH_LOOKAHEAD_MM - or already behind the car and within two
 * lookaheads - for non-final PURSUIT points. */
uint8_t path_arrived(const pose_t *pose, const path_point_t *wp);

/* 1 if this waypoint ends the path. */
uint8_t path_is_final(const path_point_t *wp);

/* Stats bookkeeping.  Small counters advanced by the tasks that own the
 * respective events, so the 1 Hz line does not have to know about them. */
void path_note_generated(uint32_t count);
void path_note_reached(void);
void path_note_finished(void);
void path_note_put_timeout(void);
void path_note_aborted(void);

/* The last planned leg, for the PC dashboard's planned-path display.  The
 * queue is consumed as the car drives, so a queue snapshot would shrink; the
 * producer records the whole leg before pushing it.  Points are in the pose
 * frame (mm), the same frame as the telemetry pose. */
void path_note_plan(const path_point_t *pts, uint16_t n);
uint16_t path_last_plan(path_point_t *out, uint16_t capacity);

void path_get_stats(path_stats_t *out);

#endif /* PATH_H */
