/* -----------------------------------------------------------------------------
 * icp.h - scan-to-scan ICP, the pose correction brief section 5b names.
 *
 * WHY THIS FILE EXISTS
 * --------------------
 * The pose is dead reckoning: encoders + gyro integrated from power-up, never
 * corrected by what the LiDAR actually sees.  Over a 5x5 field that is enough
 * to arrive (measured twice), but the report cannot claim "ICP scan matching"
 * without it.  This module is the reference version from the course
 * simulation - point-to-point, nearest neighbour, 2D Kabsch closed form - with
 * the three embedded compromises the plan already committed to (D2):
 *
 *   1. NO SVD.  In 2D the optimal rigid rotation is closed form:
 *          theta = atan2( sum(cx*ry - cy*rx), sum(cx*rx + cy*ry) )
 *      so ten lines of C replace a matrix library.
 *   2. THE CLOUD IS DECIMATED.  The reference associates N x M points (360 x
 *      360 = 129 600 distance comparisons per iteration).  Taking every third
 *      valid bearing gives ~120 points, i.e. 1/9 of the work, and the plan
 *      budgets <3 ms per match.
 *   3. ITERATIONS ARE CAPPED at ICP_MAX_ITER with a 0.1 mm stop, because the
 *      reference's 100 iterations at 1e-4 are a desktop luxury.
 *
 * WHAT IT MATCHES
 * ---------------
 * Two clouds, BOTH IN THE SENSOR FRAME: `ref` is the previous scan as it was
 * seen from the previous pose, `cur` is the current scan from the current pose.
 * The transform returned maps `cur` onto `ref`:
 *
 *      p_ref  ~=  R(dtheta) * p_cur + (dx, dy)
 *
 * and by construction that IS the robot's motion between the two scans,
 * expressed in the previous body frame: (dx,dy) is where the new sensor origin
 * is, dtheta is how much the body turned.  The caller compares that with the
 * odometry delta over the same interval; icp_fuse_pose() does the comparison
 * with the plan's alpha / limits / snap rules.
 *
 * WHAT IT IS NOT: scan-to-map.  It matches two scans, so it cannot correct a
 * pose when the two scans share no geometry (a featureless corridor) - it
 * returns a rejection instead, which is the honest answer.  Matching against
 * the OGM is a later refinement, not this prototype.
 *
 * INTEGRATION STATUS (honest): the module is host-tested but is NOT yet called
 * from the Pose task.  Wiring it in needs a second scan buffer and a 100 ms
 * trigger in the LiDAR task, and that must be measured on the board first
 * (R12: >3 ms or a deeper Q_Lidar is the abort condition).  Until then the
 * firmware pose is still pure dead reckoning.
 * -------------------------------------------------------------------------- */

#ifndef ICP_H
#define ICP_H

#include <stdint.h>

/* Cloud size: every third of 360 bearings. */
#define ICP_MAX_POINTS          120U

/* Iteration budget and convergence. */
#define ICP_MAX_ITER            8U
#define ICP_CONVERGE_MM         0.1f

/* A pair of points farther apart than this is not the same feature.  At
 * 120 mm/s and a 100 ms scan the robot moves 12 mm between scans, so 500 mm is
 * already a very permissive gate; it exists to keep a bad initial guess from
 * pulling the solution. */
#define ICP_ASSOC_MAX_MM        500.0f

/* Fusion rules, straight from the plan (section 5.1). */
#define ICP_MIN_POINTS          50U      /* n >= 50 points               */
#define ICP_MAX_RMSE_MM         50.0f    /* RMSE <= 5 cm                 */
#define ICP_MAX_CORR_MM         200.0f   /* correction <= 20 cm          */
#define ICP_MAX_CORR_DEG        20.0f    /* correction <= 20 deg         */
#define ICP_SNAP_MM             20.0f    /* below 2 cm ...               */
#define ICP_SNAP_DEG            2.0f     /* ... and 2 deg: absorb it     */
#define ICP_ALPHA               0.1f     /* otherwise move 10% of the way */

/* Points closer than this are the robot's own body (the same 150 mm the OGM
 * and the collision gate use). */
#define ICP_SELF_RANGE_MM       150U

typedef struct
{
  float x_mm;
  float y_mm;
} icp_point_t;

typedef enum
{
  ICP_OK = 0,
  ICP_REJECT_POINTS = 1,   /* fewer than 3 correspondences                    */
  ICP_REJECT_RMSE = 2,     /* did not converge to a tight fit                 */
  ICP_REJECT_DEGENERATE = 3, /* the cloud has no usable geometry (collinear?) */
  ICP_REJECT_CORR = 4,     /* the fit moves the pose further than the limit   */
  ICP_ERR_ARGUMENT = -1
} icp_status_t;

typedef struct
{
  float    dx_mm;        /* translation of the current origin, prev frame    */
  float    dy_mm;
  float    dtheta_deg;   /* body rotation, CCW positive                      */
  float    rmse_mm;      /* RMS correspondence distance at the end           */
  uint16_t points;       /* reference cloud size                             */
  uint16_t used;         /* correspondences used in the last iteration       */
  uint8_t  iters;
  uint8_t  converged;
  uint8_t  status;       /* icp_status_t                                     */
} icp_result_t;

typedef struct
{
  float x_mm;
  float y_mm;
  float theta_deg;
} icp_pose_t;

typedef enum
{
  ICP_FUSE_REJECT = 0,   /* keep the odometry pose as it is                 */
  ICP_FUSE_BLEND = 1,    /* move ICP_ALPHA of the way towards ICP           */
  ICP_FUSE_SNAP = 2      /* the difference is below the snap gate: take ICP */
} icp_fuse_t;

/* ========================================================================== */
/* Points                                                                     */
/* ========================================================================== */
/* Decimate one 360-bin scan into up to max_points points in the SENSOR frame
 * (+x right, +y forward, beam 0 forward; lidar_cw is the mounting handedness
 * maze.h documents).  Bins that are stale, have no return, or are inside
 * ICP_SELF_RANGE_MM are skipped.  Returns the number written. */
uint16_t icp_points_from_scan(const uint16_t *dist_mm, const uint32_t *age_ms,
                              const uint8_t *has_return, uint8_t lidar_cw,
                              icp_point_t *out, uint16_t max_points);

/* ========================================================================== */
/* Match                                                                      */
/* ========================================================================== */
/* Point-to-point ICP.  Both clouds must be non-empty; nothing is allocated.
 *
 * THE INITIAL GUESS IS PART OF THE CONTRACT, not a convenience.  Two scans are
 * 100 ms apart, and a 3-degree-deciphered cloud rotated by 5 degrees aliases
 * against the wall it just saw: with an identity seed the nearest neighbour
 * picks the WRONG sample and the iteration settles in a local minimum (the host
 * test reproduces it).  Real ICP for scan-to-scan therefore starts from the
 * odometry delta between the two scans, which is within a few millimetres and
 * a fraction of a degree of the truth; the matcher then only refines it.
 * Pass the odometry delta for (dx,dy,dtheta); pass zeros when the motion really
 * is known to be small.
 *
 * On success *out holds the transform (seed included) and ICP_OK; otherwise the
 * status says why, and the pose must be left alone. */
icp_status_t icp_match(const icp_point_t *ref, uint16_t ref_n,
                       const icp_point_t *cur, uint16_t cur_n,
                       float init_dx_mm, float init_dy_mm, float init_dtheta_deg,
                       icp_result_t *out);

/* ========================================================================== */
/* Fusion                                                                     */
/* ========================================================================== */
/* Decide what to do with an ICP pose, given the odometry pose for the same
 * moment and the ICP result's quality numbers.  Applies, in this order:
 *   used < 50 or rmse > 50 mm        -> REJECT
 *   |correction| > 200 mm / 20 deg   -> REJECT
 *   |correction| < 20 mm and 2 deg   -> SNAP (out = icp)
 *   otherwise                        -> BLEND (out = odom + alpha*(icp-odom))
 * `out` is written only for BLEND and SNAP.  Angles are wrapped to (-180,180]. */
icp_fuse_t icp_fuse_pose(const icp_pose_t *odom, const icp_pose_t *icp,
                         const icp_result_t *r, icp_pose_t *out);

/* Shortest signed difference a-b in degrees, wrapped to (-180, 180]. */
float icp_angle_diff_deg(float a_deg, float b_deg);

const char *icp_status_text(icp_status_t s);
const char *icp_fuse_text(icp_fuse_t f);

#endif /* ICP_H */
