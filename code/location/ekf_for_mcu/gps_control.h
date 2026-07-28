/**********************************************************************************************************************
 * \file gps_control.h
 * \brief GPS quality control -- graded checks, PDOP scaling, yaw-from-velocity gating.
 *
 * PX4 ref:  src/modules/ekf2/EKF/gps_control.cpp
 *           src/modules/ekf2/EKF/gps_yaw_fusion.cpp
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_GPS_CONTROL_H_
#define EKF2_GPS_CONTROL_H_

#include "estimator_interface.h"
#include <math.h>

namespace ekf2
{

/* =========================================================================
 * 1.  GPS quality grade  (0=reject, 1=3D, 2=DGNSS, 3=RTK-float, 4=RTK-fixed)
 * ========================================================================= */

typedef enum {
    GPS_QUALITY_REJECT   = 0,     // do not use
    GPS_QUALITY_3D       = 1,     // standard 3-D fix
    GPS_QUALITY_DGNSS    = 2,     // SBAS / differential
    GPS_QUALITY_RTK_FLOAT= 3,     // RTK float
    GPS_QUALITY_RTK_FIXED= 4,     // RTK fixed
} gps_quality_grade_t;

/** Graded GPS quality check.
 *
 *  Returns a quality grade 0-4.  A return of 0 means the sample should be
 *  rejected entirely.  Grades 1-4 allow the fusion logic to adapt the
 *  innovation gate and noise floor accordingly (tighter for RTK, looser
 *  for plain 3-D).
 *
 *  Checks performed:
 *    - fix_type >= 3        (need 3-D lock)
 *    - num_sats >= 5
 *    - pdop < 10.0
 *    - hacc  < 50.0 m       (horizontal accuracy bound)
 *    - vacc  < 100.0 m      (vertical accuracy bound)
 */
inline gps_quality_grade_t gpsQualityGrade(const GpsSample& gps)
{
    if (gps.quality == Quality::FAULT)            return GPS_QUALITY_REJECT;
    if (gps.data.fix_type < 3)                     return GPS_QUALITY_REJECT;
    if (gps.data.num_sats < 5)                     return GPS_QUALITY_REJECT;
    if (gps.data.pdop > 10.0f)                     return GPS_QUALITY_REJECT;
    if (gps.data.hacc > 50.0f)                     return GPS_QUALITY_REJECT;
    if (gps.data.vacc > 100.0f)                    return GPS_QUALITY_REJECT;

    /* RTK checks */
    if (gps.data.fix_type == 5)                    return GPS_QUALITY_RTK_FIXED;
    if (gps.data.fix_type == 4)                    return GPS_QUALITY_RTK_FLOAT;

    /* Differential / SBAS:  hacc < 1.0m, and DGNSS fix type usually maps to
     * fix_type==3 with sub-meter accuracy */
    if (gps.data.hacc < 1.0f && gps.data.num_sats >= 8)
                                                   return GPS_QUALITY_DGNSS;

    return GPS_QUALITY_3D;
}

/* Backward-compatible boolean check. */
inline bool gpsQualityOk(const GpsSample& gps)
{
    return gpsQualityGrade(gps) >= GPS_QUALITY_3D;
}

/* =========================================================================
 * 2.  PDOP-based noise scaling  ( PX4 _gps_pos_noise * pdop_scaler )
 *
 *  PDOP is a unitless dilution-of-precision factor.  When PDOP is high
 *  (>2.0), the effective position noise grows roughly linearly with it.
 *  We compute a scaling factor k_pdop >= 1.0 that inflates the R matrix
 *  for poor geometry.
 *
 *    k_pdop = max(1.0, pdop / 2.0)
 *
 *  Baseline PDOP of 2.0 corresponds to typical open-sky conditions.
 * ========================================================================= */

inline float gpsPdopNoiseScale(float pdop)
{
    if (pdop < 2.0f) return 1.0f;
    float k = pdop * 0.5f;           // pdop/2.0
    if (k > 5.0f) k = 5.0f;         // cap at 5x
    return k;
}

/* =========================================================================
 * 3.  GPS-yaw-from-velocity quality check
 *
 *  PX4 EKF2 uses GPS course-over-ground as a yaw observation when:
 *    - speed > min_vel_for_heading  (typically 2.0 m/s)
 *    - speed accuracy is reasonable (sacc < speed * 0.5)
 *
 *  The heading noise model (rad):
 *    sigma_yaw = atan2(sacc, speed)   ~= sacc / speed  (small-angle)
 *
 *  Returns the estimated 1-sigma yaw noise [rad] if valid, or a negative
 *  value if the yaw observation should be rejected.
 * ========================================================================= */

inline float gpsYawNoiseFromSpeed(float speed_ms, float sacc_ms, float min_speed)
{
    if (speed_ms < min_speed)   return -1.0f;
    if (sacc_ms > speed_ms * 0.5f) return -1.0f;   // speed accuracy too poor

    /* sigma_yaw = atan(sacc / speed),  small-angle: sacc/speed */
    float sigma = atan2f(sacc_ms, speed_ms);
    if (sigma > 0.5f) sigma = 0.5f;                 // cap ~30 deg
    return sigma;
}

/** Check if GPS-derived yaw is available.
 *  @return true if GPS speed + accuracy support yaw-from-velocity fusion. */
inline bool gpsYawAvailable(const GpsSample& gps, float min_speed_ms)
{
    return gpsYawNoiseFromSpeed(
        sqrtf(gps.data.vel_ned[0]*gps.data.vel_ned[0] +
              gps.data.vel_ned[1]*gps.data.vel_ned[1]),
        gps.data.sacc,
        min_speed_ms) > 0.0f;
}

} // namespace ekf2

#endif /* EKF2_GPS_CONTROL_H_ */
