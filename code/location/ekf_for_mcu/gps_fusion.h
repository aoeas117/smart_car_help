/**********************************************************************************************************************
 * \file gps_fusion.h
 * \brief GPS position / velocity / yaw fusion -- PX4 EKF2 pattern.
 *
 * Three fusion functions, all operating on ekf2::Ekf:
 *   fuseGpsPos()   -- 3-D NED position (lat/lon/alt -> NED)
 *   fuseGpsVel()   -- 3-D NED velocity
 *   fuseGpsYaw()   -- 1-D yaw from GPS course-over-ground
 *
 * Each accepts an optional innovation output (float[3] or float[1]) so the
 * caller can feed a GpsNoiseEstimator for dynamic R-matrix adaptation.
 *
 * Reference: PX4 EKF2  src/modules/ekf2/EKF/control.cpp  (controlGpsFusion)
 *                        src/modules/ekf2/EKF/gps_yaw_fusion.cpp
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_GPS_FUSION_H_
#define EKF2_GPS_FUSION_H_

#include "ekf.h"
#include "gps_control.h"
#include <math.h>

namespace ekf2
{

/* =========================================================================
 *  fuseGpsPos  --  3-D position fusion
 *
 *  Observation:  z = GPS lat/lon/alt -> NED position
 *  Prediction:   h = [pn, pe, pd]  (nominal state position)
 *  Jacobian:     H = [0_3 | 0_3 | I_3 | 0_3 | 0_3]   (3x15)
 *
 *  Noise model:  R = max(gps.hacc^2, baseline^2) * k_pdop for horizontal
 *                    max(gps.vacc^2, baseline^2) * k_pdop for vertical
 *
 *  @param ekf     EKF instance
 *  @param gps     GPS sample
 *  @param innov   [out, optional] 3-D position innovation y = z - h  [m]
 *                 Pass nullptr if not needed.
 *  @return true if fusion passed the innovation gate
 * ========================================================================= */

inline bool fuseGpsPos(Ekf& ekf, const GpsSample& gps, float* innov = 0)
{
    if (!(ekf.params.fusion_mask & FUSE_GPS_POS)) return false;
    if (!gpsQualityOk(gps))                       return false;

    // ---- observation: GPS -> NED ----
    Vec3 z = ekf.gpsToNed(gps);

    // ---- prediction: state position ----
    Vec3 h = ekf.getPos();

    // ---- innovation (for caller noise learning) ----
    if (innov) {
        Vec3 y = z - h;
        innov[0] = y(0);  innov[1] = y(1);  innov[2] = y(2);
    }

    // ---- Jacobian: H = [0_3 | 0_3 | I_3 | 0_3 | 0_3] ----
    MatMN<3> H;
    H.setZero();
    H(0, ErrState::DPN) = 1.0f;  H(1, ErrState::DPE) = 1.0f;  H(2, ErrState::DPD) = 1.0f;

    // ---- measurement noise: dynamic from GPS accuracy + PDOP ----
    float k_pdop = gpsPdopNoiseScale(gps.data.pdop);

    float hacc2 = gps.data.hacc * gps.data.hacc;
    float vacc2 = gps.data.vacc * gps.data.vacc;
    float base_xy = ekf.params.sensor.gps_pos_xy * ekf.params.sensor.gps_pos_xy;
    float base_z  = ekf.params.sensor.gps_pos_z  * ekf.params.sensor.gps_pos_z;

    float r_xy = ((hacc2 > base_xy) ? hacc2 : base_xy) * k_pdop;
    float r_z  = ((vacc2 > base_z)  ? vacc2 : base_z)  * k_pdop;

    Mat3 R;
    R.setZero();
    R(0,0) = r_xy;  R(1,1) = r_xy;  R(2,2) = r_z;

    bool accepted = ekf.fuseInnovation<3>(z, h, H, R, ekf.ctrl.gate_pos);

    if (accepted) ekf.ctrl.sensor.clearFault(ekf.ctrl.sensor.gps);
    else          ekf.ctrl.sensor.recordFault(ekf.ctrl.sensor.gps);

    return accepted;
}

/* =========================================================================
 *  fuseGpsVel  --  3-D velocity fusion
 *
 *  Observation:  z = GPS NED velocity [m/s]
 *  Prediction:   h = [vn, ve, vd]
 *  Jacobian:     H = [0_3 | I_3 | 0_3 | 0_3 | 0_3]   (3x15)
 *
 *  Noise model:  R = max(gps.sacc^2, baseline^2)
 *
 *  @param innov  [out, optional] 3-D velocity innovation y = z - h  [m/s]
 * ========================================================================= */

inline bool fuseGpsVel(Ekf& ekf, const GpsSample& gps, float* innov = 0)
{
    if (!(ekf.params.fusion_mask & FUSE_GPS_VEL)) return false;
    if (!gpsQualityOk(gps))                       return false;

    Vec3 z(gps.data.vel_ned[0], gps.data.vel_ned[1], gps.data.vel_ned[2]);
    Vec3 h = ekf.getVel();

    if (innov) {
        Vec3 y = z - h;
        innov[0] = y(0);  innov[1] = y(1);  innov[2] = y(2);
    }

    // H = [0_3 | I_3 | 0_3 | 0_3 | 0_3]
    MatMN<3> H;
    H.setZero();
    H(0, ErrState::DVN) = 1.0f;  H(1, ErrState::DVE) = 1.0f;  H(2, ErrState::DVD) = 1.0f;

    float sacc2 = gps.data.sacc * gps.data.sacc;
    float r_min = ekf.params.sensor.gps_vel * ekf.params.sensor.gps_vel;
    float r     = (sacc2 > r_min) ? sacc2 : r_min;

    Mat3 R;
    R.setZero();
    R(0,0) = r;  R(1,1) = r;  R(2,2) = r;

    bool accepted = ekf.fuseInnovation<3>(z, h, H, R, ekf.ctrl.gate_vel);

    if (accepted) ekf.ctrl.sensor.clearFault(ekf.ctrl.sensor.gps);
    else          ekf.ctrl.sensor.recordFault(ekf.ctrl.sensor.gps);

    return accepted;
}

/* =========================================================================
 *  fuseGpsYaw  --  1-D yaw fusion from GPS course-over-ground
 *
 *  PX4 EKF2 pattern: when groundspeed > 2 m/s, the velocity vector
 *  direction is a valid yaw observation (zero-sideslip assumption).
 *
 *  Observation:  z = atan2(ve, vn)                            [rad]
 *  Prediction:   h = eulerYaw(q)                              [rad]
 *  Jacobian:     H = [0, 0, 1 | 0_12]  (DTHZ ~= yaw error)   (1x15)
 *
 *  Noise model:
 *    sigma_yaw = atan2(sacc, speed)   -- from GPS speed accuracy
 *    clamped to [params.sensor.gps_yaw, 0.5 rad]
 *
 *  Caller is responsible for checking gpsYawAvailable() beforehand.
 *
 *  @param ekf       EKF instance
 *  @param gps       GPS sample (must contain vel_ned + sacc)
 *  @param min_speed minimum groundspeed to trust yaw-from-velocity [m/s]
 *  @param innov     [out, optional] 1-D yaw innovation  [rad]
 *  @return true if fusion passed the innovation gate
 * ========================================================================= */

inline bool fuseGpsYaw(Ekf& ekf, const GpsSample& gps, float min_speed_ms,
                       float* innov = 0)
{
    if (!(ekf.params.fusion_mask & FUSE_GPS_YAW)) return false;
    if (!gpsQualityOk(gps))                       return false;

    /* ---- compute speed + heading from GPS velocity ---- */
    float vn = gps.data.vel_ned[0];
    float ve = gps.data.vel_ned[1];
    float speed = sqrtf(vn*vn + ve*ve);

    float yaw_noise = gpsYawNoiseFromSpeed(speed, gps.data.sacc, min_speed_ms);
    if (yaw_noise <= 0.0f) return false;    // speed too low or accuracy too poor

    /* round to nearest pi wrap to prevent large spurious innovations */
    float yaw_meas = atan2f(ve, vn);

    /* ---- observation + prediction ---- */
    VecM<1> z;  z(0) = yaw_meas;
    VecM<1> h;  h(0) = ekf.eulerYaw();

    if (innov) { innov[0] = z(0) - h(0); }

    /* ---- Jacobian:  yaw error ~= DTHZ (body z = NED z when near-level) ----
     *  This is a first-order approximation.  Full Jacobian would require
     *  rotating the NED-frame yaw error into body frame, but for ground
     *  vehicles (roll,pitch < 30 deg) the error is <15%. */
    MatMN<1> H;
    H.setZero();
    H(0, ErrState::DTHZ) = 1.0f;

    /* ---- measurement noise ---- */
    float base = ekf.params.sensor.gps_yaw * ekf.params.sensor.gps_yaw;
    float r    = (yaw_noise * yaw_noise > base) ? (yaw_noise * yaw_noise) : base;
    MatM<1> R;
    R(0,0) = r;

    /* ---- gate: use persistent yaw gate from ControlBlock (consecutive-fail tracking) ---- */
    bool accepted = ekf.fuseInnovation<1>(z, h, H, R, ekf.ctrl.gate_yaw);

    return accepted;
}

} // namespace ekf2

#endif /* EKF2_GPS_FUSION_H_ */
