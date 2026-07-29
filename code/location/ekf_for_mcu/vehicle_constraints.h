/**********************************************************************************************************************
 * \file vehicle_constraints.h
 * \brief 车辆运动学约束 (ZUPT / ZARU / 重力融合)
 *
 * 通过静止检测触发零速约束(ZUPT)和零角速率约束(ZARU), 辅助EKF估计.
 *********************************************************************************************************************/

#ifndef EKF2_VEHICLE_CONSTRAINTS_H_
#define EKF2_VEHICLE_CONSTRAINTS_H_

#include "ekf.h"
#include "gravity_fusion.h"
#include <math.h>

namespace ekf2
{

static constexpr float ZUPT_NOISE_BASE = 0.01f;
static constexpr float ZARU_NOISE      = 0.0005f;

/** 零速约束: z=0, h=v, H=[I|0] (位置误差不参与) */
inline bool fuseZeroVelocity(Ekf& ekf, float noise)
{
    Vec3 z; z.setZero(); Vec3 h = ekf.nominal.v;
    MatMN<3> H; H.setZero();
    H(0,ErrState::DVN)=1; H(1,ErrState::DVE)=1; H(2,ErrState::DVD)=1;
    Mat3 R; R.setZero(); T r=noise*noise; R(0,0)=r; R(1,1)=r; R(2,2)=r;
    return ekf.fuseInnovation<3>(z, h, H, R, ekf.ctrl.gate_zupt);
}

/** 零角速率约束: z=raw_gyro(静止时=真零偏), h=gb, H=[0|0|0|I|0] */
inline bool fuseZeroAngularRate(Ekf& ekf, float noise)
{
    Vec3 z(ekf.gyro_rate_last[0], ekf.gyro_rate_last[1], ekf.gyro_rate_last[2]);
    Vec3 h = ekf.nominal.gb;
    MatMN<3> H; H.setZero();
    H(0,ErrState::DGBX)=1; H(1,ErrState::DGBY)=1; H(2,ErrState::DGBZ)=1;
    Mat3 R; R.setZero(); T r=noise*noise; R(0,0)=r; R(1,1)=r; R(2,2)=r;
    return ekf.fuseInnovation<3>(z, h, H, R, ekf.ctrl.gate_zarut);
}

/** 综合应用车辆运动学约束 */
inline void applyVehicleConstraints(Ekf& ekf, const Vec3& accel_body, float dt)
{
    int level = ekf.still_det.update(ekf.gyro_norm_last, ekf.accel_norm_last, dt);
    if(level == 0) return;

    { float a[3]={accel_body(0),accel_body(1),accel_body(2)}; ekf.accel_noise.update(a,dt); }

    if(level >= 2){ ekf.ctrl.gate_gravity.reset(); ekf.ctrl.gate_vel.reset(); }

    fuseGravity(ekf, accel_body);

    if(level >= 2){
        float vn = sqrtf(ekf.nominal.v(0)*ekf.nominal.v(0)
                       + ekf.nominal.v(1)*ekf.nominal.v(1)
                       + ekf.nominal.v(2)*ekf.nominal.v(2));
        float zn = ZUPT_NOISE_BASE + vn * 0.01f;
        if(zn > 0.5f) zn = 0.5f;
        fuseZeroVelocity(ekf, zn);
        fuseZeroAngularRate(ekf, ZARU_NOISE);
    }
}

} // namespace ekf2
#endif
