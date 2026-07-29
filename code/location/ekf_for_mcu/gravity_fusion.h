/**********************************************************************************************************************
 * \file gravity_fusion.h
 * \brief 四元数姿态观测融合 -- 量力 + yaw_pred 构成观测四元数, 旋转矢量差作为创新
 *
 * 核心: q_meas = quat(roll_accel, pitch_accel, yaw_pred)
 *       q_err  = q_pred^(-1) * q_meas   (预测→观测的四元数差)
 *       y(3)   = 2 * q_err.vec          (旋转矢量创新, 小角度近似)
 *       H      = [I_3 | 0_3x12]         (直接观测 δθ, 无条件数问题)
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_GRAVITY_FUSION_H_
#define EKF2_GRAVITY_FUSION_H_

#include "ekf.h"

namespace ekf2
{

inline bool fuseGravity(Ekf& ekf, const Vec3& accel_body)
{
    /* 1. 从比力量测 roll/pitch, 保留当前 yaw */
    float gx = -accel_body(0), gy = -accel_body(1), gz = -accel_body(2);
    float gn = sqrtf(gx*gx + gy*gy + gz*gz + 1e-10f);
    float roll_meas  = atan2f(gy, gz);
    float pitch_meas = -asinf(gx / gn);
    float yaw_pred   = ekf.eulerYaw();

    /* 2. 构造观测四元数 q_meas = qz(yaw) * qy(pitch) * qx(roll) */
    float cr=cosf(roll_meas*0.5f), sr=sinf(roll_meas*0.5f);
    float cp=cosf(pitch_meas*0.5f), sp=sinf(pitch_meas*0.5f);
    float cy=cosf(yaw_pred*0.5f),   sy=sinf(yaw_pred*0.5f);
    float qm_w = cr*cp*cy + sr*sp*sy;
    float qm_x = sr*cp*cy - cr*sp*sy;
    float qm_y = cr*sp*cy + sr*cp*sy;
    float qm_z = cr*cp*sy - sr*sp*cy;

    /* 3. 四元数差: q_err = q_pred^(-1) * q_meas  (q_pred^* = conjugate) */
    float qp_w=ekf.nominal.q(0), qp_x=ekf.nominal.q(1), qp_y=ekf.nominal.q(2), qp_z=ekf.nominal.q(3);
    float qe_w = qp_w*qm_w + qp_x*qm_x + qp_y*qm_y + qp_z*qm_z;
    float qe_x = qp_w*qm_x - qp_x*qm_w - qp_y*qm_z + qp_z*qm_y;
    float qe_y = qp_w*qm_y + qp_x*qm_z - qp_y*qm_w - qp_z*qm_x;
    float qe_z = qp_w*qm_z - qp_x*qm_y + qp_y*qm_x - qp_z*qm_w;

    /* 4. 双倍覆盖修正: 确保 q_err.w >= 0 (取最短路径) */
    if (qe_w < 0.0f) { qe_w=-qe_w; qe_x=-qe_x; qe_y=-qe_y; qe_z=-qe_z; }
    if (qe_w > 1.0f) qe_w = 1.0f;

    /* 5. 旋转矢量创新: y = 2 * [qe_x, qe_y, qe_z] (小角度近似, qe_w≈1) */
    Vec3 y; y(0)=2.0f*qe_x; y(1)=2.0f*qe_y; y(2)=2.0f*qe_z;
    Vec3 h; h.setZero();  // 预测量: δθ=0 (当前标称无误差)

    /* 6. H = [I_3 | 0_3x12] — 直接观测 δθ */
    MatMN<3> H; H.setZero();
    H(0,ErrState::DTHX)=1.0f; H(1,ErrState::DTHY)=1.0f; H(2,ErrState::DTHZ)=1.0f;

    /* 7. R = sigma_angle^2 * I_3. 创新 y 单位是 rad, R 也必须是 rad^2.
     *    比力噪声(m/s^2) -> 等效角度噪声(rad): sigma_angle = sigma_accel / g */
    T sigma_angle = ekf.accel_noise.getSigma() / GRAVITY_MSS;
    if (sigma_angle < 0.0005f) sigma_angle = 0.0005f;  // 底限 ~0.03 deg
    T r = sigma_angle * sigma_angle;
    Mat3 R; R.setZero(); R(0,0)=r; R(1,1)=r; R(2,2)=r;

    /* 8. 融合 */
    bool ok = ekf.fuseInnovation<3>(y, h, H, R, ekf.ctrl.gate_gravity);


    return ok;
}

} // namespace ekf2
#endif /* EKF2_GRAVITY_FUSION_H_ */
