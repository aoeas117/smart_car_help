/**********************************************************************************************************************
 * \file mag_fusion.h
 * \brief 3维磁力计矢量融合 — 参考 PX4 mag_fusion.cpp
 *
 *  观测方程:  z = 标定后的磁力计读数 (载体坐标系) [uT]
 *  预测方程:  h = R(q)^T . mag_NED
 *  雅可比:    H = [[h]x | 0_{3x3} | 0_{3x3} | 0_{3x3} | 0_{3x3}]  (3x15)
 *
 *  全状态 EKF 的关键区别:
 *    H = [h]x 不是旋转矩阵, delta_theta 精度足够, 无需四元数修正.
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_MAG_FUSION_H_
#define EKF2_MAG_FUSION_H_

#include "ekf.h"
#include "mag_control.h"

namespace ekf2
{

/** 磁力计融合: z=标定磁力计值, h=R(q)^T·mag_NED, H=[[h]x|0_{3x12}] */
inline bool fuseMag(Ekf& ekf, const MagSample& mag)
{
    if (!(ekf.params.fusion_mask & FUSE_MAG)) return false;
    if (mag.quality == Quality::FAULT)        return false;

    // ---- 姿态检查 (复用 Ekf 内置欧拉角计算) ----
    if (!magInclinationOk(ekf.eulerRoll(), ekf.eulerPitch())) return false;

    // ---- 观测向量: z = 标定后的磁力计读数 ----
    Vec3 z(mag.data.field_ga[0], mag.data.field_ga[1], mag.data.field_ga[2]);
    ekf.calib.mag.correct(z);

    // ---- 预测:  h = R(q)^T . mag_NED ----
    Vec3 mag_ref = ekf.earthMagField();
    Dcm  Rq = ekf.getQuat().to_dcm();
    Vec3 h = Rq.transpose() * mag_ref;

    // ---- 雅可比:  H = [[h]x | 0_{3x12}]
    //     [h]x = [[  0, -hz,  hy],
    //             [ hz,   0, -hx],
    //             [-hy,  hx,   0]]
    //
    //   取 偏h/偏(delta_theta) 的精确式 — 无需近似
    MatMN<3> H;
    H.setZero();
    H(0, ErrState::DTHY) = -h(2);   H(0, ErrState::DTHZ) =  h(1);
    H(1, ErrState::DTHX) =  h(2);   H(1, ErrState::DTHZ) = -h(0);
    H(2, ErrState::DTHX) = -h(1);   H(2, ErrState::DTHY) =  h(0);

    // ---- 观测噪声 ----
    T r_xy = ekf.params.sensor.mag_xy * ekf.params.sensor.mag_xy;
    T r_z  = ekf.params.sensor.mag_z  * ekf.params.sensor.mag_z;
    Mat3 R;
    R.setZero();
    R(0,0) = r_xy;  R(1,1) = r_xy;  R(2,2) = r_z;

    bool accepted = ekf.fuseInnovation<3>(z, h, H, R, ekf.ctrl.gate_mag);

    if (accepted) ekf.ctrl.sensor.clearFault(ekf.ctrl.sensor.mag);
    else          ekf.ctrl.sensor.recordFault(ekf.ctrl.sensor.mag);

    return accepted;
}

} // namespace ekf2

#endif /* EKF2_MAG_FUSION_H_ */
