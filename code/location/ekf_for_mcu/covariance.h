/**********************************************************************************************************************
 * \file covariance.h
 * \brief EKF2 预测步骤数学 -- 误差状态协方差 Phi 和 Q 矩阵
 *
 * 对应 PX4 `covariance.cpp`，实现误差状态协方差传播：
 *
 *   propagateNominal()  -- 名义状态全惯性传播
 *   computePhi()        -- 误差状态转移矩阵 Phi (15x15)
 *   computeQ()          -- 过程噪声协方差 Q (15x15)
 *
 * 误差状态 dx = [dth(3), dv(3), dp(3), dgb(3), dab(3)] (15 维)。
 * 名义状态单独存储 (q + v + p + gb + ab)。
 *
 * 参考:  PX4 EKF2  src/modules/ekf2/EKF/covariance.cpp
 *         "Quaternion Kinematics for the Error-State Kalman Filter"
 *         J. Sola, 2017  (第4.3-第4.5章)
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_COVARIANCE_H_
#define EKF2_COVARIANCE_H_

#include "estimator_interface.h"
#include "matrix_for_mcu.hpp"

namespace ekf2
{

/* =========================================================================
 *  固定维度类型别名
 * ========================================================================= */

using T     = float;
using MatNN = matrix::SquareMatrix<T, N_ERR>;
using VecN  = matrix::Vector<T, N_ERR>;
using Vec3  = matrix::Vector3<T>;
using Quat  = matrix::Quaternion<T>;
using Dcm   = matrix::Dcm<T>;

/* =========================================================================
 *  名义状态 -- 全惯性运动学传播
 * ========================================================================= */

struct NominalState {
    Quat  q;                // 姿态四元数 (Hamilton: w,x,y,z)
    Vec3  v;                // 速度 NED [m/s]
    Vec3  p;                // 位置 NED [m]
    Vec3  gb;               // 陀螺仪零偏 [rad/s]
    Vec3  ab;               // 加速度计零偏 [m/s^2]
};

/* =========================================================================
 *  1. propagateNominal  --  名义状态传播
 *
 *      q'  = q (*) exp(w^.dt/2)               指数映射 (精确角度增量)
 *      v'  = v + R(q).dv + g.dt               加速度 -> 速度
 *      p'  = p + v.dt + 1/2.(R(q).dv).dt^2    梯形积分位置
 *      gb', ab' 不变                           零偏仅由过程噪声 Q 建模
 *
 *      w^ = dth/dt - gb                        去零偏后的角速度
 *      注意 dv 已由调用方完成零偏补偿
 * ========================================================================= */

inline void propagateNominal(
    NominalState& s,             // [in/out] 名义状态
    const T       da[3],         // 去零偏的角度增量 [rad]  机体系
    const T       dv[3],         // 去零偏的速度增量 [m/s]  机体系
    float          dt             // 时间步长 [s]
) {
    // =================================================================
    //  四元数更新:  q' = q (*) exp(phi/2)   其中 phi = da
    // =================================================================

    T px = 0.5f * da[0], py = 0.5f * da[1], pz = 0.5f * da[2];
    T psq = px*px + py*py + pz*pz;

    T dqw, dqx, dqy, dqz;
    if (psq < T(1e-16)) {
        // Taylor 近似:  cos(eps)~=1, sin(eps)/eps~=1  ->  dq ~= [1, p]
        dqw = 1.0f;   dqx = px;   dqy = py;   dqz = pz;
    } else {
        T pn = sqrtf(psq);
        T s  = sinf(pn) / pn;
        dqw = cosf(pn);
        dqx = s * px;   dqy = s * py;   dqz = s * pz;
    }

    // Hamilton 乘积:  q' = q (*) dq
    T qw = s.q(0), qx = s.q(1), qy = s.q(2), qz = s.q(3);
    s.q(0) = qw*dqw - qx*dqx - qy*dqy - qz*dqz;
    s.q(1) = qw*dqx + qx*dqw + qy*dqz - qz*dqy;
    s.q(2) = qw*dqy - qx*dqz + qy*dqw + qz*dqx;
    s.q(3) = qw*dqz + qx*dqy - qy*dqx + qz*dqw;

    // 归一化 (防止数值漂移)
    T qn = sqrtf(s.q(0)*s.q(0) + s.q(1)*s.q(1) + s.q(2)*s.q(2) + s.q(3)*s.q(3));
    if (qn > 1e-10f) { s.q(0)/=qn; s.q(1)/=qn; s.q(2)/=qn; s.q(3)/=qn; }

    // =================================================================
    //  旋转矩阵 (展开 DCM，避免构造临时对象)
    // =================================================================

    qw=s.q(0); qx=s.q(1); qy=s.q(2); qz=s.q(3);
    T R00 = qw*qw+qx*qx-qy*qy-qz*qz,  R01 = T(2)*(qx*qy - qw*qz),  R02 = T(2)*(qx*qz + qw*qy);
    T R10 = T(2)*(qx*qy + qw*qz),      R11 = qw*qw-qx*qx+qy*qy-qz*qz, R12 = T(2)*(qy*qz - qw*qx);
    T R20 = T(2)*(qx*qz - qw*qy),      R21 = T(2)*(qy*qz + qw*qx),   R22 = qw*qw-qx*qx-qy*qy+qz*qz;

    // =================================================================
    //  NED 速度增量
    // =================================================================

    T dv_n = R00*dv[0] + R01*dv[1] + R02*dv[2];
    T dv_e = R10*dv[0] + R11*dv[1] + R12*dv[2];
    T dv_d = R20*dv[0] + R21*dv[1] + R22*dv[2] + GRAVITY_MSS * dt;

    // =================================================================
    //  位置:  p' = p + v_old.dt + 1/2.a.dt^2  (梯形积分, 先于速度更新)
    //         a_NED.dt = dv_ned,  所以 1/2.a.dt^2 = 1/2.dv_ned.dt
    // =================================================================

    s.p(0) += s.v(0) * dt + T(0.5) * dv_n * dt;
    s.p(1) += s.v(1) * dt + T(0.5) * dv_e * dt;
    s.p(2) += s.v(2) * dt + T(0.5) * dv_d * dt;

    // =================================================================
    //  速度:  v' = v + R.dv + g.dt
    // =================================================================

    s.v(0) += dv_n;
    s.v(1) += dv_e;
    s.v(2) += dv_d;

    // 零偏: 不变 (过程噪声通过 Q 建模，而非状态 f 建模)
}

/* =========================================================================
 *  2. computePhi  --  误差状态转移矩阵 Phi (15x15)
 *
 *   围绕 dx = 0 线性化误差动力学 (一阶):
 *
 *     dth'  = (I3 - [w^x].dt).dth  -  I3.dt.dgb              姿态误差
 *     dv'  = dv  -  [R.dv]x.dt.dth  -  R.dt.dab              速度误差
 *     dp'  = dp + I3.dt.dv                                   位置误差
 *     dgb' = dgb                                             陀螺零偏 (随机游走)
 *     dab' = dab                                             加计零偏 (随机游走)
 *
 *   Phi ~= I + F.dt  (一阶近似，在 100-400 Hz 足够)
 * ========================================================================= */

inline MatNN computePhi(
    const Quat&  q,              // 当前姿态四元数
    const T      da[3],          // 去零偏的角度增量 [rad] (~= w^.dt)
    const T      dv[3],          // 去零偏的速度增量 [m/s] (= a.dt)
    float         dt
) {
    MatNN Phi;
    Phi.setIdentity();

    T wx = da[0], wy = da[1], wz = da[2];
    T qw = q(0), qx = q(1), qy = q(2), qz = q(3);

    // =================================================================
    //  Phi_thth = I - [da]x   (da IS already w*dt angular increment)
    //  No extra *dt — da[3] = w*dt by definition from predict().
    // =================================================================

    Phi(ErrState::DTHX, ErrState::DTHY) =  wz;      // wz = da[2], which IS w*dt
    Phi(ErrState::DTHX, ErrState::DTHZ) = -wy;
    Phi(ErrState::DTHY, ErrState::DTHX) = -wz;
    Phi(ErrState::DTHY, ErrState::DTHZ) =  wx;
    Phi(ErrState::DTHZ, ErrState::DTHX) =  wy;
    Phi(ErrState::DTHZ, ErrState::DTHY) = -wx;

    // =================================================================
    //  Phi_thgb  (0:2, 9:11)  =  -I3.dt
    //  陀螺零偏耦合到姿态误差
    // =================================================================

    Phi(ErrState::DTHX, ErrState::DGBX) = -dt;
    Phi(ErrState::DTHY, ErrState::DGBY) = -dt;
    Phi(ErrState::DTHZ, ErrState::DGBZ) = -dt;

    // =================================================================
    //  Phi_vth  (3:5, 0:2)  =  -skew(R*dv)    dv is velocity increment [m/s]
    //  Attitude error -> velocity error via specific force cross-product.
    //  dv already contains dt, so NO extra dt here.
    // =================================================================

    T R00 = qw*qw+qx*qx-qy*qy-qz*qz,  R01 = T(2)*(qx*qy - qw*qz),  R02 = T(2)*(qx*qz + qw*qy);
    T R10 = T(2)*(qx*qy + qw*qz),      R11 = qw*qw-qx*qx+qy*qy-qz*qz, R12 = T(2)*(qy*qz - qw*qx);
    T R20 = T(2)*(qx*qz - qw*qy),      R21 = T(2)*(qy*qz + qw*qx),   R22 = qw*qw-qx*qx-qy*qy+qz*qz;

    // dv in NED: R * dv_body
    T dv_n = R00*dv[0] + R01*dv[1] + R02*dv[2];
    T dv_e = R10*dv[0] + R11*dv[1] + R12*dv[2];
    T dv_d = R20*dv[0] + R21*dv[1] + R22*dv[2];

    // skew(R*dv): [0, -dv_d, dv_e; dv_d, 0, -dv_n; -dv_e, dv_n, 0]
    Phi(ErrState::DVN, ErrState::DTHY) =  dv_d;
    Phi(ErrState::DVN, ErrState::DTHZ) = -dv_e;
    Phi(ErrState::DVE, ErrState::DTHX) = -dv_d;
    Phi(ErrState::DVE, ErrState::DTHZ) =  dv_n;
    Phi(ErrState::DVD, ErrState::DTHX) =  dv_e;
    Phi(ErrState::DVD, ErrState::DTHY) = -dv_n;

    // =================================================================
    //  Phi_vab  (3:5, 12:14)  =  -R(q).dt
    //  加计零偏耦合到速度误差
    // =================================================================

    Phi(ErrState::DVN, ErrState::DABX) = -R00 * dt;
    Phi(ErrState::DVN, ErrState::DABY) = -R01 * dt;
    Phi(ErrState::DVN, ErrState::DABZ) = -R02 * dt;
    Phi(ErrState::DVE, ErrState::DABX) = -R10 * dt;
    Phi(ErrState::DVE, ErrState::DABY) = -R11 * dt;
    Phi(ErrState::DVE, ErrState::DABZ) = -R12 * dt;
    Phi(ErrState::DVD, ErrState::DABX) = -R20 * dt;
    Phi(ErrState::DVD, ErrState::DABY) = -R21 * dt;
    Phi(ErrState::DVD, ErrState::DABZ) = -R22 * dt;

    // =================================================================
    //  Phi_pv  (6:8, 3:5)  =  I3.dt
    //  速度误差积分 -> 位置误差
    // =================================================================

    Phi(ErrState::DPN, ErrState::DVN) = dt;
    Phi(ErrState::DPE, ErrState::DVE) = dt;
    Phi(ErrState::DPD, ErrState::DVD) = dt;

    return Phi;
}

/* =========================================================================
 *  3. computeQ  --  离散过程噪声 (对角型)
 *
 *  连续时间功率谱密度 (PSD):
 *     Qc_gyro  = sig_gyro^2  . I3    [rad^2/s]
 *     Qc_accel = sig_accel^2 . I3    [m^2/s^3]
 *     Qc_gb    = sig_gb^2    . I3    [rad^2/s^3]
 *     Qc_ab    = sig_ab^2    . I3    [m^2/s^5]
 *
 *  离散化 (一阶):  Q_d = G.Qc.G^T.dt
 *
 *  噪声注入矩阵 G (15x12):
 *     dth ~ I3.dth_noise         (旋转噪声直接注入)
 *     dv  ~ R(q).dv_noise
 *     dgb ~ I3.sqrt(dt).gb_noise
 *     dab ~ I3.sqrt(dt).ab_noise
 * ========================================================================= */

inline MatNN computeQ(
    const EkfParams& p,
    float            dt
) {
    MatNN Q;
    Q.setZero();

    T g_noise  = p.imu.gyro_noise;
    T a_noise  = p.imu.accel_noise;
    T gb_noise = p.imu.gyro_bias_p_noise;
    T ab_noise = p.imu.accel_bias_p_noise;

    // ---- 姿态误差 (旋转噪声) 分量 ----
    T q_att = g_noise * g_noise * dt;
    Q(ErrState::DTHX, ErrState::DTHX) = q_att;
    Q(ErrState::DTHY, ErrState::DTHY) = q_att;
    Q(ErrState::DTHZ, ErrState::DTHZ) = q_att;

    // ---- 速度噪声 ----
    T qv = a_noise * a_noise * dt;
    Q(ErrState::DVN, ErrState::DVN) = qv;
    Q(ErrState::DVE, ErrState::DVE) = qv;
    Q(ErrState::DVD, ErrState::DVD) = qv;

    // ---- 速度-位置交叉噪声 (同一噪声源同时驱动 v 和 p) ----
    T qpv = qv * dt * T(0.5);   // sigma² * dt² / 2
    Q(ErrState::DPN, ErrState::DVN) = qpv;  Q(ErrState::DVN, ErrState::DPN) = qpv;
    Q(ErrState::DPE, ErrState::DVE) = qpv;  Q(ErrState::DVE, ErrState::DPE) = qpv;
    Q(ErrState::DPD, ErrState::DVD) = qpv;  Q(ErrState::DVD, ErrState::DPD) = qpv;

    // ---- 位置噪声 (速度噪声积分) ----
    T qp = qv * dt * dt / T(3);
    Q(ErrState::DPN, ErrState::DPN) = qp;
    Q(ErrState::DPE, ErrState::DPE) = qp;
    Q(ErrState::DPD, ErrState::DPD) = qp;

    // ---- 陀螺零偏随机游走 ----
    T qgb = gb_noise * gb_noise * dt;
    Q(ErrState::DGBX, ErrState::DGBX) = qgb;
    Q(ErrState::DGBY, ErrState::DGBY) = qgb;
    Q(ErrState::DGBZ, ErrState::DGBZ) = qgb;

    // ---- 加计零偏随机游走 ----
    T qab = ab_noise * ab_noise * dt;
    Q(ErrState::DABX, ErrState::DABX) = qab;
    Q(ErrState::DABY, ErrState::DABY) = qab;
    Q(ErrState::DABZ, ErrState::DABZ) = qab;

    return Q;
}

} // namespace ekf2

#endif /* EKF2_COVARIANCE_H_ */
