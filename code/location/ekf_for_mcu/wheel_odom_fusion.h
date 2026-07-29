/**********************************************************************************************************************
 * \file wheel_odom_fusion.h
 * \brief 轮式里程计 1D 前进速度融合 — 匹配自行车模型正运动学
 *
 * 自行车模型正解 (后驱差速 + 前轮平行转向, 见 control_bicycle.c):
 *
 *   v  = (v_L + v_R) / 2          前向速度 [m/s]    ← 1D 观测量
 *   ω  = (v_R - v_L) / W          角速度   [rad/s]
 *
 * 观测模型:
 *   z = vx_body                    标量 (机体 x 轴 = 前进方向)
 *   h = R(q)^T 第一行 · v_ned      预测的机体前向速度
 *
 * 噪声模型 (来自 bicycle_get_wheel_odom):
 *   σ = 0.05 + 0.05 · |v|         [m/s]  速度越大滑移噪声越大
 *
 * 与原来 Mecanum 2D 融合的区别:
 *   - 原方案: 2D 观测 (vx, vy=0), 隐含"无侧滑"强约束, 对自行车模型不合适
 *   - 新方案: 1D 观测 (vx only), 仅约束前进方向速度, 不干预侧向
 *   - 噪声由调用方 (bicycle 模型) 提供, 不再内部 EMA 学习
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_WHEEL_ODOM_FUSION_H_
#define EKF2_WHEEL_ODOM_FUSION_H_

#include "ekf.h"

namespace ekf2
{

/* =========================================================================
 *  fuseWheelSpeed — 1D 前进速度融合 (自行车模型)
 *
 * 观测:   vx_body = (v_L + v_R) / 2                  [m/s]
 * 预测:   h = R(q)^T 第 0 行 · v_ned                 [m/s]
 * 雅可比: H(1×15), 非零列: DTHY=-vz, DTHZ=vy, DVN=R00, DVE=R10, DVD=R20
 * 噪声:   R = σ² = (0.05 + 0.05·|v|)²               [m²/s²]
 *
 * @param ekf       EKF 实例
 * @param vx_body   机体前向速度 [m/s]  (来自编码器逆解 / 自行车正解)
 * @param noise_ms  1-σ 观测噪声 [m/s]  (来自 bicycle_get_wheel_odom)
 * @return true 如果融合成功
 * ========================================================================= */

inline bool fuseWheelSpeed(Ekf& ekf, float vx_body, float noise_ms)
{
    if (!(ekf.params.fusion_mask & FUSE_WHEEL_ODOM)) return false;

    /* ---- 观测: 1D 标量 ---- */
    VecM<1> z; z(0) = vx_body;

    /* ---- 预测: 机体 vx = R^T 第 0 行 · v_ned ---- */
    Dcm Rq = ekf.getQuat().to_dcm();
    Vec3 v  = ekf.nominal.v;
    T R00=Rq(0,0), R10=Rq(1,0), R20=Rq(2,0),
      R01=Rq(0,1), R11=Rq(1,1), R21=Rq(2,1),
      R02=Rq(0,2), R12=Rq(1,2), R22=Rq(2,2);

    T hx = R00*v(0) + R10*v(1) + R20*v(2);   /* 预测的 vx_body           */
    T vy = R01*v(0) + R11*v(1) + R21*v(2);   /* 预测的 vy_body (雅可比用) */
    T vz = R02*v(0) + R12*v(1) + R22*v(2);   /* 预测的 vz_body (雅可比用) */

    VecM<1> h; h(0) = hx;

    /* ---- 雅可比 H(1×15) ----
     * v_body = R^T · v_ned
     * ∂v_body/∂δθ = [v_body]×   (叉乘反对称矩阵)
     *   = [ 0,  -vz, vy ]       ← 第 0 行
     *     [ vz, 0,   -vx]       ← 第 1 行 (未使用)
     *     [-vy, vx,  0  ]       ← 第 2 行 (未使用)
     * ∂v_body/∂v = R^T
     */
    MatMN<1> H; H.setZero();
    H(0, ErrState::DTHY) = -vz;
    H(0, ErrState::DTHZ) =  vy;
    H(0, ErrState::DVN)  = R00;
    H(0, ErrState::DVE)  = R10;
    H(0, ErrState::DVD)  = R20;

    /* ---- 观测噪声: R = σ² ---- */
    T r = noise_ms * noise_ms;
    MatM<1> R; R.setZero(); R(0,0) = r;

    return ekf.fuseInnovation<1>(z, h, H, R, ekf.ctrl.gate_wheel_odom);
}

} // namespace ekf2
#endif /* EKF2_WHEEL_ODOM_FUSION_H_ */
