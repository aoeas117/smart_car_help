/**********************************************************************************************************************
 * \file coning_sculling.h
 * \brief 圆锥/划桨运动补偿 (PX4 EKF2 标准算法)
 *
 * 圆锥补偿消除角振动和锥形运动下的姿态漂移。
 * 划桨补偿消除线振动耦合下的速度漂移。
 *
 * 参考:  PX4 EKF2
 *         "Strapdown Inertial Navigation Technology"
 *         D.H. Titterton & J.L. Weston, 2nd Ed., 第7.3章
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_CONING_SCULLING_H_
#define EKF2_CONING_SCULLING_H_

#include "matrix_for_mcu.hpp"

namespace ekf2
{

using Vec3 = matrix::Vector3f;

/* =========================================================================
 *  ImuIntegrator  --  圆锥 / 划桨补偿积分器
 *
 *  用法:
 *    1. 每个子采样调用 addSubSample(da, dv) (通常每滤波器周期 3 个子采样)。
 *    2. 最后一个子采样后调用 finalize(da_out, dv_out) 获取补偿后的角度和速度增量。
 *    3. 将补偿值传入 EKF::predict()。
 * ========================================================================= */

class ImuIntegrator
{
public:
    // ---- 内部状态 ----
    Vec3     prev_delta_ang;         // 上一个子采样角度增量
    Vec3     prev_delta_vel;         // 上一个子采样速度增量
    uint8_t  sub_sample_count;       // 0..3

    // ---- 累加器 ----
    Vec3     sum_delta_ang;          // SUM(dth)
    Vec3     sum_delta_vel;          // SUM(dV)
    Vec3     sum_cross;              // SUM(dth_prev x dth_cur)  -- 圆锥项
    Vec3     sum_sculling;           // SUM(dth_prev x dV_cur + dV_prev x dth_cur)

    ImuIntegrator() { reset(); }

    void reset()
    {
        prev_delta_ang.setZero();
        prev_delta_vel.setZero();
        sub_sample_count = 0;
        sum_delta_ang.setZero();
        sum_delta_vel.setZero();
        sum_cross.setZero();
        sum_sculling.setZero();
    }

    /* -------------------------------------------------------------------
     * 喂入一个子采样
     *
     * @param da   角度增量 [rad]   (机体坐标系)
     * @param dv   速度增量 [m/s]   (机体坐标系)
     * ------------------------------------------------------------------- */
    void addSubSample(const Vec3& da, const Vec3& dv)
    {
        // 首个子采样 -- 仅存储, 无交叉项
        if (sub_sample_count == 0) {
            prev_delta_ang = da;
            prev_delta_vel = dv;
            sum_delta_ang  = da;
            sum_delta_vel  = dv;
            sub_sample_count = 1;
            return;
        }

        // 后续子采样 -- 累加圆锥和划桨项
        sum_delta_ang += da;
        sum_delta_vel += dv;

        // 圆锥项:  (dth_prev x dth_cur)  按出现位置加权
        sum_cross += prev_delta_ang.cross(da);

        // 划桨项:  (dth_prev x dV_cur + dV_prev x dth_cur)
        sum_sculling += prev_delta_ang.cross(dv);
        sum_sculling += prev_delta_vel.cross(da);

        prev_delta_ang = da;
        prev_delta_vel = dv;
        sub_sample_count++;
    }

    /* -------------------------------------------------------------------
     * 结算 -- 施加圆锥和划桨补偿
     *
     *  标准三子采样算法:
     *
     *  圆锥:
     *    dth_corrected = SUM(dth) + (dth1 x dth2 + dth1 x dth3 + dth2 x dth3) / 3
     *
     *  划桨:
     *    dV_corrected = SUM(dV) + 1/2 * SUM(dth_i x dV_i)
     *      + (dth1 x dV2 + dth1 x dV3 + dth2 x dV3 + dV1 x dth2 + dV1 x dth3 + dV2 x dth3) / 6
     *
     *  预累加的累积项简化为:
     *    da_out = SUM(dth)   + sum_cross / 3
     *    dv_out = SUM(dV)    + sum_sculling / 6
     *
     * @param da_out  输出: 圆锥补偿后的角度增量 [rad]
     * @param dv_out  输出: 划桨补偿后的速度增量 [m/s]
     * ------------------------------------------------------------------- */
    void finalize(Vec3& da_out, Vec3& dv_out)
    {
        // ---- 圆锥:  dth = SUM(dth) + beta   其中 beta = SUM_coning / 3 ----
        da_out = sum_delta_ang + sum_cross * (1.0f / 3.0f);

        // ---- 划桨:  dV = SUM(dV) + zeta    其中 zeta = SUM_sculling / 6 ----
        dv_out = sum_delta_vel + sum_sculling * (1.0f / 6.0f);

        // 复位，准备下一个周期
        sub_sample_count = 0;
        sum_delta_ang.setZero();
        sum_delta_vel.setZero();
        sum_cross.setZero();
        sum_sculling.setZero();
    }

    /** 当前累积子采样数 (1-3)。 */
    uint8_t count() const { return sub_sample_count; }
};

} // namespace ekf2

#endif /* EKF2_CONING_SCULLING_H_ */
