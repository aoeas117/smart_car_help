/**********************************************************************************************************************
 * \file ekf.h
 * \brief EKF2 -- 误差状态扩展卡尔曼滤波器主类 (PX4 风格)
 *
 *   Ekf
 *     ├── 状态:  nominal q,v,p,gb,ab (16D)  |  误差协方差 P (15x15)
 *     ├── 预测:  predict()           -- 标称传播 + Phi*P*Phi^T + Q
 *     ├── 修正:  applyCorrection()   -- 误差注入标称态 (? 运算)
 *     ├── 融合:  fuseInnovation<M>() -- 通用卡尔曼更新 (Joseph 形式)
 *     ├── 对准:  doTiltAlign / doHeadingAlign
 *     └── 输出:  getOutput() -> NavOutput
 *
 * 对标 PX4 EKF2  src/modules/ekf2/EKF/ekf.h  (误差状态 EKF)
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_EKF_H_
#define EKF2_EKF_H_

#include "estimator_interface.h"
#include "covariance.h"
#include "coning_sculling.h"
#include "calib.h"
#include "control.h"
#include "matrix_for_mcu.hpp"

namespace ekf2
{

/* =========================================================================
 *  类型别名
 * ========================================================================= */

using T     = float;
using MatNN = matrix::SquareMatrix<T, N_ERR>;
using VecN  = matrix::Vector<T, N_ERR>;
using Vec3  = matrix::Vector3<T>;
using Mat3  = matrix::SquareMatrix<T, 3>;
using Quat  = matrix::Quaternion<T>;
using Dcm   = matrix::Dcm<T>;
using Euler = matrix::Euler<T>;

template <matrix::size_t M>
using VecM = matrix::Vector<T, M>;
template <matrix::size_t M>
using MatM = matrix::SquareMatrix<T, M>;
template <matrix::size_t M>
using MatMN = matrix::Matrix<T, M, N_ERR>;

/* =========================================================================
 *  Ekf  --  误差状态 EKF2 主类
 * ========================================================================= */

class Ekf
{
public:
    // ---- 标称状态 (全非线性动力学) ----
    NominalState nominal;

    // ---- 误差协方差 (15x15, 误差空间中) ----
    MatNN  P;

    // ---- 子模块 ----
    EkfParams          params;
    CalibrationManager calib;         // 在线标定
    ControlBlock       ctrl;          // 门控 / 协方差 / 健康 / 模式

    // ---- 圆锥/划桨子样累积 ----
    ImuIntegrator      imu_int;       // 圆锥 / 划桨补偿
    uint8_t            imu_sub_target;    // 目标子样数 (reset 中赋值)
    float              imu_dt_sum;        // 子样累积 dt [s]
    float              imu_gyro_sum[3];   // 陀螺速率累加 [rad/s]  (静止均值用)
    float              imu_accel_sum[3];  // 加计速率累加 [m/s^2]

    // ---- 运行时状态 ----
    us_t   last_imu_us;
    float  gyro_norm_last;
    float  accel_norm_last;
    float  gyro_rate_last[3];    // 原始陀螺速率 [rad/s] (静止时均值用)

    // ---- 运动约束 ----
    StillnessDetector  still_det;     // 静止检测器 (无人车用)
    ImuBiasCapture     bias_capture;  // 初始零偏捕获 (上电静止采样)
    AccelNoiseEstimator accel_noise;  // 加计噪声实时估计 (动态R阵)
    ImuMounting         mounting;     // IMU-to-vehicle 安装标定
    float               local_gravity = GRAVITY_MSS;  // 本地重力 (对准时实测)

    // ---- 编译维数常量 (静态, TASKING 兼容) ----

    Ekf()
    {
        params = defaultEkfParams();
        reset();
    }

    /** 全局复位 -- 单位四元数, 标准不确定度。
     *  同时将 EkfParams 中的参数同步到各个子模块, 确保一致性。 */
    void reset()
    {
        nominal = NominalState{};
        nominal.q = Quat();
        nominal.v.setZero();
        nominal.p.setZero();
        nominal.gb.setZero();
        nominal.ab.setZero();

        P = initCovariance();

        /* ---- 子模块复位 ---- */
        imu_int.reset();
        mounting.reset();
        bias_capture.reset();

        /* ---- 对准参数 → 同步到运行时模块 ----
         *  所有对准相关变量从 params 单源派生, 确保一致性.
         *  min_count = still_time_s × IMU_ODR_HZ  (ODR 见 estimator_interface.h) */
        ctrl.mode_ctrl.still_threshold_rad = params.still_threshold_rad;
        ctrl.mode_ctrl.still_duration_s    = params.still_time_s;
        bias_capture.min_count = (uint16_t)(params.still_time_s * IMU_ODR_HZ);
        ctrl.mode_ctrl.mode = MODE_INIT;

        /* ---- 静止检测器 (导航阶段 ZUPT 用, 独立于对准) ---- */
        still_det.still_timer     = 0.0f;
        still_det.required_time   = 0.3f;
        still_det.gyro_threshold  = 0.03f;
        still_det.accel_threshold = 0.3f;

        /* ---- 加计噪声估计器 ---- */
        accel_noise.var_ema     = 0.0001f;
        accel_noise.alpha       = 0.01f;
        accel_noise.noise_floor = 0.0001f;
        accel_noise.max_var     = 0.25f;

        /* ---- 创新门控 ---- */
        ctrl.gate_pos.init(5.0f, 5);
        ctrl.gate_vel.init(5.0f, 5);
        ctrl.gate_mag.init(5.0f, 5);
        ctrl.gate_wheel_odom.init(5.0f, 5);
        ctrl.gate_gravity.init(5.0f, 5);
        ctrl.gate_zupt.init(5.0f, 3);
        ctrl.gate_zarut.init(5.0f, 3);
        ctrl.gate_yaw.init(4.0f, 3);

        gyro_norm_last  = 0.0f;
        accel_norm_last = 0.0f;
        last_imu_us = 0;

        /* 子样累积器 */
        imu_sub_target = 3;   /* 3 子样标准圆锥/划桨补偿; 设为 1 禁用 */
        imu_dt_sum = 0.0f;
        imu_gyro_sum[0] = imu_gyro_sum[1] = imu_gyro_sum[2] = 0.0f;
        imu_accel_sum[0] = imu_accel_sum[1] = imu_accel_sum[2] = 0.0f;
    }

    // =====================================================================
    //  1.  IMU 预测 (IMU 频率调用, 100-400 Hz)
    //
    //      支持多子样圆锥/划桨补偿:
    //        imu_sub_target = 1  → 无补偿, 每帧直接预测
    //        imu_sub_target = 2  → 2子样, 1个交叉项
    //        imu_sub_target = 3  → 3子样, 3个交叉项 (标准,推荐)
    //
    //      多子样时, 前 N-1 次调用仅累积子样 (不预测), 第 N 次调用
    //      一次性结算圆锥/划桨补偿 + 状态传播 + 协方差传播。
    //      dt 使用总累积时间, 速率使用子样均值 (保证 ZARU 精度)。
    // =====================================================================

    void predict(const ImuSample& imu)
    {
        if (last_imu_us == 0) {
            last_imu_us = imu.timestamp;
            return;
        }

        // 单子样 dt 校验
        float dt = float(imu.timestamp - last_imu_us) * 1e-6f;
        if (dt <= 0.0f || dt > IMU_DT_MAX_SEC) {
            last_imu_us = imu.timestamp;
            return;
        }
        last_imu_us = imu.timestamp;

        // 获取IMU增量
        Vec3 da(imu.data.delta_angle[0],
                imu.data.delta_angle[1],
                imu.data.delta_angle[2]);
        Vec3 dv(imu.data.delta_velocity[0],
                imu.data.delta_velocity[1],
                imu.data.delta_velocity[2]);

        // 累加陀螺/加计速率 (用于静止检测 + ZARU 时求均值)
        imu_gyro_sum[0]  += da(0) / dt;
        imu_gyro_sum[1]  += da(1) / dt;
        imu_gyro_sum[2]  += da(2) / dt;
        imu_accel_sum[0] += dv(0) / dt;
        imu_accel_sum[1] += dv(1) / dt;
        imu_accel_sum[2] += dv(2) / dt;
        imu_dt_sum += dt;

        printf("da: %f, %f, %f\r\n", imu_accel_sum[0], imu_accel_sum[1], imu_accel_sum[2]);

        // 圆锥/划桨: 累积子样
        imu_int.addSubSample(da, dv);

        // 子样数不足: 仅累积, 暂不预测
        if (imu_int.count() < imu_sub_target) return;

        // ---- 子样数达到目标: 结算补偿 + 执行预测 ----
        imu_int.finalize(da, dv);

        // 使用总累积 dt (多子样的实际时间跨度)
        dt = imu_dt_sum;

        // 平均速率 (子样均值, 消除单子样噪声)
        {
            T inv = T(1) / T(imu_sub_target);
            gyro_rate_last[0] = imu_gyro_sum[0] * inv;
            gyro_rate_last[1] = imu_gyro_sum[1] * inv;
            gyro_rate_last[2] = imu_gyro_sum[2] * inv;
            T an_x = imu_accel_sum[0] * inv;
            T an_y = imu_accel_sum[1] * inv;
            T an_z = imu_accel_sum[2] * inv;
            gyro_norm_last  = sqrtf(gyro_rate_last[0]*gyro_rate_last[0]
                                   + gyro_rate_last[1]*gyro_rate_last[1]
                                   + gyro_rate_last[2]*gyro_rate_last[2]);
            accel_norm_last = sqrtf(an_x*an_x + an_y*an_y + an_z*an_z);
        }

        // 复位子样累加器
        imu_dt_sum = 0.0f;
        imu_gyro_sum[0] = imu_gyro_sum[1] = imu_gyro_sum[2] = 0.0f;
        imu_accel_sum[0] = imu_accel_sum[1] = imu_accel_sum[2] = 0.0f;

        // 静止判定
        calib.processImu(da, dv, dt);

        // 去偏处理
        da -= nominal.gb * dt;
        dv -= nominal.ab * dt;

        T da_arr[3] = {da(0), da(1), da(2)};
        T dv_arr[3] = {dv(0), dv(1), dv(2)};

        // 状态传播1
        propagateNominal(nominal, da_arr, dv_arr, dt);

        // 误差状态转移矩阵 (使用总 dt)
        MatNN Phi = computePhi(nominal.q, da_arr, dv_arr, dt);

        // ---- 过程噪声 (使用总 dt) ----
        MatNN Q = computeQ(params, dt);

        // ---- 误差协方差传播:  P = Phi*P*Phi^T + Q ----
        P = Phi * P * Phi.transpose();
        P += Q;

        // ---- 修复 ----
        CovarianceMonitor::forceSymmetry(P);
    }

    // =====================================================================
    //  2.  applyCorrection  --  将误差注入标称状态 (? 运算)
    //
    //      q  = q (*) exp(dth)         四元数 (*) 旋转向量
    //      v  += dv                    线性加法
    //      p  += dp
    //      gb += dgb
    //      ab += dab
    //
    //      注意: 误差隐式归零。协方差 P 在融合后由调用方更新 (Joseph 形式)。
    // =====================================================================

    void applyCorrection(const VecN& dx)
    {
        // ---- 姿态:  q = q (*) exp(dth)  (钳位旋转角) ----
        T dth_x = dx(ErrState::DTHX);
        T dth_y = dx(ErrState::DTHY);
        T dth_z = dx(ErrState::DTHZ);
        {   const T max_dth = T(0.5);   // max 0.5rad (~30deg) correction per step
            T dth_n = sqrtf(dth_x*dth_x + dth_y*dth_y + dth_z*dth_z);
            if (dth_n > max_dth) { T s = max_dth / dth_n; dth_x *= s; dth_y *= s; dth_z *= s; }
        }

        /* 指数映射:  exp(phi) = [cos(|phi|/2),  sin(|phi|/2)*phi/|phi|]
         * 其中 phi = (dth_x, dth_y, dth_z) 为旋转向量 */
        T half = T(0.5);
        T px = half * dth_x, py = half * dth_y, pz = half * dth_z;
        T pn2 = px*px + py*py + pz*pz;

        T dqw, dqx, dqy, dqz;
        if (pn2 < T(1e-16)) {
            // Taylor 近似: cos(eps)~=1, sin(eps)/eps~=1
            dqw = 1.0f;   dqx = px;   dqy = py;   dqz = pz;
        } else {
            T pn = sqrtf(pn2);
            T s  = sinf(pn) / pn;
            dqw = cosf(pn);
            dqx = s * px;   dqy = s * py;   dqz = s * pz;
        }

        T qw = nominal.q(0), qx = nominal.q(1), qy = nominal.q(2), qz = nominal.q(3);
        nominal.q(0) = qw*dqw - qx*dqx - qy*dqy - qz*dqz;
        nominal.q(1) = qw*dqx + qx*dqw + qy*dqz - qz*dqy;
        nominal.q(2) = qw*dqy - qx*dqz + qy*dqw + qz*dqx;
        nominal.q(3) = qw*dqz + qx*dqy - qy*dqx + qz*dqw;

        // 重归一化
        T qn = sqrtf(nominal.q(0)*nominal.q(0) + nominal.q(1)*nominal.q(1)
                   + nominal.q(2)*nominal.q(2) + nominal.q(3)*nominal.q(3));
        if (qn > 1e-10f) {
            nominal.q(0) /= qn;  nominal.q(1) /= qn;
            nominal.q(2) /= qn;  nominal.q(3) /= qn;
        } else {
            nominal.q = Quat();  // 退化回单位四元数
        }

        // ---- 速度:  v += dv  (钳位) ----
        nominal.v(0) += dx(ErrState::DVN);
        nominal.v(1) += dx(ErrState::DVE);
        nominal.v(2) += dx(ErrState::DVD);
        {   const T max_v = T(300.0);
            for (int i = 0; i < 3; i++) {
                if (nominal.v(i) >  max_v) nominal.v(i) =  max_v;
                if (nominal.v(i) < -max_v) nominal.v(i) = -max_v;
            }
        }

        // ---- 位置:  p += dp  (钳位) ----
        nominal.p(0) += dx(ErrState::DPN);
        nominal.p(1) += dx(ErrState::DPE);
        nominal.p(2) += dx(ErrState::DPD);
        {   const T max_p = T(1e5f);
            for (int i = 0; i < 3; i++) {
                if (nominal.p(i) >  max_p) nominal.p(i) =  max_p;
                if (nominal.p(i) < -max_p) nominal.p(i) = -max_p;
            }
        }

        // ---- 陀螺零偏:  gb += dgb  (钳位防止数值爆炸) ----
        nominal.gb(0) += dx(ErrState::DGBX);
        nominal.gb(1) += dx(ErrState::DGBY);
        nominal.gb(2) += dx(ErrState::DGBZ);
        {   const T max_gb = T(1.0);   // ±1 rad/s, MEMS零偏不可能超此值
            for (int i = 0; i < 3; i++) {
                if (nominal.gb(i) >  max_gb) nominal.gb(i) =  max_gb;
                if (nominal.gb(i) < -max_gb) nominal.gb(i) = -max_gb;
            }
        }

        // ---- 加计零偏:  ab += dab (钳位) ----
        nominal.ab(0) += dx(ErrState::DABX);
        nominal.ab(1) += dx(ErrState::DABY);
        nominal.ab(2) += dx(ErrState::DABZ);
        {   const T max_ab = T(2.0);   // ±2 m/s^2, 加计零偏不可能超此值
            for (int i = 0; i < 3; i++) {
                if (nominal.ab(i) >  max_ab) nominal.ab(i) =  max_ab;
                if (nominal.ab(i) < -max_ab) nominal.ab(i) = -max_ab;
            }
        }

        // dx 隐式归零 -- 协方差 P 已在融合后更新为正确值
    }

    // =====================================================================
    //  3.  通用融合模板 (所有传感器融合函数调用此模板)
    //
    //      template <size_t M>
    //      bool fuseInnovation(z, h, H, R, gate)
    //
    //      返回:  true = 融合通过门控并完成修正
    //
    //      流程:
    //        1. y = z - h(x)                    创新
    //        2. S = H*P*H^T + R                 创新协方差
    //        3. chi^2 门控:  y^T*S^-1*y < gate^2   -> 否则拒绝
    //        4. K = P*H^T*S^-1                  卡尔曼增益
    //        5. dx = K*y                        误差修正量
    //        6. P = (I-KH)*P*(I-KH)^T + K*R*K^T  (Joseph 形式)
    //        7. applyCorrection(dx)             注入标称状态
    // =====================================================================

    template <matrix::size_t M>
    bool fuseInnovation(
        const VecM<M>&            z,        // 实际测量
        const VecM<M>&            h,        // 预测测量 h(x)
        const MatMN<M>&           H,        // 雅可比 dh/dx  (M x 15)
        const MatM<M>&            R,        // 测量噪声协方差
        InnovationGate&           gate      // 该传感器的门控实例
    ) {
        // 1. 创新:  y = z - h
        VecM<M> y = z - h;

        // 2. 创新协方差:  S = H*P*H^T + R
        MatM<M> S = H * P * H.transpose();
        S += R;

        // 3. chi^2 门控测试 (对角近似, O(M))
        {
            T y_arr[M];
            T S_diag[M];
            for (uint8_t i = 0; i < M; ++i) {
                y_arr[i] = y(i);
                S_diag[i] = S(i,i);
            }
            GateResult gr = gate.checkDiagonal(y_arr, S_diag, M);
            if (!gr.passed) return false;
        }

        // 4. 卡尔曼增益:  K = P*H^T*S^-1
        matrix::Matrix<T, N_ERR, M> K = P * H.transpose() * S.I();

        // 5. 误差修正量:  dx = K*y
        VecN dx = K * y;

        // 6. Joseph 形式协方差更新:  P = (I-KH)*P*(I-KH)^T + K*R*K^T
        MatNN I_KH;
        I_KH.setIdentity();
        I_KH -= K * H;                            // I - K*H  (15x15)
        P = I_KH * P * I_KH.transpose();          // (I-KH)*P*(I-KH)^T
        P += K * R * K.transpose();               // + K*R*K^T

        CovarianceMonitor::forceSymmetry(P);
        CovarianceMonitor::clampNegativeDiag(P);

        // 7. 误差注入标称状态 (? 运算)
        applyCorrection(dx);

        return true;
    }

    // =====================================================================
    //  4.  初始对准
    // =====================================================================

    /** 倾斜对准 -- 利用静止时加速度计测量重力方向。
     *
     *  上电静止期间累加 IMU 原始读数, 对准时求均值:
     *    - 平均陀螺值 -> 初始陀螺零偏 nominal.gb
     *    - 平均加计值 -> 重力方向 -> IMU 安装姿态 (mounting)
     *    - 车体姿态初始化为水平 (单位四元数)
     *
     *  在 MODE_TILT_ALIGN 期间每帧调用。返回 true 表示完成。
     *
     *  @param dt          时间步长 [s]
     *  @param accel_body  当前比力 [m/s^2] (机体坐标系)
     *  @param gyro_rate   当前陀螺速率 [rad/s] (机体坐标系, 原始值)
     *  @param gyro_norm   陀螺模值 [rad/s] (直接来自 IMU, 不依赖 predict)
     *  @param accel_norm  比力模值 [m/s^2] (直接来自 IMU, 不依赖 predict) */
    bool doTiltAlign(float dt, const Vec3& accel_body, const Vec3& gyro_rate,
                     float gyro_norm)
    {
       /* 静止计时 → 模式跳转 (INIT→TILT→HEADING) */
       ctrl.mode_ctrl.update(dt, gyro_norm);

        /* ---- 静止期间累加原始读数 (用于求均值) ----
         * 检测到瞬时静止时累加; 检测到运动时清零重来。 */
        if (gyro_norm < ctrl.mode_ctrl.still_threshold_rad) {
            float gyro_arr[3] = {gyro_rate(0), gyro_rate(1), gyro_rate(2)};
            float accel_arr[3]= {accel_body(0), accel_body(1), accel_body(2)};
            bias_capture.addSample(gyro_arr, accel_arr);
        } else {
            bias_capture.reset();  // 运动中, 清零重新累积
        }

        /* ---- 双条件门控: 静止时长到齐 AND 零偏样本充足, 才进入导航 ----
         * 两个条件缺一不可. 若仍不足, 继续等待 (静止不够久, 或运动中清零). */
        if (ctrl.mode_ctrl.still_timer >= ctrl.mode_ctrl.still_duration_s
            && bias_capture.ready()) {

            // ---- 获取平均陀螺零偏 ----
            float gb[3];
            bias_capture.getGyroBias(gb);
            nominal.gb(0) = gb[0];
            nominal.gb(1) = gb[1];
            nominal.gb(2) = gb[2];
            {   const T max_gb = T(1.0);
                for (int i = 0; i < 3; i++) {
                    if (nominal.gb(i) >  max_gb) nominal.gb(i) =  max_gb;
                    if (nominal.gb(i) < -max_gb) nominal.gb(i) = -max_gb;
                }
            }

            /* 先测本地重力, 再用实测值算加计零偏 */
            local_gravity = bias_capture.getLocalGravity();
            float ab[3];
            bias_capture.getAccelBias(ab, local_gravity);
            nominal.ab(0) = ab[0];
            nominal.ab(1) = ab[1];
            nominal.ab(2) = ab[2];
            {   const T max_ab = T(2.0);
                for (int i = 0; i < 3; i++) {
                    if (nominal.ab(i) >  max_ab) nominal.ab(i) =  max_ab;
                    if (nominal.ab(i) < -max_ab) nominal.ab(i) = -max_ab;
                }
            }

            // ---- 计算重力方向 (用于安装标定) ----
           float grav[3];
           bias_capture.getGravityDir(grav);
           float g_imu[3] = {-grav[0], -grav[1], -grav[2]};

            /* 保存 IMU 安装姿态 (IMU → 车体旋转) */
            mounting.setFromGravity(g_imu);

            /* 车体在水平面: 姿态初始化为单位四元数
             * (IMU 安装偏角由 mounting.rotate 在数据入口补偿) */
            nominal.q = Quat();

            /* 对准阶段 predict() 积累的速度/位置清零。
             * 不重置会导致: 残留速度 → ZUPT 创新 → 通过
             * P(DV,DAB) 交叉协方差 → 加计零偏被错误修正。 */
            nominal.v.setZero();
            nominal.p.setZero();
            P = initCovariance();

            /* 重置 predict 时间基准: 确保导航阶段首帧不会因 dt 异常被丢弃 */
            last_imu_us = 0;

            ctrl.mode_ctrl.mode = MODE_NAVIGATION;
            return true;
        }
        return false;
    }

    /** 航向对准 -- 利用磁力计确定 yaw。
     *  在 MODE_HEADING_ALIGN 期间调用。 */
    bool doHeadingAlign(const MagSample& mag)
    {
        if (!calib.mag.calibrated) return false;

        Vec3 mag_raw(mag.data.field_ga[0],
                     mag.data.field_ga[1],
                     mag.data.field_ga[2]);
        calib.mag.correct(mag_raw);

        /* 倾斜补偿后推算航向 */
        T roll  = eulerRoll();
        T pitch = eulerPitch();

        T mx = mag_raw(0), my = mag_raw(1), mz = mag_raw(2);
        /* 倾角补偿: Ry(pitch)·Rx(roll), Z-Y-X NED 体系
         *   标准公式: m_level = Ry(θ)·Rx(φ)·m_body
         *   → mhx = mx·cθ + my·sφ·sθ + mz·cφ·sθ   (NED North分量)
         *   → mhy = my·cφ - mz·sφ                   (NED East分量) */
        T mhx = mx * cosf(pitch) + my * sinf(roll)*sinf(pitch) + mz * cosf(roll)*sinf(pitch);
        T mhy = my * cosf(roll) - mz * sinf(roll);
        T yaw = -atan2f(mhy, mhx) + params.mag_declination_rad;

        Euler euler(roll, pitch, yaw);
        nominal.q = Quat(euler);
        return true;
    }

    // =====================================================================
    //  5.  导航输出
    // =====================================================================

    NavOutput getOutput() const
    {
        NavOutput out{};
        out.timestamp = last_imu_us;

        out.quat[0] = nominal.q(0);  out.quat[1] = nominal.q(1);
        out.quat[2] = nominal.q(2);  out.quat[3] = nominal.q(3);

        out.euler[0] = eulerRoll();
        out.euler[1] = eulerPitch();
        out.euler[2] = eulerYaw();

        out.vn = nominal.v(0);  out.ve = nominal.v(1);  out.vd = nominal.v(2);
        out.pn = nominal.p(0);  out.pe = nominal.p(1);  out.pd = nominal.p(2);

        out.gyro_bias[0]  = nominal.gb(0);
        out.gyro_bias[1]  = nominal.gb(1);
        out.gyro_bias[2]  = nominal.gb(2);
        out.accel_bias[0] = nominal.ab(0);
        out.accel_bias[1] = nominal.ab(1);
        out.accel_bias[2] = nominal.ab(2);

        out.tilt_accuracy    = sqrtf(0.5f * (P(ErrState::DTHX,ErrState::DTHX)
                                           + P(ErrState::DTHY,ErrState::DTHY)));
        out.heading_accuracy = sqrtf(P(ErrState::DTHZ,ErrState::DTHZ));
        out.vel_accuracy     = sqrtf((P(ErrState::DVN,ErrState::DVN)
                                    + P(ErrState::DVE,ErrState::DVE)
                                    + P(ErrState::DVD,ErrState::DVD)) / 3.0f);
        out.pos_accuracy     = sqrtf((P(ErrState::DPN,ErrState::DPN)
                                    + P(ErrState::DPE,ErrState::DPE)
                                    + P(ErrState::DPD,ErrState::DPD)) / 3.0f);

        out.filter_mode  = ctrl.mode_ctrl.mode;
        out.sensor_health = (ctrl.sensor.gps.healthy  ? 0x01u : 0)
                          | (ctrl.sensor.mag.healthy  ? 0x02u : 0);

        return out;
    }

    // =====================================================================
    //  6.  访问器
    // =====================================================================

    Quat  getQuat()  const { return nominal.q; }
    Vec3  getVel()   const { return nominal.v; }
    Vec3  getPos()   const { return nominal.p; }
    Vec3  getGyroBias()  const { return nominal.gb; }
    Vec3  getAccelBias() const { return nominal.ab; }

    T eulerRoll()  const { T qw=nominal.q(0),qx=nominal.q(1),qy=nominal.q(2),qz=nominal.q(3); return atan2f(2.0f*(qw*qx+qy*qz), 1.0f-2.0f*(qx*qx+qy*qy)); }
    T eulerPitch() const { T qw=nominal.q(0),qx=nominal.q(1),qy=nominal.q(2),qz=nominal.q(3); T s=2.0f*(qw*qy-qz*qx); return (s>1.0f)?1.5708f:(s<-1.0f)?-1.5708f:asinf(s); }
    T eulerYaw()   const { T qw=nominal.q(0),qx=nominal.q(1),qy=nominal.q(2),qz=nominal.q(3); return atan2f(2.0f*(qw*qz+qx*qy), 1.0f-2.0f*(qy*qy+qz*qz)); }

    /** NED 坐标系地磁参考矢量 (由磁偏角/磁倾角/场强参数构造)。 */
    Vec3 earthMagField() const
    {
        float decl = params.mag_declination_rad;
        float incl = params.mag_inclination_rad;
        float str  = params.mag_strength_ut;
        return Vec3(str * cosf(incl) * cosf(decl),
                    str * cosf(incl) * sinf(decl),
                    str * sinf(incl));
    }

    /** GPS 经纬高 -> NED 本地原点坐标。 */
    Vec3 gpsToNed(const GpsSample& gps) const
    {
        double dlat = gps.data.lat - params.origin_lat;
        double dlon = gps.data.lon - params.origin_lon;
        float  lat0_rad = float(params.origin_lat * 3.14159265358979323846 / 180.0);

        float mr = latRadToMeridianRadius(lat0_rad);
        float tr = latRadToTransverseRadius(lat0_rad);

        T pn = T(dlat * double(mr));
        T pe = T(dlon * double(tr) * cos(double(lat0_rad)));
        T pd = T(params.origin_alt - gps.data.alt_msl);

        return Vec3(pn, pe, pd);
    }

private:
    // =================================================================
    //  初始协方差 (对准不确定度)
    // =================================================================

    MatNN initCovariance() const
    {
        MatNN P0;
        P0.setZero();

        T t2 = params.align.tilt    * params.align.tilt;
        T h2 = params.align.heading * params.align.heading;
        T v2 = params.align.vel     * params.align.vel;
        T p2 = params.align.pos     * params.align.pos;

        P0(ErrState::DTHX, ErrState::DTHX) = t2;
        P0(ErrState::DTHY, ErrState::DTHY) = t2;
        P0(ErrState::DTHZ, ErrState::DTHZ) = h2;

        P0(ErrState::DVN, ErrState::DVN) = v2;
        P0(ErrState::DVE, ErrState::DVE) = v2;
        P0(ErrState::DVD, ErrState::DVD) = v2;

        P0(ErrState::DPN, ErrState::DPN) = p2;
        P0(ErrState::DPE, ErrState::DPE) = p2;
        P0(ErrState::DPD, ErrState::DPD) = p2;

        P0(ErrState::DGBX, ErrState::DGBX) = 0.01f;
        P0(ErrState::DGBY, ErrState::DGBY) = 0.01f;
        P0(ErrState::DGBZ, ErrState::DGBZ) = 0.01f;

        P0(ErrState::DABX, ErrState::DABX) = 0.1f;
        P0(ErrState::DABY, ErrState::DABY) = 0.1f;
        P0(ErrState::DABZ, ErrState::DABZ) = 0.1f;

        return P0;
    }

};

} // namespace ekf2

#endif /* EKF2_EKF_H_ */
