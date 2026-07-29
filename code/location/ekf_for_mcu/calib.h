/**********************************************************************************************************************
 * \file calib.h
 * \brief Online sensor calibration -- gyro, accelerometer, magnetometer
 *
 * PX4 ref:  src/modules/ekf2/EKF/gps_control.cpp (stillness detection)
 *           src/modules/ekf2/EKF/mag_control.cpp (mag data collection)
 *
 * NOTE: TASKING cctc does not support default member initializers.
 * All calibration parameters are set explicitly in constructors.
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF2_CALIB_H_
#define EKF2_CALIB_H_

#include "estimator_interface.h"
#include "matrix_for_mcu.hpp"

namespace ekf2
{

using Vec3 = matrix::Vector3f;
using Mat3 = matrix::SquareMatrix<float, 3>;

/* =========================================================================
 *  GyroCalib -- stillness detect -> mean filter -> bias estimate
 * ========================================================================= */

class GyroCalib
{
public:
    float    still_threshold;   // [rad/s] 角速率静止判定阈值
    uint16_t still_required;    // [samples] 静止判定所需连续样本数
    uint16_t window_size;       // [samples] 平均滤波窗口大小
    Vec3     accum;             // [rad] 角速率积分
    Vec3     bias;              // [rad/s] 偏置估计
    float    total_dt;          // [s] 积分时间
    uint16_t still_count;       // [samples] 连续静止样本计数
    uint16_t window_count;      // [samples] 平均滤波窗口计数
    bool     calibrated;        // true: 已完成偏置估计

    //! 初始化赋值可能无效，需在init中二次赋值
    GyroCalib()
        : still_threshold(0.05f), still_required(50), window_size(200)
        , total_dt(0.0f), still_count(0), window_count(0), calibrated(false)
    { accum.setZero(); bias.setZero(); }

    // 重置标定器
    void reset()
    {
        accum.setZero();  total_dt = 0.0f;
        still_count = 0;  window_count = 0;
        calibrated = false;
    }

    // 更新标定器状态
    bool update(const Vec3& da, float dt, float gyro_norm)
    {
        if (gyro_norm < still_threshold) {
            still_count++;
        } else {
            still_count  = 0;  window_count = 0;
            accum.setZero();  total_dt = 0.0f;
            return false;
        }
        if (still_count < still_required) return false;

        if (window_count < window_size) {
            accum += da;  total_dt += dt;  window_count++;
        }
        if (window_count >= window_size && total_dt > 1e-6f) {
            bias = accum / total_dt;
            calibrated = true;
            return true;
        }
        return false;
    }

    // 返回是否处于静止状态
    bool isStill() const { return still_count >= still_required; }
};

/* =========================================================================
 *  AccelCalib -- norm-based detection -> mean filter -> bias estimate
 * ========================================================================= */

class AccelCalib
{
public:
    float    still_threshold;   // [m/s^2] 加速度静止判定阈值
    uint16_t still_required;    // [samples] 静止判定所需连续样本数
    uint16_t window_size;       // [samples] 平均滤波窗口大小
    Vec3     accum;             // [m/s] 加速度积分
    Vec3     bias;              // [m/s^2] 偏置估计
    uint16_t sample_count;      // [samples] 平均滤波窗口内有效样本计数
    uint16_t still_count;       // [samples] 连续静止样本计数
    uint16_t window_count;      // [samples] 平均滤波窗口计数
    bool     calibrated;        // true: 已完成偏置估计

    //! 初始化赋值可能无效，需在init中二次赋值
    AccelCalib()
        : still_threshold(0.1f), still_required(50), window_size(200)
        , sample_count(0), still_count(0), window_count(0), calibrated(false)
    { accum.setZero(); bias.setZero(); }

    void reset()
    {
        accum.setZero();  sample_count = 0;
        still_count = 0;  window_count = 0;
        calibrated = false;
    }

    bool update(const Vec3& dv, float dt, float accel_norm)
    {
        float diff = accel_norm - GRAVITY_MSS;
        if (diff < 0.0f) diff = -diff;
        if (diff < still_threshold) {
            still_count++;
        } else {
            still_count = 0;  window_count = 0;
            accum.setZero();  sample_count = 0;
            return false;
        }
        if (still_count < still_required) return false;

        if (window_count < window_size) {
            if (dt > 1e-6f) { accum += dv / dt; sample_count++; }
            window_count++;
        }
        if (window_count >= window_size && sample_count > 0) {
            bias = accum / float(sample_count);
            calibrated = true;
            return true;
        }
        return false;
    }

    // 完成标定，将重力方向从偏置中扣除
    void finish(const Vec3& gravity_body) { bias -= gravity_body; }
    
    // 返回是否处于静止状态
    bool isStill() const { return still_count >= still_required; }
};

/* =========================================================================
 *  MagCalib -- min/max envelope -> hard-iron center estimate
 * ========================================================================= */

class MagCalib
{
public:
    float    field_strength_ut;     // [uT] 磁场强度估计
    float    strength_tolerance;    // [unitless] 强度容差
    uint16_t min_samples;           // [samples] 最小样本数
    float    inlier_fraction;       // [unitless] 内点比例
    Vec3     hard_iron;             // [uT] 硬铁偏置
    Mat3     soft_iron;             // [unitless] 软铁矩阵
    Vec3     field_min;             // [uT] 场地最小值
    Vec3     field_max;             // [uT] 场地最大值
    uint16_t sample_count;           // [samples] 样本计数
    bool     calibrated;            // true: 已完成标定

    //! 初始化赋值可能无效，需在init中二次赋值
    MagCalib()
        : field_strength_ut(50.0f), strength_tolerance(0.3f), min_samples(100)
        , inlier_fraction(0.9f), sample_count(0), calibrated(false)
    {
        hard_iron.setZero();
        soft_iron.setIdentity();
        field_min = Vec3( 1e9f,  1e9f,  1e9f);
        field_max = Vec3(-1e9f, -1e9f, -1e9f);
    }

    // 重置标定器
    void reset()
    {
        hard_iron.setZero();  soft_iron.setIdentity();
        field_min  = Vec3( 1e9f,  1e9f,  1e9f);
        field_max  = Vec3(-1e9f, -1e9f, -1e9f);
        sample_count = 0;
        calibrated = false;
    }

    // 更新标定器状态
    void update(const Vec3& mag_raw)
    {
        for (int i = 0; i < 3; ++i) {
            if (mag_raw(i) < field_min(i)) field_min(i) = mag_raw(i);
            if (mag_raw(i) > field_max(i)) field_max(i) = mag_raw(i);
        }
        sample_count++;
    }

    // 计算标定结果
    bool compute()
    {
        if (sample_count < min_samples) return false;
        hard_iron = (field_min + field_max) * 0.5f;
        Vec3 half_span = field_max - hard_iron;
        float radius = half_span.norm();
        if (radius > 0.0f) {
            float ratio = radius / field_strength_ut;
            if (ratio > (1.0f - strength_tolerance)
             && ratio < (1.0f + strength_tolerance)) {
                calibrated = true;
                return true;
            }
        }
        return false;
    }

    //! 校正磁场读数
    void correct(Vec3& mag) const { mag = soft_iron * (mag - hard_iron); }
};

/* =========================================================================
 *  CalibrationManager
 * ========================================================================= */

class CalibrationManager
{
public:
    // 传感器标定器
    GyroCalib  gyro;
    AccelCalib accel;
    MagCalib   mag;

    // 重置所有标定器
    void resetAll() { gyro.reset(); accel.reset(); mag.reset(); }

    // 处理 IMU 数据，更新标定器状态
    uint8_t processImu(const Vec3& da, const Vec3& dv, float dt)
    {
        uint8_t result = 0;
        float gyro_norm  = da.norm()  / dt;
        float accel_norm = dv.norm() / dt;
        if (!gyro.calibrated  && gyro.update(da, dt, gyro_norm))   result |= 0x01;
        if (!accel.calibrated && accel.update(dv, dt, accel_norm)) result |= 0x02;
        return result;
    }

    //! 检查 IMU 是否已标定
    bool imuCalibrated() const { return gyro.calibrated && accel.calibrated; }
    //! 检查所有传感器是否已标定
    bool allCalibrated() const { return imuCalibrated() && mag.calibrated; }
};

} // namespace ekf2

#endif /* EKF2_CALIB_H_ */
