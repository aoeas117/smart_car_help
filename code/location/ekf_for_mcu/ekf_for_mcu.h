/**********************************************************************************************************************
 * \file ekf_for_mcu.h
 * \brief PX4 风格 EKF2 INS 模块 -- 总头文件
 *
 * 包含此单文件即可获得完整 EKF2 管线:
 *   #include "ekf_for_mcu.h"
 *
 * 文件组织对标 PX4 EKF2:
 *   estimator_interface   -- 状态索引、传感器类型、滤波器参数
 *   covariance            -- 标称传播 propagateNominal、Phi 矩阵、Q 矩阵
 *   coning_sculling       -- 三子样圆锥/划桨补偿
 *   control               -- 卡方门控、协方差监控、模式状态机
 *   calib                 -- 陀螺/加计/磁力计在线标定
 *   ekf                   -- EKF2 主类 (预测 + 修正 + 对准)
 *   gps_control           -- GPS 数据质量检查
 *   mag_control           -- 磁力计倾角保护
 *   gps_fusion            -- GPS 位置 + 速度融合
 *   mag_fusion            -- 磁力计 3D 矢量融合
 *   gravity_fusion        -- 重力矢量融合 (静止门控, yaw 解耦)
 *   vehicle_constraints   -- ZUPT + ZARU + 静止检测 + 硬对准 (无人车)
 *   wheel_odom_fusion     -- 轮速计 1D 前向速度融合
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef EKF_FOR_MCU_H_
#define EKF_FOR_MCU_H_

/* -------------------------------------------------------------------------
 *  包含顺序有依赖关系 -- 每个文件依赖其上方的文件
 * ------------------------------------------------------------------------- */

/* Level 0: 状态索引、类型、参数 (不依赖 matrix_for_mcu) */
#include "estimator_interface.h"

/* Level 1: 预测力学 (依赖 estimator_interface + matrix_for_mcu) */
#include "covariance.h"

/* Level 1: 圆锥/划桨积分器 (依赖 matrix_for_mcu) */
#include "coning_sculling.h"

/* Level 2: 控制结构 (依赖 estimator_interface + matrix) */
#include "control.h"

/* Level 2: 在线标定 (依赖 estimator_interface + matrix) */
#include "calib.h"

/* Level 3: EKF 主类 (依赖以上全部) */
#include "ekf.h"

/* Level 4: 传感器质量控制器 (依赖 ekf.h) */
#include "gps_control.h"
#include "mag_control.h"

/* Level 5: 融合函数 (依赖 ekf.h + 控制头文件) */
#include "gps_fusion.h"
#include "mag_fusion.h"
#include "gravity_fusion.h"
#include "vehicle_constraints.h"
#include "wheel_odom_fusion.h"

#endif /* EKF_FOR_MCU_H_ */
