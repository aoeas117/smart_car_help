/**********************************************************************************************************************
 * \file ins_middleware.h
 * \brief INS middleware — single lightweight layer replacing nav_location + control_attitude.
 *
 * Owns:  ICM-42688-P IMU, T0009 GPS, EKF instance (via ins_c_api).
 *
 * State:  ins_is_aligned()  is the ONLY state query.  No internal state machine.
 *
 * Quick start:
 *
 *   #include "ins_middleware.h"
 *
 *   void main(void) {
 *       ins_mw_init();                    // BLOCKING: hw → GPS calib → IMU align → NAV
 *
 *       // ---- after init, enable 500 Hz timer ISR ----
 *       while (1) {
 *           // ISR callbacks:
 *           //   ins_mw_predict()  500 Hz   IMU read → EKF predict + gravity
 *           //   ins_mw_gps_fuse()  20 Hz   GPS read → EKF pos/vel/yaw fusion
 *       }
 *   }
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef INS_MIDDLEWARE_H_
#define INS_MIDDLEWARE_H_

#include <stdint.h>
#include <stdbool.h>
#include "ins_c_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1.  Output
 * ========================================================================= */

typedef struct {
    float    quat[4];            // [w,x,y,z]  body→NED
    float    euler[3];           // [roll, pitch, yaw] rad
    float    vn, ve, vd;         // NED velocity  [m/s]
    float    pn, pe, pd;         // NED position  [m]
    float    gyro_bias[3];       // [rad/s]
    float    accel_bias[3];      // [m/s^2]
    float    gyro_norm;          // [rad/s]  gyro magnitude (for debug)
    float    accel_norm;         // [m/s^2]  accel magnitude (for debug)
    float    tilt_accuracy;      // [rad]
    float    heading_accuracy;   // [rad]
    uint8_t  filter_mode;        // 0=init 1=tilt 2=nav 3=fault
    uint8_t  sensor_health;      // bit0=GPS bit1=Mag
    bool     ready;              // aligned + navigating
} ins_mw_output_t;

/* =========================================================================
 * 2.  API — Initialisation (BLOCKING)
 * ========================================================================= */

/**
 * @brief  Full initialisation: IMU + GPS hw → GPS calib → IMU align → NAV.
 *
 * Sequence:
 *   1. ICM-42688-P init (SPI, 250dps/8g/500Hz LN)
 *   2. T0009 GPS init (UART, auto-baud)
 *   3. EKF param setup (AUTO mode: IMU-only → GNSS/INS on GPS fix)
 *   4. [if GPS] poll GPS for origin lock + 10-fix noise calibration (~10s timeout)
 *   5. Poll IMU → ins_try_align() until ins_is_aligned()
 *   6. Print alignment report (bias, attitude, gravity)
 *
 * @return true if EKF is navigating.
 */
bool ins_mw_init(void);

/* =========================================================================
 * 3.  API — Runtime ISR callbacks
 * ========================================================================= */

/**
 * @brief  500 Hz (= INS_IMU_ODR_HZ):  IMU read → EKF predict only.
 *
 * vehicle constraints (ZUPT/ZARU/gravity) have been separated into
 * ins_mw_vehicle_fuse() so it can run at a lower rate.
 *
 * Reads ICM-42688-P, converts to delta-angle/velocity, calls ins_feed_imu().
 * Safe for ISR context (no blocking, no printf).
 */
void ins_mw_predict(void);

/**
 * @brief  100 Hz:  vehicle motion constraints (stillness + gravity + ZUPT + ZARU).
 *
 * Consumes the cached accel_body/dt_v from the most recent ins_mw_predict() call.
 * Separated from predict() because applyVehicleConstraints is a heavy EKF fusion
 * step — running it at 100 Hz instead of every IMU sample saves CPU.
 */
void ins_mw_vehicle_fuse(void);

/**
 * @brief  20 Hz:  GPS read → EKF pos+vel+yaw fusion.
 *
 * Reads u-blox PVT via t0009, quality-gates, feeds ins_feed_gps().
 */
void ins_mw_gps_fuse(void);

/**
 * @brief  GPS UART RX ISR 回调 —— 必须绑定到 uart3_rx_isr。
 *
 * t0009_init() 内部会打开 UART 接收中断, 但驱动本身不注册 ISR:
 * UBX 帧解析是逐字节喂入的, 必须由 UART RX 中断驱动。没有这个绑定,
 * 解析器一个字节都收不到, t0009_data_ready() 永远为 false,
 * ins_mw_init() 的 GPS 原点锁定会超时退化成纯 IMU。
 *
 * GPS UART (ASCLIN3) 的中断已在 isr_config.h 里配成 IfxSrc_Tos_cpu1,
 * 与 EKF 同核, 不引入跨核共享。
 */
void ins_mw_gps_uart_isr(void);

/**
 * @brief  50 Hz:  wheel odometry → EKF forward-speed fusion.
 */
void ins_mw_odom_fuse(float speed_ms);

/* =========================================================================
 * 4.  API — Output & Status
 * ========================================================================= */

/** Fill output struct with latest EKF state (fast, ISR-safe). */
void ins_mw_get_output(ins_mw_output_t* out);

/** True if EKF is in MODE_NAVIGATION. */
bool ins_mw_is_ready(void);

/* GPS 初始化等待上限 [ms]。
 * u-blox M9 的 NAV-PVT 默认 1Hz, 而标定需要攒 10 个合格定位 = 至少 10 秒,
 * 冷启动搜星还要更久。取 20s 留出余量; 室内测试想快点跳过可以调小。
 * 注意这是真实毫秒 (轮询循环里有 system_delay_ms(1)), 不是循环次数。 */
#define INS_GPS_WAIT_MS   (20000)

/* GPS 等待期间的播报间隔 [ms]。等 20 秒不出声很难判断卡在哪一步。 */
#define INS_GPS_REPORT_MS (2000)

/** Print current nav state to serial (for debug / telemetry, NOT ISR-safe). */
void ins_mw_print(void);

/**
 * @brief  打印 IMU 芯片三轴原始物理量 + 重映射后的车体三轴 (NOT ISR-safe)。
 *
 * 专用于确定 IMU 的实际安装轴向。ins_mw_print() 只输出模值, 对轴的排列和
 * 符号不敏感, 查不了装反的问题。
 *
 * 重要: 静止对准只能从重力反解 roll/pitch, 绕竖直轴的安装偏角不可观测,
 * 所以"对准报告 R/P 归零"并不代表 X/Y 轴装对了。具体标定动作见
 * ins_middleware.c 中本函数的注释。
 */
void ins_mw_print_axis(void);

#ifdef __cplusplus
}
#endif

#endif /* INS_MIDDLEWARE_H_ */
