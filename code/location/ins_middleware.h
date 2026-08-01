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
 *   1. ICM-42688-P init (SPI, 500dps/8g/500Hz LN)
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

/** Print current nav state to serial (for debug / telemetry, NOT ISR-safe). */
void ins_mw_print(void);

/* =========================================================================
 *  跨核原始 IMU 快照 — CPU1 写 (phy_to_imu), CPU0 读
 * ========================================================================= */

typedef struct {
    uint32_t seq;               /* seqlock: 奇数=写入中 */
    float    accel_chip[3];     /* [m/s²] 芯片坐标系加速度计读数 */
    float    gyro_chip[3];      /* [rad/s] 芯片坐标系陀螺仪读数   */
    float    accel_body[3];     /* [m/s²] 车体坐标系 (轴重映射后) */
    float    gyro_body[3];      /* [rad/s] 车体坐标系              */
} ins_mw_raw_imu_t;

/** 读取最新原始 IMU 数据 (ISR 安全, seqlock)。seq==0 表示无效。 */
void ins_mw_get_raw_imu(ins_mw_raw_imu_t* out);

#ifdef __cplusplus
}
#endif

#endif /* INS_MIDDLEWARE_H_ */
