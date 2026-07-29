/**********************************************************************************************************************
 * \file control_attitude.h
 * \brief Attitude & navigation provider — wraps nav_location EKF.
 *
 * Lifecycle:
 *
 *   attitude_init()             BLOCKING — inits IMU+GPS+EKF, performs alignment.
 *        │                       Returns ONLY when EKF is navigating (or on timeout).
 *        │                       Prints alignment report (attitude, bias) to serial.
 *        │
 *   ─────┼── RUNTIME (ISR-driven, after init returns) ────────────────────
 *        │
 *   attitude_predict_imu()      1 kHz   IMU read + EKF predict (fast, ISR-safe)
 *   attitude_fuse_gps()         20 Hz   GPS read + EKF position/vel/yaw fusion
 *   attitude_fuse_odom()        40 Hz   wheel odometry → EKF forward-speed fusion
 *   attitude_get_output()       any     latest nav output (attitude, vel, pos)
 *
 * Scheduling in control_user:
 *
 *   1 kHz ISR:
 *     attitude_predict_imu()          ← IMU → EKF predict
 *     chassis_measure()
 *     [every 50th] attitude_fuse_gps()  ← GPS → EKF fusion
 *
 *   200 Hz loop:
 *     remote_task()
 *     attitude_get_output()
 *     chassis_control()
 *     [every 5th] attitude_fuse_odom()  ← wheel → EKF fusion
 *
 *   20 Hz telemetry:
 *     attitude_get_output() → ANO send
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef CONTROL_ATTITUDE_H_
#define CONTROL_ATTITUDE_H_

#include <stdint.h>
#include <stdbool.h>
#include "control_common.h"
#include "control_chassis.h"    /* bicycle_wheel_odom_t */

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. Navigation Output
 * ========================================================================= */

typedef struct {
    float   quat[4];           /* [w, x, y, z]  body → NED              */
    float   euler[3];          /* [roll, pitch, yaw]  [rad]             */
    float   vn, ve, vd;        /* NED velocity [m/s]                    */
    float   pn, pe, pd;        /* NED position [m] (relative to origin) */
    float   gyro_bias[3];      /* [rad/s]                               */
    float   accel_bias[3];     /* [m/s²]                                */
    float   tilt_accuracy;     /* [rad]  1-σ tilt uncertainty           */
    float   heading_accuracy;  /* [rad]  1-σ heading uncertainty        */
    float   vel_accuracy;      /* [m/s]  1-σ velocity uncertainty       */
    float   pos_accuracy;      /* [m]    1-σ position uncertainty       */
    uint8_t filter_mode;       /* 0=init 1=tilt 2=heading 3=nav 4=fault */
    uint8_t sensor_health;     /* bit0=GPS bit1=Mag                     */
    bool    nav_ready;         /* aligned + navigating                  */
    char    mode_name[24];
} attitude_nav_out_t;

/* =========================================================================
 * 2. API — Initialisation
 * ========================================================================= */

/**
 * @brief  Initialise attitude/navigation subsystem (BLOCKING).
 *
 * Performs, in order:
 *   1. ICM-42688-P IMU hardware init (SPI, 250dps/8g/1kHz LN)
 *   2. T0009 GPS hardware init (UART, auto-baud)
 *   3. If GPS available: poll until origin lock + noise calib (~10 fixes)
 *   4. Blocking IMU alignment loop: read IMU → EKF tilt align
 *      (requires vehicle to be STATIONARY)
 *   5. Transition to NAVIGATING mode
 *   6. Print alignment report (attitude, gyro/accel bias, mounting angles)
 *
 * @return true on success (navigating), false on hardware failure or timeout.
 */
bool attitude_init(void);

/* =========================================================================
 * 3. API — Runtime (ISR-safe where noted)
 * ========================================================================= */

/**
 * @brief  IMU read + EKF predict (1 kHz, ISR-safe, fast path).
 *
 * Reads ICM-42688 → delta-angle / delta-velocity → EKF predict +
 * vehicle constraints.  No sensor fusion.
 */
void attitude_predict_imu(void);

/**
 * @brief  GPS read + EKF position/velocity/yaw fusion (20 Hz).
 *
 * Reads u-blox PVT → quality gate → GPS fusion with dynamic noise.
 */
void attitude_fuse_gps(void);

/**
 * @brief  Wheel odometry feed to EKF (40 Hz).
 *
 * @param odom  Forward speed + noise from chassis layer.
 */
void attitude_fuse_odom(const bicycle_wheel_odom_t* odom);

/**
 * @brief  Get latest navigation output.
 */
void attitude_get_output(attitude_nav_out_t* out);

/* =========================================================================
 * 4. API — Status
 * ========================================================================= */

bool        attitude_is_ready(void);
bool        attitude_is_aligning(void);
const char* attitude_get_status_string(void);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_ATTITUDE_H_ */
