/**********************************************************************************************************************
 * \file nav_location.h
 * \brief Integrated navigation module — thin wrapper around INS EKF (ins_c_api).
 *
 * State management:  the EKF's internal FilterMode is the SINGLE source of truth.
 * nav_location does NOT maintain its own state enum — it delegates to ins_is_aligned().
 *
 * Lifecycle:
 *
 *   nav_align_begin(cfg)        — init EKF params, enter TILT_ALIGN
 *   nav_try_gps_init(gps) × N   — [GNSS/AUTO] origin lock + noise calib
 *   nav_align_step(imu)  × N    — feed IMU until ins_is_aligned()
 *   ─── aligned ───
 *   nav_predict_imu(imu)        1 kHz   EKF predict + vehicle constraints
 *   nav_fuse_gps(gps)           20 Hz   GPS position/velocity/yaw fusion
 *   nav_fuse_wheel_odom(speed)  40 Hz   wheel forward-speed fusion
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef NAV_LOCATION_H_
#define NAV_LOCATION_H_

#include <stdint.h>
#include <stdbool.h>

#include "icm42688.h"
#include "t0009_gps.h"
#include "ins_c_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1.  Navigation Mode
 * ========================================================================= */

typedef enum {
    NAV_MODE_IMU_ONLY  = 0,      // pure IMU dead-reckoning, no GPS
    NAV_MODE_GNSS_INS  = 1,      // GNSS/INS loosely-coupled (pos+vel+yaw)
    NAV_MODE_AUTO      = 2,      // start IMU-only, auto-upgrade on GPS 3-D fix
} nav_mode_t;

/* =========================================================================
 * 2.  IMU Configuration Presets
 * ========================================================================= */

typedef enum {
    NAV_IMU_CFG_DEFAULT   = 0,  // 2000dps / 16g / 1kHz / LN mode
    NAV_IMU_CFG_HIGH_G    = 1,  // 2000dps / 16g / 2kHz (drone)
    NAV_IMU_CFG_LOW_NOISE = 2,  // 250dps  / 8g  / 1kHz (ground vehicle)
} nav_imu_preset_t;

/* =========================================================================
 * 3.  Navigation Config (passed to nav_align_begin)
 *
 *     All fields are optional — set to 0 / NULL to use defaults.
 * ========================================================================= */

typedef struct {
    nav_mode_t       mode;
    nav_imu_preset_t imu_preset;

    double           origin_lat, origin_lon;
    float            origin_alt;

    float            gyro_noise, accel_noise;
    float            gyro_bias_p_noise, accel_bias_p_noise;
    float            gps_pos_xy_noise, gps_pos_z_noise;
    float            gps_vel_noise, gps_yaw_noise;

    float            still_threshold_rad;  // [rad/s]
    float            still_time_s;         // [s]
} nav_config_t;

/* =========================================================================
 * 4.  Alignment Result
 * ========================================================================= */

typedef struct {
    float    gyro_bias[3];
    float    accel_bias[3];
    float    local_gravity;
    uint32_t imu_samples;
    uint8_t  mode;
} nav_align_result_t;

/* =========================================================================
 * 5.  API — Initialisation & Alignment
 * ========================================================================= */

/** One-time setup.  Enter TILT_ALIGN, ready for nav_align_step(). */
void nav_align_begin(const nav_config_t* cfg);

/** Feed one IMU sample during alignment.  Returns true when aligned. */
bool nav_align_step(const icm42688_phy_data_t* imu);

/** Get alignment result (only valid after nav_align_step returns true). */
void nav_get_align_result(nav_align_result_t* r);

/** Try GPS initialisation (origin lock + noise calib).
 *  Call BEFORE nav_align_begin() in GNSS/AUTO mode.  Returns true when done. */
bool nav_try_gps_init(const GPS_DATA_t* gps);

/* =========================================================================
 * 6.  API — Runtime (after alignment)
 * ========================================================================= */

/** IMU predict only — 1 kHz fast path (ISR-safe). */
void nav_predict_imu(const icm42688_phy_data_t* imu);

/** GPS pos+vel+yaw fusion — 20 Hz. */
void nav_fuse_gps(const GPS_DATA_t* gps);

/** Wheel odometry forward-speed fusion — 40 Hz. */
void nav_fuse_wheel_odom(float speed_ms);

/* =========================================================================
 * 7.  API — Output & Status
 * ========================================================================= */

const icm42688_config_t* nav_get_imu_config(nav_imu_preset_t preset);

void nav_get_output(ins_nav_output_t* out);

/** True if EKF is in MODE_NAVIGATION (single source of truth). */
bool nav_is_ready(void);

/** Force a filter reset → back to TILT_ALIGN. */
void nav_reset(void);

#ifdef __cplusplus
}
#endif

#endif /* NAV_LOCATION_H_ */
