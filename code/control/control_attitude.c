/* =====================================================================
 *  !! 本文件已停用 (DEAD CODE) —— 2026-07-30 核实
 *
 *  attitude_init / attitude_predict_imu / attitude_fuse_gps / ... 全部
 *  没有任何调用点, 功能已由 code/location/ins_middleware.c 取代。
 *  control_include.h 仍然 #include 它的头文件, 所以 grep 得到还在用。
 *
 *  如果哪天要复活它, 先修这里的两处超时判据 —— 它们和 ins_middleware.c
 *  第 47/48 项修掉的是同一个 bug: 用自旋计数当秒表 (timeout < 10000000),
 *  这个等式只在 -O0 下成立, 开优化后会瞬间超时。
 * ===================================================================== */

/**********************************************************************************************************************
 * \file control_attitude.c
 * \brief Attitude & navigation provider — owns IMU + GPS + EKF.
 *
 * Lifecycle:
 *
 *   attitude_init()             BLOCKING: init hardware → GPS calib → IMU align → NAV
 *        │                       Prints alignment report on success.
 *        │
 *   ─────┼── RUNTIME (after init returns) ──────────────────────────────
 *        │
 *   attitude_predict_imu()      1 kHz   IMU read → EKF predict (fast)
 *   attitude_fuse_gps()         20 Hz   GPS read → EKF fusion (slow)
 *   attitude_fuse_odom()        40 Hz   wheel odom → EKF fusion (medium)
 *   attitude_get_output()       any     latest nav output
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "control_attitude.h"
#include "icm42688.h"
#include "t0009_gps.h"
#include "nav_location.h"
#include "ins_c_api.h"
#include <string.h>
#include <stdio.h>

/* =========================================================================
 * 1. Static Device Handles
 * ========================================================================= */

static icm42688_t  g_imu;
static t0009_t     g_gps;
static bool        g_imu_ready  = false;
static bool        g_gps_ready  = false;
static bool        g_nav_ready  = false;

/* =========================================================================
 * 2. attitude_init  —  BLOCKING until aligned
 *
 *    Order:
 *      1. ICM-42688-P hardware init (SPI)
 *      2. T0009 GPS hardware init (UART)
 *      3. nav_align_begin() — EKF param setup
 *      4. [GNSS/AUTO mode] poll GPS until origin + noise calibrated
 *      5. Poll IMU → nav_align_step() in a tight loop until NAV mode
 *      6. Print alignment report
 * ========================================================================= */

bool attitude_init(void)
{
    const icm42688_config_t* imu_cfg;
    nav_config_t             nav_cfg;
    int                      timeout;

    printf("=== Attitude / Navigation Init ===\r\n");

    /* ---- 2a. IMU: ICM-42688-P ---- */
    imu_cfg = nav_get_imu_config(NAV_IMU_CFG_LOW_NOISE);
    if (!icm42688_init(&g_imu, imu_cfg)) {
        g_imu_ready = false;
        printf("[ATT] IMU init FAILED!\r\n");
        return false;
    }
    g_imu_ready = true;
    printf("[ATT] IMU init OK (ICM-42688-P, 250dps/8g/1kHz LN)\r\n");

    /* ---- 2b. GPS: T0009 (u-blox M9) ---- */
    if (!t0009_init(&g_gps, NULL)) {
        g_gps_ready = false;
        printf("[ATT] GPS init FAILED (will run IMU-only)\r\n");
    } else {
        g_gps_ready = true;
        printf("[ATT] GPS init OK (T0009 / u-blox M9)\r\n");
    }

    /* ---- 2c. Configure nav mode ---- */
    memset(&nav_cfg, 0, sizeof(nav_cfg));

    if (g_gps_ready) {
        nav_cfg.mode = NAV_MODE_AUTO;      /* IMU-only → auto-upgrade on GPS */
    } else {
        nav_cfg.mode = NAV_MODE_IMU_ONLY;  /* no GPS available */
    }
    nav_cfg.imu_preset = NAV_IMU_CFG_LOW_NOISE;

    /* ---- 2d. Begin alignment ---- */
    nav_align_begin(&nav_cfg);

    /* ---- 2e. [GNSS/AUTO mode] Wait for GPS origin + noise calibration ----
     *     Poll GPS in a blocking loop.  This requires the GPS UART ISR to
     *     be running (t0009_uart_isr).  Timeout after ~10 seconds.
     *     If GPS doesn't respond in time, proceed with IMU-only alignment. */
    if (g_gps_ready && nav_cfg.mode != NAV_MODE_IMU_ONLY) {
        printf("[ATT] Waiting for GPS fix + noise calib (timeout ~10s)...\r\n");
        timeout = 0;
        bool gps_done = false;

        while (!gps_done && timeout < 10000000) {   /* ~10M iterations timeout */
            if (t0009_data_ready(&g_gps)) {
                GPS_DATA_t pvt;
                if (t0009_get_pvt(&g_gps, &pvt)) {
                    gps_done = nav_try_gps_init(&pvt);
                }
            }
            timeout++;
        }

        if (gps_done) {
            printf("[ATT] GPS init complete, starting IMU alignment\r\n");
        } else {
            printf("[ATT] GPS timeout — proceeding with IMU-only alignment\r\n");
        }
    }

    /* ---- 2f. Blocking IMU alignment ----
     *     Poll ICM-42688 in a tight loop.  Each sample: read → nav_align_step().
     *     nav_align_step() drives ins_try_align() internally.
     *     Loop until nav_is_ready() (EKF enters MODE_NAVIGATION). */
    printf("[ATT] IMU alignment in progress (keep vehicle STILL)...\r\n");

    timeout = 0;
    while (!nav_is_ready()) {
        icm42688_phy_data_t phy;

        if (icm42688_read_phy(&g_imu, &phy)) {
            nav_align_step(&phy);
        }

        /* Safety timeout: ~15 seconds at 1kHz polling rate.
         * If alignment hasn't completed by then, return failure. */
        timeout++;
        if (timeout > 15000) {
            printf("[ATT] ALIGNMENT TIMEOUT! Check IMU, ensure vehicle is still.\r\n");
            return false;
        }
    }

    /* ---- 2g. Alignment complete ---- */
    g_nav_ready = true;

    /* ---- 2h. One-time self-check ---- */
    if (ins_self_check() != 0) {
        printf("[ATT] WARNING: EKF self-check failed! Check quaternion norm.\r\n");
    }

    printf("[ATT] Init complete — ready for navigation.\r\n");
    return g_imu_ready;
}

/* =========================================================================
 * 3. attitude_predict_imu  —  1 kHz ISR (fast path)
 *
 *    Read IMU → convert to delta → EKF predict + vehicle constraints.
 *    No sensor fusion.  Keep this as short as possible.
 * ========================================================================= */

void attitude_predict_imu(void)
{
    icm42688_phy_data_t phy;

    if (!g_imu_ready) return;
    if (!g_nav_ready)  return;

    if (icm42688_read_phy(&g_imu, &phy)) {
        nav_predict_imu(&phy);
    }
}

/* =========================================================================
 * 4. attitude_fuse_gps  —  20 Hz
 *
 *    Read GPS → quality gate → EKF position + velocity + yaw fusion.
 * ========================================================================= */

void attitude_fuse_gps(void)
{
    if (!g_gps_ready) return;
    if (!g_nav_ready) return;

    if (t0009_data_ready(&g_gps)) {
        GPS_DATA_t pvt;
        if (t0009_get_pvt(&g_gps, &pvt)) {
            nav_fuse_gps(&pvt);
        }
    }
}

/* =========================================================================
 * 5. attitude_fuse_odom  —  40 Hz
 *
 *    Feed wheel odometry forward speed to EKF.
 * ========================================================================= */

void attitude_fuse_odom(const bicycle_wheel_odom_t* odom)
{
    if (!odom) return;
    if (!g_nav_ready) return;

    nav_fuse_wheel_odom(odom->speed_ms);
}

/* =========================================================================
 * 6. attitude_get_output
 * ========================================================================= */

void attitude_get_output(attitude_nav_out_t* out)
{
    ins_nav_output_t ekf_out;

    if (!out) return;
    memset(out, 0, sizeof(*out));

    nav_get_output(&ekf_out);

    out->quat[0]  = ekf_out.quat[0];
    out->quat[1]  = ekf_out.quat[1];
    out->quat[2]  = ekf_out.quat[2];
    out->quat[3]  = ekf_out.quat[3];

    out->euler[0] = ekf_out.euler[0];
    out->euler[1] = ekf_out.euler[1];
    out->euler[2] = ekf_out.euler[2];

    out->vn = ekf_out.vn;  out->ve = ekf_out.ve;  out->vd = ekf_out.vd;
    out->pn = ekf_out.pn;  out->pe = ekf_out.pe;  out->pd = ekf_out.pd;

    out->gyro_bias[0]  = ekf_out.gyro_bias[0];
    out->gyro_bias[1]  = ekf_out.gyro_bias[1];
    out->gyro_bias[2]  = ekf_out.gyro_bias[2];

    out->accel_bias[0] = ekf_out.accel_bias[0];
    out->accel_bias[1] = ekf_out.accel_bias[1];
    out->accel_bias[2] = ekf_out.accel_bias[2];

    out->tilt_accuracy    = ekf_out.tilt_accuracy;
    out->heading_accuracy = ekf_out.heading_accuracy;
    out->vel_accuracy     = ekf_out.vel_accuracy;
    out->pos_accuracy     = ekf_out.pos_accuracy;

    out->filter_mode   = ekf_out.filter_mode;
    out->sensor_health = ekf_out.sensor_health;
    out->nav_ready     = g_nav_ready;

    strncpy(out->mode_name, ekf_out.mode_name, sizeof(out->mode_name) - 1);
    out->mode_name[sizeof(out->mode_name) - 1] = '\0';
}

/* =========================================================================
 * 7. Status Queries
 * ========================================================================= */

bool attitude_is_ready(void)
{
    return g_nav_ready;
}

bool attitude_is_aligning(void)
{
    return g_imu_ready && !g_nav_ready;
}

const char* attitude_get_status_string(void)
{
    if (!g_imu_ready)     return "NO_IMU";
    if (!g_nav_ready)     return "ALIGNING";
    return "NAV";
}
