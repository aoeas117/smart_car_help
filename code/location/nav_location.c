/**********************************************************************************************************************
 * \file nav_location.c
 * \brief Integrated navigation module — thin wrapper, no internal state machine.
 *
 * Single source of truth:  ins_is_aligned()  →  EKF FilterMode == MODE_NAVIGATION.
 *
 * Flow:
 *   IMU-only:
 *     nav_align_begin() → nav_align_step() × N → ins_is_aligned() → predict/fuse
 *
 *   GNSS/AUTO:
 *     nav_try_gps_init() × N → nav_align_begin() → nav_align_step() × N
 *     → ins_is_aligned() → predict/fuse
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "nav_location.h"
#include "icm42688.h"
#include "t0009_gps.h"
#include "ins_c_api.h"
#include <string.h>
#include <stdio.h>

/* =========================================================================
 *  Internal state  (config only — runtime state delegated to EKF)
 * ========================================================================= */

static nav_mode_t    g_mode       = NAV_MODE_AUTO;
static ins_params_t  g_ekf_params;
static nav_align_result_t g_align_result;

/* ---- GPS auto-configuration ---- */
static struct {
    bool     origin_set;
    bool     calib_done;
    double   origin_lat, origin_lon;
    float    origin_alt;
    uint8_t  cfg_sample_count;
    float    sum_hacc, sum_vacc, sum_sacc;
} g_gps_cfg;

/* ---- IMU timestamp (for dt computation in build_imu_sample) ---- */
static uint32_t g_last_imu_us = 0;

/* ---- Counters ---- */
static uint32_t g_imu_samples = 0;

/* =========================================================================
 *  Default parameter sets
 * ========================================================================= */

static const ins_params_t PRESET_IMU_ONLY = {
    .gyro_noise          = 1.5e-3f,  .accel_noise         = 3.5e-2f,
    .gyro_bias_p_noise   = 1.0e-3f,  .accel_bias_p_noise  = 3.0e-4f,
    .align_tilt_rad      = 0.05f,    .align_vel  = 0.5f,    .align_pos = 2.0f,
    .fusion_mask         = 0x00,
    .still_threshold_rad = 0.02f,    .still_time_s = 5.0f,
};

static const ins_params_t PRESET_GNSS_INS = {
    .gyro_noise          = 1.5e-3f,  .accel_noise         = 3.5e-2f,
    .gyro_bias_p_noise   = 1.0e-3f,  .accel_bias_p_noise  = 3.0e-4f,
    .gps_pos_xy_noise    = 1.5f,     .gps_pos_z_noise = 3.0f,
    .gps_vel_noise       = 0.3f,     .gps_yaw_noise   = 0.08f,
    .align_tilt_rad      = 0.05f,    .align_vel  = 0.5f,    .align_pos = 2.0f,
    .fusion_mask         = 0x13,     /* POS | VEL | YAW */
    .still_threshold_rad = 0.02f,    .still_time_s = 5.0f,
};

/* =========================================================================
 *  IMU presets
 * ========================================================================= */

static const icm42688_config_t IMU_PRESET_DEFAULT = {
    .gyro_fs = ICM42688_GYRO_FS_2000, .accel_fs  = ICM42688_ACCEL_FS_16,
    .odr     = ICM42688_ODR_1KHZ,
    .gyro_lpf = ICM42688_GYRO_LPF_250HZ, .accel_lpf = ICM42688_ACCEL_LPF_250HZ,
    .mode = ICM42688_MODE_LN, .fifo_enable = false, .int_enable = true,
};

static const icm42688_config_t IMU_PRESET_HIGH_G = {
    .gyro_fs = ICM42688_GYRO_FS_2000, .accel_fs  = ICM42688_ACCEL_FS_16,
    .odr     = ICM42688_ODR_2KHZ,
    .gyro_lpf = ICM42688_GYRO_LPF_1KHZ, .accel_lpf = ICM42688_ACCEL_LPF_1KHZ,
    .mode = ICM42688_MODE_LN, .fifo_enable = false, .int_enable = true,
};

static const icm42688_config_t IMU_PRESET_LOW_NOISE = {
    .gyro_fs = ICM42688_GYRO_FS_250,  .accel_fs  = ICM42688_ACCEL_FS_8,
    .odr     = ICM42688_ODR_1KHZ,
    .gyro_lpf = ICM42688_GYRO_LPF_125HZ, .accel_lpf = ICM42688_ACCEL_LPF_125HZ,
    .mode = ICM42688_MODE_LN, .fifo_enable = false, .int_enable = true,
};

/* =========================================================================
 *  Internal helpers
 * ========================================================================= */

static void build_imu_sample(const icm42688_phy_data_t* imu, ins_imu_data_t* d)
{
    float dt = (g_last_imu_us == 0) ? 0.001f
              : (float)(imu->timestamp_us - g_last_imu_us) * 1e-6f;
    if (dt <= 0.0f || dt > 0.2f) dt = 0.001f;
    g_last_imu_us = imu->timestamp_us;

    d->timestamp_us = imu->timestamp_us;
    d->da[0] = imu->gyro_rad[0]  * dt;
    d->da[1] = imu->gyro_rad[1]  * dt;
    d->da[2] = imu->gyro_rad[2]  * dt;
    d->dv[0] = imu->accel_ms2[0] * dt;
    d->dv[1] = imu->accel_ms2[1] * dt;
    d->dv[2] = imu->accel_ms2[2] * dt;
    d->dt_angle    = dt;
    d->dt_velocity = dt;
}

/* =========================================================================
 *  Public:  nav_get_imu_config
 * ========================================================================= */

const icm42688_config_t* nav_get_imu_config(nav_imu_preset_t preset)
{
    switch (preset) {
        case NAV_IMU_CFG_HIGH_G:     return &IMU_PRESET_HIGH_G;
        case NAV_IMU_CFG_LOW_NOISE:  return &IMU_PRESET_LOW_NOISE;
        default:                     return &IMU_PRESET_DEFAULT;
    }
}

/* =========================================================================
 *  Public:  nav_try_gps_init
 * ========================================================================= */

bool nav_try_gps_init(const GPS_DATA_t* gps)
{
    if (gps == 0) return false;

    if (gps->fix_type < 3 || gps->num_sv < 5) return false;
    if (gps->h_acc > 50.0f || gps->v_acc > 100.0f) return false;

    if (!g_gps_cfg.origin_set) {
        g_gps_cfg.origin_lat = gps->latitude;
        g_gps_cfg.origin_lon = gps->longitude;
        g_gps_cfg.origin_alt = gps->altitude;
        g_gps_cfg.origin_set = true;

        g_ekf_params.origin_lat = gps->latitude;
        g_ekf_params.origin_lon = gps->longitude;
        g_ekf_params.origin_alt = gps->altitude;

        printf("[NAV] GPS origin locked: lat=%.7f lon=%.7f alt=%.1f\r\n",
               gps->latitude, gps->longitude, (double)gps->altitude);
    }

    if (g_gps_cfg.cfg_sample_count < 10) {
        g_gps_cfg.sum_hacc += gps->h_acc;
        g_gps_cfg.sum_vacc += gps->v_acc;
        g_gps_cfg.sum_sacc += gps->s_acc;
        g_gps_cfg.cfg_sample_count++;

        if (g_gps_cfg.cfg_sample_count == 10) {
            float avg_hacc = g_gps_cfg.sum_hacc / 10.0f;
            float avg_vacc = g_gps_cfg.sum_vacc / 10.0f;
            float avg_sacc = g_gps_cfg.sum_sacc / 10.0f;

            if (avg_hacc > 0.1f && avg_hacc < g_ekf_params.gps_pos_xy_noise)
                g_ekf_params.gps_pos_xy_noise = avg_hacc;
            if (avg_vacc > 0.2f && avg_vacc < g_ekf_params.gps_pos_z_noise)
                g_ekf_params.gps_pos_z_noise  = avg_vacc;
            if (avg_sacc > 0.02f && avg_sacc < g_ekf_params.gps_vel_noise)
                g_ekf_params.gps_vel_noise    = avg_sacc;

            if (g_mode == NAV_MODE_AUTO)
                g_ekf_params.fusion_mask = 0x13;

            g_gps_cfg.calib_done = true;

            printf("[NAV] GPS calibrated: hacc=%.2f vacc=%.2f sacc=%.3f "
                   "fusion_mask=0x%02X\r\n",
                   (double)avg_hacc, (double)avg_vacc, (double)avg_sacc,
                   (unsigned)g_ekf_params.fusion_mask);
        }
    }

    return g_gps_cfg.origin_set && g_gps_cfg.calib_done;
}

/* =========================================================================
 *  Public:  nav_align_begin
 * ========================================================================= */

void nav_align_begin(const nav_config_t* cfg)
{
    memset(&g_align_result, 0, sizeof(g_align_result));
    g_last_imu_us = 0;
    g_imu_samples = 0;

    g_mode = (cfg != 0) ? cfg->mode : NAV_MODE_AUTO;
    g_ekf_params = (g_mode == NAV_MODE_IMU_ONLY) ? PRESET_IMU_ONLY : PRESET_GNSS_INS;

    if (g_mode == NAV_MODE_AUTO)
        g_ekf_params.fusion_mask = 0x00;

    if (cfg != 0) {
        if (cfg->gyro_noise          > 0.0f) g_ekf_params.gyro_noise          = cfg->gyro_noise;
        if (cfg->accel_noise         > 0.0f) g_ekf_params.accel_noise         = cfg->accel_noise;
        if (cfg->gyro_bias_p_noise   > 0.0f) g_ekf_params.gyro_bias_p_noise   = cfg->gyro_bias_p_noise;
        if (cfg->accel_bias_p_noise  > 0.0f) g_ekf_params.accel_bias_p_noise  = cfg->accel_bias_p_noise;
        if (cfg->gps_pos_xy_noise    > 0.0f) g_ekf_params.gps_pos_xy_noise    = cfg->gps_pos_xy_noise;
        if (cfg->gps_pos_z_noise     > 0.0f) g_ekf_params.gps_pos_z_noise     = cfg->gps_pos_z_noise;
        if (cfg->gps_vel_noise       > 0.0f) g_ekf_params.gps_vel_noise       = cfg->gps_vel_noise;
        if (cfg->gps_yaw_noise       > 0.0f) g_ekf_params.gps_yaw_noise       = cfg->gps_yaw_noise;
        if (cfg->still_threshold_rad > 0.0f) g_ekf_params.still_threshold_rad = cfg->still_threshold_rad;
        if (cfg->still_time_s        > 0.0f) g_ekf_params.still_time_s        = cfg->still_time_s;

        if (cfg->origin_lat != 0.0 || cfg->origin_lon != 0.0) {
            g_ekf_params.origin_lat = cfg->origin_lat;
            g_ekf_params.origin_lon = cfg->origin_lon;
            g_ekf_params.origin_alt = cfg->origin_alt;
            g_gps_cfg.origin_set    = true;
            g_gps_cfg.origin_lat    = cfg->origin_lat;
            g_gps_cfg.origin_lon    = cfg->origin_lon;
            g_gps_cfg.origin_alt    = cfg->origin_alt;
        }
    }

    ins_init(&g_ekf_params);

    printf("[NAV] ALIGN begin: mode=%d still=%.1fs gyro<%.3f rad/s\r\n",
           (int)g_mode,
           (double)g_ekf_params.still_time_s,
           (double)g_ekf_params.still_threshold_rad);
}

/* =========================================================================
 *  Public:  nav_align_step
 * ========================================================================= */

bool nav_align_step(const icm42688_phy_data_t* imu)
{
    if (imu == 0) return ins_is_aligned();
    if (ins_is_aligned()) return true;

    ins_imu_data_t d;
    build_imu_sample(imu, &d);

    bool done = ins_try_align(&d);
    g_imu_samples++;

    if (done) {
        ins_nav_output_t out;
        ins_get_output(&out);

        g_align_result.gyro_bias[0]  = out.gyro_bias[0];
        g_align_result.gyro_bias[1]  = out.gyro_bias[1];
        g_align_result.gyro_bias[2]  = out.gyro_bias[2];
        g_align_result.accel_bias[0] = out.accel_bias[0];
        g_align_result.accel_bias[1] = out.accel_bias[1];
        g_align_result.accel_bias[2] = out.accel_bias[2];
        g_align_result.imu_samples   = g_imu_samples;
        g_align_result.mode          = (uint8_t)g_mode;

        printf("\r\n");
        printf("==================================================\r\n");
        printf("        INS ALIGNMENT COMPLETE\r\n");
        printf("--------------------------------------------------\r\n");
        printf("  Gyro bias  : %+9.5f %+9.5f %+9.5f rad/s\r\n",
               (double)out.gyro_bias[0], (double)out.gyro_bias[1],
               (double)out.gyro_bias[2]);
        printf("  Accel bias : %+9.5f %+9.5f %+9.5f m/s^2\r\n",
               (double)out.accel_bias[0], (double)out.accel_bias[1],
               (double)out.accel_bias[2]);
        printf("  Attitude   : R=%+7.2f  P=%+7.2f  Y=%+7.2f deg\r\n",
               (double)(out.euler[0] * 57.29578f),
               (double)(out.euler[1] * 57.29578f),
               (double)(out.euler[2] * 57.29578f));
        printf("  Tilt uncert: %.4f rad (%.2f deg)\r\n",
               (double)out.tilt_accuracy,
               (double)(out.tilt_accuracy * 57.3f));
        printf("  Samples    : %lu  (%.1f s @ 1kHz nominal)\r\n",
               (unsigned long)g_imu_samples,
               (double)g_imu_samples * 0.001);
        printf("  Nav mode   : %s\r\n",
               g_mode == NAV_MODE_IMU_ONLY ? "IMU_ONLY" :
               g_mode == NAV_MODE_GNSS_INS ? "GNSS_INS" : "AUTO");
        printf("==================================================\r\n\r\n");
    }

    return done;
}

void nav_get_align_result(nav_align_result_t* r)
{
    if (r != 0) *r = g_align_result;
}

/* =========================================================================
 *  Public:  nav_predict_imu  (1 kHz, ISR-safe)
 * ========================================================================= */

void nav_predict_imu(const icm42688_phy_data_t* imu)
{
    if (imu == 0) return;
    if (!ins_is_aligned()) return;

    ins_imu_data_t d;
    build_imu_sample(imu, &d);
    ins_feed_imu(&d);
    g_imu_samples++;
}

/* =========================================================================
 *  Public:  nav_fuse_gps  (20 Hz)
 * ========================================================================= */

void nav_fuse_gps(const GPS_DATA_t* gps)
{
    if (gps == 0) return;
    if (!ins_is_aligned()) return;

    ins_gps_data_t d;
    d.timestamp_us = (uint32_t)(gps->time * 1e6f);
    d.lat          = gps->latitude;
    d.lon          = gps->longitude;
    d.alt_msl      = gps->altitude;
    d.vel_ned[0]   = gps->vel_n;
    d.vel_ned[1]   = gps->vel_e;
    d.vel_ned[2]   = gps->vel_d;
    d.hacc         = gps->h_acc;
    d.vacc         = gps->v_acc;
    d.sacc         = gps->s_acc;
    d.fix_type     = gps->fix_type;
    d.num_sats     = gps->num_sv;

    ins_feed_gps(&d);
}

/* =========================================================================
 *  Public:  nav_fuse_wheel_odom  (40 Hz)
 * ========================================================================= */

void nav_fuse_wheel_odom(float speed_ms)
{
    if (!ins_is_aligned()) return;

    ins_wheel_odom_data_t d;
    d.timestamp_us = 0;
    d.speed_ms     = speed_ms;
    ins_feed_wheel_odom(&d);
}

/* =========================================================================
 *  Public:  nav_get_output / nav_is_ready / nav_reset
 * ========================================================================= */

void nav_get_output(ins_nav_output_t* out)
{
    if (out != 0) ins_get_output(out);
}

bool nav_is_ready(void)
{
    return ins_is_aligned();
}

void nav_reset(void)
{
    g_last_imu_us = 0;
    g_imu_samples = 0;

    if (g_gps_cfg.origin_set) {
        g_ekf_params.origin_lat = g_gps_cfg.origin_lat;
        g_ekf_params.origin_lon = g_gps_cfg.origin_lon;
        g_ekf_params.origin_alt = g_gps_cfg.origin_alt;
    }
    g_gps_cfg.cfg_sample_count = 0;
    g_gps_cfg.calib_done = false;

    ins_init(&g_ekf_params);
}
