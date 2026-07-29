/**********************************************************************************************************************
 * \file ins_middleware.c
 * \brief INS middleware — single-file implementation.
 *
 * Owns all device handles (IMU, GPS) and the EKF (via ins_c_api).
 * No internal state machine — delegates everything to ins_is_aligned().
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#include "ins_middleware.h"
#include "icm42688.h"
#include "t0009_gps.h"
#include "ins_c_api.h"
#include <string.h>
#include <stdio.h>

/* =========================================================================
 * 1.  Device handles (static — owned by this module)
 * ========================================================================= */

static icm42688_t  g_imu;
static t0009_t     g_gps;
static bool        g_imu_ok = false;
static bool        g_gps_ok = false;

/* ---- IMU timestamp for dt computation ---- */
static uint32_t    g_last_imu_us = 0;

/* =========================================================================
 * 2.  Default EKF parameters (ICM-42688-P tuned)
 * ========================================================================= */

static const ins_params_t EKF_PARAMS_DEFAULT = {
    .gyro_noise          = 1.5e-3f,
    .accel_noise         = 3.5e-2f,
    .gyro_bias_p_noise   = 1.0e-3f,
    .accel_bias_p_noise  = 3.0e-4f,
    .gps_pos_xy_noise    = 1.5f,
    .gps_pos_z_noise     = 3.0f,
    .gps_vel_noise       = 0.3f,
    .gps_yaw_noise       = 0.08f,
    .wheel_odom_noise    = 0.05f,
    .align_tilt_rad      = 0.05f,
    .align_vel           = 0.5f,
    .align_pos           = 2.0f,
    /* 轮速融合始终开启: 它不依赖 GPS, 而且恰恰是纯 IMU 阶段最需要的
     * 速度约束。GPS 各位在标定成功后再补上 (见 4c)。 */
    .fusion_mask         = INS_FUSE_WHEEL_ODOM,
    .still_threshold_rad = 0.02f,
    .still_time_s        = 5.0f,
};

/* =========================================================================
 * 3.  Internal helpers
 * ========================================================================= */

/** Convert icm42688_phy_data_t → ins_imu_data_t (gyro_rad→da, accel_ms2→dv). */
static void phy_to_imu(const icm42688_phy_data_t* phy, ins_imu_data_t* d)
{
    /* 首帧和异常值都回落到标称周期。这里原来写死 0.001f (1kHz 的假设),
     * 降 ODR 后会让这些帧少积分一半时间 —— 改用 INS_IMU_NOMINAL_DT_S。 */
    float dt = (g_last_imu_us == 0) ? INS_IMU_NOMINAL_DT_S
              : (float)(phy->timestamp_us - g_last_imu_us) * 1e-6f;
    if (dt <= 0.0f || dt > 0.2f) dt = INS_IMU_NOMINAL_DT_S;
    g_last_imu_us = phy->timestamp_us;

    d->timestamp_us = phy->timestamp_us;
    d->da[0] = phy->gyro_rad[0]  * dt;
    d->da[1] = phy->gyro_rad[1]  * dt;
    d->da[2] = phy->gyro_rad[2]  * dt;
    d->dv[0] = phy->accel_ms2[0] * dt;
    d->dv[1] = phy->accel_ms2[1] * dt;
    d->dv[2] = phy->accel_ms2[2] * dt;
    d->dt_angle    = dt;
    d->dt_velocity = dt;
}

/* =========================================================================
 * 4.  ins_mw_init  —  BLOCKING full initialisation
 * ========================================================================= */

bool ins_mw_init(void)
{
    ins_params_t   ekf_params = EKF_PARAMS_DEFAULT;
    int timeout;

    printf("=== INS Middleware Init ===\r\n");

    /* ---- 4a. IMU hardware init ---- */
    {
        /* ODR 必须与 ekf2::IMU_ODR_HZ 和 CCU60_CH1 的节拍周期一致:
         *   500 Hz  ↔  IMU_ODR_HZ = 500.0f  ↔  pit_ms_init(CCU60_CH1, 2)
         * 若 ODR 高于节拍率, 等于每 N 个样本只取 1 个 → 混叠;
         * 若低于节拍率, 会重复读到同一个样本 → 同一样本被积分多次。
         *
         * LPF 保持 125 Hz: 奈奎斯特要求 LPF < ODR/2 = 250 Hz, 满足。
         * 噪声参数不用重标定 —— σ = ARW × √ENBW 只取决于 LPF 带宽, 与 ODR 无关。 */
        static const icm42688_config_t imu_cfg = {
            .gyro_fs = ICM42688_GYRO_FS_250,  .accel_fs  = ICM42688_ACCEL_FS_8,
            .odr     = ICM42688_ODR_500HZ,
            .gyro_lpf = ICM42688_GYRO_LPF_125HZ, .accel_lpf = ICM42688_ACCEL_LPF_125HZ,
            .mode = ICM42688_MODE_LN, .fifo_enable = false, .int_enable = true,
        };
        if (!icm42688_init(&g_imu, &imu_cfg)) {
            printf("[INS] IMU init FAILED\r\n");
            return false;
        }
    }
    g_imu_ok = true;
    printf("[INS] IMU OK  (ICM-42688-P, 250dps/8g, 500Hz LN)\r\n");

    /* ---- 4b. GPS hardware init ---- */
    if (t0009_init(&g_gps, NULL)) {
        g_gps_ok = true;
        printf("[INS] GPS OK  (T0009 / u-blox M9)\r\n");
    } else {
        printf("[INS] GPS FAILED — will run IMU + wheel odom only\r\n");
        /* 清掉 GPS 各位, 保留轮速 */
        ekf_params.fusion_mask &= ~(uint32_t)(INS_FUSE_GPS_POS |
                                              INS_FUSE_GPS_VEL |
                                              INS_FUSE_GPS_YAW);
    }

    /* ---- 4c. GPS initialisation (origin lock + noise calibration) ----
     *     Only if GPS hardware is present.  Poll with ~10s timeout. */
    if (g_gps_ok) {
        printf("[INS] Waiting GPS fix + calib (timeout ~10s)...\r\n");

        bool   gps_ready = false;
        int    gps_calib_count = 0;
        double origin_lat = 0, origin_lon = 0;
        float  sum_hacc = 0, sum_vacc = 0, sum_sacc = 0;
        bool   origin_set = false;

        timeout = 0;
        while (!gps_ready && timeout < 10000000) {
            if (t0009_data_ready(&g_gps)) {
                GPS_DATA_t pvt;
                if (t0009_get_pvt(&g_gps, &pvt)) {
                    /* quality gate */
                    if (pvt.fix_type >= 3 && pvt.num_sv >= 5
                        && pvt.h_acc < 50.0f && pvt.v_acc < 100.0f) {

                        /* origin lock (first good fix) */
                        if (!origin_set) {
                            origin_lat = pvt.latitude;
                            origin_lon = pvt.longitude;
                            ekf_params.origin_lat = pvt.latitude;
                            ekf_params.origin_lon = pvt.longitude;
                            ekf_params.origin_alt = pvt.altitude;
                            origin_set = true;
                            printf("[INS] GPS origin: lat=%.7f lon=%.7f alt=%.1f\r\n",
                                   pvt.latitude, pvt.longitude, (double)pvt.altitude);
                        }

                        /* noise calibration (10 fixes) */
                        if (gps_calib_count < 10) {
                            sum_hacc += pvt.h_acc;
                            sum_vacc += pvt.v_acc;
                            sum_sacc += pvt.s_acc;
                            gps_calib_count++;

                            if (gps_calib_count == 10) {
                                float ah = sum_hacc / 10.0f;
                                float av = sum_vacc / 10.0f;
                                float as = sum_sacc / 10.0f;
                                if (ah > 0.1f && ah < ekf_params.gps_pos_xy_noise)
                                    ekf_params.gps_pos_xy_noise = ah;
                                if (av > 0.2f && av < ekf_params.gps_pos_z_noise)
                                    ekf_params.gps_pos_z_noise = av;
                                if (as > 0.02f && as < ekf_params.gps_vel_noise)
                                    ekf_params.gps_vel_noise = as;
                                /* 用 |= 而不是 =, 否则会把 4a 里已经置上的
                                 * INS_FUSE_WHEEL_ODOM 冲掉 —— 原来写死 0x13
                                 * 就是这个问题, 轮速融合一直是静默失效的。 */
                                ekf_params.fusion_mask |= INS_FUSE_GPS_POS |
                                                          INS_FUSE_GPS_VEL |
                                                          INS_FUSE_GPS_YAW;
                                gps_ready = true;
                                printf("[INS] GPS calib: hacc=%.2f vacc=%.2f sacc=%.3f "
                                       "mask=0x%02X\r\n",
                                       (double)ah, (double)av, (double)as,
                                       (unsigned)ekf_params.fusion_mask);
                            }
                        }
                    }
                }
            }
            timeout++;
        }
        if (!gps_ready) {
            printf("[INS] GPS timeout — proceeding IMU-only\r\n");
        }
    }

    /* ---- 4d. EKF init + blocking IMU alignment ----
     *     Vehicle MUST be stationary.  自由轮询 IMU (非定时)。
     *     doTiltAlign() internally: accumulates 5s stillness → captures
     *     gyro/accel bias → calculates IMU mounting → resets attitude to
     *     level → transitions to MODE_NAVIGATION. */
    ins_init(&ekf_params);
    g_last_imu_us = 0;

    printf("[INS] IMU alignment: keep vehicle STILL for %.0fs...\r\n",
           (double)ekf_params.still_time_s);

    uint32_t align_samples = 0;
    timeout = 0;

    while (!ins_is_aligned()) {
        icm42688_phy_data_t phy;

        if (icm42688_read_phy(&g_imu, &phy)) {
            ins_imu_data_t d;
            phy_to_imu(&phy, &d);
            ins_try_align(&d);
            align_samples++;
        }

        if (++timeout > 15000) {
            printf("[INS] ALIGN TIMEOUT! Check IMU, ensure stillness.\r\n");
            return false;
        }
    }

    /* ---- 4e. Print alignment report ---- */
    {
        ins_nav_output_t out;
        ins_get_output(&out);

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
        printf("  Samples    : %lu  (~%.1f s)\r\n",
               (unsigned long)align_samples, (double)align_samples * 0.001);
        printf("==================================================\r\n\r\n");
    }

    /* reset dt tracking for clean navigation start */
    g_last_imu_us = 0;

    printf("[INS] Init complete — NAVIGATING\r\n");
    return true;
}

/* =========================================================================
 * 5.  ins_mw_predict  —  500 Hz 节拍 (predict only, 车辆约束已分离)
 * ========================================================================= */

void ins_mw_predict(void)
{
    icm42688_phy_data_t phy;

    if (!g_imu_ok)            return;
    if (!ins_is_aligned())    return;

    if (icm42688_read_phy(&g_imu, &phy)) {
        ins_imu_data_t d;
        phy_to_imu(&phy, &d);
        ins_feed_imu(&d);     // predict only (vehicle constraints moved to ins_mw_vehicle_fuse)
    }
}

/* =========================================================================
 * 6.  ins_mw_vehicle_fuse  —  200 Hz  (车辆运动约束: stillness+gravity+ZUPT+ZARU)
 * ========================================================================= */

void ins_mw_vehicle_fuse(void)
{
    if (!ins_is_aligned())    return;

    ins_feed_vehicle_constraints();
}

/* =========================================================================
 * 8.  ins_mw_gps_fuse  —  20 Hz
 * ========================================================================= */

void ins_mw_gps_fuse(void)
{
    if (!g_gps_ok)            return;
    if (!ins_is_aligned())    return;

    if (t0009_data_ready(&g_gps)) {
        GPS_DATA_t pvt;
        if (t0009_get_pvt(&g_gps, &pvt)) {
            ins_gps_data_t d;
            d.timestamp_us = (uint32_t)(pvt.time * 1e6f);
            d.lat          = pvt.latitude;
            d.lon          = pvt.longitude;
            d.alt_msl      = pvt.altitude;
            d.vel_ned[0]   = pvt.vel_n;
            d.vel_ned[1]   = pvt.vel_e;
            d.vel_ned[2]   = pvt.vel_d;
            d.hacc         = pvt.h_acc;
            d.vacc         = pvt.v_acc;
            d.sacc         = pvt.s_acc;
            d.fix_type     = pvt.fix_type;
            d.num_sats     = pvt.num_sv;
            ins_feed_gps(&d);
        }
    }
}

/* =========================================================================
 * 8b. ins_mw_gps_uart_isr  —  GPS UART (ASCLIN3) RX 中断回调
 *
 *  绑定在 user/isr.c 的 uart3_rx_isr 里。t0009_uart_isr() 会把 UART FIFO
 *  里的字节全部抽干并逐个喂给 UBX 帧解析状态机, 收满一帧 NAV-PVT 后置
 *  dev->new_data, 主循环的 ins_mw_gps_fuse() 再来取。
 *
 *  由 CPU1 执行 (isr_config.h: UART3_INT_SERVICE = IfxSrc_Tos_cpu1),
 *  与 g_gps / EKF 同核。
 * ========================================================================= */

void ins_mw_gps_uart_isr(void)
{
    t0009_uart_isr(&g_gps);
}

/* =========================================================================
 * 9.  ins_mw_odom_fuse  —  40 Hz
 * ========================================================================= */

void ins_mw_odom_fuse(float speed_ms)
{
    if (!ins_is_aligned()) return;

    ins_wheel_odom_data_t d;
    d.timestamp_us = 0;
    d.speed_ms     = speed_ms;
    ins_feed_wheel_odom(&d);
}

/* =========================================================================
 * 10.  ins_mw_get_output / ins_mw_is_ready
 * ========================================================================= */

void ins_mw_get_output(ins_mw_output_t* out)
{
    ins_nav_output_t ekf;

    if (!out) return;
    memset(out, 0, sizeof(*out));

    ins_get_output(&ekf);

    out->quat[0]  = ekf.quat[0];   out->quat[1]  = ekf.quat[1];
    out->quat[2]  = ekf.quat[2];   out->quat[3]  = ekf.quat[3];
    out->euler[0] = ekf.euler[0];  out->euler[1] = ekf.euler[1];
    out->euler[2] = ekf.euler[2];
    out->vn = ekf.vn;  out->ve = ekf.ve;  out->vd = ekf.vd;
    out->pn = ekf.pn;  out->pe = ekf.pe;  out->pd = ekf.pd;
    out->gyro_bias[0]  = ekf.gyro_bias[0];
    out->gyro_bias[1]  = ekf.gyro_bias[1];
    out->gyro_bias[2]  = ekf.gyro_bias[2];
    out->accel_bias[0] = ekf.accel_bias[0];
    out->accel_bias[1] = ekf.accel_bias[1];
    out->accel_bias[2] = ekf.accel_bias[2];
    out->gyro_norm      = ekf.gyro_norm;
    out->accel_norm     = ekf.accel_norm;
    out->tilt_accuracy    = ekf.tilt_accuracy;
    out->heading_accuracy = ekf.heading_accuracy;
    out->filter_mode   = ekf.filter_mode;
    out->sensor_health = ekf.sensor_health;
    out->ready         = ins_is_aligned();
}

bool ins_mw_is_ready(void)
{
    return ins_is_aligned();
}

/* =========================================================================
 * 11.  ins_mw_print  —  serial debug dump (NOT ISR-safe)
 * ========================================================================= */

void ins_mw_print(void)
{
    ins_mw_output_t o;
    ins_mw_get_output(&o);

    printf("[NAV] R=%+6.1f P=%+6.1f Y=%+6.1f deg  "
           "v=(%+.2f,%+.2f,%+.2f) m/s  "
           "p=(%+.2f,%+.2f,%+.2f) m\r\n",
           (double)(o.euler[0] * 57.3f),
           (double)(o.euler[1] * 57.3f),
           (double)(o.euler[2] * 57.3f),
           (double)o.vn, (double)o.ve, (double)o.vd,
           (double)o.pn, (double)o.pe, (double)o.pd);

    printf("       gyro=(%+.2f,%+.2f,%+.2f) rad/s  "
           "accel=(%+.2f,%+.2f,%+.2f) m/s^2  "
           "gb=(%+.4f,%+.4f,%+.4f)  health=0x%02X\r\n",
           (double)o.gyro_norm, 0.0, 0.0,    // accel uses norm
           (double)o.accel_norm, 0.0, 0.0,
           (double)o.gyro_bias[0], (double)o.gyro_bias[1], (double)o.gyro_bias[2],
           (unsigned)o.sensor_health);
}
