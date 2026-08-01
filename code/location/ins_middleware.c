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

/* ---- 跨核原始 IMU 快照 (CPU1 写, CPU0 读) ---- */
static volatile ins_mw_raw_imu_t g_raw_imu = {0};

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

    /* 跨核快照: 保存芯片轴原始物理量 + 车体轴 (当前无重映射, 二者相同) */
    g_raw_imu.seq++;
    g_raw_imu.accel_chip[0] = phy->accel_ms2[0];
    g_raw_imu.accel_chip[1] = phy->accel_ms2[1];
    g_raw_imu.accel_chip[2] = phy->accel_ms2[2];
    g_raw_imu.gyro_chip[0]  = phy->gyro_rad[0];
    g_raw_imu.gyro_chip[1]  = phy->gyro_rad[1];
    g_raw_imu.gyro_chip[2]  = phy->gyro_rad[2];
    /* body = chip (无重映射时), 后续加了 ins_axis_remap 后这里会不同 */
    g_raw_imu.accel_body[0] = phy->accel_ms2[0];
    g_raw_imu.accel_body[1] = phy->accel_ms2[1];
    g_raw_imu.accel_body[2] = phy->accel_ms2[2];
    g_raw_imu.gyro_body[0]  = phy->gyro_rad[0];
    g_raw_imu.gyro_body[1]  = phy->gyro_rad[1];
    g_raw_imu.gyro_body[2]  = phy->gyro_rad[2];
    g_raw_imu.seq++;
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
         * 噪声参数不用重标定 —— σ = ARW × √ENBW 只取决于 LPF 带宽, 与 ODR 无关。
         *
         * ---- 量程: 陀螺 ±500 dps / 加计 ±8 g ----
         *
         * 陀螺从 ±250 改到 ±500 dps 的理由是余量:
         *   路径跟踪的角速度上限 PATH_MAX_OMEGA_RADS = 3.0 rad/s = 172 dps,
         *   ±250 只剩 1.45 倍余量。倒车入库贴着机械限位转、压到坎或轮子打滑时
         *   的瞬时角速度很容易冲过 250 —— 陀螺一旦饱和, 那一段的角增量就是错的,
         *   姿态积分会留下不可恢复的偏差 (饱和不像噪声, 不会被 EKF 平均掉)。
         *   ±500 给到 2.9 倍余量。
         *
         * 代价可以忽略, 不需要重标定 gyro_noise:
         *   量程翻倍 → LSB 从 250/32768 = 1.33e-4 rad/s 翻到 2.66e-4 rad/s,
         *   量化噪声 σ = LSB/√12: 3.8e-5 → 7.7e-5 rad/s。
         *   而配置的 gyro_noise = 1.5e-3 rad/s (由 ARW 和 LPF 带宽决定, 与量程
         *   无关), 二者正交合成 √(1.5e-3² + 7.7e-5²) ≈ 1.502e-3 —— 只涨 0.13%。
         *   静止检测门限 gyro_threshold = 0.03 rad/s 也远大于量化噪声, 不用动。
         *
         * 加计维持 ±8 g: 地面车正常 <1 g, 8 g 已覆盖过坎冲击, 再放大只会白扔
         * 分辨率 (加计分辨率直接影响重力对准的俯仰/横滚精度)。
         *
         * 换算是自动的: icm42688_init() 按 .gyro_fs 查表算 dev->gyro_scale_rad,
         * raw_to_phy() 用的就是它, 没有任何写死 250 的地方。 */
        static const icm42688_config_t imu_cfg = {
            .gyro_fs = ICM42688_GYRO_FS_500,  .accel_fs  = ICM42688_ACCEL_FS_8,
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
    printf("[INS] IMU OK  (ICM-42688-P, 500dps/8g, 500Hz LN)\r\n");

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

    /* 两道独立的看门狗:

     *  a) 样本超时 —— 车一直不静止, 对准迟迟完不成。
     *     必须按 *样本数* 记 (等价于真实时间), 不能按循环次数:
     *     加了 data_ready 闸之后, 没有新样本的那些循环几乎不花时间,
     *     循环次数与真实时间彻底脱钩。
     *     旧代码的 15000 次循环 ≈ 5.2s, 而对准本身就要 5s 静止 ——
     *     用户日志里 samples=14465 才完成, 离超时只差 535 次, 一直是
     *     踩着线过的。这里按 ODR 折算成 30s, 留足余量。

     *  b) 空转超时 —— IMU 挂了 / SPI 不通, data_ready 永远为假。
     *     这一路同样不能数裸循环次数 (与 4c 的 GPS 等待同一个坑):
     *     空转一轮的耗时取决于编译优化和 SPI 时钟, -O0 与 -O2 能差好几倍。
     *     所以没数据时插一个 100us 的等待, 让 spin 计数变成"0.1ms 一格"。
     *     100us 对 500Hz(2000us 周期) 的 ODR 是 20 倍过采样, 不会漏样本。 */
    const uint32_t ALIGN_POLL_US         = 100u;
    const uint32_t ALIGN_TIMEOUT_SAMPLES = (uint32_t)(30.0f * INS_IMU_ODR_HZ);
    const uint32_t ALIGN_TIMEOUT_SPINS   = 60u * (1000000u / ALIGN_POLL_US);

    /* 用独立的 uint32 计数, 不复用上面那个 int timeout, 避免有符号/无符号混比。 */
    uint32_t align_samples = 0;
    uint32_t align_spins   = 0;

    while (!ins_is_aligned()) {
        icm42688_phy_data_t phy;

        /* 只消费新样本 —— 见上方说明。
         * 不判数据就绪就会把 *同一个* 样本反复喂给 EKF ——
         * ODR=500Hz 时每个样本被读约 6 次, 200Hz 时约 14 次。

         * 后果不是积分错误 (dt 取自真实时间戳, ∫a·dt 拆成几段总量不变),
         * 而是:
         *   - bias_capture.count 按读取次数涨, 与 min_count 的
         *     "N 个独立样本" 语义脱节, 那道门形同虚设;
         *   - 重复样本的噪声完全相关, 却被当成独立观测, 零偏估计的
         *     有效样本数被高估, 协方差偏乐观。 */
        if (!icm42688_data_ready(&g_imu)) {
            system_delay_us(ALIGN_POLL_US);     /* 把 spin 计数钉到真实时间 */
        }
        else if (icm42688_read_phy(&g_imu, &phy)) {
            ins_imu_data_t d;
            phy_to_imu(&phy, &d);
            ins_try_align(&d);

            if (++align_samples > ALIGN_TIMEOUT_SAMPLES) {
                printf("[INS] ALIGN TIMEOUT after %lu samples — "
                       "vehicle not still?\r\n",
                       (unsigned long)align_samples);
                return false;
            }

            /* 每 500 样本 (~1s) 打印原始芯片轴数据, 用于确认 IMU 安装方向 */
            if ((align_samples % 500u) == 0u) {
                printf("[AXIS] chip a=(%+6.2f,%+6.2f,%+6.2f) "
                       "g=(%+6.2f,%+6.2f,%+6.2f)  "
                       "samples=%lu\r\n",
                       (double)phy.accel_ms2[0],
                       (double)phy.accel_ms2[1],
                       (double)phy.accel_ms2[2],
                       (double)phy.gyro_rad[0],
                       (double)phy.gyro_rad[1],
                       (double)phy.gyro_rad[2],
                       (unsigned long)align_samples);
            }
        }

        if (++align_spins > ALIGN_TIMEOUT_SPINS) {
            printf("[INS] ALIGN TIMEOUT: no IMU data (samples=%lu) — "
                   "check SPI / data-ready.\r\n",
                   (unsigned long)align_samples);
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
        /* 换算成秒必须除 ODR, 不能写死 0.001 —— 又一处隐含 "ODR 恒为 1kHz"
         * 的假设。加了 data_ready 闸之后 samples 才真正等于样本数, 这个秒数
         * 也才第一次是可信的。 */
        printf("  Samples    : %lu  (~%.1f s @%.0fHz)\r\n",
               (unsigned long)align_samples,
               (double)align_samples / (double)INS_IMU_ODR_HZ,
               (double)INS_IMU_ODR_HZ);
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
 * 10c.  ins_mw_get_raw_imu  —  跨核读取原始 IMU 数据 (CPU0 用)
 * ========================================================================= */

void ins_mw_get_raw_imu(ins_mw_raw_imu_t* out)
{
    if (!out) return;

    for (int retry = 0; retry < 8; ++retry) {
        uint32_t s0 = g_raw_imu.seq;
        if (s0 & 1u) continue;                  /* 写入中 */

        out->seq = s0;
        out->accel_chip[0] = g_raw_imu.accel_chip[0];
        out->accel_chip[1] = g_raw_imu.accel_chip[1];
        out->accel_chip[2] = g_raw_imu.accel_chip[2];
        out->gyro_chip[0]  = g_raw_imu.gyro_chip[0];
        out->gyro_chip[1]  = g_raw_imu.gyro_chip[1];
        out->gyro_chip[2]  = g_raw_imu.gyro_chip[2];
        out->accel_body[0] = g_raw_imu.accel_body[0];
        out->accel_body[1] = g_raw_imu.accel_body[1];
        out->accel_body[2] = g_raw_imu.accel_body[2];
        out->gyro_body[0]  = g_raw_imu.gyro_body[0];
        out->gyro_body[1]  = g_raw_imu.gyro_body[1];
        out->gyro_body[2]  = g_raw_imu.gyro_body[2];

        if (g_raw_imu.seq == s0) return;        /* 一致 */
    }
    out->seq = 0;   /* 失败 */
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

//    printf("ab=(%+.4f,%+.4f,%+.4f) m/s2  "
//           "gb=(%+.4f,%+.4f,%+.4f) rad/s\r\n",
//           (double)o.accel_bias[0], (double)o.accel_bias[1], (double)o.accel_bias[2],
//           (double)o.gyro_bias[0], (double)o.gyro_bias[1], (double)o.gyro_bias[2]);
}
