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
 * 2b. IMU 轴重映射 —— 芯片坐标系 → 车体 FRD (x前 / y右 / z下)
 *
 *  为什么必须手工配这个:
 *    EKF 在静止对准结束时会调 mounting.setFromGravity(), 但那是从 *重力*
 *    反解安装姿态, 重力只提供 2 个自由度 (roll, pitch) —— 绕重力轴的那一
 *    转 (yaw) 在数学上根本不可观测。setFromGravity() 里直接把 yaw 当 0 用:
 *        roll = atan2(gy,gz);  pitch = -asin(gx);   // yaw 恒为 0
 *    所以 IMU 若绕竖直轴装偏了, 对准照样报 R=0 P=0 "成功", 而所有水平运动
 *    在导航系里整体旋转了那个偏角。偏 180° 就表现为"前后运动符号相反",
 *    偏 90° 表现为"前进跑到另一根轴上"。
 *
 *  同理: 车水平静止时 ax≈ay≈0, 只有 az≈g 起作用, 所以静止对准对水平两轴的
 *  符号/排列完全免疫 —— R/P 归零只证明 Z 轴对了, 证明不了 X/Y。
 *
 *  确定实际轴向的方法见 ins_mw_print_axis() 的注释 (抬车头/抬右侧各一次)。
 *
 *  配置方式: 每个车体轴写"取芯片的第几个轴 (0=X,1=Y,2=Z)"和"符号"。
 *  必须是一个 *有符号置换* —— 三个 SRC 互不相同, 否则等于把某轴丢掉。
 * ========================================================================= */

#define INS_AXIS_FWD_SRC    (0)        /* 车体 X (前) 取芯片轴号 */
#define INS_AXIS_FWD_SIGN   (+1.0f)
#define INS_AXIS_RIGHT_SRC  (1)        /* 车体 Y (右) 取芯片轴号 */
#define INS_AXIS_RIGHT_SIGN (+1.0f)
#define INS_AXIS_DOWN_SRC   (2)        /* 车体 Z (下) 取芯片轴号 */
#define INS_AXIS_DOWN_SIGN  (+1.0f)

/* 常见取值 (芯片已经是 z 朝下、只是绕竖直轴装偏时, 只需改 X/Y 两行):
 *
 *   芯片 X 朝车头 (无偏转)   FWD=(0,+1)  RIGHT=(1,+1)  DOWN=(2,+1)
 *   芯片 X 朝车尾 (偏 180°)  FWD=(0,-1)  RIGHT=(1,-1)  DOWN=(2,+1)
 *   芯片 X 朝车右 (偏 +90°)  FWD=(1,-1)  RIGHT=(0,+1)  DOWN=(2,+1)
 *   芯片 X 朝车左 (偏 -90°)  FWD=(1,+1)  RIGHT=(0,-1)  DOWN=(2,+1)
 *
 * 注意 180° 那行 Y 也要跟着取反 —— 绕 Z 转 180° 是 (x,y,z)->(-x,-y,z),
 * 只翻 X 不翻 Y 会得到一个左手系, 姿态解算会彻底错乱。
 * 判据: SIGN 三者相乘, 且 SRC 为偶置换时应为 +1 (见下方 remap 的注释)。 */

/* =========================================================================
 * 3.  Internal helpers
 * ========================================================================= */

/** 按上面的配置把芯片三轴重排到车体 FRD。in/out 可以是同一数组之外的缓冲。 */
static void ins_axis_remap(const float in[3], float out[3])
{
    out[0] = INS_AXIS_FWD_SIGN   * in[INS_AXIS_FWD_SRC];
    out[1] = INS_AXIS_RIGHT_SIGN * in[INS_AXIS_RIGHT_SRC];
    out[2] = INS_AXIS_DOWN_SIGN  * in[INS_AXIS_DOWN_SRC];
}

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

    /* 芯片轴 → 车体 FRD。陀螺和加计必须用 *同一个* 变换, 否则姿态和比力
     * 不在同一个坐标系里, EKF 会把两者的不一致当成机动量吸收掉。 */
    {
        float g_body[3], a_body[3];
        ins_axis_remap(phy->gyro_rad,  g_body);
        ins_axis_remap(phy->accel_ms2, a_body);

        d->da[0] = g_body[0] * dt;
        d->da[1] = g_body[1] * dt;
        d->da[2] = g_body[2] * dt;
        d->dv[0] = a_body[0] * dt;
        d->dv[1] = a_body[1] * dt;
        d->dv[2] = a_body[2] * dt;
    }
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
     *
     *  超时必须用真实时间, 不能数循环次数。
     *  原来是 `while (!gps_ready && timeout < 10000000)`, 每轮 timeout++,
     *  靠"一千万次空转差不多是 10 秒"来当秒表 —— 这个等式只在 -O0 下成立。
     *  开 -O2 后同样的一千万次只要一两秒, GPS 还没攒够 10 个定位就判超时,
     *  表现为"明明打印了 GPS origin 却总是进不了 GPS 模式"。
     *  (u-blox M9 的 NAV-PVT 默认 1Hz, 攒 10 个本来就要 10 秒)
     *
     *  改为每轮 system_delay_ms(1) 把节奏钉死, timeout 直接就是毫秒数,
     *  与编译优化无关。1kHz 轮询对 1~20Hz 的 NAV-PVT 是 50 倍余量。 */
    if (g_gps_ok) {
        printf("[INS] Waiting GPS fix + calib (timeout %ds)...\r\n",
               INS_GPS_WAIT_MS / 1000);

        bool   gps_ready = false;
        int    gps_calib_count = 0;
        double origin_lat = 0, origin_lon = 0;
        float  sum_hacc = 0, sum_vacc = 0, sum_sacc = 0;
        bool   origin_set = false;

        /* 最近一帧的质量指标 —— 用于超时时给出可诊断的原因。
         * 原来没过质量门的帧被静默丢弃, 超时只说一句 "GPS timeout",
         * 完全看不出是没数据、还是星数不够、还是精度不达标。 */
        int    last_fix = -1, last_sv = -1, pvt_seen = 0;
        float  last_hacc = -1.0f;
        int    next_report_ms = INS_GPS_REPORT_MS;

        timeout = 0;
        while (!gps_ready && timeout < INS_GPS_WAIT_MS) {
            if (t0009_data_ready(&g_gps)) {
                GPS_DATA_t pvt;
                if (t0009_get_pvt(&g_gps, &pvt)) {
                    pvt_seen++;
                    last_fix  = pvt.fix_type;
                    last_sv   = pvt.num_sv;
                    last_hacc = pvt.h_acc;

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
            /* 等待期间周期性播报, 让"卡在哪一步"当场可见 */
            if (timeout >= next_report_ms) {
                next_report_ms += INS_GPS_REPORT_MS;
                printf("[INS] GPS wait %ds: pvt=%d fix=%d sv=%d hacc=%.1fm "
                       "good=%d/10\r\n",
                       timeout / 1000, pvt_seen, last_fix, last_sv,
                       (double)last_hacc, gps_calib_count);
            }

            system_delay_ms(1);     /* 节奏钉死: timeout 即毫秒 */
            timeout++;
        }

        /* ---- 超时后的降级策略 ----
         *
         *  原来只有"攒满 10 个合格定位"这一条路: 差一个都算彻底失败, 直接
         *  退回纯 IMU, GPS 一整趟都不用。这是把 *可选的优化* 当成了 *必要
         *  条件* —— 那 10 帧只是用来把噪声参数调得更紧一点, 而 GPS 融合真正
         *  需要的只有原点。原点在第一帧合格定位时就锁上了。
         *
         *  改为三档:
         *      攒满 10 帧      -> 用实测噪声, 最好
         *      >=1 帧且有原点  -> 用默认噪声开 GPS, 仍然可用
         *      连原点都没有    -> 才退回纯 IMU
         *  中间这一档正是室内/弱信号最常见的情况。 */
        if (!gps_ready) {
            if (origin_set) {
                ekf_params.fusion_mask |= INS_FUSE_GPS_POS |
                                          INS_FUSE_GPS_VEL |
                                          INS_FUSE_GPS_YAW;
                gps_ready = true;
                printf("[INS] GPS partial calib (%d/10 fixes in %dms) — "
                       "using default noise, mask=0x%02X\r\n",
                       gps_calib_count, timeout,
                       (unsigned)ekf_params.fusion_mask);
            } else {
                printf("[INS] GPS timeout after %dms — proceeding IMU-only\r\n"
                       "      pvt=%d fix=%d sv=%d hacc=%.1fm  "
                       "(need fix>=3 sv>=5 hacc<50)\r\n",
                       timeout, pvt_seen, last_fix, last_sv, (double)last_hacc);
                if (pvt_seen == 0) {
                    printf("      pvt=0 -> 一帧都没收到, 查 UART3 接线 / "
                           "ins_mw_gps_uart_isr 是否绑定\r\n");
                }
            }
        }
    }

    /* ---- 4d. EKF init + blocking IMU alignment ----
     *     Vehicle MUST be stationary.  自由轮询 IMU (非定时)。
     *     doTiltAlign() internally: accumulates 5s stillness → captures
     *     gyro/accel bias → calculates IMU mounting → resets attitude to
     *     level → transitions to MODE_NAVIGATION.
     *
     *     必须用 icm42688_data_ready() 闸一道:
     *     这个循环是自由轮询的, SPI 能跑多快就读多快 (实测约 2900 次/秒),
     *     远高于 ODR。不判数据就绪就会把 *同一个* 样本反复喂给 EKF ——
     *     ODR=500Hz 时每个样本被读约 6 次, 200Hz 时约 14 次。
     *
     *     后果不是积分错误 (dt 取自真实时间戳, ∫a·dt 拆成几段总量不变),
     *     而是:
     *       - bias_capture.count 按读取次数涨, 与 min_count 的
     *         "N 个独立样本" 语义脱节, 那道门形同虚设 (实测 samples 与
     *         still_timer 之比恒为 ~2894/s, 与 ODR 无关, 就是这个原因);
     *       - 重复样本的噪声完全相关, 却被当成独立观测, 零偏估计的
     *         有效样本数被高估, 协方差偏乐观。 */
    ins_init(&ekf_params);
    g_last_imu_us = 0;

    printf("[INS] IMU alignment: keep vehicle STILL for %.0fs...\r\n",
           (double)ekf_params.still_time_s);

    /* 两道独立的看门狗, 分别对应两种失败:
     *
     *  a) 样本超时 —— 车一直不静止, 对准迟迟完不成。
     *     必须按 *样本数* 记 (等价于真实时间), 不能按循环次数:
     *     加了 data_ready 闸之后, 没有新样本的那些循环几乎不花时间,
     *     循环次数与真实时间彻底脱钩。
     *     旧代码的 15000 次循环 ≈ 5.2s, 而对准本身就要 5s 静止 ——
     *     用户日志里 samples=14465 才完成, 离超时只差 535 次, 一直是
     *     踩着线过的。这里按 ODR 折算成 30s, 留足余量。
     *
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

        /* 只消费新样本 —— 见上方说明。 */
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
         * 的假设 (同第 36 项的 min_count)。加了 data_ready 闸之后 samples
         * 才真正等于样本数, 这个秒数也才第一次是可信的。 */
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
 * 10b. ins_mw_print_axis  —  轴向标定用的原始三轴打印 (NOT ISR-safe)
 *
 *  ins_mw_print() 只给出 accel_norm / gyro_norm 的模值, 模值对轴的排列和
 *  符号完全不敏感, 所以查不了装反的问题。这里直接打芯片三轴的物理量。
 *
 *  唯一要记的规则:
 *      加速度计静止时测的是比力 f = -g_vec, 所以 *朝天的那个轴读 +g*。
 *      z 朝下 => az 静止读 -9.8 (不是 +9.8!)。
 *      抬起哪一侧, 哪一侧对应的轴读数就往 *正* 走。
 *
 *  用法 —— 车静止, 在 CPU0 主循环里以 2~5Hz 调用, 做四个动作:
 *
 *    1) 车水平放平
 *         chip=(...)  只有一个轴约 ±9.8, 它就是芯片的竖直轴。
 *                     读 -9.8 说明该轴朝下, 读 +9.8 说明朝上。
 *         body=(...)  配好后这一行必须是 (0, 0, -9.8)。
 *                     若得到 +9.8, 是 DOWN_SIGN 反了 —— 此时对准会把车判成
 *                     倒扣的 (roll≈180°), 正是第一阶段 mounting roll=-176° 的成因。
 *
 *    2) 抬起车头 (车尾着地, 绕右轴上仰 = pitch 正)
 *         body 的 x 应变 *正* (约 +g·sinθ), 抬得越高越正。
 *         若变负 -> FWD_SIGN 反了; 若变化落在 y 上 -> FWD_SRC 选错了轴。
 *
 *    3) 抬起车身右侧 (左侧着地)
 *         body 的 y 应变 *正*。符号反 -> RIGHT_SIGN; 落在 x 上 -> RIGHT_SRC。
 *
 *    4) 原地把车头向右转 (俯视顺时针)
 *         右转的角速度矢量按右手定则指向地面, z 朝下故 body gz 应为 *正*。
 *         为负说明 DOWN_SIGN 反了 (z 其实朝上)。
 *
 *  数值已用独立程序核对 (FRD, pitch=+20°): accel=(+3.36, 0, -9.22),
 *  代回 setFromGravity() 得 R=0 P=+20 —— 与 EKF 的约定一致。
 * ========================================================================= */

void ins_mw_print_axis(void)
{
    icm42688_phy_data_t phy;
    float a_body[3], g_body[3];

    if (!g_imu_ok) { printf("[AXIS] IMU not ready\r\n"); return; }
    if (!icm42688_read_phy(&g_imu, &phy)) { printf("[AXIS] read fail\r\n"); return; }

    ins_axis_remap(phy.accel_ms2, a_body);
    ins_axis_remap(phy.gyro_rad,  g_body);

    printf("[AXIS] chip a=(%+6.2f,%+6.2f,%+6.2f) g=(%+6.2f,%+6.2f,%+6.2f)\r\n",
           (double)phy.accel_ms2[0], (double)phy.accel_ms2[1], (double)phy.accel_ms2[2],
           (double)phy.gyro_rad[0],  (double)phy.gyro_rad[1],  (double)phy.gyro_rad[2]);
    printf("       body a=(%+6.2f,%+6.2f,%+6.2f) g=(%+6.2f,%+6.2f,%+6.2f)\r\n",
           (double)a_body[0], (double)a_body[1], (double)a_body[2],
           (double)g_body[0], (double)g_body[1], (double)g_body[2]);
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
