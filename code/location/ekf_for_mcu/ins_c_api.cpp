/**********************************************************************************************************************
 * \file ins_c_api.cpp
 * \brief C 锟斤拷 C++ 锟脚斤拷 -- 锟斤拷 ekf2::Ekf 锟斤拷装为 C 锟斤拷锟皆接口诧拷
 *
 * 锟斤拷小锟斤拷锟斤拷 -- 锟斤拷锟斤拷锟斤拷态 Ekf 实锟斤拷驻锟斤拷锟斤拷 .bss 锟轿★拷
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

extern "C" {
#include "ins_c_api.h"
}

#include "ekf.h"
#include "gps_control.h"
#include "gps_fusion.h"
#include "mag_fusion.h"
#include "gravity_fusion.h"
#include "vehicle_constraints.h"
#include "wheel_odom_fusion.h"

/* =========================================================================
 *  全局 EKF 实例
 * ========================================================================= */

/* C 侧宏与 C++ 侧常量必须一致 —— 不一致直接编译报错, 而不是运行时静默跑偏。
 * 典型后果: min_count 用错 ODR 算, 静止对准永远达不到样本数门限而卡死。 */
static_assert(INS_IMU_ODR_HZ == ekf2::IMU_ODR_HZ,
              "INS_IMU_ODR_HZ (ins_c_api.h) != ekf2::IMU_ODR_HZ (estimator_interface.h)");

static ekf2::Ekf  g_ins;

/* ---- GPS 噪声在线估计器 (创新 EMA 方差学习) ---- */
static ekf2::GpsNoiseEstimator  g_gps_noise;

/* ---- GPS 质量统计 ---- */
static uint32_t g_gps_accept_cnt  = 0;
static uint32_t g_gps_reject_cnt  = 0;
static uint8_t  g_gps_last_grade  = 0;

/* GPS 诊断快照 —— CPU1 写, CPU0 通过 ins_get_gps_diag() 读。
 * volatile 是必需的: 开 -O2 后编译器会把 seq 的两次自增合并掉,
 * seqlock 就失效了。 */
static volatile ins_gps_diag_t g_gps_diag = {0};

/* =========================================================================
 *  诊断 printf 的限频
 *
 *  printf 在本工程里是 *全阻塞* 的: fputc 逐字符调 uart_write_byte, 而
 *  IfxAsclin_write8 每写一字节都自旋等 TXFIFOCON.FILL 归零。115200 8N1 下
 *  每字节 86.8us, 一条 60 字节的诊断信息 = 5.2ms。
 *
 *  这些 printf 跑在 CPU1 的 sensor_solution() 里 —— 一条就吃掉 2~3 个
 *  500Hz 节拍, 直接变成 sensor_get_overrun() 的增量。室内无定位时
 *  ins_feed_gps() 每次 (20Hz) 都会走到 REJECT 分支, 相当于 100ms 里有
 *  5ms 在发串口, 定位解算被硬生生挤掉。
 *
 *  所以按次数分频, 并把被抑制的条数一起打出来, 不丢失可观测性。
 * ========================================================================= */
/* 上面这段的结论后来被实测推翻: 限频只能降低发作次数, 不能改变"发作即超时"。
 * 一条 74 字节的诊断行在 115200 下是 6.4ms, 而 500Hz 的节拍周期只有 2ms ——
 * 打一条就丢 3 拍 (实测 max=6787us, overrun +2)。
 * 现已把全部 GPS 诊断输出移出 CPU1: 只写 g_gps_diag 快照, 由 CPU0 通过
 * ins_get_gps_diag() 取走再打印。三个限频宏随之删除。 */

/* =========================================================================
 *  锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
 * ========================================================================= */

static uint8_t g_last_mode = 0xFF;

#if !defined(EKF_SILENT)
#include <stdio.h>

/** Return the name of a mode */
static const char* modeName(uint8_t m)
{
    switch (m) {
        case ekf2::MODE_INIT:        return "INIT";
        case ekf2::MODE_TILT_ALIGN:  return "TILT_ALIGN";
        case ekf2::MODE_NAVIGATION:  return "NAV";
        case ekf2::MODE_FAULT:       return "FAULT";
        default:                     return "?";
    }
}

/** Print alignment progress */
static void debugAlignProgress(float gyro_norm, float accel_norm)
{
    static uint32_t last_diag_us = 0;
    uint32_t now = g_ins.last_imu_us;
    if ((now - last_diag_us) < 1000000u) return;
    last_diag_us = now;

    float still = g_ins.ctrl.mode_ctrl.still_timer;
    float need  = g_ins.ctrl.mode_ctrl.still_duration_s;
    float th_g  = g_ins.ctrl.mode_ctrl.still_threshold_rad;
    int   samples= g_ins.bias_capture.count;

    printf("[EKF] TILT_ALIGN: gyro=%.4f(limit=%.3f) accel=%.2f "
           "still_timer=%.1f/%.1fs samples=%d\r\n",
           (double)gyro_norm, (double)th_g, (double)accel_norm,
           (double)still, (double)need, samples);
}

static void debugModeChange()
{
    uint8_t m = g_ins.ctrl.mode_ctrl.mode;
    uint8_t prev = g_last_mode;

    if (m != prev) {
        printf("[EKF] %s -> %s", modeName(prev), modeName(m));

        if (m == ekf2::MODE_TILT_ALIGN) {
            printf(" | waiting stillness %.1fs, gyro<%.3f rad/s",
                   (double)g_ins.ctrl.mode_ctrl.still_duration_s,
                   (double)g_ins.ctrl.mode_ctrl.still_threshold_rad);
        } else if (m == ekf2::MODE_NAVIGATION && prev == ekf2::MODE_TILT_ALIGN) {
            float qw = g_ins.mounting.q[0], qx = g_ins.mounting.q[1];
            float qy = g_ins.mounting.q[2], qz = g_ins.mounting.q[3];
            float m_roll  = atan2f(2.0f*(qw*qx + qy*qz), 1.0f - 2.0f*(qx*qx + qy*qy));
            float m_pitch = asinf(2.0f*(qw*qy - qz*qx));
            printf(" | mounting=(roll %.2f, pitch %.2f) deg, vehicle=(0,0) deg",
                   (double)(m_roll * 57.3f), (double)(m_pitch * 57.3f));
            if (g_ins.bias_capture.ready()) {
                printf(", gyro_bias=(%.5f,%.5f,%.5f) rad/s",
                       (double)g_ins.nominal.gb(0),
                       (double)g_ins.nominal.gb(1),
                       (double)g_ins.nominal.gb(2));
            } else {
                printf(", bias=%d/%d samples",
                       (int)g_ins.bias_capture.count,
                       (int)g_ins.bias_capture.min_count);
            }
        } else if (m == ekf2::MODE_FAULT) {
            printf(" | covariance blow-up");
        }

        printf("\r\n");
        g_last_mode = m;
    }
}
#else
static void debugAlignProgress(float, float) {}
static void debugModeChange() {}
#endif

/* =========================================================================
 *  锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷状态锟斤拷锟斤拷
 * ========================================================================= */

static void feedSensor(ekf2::SensorStatus& s, uint32_t ts, bool ok)
{
    if (ok) { g_ins.ctrl.sensor.feed(s, ts); }
}

/* =========================================================================
 *  API 实锟斤拷
 * ========================================================================= */

/* =========================================================================
 *  Private helper -- 将 C 参数映射到 ekf2::EkfParams (零值字段不覆盖)
 * ========================================================================= */

static void ins_apply_params(const ins_params_t* p, bool sync_mode_ctrl)
{
    if (p == 0) return;
    ekf2::EkfParams& P = g_ins.params;

    /* IMU noise */
    if (p->gyro_noise          > 0.0f) P.imu.gyro_noise          = p->gyro_noise;
    if (p->accel_noise         > 0.0f) P.imu.accel_noise         = p->accel_noise;
    if (p->gyro_bias_p_noise   > 0.0f) P.imu.gyro_bias_p_noise   = p->gyro_bias_p_noise;
    if (p->accel_bias_p_noise  > 0.0f) P.imu.accel_bias_p_noise  = p->accel_bias_p_noise;

    /* sensor noise */
    if (p->mag_xy_noise        > 0.0f) P.sensor.mag_xy     = p->mag_xy_noise;
    if (p->mag_z_noise         > 0.0f) P.sensor.mag_z      = p->mag_z_noise;
    if (p->wheel_odom_noise    > 0.0f) P.sensor.wheel_odom = p->wheel_odom_noise;
    if (p->gps_pos_xy_noise    > 0.0f) P.sensor.gps_pos_xy = p->gps_pos_xy_noise;
    if (p->gps_pos_z_noise     > 0.0f) P.sensor.gps_pos_z  = p->gps_pos_z_noise;
    if (p->gps_vel_noise       > 0.0f) P.sensor.gps_vel    = p->gps_vel_noise;
    if (p->gps_yaw_noise       > 0.0f) P.sensor.gps_yaw    = p->gps_yaw_noise;

    /* alignment */
    if (p->align_tilt_rad      > 0.0f) P.align.tilt = p->align_tilt_rad;
    if (p->align_vel           > 0.0f) P.align.vel  = p->align_vel;
    if (p->align_pos           > 0.0f) P.align.pos  = p->align_pos;

    /* magnetic field */
    if (p->mag_strength_ut     > 0.0f) {
        P.mag_declination_rad = p->mag_declination_rad;
        P.mag_inclination_rad = p->mag_inclination_rad;
        P.mag_strength_ut     = p->mag_strength_ut;
    }

    /* fusion mask (0=disable all 是合法值, 无条件应用) */
    P.fusion_mask = p->fusion_mask;

    /* origin: 仅当调用方显式设置非零时才覆盖, 防止零值误复位 */
    if (p->origin_lat != 0.0 || p->origin_lon != 0.0) {
        P.origin_lat = p->origin_lat;
        P.origin_lon = p->origin_lon;
        P.origin_alt = p->origin_alt;
    }

    /* stillness */
    if (p->still_threshold_rad > 0.0f) P.still_threshold_rad = p->still_threshold_rad;
    if (p->still_time_s        > 0.0f) P.still_time_s        = p->still_time_s;

    /* sync to runtime modules (live update, no reset).
     *  所有对准相关运行时变量从 params 单一源派生. */
    if (sync_mode_ctrl) {
        if (p->still_threshold_rad > 0.0f)
            g_ins.ctrl.mode_ctrl.still_threshold_rad = p->still_threshold_rad;
        if (p->still_time_s > 0.0f) {
            g_ins.ctrl.mode_ctrl.still_duration_s = p->still_time_s;
            /* min_count 联动:  samples = still_time_s × IMU_ODR_HZ
             * (ODR 定义在 estimator_interface.h, 与硬件配置和节拍周期同源) */
            g_ins.bias_capture.min_count =
                (uint16_t)(p->still_time_s * ekf2::IMU_ODR_HZ);
        }
    }
}

/* =========================================================================
 *  Public API
 * ========================================================================= */

extern "C" void ins_init(const ins_params_t* p)
{
    ins_apply_params(p, false);   /* reset() 内部同步 mode_ctrl */

    /* 从 EKF params 配置 GPS 噪声估计器 (基线/上下界) */
    g_gps_noise.configure(g_ins.params.sensor.gps_pos_xy,
                          g_ins.params.sensor.gps_pos_z,
                          g_ins.params.sensor.gps_vel);
    g_gps_noise.reset();

    /* 清零 GPS 质量统计 */
    g_gps_accept_cnt  = 0;
    g_gps_reject_cnt  = 0;
    g_gps_last_grade  = 0;

    g_ins.reset();
    g_last_mode = 0xFF;
    debugModeChange();
}

extern "C" void ins_update_params(const ins_params_t* p)
{
    ins_apply_params(p, true);    /* 热更新需同步 mode_ctrl 运行时阈值 */

    /* 若噪声参数变更, 同步更新噪声估计器上下界 */
    g_gps_noise.configure(g_ins.params.sensor.gps_pos_xy,
                          g_ins.params.sensor.gps_pos_z,
                          g_ins.params.sensor.gps_vel);
}

/* =========================================================================
 *  Internal helper -- IMU sample preparation
 * ========================================================================= */

static void imu_prepare_sample(const ins_imu_data_t* imu, ekf2::ImuSample& s,
                                float& gyro_norm, float& accel_norm,
                                ekf2::Vec3& accel_body, ekf2::Vec3& gyro_rate,
                                float& dt_a, float& dt_v)
{
    s.timestamp       = imu->timestamp_us;
    s.data.dt_angle    = imu->dt_angle;
    s.data.dt_velocity = imu->dt_velocity;

    float da_rot[3], dv_rot[3];
    if (g_ins.mounting.calibrated) {
        g_ins.mounting.rotate(imu->da, da_rot);
        g_ins.mounting.rotate(imu->dv, dv_rot);
    } else {
        da_rot[0]=imu->da[0]; da_rot[1]=imu->da[1]; da_rot[2]=imu->da[2];
        dv_rot[0]=imu->dv[0]; dv_rot[1]=imu->dv[1]; dv_rot[2]=imu->dv[2];
    }
    s.data.delta_angle[0]=da_rot[0]; s.data.delta_angle[1]=da_rot[1]; s.data.delta_angle[2]=da_rot[2];
    s.data.delta_velocity[0]=dv_rot[0]; s.data.delta_velocity[1]=dv_rot[1]; s.data.delta_velocity[2]=dv_rot[2];
    s.quality = ekf2::Quality::VALID;

    dt_v = imu->dt_velocity > 1e-6f ? imu->dt_velocity : 0.001f;
    dt_a = imu->dt_angle  > 1e-6f ? imu->dt_angle  : 0.001f;
    gyro_norm  = sqrtf(da_rot[0]*da_rot[0]+da_rot[1]*da_rot[1]+da_rot[2]*da_rot[2]) / dt_a;
    accel_norm = sqrtf(dv_rot[0]*dv_rot[0]+dv_rot[1]*dv_rot[1]+dv_rot[2]*dv_rot[2]) / dt_v;
    accel_body = ekf2::Vec3(dv_rot[0]/dt_v, dv_rot[1]/dt_v, dv_rot[2]/dt_v);
    gyro_rate  = ekf2::Vec3(da_rot[0]/dt_a, da_rot[1]/dt_a, da_rot[2]/dt_a);
}

/* =========================================================================
 *  对准阶段 API
 *
 *  ins_init() 之后, 导航之前反复调用 ins_try_align().
 *  每帧 IMU:  predict → doTiltAlign → 静止检测 → bias 累积
 *            → 重力方向 → mounting 标定 → MODE_NAVIGATION
 * ========================================================================= */

extern "C" bool ins_try_align(const ins_imu_data_t* imu)
{
    if (imu == 0) return g_ins.ctrl.mode_ctrl.inNav();

    /* 已完成对准, 无需重复 */
    if (g_ins.ctrl.mode_ctrl.inNav())
        return true;

    ekf2::ImuSample s;
    float gyro_norm, accel_norm, dt_a, dt_v;
    ekf2::Vec3 accel_body, gyro_rate;
    imu_prepare_sample(imu, s, gyro_norm, accel_norm, accel_body, gyro_rate, dt_a, dt_v);

    g_ins.predict(s);

    g_ins.doTiltAlign(dt_a, accel_body, gyro_rate, gyro_norm);
    debugAlignProgress(gyro_norm, accel_norm);
    debugModeChange();

    return g_ins.ctrl.mode_ctrl.inNav();
}

extern "C" bool ins_is_aligned(void)
{
    return g_ins.ctrl.mode_ctrl.inNav();
}

/* =========================================================================
 *  导航阶段 — 缓存 / 累计车辆约束数据
 *
 *  applyVehicleConstraints 从 predict 中分离, 变为独立的 fuse 调用。
 *
 *  每次 ins_feed_imu() 将 dt_v 累加到 g_accum_dt_v,
 *  accel_body 仅保留最近一帧 (重力修正用方向向量)。
 *
 *  ins_feed_vehicle_constraints() 消费累计值后清零,
 *  确保 stillness 检测器的时间累积与原来 1:1 逐帧调用完全一致。
 * ========================================================================= */
static ekf2::Vec3 g_latest_accel_body;
static float       g_accum_dt_v        = 0.0f;
static bool        g_vehicle_data_ready = false;

/* =========================================================================
 *  导航阶段 API
 *
 *  对准完成后调用: predict 仅此而已 (车辆约束已分离至 ins_feed_vehicle_constraints)。
 * ========================================================================= */

extern "C" void ins_feed_imu(const ins_imu_data_t* imu)
{
    if (imu == 0) return;
    /* 调用方已保证对准完成, 此处不做判定 */

    ekf2::ImuSample s;
    float gyro_norm, accel_norm, dt_a, dt_v;
    ekf2::Vec3 accel_body, gyro_rate;
    imu_prepare_sample(imu, s, gyro_norm, accel_norm, accel_body, gyro_rate, dt_a, dt_v);

    g_ins.predict(s);

    /* 保存最近一帧 accel_body + 累计 dt */
    g_latest_accel_body  = accel_body;
    g_accum_dt_v        += dt_v;
    g_vehicle_data_ready = true;
}

/* =========================================================================
 *  车辆运动约束融合 (独立于 predict, 可由低频主循环调用)
 *
 *  消耗累计的 dt 和最新 accel_body, 执行 stillness 检测 + 重力融合 + ZUPT + ZARU。
 *
 *  调用频率: 可低于 IMU ODR (如 200 Hz), 不影响 EKF 预测精度。
 *            stillness 检测器按累计 dt 推进, 时间精度与逐帧调用完全一致。
 *  调用条件: ins_feed_imu 至少调用过一次 (g_vehicle_data_ready = true)。
 *  副作用:   清零 g_accum_dt_v, 开始下一轮累计。
 * ========================================================================= */

extern "C" void ins_feed_vehicle_constraints(void)
{
    if (!g_vehicle_data_ready) return;

    ekf2::applyVehicleConstraints(g_ins, g_latest_accel_body, g_accum_dt_v);
    g_accum_dt_v = 0.0f;   /* 消费后清零, 开始下一轮累计 */
}

extern "C" void ins_feed_gps(const ins_gps_data_t* gps)
{
    if (gps == 0) return;

    /* =====================================================================
     *  1.  Convert C -> C++ and wrap as GpsSample
     * ===================================================================== */
    ekf2::GpsSample s{};
    s.timestamp       = gps->timestamp_us;
    s.data.lat        = gps->lat;
    s.data.lon        = gps->lon;
    s.data.alt_msl    = gps->alt_msl;
    s.data.vel_ned[0] = gps->vel_ned[0];
    s.data.vel_ned[1] = gps->vel_ned[1];
    s.data.vel_ned[2] = gps->vel_ned[2];
    s.data.hacc       = gps->hacc;
    s.data.vacc       = gps->vacc;
    s.data.sacc       = gps->sacc;
    s.data.fix_type   = gps->fix_type;
    s.data.num_sats   = gps->num_sats;
    s.data.pdop       = 2.0f;   /* default if GNSS module does not report */
    s.quality = ekf2::Quality::VALID;

    /* =====================================================================
     *  2.  Quality grading  (0=reject, 1=3D, 2=DGNSS, 3=RTK-float, 4=RTK-fixed)
     * ===================================================================== */
    ekf2::gps_quality_grade_t grade = ekf2::gpsQualityGrade(s);

    if (grade == ekf2::GPS_QUALITY_REJECT) {
        g_gps_reject_cnt++;
        g_ins.ctrl.sensor.recordFault(g_ins.ctrl.sensor.gps);
        /* 不在这里 printf —— 见文件头"诊断输出为什么不能留在 CPU1"。
         * 只记快照, 由 CPU0 低频取走。 */
        g_gps_diag.seq++;
        g_gps_diag.last_fix   = (int)gps->fix_type;
        g_gps_diag.last_sats  = (int)gps->num_sats;
        g_gps_diag.last_hacc  = gps->hacc;
        g_gps_diag.last_vacc  = gps->vacc;
        g_gps_diag.last_pdop  = s.data.pdop;
        g_gps_diag.seq++;
        return;
    }

    g_gps_last_grade = (uint8_t)grade;

    /* =====================================================================
     *  3.  Compute position innovation for noise learning
     *      y_pos = z_NED - h_pos    (computed BEFORE fusion modifies state)
     * ===================================================================== */
    ekf2::Vec3 z_pos = g_ins.gpsToNed(s);
    ekf2::Vec3 h_pos = g_ins.getPos();
    float innov_pos[3];
    {
        ekf2::Vec3 y = z_pos - h_pos;
        innov_pos[0] = y(0);  innov_pos[1] = y(1);  innov_pos[2] = y(2);
    }

    /* =====================================================================
     *  4.  Compute velocity innovation for noise learning
     * ===================================================================== */
    float innov_vel[3];
    {
        ekf2::Vec3 z_vel(s.data.vel_ned[0], s.data.vel_ned[1], s.data.vel_ned[2]);
        ekf2::Vec3 h_vel = g_ins.getVel();
        ekf2::Vec3 y = z_vel - h_vel;
        innov_vel[0] = y(0);  innov_vel[1] = y(1);  innov_vel[2] = y(2);
    }

    /* =====================================================================
     *  5.  Dynamic noise inflation
     *
     *  u-blox provides per-axis accuracy (hacc / vacc / sacc) as baseline.
     *  EMA learns the actual innovation variance independently for
     *  horizontal / vertical / velocity.  When learned > u-blox × 1.5,
     *  the R-matrix is temporarily inflated for this fusion cycle.
     * ===================================================================== */

    /* ---- 5a. Feed innovation into noise estimator ---- */
    {
        float innov_h = sqrtf((innov_pos[0]*innov_pos[0] + innov_pos[1]*innov_pos[1]) * 0.5f);
        float innov_v = fabsf(innov_pos[2]);
        g_gps_noise.updatePosH(innov_h);
        g_gps_noise.updatePosV(innov_v);
        g_gps_noise.updateVel(innov_vel);
    }

    /* ---- 5b. Compare learned vs u-blox, inflate if needed ---- */
    float h_learned   = g_gps_noise.getPosHSigma();
    float v_learned   = g_gps_noise.getPosVSigma();
    float vel_learned = g_gps_noise.getVelSigma();

    float orig_pos_xy = g_ins.params.sensor.gps_pos_xy;
    float orig_pos_z  = g_ins.params.sensor.gps_pos_z;
    float orig_vel    = g_ins.params.sensor.gps_vel;
    bool  pos_bumped  = false;
    bool  vel_bumped  = false;

    if (h_learned > gps->hacc * 1.5f) {
        float new_xy = h_learned * 0.5f;
        if (new_xy > orig_pos_xy) { g_ins.params.sensor.gps_pos_xy = new_xy; pos_bumped = true; }
    }
    if (v_learned > gps->vacc * 1.5f) {
        float new_z = v_learned * 0.7f;
        if (new_z > orig_pos_z) { g_ins.params.sensor.gps_pos_z = new_z; pos_bumped = true; }
    }
    if (vel_learned > gps->sacc * 1.5f) {
        float new_vel = vel_learned * 0.5f;
        if (new_vel > orig_vel) { g_ins.params.sensor.gps_vel = new_vel; vel_bumped = true; }
    }

    /* =====================================================================
     *  6.  Position fusion
     * ===================================================================== */
    bool ok_pos = ekf2::fuseGpsPos(g_ins, s);

    /* =====================================================================
     *  7.  Velocity fusion
     * ===================================================================== */
    bool ok_vel = ekf2::fuseGpsVel(g_ins, s);

    /* restore original baselines */
    if (pos_bumped) { g_ins.params.sensor.gps_pos_xy = orig_pos_xy; g_ins.params.sensor.gps_pos_z = orig_pos_z; }
    if (vel_bumped) { g_ins.params.sensor.gps_vel = orig_vel; }

    /* =====================================================================
     *  8.  Yaw-from-velocity fusion
     * ===================================================================== */
    bool ok_yaw = false;
    if (ekf2::gpsYawAvailable(s, g_ins.params.min_vel_for_heading)) {
        ok_yaw = ekf2::fuseGpsYaw(g_ins, s, g_ins.params.min_vel_for_heading);
    }

    /* =====================================================================
     *  9.  Error feedback to sensor health
     *
     *  - Position OR velocity accepted   -> clear fault, sensor healthy
     *  - Both rejected                   -> record fault (starts degradation)
     *  - 3 consecutive total failures    -> sensor marked unhealthy
     * ===================================================================== */
    bool any_ok = ok_pos || ok_vel || ok_yaw;
    feedSensor(g_ins.ctrl.sensor.gps, gps->timestamp_us, any_ok);

    if (any_ok) {
        g_gps_accept_cnt++;
    } else {
        g_gps_reject_cnt++;
        g_gps_diag.seq++;
        g_gps_diag.gate_reject++;
        g_gps_diag.last_grade   = (int)grade;
        g_gps_diag.last_ok_pos  = (int)ok_pos;
        g_gps_diag.last_ok_vel  = (int)ok_vel;
        g_gps_diag.last_ok_yaw  = (int)ok_yaw;
        g_gps_diag.last_innov_p = innov_pos[0];
        g_gps_diag.last_innov_v = innov_vel[0];
        g_gps_diag.seq++;
    }

    /* 质量统计同样只记不打。CPU0 通过 ins_get_gps_diag() 取走。 */
    g_gps_diag.seq++;
    g_gps_diag.accept     = g_gps_accept_cnt;
    g_gps_diag.reject     = g_gps_reject_cnt;
    g_gps_diag.last_grade = (int)g_gps_last_grade;
    g_gps_diag.noise_h    = h_learned;
    g_gps_diag.noise_v    = v_learned;
    g_gps_diag.noise_vel  = vel_learned;
    g_gps_diag.seq++;
}

extern "C" void ins_get_gps_diag(ins_gps_diag_t* d)
{
    if (d == 0) return;

    /* seqlock 读侧, 与 control_user.c 的 nav_pose_get() 同一个套路。
     *
     * 逐字段拷贝而不是 `*d = g_gps_diag`: 源是 volatile 结构体, C++ 不会
     * 为它生成隐式拷贝赋值 (隐式的那个不接受 volatile 源), 整体赋值编译不过。
     * 逐字段读还有个附带好处 —— 每个字段都是 volatile 访问, 编译器不会把
     * 它们重排到两次 seq 读之外, seqlock 的语义才真正成立。 */
    for (int retry = 0; retry < 8; ++retry) {
        uint32_t s0 = g_gps_diag.seq;
        if (s0 & 1u) continue;                  /* 写入进行中 */

        d->seq          = s0;
        d->accept       = g_gps_diag.accept;
        d->reject       = g_gps_diag.reject;
        d->gate_reject  = g_gps_diag.gate_reject;
        d->last_grade   = g_gps_diag.last_grade;
        d->last_fix     = g_gps_diag.last_fix;
        d->last_sats    = g_gps_diag.last_sats;
        d->last_hacc    = g_gps_diag.last_hacc;
        d->last_vacc    = g_gps_diag.last_vacc;
        d->last_pdop    = g_gps_diag.last_pdop;
        d->last_ok_pos  = g_gps_diag.last_ok_pos;
        d->last_ok_vel  = g_gps_diag.last_ok_vel;
        d->last_ok_yaw  = g_gps_diag.last_ok_yaw;
        d->last_innov_p = g_gps_diag.last_innov_p;
        d->last_innov_v = g_gps_diag.last_innov_v;
        d->noise_h      = g_gps_diag.noise_h;
        d->noise_v      = g_gps_diag.noise_v;
        d->noise_vel    = g_gps_diag.noise_vel;

        if (g_gps_diag.seq == s0) return;       /* 期间没被改写 -> 一致 */
    }
    d->seq = 0;     /* 取不到一致快照: 让调用方跳过这次输出 */
}

extern "C" void ins_feed_mag(const ins_mag_data_t* mag)
{
    if (mag == 0) return;

    ekf2::MagSample s{};
    s.timestamp         = mag->timestamp_us;
    s.data.field_ga[0]  = mag->field_ga[0];
    s.data.field_ga[1]  = mag->field_ga[1];
    s.data.field_ga[2]  = mag->field_ga[2];
    s.quality = ekf2::Quality::VALID;

    bool ok = ekf2::fuseMag(g_ins, s);
    feedSensor(g_ins.ctrl.sensor.mag, mag->timestamp_us, ok);

    g_ins.calib.mag.update(ekf2::Vec3(mag->field_ga[0],
                                       mag->field_ga[1],
                                       mag->field_ga[2]));
}

extern "C" void ins_feed_wheel_odom(const ins_wheel_odom_data_t* odom)
{
    if (odom == 0) return;
    if (!g_ins.ctrl.mode_ctrl.inNav()) return;

    /* 自行车模型: 1D 前进速度融合 (匹配 control_bicycle.c 正解)
     *   噪声模型: σ = 0.05 + 0.05·|v|  (速度越大滑移噪声越大) */
    float speed = odom->speed_ms;
    float noise = 0.05f + 0.05f * fabsf(speed);
    ekf2::fuseWheelSpeed(g_ins, speed, noise);
}


extern "C" void ins_get_output(ins_nav_output_t* out)
{
    if (out == 0) return;

    ekf2::NavOutput o = g_ins.getOutput();

    out->timestamp_us     = o.timestamp;
    out->quat[0] = o.quat[0];  out->quat[1] = o.quat[1];
    out->quat[2] = o.quat[2];  out->quat[3] = o.quat[3];
    out->euler[0] = o.euler[0]; out->euler[1] = o.euler[1]; out->euler[2] = o.euler[2];
    out->vn = o.vn;  out->ve = o.ve;  out->vd = o.vd;
    out->pn = o.pn;  out->pe = o.pe;  out->pd = o.pd;
    out->gyro_bias[0]  = o.gyro_bias[0];  out->gyro_bias[1]  = o.gyro_bias[1];  out->gyro_bias[2]  = o.gyro_bias[2];
    out->accel_bias[0] = o.accel_bias[0]; out->accel_bias[1] = o.accel_bias[1]; out->accel_bias[2] = o.accel_bias[2];
    out->tilt_accuracy    = o.tilt_accuracy;
    out->heading_accuracy = o.heading_accuracy;
    out->vel_accuracy     = o.vel_accuracy;
    out->pos_accuracy     = o.pos_accuracy;
    out->filter_mode   = o.filter_mode;
    out->sensor_health = o.sensor_health;

    out->gyro_norm  = g_ins.gyro_norm_last;
    out->accel_norm = g_ins.accel_norm_last;

    float still = g_ins.still_det.still_timer;
    if (still >= g_ins.still_det.required_time)
        out->stillness_level = 2;
    else if (still > 0.0f)
        out->stillness_level = 1;
    else
        out->stillness_level = 0;

    static const char* names[] = {"INIT","TILT_ALIGN","NAV","FAULT"};
    const char* nm = (o.filter_mode <= 3) ? names[o.filter_mode] : "?";
    { int i=0; while ((out->mode_name[i]=nm[i])) i++; }
}

extern "C" int ins_self_check(void)
{
    ekf2::Quat q = g_ins.getQuat();
    float n = q(0)*q(0) + q(1)*q(1) + q(2)*q(2) + q(3)*q(3);
    if (n < 0.99f || n > 1.01f) return -1;

    for (uint8_t i = 0; i < ekf2::ErrState::ERR_SIZE; ++i) {
        if (g_ins.P(i,i) < 0.0f) return -2;
    }

    return 0;
}
