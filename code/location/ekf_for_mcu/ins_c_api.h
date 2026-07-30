/**********************************************************************************************************************
 * \file ins_c_api.h
 * \brief INS EKF2 模块 C 语言 API
 *
 * 将 C++ Ekf 类封装为 C 可调用接口, 极简版, 使用单例静态实例。
 *
 * 使用示例:
 *
 *   #include "ins_c_api.h"
 *
 *   void core0_main(void) {
 *       ins_params_t p = {0};
 *       p.gyro_noise = 0.005f;
 *       ins_init(&p);
 *
 *       while (1) {
 *           ins_imu_data_t imu;
 *           imu_read(&imu);
 *           ins_feed_imu(&imu);
 *
 *           if (gps_ready) { ins_gps_data_t gps; gps_read(&gps); ins_feed_gps(&gps); }
 *           if (mag_ready) { ins_mag_data_t mag; mag_read(&mag); ins_feed_mag(&mag); }
 *
 *           ins_nav_output_t out;
 *           ins_get_output(&out);
 *       }
 *   }
 *
 * \copyright BSD 3-Clause
 *********************************************************************************************************************/

#ifndef INS_C_API_H_
#define INS_C_API_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 *  输入数据结构 (由 C 层填充, 供 C++ 消费)
 * ========================================================================= */

/** IMU 角度增量 / 速度增量数据 */
typedef struct {
    uint32_t timestamp_us;        // 采样时间 [us]
    float    da[3];               // 角度增量 [rad]   (体轴坐标系)
    float    dv[3];               // 速度增量 [m/s]   (体轴坐标系)
    float    dt_angle;            // 角度积分时间 [s]
    float    dt_velocity;         // 速度积分时间 [s]
} ins_imu_data_t;

/** GNSS 观测数据 */
typedef struct {
    uint32_t timestamp_us;
    double   lat;                 // [deg]
    double   lon;                 // [deg]
    float    alt_msl;             // [m]    海拔高度 (MSL)
    float    vel_ned[3];          // [m/s]  NED 速度
    float    hacc;                // [m]    水平精度 1σ
    float    vacc;                // [m]    垂直精度 1σ
    float    sacc;                // [m/s]  速度精度 1σ
    uint8_t  fix_type;            // 0=none 2=2D 3=3D 4=RTK浮点 5=RTK固定
    uint8_t  num_sats;
} ins_gps_data_t;

/** 磁力计观测数据 */
typedef struct {
    uint32_t timestamp_us;
    float    field_ga[3];         // [uT]  体轴坐标系
} ins_mag_data_t;

/** 轮速计观测数据 */
typedef struct {
    uint32_t timestamp_us;
    float    speed_ms;            // [m/s]  车辆前进速度
} ins_wheel_odom_data_t;


/** Mecanum wheel velocity (2D body-frame). */
typedef struct {
    uint32_t timestamp_us;
    float    vx_body;             // [m/s]  forward
    float    vy_body;             // [m/s]  lateral (right+)
    float    noise_ms;            // [m/s]  1-sigma noise
} ins_mecanum_data_t;
/* =========================================================================
 *  输出结构 (C 结构体)
 * ========================================================================= */

typedef struct {
    uint32_t timestamp_us;

    // 姿态
    float    quat[4];             // [w, x, y, z]  body -> NED
    float    euler[3];            // [roll, pitch, yaw]  [rad]

    // NED 速度 [m/s]
    float    vn, ve, vd;

    // NED 位置 [m] (相对原点)
    float    pn, pe, pd;

    // 零偏估计
    float    gyro_bias[3];        // [rad/s]
    float    accel_bias[3];       // [m/s^2]

    // 精度 1σ
    float    tilt_accuracy;       // [rad]
    float    heading_accuracy;    // [rad]
    float    vel_accuracy;        // [m/s]
    float    pos_accuracy;        // [m]

    // 状态
    uint8_t  filter_mode;         // 0=init 1=tilt 2=heading 3=nav 4=fault
    uint8_t  sensor_health;       // bit0=GPS bit1=Mag
    uint8_t  stillness_level;     // 0=运动中 1=疑似静止 2=确认静止
    float    gyro_norm;           // [rad/s] 3轴陀螺模值 (静止检测用)
    float    accel_norm;          // [m/s^2] 3轴加计模值 (静止检测用)
    char     mode_name[24];       // 模式名称 (调试用)
} ins_nav_output_t;

/* =========================================================================
 *  参数结构 (ins_init 前填充)
 * ========================================================================= */

/** 可覆盖参数, 设为 0 则使用内部默认值 */
typedef struct {
    // IMU 噪声
    float    gyro_noise;          // [rad/s]
    float    accel_noise;         // [m/s^2]
    float    gyro_bias_p_noise;   // [rad/s/sqrt(s)]
    float    accel_bias_p_noise;  // [m/s^2/sqrt(s)]

    // 传感器噪声
    float    mag_xy_noise;        // [uT]
    float    mag_z_noise;
    float    gps_pos_xy_noise;    // [m]
    float    gps_pos_z_noise;
    float    gps_vel_noise;       // [m/s]
    float    gps_yaw_noise;       // [rad]  baseline yaw obs noise floor
    float    wheel_odom_noise;    // [m/s]

    // 初始对准
    float    align_tilt_rad;      // 初始倾斜不确定度
    float    align_vel;           // 初始速度不确定度 [m/s]
    float    align_pos;           // 初始位置不确定度 [m]

    // 地磁参考
    float    mag_declination_rad;
    float    mag_inclination_rad;
    float    mag_strength_ut;

    // 原点
    double   origin_lat;
    double   origin_lon;
    float    origin_alt;

    // 融合掩码, 位定义见下面的 INS_FUSE_* (与 ekf2::FusionMask 一致)
    // 每个 fuseXxx() 的第一行都会检查对应位, 没置位就直接 return false ——
    // 也就是说漏置位的传感器是静默失效的, 不会有任何日志。
    uint32_t fusion_mask;

    // 对准参数
    float    still_threshold_rad;
    float    still_time_s;
} ins_params_t;

/* ---- IMU 输出数据率 [Hz] ----
 *
 *  C 侧代码用这个宏, C++ 侧用 ekf2::IMU_ODR_HZ (estimator_interface.h)。
 *  两者不一致会在 ins_c_api.cpp 里触发 static_assert 编译报错, 不会静默跑偏。
 *
 *  改动时需同步的三处 (见 estimator_interface.h 中 IMU_ODR_HZ 的注释):
 *    1. 本宏 + ekf2::IMU_ODR_HZ
 *    2. ins_middleware.c 的 icm42688_config_t.odr
 *    3. cpu0_main.c 的 pit_ms_init(CCU60_CH1, 1000/ODR)                */
#define INS_IMU_ODR_HZ       (500.0f)
#define INS_IMU_NOMINAL_DT_S (1.0f / INS_IMU_ODR_HZ)

/* ---- fusion_mask 位定义 (必须与 estimator_interface.h 的 ekf2::FusionMask 一致) ---- */
#define INS_FUSE_GPS_POS     (1u << 0)   /* 0x01  GPS 3D 位置                      */
#define INS_FUSE_GPS_VEL     (1u << 1)   /* 0x02  GPS 3D 速度                      */
#define INS_FUSE_MAG         (1u << 2)   /* 0x04  磁力计 3D 矢量 (本工程无数据源)   */
#define INS_FUSE_WHEEL_ODOM  (1u << 3)   /* 0x08  轮速 1D 前向速度                 */
#define INS_FUSE_GPS_YAW     (1u << 4)   /* 0x10  GPS 速度航向 (需地速 > 2 m/s)     */

/* =========================================================================
 *  API
 * ========================================================================= */

/** 初始化 INS 滤波器 (全局仅调用一次, NULL 使用默认参数)。
 *  调用后滤波器进入 INIT → TILT_ALIGN 模式, 需调用 ins_try_align() 完成对准。 */
/* =========================================================================
 *  GPS 诊断快照
 *
 *  这些数字原来是在 ins_feed_gps() 里直接 printf 的, 而那个函数跑在 CPU1
 *  的 500Hz 节拍循环里。printf 在本工程是全阻塞的 (115200 下每字节 86.8us),
 *  一条 74 字节的统计行 = 6.4ms, 而节拍周期只有 2ms —— 打一条就丢 3 拍,
 *  实测 overrun 恰好 +2。限频只能降低发作次数, 不能改变"发作即超时"。
 *
 *  所以改成: CPU1 只写快照, CPU0 通过 ins_get_gps_diag() 低频取走再打印。
 *  这与 sensor_get_stats() 的处理方式一致 —— CPU1 的节拍循环里一律不 printf。
 * ========================================================================= */
typedef struct {
    uint32_t seq;            /* seqlock: 奇数=写入中。为 0 表示快照无效     */
    uint32_t accept;         /* 累计接受的 GPS 帧数                          */
    uint32_t reject;         /* 累计拒绝 (质量门 + 新息门)                   */
    uint32_t gate_reject;    /* 其中被新息门拒的次数                         */
    int      last_grade;     /* 最近一次的质量等级                           */
    int      last_fix;       /* 最近一次被质量门拒时的 fix_type              */
    int      last_sats;      /* ... num_sats                                 */
    float    last_hacc;      /* ... hacc [m]                                 */
    float    last_vacc;      /* ... vacc [m]                                 */
    float    last_pdop;      /* ... pdop                                     */
    int      last_ok_pos;    /* 最近一次新息门: 位置是否通过                 */
    int      last_ok_vel;    /* ... 速度                                     */
    int      last_ok_yaw;    /* ... 航向                                     */
    float    last_innov_p;   /* 最近一次位置新息 (北向) [m]                  */
    float    last_innov_v;   /* 最近一次速度新息 (北向) [m/s]                */
    float    noise_h;        /* 在线学习到的水平位置噪声 [m]                 */
    float    noise_v;        /* ... 垂直 [m]                                 */
    float    noise_vel;      /* ... 速度 [m/s]                               */
} ins_gps_diag_t;

/**
 * @brief  取 GPS 诊断快照 (ISR 安全, 内部 seqlock 有界重试)。
 * @note   d->seq == 0 表示没取到一致快照, 调用方应跳过本次输出。
 */
void ins_get_gps_diag(ins_gps_diag_t* d);

void ins_init(const ins_params_t* p);

/** 更新滤波器参数 (不重置状态, 仅覆盖非零字段)。
 *  用于运行时动态调整噪声/融合掩码/原点等。
 *  调用时机: GPS 首次定位后设置原点, 或动态调整噪声基线。 */
void ins_update_params(const ins_params_t* p);

/* =====================================================================
 *  对准阶段 API (初始化后 → 导航前, 显式调用)
 * ===================================================================== */

/** 执行一步静止对准 (tilt + gyro bias)。
 *
 *  在 ins_init() 之后, 导航之前反复调用此函数,
 *  每收到一帧 IMU 数据就调用一次。
 *
 *  @return true 对准完成, 滤波器已进入 MODE_NAVIGATION
 *
 *  使用示例:
 *    ins_init(&params);
 *    while (!ins_is_aligned()) {
 *        imu_read(&data);
 *        ins_try_align(&data);     // 逐步累积静止数据
 *    }
 *    // 对准完成, 进入正常导航循环
 *    while (1) {
 *        imu_read(&data);
 *        ins_feed_imu(&data);
 *    }
 */
bool ins_try_align(const ins_imu_data_t* imu);

/** 查询是否已完成对准并进入导航模式。 */
bool ins_is_aligned(void);

/* =====================================================================
 *  导航阶段 API (对准完成后调用)
 * ===================================================================== */

/** 喂入 IMU 数据, 仅执行 EKF 预测 (车辆约束已分离)。
 *  必须在 ins_try_align() 返回 true 之后调用。
 *  调用频率: IMU ODR (100-1000 Hz)。 */
void ins_feed_imu(const ins_imu_data_t* imu);

/** 车辆运动约束融合 (stillness检测 + 重力修正 + ZUPT + ZARU)。
 *
 *  从 ins_feed_imu 中独立出来, 消耗最近一帧 IMU 缓存的 accel_body / dt_v。
 *  可在低频主循环中调用 (如 200 Hz), 无需与 IMU ODR 绑定。
 *
 *  调用条件: ins_feed_imu() 至少被调用过一次。 */
void ins_feed_vehicle_constraints(void);

/** 喂入 GPS 数据, 执行位置/速度/航向融合。调用频率: GPS 输出频率 (5-20 Hz)。 */
void ins_feed_gps(const ins_gps_data_t* gps);

/** 喂入地磁计数据, 执行航向融合。调用频率: 磁力计输出频率 (20-100 Hz)。 */
void ins_feed_mag(const ins_mag_data_t* mag);

/** 喂入轮式里程计数据, 执行融合。调用频率: 轮式里程计输出频率 (20-100 Hz)。 */
void ins_feed_wheel_odom(const ins_wheel_odom_data_t* odom);

/** 获取当前导航输出 */
void ins_get_output(ins_nav_output_t* out);

/** 滤波器自检 (量纲完整性, 协方差对角线)。返回 0=正常, 非零=异常。 */
int ins_self_check(void);

#ifdef __cplusplus
}
#endif

#endif /* INS_C_API_H_ */
